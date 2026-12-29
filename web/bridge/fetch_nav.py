"""A small program that fetches things with an arm on a walking robot: an example to replace with your own.

Takes the Unitree Go2 of web/legged_sim with the arm on its back to a place in the house, finds what stands
there with the depth camera on its hand, measures it, takes it off the floor and puts it down where it
is to go, in numpy alone. It finds its way as lidar_nav.py does. Run it, choose the house and "Arm on its back" in
web/legged_sim, press Connect and click a thing:

    python3 -m pip install numpy
    python3 fetch_nav.py
"""

import math

import numpy as np

import rne_bridge
from lidar_nav import LidarNavigation, compose, groups_of, inverse, move, rotations

# Finding it. "Ahead" is always from the middle of the body.
AROUND_M = 0.6  # it stands at most so far from the place told
DROPPED_M = 1.6  # and what it dropped as it fell, from where it stands then
NEAR_M, STOP_M = 1.7, 0.8  # it walks up to a thing seen this near, and stops so far before the place to look round
LOOK_ROUND_S, LOOK_ROUND_RAD_S = 11.0, 0.65
OFF_FLOOR_M = 0.010, 0.003  # what is this much higher than the floor is not floor; and more for each square metre away
LARGEST_M, LEAST_POINTS = 0.17, 5  # no thing to take is larger, or seen by fewer points
SAME_M = 0.2  # from one picture to the next it has not moved further than this
UNSEEN_S, APPROACH_S = 3.0, 25.0  # it starts again after so long without seeing it, or on its way to it
# Taking it, and putting it down.
AHEAD_M, OFF_M = 0.43, (0.03, 0.05)  # it stands so that the thing is so far ahead, and how exactly
PICTURES = 3
WIDEST_M = 0.072
DEEP_M, LOW_M = 0.020, 0.028  # the hand goes so far below the top, but not nearer to the floor
ABOVE_M = 0.10  # it comes down from so far above, and lifts so far
PITCHES = math.pi / 2, 1.4, 1.25, 1.1  # straight down, or as nearly as the arm reaches
EMPTY_M, OPEN_M = 0.006, 0.077  # fingers closer together, or further apart, hold nothing
LOWER_M, FEEL_M = 0.01, 0.006  # it lowers it so much each frame, until the hand lags so far behind
FLOOR_M, DEEPER_M = 0.025, 0.05  # it feels for the floor from so far above it to so far below
BEHIND_M = 0.95  # it comes to a place in a row from so far behind it
TRIES, WAITS, WAIT_S = 4, 4, 4.0


def looking(ahead):
    """Joint angles with the hand high before the head, and the camera on the floor `ahead` metres on."""
    pitch = min(max(math.atan2(0.58, max(ahead, 0.3) - 0.34), 0.5), 1.45)
    return [0.0, -1.55, 2.3, round(pitch, 1) + 1.55 - 2.3, 0.0]


def floor_of(points, around):
    """The floor in points [n, 3] near `around`: its height there and its rise along x and y, or None."""
    bands = np.round(points[:, 2] / 0.02).astype(int)
    if not len(bands):
        return None
    floor = np.array([np.bincount(bands - bands.min()).argmax() + bands.min(), 0, 0]) * 0.02
    a = np.column_stack([np.ones(len(points)), points[:, :2] - around])
    for _ in range(4):
        on = np.abs(points[:, 2] - a @ floor) < 0.012
        if on.sum() < 40:
            return None
        floor = np.linalg.solve(a[on].T @ a[on] + np.diag([0, 1e-3, 1e-3]), a[on].T @ points[on, 2])
    return floor


class Thing:
    """What stands by itself on the floor: its points, where its middle and the floor are, and its height."""

    def __init__(self, points, heights):
        self.points = points
        self.at = (points[:, :2].min(0) + points[:, :2].max(0)) / 2
        self.floor = float(np.mean(points[:, 2] - heights))
        # The middle of what is near the highest point, which is one of the noise.
        self.height = float(np.median(heights[heights > heights.max() - 0.01]))

    def box(self):
        """The smallest box around its upper part: the middle, the width, the length, and the direction across."""
        xy = self.points[self.points[:, 2] > self.floor + self.height - 0.02, :2]
        best = None
        for angle in np.radians(np.arange(0, 90, 2)):
            axes = np.array([[math.cos(angle), math.sin(angle)], [-math.sin(angle), math.cos(angle)]])
            low, high = np.percentile(xy @ axes.T, [2, 98], axis=0)  # without the odd point far out
            size = high - low
            if best is None or size.prod() < best[0]:
                across = int(size.argmin())
                best = size.prod(), (low + high) / 2 @ axes, size.min(), size.max(), angle + across * math.pi / 2
        return best[1:]


def find(points, around, radius, eye, others=()):
    """The thing nearest to `around`, at most `radius` metres from there, in points [n, 3] seen from `eye`, or None. Not one of `others`."""
    points = points[np.hypot(*(points[:, :2] - around).T) < radius + 0.3]
    floor = floor_of(points, around)
    if floor is None:
        return None
    heights = points[:, 2] - floor[0] - (points[:, :2] - around) @ floor[1:]
    up = heights > OFF_FLOOR_M[0] + OFF_FLOOR_M[1] * ((points - eye) ** 2).sum(1)
    points, heights = points[up], heights[up]
    best = None
    for group in groups_of(points[:, :2], 0.01, 3):
        if len(group) < LEAST_POINTS or max(*np.ptp(points[group, :2], axis=0), heights[group].max()) > LARGEST_M:
            continue
        thing = Thing(points[group], heights[group])
        if any(math.dist(thing.at, other) < SAME_M for other in others):
            continue
        if math.dist(thing.at, around) < (radius if best is None else math.dist(best.at, around)):
            best = thing
    return best


class FetchNavigation(LidarNavigation):
    tasks = ("goto", "fetch")

    def __init__(self, start):
        super().__init__(start)
        self.about = start.get("arm")  # None: it carries no arm
        self.job, self.job_id = None, None
        self.ways = 0  # so that each way is a new task for lidar_nav
        self.last_goal = None
        self.held = None  # height of the hand above the floor under what it holds
        self.stands = 0.33  # height of the body above the floor under its feet

    def frame(self, f):
        # Where the body is by the odometry, and the camera's points there. Over the short time that it takes
        # to pick something up the odometry is steadier than the map.
        odometry, depth = f.array("odometry"), f.array("depth")
        turned = rotations(odometry[:, 3:])
        self.at, self.turned = odometry[-1, :3], turned[-1]
        self.heading = math.atan2(self.turned[1, 0], self.turned[0, 0])
        self.picture = None
        if depth is not None:
            row = f.info["arm"]["depth_row"]
            seen = depth.reshape(-1, 3)
            self.picture = seen[np.isfinite(seen[:, 0])] @ turned[row].T + odometry[row, :3]
        return super().frame(f)

    def others(self, points, info):
        if self.held is None:
            return points
        off = points[:, :3] - info["arm"]["hand"]
        return points[(np.hypot(off[:, 0], off[:, 1]) > 0.1) | (np.abs(off[:, 2]) > 0.06 + self.held)]

    def go(self, info, pose, now):
        self.info, self.pose, self.now = info, pose, now
        # Tidying up, it does not take what it has brought, nor walk over that or what is still to come.
        self.row = info.get("row")
        row = self.row or {"done": [], "others": []}
        self.done = [self.off_map(at) for at in row["done"]]
        self.avoid = [(at, 0.38, 0.55) for at in row["done"]] + [(at, 0.58, 0.75) for at in row["others"]]
        if info["task"] != "fetch":
            return super().go(info, pose, now)
        if self.job_id != info["task_id"]:  # a new one, or the same after a fall
            self.job_id, self.job = info["task_id"], self.fetch()
        return next(self.job, {})

    # Each of these goes on from frame to frame: it yields an answer, and gets the next frame in self.

    def fetch(self):
        """The whole errand."""
        near, around, reason = self.info["goal"], AROUND_M, "nothing to take there"
        if self.held is not None and near == self.last_goal and self.empty():
            near, around = self.pose[:2], DROPPED_M  # it fell, and what it held lies somewhere around
        self.last_goal = self.info["goal"]
        for _ in range(TRIES):
            if self.held is None or self.empty():
                self.held = None
                thing = yield from self.look_for(near, around)
                around = AROUND_M
                if thing is None:
                    break
                if not (yield from self.walk_up_to(thing)):
                    near = self.on_map(self.thing_at)
                    continue
                size = yield from self.take()
                if size is not None and size > WIDEST_M:
                    reason = f"it is {100 * size:.0f} cm wide"
                    break
                if self.empty():
                    near, reason, self.held = self.on_map(self.thing_at), "it slips out of the hand", None
                    continue
            if (yield from self.bring(self.info["to"])):
                yield from self.put_down()
                yield {"status": "done"}
            near, reason = self.pose[:2], "it is lost on the way"
        yield {"status": "failed", "reason": reason}

    def look_for(self, near, around):
        """Goes to the place `near` of the map until it sees something there: where, or None."""
        turning, way, waits = None, self.new_way(), 0
        seen = self.thing_at = None
        while turning is None or self.now - turning < LOOK_ROUND_S:
            place = self.off_map(near)
            away = math.dist(place, self.at[:2])
            if self.picture is not None:
                last, seen = seen, find(self.picture, place, around, self.at, self.done)
                if seen and last and math.dist(seen.at, last.at) < SAME_M and (turning or math.dist(seen.at, self.at[:2]) < NEAR_M):
                    return seen.at
            if turning is None and away < STOP_M:
                turning = self.now
            if turning is not None:
                yield {"command": [0, 0, LOOK_ROUND_RAD_S], "arm": looking(0.9), "gripper": "close", "note": "looking round"}
                continue
            answer = self.walk(near, way)
            if answer.pop("status", None):  # there, or no way
                if away < NEAR_M:
                    turning = self.now
                elif waits < WAITS:
                    waits, way = waits + 1, self.new_way()
                    yield from self.wait(WAIT_S, {"note": "waiting for a way"})
                else:
                    yield {"status": "failed", "reason": "no way there"}
            else:
                pose = looking(1.0) if away < NEAR_M + AROUND_M else self.about["stowed"]
                yield {**answer, "arm": pose, "gripper": "close", "note": "going there"}
        return None

    def walk_up_to(self, at):
        """Walks until the thing that it sees at `at` is AHEAD_M ahead; whether it got there."""
        began = seen = self.now
        self.thing_at = at
        while self.now - seen < UNSEEN_S and self.now - began < APPROACH_S:
            if self.picture is not None:
                thing = find(self.picture, self.thing_at, SAME_M, self.at, self.done)
                if thing:
                    self.thing_at, seen = thing.at, self.now
            command = self.towards(self.thing_at)
            if command is None and self.now - seen < 0.5:
                return True
            ahead = self.level(self.thing_at)[0]
            yield {"command": command, "arm": looking(ahead), "gripper": "close", "note": "walking up to it"}
        return False

    def take(self):
        """Looks at the thing from above and takes it. Its width, or None if it does not see it. Whether it has it the fingers tell."""
        level = self.level(self.thing_at)
        over = self.at[2] - self.stands + 0.34
        eye = self.from_level([level[0] - 0.05, level[1]])
        yield from self.reach([*eye, over], 0.4, pitches=(1.35,), note="measuring it")
        pictures = []
        while len(pictures) < PICTURES:
            if self.picture is not None:
                pictures.append(self.picture)
            yield {}
        thing = find(np.concatenate(pictures), self.thing_at, 0.12, self.at)
        if thing is None:
            return None
        middle, width, length, across = thing.box()
        self.stands = self.at[2] - thing.floor
        if width > WIDEST_M:
            return width
        hold = max(thing.height - DEEP_M, LOW_M)
        at = np.array([*middle, thing.floor + hold])
        note = f"taking it: {100 * width:.0f} x {100 * length:.0f} x {100 * thing.height:.0f} cm"
        up = [0, 0, ABOVE_M]
        yield from self.reach(at + up, 0.3, across, gripper="open", note=note)
        yield from self.reach(at, 0.3, across, note=note)
        yield from self.wait(0.8, {"gripper": "close"})
        self.held = hold
        yield from self.reach(at + up, 0.3, across, note=note)
        return width

    def bring(self, to):
        """Carries what it holds to the place `to` of the map; whether it still has it there."""
        way, waits, last_bit = self.new_way(), 0, None
        if self.row:
            yield from self.line_up(to, way)
            way, last_bit = self.new_way(), self.now
        while not self.empty():
            place = self.off_map(to)
            away = math.dist(place, self.at[:2])
            answer = {}
            if away < (STOP_M if last_bit is None else 1.3):
                last_bit = last_bit or self.now
                command = self.towards(place)
                if command is None or self.now - last_bit > 15:
                    return True
                answer = {"command": command}
            else:
                last_bit = None
                answer = self.walk(to, way)
                if answer.pop("status", None):
                    if waits >= WAITS:
                        yield {"status": "failed", "reason": "no way back"}
                    waits, way = waits + 1, self.new_way()
                    yield from self.wait(WAIT_S, {"arm": self.about["carry"], "note": "waiting for a way"})
                    continue
            yield {**answer, "arm": self.about["carry"], "note": "bringing it"}
        self.held = None
        return False

    def line_up(self, to, way):
        """Gets behind its place in the row, and turns to it there: beside the row it would step on the others."""
        facing = self.row["facing_rad"]
        behind = np.asarray(to) - BEHIND_M * np.array([math.cos(facing), math.sin(facing)])
        while not self.empty() and math.dist(self.off_map(behind), self.at[:2]) > 0.2:
            answer = self.walk(behind, way)
            if answer.pop("status", None):  # there, or no way
                break
            yield {**answer, "arm": self.about["carry"], "note": "bringing it"}
        began = self.now
        while not self.empty() and self.now - began < 10:
            ahead, left = self.level(self.off_map(to))
            bearing = math.atan2(left, ahead)
            if abs(bearing) < 0.2:
                break
            yield {"command": [0, 0, min(max(1.5 * bearing, -0.6), 0.6)], "arm": self.about["carry"], "note": "turning to its place"}

    def put_down(self):
        """Lowers it before its feet until it stands on the floor, and lets go."""
        note = "putting it down"
        yield from self.wait(0.5, {"note": note})  # it comes to a stand
        yield from self.reach(self.before(ABOVE_M), 0.3, self.heading + math.pi / 2, note=note)
        # On the floor the hand stays behind where it is sent. Higher up it does so by the body's sway.
        up, lags, pitches = ABOVE_M, [self.lag()], list(PITCHES)
        while up > -DEEPER_M and (up > FLOOR_M or self.lag() - np.median(lags) < FEEL_M):
            if up > FLOOR_M:
                lags.append(self.lag())
            if self.info["arm"]["reachable"] or len(pitches) == 1:
                up -= LOWER_M
            else:
                pitches.pop(0)
            yield {"hand": self.to_body(self.before(up)), "pitch": pitches[0], "closing": math.pi / 2}
        at, across = self.before(up + self.lag()), self.heading + math.pi / 2
        yield from self.wait(0.6, {"gripper": "open"})
        yield from self.reach(at + [0, 0, ABOVE_M], 0.2, across, note=note)
        self.held = None

    def before(self, up):
        """Where the hand is before the feet with what it holds `up` metres above the floor."""
        return np.array([*self.from_level([AHEAD_M, 0]), self.at[2] - self.stands + self.held + up])

    def reach(self, at, rests, across=None, pitches=PITCHES, **more):
        """Sends the hand to the place `at` of the odometry's frame, and waits until it has been there for `rests` seconds."""
        for pitch in pitches:
            answer = {"hand": self.to_body(at), "pitch": pitch, **more}
            if across is not None:
                answer["closing"] = across - self.heading
            yield answer
            if self.info["arm"]["reachable"]:
                break
        since = began = self.now
        while self.now - since < rests and self.now - began < 4:
            if self.info["arm"]["moving"]:
                since = self.now
            yield {}

    def wait(self, seconds, answer):
        until = self.now + seconds
        while self.now < until - 1e-6:
            yield answer

    def new_way(self):
        self.ways += 1
        return f"way {self.ways}"

    def walk(self, goal, way):
        """lidar_nav's answer on the way to a place of the map."""
        return super().go({**self.info, "task": "goto", "goal": goal, "task_id": way}, self.pose, self.now)

    def towards(self, at):
        """The command that brings `at` to AHEAD_M ahead, or None once it is there."""
        ahead, left = self.level(at)
        off, far, bearing = ahead - AHEAD_M, math.hypot(ahead, left), math.atan2(left, ahead)
        if abs(off) < OFF_M[0] and abs(left) < OFF_M[1]:
            return None
        turn = min(max(1.5 * bearing, -0.6), 0.6)
        if far > 0.7 and abs(bearing) > 0.5:
            return [0, 0, turn]
        return [min(max(1.2 * off, -0.15), 0.35), 0 if far > 0.7 else min(max(left, -0.1), 0.1), turn]

    def empty(self):
        return not EMPTY_M < self.info["arm"]["gap_m"] < OPEN_M

    def lag(self):
        """How much higher the hand is than where the motors send it."""
        return self.info["arm"]["hand"][2] - self.info["arm"]["sent"][2]

    # Places: of the map; of the odometry's frame; and ahead, left and up of the body.

    def on_map(self, at):
        return move(self.fix, np.asarray(at)[None])[0]

    def off_map(self, at):
        return move(inverse(self.fix), np.asarray(at)[None])[0]

    def level(self, at):
        """A place of the odometry's frame, how far ahead and to the left of the body's middle."""
        return move(inverse([*self.at[:2], self.heading]), np.asarray(at)[None])[0]

    def from_level(self, at):
        return compose([*self.at[:2], self.heading], [*at, 0])[:2]

    def to_body(self, at):
        return self.turned.T @ (np.asarray(at) - self.at)


if __name__ == "__main__":
    rne_bridge.main(FetchNavigation, "fetch_nav", __doc__.splitlines()[0])
