"""A small program that fetches things with an arm on a walking robot: an example to replace with your own.

Takes the Unitree Go2 of web/legged_sim with the arm on its back to a place in the house, finds what stands
there with the depth camera on its hand, measures it, takes it off the floor or a low table and puts it down on
the floor where it is to go, in numpy alone. It finds its way as lidar_nav.py does. Run it, choose the house and "Arm on its back" in
web/legged_sim, press Connect and click a thing:

    python3 -m pip install numpy
    python3 fetch_nav.py
"""

import math

import numpy as np

import rne_bridge
from lidar_nav import CELL_M, CELLS, LidarNavigation, cells_of, compose, groups_of, inverse, move, rotations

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
AHEAD_M, SIDE_M = 0.41, 0.14  # it stands so that the thing is so far ahead and to one side: straight ahead the arm meets its head
OFF_M, TABLE_OFF_M = (0.03, 0.03), (0.03, 0.05)  # how exactly, before the floor and before a table
STOPS_S = 0.5  # it comes to a stand before the arm goes out to one side, or it would rock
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
# On a table.
TABLES_M = 0.15, 0.6  # the map is so much higher there than the floor around
TOLD_M, FLOOR_AROUND_M, RAISED_M, TABLE_CELLS = 0.3, 1.0, 0.14, 6
TOP_M, BLUR_M, TABLE_POINTS = 0.03, 0.12, 150  # its points are so near to its height; the map has that so far off at most
FLATTER = 0.95, 0.8  # it may reach out further there
HIGH_M = 0.52  # the hand is so far above the body's middle to look onto it
REACHES_M = np.linspace(0.43, 0.58, 6)  # it stands with the thing so far ahead...
ROOMS_M = (0.38, 0.25), (0.38, 0.1), (0.31, 0.1)  # ...with room ahead of its middle, and to come from so far behind
BACK_M, HALF_M, STEP_M = 0.33, 0.2, 0.08  # its body reaches so far; what is this much higher is no floor
LONG_REACH, UNSEEN = 1.5, 4.0  # what the longest reach, and floor that it has not seen, cost in metres of way
CLOSE_M, TURN_RAD, LOOK_S = 0.15, 0.4, 5.0
CARRY = 0.32, 0.0, 0.42  # where the hand is before the head, with something in it
GENTLE_S = 1.5  # it draws the arm back for so long, so that what it holds does not swing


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
        best, widest = None, 0
        for angle in np.radians(np.arange(0, 90, 2)):
            axes = np.array([[math.cos(angle), math.sin(angle)], [-math.sin(angle), math.cos(angle)]])
            low, high = np.percentile(xy @ axes.T, [2, 98], axis=0)  # without the odd point far out
            size = high - low
            widest = max(widest, size.min())
            if best is None or size.prod() < best[0]:
                across = int(size.argmin())
                best = size.prod(), (low + high) / 2 @ axes, size.min(), size.max(), angle + across * math.pi / 2
        self.round = widest < 1.1 * best[2]  # 1.04 at most, and of a square 1.14 at least, whose corners partly count as noise
        return best[1:]


def find(points, around, radius, eye, others=(), table=None):
    """The thing nearest to `around`, at most `radius` metres from there, in points [n, 3] seen from `eye`, or None.
    Not one of `others`. It stands on the floor, or on a table at about the height `table`."""
    points = points[np.hypot(*(points[:, :2] - around).T) < radius + 0.3]
    if table is not None:
        points = points[(points[:, 2] > table - 0.04) & (points[:, 2] < table + LARGEST_M + 0.05)]
    floor = floor_of(points if table is None else points[np.abs(points[:, 2] - table) < TOP_M], around)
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


class Stand:
    """How it stands to take something from the place `at` of the map on a table."""

    def __init__(self, at, facing, ahead, front, back):
        self.at, self.facing, self.ahead, self.back = [float(v) for v in at], facing, ahead, back
        towards = np.array([math.cos(facing), math.sin(facing)])
        middle = np.asarray(at) - ahead * towards
        self.behind = [float(v) for v in middle - back * towards]
        # The floor under it there, and on the last bit of the way.
        along, across = np.meshgrid(np.linspace(front, -back - BACK_M, 17), np.linspace(-HALF_M, HALF_M, 5))
        self.floor = middle + along.reshape(-1, 1) * towards + across.reshape(-1, 1) * np.array([-towards[1], towards[0]])


class FetchNavigation(LidarNavigation):
    tasks = ("goto", "fetch")

    def __init__(self, start):
        super().__init__(start)
        self.about = start.get("arm")  # None: it carries no arm
        self.job, self.job_id = None, None
        self.ways = 0  # so that each way is a new task for lidar_nav
        self.last_goal = None
        self.side = SIDE_M  # how far to the left it has what it walks up to on the floor
        self.held = None  # height of the hand above the floor under what it holds
        self.stands = 0.33  # height of the body above the floor under its feet
        self.table = None  # height of the table that the thing stands on, in the odometry's frame
        self.seen_table = False  # by the camera, which tells better than the map
        self.on_floor = False  # it is not on a table, or not any more
        self.pitch = PITCHES[0]  # how the hand holds what it holds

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
        self.table, self.seen_table, self.on_floor = None, False, around == DROPPED_M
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
                if self.table is not None:
                    yield from self.draw_back()
            if (yield from self.bring(self.info["to"])):
                yield from self.put_down()
                yield {"status": "done"}
            near, reason, self.on_floor = self.pose[:2], "it is lost on the way", True
        yield {"status": "failed", "reason": reason}

    def look_for(self, near, around):
        """Goes to the place `near` of the map until it sees something there: where, or None."""
        turning, way, waits = None, self.new_way(), 0
        seen = self.thing_at = None
        looked, stand, goal = -math.inf, None, near
        while True:
            if self.now - looked >= 1 and not self.on_floor:
                looked = self.now
                self.look_for_table(near)
                old, stand = stand, None if self.table is None else self.stand_by(near)
                if old and stand and math.dist(old.behind, stand.behind) < 0.4:
                    stand = old
                goal = stand.behind if stand else near
            place = self.off_map(near)
            away = math.dist(place, self.at[:2])
            if self.picture is not None:
                last, seen = seen, self.see(place, around)
                if seen and last and math.dist(seen.at, last.at) < SAME_M and (turning or math.dist(seen.at, self.at[:2]) < NEAR_M):
                    return seen.at
            if turning is None and (away < STOP_M if stand is None else math.dist(self.off_map(goal), self.at[:2]) < CLOSE_M + 0.05):
                turning = self.now
            if turning is not None:
                faces = 0 if self.table is None else LOOK_S
                if self.now - turning > faces + LOOK_ROUND_S:
                    if self.table is None:
                        return None
                    # It may have fallen off.
                    self.table, self.on_floor, turning = None, True, self.now
                turn = LOOK_ROUND_RAD_S
                if self.now - turning < faces:
                    turn = self.turn_to(place)
                yield {"command": [0, 0, turn], **self.look(0.9), "gripper": "close", "note": "looking round"}
                continue
            answer = self.walk(goal, way)
            if answer.pop("status", None):  # there, or no way
                if away < NEAR_M:
                    turning = self.now
                elif waits < WAITS:
                    waits, way = waits + 1, self.new_way()
                    yield from self.wait(WAIT_S, {"note": "waiting for a way"})
                else:
                    yield {"status": "failed", "reason": "no way there"}
            else:
                pose = self.look(1.0) if away < NEAR_M + AROUND_M else {"arm": self.about["stowed"]}
                yield {**answer, **pose, "gripper": "close", "note": "going there"}

    def walk_up_to(self, at):
        """Walks until the thing that it sees at `at` is where the arm reaches it; whether it got there."""
        self.thing_at, stand = at, None
        if self.table is not None:
            stand = self.stand_by(self.on_map(at))
            if stand is None:
                yield {"status": "failed", "reason": "the arm does not reach it from anywhere"}
            stand = yield from self.go_round(stand)
            if stand is None:
                return False
        began = seen = checked = self.now
        self.choose_side(at)
        while self.now - seen < UNSEEN_S and self.now - began < APPROACH_S:
            if self.picture is not None:
                thing = self.see(self.thing_at, SAME_M)
                if thing:
                    self.thing_at, seen = thing.at, self.now
                    moved = stand and math.dist(self.on_map(thing.at), stand.at) > 0.05
                    if stand and self.now - checked >= 1 and math.dist(thing.at, self.at[:2]) > stand.ahead + stand.back / 2:
                        checked, moved = self.now, moved or self.room(stand) is None
                    if moved:
                        old, stand = stand, self.stand_by(self.on_map(thing.at)) or stand
                        if abs(math.remainder(stand.facing - old.facing, 2 * math.pi)) > TURN_RAD:
                            return (yield from self.walk_up_to(thing.at))
            if stand and abs(self.off_heading(stand)) > TURN_RAD and self.now - began < 8:
                seen = self.now  # it does not look there yet
            command = self.towards(self.thing_at) if stand is None else self.straight_to(self.thing_at, stand)
            ahead, left = self.level(self.thing_at)
            # Its head may stand against the table before it is quite there.
            reaches = stand and self.now - began > 9 and ahead < REACHES_M[-1] and abs(left) < 0.12
            if (command is None or reaches) and self.now - seen < 0.5:
                return True
            yield {"command": command or [0, 0, 0], **self.look(ahead), "gripper": "close", "note": "walking up to it"}
        return False

    def go_round(self, stand):
        """By navigation to where it goes straight ahead to the table from. How it is to stand by then, or None if there is no way."""
        way, waits, looked = self.new_way(), 0, self.now
        while True:
            if self.now - looked >= 1:
                looked = self.now
                if self.room(stand) is None:  # by now it has seen more of the table
                    stand = self.stand_by(stand.at) or stand
            answer = self.walk(stand.behind, way)
            away = math.dist(stand.behind, self.pose[:2])
            if away < CLOSE_M or answer.pop("status", None):
                if away < NEAR_M:
                    return stand
                if waits >= WAITS:
                    return None
                waits, way = waits + 1, self.new_way()
                yield from self.wait(WAIT_S, {"note": "waiting for a way"})
                continue
            yield {**answer, **self.look(1.0), "gripper": "close", "note": "going round the table"}

    def draw_back(self):
        """Back from the table with what it holds, the arm slowly: it would swing between the fingers."""
        arm, began, at = self.info["arm"], self.now, self.at[:2]
        hand, closing = np.array(arm["hand"]), math.remainder(self.closing - self.heading - math.pi / 2, math.pi)
        while (share := (self.now - began) / GENTLE_S) < 1 or (math.dist(self.at[:2], at) < 0.25 and self.now - began < 4):
            share = min(share, 1)
            yield {"command": [-0.2, 0, 0], "hand": hand + share * (np.array(CARRY) - hand), "pitch": self.pitch,
                   "closing": math.pi / 2 + (1 - share) * closing, "note": "bringing it"}

    def carry(self):
        """Holding it before the head, as the hand took it."""
        if self.pitch == PITCHES[0]:
            return {"arm": self.about["carry"]}
        return {"hand": CARRY, "pitch": self.pitch, "closing": math.pi / 2}

    # The table.

    def cells(self, at, within):
        """The heights of the map's cells no further than `within` from the place `at` of the map, that it is sure of."""
        n = math.ceil(within / CELL_M)
        off = np.stack(np.meshgrid(*[np.arange(-n, n + 1) * CELL_M] * 2), -1).reshape(-1, 2)
        heights = self.heights(np.asarray(at) + off[np.hypot(*off.T) <= within])
        return heights[np.isfinite(heights)]

    def heights(self, at):
        """The map's height at places [n, 2], or nan."""
        r, c = (np.clip(np.floor(v).astype(int), 0, n - 1) for v, n in zip(cells_of(at), CELLS))
        return np.where(self.ground.count[r, c] >= 2, self.ground.height[r, c], np.nan)

    def floor_around(self, at):
        around = self.cells(at, FLOOR_AROUND_M)
        return np.percentile(around, 5) if len(around) else math.nan

    def look_for_table(self, near):
        """Whether the map is higher around the place `near`, as a table is."""
        floor = self.floor_around(near)
        up = self.cells(near, TOLD_M) - floor
        up = up[up > RAISED_M]
        if len(up) <= TABLE_CELLS or not TABLES_M[0] < np.median(up) < TABLES_M[1]:
            self.table, self.seen_table = None, False
        elif not self.seen_table:
            self.table = self.at[2] - self.stands + float(np.median(up))

    def see(self, around, radius):
        """The thing in the picture nearest to the place `around` of the odometry's frame."""
        if self.table is not None and (radius != SAME_M or not self.seen_table):
            # Most of what it sees around there is of the table.
            z = self.picture[np.hypot(*(self.picture[:, :2] - around).T) < AROUND_M, 2]
            z = z[np.abs(z - self.table) < BLUR_M]
            steps = self.table + np.arange(-6, 7) * 0.02
            on = np.abs(z - steps[:, None]) < 0.02
            most = on.sum(1).argmax()
            if on[most].sum() > TABLE_POINTS:
                self.table, self.seen_table = float(z[on[most]].mean()), True
        return find(self.picture, around, radius, self.at, self.done, self.table)

    def look(self, ahead):
        """The hand high before the head, with the camera on the floor or the table `ahead` metres on."""
        if self.table is None:
            return {"arm": looking(ahead)}
        # As far back as the shoulder turns.
        down = HIGH_M + self.at[2] - self.table
        for x in np.arange(0.24, 0.53, 0.04):
            pitch = round(min(max(math.atan2(down, max(ahead, 0.3) - x), 0.3), 1.45), 1)
            pose = self.joints([x, 0, HIGH_M], pitch)
            if pose:
                return {"arm": pose}
        return {"arm": looking(ahead)}

    def joints(self, hand, pitch):
        """The joint angles that bring the hand to a place straight ahead of the shoulder, or None."""
        arm = self.about
        x, z = hand[0] - arm["shoulder"][0], hand[2] - arm["shoulder"][2]
        along, down = x - arm["hand_m"] * math.cos(pitch), -z - arm["hand_m"] * math.sin(pitch)
        far = math.hypot(along, down)
        if not 0.05 < far < 2 * arm["forearm_m"]:
            return None
        elbow = 2 * math.acos(far / (2 * arm["forearm_m"]))
        shoulder = math.atan2(down, along) - elbow / 2
        pose = [0.0, shoulder, elbow, pitch - shoulder - elbow, 0.0]
        return pose if all(low <= q <= high for q, (low, high) in zip(pose, arm["limits_rad"])) else None

    def stand_by(self, at):
        """How to stand so that the arm reaches the place `at` of the map on a table: the nearest that needs no long reach, or None."""
        for front, back in ROOMS_M:
            best, least = None, math.inf
            for facing in np.arange(24) * math.pi / 12:
                for share, ahead in zip(np.linspace(0, 1, len(REACHES_M)), REACHES_M):
                    stand = Stand(at, facing, ahead, front, back)
                    unseen = self.room(stand)
                    if unseen is None:
                        continue
                    cost = math.dist(stand.behind, self.pose[:2]) + LONG_REACH * share + UNSEEN * unseen
                    if cost < least:
                        best, least = stand, cost
            if best:
                return best
        return None

    def room(self, stand):
        """The share of the floor that it needs there that it has not seen, or None if some is no floor."""
        off = self.heights(stand.floor) - self.floor_around(stand.at)
        return None if (np.abs(off) >= STEP_M).any() else float(np.isnan(off).mean())

    def off_heading(self, stand):
        return math.remainder(stand.facing - self.pose[2], 2 * math.pi)

    def straight_to(self, at, stand):
        """The command that brings it before `at` as it is to stand: it turns first, then goes sideways, then ahead. None once it is there."""
        turn = self.off_heading(stand)
        ahead, left = move([0, 0, -turn], np.asarray(self.level(at))[None])[0]
        ahead -= stand.ahead
        if abs(ahead) < TABLE_OFF_M[0] and abs(left) < TABLE_OFF_M[1] and abs(turn) < 0.12:
            return None
        turns = min(max(1.5 * turn, -0.6), 0.6)
        if abs(turn) > TURN_RAD:
            return [0, 0, turns]
        return [0 if abs(left) > 0.12 else min(max(1.2 * ahead, -0.15), 0.25), min(max(1.5 * left, -0.12), 0.12), turns]

    def turn_to(self, at):
        ahead, left = self.level(at)
        return min(max(1.5 * math.atan2(left, ahead), -0.6), 0.6)

    def take(self):
        """Looks at the thing from above and takes it. Its width, or None if it does not see it. Whether it has it the fingers tell."""
        yield from self.wait(STOPS_S, {})
        level = self.level(self.thing_at)
        on = self.at[2] - self.stands if self.table is None else self.table
        eye = self.from_level([level[0] - 0.05, level[1]])
        for over in (0.34,) if self.table is None else (0.34, 0.29, 0.24):
            if (yield from self.reach([*eye, on + over], 0.4, pitches=(1.35,), note="measuring it")):
                break
        pictures = []
        while len(pictures) < PICTURES:
            if self.picture is not None:
                pictures.append(self.picture)
            yield {}
        thing = find(np.concatenate(pictures), self.thing_at, 0.12, self.at, table=self.table)
        if thing is None:
            return None
        middle, width, length, across = thing.box()
        if self.table is None:
            self.stands = self.at[2] - thing.floor
        if width > WIDEST_M:
            return width
        hold = max(thing.height - DEEP_M, LOW_M)
        at = np.array([*middle, thing.floor + hold])
        note = f"taking it: {100 * width:.0f} x {100 * length:.0f} x {100 * thing.height:.0f} cm"
        up, pitches = [0, 0, ABOVE_M], PITCHES
        if self.table is not None:
            pitches += FLATTER
            if thing.round:
                # A hand that does not point straight down closes level only to its sides.
                ahead, left = self.to_body(at)[:2] - self.about["shoulder"][:2]
                across = self.heading + math.atan2(left, ahead) + math.pi / 2
        self.closing = across
        reached = yield from self.reach(at + up, 0.3, across, pitches, gripper="open", note=note)
        if self.table is not None and reached:
            # The same all the way: a round thing would turn between the fingers.
            pitches = reached, *pitches
        reached = yield from self.reach(at, 0.3, across, pitches, note=note)
        self.pitch = reached if self.table is not None and reached else PITCHES[0]
        yield from self.wait(0.8, {"gripper": "close"})
        self.held = hold
        yield from self.reach(at + up, 0.3, across, pitches, note=note)
        return width

    def bring(self, to):
        """Carries what it holds to the place `to` of the map; whether it still has it there."""
        way, waits, last_bit = self.new_way(), 0, None
        chosen = False
        if self.row:
            yield from self.line_up(to, way)
            way, last_bit = self.new_way(), self.now
        while not self.empty():
            place = self.off_map(to)
            away = math.dist(place, self.at[:2])
            answer = {}
            if away < (STOP_M if last_bit is None else 1.3):
                if not chosen and not self.row:
                    chosen = True
                    self.choose_side(place)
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
                    yield from self.wait(WAIT_S, {**self.carry(), "note": "waiting for a way"})
                    continue
            yield {**answer, **self.carry(), "note": "bringing it"}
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
            yield {**answer, **self.carry(), "note": "bringing it"}
        began = self.now
        # On the side for which it turns the least from the way that it is to face: aslant it would stand on the others.
        at = np.asarray(to) - self.pose[:2]
        aslant = math.remainder(math.atan2(at[1], at[0]) - facing, 2 * math.pi)
        self.side = math.copysign(SIDE_M, aslant)
        while not self.empty() and self.now - began < 10:
            ahead, left = self.level(self.off_map(to))
            # Straight ahead from there it gets to have the place on that side.
            turn = math.atan2(left, ahead) - math.asin(self.side / max(math.hypot(ahead, left), AHEAD_M))
            if abs(turn) < 0.1:
                break
            speed = math.copysign(min(max(1.5 * abs(turn), 0.2), 0.6), turn)
            yield {"command": [0, 0, speed], **self.carry(), "note": "turning to its place"}

    def put_down(self):
        """Puts it down before its feet; once more if it clings to a finger."""
        yield from self.wait(STOPS_S, {"note": "putting it down"})  # it comes to a stand
        for _ in range(3):
            yield from self.let_go()
            yield from self.wait(0.6, {"gripper": "close"})
            if self.empty():
                break
        self.held, self.pitch = None, PITCHES[0]

    def let_go(self):
        """Lowers it until it stands on the floor, opens the fingers and takes the hand away."""
        note = "putting it down"
        yield from self.reach(self.before(ABOVE_M), 0.3, self.heading + math.pi / 2, (self.pitch, *PITCHES), note=note)
        # On the floor the hand stays behind where it is sent. Higher up it does so by the body's sway.
        up, lags, pitches = ABOVE_M, [self.lag()], [self.pitch, *PITCHES]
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
        yield from self.reach(at + [0, 0, ABOVE_M], 0.2, across, (self.pitch, *PITCHES), note=note)

    def before(self, up):
        """Where the hand is before the feet with what it holds `up` metres above the floor."""
        return np.array([*self.from_level([AHEAD_M, self.side]), self.at[2] - self.stands + self.held + up])

    def reach(self, at, rests, across=None, pitches=PITCHES, **more):
        """Sends the hand to the place `at` of the odometry's frame, and waits until it has been there for `rests` seconds. How far down it points, or None out of reach."""
        reached = None
        for pitch in pitches:
            answer = {"hand": self.to_body(at), "pitch": pitch, **more}
            if across is not None:
                answer["closing"] = across - self.heading
            yield answer
            if self.info["arm"]["reachable"]:
                reached = pitch
                break
        since = began = self.now
        while self.now - since < rests and self.now - began < 4:
            if self.info["arm"]["moving"]:
                since = self.now
            yield {}
        return reached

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
        """The command that brings `at` to AHEAD_M ahead and SIDE_M to the side chosen, or None once it is there."""
        ahead, left = self.level(at)
        left -= self.side
        off, far, bearing = ahead - AHEAD_M, math.hypot(ahead, left), math.atan2(left, ahead)
        if abs(off) < OFF_M[0] and abs(left) < OFF_M[1]:
            return None
        turn = min(max(1.5 * bearing, -0.6), 0.6)
        if far > 0.7 and abs(bearing) > 0.5:
            return [0, 0, turn]
        return [min(max(1.2 * off, -0.15), 0.35), 0 if far > 0.7 else min(max(left, -0.1), 0.1), turn]

    def choose_side(self, at):
        """It will have `at` on the side where that is now."""
        self.side = math.copysign(SIDE_M, self.level(at)[1])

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
