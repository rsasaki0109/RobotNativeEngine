"""A small pick and place for the bridge: an example to replace with your own.

Takes the pick, place, fetch and tidy jobs of web/robot_sim: finds a thing by the
labels RNE's detector gives the camera images, drives up to it, fits its top with the hand camera,
grasps it, and puts it down elsewhere. Of the household things it does not know the
sizes: it measures them, squeezes no harder than they need, and takes them from
above only (RNE's own also takes them from the side). The driving is left to the page's navigation
(`drive_to`), the arm's joint angles to its kinematics (`hand`). Run it, then
press Connect in web/robot_sim and choose "Pick it up", "Bring it to..." or "Tidy
it all up...":

    python3 -m pip install numpy
    python3 pick_place.py

Each step below is a generator: `yield` sends one answer and waits for the next
frame, so what takes many frames still reads from top to bottom.
"""

import math

import numpy as np

import rne_bridge

FRAME_S = 0.1
HAND_STEP_M = 0.04  # a frame: how fast the hand moves along a straight line
LOOK_DOWN_Z = (0.92, 0.88, 0.84)  # over a place, higher than any table with a cube in the hand
LOOK_M = 0.1  # above a cube to look at it
TALL_LOOK_M = (0.1, 0.07, 0.05)  # above a household thing, which may be tall: the first within reach
GRASP_UP_M = 0.008  # above a cube's centre to grasp it, so the fingertips clear the surface
HELD_GAP_M = (0.03, 0.075)  # the fingers' gap with a cube between them
# Household things, whose sizes are not known: about how far the middle is below the top, until measured,
GUESS_M = 0.05
HELD_THING_M = (0.012, 0.082)  # the fingers' gap,
WIDEST_M = 0.078  # what fits between the open fingers,
TIP_M = 0.025  # how far the fingertips are below the grasp point, and a little,
DEEP_M = 0.032  # and how far that is below the top.
HELD = 255  # the label of what the hand holds in the images
SURFACE_M = 0.009  # points this far above a surface are not of it
TOUCH_N, GRIP_GUESS, GRIP_SPARE = 5, 0.5, 1.6  # how hard to squeeze at first, and by what is felt
# Tidying up: where in the area the things go, how near to its middle is there, and how often to try.
SPOTS_M = [(0.2 * i, 0.2 * j) for i, j in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1))]
AREA_M, FREE_M, TIDY_TRIES = 0.37, 0.12, 3
# From the base's centre to anything on the map. Closer than the first to a high table, the
# upper arm touches its edge when stretched out; the second is what the base itself needs.
BASE_CLEAR_M = (0.43, 0.36)
BEST_RADIUS_M = 0.58  # from the base's centre to what it works on, if there is a choice
PICK_RADII_M = (0.5, 0.75)
PLACE_RADII_M = (0.5, 0.62)
PLACE_FAR_M = (0.62, 0.95)  # if there is no nearer: the cube ends up short of its place
REACH_MARGIN_M = 0.05  # for the base stopping a little off
LOOKED_M = 1.8  # floor this near to where it has looked round needs no other look
ATTEMPTS = 6


class GiveUp(Exception):
    """This attempt has failed; its text says why."""


def turned(yaw, x, y):
    return math.cos(yaw) * x - math.sin(yaw) * y, math.sin(yaw) * x + math.cos(yaw) * y


def surface_under(points, top):
    """The height of what a thing with its top there stands on, by the points around it."""
    z = points[..., 2][np.isfinite(points[..., 2])]
    z = np.sort(z[z < top - 0.014])[::-1]
    if len(z) < 25:
        raise GiveUp("cannot see what it stands on")
    # The highest 1 cm with many points.
    counts = np.searchsorted(-z, -(z - 0.01)) - np.arange(len(z))
    first = np.argmax(counts >= max(25, 0.3 * counts.max()))
    best = first + counts[first : first + counts[first]].argmax()
    return z[best + counts[best] // 2]


def box_around(points):
    """The middle (x, y), the narrow and the long side of the smallest box around points seen from
    above, and the turn of the narrow one."""
    a = np.radians(np.arange(0, 90, 2))
    u = np.outer(np.cos(a), points[:, 0]) + np.outer(np.sin(a), points[:, 1])
    v = np.outer(-np.sin(a), points[:, 0]) + np.outer(np.cos(a), points[:, 1])
    sides = np.stack([np.ptp(u, axis=1), np.ptp(v, axis=1)]) + 0.004  # pixels have a width
    i = sides.prod(axis=0).argmin()
    middle = turned(a[i], (u[i].max() + u[i].min()) / 2, (v[i].max() + v[i].min()) / 2)
    turn = a[i] if sides[0, i] <= sides[1, i] else a[i] + math.pi / 2
    return middle, sides[:, i].min(), sides[:, i].max(), float(turn)


def top_of(points, size):
    """The centre (x, y, z) and the turn of the cube whose visible points these are."""
    top = points[points[:, 2] > points[:, 2].max() - 0.012]
    # The turn at which a box around the points is smallest is that of its sides.
    a = np.radians(np.arange(90))
    u = np.outer(np.cos(a), top[:, 0]) + np.outer(np.sin(a), top[:, 1])
    v = np.outer(-np.sin(a), top[:, 0]) + np.outer(np.cos(a), top[:, 1])
    area = np.ptp(u, axis=1) * np.ptp(v, axis=1)
    x, y, z = top.mean(axis=0)
    return (x, y, z - size / 2), float(a[area.argmin()])


class PickPlace:
    tasks = ("pick", "place", "fetch", "tidy")

    def __init__(self, start):
        self.arm_info = start["arm"]
        self.poses = start["arm"]["poses"]
        self.carry_at = start["arm"]["carry_hand"]
        self.items = {i["name"]: i for i in start["items"]}
        self.labels = {name: k + 1 for k, name in enumerate(self.items)}  # in the images
        self.resolution = start["map"]["resolution_m"]
        self.map = self.origin = None
        self.seen = {}  # each cube's last sighting: map x, y and height of its centre
        self.holding = None  # its name
        self.under = 0.025  # from the point between the fingers down to the bottom of what they hold
        self.grip, self.force, self.slid = GRIP_GUESS, None, 0.0
        self.task_id, self.job = None, None

    # ---- What each frame brings ----

    def frame(self, frame):
        self.info = frame.info
        self.hand_image = frame.array("hand"), frame.array("hand_label")
        if frame.array("map") is not None:
            self.map, self.origin = frame.array("map"), frame.info["map_origin"]
        for points, labels in ((frame.array("depth"), frame.array("depth_label")), self.hand_image):
            if points is not None:
                self.look_for_items(points, labels)
        if self.info["task"] == "idle":
            self.task_id = None
            return None
        if self.info["task_id"] != self.task_id:
            self.task_id = self.info["task_id"]
            if self.info["task"] == "tidy":
                self.job = self.tidy(self.info["items"], self.info["place"])
            else:
                self.job = self.run(self.info["task"], self.info["item"], self.info["place"])
        try:
            answer = next(self.job)
            self.feel()
            return {**answer, "grip_force_n": self.force} if self.force else answer
        except StopIteration:
            return {"status": "done"}
        except GiveUp as why:
            return {"status": "failed", "reason": str(why)}

    def look_for_items(self, points, labels):
        for name, label in self.labels.items():
            mine = points[(labels == label) & np.isfinite(points[..., 0])]
            if len(mine) >= 3 and name != self.holding:
                (x, y, z), _ = top_of(mine, self.size(name))
                self.seen[name] = (*self.to_map(x, y), z)

    def size(self, name):
        return self.items[name]["size_m"] or GUESS_M

    def feel(self):
        """Squeezes as hard as what is held needs, by how it pulls at the fingers and slides."""
        slid = self.info["gripper"]["slid_m"]
        if self.force and self.holding:
            if slid - self.slid > 0.0002:
                self.grip = max(0.15, 0.85 * self.grip)
            needed = GRIP_SPARE * self.info["gripper"]["pull_n"] / (2 * self.grip)
            # Not at once: a jerk of the arm is soon over.
            self.force = min(max(TOUCH_N, needed, 0.93 * self.force), self.force + 4)
        self.slid = slid

    def to_map(self, x, y):
        bx, by, yaw = self.info["slam_pose"]
        dx, dy = turned(yaw, x, y)
        return bx + dx, by + dy

    def to_base(self, x, y):
        bx, by, yaw = self.info["slam_pose"]
        return turned(-yaw, x - bx, y - by)

    def holds(self):
        low, high = HELD_THING_M if self.force else HELD_GAP_M
        return self.info["gripper"]["closing"] and low < self.info["gripper"]["gap_m"] < high

    # ---- The jobs ----

    def run(self, task, item, place, attempts=ATTEMPTS):
        if task == "place" and not self.holds():
            raise GiveUp("nothing in the hand")
        for attempt in range(attempts):
            try:
                if task != "place" and not (self.holding == item and self.holds()):
                    self.holding = None
                    yield from self.pick(item)
                if task != "pick":
                    yield from self.place(place)
                return
            except GiveUp as why:
                if attempt == attempts - 1 or (task == "place" and not self.holds()):
                    raise
                yield from self.fold(f"trying again: {why}")

    def tidy(self, names, area):
        tries = dict.fromkeys(names, 0)
        why = None

        def there(name, at=area, near=AREA_M):
            seen = self.seen.get(name)
            return seen is not None and seen[2] < 0.25 and math.dist(seen[:2], at) < near

        while True:
            left = [n for n in names if not there(n) and tries[n] < TIDY_TRIES]
            if not left:
                break
            # What it knows of first, and of that the nearest.
            bx, by, _ = self.info["slam_pose"]
            name = min(left, key=lambda n: (tries[n], n not in self.seen, math.dist(self.seen.get(n, (bx, by))[:2], (bx, by))))
            tries[name] += 1
            spots = [(area[0] + dx, area[1] + dy) for dx, dy in SPOTS_M]
            free = [s for s in spots if not any(there(n, s, FREE_M) for n in self.seen if n != name)]
            try:
                yield from self.run("fetch", name, (free or spots)[0], 2)
            except GiveUp as reason:
                why = reason
                if self.holding:
                    yield from self.wait(0.8, gripper="open")
                    self.holding = None
                yield from self.arm("carry", f"leaving the {name}: {why}")
        if not all(there(n) for n in names):
            raise GiveUp(f"not everything is there: {why}")

    def pick(self, name):
        if self.items[name]["size_m"] is None:
            yield from self.pick_thing(name)
            return
        self.force, self.under = None, self.items[name]["size_m"] / 2 + GRASP_UP_M
        size = self.items[name]["size_m"]
        yield {"gripper": "open", "note": f"looking for the {name}"}
        yield from self.search(name)
        yield from self.arm("carry", f"going to the {name}")
        yield from self.approach(lambda: self.seen[name][:2], self.pick_radii(name), f"going to the {name}")
        # Down over it for a close look.
        x, y = self.to_base(*self.seen[name][:2])
        above = self.seen[name][2] + size / 2 + LOOK_M
        yield from self.reach(x, y, above, note=f"looking at the {name}")
        points, labels = yield from self.look()
        mine = points[(labels == self.labels[name]) & np.isfinite(points[..., 0])]
        if len(mine) < 6:
            del self.seen[name]
            raise GiveUp(f"the {name} is not where it was")
        (x, y, z), yaw = top_of(mine, size)
        yield from self.reach(x, y, above, yaw, note=f"grasping the {name}")
        yield from self.reach(x, y, z + GRASP_UP_M, yaw)
        yield from self.wait(1.0, gripper="close")
        self.holding = name
        yield from self.reach(x, y, above, yaw, note="lifting it")
        yield from self.fold("lifting it")
        if not self.holds():
            self.holding = None
            self.seen.pop(name, None)
            raise GiveUp(f"the {name} slipped away")

    def pick_thing(self, name):
        """The same for a thing whose size is not known."""
        self.force, self.grip = TOUCH_N, GRIP_GUESS
        yield {"gripper": "open", "note": f"looking for the {name}"}
        yield from self.search(name)
        if self.pick_radii(name)[1] < PICK_RADII_M[0]:
            raise GiveUp(f"the {name} is too high up to take from above")
        yield from self.arm("carry", f"going to the {name}")
        yield from self.approach(lambda: self.seen[name][:2], self.pick_radii(name), f"going to the {name}")
        x, y = self.to_base(*self.seen[name][:2])
        top = self.seen[name][2] + GUESS_M / 2
        above = yield from self.reach_first(x, y, [top + up for up in TALL_LOOK_M], f"looking at the {name}")
        points, labels = yield from self.look()
        mine = points[(labels == self.labels[name]) & np.isfinite(points[..., 0])]
        if len(mine) < 6:
            del self.seen[name]
            raise GiveUp(f"the {name} is not where it was")
        top = np.sort(mine[:, 2])[-3]
        surface = surface_under(points, top)
        z = max(top - DEEP_M, surface + TIP_M)
        upper = mine[mine[:, 2] > max(z - TIP_M, surface + SURFACE_M)]
        (x, y), width, _, across = box_around(upper)
        if width > WIDEST_M:
            raise GiveUp(f"the {name} is too wide for the fingers from above")
        yield from self.reach(x, y, above, closing=across, note=f"grasping the {name}")
        yield from self.reach(x, y, z, closing=across)
        yield from self.wait(1.0, gripper="close")
        self.holding, self.under = name, z - surface
        yield from self.reach(x, y, above, closing=across, note="lifting it")
        yield from self.fold("lifting it")
        if not self.holds():
            self.holding = None
            self.seen.pop(name, None)
            raise GiveUp(f"the {name} slipped away")

    def place(self, at):
        yield from self.arm("carry", "going to the place")
        yield from self.approach(lambda: at, PLACE_RADII_M, "going to the place", PLACE_FAR_M)
        if not self.holds():
            self.holding = None
            raise GiveUp("it fell on the way")
        x, y = self.to_base(*at)
        short = min(1, self.arm_reach(LOOK_DOWN_Z[1]) / math.hypot(x, y))
        x, y = short * x, short * y
        over = yield from self.reach_over(x, y, "looking at the place")
        points, labels = yield from self.look()
        if self.holding:
            points = points[labels != HELD]
        points = points.reshape(-1, 3)
        near = points[np.hypot(points[:, 0] - x, points[:, 1] - y) < 0.05]  # NaN is not near
        if len(near) >= 5 and np.ptp(np.percentile(near[:, 2], (5, 95))) <= 0.03:
            surface = np.median(near[:, 2])
        elif self.force and self.open_floor(at):
            surface = 0  # what it holds hides it from the camera, but the map has it
        else:
            raise GiveUp("the place is not flat and clear")
        yield from self.reach(x, y, surface + self.under + 0.004, note="putting it down")
        yield from self.wait(0.3)
        yield from self.wait(0.8, gripper="open")
        self.holding = None
        yield from self.reach(x, y, over, note="pulling back")
        yield from self.fold("pulling back")

    # ---- Their steps ----

    def arm_reach(self, z):
        """How far from the base's centre the hand gets at this height, pointing down."""
        x, _, shoulder = self.arm_info["shoulder_in_base"]
        length = self.arm_info["upper_arm_m"] + self.arm_info["forearm_m"]
        up = z + self.arm_info["hand_m"] - shoulder
        return x + math.sqrt(max(0, length**2 - up**2))

    def pick_radii(self, name):
        look = LOOK_M if self.items[name]["size_m"] else TALL_LOOK_M[-1]
        z = self.seen[name][2] + self.size(name) / 2 + look
        return PICK_RADII_M[0], min(PICK_RADII_M[1], self.arm_reach(z) - REACH_MARGIN_M)

    def open_floor(self, at):
        """Whether nothing stands at that place on the map, or has been seen there."""
        ox, oy, oyaw = self.origin
        u, v = turned(-oyaw, at[0] - ox, at[1] - oy)
        col, row = int(u / self.resolution), int(v / self.resolution)
        free = self.map[max(0, row - 2) : row + 3, max(0, col - 2) : col + 3]
        others = (s for n, s in self.seen.items() if n != self.holding)
        return free.size > 0 and (free == 0).all() and all(math.dist(s[:2], at) > FREE_M for s in others)

    def wait(self, seconds, **answer):
        for _ in range(round(seconds / FRAME_S)):
            yield answer

    def arm(self, pose, note=None):
        """Moves the arm to one of the named poses."""
        goal = np.array(self.poses[pose])
        for _ in range(80):
            yield {"arm": goal, "note": note}
            if np.abs(goal - self.info["arm"]["joints"]).max() < 0.03:
                return
        raise GiveUp("the arm is stuck")

    def reach(self, x, y, z, yaw=None, note=None, closing=None):
        """Moves the hand there in a straight line, and waits until it has settled. It turns so that
        a side of a cube turned by `yaw` is between the fingers, or that they close along `closing`."""
        turn = {} if closing is None else {"closing": closing}
        start, end = np.array(self.info["arm"]["hand"]), np.array([x, y, z])
        steps = max(1, math.ceil(np.linalg.norm(end - start) / HAND_STEP_M))
        for i in range(steps + 15):
            to = start + (end - start) * min(1, (i + 1) / steps)
            yield {"hand": [*to] if yaw is None else [*to, yaw], "note": note, **turn}
            if not self.info["arm"]["reachable"] and i >= steps - 1:
                raise GiveUp("out of the arm's reach")
            if i >= steps and np.abs(np.subtract(self.info["arm"]["goal"], self.info["arm"]["joints"])).max() < 0.01:
                return

    def reach_over(self, x, y, note):
        """Moves the hand over a place, as high as the arm reaches there; that height."""
        return (yield from self.reach_first(x, y, LOOK_DOWN_Z, note))

    def reach_first(self, x, y, heights, note):
        """Moves the hand there at the first of the heights within reach, and returns that. Up
        first, then out: a slanted way there could catch the edge of a table."""
        near_x, near_y, _ = self.carry_at
        for z in heights:
            try:
                yield from self.reach(near_x, near_y, z, note=note)
                yield from self.reach(x, y, z, note=note)
                return z
            except GiveUp:
                pass
        raise GiveUp("out of the arm's reach")

    def fold(self, note):
        """Pulls the hand up and back over the base, clear of what it was working on."""
        x, y, z = self.carry_at
        yield from self.reach(x, y, max(z, self.info["arm"]["hand"][2]), note=note)
        yield from self.arm("carry", note)

    def look(self):
        """The next image of the hand camera, taken from here."""
        yield {}
        for _ in range(4):
            yield {}
            if self.hand_image[0] is not None:
                return self.hand_image
        raise GiveUp("no image")

    def search(self, name):
        """Looks round with the hand camera held high, here and then all over the place, until it
        has seen it."""
        if name in self.seen:
            return
        note = f"looking for the {name}"
        yield from self.arm("scan", note)
        looked, spot = [], self.info["slam_pose"]
        while spot is not None:
            yield from self.look_round(name, note)
            looked += [spot[:2], self.info["slam_pose"][:2]]
            if name in self.seen:
                return
            if len(looked) == 2:
                yield from self.drive("explore", note, until=lambda: name in self.seen)
            spot = self.nearest_spot(looked)
            if spot is not None and name not in self.seen:
                yield from self.drive(spot, note, until=lambda: name in self.seen)
        raise GiveUp(f"could not find the {name}")

    def look_round(self, name, note):
        for _ in range(round(2 * math.pi / 0.6 / FRAME_S)):
            if name in self.seen:
                return
            yield {"command": (0, 0.6), "note": note}

    def nearest_spot(self, looked):
        """The nearest open floor that is away from everywhere in `looked`; None: there is none."""
        n = 8  # cells: an open square to stand in, 0.8 m wide
        h, w = (size // n * n for size in self.map.shape)
        open_floor = (self.map[:h, :w] == 0).reshape(h // n, n, w // n, n).all(axis=(1, 3))
        # Two by two of them, centred on the corner they share.
        room = open_floor[:-1, :-1] & open_floor[1:, :-1] & open_floor[:-1, 1:] & open_floor[1:, 1:]
        rows, cols = np.nonzero(room)
        ox, oy, oyaw = self.origin
        dx, dy = turned(oyaw, (cols + 1) * n * self.resolution, (rows + 1) * n * self.resolution)
        spots = np.stack([ox + dx, oy + dy], axis=1)
        for x, y in looked:
            spots = spots[np.hypot(spots[:, 0] - x, spots[:, 1] - y) > LOOKED_M]
        if not len(spots):
            return None
        bx, by, _ = self.info["slam_pose"]
        return spots[np.hypot(spots[:, 0] - bx, spots[:, 1] - by).argmin()].tolist()

    def drive(self, to, note, until=lambda: False):
        """Leaves the driving to the page; whether it got there."""
        yield {"note": note}  # so that the same place as last time starts anew
        yield {"drive_to": to, "note": note}
        while self.info["drive"]["state"] == "driving" and not until():
            yield {"drive_to": to, "note": note}
        return self.info["drive"]["state"] == "done"

    def approach(self, target, radii, note, far=None):
        """Drives to where the arm reaches `target()`, a place on the map; `far`: other distances
        from it that will do if there is no room at `radii`."""
        failed = []
        for _ in range(6):
            pose = self.stand(target(), radii, failed, far)
            if pose is None:
                # Not mapped well enough yet: go there until it is. (Not all the way: what lies on
                # a table is no place to drive to, and the page would look for a way round to it.)
                seen = self.map
                yield {"note": note}
                yield {"drive_to": target(), "note": note}
                while pose is None and self.info["drive"]["state"] == "driving":
                    yield {"drive_to": target(), "note": note}
                    if self.map is not seen:
                        seen = self.map
                        pose = self.stand(target(), radii, failed, far)
                if pose is None:
                    raise GiveUp("no room for the base next to it")
            if (yield from self.drive(pose, note)):
                yield from self.wait(0.5)
                for _ in range(2):
                    off = math.dist(pose[:2], target())
                    if not far or off < radii[1] + 0.05:
                        break
                    # Seen from here, there may be room nearer to it after all.
                    nearer = self.stand(target(), radii, failed, (radii[1], off - 0.05))
                    if nearer is None or not (yield from self.drive(nearer, note)):
                        break
                    yield from self.wait(0.5)
                    pose = nearer
                return
            failed.append(pose)
        raise GiveUp("no way to get next to it")

    def stand(self, at, radii, failed, far=None):
        """The best pose facing `at` with room for the base and, if there is one, for the arm."""
        for distances in (radii, far):
            for clear in BASE_CLEAR_M if distances else ():
                pose = self.stand_clear(at, distances, failed, clear)
                if pose is not None:
                    return pose
        return None

    def stand_clear(self, at, radii, failed, clear):
        ox, oy, oyaw = self.origin
        reach = math.ceil(clear / self.resolution)
        dy, dx = np.mgrid[-reach : reach + 1, -reach : reach + 1]
        disc = np.hypot(dx, dy) * self.resolution <= clear
        dx, dy = dx[disc], dy[disc]
        bx, by, _ = self.info["slam_pose"]
        best = None
        for radius in np.arange(radii[0], radii[1] + 0.001, 0.025):
            for a in np.radians(np.arange(0, 360, 5)):
                x, y = at[0] + radius * math.cos(a), at[1] + radius * math.sin(a)
                if any(math.hypot(x - f[0], y - f[1]) < 0.15 for f in failed):
                    continue
                u, v = turned(-oyaw, x - ox, y - oy)
                cols, rows = int(u / self.resolution) + dx, int(v / self.resolution) + dy
                h, w = self.map.shape
                if cols.min() < 0 or rows.min() < 0 or cols.max() >= w or rows.max() >= h:
                    continue
                if (self.map[rows, cols] != 0).any():
                    continue
                cost = math.hypot(x - bx, y - by) + 4 * abs(radius - BEST_RADIUS_M)
                if best is None or cost < best[0]:
                    best = cost, [x, y, math.atan2(at[1] - y, at[0] - x)]
        return best and best[1]


if __name__ == "__main__":
    rne_bridge.main(PickPlace, "pick_place.py", "A small pick and place for the browser robot simulator.")
