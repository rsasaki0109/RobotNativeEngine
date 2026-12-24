"""A small LiDAR navigation for the bridge: an example to replace with your own.

Takes the Unitree Go2 of web/legged_sim through the house, in numpy alone. It lays
the LiDAR's points out by the robot's odometry, matches the walls to correct that,
maps the height of the ground, and plans with A* over what the robot can step on and
around what it cannot. Run it, then choose the house in web/legged_sim, press Connect and
click where to go:

    python3 -m pip install numpy
    python3 lidar_nav.py
"""

import heapq
import math

import numpy as np

import rne_bridge

CELL_M = 0.05
CELLS = (400, 800)  # rows along y and columns along x; the start is in the middle
WALLS_M = (1.0, 1.7)  # heights at which there is nothing but walls
WALL_SIGMA_M = 0.1  # how blurred the map of the walls is that a scan is matched to
KEYFRAME = (0.25, 0.2, 2.0)  # a scan is matched after so many metres, radians or seconds
GROUND_RANGE_M = 4.0  # how far off heights are taken
MOST_CERTAIN = 1.7e5  # 1/m^2, so that a height keeps following
STEP_WAY, SHADOW_WAY = 4, 7  # cells within which a rise is a step, and over unseen ground
SURE_STEP_M = 0.16  # lower ones may be noise, and need others beside them
ROUGH_STEP_M = 0.045  # a detour is worth it to avoid higher steps...
CAREFUL = (0.06, 0.4)  # ...and over steps higher than this it goes no faster than that
CLEAR_M, ROOM_M = 0.27, 0.6  # its middle keeps this far from walls, and rather this far
UNKNOWN_COST, ROUGH_COST = 0.6, 0.4  # on top of 1 for each metre
PLAN_S = 1.0
LOOKAHEAD_M = 0.45
GOAL_M = 0.15
NUDGE_M = 0.35  # how far a goal too near to something is moved
MAX_LEFT_M_S, MAX_TURN_RAD_S = 0.2, 0.8
NO_WAY_S, STALL_S = 4.0, 15.0  # it gives up after so long without a way, or getting no nearer


def rotations(q):
    """Matrices [n, 3, 3] of quaternions [n, 4], x y z w."""
    x, y, z, w = q.T
    return np.stack([
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
        2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)


def move(pose, points):
    """Points [n, 2] of the frame that lies at `pose` (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + pose[:2]


def compose(a, b):
    return np.array([*move(a, np.asarray(b[:2])), a[2] + b[2]])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


def cells_of(xy):
    """Rows and columns, not rounded, of points [n, 2] of the map."""
    return xy[:, 1] / CELL_M + CELLS[0] / 2, xy[:, 0] / CELL_M + CELLS[1] / 2


class Walls:
    """The walls as a blurred picture, and the scan matched to it (as Hector SLAM does)."""

    def __init__(self):
        self.field = np.zeros(CELLS, np.float32)
        reach = range(-5, 6)
        self.stamp = [(r, c, math.exp(-0.5 * (r * r + c * c) * (CELL_M / WALL_SIGMA_M) ** 2)) for r in reach for c in reach]

    def thin(self, xy):
        """One point for each cell, so that near walls do not outweigh far ones."""
        _, first = np.unique(np.floor(xy / CELL_M).astype(int) @ [4096, 1], return_index=True)
        return xy[first]

    def match(self, xy, pose):
        """The pose near `pose` at which the points `xy` lie best on the walls so far."""
        pose = np.array(pose, float)
        for _ in range(12):
            at = move(pose, xy)
            r, c = cells_of(at)
            r, c = r - 0.5, c - 0.5
            r0, c0 = np.floor(r).astype(int), np.floor(c).astype(int)
            inside = (r0 >= 0) & (c0 >= 0) & (r0 < CELLS[0] - 1) & (c0 < CELLS[1] - 1)
            r0, c0, v, u = r0[inside], c0[inside], (r - r0)[inside], (c - c0)[inside]
            f = self.field
            a, b, d, e = f[r0, c0], f[r0, c0 + 1], f[r0 + 1, c0], f[r0 + 1, c0 + 1]
            value = (a * (1 - u) + b * u) * (1 - v) + (d * (1 - u) + e * u) * v
            along_x = ((b - a) * (1 - v) + (e - d) * v) / CELL_M
            along_y = ((d - a) * (1 - u) + (e - b) * u) / CELL_M
            arm = (at - pose[:2])[inside]
            jacobian = np.stack([along_x, along_y, along_y * arm[:, 0] - along_x * arm[:, 1]], 1)
            step = np.linalg.solve(jacobian.T @ jacobian + np.diag([50.0, 50.0, 200.0]), jacobian.T @ (1 - value))
            pose += np.clip(step, -0.03, 0.03)
            if np.abs(step).max() < 1e-4:
                break
        return pose

    def add(self, xy):
        r, c = (np.floor(v).astype(int) for v in cells_of(xy))
        for dr, dc, value in self.stamp:
            i, j = np.clip(r + dr, 0, CELLS[0] - 1), np.clip(c + dc, 0, CELLS[1] - 1)
            self.field[i, j] = np.maximum(self.field[i, j], value)


class Ground:
    """The height of the ground in each cell, with its inverse variance (0: not seen)."""

    def __init__(self):
        self.height = np.zeros(CELLS)
        self.certain = np.zeros(CELLS)
        self.count = np.zeros(CELLS, int)
        self.lift = 0.0  # of the map above the odometry, whose height drifts

    def add(self, points, here):
        """Lays points [n, 3] of the map on what is there, and takes them in."""
        points = points + [0, 0, self.lift]
        off = points[:, :2] - here
        away = np.hypot(*off.T)
        near = away < GROUND_RANGE_M
        points, off, away = points[near], off[near], away[near]
        r, c = (np.floor(v).astype(int) for v in cells_of(points[:, :2]))
        inside = (r >= 0) & (c >= 0) & (r < CELLS[0]) & (c < CELLS[1])
        points, off, away, r, c = points[inside], off[inside], away[inside], r[inside], c[inside]
        sigma = 0.01 + 0.015 * away
        # The plane by which the points are off the map: the attitude is never quite right.
        gap = self.height[r, c] - points[:, 2]
        known = (self.count[r, c] >= 5) & (np.abs(gap) < 0.05) & (away < 3)
        z = points[:, 2].copy()
        if known.sum() >= 100:
            a = np.column_stack([np.ones(len(off)), off])
            w = (0.01 / sigma[known, None]) ** 2
            fix = np.linalg.solve(a[known].T @ (a[known] * w) + np.diag([0, 20.0, 20.0]), a[known].T @ (gap[known, None] * w))[:, 0]
            z += a @ fix
            self.lift += fix[0]
        # The weighted mean of this frame's points in each cell, then a Kalman update.
        cell, back = np.unique(r * CELLS[1] + c, return_inverse=True)
        weight = np.bincount(back, 1 / sigma ** 2)
        mean = np.bincount(back, z / sigma ** 2) / weight
        height, certain, count = (v.reshape(-1) for v in (self.height, self.certain, self.count))
        total = certain[cell] + weight
        height[cell] += (mean - height[cell]) * weight / total
        certain[cell] = np.minimum(total, MOST_CERTAIN)
        count[cell] += np.bincount(back)

    def forget(self, here, beyond):
        """Errors on the way may have closed a passage: look at it again."""
        rows, columns = np.ogrid[:CELLS[0], :CELLS[1]]
        x, y = (columns + 0.5 - CELLS[1] / 2) * CELL_M, (rows + 0.5 - CELLS[0] / 2) * CELL_M
        far = np.hypot(x - here[0], y - here[1]) > beyond
        self.certain[far], self.count[far] = 0, 0


def steps_of(height, seen):
    """The highest step at each cell: the rise within STEP_WAY cells, or over a gap in the map."""
    steps = np.zeros(height.shape)
    rows, columns = height.shape
    for dr, dc, way, most in ((0, 1, STEP_WAY, SHADOW_WAY), (1, 0, STEP_WAY, SHADOW_WAY), (1, 1, 3, 5), (1, -1, 3, 5)):
        shadow = np.ones(height.shape, bool)
        for k in range(1, most + 1):
            r, c = k * dr, k * dc
            here = (slice(0, rows - r), slice(max(0, -c), columns - max(0, c)))
            there = (slice(r, rows), slice(max(0, c), columns + min(0, c)))
            step = np.abs(height[there] - height[here])
            use = seen[here] & seen[there]
            if k > way:
                use &= shadow[here]
            if k > 2:
                use &= shadow[here] | (step <= SURE_STEP_M)
            step = np.where(use, step, 0)
            np.maximum(steps[here], step, out=steps[here])
            np.maximum(steps[there], step, out=steps[there])
            shadow[here] &= ~seen[there]
    return steps


def distances(mask, reach):
    """Distance in cells to the nearest one of `mask`, exact up to `reach`."""
    x = np.arange(mask.shape[1])
    left = np.maximum.accumulate(np.where(mask, x, -9999), 1)
    right = np.minimum.accumulate(np.where(mask, x, 9999)[:, ::-1], 1)[:, ::-1]
    row = np.minimum(np.minimum(x - left, right - x), 9999).astype(np.float32) ** 2
    best = row.copy()
    for d in range(1, reach + 1):
        best[d:] = np.minimum(best[d:], row[:-d] + d * d)
        best[:-d] = np.minimum(best[:-d], row[d:] + d * d)
    return np.sqrt(best)


def nearest_open(shut, at, reach):
    """The open cell nearest to `at` within `reach` cells, or None."""
    rows, columns = np.nonzero(~shut)
    d = (rows - at[0]) ** 2 + (columns - at[1]) ** 2
    return (int(rows[d.argmin()]), int(columns[d.argmin()])) if len(d) and d.min() <= reach ** 2 else None


def search(cost, shut, start, goal):
    """A*: the cheapest way as cells [n, 2], or None."""
    h, w = cost.shape
    shut = shut.copy()
    shut[[0, -1]] = shut[:, [0, -1]] = True
    cost, shut = cost.ravel().tolist(), shut.ravel().tolist()
    first, last = start[0] * w + start[1], goal[0] * w + goal[1]

    def ahead(i):
        dr, dc = abs(i // w - goal[0]), abs(i % w - goal[1])
        return max(dr, dc) + 0.4142 * min(dr, dc)

    around = [(1, 1), (-1, 1), (w, 1), (-w, 1), (w + 1, 1.4142), (w - 1, 1.4142), (1 - w, 1.4142), (-w - 1, 1.4142)]
    spent, came, closed, queue = {first: 0.0}, {}, set(), [(ahead(first), first)]
    while queue:
        _, i = heapq.heappop(queue)
        if i == last:
            way = [i]
            while way[-1] in came:
                way.append(came[way[-1]])
            return np.array([divmod(i, w) for i in reversed(way)])
        if i in closed:
            continue
        closed.add(i)
        for step, length in around:
            j = i + step
            if shut[j] or j in closed:
                continue
            s = spent[i] + length * cost[j]
            if s < spent.get(j, math.inf):
                spent[j], came[j] = s, i
                heapq.heappush(queue, (s + ahead(j), j))
    return None


class LidarNavigation:
    tasks = ("goto",)

    def __init__(self, start):
        self.max_step = start["navigation"]["max_step_m"]
        self.resets = 0
        self.task = None
        self.reset()

    def reset(self):
        self.walls, self.ground = Walls(), Ground()
        self.fix = np.zeros(3)  # the odometry's origin in the map
        self.keyframe = None

    def frame(self, f):
        info, now = f.info, f.stamp_ns * 1e-9
        if info["resets"] != self.resets:
            self.resets = info["resets"]
            self.reset()
        odometry, points = f.array("odometry"), f.array("points")
        turned = rotations(odometry[:, 3:])
        fired = points[:, 3].astype(int)  # with which row of the odometry each point goes
        points = np.einsum("nij,nj->ni", turned[fired], points[:, :3]) + odometry[fired, :3]
        body = np.array([*odometry[-1, :2], math.atan2(turned[-1, 1, 0], turned[-1, 0, 0])])
        self.locate(points, body, now)
        pose = compose(self.fix, body)
        self.ground.add(np.column_stack([move(self.fix, points[:, :2]), points[:, 2]]), pose[:2])
        return {"pose": pose, **self.go(info, pose, now)}

    def locate(self, points, body, now):
        """Corrects the odometry by the walls."""
        if self.keyframe is not None:
            last, at = self.keyframe
            moved = compose(inverse(last), body)
            if math.hypot(*moved[:2]) < KEYFRAME[0] and abs(moved[2]) < KEYFRAME[1] and now - at < KEYFRAME[2]:
                return
        z = points[:, 2] + self.ground.lift
        walls = points[(z > WALLS_M[0]) & (z < WALLS_M[1]), :2]
        if len(walls) < 50:
            return
        # Around the body, so that a turn does not swing the scan about the odometry's far origin.
        scan = self.walls.thin(move(inverse(body), walls))
        pose = compose(self.fix, body)
        if self.keyframe is not None:
            pose = self.walls.match(scan, pose)
            self.fix = compose(pose, inverse(body))
        self.walls.add(move(pose, scan))
        self.keyframe = body, now

    def go(self, info, pose, now):
        if info["task"] != "goto":
            return {}
        if self.task != info["task_id"]:
            self.task = info["task_id"]
            self.path, self.planned = None, -math.inf
            self.no_way_since, self.looked_again = None, False
            self.least, self.since, self.detours = math.inf, now, 0
        if now - self.planned >= PLAN_S:
            self.planned = now
            self.path = self.plan(pose, np.array(info["goal"]))
            if self.path is not None:
                self.no_way_since = None
            elif self.no_way_since is None:
                self.no_way_since = now
            elif now - self.no_way_since >= NO_WAY_S:
                return {"status": "failed", "reason": "no way to the goal"}
            elif not self.looked_again:
                self.looked_again, self.no_way_since = True, None
                self.ground.forget(pose, 1.2)
        if self.path is None:
            return {}
        path = self.path
        if math.dist(path[-1], pose[:2]) < GOAL_M:
            return {"status": "done"}
        # What is left of the path from the point nearest to the body.
        nearest = int(np.linalg.norm(path - pose[:2], axis=1).argmin())
        along = np.concatenate([[0], np.linalg.norm(np.diff(path, axis=0), axis=1).cumsum()])
        along -= along[nearest]
        if along[-1] < self.least - 0.05 or (along[-1] > self.least + 1 and self.detours < 6):
            self.detours += along[-1] > self.least
            self.least, self.since = along[-1], now
        elif now - self.since > STALL_S:
            return {"status": "failed", "reason": "no progress"}
        aim = path[min(np.searchsorted(along, LOOKAHEAD_M), len(path) - 1)]
        off = math.remainder(math.atan2(*(aim - pose[:2])[::-1]) - pose[2], 2 * math.pi)
        speed = min(info["speed"], 0.15 + 0.8 * math.dist(path[-1], pose[:2]))
        # Under the hind feet, the body and what comes next.
        if self.path_steps[(along > -0.35) & (along < 0.65)].max(initial=0) > CAREFUL[0]:
            speed = min(speed, CAREFUL[1])
        # It turns on the spot first if the way leads elsewhere.
        forward = speed * max(0, 2 * math.cos(off) - 1)
        left = np.clip(speed * math.sin(off), -MAX_LEFT_M_S, MAX_LEFT_M_S) * max(0, math.cos(off))
        turn = np.clip(2 * off, -MAX_TURN_RAD_S, MAX_TURN_RAD_S)
        return {"command": [forward, left, turn], "path": path[nearest:]}

    def plan(self, pose, goal):
        """A path (points of the map) to the goal, or None."""
        seen = self.ground.count >= 2
        # Only the part of the map that matters: what was seen, the robot and the goal.
        rows, columns = np.nonzero(seen)
        ends = np.array(cells_of(np.array([pose[:2], goal]))).T
        low = np.minimum([rows.min(initial=9999), columns.min(initial=9999)], ends.min(0)) - 20
        high = np.maximum([rows.max(initial=0), columns.max(initial=0)], ends.max(0)) + 20
        low = np.clip(low // 2 * 2, 0, CELLS).astype(int)
        high = np.clip(high // 2 * 2, 0, CELLS).astype(int)
        part = tuple(slice(a, b) for a, b in zip(low, high))
        ends -= low
        if (ends < 0).any() or (ends >= high - low).any():
            return None  # off the map
        steps = steps_of(self.ground.height[part], seen[part])
        blocked = steps > self.max_step
        # One low step alone may be noise.
        beside = np.pad(blocked.astype(int), 1)
        beside = sum(beside[1 + r:beside.shape[0] - 1 + r, 1 + c:beside.shape[1] - 1 + c] for r in (-1, 0, 1) for c in (-1, 0, 1))
        blocked &= (steps > SURE_STEP_M) | (beside >= 5)
        away = distances(blocked, int(ROOM_M / CELL_M) + 1) * CELL_M
        cost = 1 + 2 * np.clip((ROOM_M - away) / (ROOM_M - CLEAR_M), 0, 1) ** 2
        cost += UNKNOWN_COST * ~seen[part] + ROUGH_COST * (steps > ROUGH_STEP_M)
        # A* over cells of twice the size.
        fours = lambda v: v.reshape(v.shape[0] // 2, 2, -1, 2)
        cost, shut = fours(cost).max((1, 3)), fours(away).mean((1, 3)) < CLEAR_M
        reach = NUDGE_M / CELL_M / 2
        start, end = (nearest_open(shut, at // 2, reach) for at in ends)
        way = search(cost, shut, start, end) if start and end else None
        if way is None:
            return None
        at = np.concatenate([way * 2 + 1.0, ends[1:]] if end == tuple(ends[1] // 2) else [way * 2 + 1.0])
        self.path_steps = steps[tuple(at.astype(int).T)]
        return (at + low - np.array(CELLS) / 2)[:, ::-1] * CELL_M


if __name__ == "__main__":
    rne_bridge.main(LidarNavigation, "lidar_nav", __doc__.splitlines()[0])
