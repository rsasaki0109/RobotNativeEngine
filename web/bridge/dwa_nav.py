"""A small navigation for the bridge: an example to replace with your own.

Drives the robot of web/robot_sim to a goal, or explores, in numpy alone: A* on
the map the page sends (its SLAM, with what the depth camera saw on top) and a
dynamic window to follow the path. That map leaves out what is lower than 6 cm,
such as a cube on the floor, so those come from the depth camera's points here.
The raw scan and the odometry are there for a navigation that makes its own map.
Run it, then press Connect in web/robot_sim:

    python3 -m pip install numpy
    python3 dwa_nav.py
"""

import heapq
import math

import numpy as np

import rne_bridge

MARGIN_M = 0.06  # kept beyond the footprint when planning...
DWA_MARGIN_M = 0.03  # ...and when following the path
SOFT_M = 0.45  # it likes to keep this much more
REPLAN_S = 1.0
LOOKAHEAD_M = 0.5
GOAL_M = 0.1
TURN_FIRST_RAD = 0.7  # further off the path's direction than this it turns in place
STALL_S = 12.0  # without getting nearer
HORIZON_S = 1.2
THERE_M = 0.2  # a path that ends this near the goal is one to it
NEAR_M = 1.2  # and this near is as good as it gets, for a goal inside furniture
LOW_M = (0.03, 0.08)  # heights of things on the floor that the map leaves out...
LOW_RANGE_M = 2.0  # ...seen this close, and remembered for...
LOW_S = 30.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Map:
    """The robot's map with the distance from every cell to the nearest obstacle."""

    def __init__(self, cells, resolution, origin, radius):
        self.res = resolution
        self.origin = np.array(origin[:2])  # of the corner of cell 0, 0; the grid is not turned
        self.unknown = cells < 0
        # Euclidean distance, exact up to `reach`: along the rows, then across them.
        reach = int((radius + SOFT_M) / resolution) + 2
        h, w = cells.shape
        x = np.arange(w)
        occupied = cells == 100
        left = np.maximum.accumulate(np.where(occupied, x, -9999), 1)
        right = np.minimum.accumulate(np.where(occupied, x, 9999)[:, ::-1], 1)[:, ::-1]
        row = np.minimum(np.minimum(x - left, right - x), 9999).astype(np.float32) ** 2
        best = row.copy()
        for d in range(1, reach + 1):
            best[d:] = np.minimum(best[d:], row[:-d] + d * d)
            best[:-d] = np.minimum(best[:-d], row[d:] + d * d)
        self.clearance = np.sqrt(best) * resolution
        self.lethal = self.clearance < radius + MARGIN_M
        near = np.clip((radius + MARGIN_M + SOFT_M - self.clearance) / SOFT_M, 0, 1)
        self.cost = 1 + 6 * near ** 2 + 0.5 * self.unknown

    def cell(self, p):
        """(row, column) of a map-frame point."""
        c, r = np.floor((np.asarray(p) - self.origin) / self.res).astype(int)
        return min(max(r, 1), self.cost.shape[0] - 2), min(max(c, 1), self.cost.shape[1] - 2)

    def point(self, i):
        r, c = divmod(i, self.cost.shape[1])
        return self.origin + (np.array([c, r]) + 0.5) * self.res

    def clearance_at(self, xy):
        i = np.floor((xy - self.origin) / self.res).astype(int)
        h, w = self.clearance.shape
        return self.clearance[np.clip(i[..., 1], 0, h - 1), np.clip(i[..., 0], 0, w - 1)]

    def search(self, start, goal=None, targets=None):
        """The cheapest path (map-frame points) to `goal`, or to the nearest reachable place to it;
        or, with `targets` (a mask), to the first of those through known cells. None: no way."""
        h, w = self.cost.shape
        shut = self.lethal.copy() if targets is None else self.lethal | self.unknown
        shut[[0, -1]] = True
        shut[:, [0, -1]] = True
        r, c = self.cell(start)
        if shut[r, c]:  # pushed too close to something: begin at the nearest open cell
            rows, columns = np.nonzero(~shut[r - min(r, 12):r + 13, c - min(c, 12):c + 13])
            if not len(rows):
                return None
            rows, columns = rows + r - min(r, 12), columns + c - min(c, 12)
            k = np.argmin((rows - r) ** 2 + (columns - c) ** 2)
            r, c = rows[k], columns[k]
        first = int(r * w + c)
        cost, shut = self.cost.ravel().tolist(), shut.ravel().tolist()
        wanted = targets.ravel().tolist() if targets is not None else None
        gr, gc = self.cell(goal) if goal is not None else (0, 0)

        def ahead(i):
            if goal is None:
                return 0.0
            dr, dc = abs(i // w - gr), abs(i % w - gc)
            return max(dr, dc) + 0.4142 * min(dr, dc)

        diagonal = math.sqrt(2)
        steps = [(1, 1), (-1, 1), (w, 1), (-w, 1), (w + 1, diagonal), (w - 1, diagonal),
                 (1 - w, diagonal), (-w - 1, diagonal)]
        spent, came = {first: 0.0}, {}
        queue, closed, end = [(ahead(first), first)], set(), None
        while queue:
            _, i = heapq.heappop(queue)
            if i in closed:
                continue
            closed.add(i)
            if wanted[i] if wanted else i == gr * w + gc:
                end = i
                break
            for step, length in steps:
                j = i + step
                if shut[j] or j in closed:
                    continue
                s = spent[i] + length * cost[j]
                if s < spent.get(j, math.inf):
                    spent[j], came[j] = s, i
                    heapq.heappush(queue, (s + ahead(j), j))
        if end is None:
            if goal is None:
                return None
            end = min(closed, key=lambda i: (i // w - gr) ** 2 + (i % w - gc) ** 2)
        cells = [end]
        while cells[-1] in came:
            cells.append(came[cells[-1]])
        path = np.array([self.point(i) for i in reversed(cells)])
        if goal is not None and end == gr * w + gc:
            path[-1] = goal
        return path

    def frontiers(self):
        """Open cells next to unknown ones, where there are several together."""
        u = self.unknown
        beside = np.zeros_like(u)
        beside[1:-1, 1:-1] = u[:-2, 1:-1] | u[2:, 1:-1] | u[1:-1, :-2] | u[1:-1, 2:]
        edge = beside & ~u & ~self.lethal
        n = sum(np.roll(edge.astype(np.int8), (r, c), (0, 1)) for r in range(-2, 3) for c in range(-2, 3))
        return edge & (n >= 4)


class DwaNavigation:
    def __init__(self, start):
        self.base = start["base"]
        self.resolution = start["map"]["resolution_m"]
        self.map = None
        self.task = None
        self.low = {}  # cell of the map-frame plane -> when something low was last seen there

    def frame(self, f):
        self.look_down(f)
        cells = f.array("map")
        if cells is not None:
            cells = self.with_low(cells, f.info["map_origin"], f.stamp_ns * 1e-9)
            self.map = Map(cells, self.resolution, f.info["map_origin"], self.base["footprint_radius_m"])
        if f.info["task"] == "idle" or self.map is None:
            self.task = None
            return None
        now, pose = f.stamp_ns * 1e-9, np.array(f.info["slam_pose"])
        if self.task != f.info["task_id"]:
            self.task = f.info["task_id"]
            self.path, self.planned, self.nothing_left = None, -math.inf, 0
            self.been = []  # frontiers driven to
            self.least, self.since = math.inf, now
        goal = f.info["goal"]
        if now - self.planned >= REPLAN_S:
            self.planned = now
            if goal is not None:
                path = self.map.search(pose[:2], goal)
            else:
                path = self.explore(pose)
                self.nothing_left = 0 if path is not None else self.nothing_left + 1
                if self.nothing_left >= 3:
                    return {"status": "done"}
            self.path = path
        if self.path is None:
            return self.wait(now, math.inf) if goal is not None else None
        left = self.follow_from(pose)
        if left < GOAL_M:
            if goal is not None:
                return self.wait(now, math.dist(self.path[-1], goal))
            self.been.append(self.path[-1])
            self.planned = -math.inf  # the next one
            self.least, self.since = math.inf, now
            return None
        if left < self.least - 0.05 or left > self.least + 1.0:  # nearer, or another way round
            self.least, self.since = left, now
        if now - self.since > STALL_S:
            if goal is not None:
                return {"status": "failed", "reason": "no progress"}
            self.been.append(self.path[-1])
            self.least, self.since = math.inf, now
        return {"command": self.steer(pose, f.info["command"]), "path": self.path[::4].tolist() + [self.path[-1].tolist()]}

    def wait(self, now, short):
        """At the end of a path that stops `short` of the goal: someone may be standing in the way."""
        if short > THERE_M and now - self.since < STALL_S:
            return None
        if short < NEAR_M:
            return {"status": "done"}
        return {"status": "failed", "reason": "no way to the goal"}

    def look_down(self, f):
        """Remembers where the depth camera sees something low on the floor."""
        points = f.array("depth")
        if points is None:
            return
        p = points.reshape(-1, 3)
        with np.errstate(invalid="ignore"):  # NaN: no return
            p = p[(p[:, 2] > LOW_M[0]) & (p[:, 2] < LOW_M[1]) & (np.hypot(p[:, 0], p[:, 1]) < LOW_RANGE_M)]
        x, y, yaw = f.info["slam_pose"]
        c, s = math.cos(yaw), math.sin(yaw)
        at = p[:, :2] @ np.array([[c, s], [-s, c]]) + [x, y]
        for cell in np.floor(at / self.resolution).astype(int).tolist():
            self.low[tuple(cell)] = f.stamp_ns * 1e-9

    def with_low(self, cells, origin, now):
        self.low = {cell: t for cell, t in self.low.items() if now - t < LOW_S}
        if not self.low:
            return cells
        cells = cells.copy()
        centre = (np.array(list(self.low)) + 0.5) * self.resolution
        i = np.floor((centre - origin[:2]) / self.resolution).astype(int)
        i = i[((i >= 0) & (i < cells.shape[::-1])).all(1)]
        cells[i[:, 1], i[:, 0]] = 100
        return cells

    def explore(self, pose):
        """A path to the nearest frontier not driven to yet."""
        open_ = self.map.frontiers()
        for p in self.been:
            r, c = self.map.cell(p)
            n = int(0.5 / self.resolution)
            open_[max(r - n, 0):r + n + 1, max(c - n, 0):c + n + 1] = False
        return self.map.search(pose[:2], targets=open_) if open_.any() else None

    def follow_from(self, pose):
        """Drops the part of the path already driven; returns the length left."""
        d = np.linalg.norm(self.path - pose[:2], axis=1)
        self.path = self.path[int(np.argmin(d)):]
        return float(np.linalg.norm(np.diff(self.path, axis=0), axis=1).sum() + d.min())

    def steer(self, pose, command):
        """The dynamic window: of the arcs the base can drive next, the one that ends best."""
        along = np.linalg.norm(self.path - pose[:2], axis=1)
        ahead = np.nonzero(along > LOOKAHEAD_M)[0]
        target = self.path[ahead[0]] if len(ahead) else self.path[-1]
        bearing = wrap(math.atan2(*(target - pose[:2])[::-1]) - pose[2])
        turn = float(np.clip(2.5 * bearing, -self.base["max_turn_rad_s"], self.base["max_turn_rad_s"]))
        if abs(bearing) > TURN_FIRST_RAD:
            return 0.0, turn
        v0, w0 = command
        reach_v, reach_w = 0.3 * self.base["max_accel_m_s2"], 0.3 * self.base["max_turn_accel_rad_s2"]
        v = np.linspace(max(0.0, v0 - reach_v), min(self.base["max_speed_m_s"], v0 + reach_v), 7)
        w = np.linspace(max(-self.base["max_turn_rad_s"], w0 - reach_w), min(self.base["max_turn_rad_s"], w0 + reach_w), 21)
        v, w = (a.ravel() for a in np.meshgrid(v, w))
        t = np.linspace(0.1, HORIZON_S, 12)[:, None]
        half = w * t / 2
        chord = v * t * np.sinc(half / np.pi)
        arcs = np.stack([pose[0] + chord * np.cos(pose[2] + half), pose[1] + chord * np.sin(pose[2] + half)], -1)
        clearance = self.map.clearance_at(arcs).min(0) - self.base["footprint_radius_m"]
        off = np.linalg.norm(arcs - target, axis=-1)
        end = arcs[-1]
        aim = np.arctan2(target[1] - end[:, 1], target[0] - end[:, 0]) - (pose[2] + w * HORIZON_S)
        near = off.min(0) < 0.1  # drives through it: where it looks at the end does not matter
        cost = off.min(0) + 0.5 * off[-1] + np.where(near, 0, 0.15 * np.abs((aim + np.pi) % (2 * np.pi) - np.pi))
        cost += 0.8 * np.clip(0.25 - clearance, 0, None) + 0.01 * np.abs(w)
        # Closer than it may be, but not getting closer, is a way out.
        here = self.map.clearance_at(pose[None, :2])[0] - self.base["footprint_radius_m"]
        cost[clearance < min(DWA_MARGIN_M, here - 0.01)] = np.inf
        best = int(np.argmin(cost))
        if not np.isfinite(cost[best]) or v[best] < 0.02:
            return 0.0, turn if abs(bearing) > 0.05 else 0.3
        return v[best], w[best]


if __name__ == "__main__":
    rne_bridge.main(DwaNavigation, "dwa_nav.py", "A small navigation for the browser robot simulator.")
