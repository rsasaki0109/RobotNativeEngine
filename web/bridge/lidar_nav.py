"""A small LiDAR navigation for the bridge: an example to replace with your own.

Takes the Unitree Go2 of web/legged_sim through the house, in numpy alone. It lays
the LiDAR's points out by the robot's odometry, matches the walls to correct that,
maps the height of the ground, and plans with A* over what the robot can step on and
around what it cannot. It tells people by how their points move, and goes around them or
waits. After a fall it finds its place on the map again. Run it, then choose the house in web/legged_sim, press Connect and
click where to go:

    python3 -m pip install numpy
    python3 lidar_nav.py
"""

import copy
import heapq
import math

import numpy as np

import rne_bridge

CELL_M = 0.05
CELLS = (400, 800)  # rows along y and columns along x; the start is in the middle
WALLS_M = (1.0, 1.7)  # heights at which there is nothing but walls
WALL_SIGMA_M = 0.1  # how blurred the map of the walls is that it searches its place on
PIECE_M, ALONG_M, OFF_M = 0.1, 0.15, (0.15, 0.05)  # pieces of a wall lie so far apart; a point is so near to its piece, along and off the wall
HALF_M, SLIPPED_M, FITS_WELL = 0.02, 0.1, 0.7  # a point so far off counts half; where few fit, it starts again with more
FACE_M, FACE_POINTS, FLAT, LOOKS = 0.15, 5, 0.1, 30  # what tells where a wall runs, and after so many looks it stays there
WAYS, WALLED, CHANGES = 72, 0.25, 5  # which so many scans in a row have to tell: of so many directions, walls stand in this share at least, or it is in the open
SCAN_POINTS, LEAST_ON_WALLS, HOLD = 400, 20, np.array([2.0, 2.0, 5.0])  # HOLD keeps it near the odometry's pose
KEYFRAME = (0.25, 0.2, 2.0)  # a scan is matched after so many metres, radians or seconds
GROUND_RANGE_M = 4.0  # how far off heights are taken
MOST_CERTAIN = 1.7e5  # 1/m^2, so that a height keeps following
STEP_WAY, SHADOW_WAY = 4, 7  # cells within which a rise is a step, and over unseen ground
SURE_STEP_M = 0.16  # lower ones may be noise, and need others beside them
ROUGH_STEP_M = 0.045  # a detour is worth it to avoid higher steps...
CAREFUL = (0.06, 0.4)  # ...and over steps higher than this it goes no faster than that
CLEAR_M, ROOM_M = 0.27, 0.6  # its middle keeps this far from walls, and rather this far
UNKNOWN_COST, ROUGH_COST = 0.6, 0.4  # on top of 1 for each metre
AVOID_COST = 2.0, 1.0  # of small things to walk around

# In the open, without walls, it goes by the ground.
STEEPEST, GENTLE, SLOPE_COST = 0.43, 0.14, 1.35  # rise over run: closed from there on, free up to there, and what is in between costs
SLOPE_WAY, GAP_WAY, DROP_M, DOUBT = 4, 40, 0.1, 1.5  # over so many cells each way; across so many not seen, from so much on; so many sigma may be noise
OPEN_M_S, SLOPE_M_S = 0.7, 0.5  # the most it goes there, and on a slope
SIDE, LAID_OFF_M = 1.5, 0.05  # steeper is the side of something; a point so far off, and this times the rise, is of something else
STILL_RAD_S, STILL_S, SLIDES_RAD_S = 0.1, 0.3, 0.009  # its joints turn no faster while it stands; so long tells the gyro's bias; so far off it slides
LAID_POINTS, LAID_HOLD = 150, np.array([0, 20.0, 20.0, 25.0, 25.0, 30.0])  # it needs so many; keeps the lean, the place and the heading

PLAN_S = 1.0
LOOKAHEAD_M = 0.45
GOAL_M = 0.15
NUDGE_M = 0.35  # how far a goal too near to something is moved
MAX_LEFT_M_S, MAX_TURN_RAD_S = 0.2, 0.8
NO_WAY_S, STALL_S = 4.0, 15.0  # it gives up after so long without a way, or getting no nearer

# People, and whatever else moves: groups of points that stand apart and are seen to move.
FRAME_S = 0.1
UPRIGHT_M = 0.25  # what is so much higher than the ground is not ground
SEEN_M = 6.0  # it looks for them this near
GROUP_CELL_M, GROUP_GAP = 0.1, 3  # points so many cells apart belong together
WIDE_M, HIGH_M = 0.8, 0.4  # one is no wider than this, and at least so high
LEAST_POINTS = 8
MOVED_M, PROVE_S, REST_S = 0.3, 1.0, 8.0  # it has to move so far within PROVE_S, and again within REST_S
MEMORY_S = 1.5  # out of sight, it is remembered for so long
GONE_FRAMES = 5  # what only ground was seen through so often is gone from the map
KEEP_CLEAR_M, KEEP_ROOM_M, KEEP_COST = 0.55, 1.0, 1.5  # the way keeps this far, and rather this far, from them
STOP_M, STOP_S = 0.7, 2.0  # it slows or stops for whoever would come this near within this time
AMONG_PLAN_S = 0.5  # with someone around it plans this often...
WORTH_M = 3.0  # ...and waits rather than walk so much further
STEEP_STEP_M = 0.08  # on higher steps it always waits
PATIENCE_S = 45.0  # with someone around, it takes this much longer before it gives up

# After a fall in the open it searches its place by the ground: so far around, and closer at so many places.
SEARCH_M, PLACES, LEAST_KNOWN = 3.0, 12, 40  # with so many points on known ground at least
SIDE_RANGE_M, EVEN_M, SIDE_M, SIDE_STEP_M = 6.0, 0.09, 0.15, 0.25  # what tells even ground from the side of something, seen and on the map
MOST_OFF_M, NOT_KNOWN_M, NO_SIDE_M, TURNED_M = 0.1, 0.012, 0.06, 0.0005  # how badly a point fits: at most, on unknown ground, a side on even ground; and 0.02 rad
KNOWS_AGAIN, FACING_RAD, MOST_LOST_S = 0.4, 0.2, 20.0  # with less of the ground known it looks all around, once it faces as before, but no longer than so
AGAIN_S, SURE, MOST_LOOKS = 3.0, 3, 8  # then it looks again every so often, until it was right so many times, or looked so often
ELSEWHERE_M, BETTER = 0.15, 0.8  # it was wrong if it fits so far away so much better

# After a fall.
TIPS_COS = 0.92  # leaning further than this it slides, and nothing is mapped
LOOK_FRAMES = 5  # it looks around for so many frames before it searches its place
FITS = 0.8  # if the walls fit less well than this, it searches on
SEARCHES = (1.0, 0.8), (2.0, 0.8), (2.0, math.pi)  # so far around where it fell (m), and around how it faced (rad)
ANEW_M = 1.5  # it maps the ground anew this near
BODY_M = 0.3  # height of a standing body above the ground...
UNDER_M = 0.25  # ...which is this far around its middle, at least
GET_OUT_M = 0.6  # how far it goes back to where there is room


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
    """The walls as a blurred picture, to search a scan in it (as Hector SLAM does)."""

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

    def fit(self, xy, pose):
        """How well the points `xy` lie on the walls at `pose`, from 0 to 1."""
        r, c = (np.floor(v).astype(int) for v in cells_of(move(pose, xy)))
        inside = (r >= 0) & (c >= 0) & (r < CELLS[0]) & (c < CELLS[1])
        return self.field[r[inside], c[inside]].sum() / len(xy)

    def search(self, xy, pose, within, turns):
        """The pose up to `within` metres and `turns` radians around `pose` where the points `xy` fit best, and how well."""
        some = xy[::len(xy) // 200 + 1]
        steps = np.arange(-within, within + 0.05, 0.1) + 1e-9
        dr, dc = (v.ravel()[:, None] for v in np.meshgrid(steps / CELL_M, steps / CELL_M, indexing="ij"))
        best = -1, None
        for turn in np.arange(-turns, turns + 0.01, 0.05):
            r, c = cells_of(move([*pose[:2], pose[2] + turn], some))
            r, c = np.floor(r + dr).astype(int), np.floor(c + dc).astype(int)
            fits = self.field[np.clip(r, 0, CELLS[0] - 1), np.clip(c, 0, CELLS[1] - 1)].sum(1)
            i = fits.argmax()
            if fits[i] > best[0]:
                best = fits[i], [pose[0] + dc[i, 0] * CELL_M, pose[1] + dr[i, 0] * CELL_M, pose[2] + turn]
        at = self.match(xy, best[1])
        return at, self.fit(xy, at)

    def add(self, xy):
        r, c = (np.floor(v).astype(int) for v in cells_of(xy))
        for dr, dc, value in self.stamp:
            i, j = np.clip(r + dr, 0, CELLS[0] - 1), np.clip(c + dc, 0, CELLS[1] - 1)
            self.field[i, j] = np.maximum(self.field[i, j], value)


class Faces:
    """The faces of the walls, to millimetres: pieces that stay where they were first seen, averaged over the first
    looks. Back there, it is where it was before, whatever errors added up on the way."""

    def __init__(self):
        self.at, self.normal = np.zeros((0, 2)), np.zeros((0, 2))
        self.looks = np.zeros(0)

    def pairs(self, at):
        """Which of the points `at` are near which pieces."""
        x, y = (np.abs(at[:, i, None] - self.at[:, i]) < ALONG_M + 0.15 for i in (0, 1))
        return np.nonzero(x & y)

    def nearest(self, at, eye, pairs, off_m):
        """Of the points `at` seen from `eye` those on a piece, that piece, and how far before it they are."""
        i, k = pairs
        way = at[i] - self.at[k]
        off = (way * self.normal[k]).sum(1)
        along = (way ** 2).sum(1) - off ** 2
        fits = (np.abs(off) < off_m) & (along < ALONG_M ** 2) & (((eye - at[i]) * self.normal[k]).sum(1) > 0)
        i, k, off, along = i[fits], k[fits], off[fits], along[fits]
        order = np.lexsort((along, i))
        i, first = np.unique(i[order], return_index=True)
        return i, k[order][first], off[order][first]

    def place(self, xy, guess):
        """The pose near `guess` at which the points `xy` lie on the walls, or `guess` if it sees too little of them."""
        some = xy[::len(xy) // SCAN_POINTS + 1]
        found, fits = self.fit(some, guess, HALF_M)
        if fits < FITS_WELL:
            # It may have slipped.
            other, more = self.fit(some, guess, SLIPPED_M)
            if more > fits:
                found = other
        return found

    def fit(self, xy, guess, first_m):
        pose = guess = np.array(guess, float)
        pairs = self.pairs(move(pose, xy))
        for share in np.linspace(0, 1, 8):
            at = move(pose, xy)
            i, k, off = self.nearest(at, pose[:2], pairs, OFF_M[0] + (OFF_M[1] - OFF_M[0]) * share)
            if len(i) < LEAST_ON_WALLS:
                return guess, 0
            arm, normal = at[i] - pose[:2], self.normal[k]
            row = np.column_stack([normal, normal[:, 1] * arm[:, 0] - normal[:, 0] * arm[:, 1]])
            weight = 1 / (1 + (off / (first_m + (HALF_M - first_m) * share)) ** 2)
            pose = pose + np.linalg.solve(row.T @ (row * weight[:, None]) + np.diag(HOLD), -row.T @ (off * weight) - HOLD * (pose - guess))
        _, _, off = self.nearest(move(pose, xy), pose[:2], pairs, OFF_M[0])
        return pose, (1 / (1 + (off / HALF_M) ** 2)).sum() / max(len(off), 1)

    def add(self, xy, pose):
        """Takes in the points `xy` seen from `pose`."""
        at, eye = move(pose, xy), np.asarray(pose[:2])
        i, k, off = self.nearest(at, eye, self.pairs(at), OFF_M[1])
        n = np.bincount(k, minlength=len(self.at)) * (self.looks < LOOKS)
        self.looks += n
        self.at += (np.bincount(k, off, len(self.at)) * (n > 0) / np.maximum(self.looks, 1))[:, None] * self.normal
        new = np.ones(len(at), bool)
        new[i] = ((at[i] - self.at[k]) ** 2).sum(1) > PIECE_M ** 2
        some = at[new]
        _, first = np.unique(np.floor(some / PIECE_M).astype(int) @ [4096, 1], return_index=True)
        some = some[first]
        near = ((some[:, None] - at) ** 2).sum(2) < FACE_M ** 2
        enough = near.sum(1) >= FACE_POINTS
        some, near = some[enough], near[enough].astype(float)
        if not len(some):
            return
        count = near.sum(1)
        middle = near @ at / count[:, None]
        xx, yy, both = (near @ (at[:, a] * at[:, b]) / count - middle[:, a] * middle[:, b] for a, b in ((0, 0), (1, 1), (0, 1)))
        mean, spread = (xx + yy) / 2, np.hypot((xx - yy) / 2, both)
        flat = mean - spread < FLAT * (mean + spread)
        angle = np.arctan2(2 * both, xx - yy) / 2
        normal = np.column_stack([-np.sin(angle), np.cos(angle)])
        normal *= np.where(((eye - middle) * normal).sum(1) < 0, -1, 1)[:, None]
        some -= (((some - middle) * normal).sum(1))[:, None] * normal
        # Not once more what it knows.
        close = ((some[:, None] - self.at) ** 2).sum(2) < PIECE_M ** 2
        flat &= ~(close & (normal @ self.normal.T > 0.7)).any(1)
        self.at, self.normal = np.vstack([self.at, some[flat]]), np.vstack([self.normal, normal[flat]])
        self.looks = np.append(self.looks, np.full(flat.sum(), float(FACE_POINTS)))


class Ground:
    """The height of the ground in each cell, with its inverse variance (0: not seen)."""

    def __init__(self):
        self.height = np.zeros(CELLS)
        self.certain = np.zeros(CELLS)
        self.count = np.zeros(CELLS, int)
        self.lower = np.zeros(CELLS, int)  # frames in which only something lower was seen
        self.lift = 0.0  # of the map above the odometry, whose height drifts

    def lay(self, points, pose, lift, hold=LAID_HOLD):
        """Lays a frame's points [n, 3] of the map on the slopes of the ground: how it has to move, or None.

        That is up at the robot, up per metre along x and y, along x and y, and to the left around it."""
        off = points[:, :2] - pose[:2]
        away = np.hypot(*off.T)
        near = away < GROUND_RANGE_M
        off, z, away = off[near], points[near, 2] + lift, away[near]
        moved = np.zeros(6)
        for _ in range(2):
            at = np.column_stack([move(moved[3:], off), z + moved[0] + off @ moved[1:3]])
            row, column = cells_of(at[:, :2] + pose[:2])
            r, c = (np.clip(np.floor(v).astype(int), 2, n - 3) for v, n in zip((row, column), CELLS))
            known = np.minimum.reduce([self.count[r + i, c + j] for i, j in ((0, 0), (2, 0), (-2, 0), (0, 2), (0, -2))]) >= 5
            r, c, at, sigma = r[known], c[known], at[known], 0.01 + 0.015 * away[known]
            rise = np.column_stack([self.height[r, c + 2] - self.height[r, c - 2], self.height[r + 2, c] - self.height[r - 2, c]]) / (4 * CELL_M)
            within = np.column_stack([column[known] - c, row[known] - r]) - 0.5
            gap = self.height[r, c] + (rise * within).sum(1) * CELL_M - at[:, 2]
            steep = np.hypot(*rise.T)
            use = (steep < SIDE) & (np.abs(gap) < LAID_OFF_M * (1 + steep))
            if use.sum() < LAID_POINTS:
                return None
            x, y = at[:, 0], at[:, 1]
            a = np.column_stack([np.ones(len(at)), x, y, -rise, rise[:, 0] * y - rise[:, 1] * x])[use]
            w = ((0.01 / sigma) ** 2 / (1 + steep ** 2))[use, None]
            moved += np.linalg.solve(a.T @ (a * w) + np.diag(hold), a.T @ (gap[use, None] * w)[:, 0] - hold * moved)
        return moved

    def find(self, points, near):
        """Where near a pose the points [n, 3] of the body's level frame fit best on the ground, and on what stands there.

        That pose, the lift there, the share of the points on known ground, and how badly they fit there and at `near`."""
        even, sides = squares_of(points)
        if len(even) < LAID_POINTS:
            return None
        steps = np.pad(steps_of(self.height, self.count >= 2) > SIDE_STEP_M, 1)
        side = (steps[1:-1, 1:-1] | steps[2:, 1:-1] | steps[:-2, 1:-1] | steps[1:-1, 2:] | steps[1:-1, :-2]).ravel()
        height = np.where(self.count >= 5, self.height, np.nan).ravel()
        seen = (self.count >= 2).ravel()

        def cells(poses, xy):
            c, s = np.cos(poses[:, 2:]), np.sin(poses[:, 2:])
            x, y = poses[:, :1] + c * xy[:, 0] - s * xy[:, 1], poses[:, 1:2] + s * xy[:, 0] + c * xy[:, 1]
            row, column = (np.clip((v / CELL_M + n / 2).astype(int), 0, n - 1) for v, n in ((y, CELLS[0]), (x, CELLS[1])))
            return row * CELLS[1] + column

        def fit(poses, every=1, plane=(0, 0)):
            ground, stands = even[::every], sides[::every]
            off = height[cells(poses, ground[:, :2])] - ground[:, 2] - ground[:, :2] @ plane
            known = (~np.isnan(off)).sum(1)
            lift = np.sort(off, 1)[np.arange(len(off)), known // 2]  # those not known come last
            bad = np.where(np.isnan(off), NOT_KNOWN_M, np.minimum(np.abs(off - lift[:, None]), MOST_OFF_M)).sum(1)
            at = cells(poses, stands[:, :2])
            bad += np.where(seen[at], np.where(side[at], 0, NO_SIDE_M), NOT_KNOWN_M).sum(1)
            turned = ((poses[:, 2] - near[2]) / 0.02) ** 2 * TURNED_M
            return np.where(known * every < LEAST_KNOWN, np.inf, bad / (len(ground) + len(stands)) + turned), lift, known / len(ground)

        def closer(pose):
            """Lays it on the slopes there."""
            pose, lift, plane = pose.copy(), fit(pose[None])[1][0], np.zeros(2)
            for _ in range(4):
                moved = None if np.isnan(lift) else self.lay(np.column_stack([move(pose, even[:, :2]), even[:, 2]]), pose, lift, LAID_HOLD / 20)
                if moved is None:
                    break
                pose, lift = pose + moved[3:], lift + moved[0]
                plane = move([0, 0, -pose[2]], moved[None, 1:3])[0]
            (bad,), (lift,), (known,) = fit(pose[None], plane=plane)
            return bad, pose, lift, known

        reach = np.arange(-SEARCH_M, SEARCH_M + 1e-6, 0.12)
        tries = np.stack(np.meshgrid(reach, reach, np.arange(-2, 3) * 0.05), -1).reshape(-1, 3) + near
        bad = fit(tries, 3)[0]
        places = []
        for i in np.argsort(bad):
            if len(places) == PLACES or bad[i] == np.inf:
                break
            if all(math.dist(tries[i, :2], place[:2]) > 0.25 for place in places):
                places.append(tries[i])
        here = closer(np.array(near))
        best = min([here, *map(closer, places)], key=lambda found: found[0])
        return None if best[0] == np.inf else (*best[1:], best[0], here[0])

    def add(self, points, here, level=True):
        """Takes in points [n, 3] of the map, laid on what is there if they are to be made `level`."""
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
        if level and known.sum() >= 100:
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
        # Where only the ground is seen now, whatever stood there is gone.
        top = np.full(len(cell), -np.inf)
        np.maximum.at(top, back, z)
        lower = self.lower.reshape(-1)
        lower[cell] = np.where(top < height[cell] - 0.15, lower[cell] + 1, 0)
        gone = lower[cell] >= GONE_FRAMES
        height[cell[gone]], certain[cell[gone]], count[cell[gone]], lower[cell[gone]] = top[gone], 1e4, 2, 0

    def upright(self, points, here, feet):
        """Which points [n, 3] of the map stand up from the ground, and whether the map has them there."""
        r, c = (np.clip(np.floor(v).astype(int), 1, n - 2) for v, n in zip(cells_of(points[:, :2]), CELLS))
        z = points[:, 2] + self.lift
        known = self.count[r, c] >= 3
        ground = np.where(known, np.minimum(self.height[r, c], feet + UPRIGHT_M), feet)
        up = (z - ground > UPRIGHT_M) & (np.hypot(*(points[:, :2] - here).T) < SEEN_M)
        mapped = np.zeros(len(points), bool)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                i, j = r + dr, c + dc
                mapped |= (self.count[i, j] > 0) & (z - self.height[i, j] <= UPRIGHT_M)
        return up, mapped & known

    def settle(self, points, here, feet):
        """Takes the lift anew from points [n, 3] of the map around the robot, whose feet are at `feet`."""
        r, c = (np.clip(np.floor(v).astype(int), 0, n - 1) for v, n in zip(cells_of(points[:, :2]), CELLS))
        # Only where it is flat: a little off, they would be laid on the walls.
        flat = steps_of(self.height, self.count >= 2) < ROUGH_STEP_M
        use = (np.hypot(*(points[:, :2] - here).T) < 2) & (np.abs(points[:, 2] - feet) < UPRIGHT_M) & (self.count[r, c] >= 5) & flat[r, c]
        if use.sum() >= 50:
            self.lift = np.median(self.height[r, c][use] - points[use, 2])

    def forget(self, here, least, most=math.inf):
        """Makes the ground from `least` to `most` metres away unknown, to look at it again."""
        rows, columns = np.ogrid[:CELLS[0], :CELLS[1]]
        x, y = (columns + 0.5 - CELLS[1] / 2) * CELL_M, (rows + 0.5 - CELLS[0] / 2) * CELL_M
        away = np.hypot(x - here[0], y - here[1])
        gone = (away >= least) & (away < most)
        self.certain[gone], self.count[gone], self.lower[gone] = 0, 0, 0
        return away


class Mover:
    def __init__(self, at, now, mapped):
        self.at, self.velocity, self.seen = at, np.zeros(2), now
        self.stood_at, self.since = at, -math.inf if mapped else now  # where it stood last, since when
        self.moved = False

    def found(self, at, now):
        off = at - self.at
        self.at = self.at + 0.4 * off
        velocity = self.velocity + 0.08 / FRAME_S * off
        self.velocity = velocity * min(1, 1.2 / max(1e-9, np.linalg.norm(velocity)))
        self.seen = now
        if math.dist(self.at, self.stood_at) > MOVED_M:
            self.moved, self.stood_at, self.since = True, self.at, now

    def fixed(self, now):
        """Whether it has stood for so long that it is a part of the house."""
        return now - self.since > (REST_S if self.moved else PROVE_S)


class Movers:
    """What moves around the robot, followed from frame to frame."""

    def __init__(self):
        self.all = []
        self.around = []  # those that are not a part of the house

    def see(self, points, mapped, now):
        """Takes in upright points [n, 3]; which of them are of something that moves, or may."""
        moves = np.zeros(len(points), bool)
        for m in self.all:
            m.at = m.at + m.velocity * FRAME_S
            if m.moved and not m.fixed(now):  # known to move, so it may be close to a wall
                own = ~mapped & ~moves & (np.hypot(*(points[:, :2] - m.at).T) < 0.45)
                moves |= own
                if own.sum() >= LEAST_POINTS:
                    m.found(points[own, :2].mean(0), now)
        left = np.nonzero(~moves)[0]
        for group in groups_of(points[left, :2]):
            group = left[group]
            if len(group) < LEAST_POINTS:
                moves[group] = True  # too little to tell yet
                continue
            size = np.ptp(points[group], axis=0)
            if size[:2].max() < WIDE_M and size[2] > HIGH_M:
                moves[group] = self.follow(points[group, :2].mean(0), mapped[group].mean() > 0.5, now)
        self.all = [m for m in self.all if now - m.seen < MEMORY_S]
        self.around = [m for m in self.all if not m.fixed(now)]
        return moves

    def follow(self, at, mapped, now):
        near = [m for m in self.all if m.seen < now and math.dist(m.at, at) < 0.5]
        if not near:
            self.all.append(Mover(at, now, mapped))
            return not mapped
        m = min(near, key=lambda m: math.dist(m.at, at))
        if mapped and not m.moved:
            m.stood_at = at  # a part of the house of which more comes into view
        m.found(at, now)
        return not m.fixed(now)

    def meets(self, here, ahead):
        """Whether someone would come too near on the way `ahead`: (time, place) in turn."""
        for m in self.around:
            least = min(STOP_M, math.dist(m.at, here) - 0.02)  # one already near must not get nearer
            if any(math.dist(m.at + m.velocity * t, at) < least for t, at in ahead):
                return True
        return False


def groups_of(xy, cell_m=GROUP_CELL_M, gap=GROUP_GAP):
    """Indices of the points [n, 2] in groups that stand more than `gap` cells apart from each other."""
    cells = {}
    for i, cell in enumerate(map(tuple, np.floor(xy / cell_m).astype(int).tolist())):
        cells.setdefault(cell, []).append(i)
    reach = [(r, c) for r in range(-gap, gap + 1) for c in range(-gap, gap + 1)]
    groups = []
    while cells:
        cell, group = cells.popitem()
        queue = [cell]
        while queue:
            r, c = queue.pop()
            for dr, dc in reach:
                more = cells.pop((r + dr, c + dc), None)
                if more:
                    group += more
                    queue.append((r + dr, c + dc))
        groups.append(np.array(group))
    return groups


def steps_of(height, seen):
    """The highest step at each cell: the rise within STEP_WAY cells, or over a gap in the map."""
    height = height.astype(np.float32)
    steps = np.zeros(height.shape, np.float32)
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


def squares_of(points):
    """What the points [n, 3] show, one for each cell: even ground, and the sides of trees, rocks and hedges."""
    points = points[np.hypot(points[:, 0], points[:, 1]) < SIDE_RANGE_M]
    _, back, count = np.unique(np.floor(points[:, :2] / CELL_M).astype(int) @ [4096, 1], return_inverse=True, return_counts=True)
    mean = np.column_stack([np.bincount(back, v) / count for v in points.T])
    high, low = np.full(len(count), -np.inf), np.full(len(count), np.inf)
    np.maximum.at(high, back, points[:, 2])
    np.minimum.at(low, back, points[:, 2])
    even = mean[(count >= 2) & (high - low < EVEN_M) & (np.hypot(mean[:, 0], mean[:, 1]) < GROUND_RANGE_M)]
    sides = mean[high - low > SIDE_M]
    return even[::math.ceil(len(even) / 600) or 1], sides[::math.ceil(len(sides) / 200) or 1]


def slopes_of(height, certain, count):
    """How steep the ground is at each cell (rise over run), and between the ground seen on both sides of what is not."""
    rise = []
    for h, sure, n in ((height, certain, count), (height.T, certain.T, count.T)):
        far, slope = SLOPE_WAY, np.zeros(h.shape)
        both = (n[:, 2 * far:] >= 2) & (n[:, :-2 * far] >= 2) & (n[:, far:-far] >= 2)
        noise = DOUBT * np.sqrt(1 / np.maximum(sure[:, 2 * far:], 1) + 1 / np.maximum(sure[:, :-2 * far], 1))
        step = np.maximum(np.abs(h[:, 2 * far:] - h[:, :-2 * far]) - noise, 0)
        slope[:, far:-far] = np.where(both, step / (2 * far * CELL_M), 0)
        # Going down it does not see the ground right ahead of its feet.
        x = np.arange(h.shape[1])
        left = np.maximum.accumulate(np.where(n >= 2, x, -1), 1)
        right = np.minimum.accumulate(np.where(n >= 2, x, h.shape[1])[:, ::-1], 1)[:, ::-1]
        between = (n == 0) & (left >= 0) & (right < h.shape[1]) & (right - left <= GAP_WAY)
        rows, columns = np.nonzero(between)
        a, b = left[rows, columns], right[rows, columns]
        step = np.abs(h[rows, b] - h[rows, a])
        slope[rows, columns] = np.where(step > DROP_M, step / ((b - a) * CELL_M), 0)
        rise.append(slope)
    return np.hypot(rise[0], rise[1].T)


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


def length_of(way):
    """Length of a way through cells [n, 2], in metres."""
    return np.linalg.norm(np.diff(way, axis=0), axis=1).sum() * CELL_M


def nearest_open(shut, at, reach):
    """The open cell nearest to `at` within `reach` cells, or None."""
    row, column = int(at[0]), int(at[1])
    if not shut[row, column]:
        return row, column
    rows, columns = np.nonzero(~shut)
    d = (rows - at[0]) ** 2 + (columns - at[1]) ** 2
    return (int(rows[d.argmin()]), int(columns[d.argmin()])) if len(d) and d.min() <= reach ** 2 else None


def pocket(shut, at):
    """The open cells that a way leads to from the cell `at`."""
    inside = np.pad(np.zeros_like(shut), 1)
    inside[at[0] + 1, at[1] + 1] = True
    size = 0
    while size < (size := inside.sum()):
        wide = inside | np.roll(inside, 1, 0) | np.roll(inside, -1, 0)
        inside[1:-1, 1:-1] = (wide | np.roll(wide, 1, 1) | np.roll(wide, -1, 1))[1:-1, 1:-1] & ~shut
    return inside[1:-1, 1:-1]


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
        self.walls, self.faces, self.ground, self.movers = Walls(), Faces(), Ground(), Movers()
        self.fix = np.zeros(3)  # the odometry's origin in the map
        self.keyframe = None
        self.last, self.drifted, self.stood = None, 0.0, 0.0  # its last heading and when, how far it turned standing still, and how long
        self.indoors, self.others_seen = None, 0  # and how many scans in a row looked otherwise
        self.looks = None  # what it has seen since it stands again, until it knows where that is
        self.faced, self.fell, self.known_before = 0.0, 0.0, None  # how it faced last, when it fell, and the ground known before

    # Places it rather does not walk over: where on the map, and how near it rather does not come, and better not.
    avoid = ()

    def frame(self, f):
        info, now = f.info, f.stamp_ns * 1e-9
        if info["resets"] != self.resets:
            self.resets = info["resets"]
            self.task = None
            if self.indoors is not None:  # it has a map
                self.looks, self.movers, self.fell = [], Movers(), now
                self.known_before = self.round = self.found = None  # how far it has turned round, and where the ground fits best so far
        odometry, points = f.array("odometry"), self.others(f.array("points"), info)
        turned = rotations(odometry[:, 3:])
        fired = points[:, 3].astype(int)  # with which row of the odometry each point goes
        points = np.einsum("nij,nj->ni", turned[fired], points[:, :3]) + odometry[fired, :3]
        body = np.array([*odometry[-1, :2], math.atan2(turned[-1, 1, 0], turned[-1, 0, 0])])
        self.steady(body, f.array("dq"), now)
        tips = (turned[:, 2, 2] < TIPS_COS).any()
        if self.looks is not None:
            if self.indoors is False:
                if (command := self.look_around(points, body, odometry[-1, 2], tips, now)) is not None:
                    return {"command": command}
            else:
                self.looks.append(points)
                if len(self.looks) < LOOK_FRAMES:
                    return {}
                self.find_itself(np.concatenate(self.looks), body, odometry[-1, 2])
            self.looks = None
        elif tips:
            return {}
        elif self.known_before is not None:
            self.look_back(points, body, now)
        points = points[~self.moving(points, body, odometry[-1, 2], now)]
        self.locate(points, body, now)
        pose = compose(self.fix, body)
        at = np.column_stack([move(self.fix, points[:, :2]), points[:, 2]])
        moved = None if self.indoors else self.ground.lay(at, pose, self.ground.lift)
        if moved is not None:
            off = at[:, :2] - pose[:2]
            at = np.column_stack([move(moved[3:], off) + pose[:2], at[:, 2] + off @ moved[1:3]])
            self.ground.lift += moved[0]
            pose = pose + moved[3:]
            self.fix = compose(pose, inverse(body))
        self.ground.add(at, pose[:2], moved is None)
        self.faced = pose[2]
        return {"pose": pose, **self.go(info, pose, now)}

    def steady(self, body, rates, now):
        """Learns the gyro's bias about the vertical while the robot stands still, and in the open takes it off."""
        if self.last is not None and now > self.last[1]:
            passed = now - self.last[1]
            turned = math.remainder(body[2] - self.last[0], 2 * math.pi)
            still = np.sqrt((rates ** 2).mean()) < STILL_RAD_S
            # On a slope its feet may slide.
            if still and (self.stood < STILL_S or abs(turned / passed - self.drifted / self.stood) < SLIDES_RAD_S):
                self.drifted, self.stood = self.drifted + turned, self.stood + passed
            if self.indoors is False and self.stood >= STILL_S:
                pose = compose(self.fix, body) - [0, 0, self.drifted / self.stood * passed]
                self.fix = compose(pose, inverse(body))
        self.last = body[2], now

    def others(self, points, info):
        """The LiDAR's points [n, 4] that are not of the robot itself, nor of what it carries: all of them."""
        return points

    def find_itself(self, points, body, height):
        """Finds its place on the map after a fall, near where that was: the odometry does not know how it slid."""
        z = points[:, 2] + self.ground.lift
        walls = points[(z > WALLS_M[0]) & (z < WALLS_M[1]), :2]
        if len(walls) >= 50:
            scan = self.walls.thin(move(inverse(body), walls))
            best = 0
            for within, turns in SEARCHES:
                pose, fits = self.walls.search(scan, compose(self.fix, body), within, turns)
                if fits > best:
                    best, found = fits, pose
                if fits > FITS:
                    break
            if best:
                self.fix = compose(found, inverse(body))
        here = compose(self.fix, body)[:2]
        self.ground.settle(np.column_stack([move(self.fix, points[:, :2]), points[:, 2]]), here, height - BODY_M)
        self.map_anew(body, height)

    def map_anew(self, body, height):
        """Forgets the ground around it, where it may have slid."""
        away = self.ground.forget(compose(self.fix, body)[:2], 0, ANEW_M)
        # It does not see the ground it stands on, and would take the top of a box beside it for that.
        under = away < UNDER_M
        self.ground.height[under], self.ground.certain[under], self.ground.count[under] = height + self.ground.lift - BODY_M, 1e4, 2

    def look_around(self, points, body, height, tips, now):
        """After a fall in the open: turns to where it looked before, and if it knows little of the ground there, once round. None when done."""
        if not tips:
            self.looks.append(points)
        in_time = now - self.fell < MOST_LOST_S
        heading = compose(self.fix, body)[2]
        off = math.remainder(self.faced - heading, 2 * math.pi)
        if self.round is not None:
            self.round, self.faced = self.round + max(0, -off), heading
            if self.round < 2 * math.pi and in_time:
                return [0, 0, MAX_TURN_RAD_S]
        elif in_time and (abs(off) > FACING_RAD or len(self.looks) < LOOK_FRAMES):
            return [0, 0, np.clip(2 * off, -MAX_TURN_RAD_S, MAX_TURN_RAD_S)]
        found = self.find_on_ground(self.ground, self.looks, body)
        if found is not None and (self.found is None or found[3] < self.found[1]):
            self.found = compose(found[0], inverse(body)), found[3], found[1]
        if (found is None or found[2] < KNOWS_AGAIN) and self.round is None and in_time:
            self.round = 0.0
            return [0, 0, MAX_TURN_RAD_S]
        self.known_before = copy.deepcopy(self.ground), [], now, 0, 0  # the seen since, since when, how often it looked, how often it was right
        if self.found is not None:
            self.fix, _, self.ground.lift = self.found
        self.map_anew(body, height)
        return None

    def look_back(self, points, body, now):
        """Whether what it has seen since fits better elsewhere on the ground known before the fall: then it is there."""
        ground, seen, since, looks, right = self.known_before
        seen.append(points[::2])
        if now - since < AGAIN_S:
            return
        found = self.find_on_ground(ground, seen, body)
        if found is not None and found[2] > KNOWS_AGAIN:
            pose, lift, _, bad, here = found
            away = math.dist(pose[:2], compose(self.fix, body)[:2])
            if away > ELSEWHERE_M and bad < BETTER * here:
                self.fix, self.ground, right, self.task = compose(pose, inverse(body)), copy.deepcopy(ground), 0, None
                self.ground.lift = lift
            elif away < ELSEWHERE_M:
                right += 1
        self.known_before = (ground, [], now, looks + 1, right) if looks + 1 < MOST_LOOKS and right < SURE else None

    def find_on_ground(self, ground, seen, body):
        points = np.concatenate(seen) if seen else np.zeros((0, 3))
        return ground.find(np.column_stack([move(inverse(body), points[:, :2]), points[:, 2]]), compose(self.fix, body))

    def moving(self, points, body, height, now):
        """Which of the points are of people, or whatever else moves."""
        pose = compose(self.fix, body)
        at = np.column_stack([move(self.fix, points[:, :2]), points[:, 2]])
        up, mapped = self.ground.upright(at, pose[:2], height + self.ground.lift - 0.3)
        moving = up.copy()
        moving[up] = self.movers.see(at[up], mapped[up], now)
        for m in self.movers.around:  # their feet are not the ground either
            moving |= np.hypot(*(at[:, :2] - m.at).T) < 0.4
        return moving

    def locate(self, points, body, now):
        """Corrects the odometry by the walls."""
        if self.keyframe is not None:
            last, at = self.keyframe
            moved = compose(inverse(last), body)
            if math.hypot(*moved[:2]) < KEYFRAME[0] and abs(moved[2]) < KEYFRAME[1] and now - at < KEYFRAME[2]:
                return
        z = points[:, 2] + self.ground.lift
        walls = points[(z > WALLS_M[0]) & (z < WALLS_M[1]), :2]
        # Around the body, so that a turn does not swing the scan about the odometry's far origin.
        scan = move(inverse(body), walls)
        thin, pose = self.walls.thin(scan), compose(self.fix, body)
        ways = np.arctan2(*scan.T[::-1]) * WAYS / (2 * math.pi)
        walled = len(np.unique(np.floor(ways))) >= WALLED * WAYS
        self.others_seen = 0 if walled == self.indoors else self.others_seen + 1
        if self.indoors is None or self.others_seen >= CHANGES:
            self.indoors, self.others_seen = walled, 0
        if len(walls) < 50:
            return
        if self.indoors:
            pose = self.faces.place(scan, pose)
            self.faces.add(scan, pose)
            self.fix = compose(pose, inverse(body))
        self.walls.add(move(pose, thin))
        self.keyframe = body, now

    def go(self, info, pose, now):
        if info["task"] != "goto":
            return {}
        if self.task != info["task_id"]:
            self.task = info["task_id"]
            self.path, self.planned = None, -math.inf
            self.no_way_since, self.looked_again = None, False
            self.least, self.since, self.detours, self.waited = math.inf, now, 0, 0.0
        among = bool(self.movers.around)
        if now - self.planned >= (AMONG_PLAN_S if among else PLAN_S) - 1e-6:
            self.planned = now
            steep = self.path is not None and self.step_near(self.path, *self.along(pose)) > STEEP_STEP_M
            self.path = self.plan(pose, np.array(info["goal"]), steep)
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
        nearest, along = self.along(pose)
        if among and self.waited < PATIENCE_S:
            self.waited += FRAME_S
            self.since += FRAME_S
        if along[-1] < self.least - 0.05 or (along[-1] > self.least + 1 and self.detours < 6):
            self.detours += along[-1] > self.least
            self.least, self.since, self.waited = along[-1], now, 0.0
        elif now - self.since > STALL_S:
            return {"status": "failed", "reason": "no progress"}
        aim = path[min(np.searchsorted(along, LOOKAHEAD_M), len(path) - 1)]
        off = math.remainder(math.atan2(*(aim - pose[:2])[::-1]) - pose[2], 2 * math.pi)
        speed = min(info["speed"], 0.15 + 0.8 * math.dist(path[-1], pose[:2]))
        if self.step_near(path, nearest, along) > CAREFUL[0]:
            speed = min(speed, CAREFUL[1])
        if not self.indoors:
            slope = self.path_slopes[(along > -0.35) & (along < 0.65)].max(initial=0)
            speed = min(speed, SLOPE_M_S if slope > GENTLE else OPEN_M_S)
        for share in (1, 0.5, 0):
            times = np.linspace(STOP_S / 8, STOP_S, 8)
            places = path[np.minimum(np.searchsorted(along, share * speed * times), len(path) - 1)]
            if share == 0:
                return {"command": [0, 0, 0], "path": path[nearest:]}
            if not self.movers.meets(pose[:2], list(zip(times, places))):
                break
        speed *= share
        # It turns on the spot first if the way leads elsewhere.
        forward = speed * max(0, 2 * math.cos(off) - 1)
        left = np.clip(speed * math.sin(off), -MAX_LEFT_M_S, MAX_LEFT_M_S) * max(0, math.cos(off))
        turn = np.clip(2 * off, -MAX_TURN_RAD_S, MAX_TURN_RAD_S)
        return {"command": [forward, left, turn], "path": path[nearest:]}

    def along(self, pose):
        """The point of the path nearest to the body, and how far along from there each one is."""
        nearest = int(np.linalg.norm(self.path - pose[:2], axis=1).argmin())
        along = np.concatenate([[0], np.linalg.norm(np.diff(self.path, axis=0), axis=1).cumsum()])
        return nearest, along - along[nearest]

    def step_near(self, path, nearest, along):
        """The highest step under the hind feet, the body and what comes next."""
        return self.path_steps[(along > -0.35) & (along < 0.65)].max(initial=0)

    def plan(self, pose, goal, steep):
        """A path (points of the map) to the goal, around whoever moves unless it is `steep`, or None."""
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
        slopes = np.zeros(steps.shape)
        if not self.indoors:
            slopes = slopes_of(self.ground.height[part], self.ground.certain[part], self.ground.count[part])
            blocked |= slopes > STEEPEST
        away = distances(blocked, int(ROOM_M / CELL_M) + 1) * CELL_M
        cost = 1 + 2 * np.clip((ROOM_M - away) / (ROOM_M - CLEAR_M), 0, 1) ** 2
        cost += UNKNOWN_COST * ~seen[part] + ROUGH_COST * (steps > ROUGH_STEP_M)
        cost += SLOPE_COST * np.clip((slopes - GENTLE) / (STEEPEST - GENTLE), 0, 1)
        for at, clear, room in self.avoid:
            r, c = np.array(cells_of(np.array([at])))[:, 0] - low
            rows, columns = np.ogrid[:cost.shape[0], :cost.shape[1]]
            off = np.hypot(rows + 0.5 - r, columns + 0.5 - c) * CELL_M
            cost += AVOID_COST[0] * (off < clear) + AVOID_COST[1] * (off < room)
        # A* over cells of twice the size.
        fours = lambda v: v.reshape(v.shape[0] // 2, 2, -1, 2)
        cost, shut = fours(cost).max((1, 3)), fours(away).mean((1, 3)) < CLEAR_M
        at = self.way(cost, shut, ends)
        if self.movers.around and not steep:
            # Around where they are, and will be in a second, if they are on the way.
            rows, columns = np.ogrid[:cost.shape[0], :cost.shape[1]]
            near = np.full(cost.shape, np.inf)
            for m in self.movers.around:
                for ahead in (0, 0.5, 1):
                    r, c = (np.array(cells_of((m.at + m.velocity * ahead)[None]))[:, 0] - low) / 2
                    near = np.minimum(near, np.hypot(rows + 0.5 - r, columns + 0.5 - c) * 2 * CELL_M)
            if at is None or near[tuple((at // 2).astype(int).T)].min() < KEEP_ROOM_M:
                around = self.way(cost + KEEP_COST * (near < KEEP_ROOM_M), shut | (near < KEEP_CLEAR_M), ends)
                # Rather than far around someone, it goes straight there and waits.
                if around is not None and (at is None or length_of(around) < length_of(at) + WORTH_M):
                    at = around
        if at is None:
            return None
        self.path_steps, self.path_slopes = (v[tuple(at.astype(int).T)] for v in (steps, slopes))
        return (at + low - np.array(CELLS) / 2)[:, ::-1] * CELL_M

    def way(self, cost, shut, ends):
        """The cheapest way between the `ends`, or from and to the nearest open places, or None."""
        start, end = (nearest_open(shut, at // 2, reach / CELL_M / 2) for at, reach in zip(ends, (GET_OUT_M, NUDGE_M)))
        way = None
        while start and end and (way := search(cost, shut, start, end)) is None:
            # Between furniture it may stand in a pocket, and the way starts beyond.
            shut = shut | pocket(shut, start)
            start = nearest_open(shut, ends[0] // 2, GET_OUT_M / CELL_M / 2)
        if way is None:
            return None
        return np.concatenate([way * 2 + 1.0, ends[1:]] if end == tuple(ends[1] // 2) else [way * 2 + 1.0])


if __name__ == "__main__":
    rne_bridge.main(LidarNavigation, "lidar_nav", __doc__.splitlines()[0])
