"""Gives the film's people a reason: where they are going, or why they stand.

Those who walk have a way out of the square in mind and take the shortest way there
round walls, trunks and posts, alone or in twos, giving way to each other and to the
robot in good time. Those who stand talk face to face, or wait with a phone by a wall,
a trunk or a post; nobody stands alone in the open. Near the robot some look at it.
Everything here is plain numpy: seconds, metres, one row per frame.
"""

import math

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

CELL_M = 0.3
FPS = 30
WARM_S = 12.0


class Ground:
    """Where one can walk, and the shortest way to each goal."""

    def __init__(self, blocked, low, start):
        self.low, self.blocked = np.asarray(low, float), blocked
        label, _ = ndimage.label(~blocked)
        near = np.argwhere(~blocked)
        home = near[np.hypot(*(near - self.cell(start)).T).argmin()]
        self.open = label == label[tuple(home)]
        self.room = ndimage.distance_transform_edt(self.open) * CELL_M
        self.away = np.stack(np.gradient(self.room, CELL_M), -1)

    def cell(self, at):
        c = ((np.asarray(at) - self.low) / CELL_M).astype(int)
        return np.clip(c, 0, np.array(self.blocked.shape) - 1)

    def look_up(self, table, at):
        return table[tuple(self.cell(at).T)]

    def ways_to(self, goals, still, lane):
        """For every goal, the unit vector to walk along from each cell: round who
        stands, and rather along the pavement at `lane`."""
        nx, ny = self.open.shape
        n = np.arange(nx * ny).reshape(nx, ny)
        # Close to a wall is a longer way: people keep half a metre and more from it.
        cost = 1 + 3 * np.exp(-self.room / 0.45)
        taken = np.ones(self.open.shape, bool)
        taken[tuple(self.cell(still).T)] = False
        cost += 12 * np.exp(-((ndimage.distance_transform_edt(taken) * CELL_M / 0.7) ** 2))
        far = np.ones(self.open.shape, bool)
        far[tuple(self.cell(lane).T)] = False
        far = ndimage.distance_transform_edt(far) * CELL_M
        cost *= 1 - 0.65 * np.exp(-((far / 3.5) ** 2))
        rows, cols, data = [], [], []
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            a = (slice(0, nx - dx), slice(max(-dy, 0), ny - max(dy, 0)))
            b = (slice(dx, nx), slice(max(dy, 0), ny + min(dy, 0)))
            ok = self.open[a] & self.open[b]
            rows.append(n[a][ok])
            cols.append(n[b][ok])
            data.append(math.hypot(dx, dy) * 0.5 * (cost[a] + cost[b])[ok])
        r, c, d = (np.concatenate(v) for v in (rows, cols, data))
        graph = coo_matrix((d, (r, c)), (nx * ny, nx * ny)).tocsr()
        far = dijkstra(graph, False, [n[tuple(self.cell(g))] for g in goals])
        out = []
        for f in far.reshape(-1, nx, ny):
            f = np.where(np.isfinite(f), f, np.nan)
            f = np.where(np.isnan(f), np.nanmax(f), f)
            g = -np.stack(np.gradient(ndimage.gaussian_filter(f, 1.5)), -1)
            out.append(g / np.maximum(np.linalg.norm(g, axis=-1, keepdims=True), 1e-9))
        return np.array(out)


def goals_of(ground, middle, count=8):
    """The ways out: in each direction the farthest place one can walk to."""
    cells = np.argwhere(ground.open & (ground.room > 1.2))
    # Far enough out to be gone from the picture on arrival.
    at = ground.low + (cells + 0.5) * CELL_M - middle
    far, way = np.hypot(*at.T), np.arctan2(at[:, 1], at[:, 0])
    out = []
    for a in np.arange(count) * 2 * math.pi / count - math.pi:
        m = np.flatnonzero((way >= a) & (way < a + 2 * math.pi / count))
        if len(m) and far[m].max() > 42:
            out.append(at[m[far[m].argmax()]] + middle)
    return np.array(out)


def smooth(v, w):
    k = np.exp(-0.5 * (np.arange(-3 * w, 3 * w + 1) / w) ** 2)
    return ndimage.convolve1d(v, k / k.sum(), axis=0, mode="nearest")


def standers(sites, ground, route, rng, crowded):
    """People at the survey's sites with something to do there; the rest walk on."""
    left = [np.array(s[:2], float) for s in sites]
    out, on = [], []
    ok = lambda q: (  # noqa: E731
        ground.look_up(ground.room, q[None])[0] > 0.3 and np.hypot(*(route - q).T).min() > 1.3
    )
    while left:
        at = left.pop(int(rng.integers(len(left))))
        d = np.array([np.hypot(*(at - q)) for q in left])
        near = np.argsort(d)[:3] if len(d) else []
        near = [j for j in near if d[j] < 2.8][: int(rng.choice([1, 2, 3], p=[0.6, 0.3, 0.1]))]
        if near and rng.random() < (0.34 if crowded else 0.6):
            # A few friends in a ring, in talk; one speaks at a time.
            n, middle = len(near) + 1, np.mean([at] + [left[j] for j in near], 0)
            left = [q for j, q in enumerate(left) if j not in near]
            turn, r = rng.uniform(0, 2 * math.pi), {2: 0.48, 3: 0.6, 4: 0.72}[n]
            first, talk_s = int(rng.integers(n)), rng.uniform(2.5, 4.5)
            ring = []
            for i in range(n):
                a = turn + 2 * math.pi * i / n + rng.normal() * 0.12
                q = middle + r * np.array([math.cos(a), math.sin(a)])
                ring.append(
                    dict(at=q, yaw=a + math.pi + rng.normal() * 0.1, act="talk")
                    | dict(turn=(i + first) % n, of=n, talk_s=talk_s, middle=middle)
                )
            # All of them or none: nobody is left talking alone.
            if all(ok(p["at"]) for p in ring):
                out.extend(ring)
            continue
        room = ground.look_up(ground.room, at[None])[0]
        if room < 3.5 and rng.random() < (0.6 if crowded else 0.7):
            # Waiting, the back to a wall, a trunk or a post.
            for _ in range(60):
                if ground.look_up(ground.room, at[None])[0] < 0.6:
                    break
                at = at - 0.08 * ground.look_up(ground.away, at[None])[0]
            back = ground.look_up(ground.away, at[None])[0]
            if ok(at) and all(np.hypot(*(at - p["at"])) > 0.75 for p in out):
                yaw = math.atan2(back[1], back[0]) + rng.normal() * 0.3
                out.append(dict(at=at, yaw=yaw, act="phone" if rng.random() < 0.7 else "wait"))
                continue
        on.append(at)
    return out, on


def walk_on(ground, start, goals, still, robot, frames, rng):
    """Walks everyone to a goal; positions `[frame, person, 2]` and who goes with whom."""
    n = len(start)
    step = np.linspace(0, 9, 30)[:, None]
    one = (robot[-1] - robot[0]) / max(np.hypot(*(robot[-1] - robot[0])), 1e-6)
    lane = np.vstack([robot[0] - step * one, robot, robot[-1] + step * one])
    ways = ground.ways_to(goals, np.array(still), lane)
    goal = rng.choice(len(goals), n)
    # Those near the robot's way mostly go along it, one way or the other.
    along = robot[-1] - robot[0]
    toward = (goals - robot.mean(0)) @ along / np.linalg.norm(goals - robot.mean(0), axis=1)
    near = np.linalg.norm(np.array(start)[:, None] - robot[None, ::30], axis=-1).min(1) < 22
    ends = np.array([toward.argmax(), toward.argmin()])
    goal = np.where(near & (rng.random(n) < 0.7), ends[rng.integers(0, 2, n)], goal)
    x, speed = np.array(start, float), np.clip(rng.normal(1.28, 0.14, n), 0.95, 1.6)
    mate = np.full(n, -1)
    for i in range(0, int(0.4 * n) // 2 * 2, 2):
        mate[i], mate[i + 1] = i + 1, i
        x[i + 1], goal[i + 1], speed[i + 1] = x[i] + 0.4, goal[i], speed[i]
    v = ways[(goal, *ground.cell(x).T)] * speed[:, None]
    warm, dt, out = int(WARM_S * FPS), 1 / FPS, []
    still = np.array(still, float).reshape(-1, 2)
    pace = np.gradient(robot, dt, axis=0)
    for t in range(warm + frames):
        # The robot is on its way before the film starts, too.
        k = max(t - warm, 0)
        bot = robot[k] + min(t - warm, 0) * dt * pace[0]
        at = np.vstack([x, still, bot])
        vel = np.vstack([v, np.zeros_like(still), pace[k]])
        size = np.r_[np.full(n + len(still), 0.25), 0.5]
        want = ways[(goal, *ground.cell(x).T)] * speed[:, None]
        force = (want - v) / 0.6
        d, w = at[None] - x[:, None], vel[None] - v[:, None]
        r = np.linalg.norm(d, axis=-1)
        r[np.arange(n), np.arange(n)] = 1e9
        twos = np.flatnonzero(mate >= 0)
        r[twos, mate[twos]] = 1e9
        # Sidestep early: by where the two would pass each other within 3.5 s.
        meet = np.clip(-(d * w).sum(-1) / np.maximum((w * w).sum(-1), 1e-6), 0, 3.5)
        pass_ = d + w * meet[..., None]
        gap = np.linalg.norm(pass_, axis=-1)
        side = -pass_ / np.maximum(gap, 1e-3)[..., None]
        ahead = (d * v[:, None]).sum(-1) > 0
        strong = 2.2 * np.exp(-(gap - size - 0.35) / 0.3) * np.exp(-meet / 1.4)
        strong = np.where((r < 7) & ahead & (meet > 0), np.minimum(strong, 2.5), 0)
        force += (side * strong[..., None]).sum(1)
        close = np.where(r < 2, 3.0 * np.exp(-(r - size - 0.3) / 0.15), 0)
        force += (-d / r[..., None] * np.minimum(close, 6)[..., None]).sum(1)
        room = ground.look_up(ground.room, x)
        force += ground.look_up(ground.away, x) * (2.5 * np.exp(-room / 0.25))[:, None]
        if len(twos):
            # Side by side with a friend.
            ahead_ = v[twos] / np.maximum(np.linalg.norm(v[twos], axis=1), 0.2)[:, None]
            flank = np.stack([-ahead_[:, 1], ahead_[:, 0]], -1) * np.where(twos % 2, 1, -1)[:, None]
            force[twos] += 2.0 * (x[mate[twos]] + 0.62 * flank - x[twos])
        size_ = np.linalg.norm(force, axis=1, keepdims=True)
        v = v + dt * force * np.minimum(1, 3.0 / np.maximum(size_, 1e-9))
        fast = np.linalg.norm(v, axis=1)
        v *= np.minimum(1, 1.25 * speed / np.maximum(fast, 1e-9))[:, None]
        new = x + dt * v
        x = np.where(ground.look_up(ground.open, new)[:, None], new, x)
        # Bodies do not overlap.
        d = x[:, None] - x[None]
        r = np.linalg.norm(d, axis=-1) + 9 * np.eye(n)
        push = np.maximum(0.5 - r, 0) * 0.15
        x = x + (d / np.maximum(r, 1e-3)[..., None] * push[..., None]).sum(1)
        # Out at one end: someone else comes in at another.
        for i in np.flatnonzero(np.linalg.norm(goals[goal] - x, axis=1) < 3):
            come = int(rng.integers(len(goals)))
            if come != goal[i] and t < warm - FPS:
                x[i] = goals[come] + rng.normal(size=2) * 0.8
        if t >= warm:
            out.append(x.copy())
    return np.array(out), mate


def glance(at, yaw, robot, rng, chance):
    """How far the head turns, rad, frame by frame: to the robot, when it is near."""
    d = robot - at
    r = np.hypot(*d.T)
    to = (np.arctan2(d[:, 1], d[:, 0]) - yaw + math.pi) % (2 * math.pi) - math.pi
    if rng.random() > chance:
        return np.zeros(len(r))
    on = (r < rng.uniform(4, 6.5)) & (abs(to) < 1.6)
    # A look lasts a second or three.
    first = int(np.argmax(on)) + int(rng.integers(0, 25))
    on &= np.abs(np.arange(len(on)) - first - 40) < rng.integers(20, 50)
    return smooth(np.clip(to, -1.1, 1.1) * on, 5)


def plan(sites, ground, middle, robot, frames, rng, crowded):
    """Everyone in the film: position, heading, stride, look and act, per frame."""
    # Nobody stands where the robot is going, also after the last frame.
    ahead = robot[-1] - robot[-30]
    clear = robot[-1] + np.linspace(0, 7, 15)[:, None] * ahead / max(np.hypot(*ahead), 1e-6)
    still, on = standers(sites, ground, np.vstack([robot, clear]), rng, crowded)
    if not crowded:
        cells = np.argwhere(ground.room > 0.8)
        on = list(ground.low + (cells[rng.choice(len(cells), 46)] + 0.5) * CELL_M)
    # And some along the pavement the robot takes, to meet it or go with it.
    ahead /= max(np.hypot(*ahead), 1e-6)
    beside = np.array([-ahead[1], ahead[0]])
    for _ in range(60 if crowded else 10):
        far, off = rng.uniform(-24, 24), rng.normal() * 3
        on.append(robot.mean(0) + far * ahead + off * beside)
    on = [q for q in on if ground.look_up(ground.room, np.array(q)[None])[0] > 0.3]
    goals = goals_of(ground, middle)
    paths, mate = walk_on(ground, on, goals, [p["at"] for p in still], robot, frames, rng)
    t, out = np.arange(frames) / FPS, []
    for p in still:
        yaw = np.full(frames, p["yaw"])
        look, down, speak = np.zeros(frames), np.zeros(frames), np.zeros(frames)
        if p["act"] == "talk":
            clock = t / p["talk_s"] + 0.37 * p["middle"].sum()
            speak = smooth((np.floor(clock) % p["of"] == p["turn"]).astype(float), 6)
        chance = dict(talk=0.45, phone=0.3, wait=0.9)[p["act"]]
        look = glance(p["at"], yaw, robot, rng, chance)
        at = np.repeat(p["at"][None], frames, 0)
        down = 1 - np.clip(abs(look) / 0.3, 0, 1) if p["act"] == "phone" else down
        out.append(
            dict(at=at, yaw=yaw, phase=np.zeros(frames), walk=np.zeros(frames), look=look)
            | dict(act=p["act"], speak=speak, down=down, seed=rng.uniform(0, 100))
            | dict(group=tuple(p["middle"]) if p["act"] == "talk" else None)
        )
    slow = np.linalg.norm(np.diff(paths, axis=0), axis=-1).mean(0) * FPS < 0.45
    near = np.linalg.norm(paths - robot[:, None], axis=-1) < 3.5
    # Someone held up by others, or at the robot's side for long, seems lost.
    lost = slow | (near.sum(0) > 4.5 * FPS)
    for i in range(paths.shape[1]):
        if lost[i] or (mate[i] >= 0 and lost[mate[i]]):
            continue
        at = smooth(paths[:, i], 5)
        v = np.gradient(at, 1 / FPS, axis=0)
        fast = smooth(np.hypot(*v.T), 5)
        go = np.clip((fast - 0.12) / 0.3, 0, 1)
        head = np.unwrap(np.arctan2(v[:, 1], v[:, 0]))
        good = fast > 0.2
        if good.any():
            head = np.interp(np.arange(frames), np.flatnonzero(good), head[good])
        yaw = smooth(head, 7)
        if np.ptp(yaw) > 2.6:
            continue  # caught between others: not someone with a way to go
        stride = 0.55 + 0.6 * fast
        phase = np.cumsum(fast / FPS / stride) + rng.random()
        look = glance(at, yaw, robot, rng, 0.6)
        if mate[i] >= 0:
            other = smooth(paths[:, mate[i]], 5) - at
            to = (np.arctan2(other[:, 1], other[:, 0]) - yaw + math.pi) % (2 * math.pi) - math.pi
            now = 0.5 + 0.5 * np.sin(t * 1.1 + i // 2 + math.pi * (i % 2)) > 0.6
            near = np.hypot(*other.T) < 1.4
            look = np.where(abs(look) > 0.05, look, smooth(np.clip(to, -0.8, 0.8) * now * near, 7))
        out.append(
            dict(at=at, yaw=yaw, phase=phase, walk=go * np.clip(stride / 1.32, 0.4, 1.1))
            | dict(look=look, act="walk", speak=np.zeros(frames), down=np.zeros(frames))
            | dict(seed=rng.uniform(0, 100))
            | dict(group=(min(i, int(mate[i])),) if mate[i] >= 0 else None)
        )
    return out
