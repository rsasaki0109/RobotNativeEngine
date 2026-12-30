"""A small gait for the bridge: an example to replace with your own.

Walks the Unitree Go2 of web/legged_sim in numpy alone, from its joints, IMU and
foot forces. It estimates its speed from the feet on the ground and the
accelerometer, trots with each foot landing where it catches the speed error,
and tilts its steps to the slope that its feet have found. It looks at the map of the ground
that the LiDAR has made, to set its feet beside edges and lift them over steps. After a fall it gets the robot up. Run it,
then press Connect in web/legged_sim:

    python3 -m pip install numpy
    python3 trot_gait.py
"""

import math

import numpy as np

import rne_bridge

PERIOD_S = 0.36  # of one stride; each foot swings for half of it
LIFT_M = 0.09
KP, KD = 100.0, 3.0
PHASE = np.array([0.0, 0.5, 0.5, 0.0])  # diagonal pairs step in turn
CATCH_S = 0.06  # further out for each m/s too fast
MAX_STEP_M = 0.14
PUSH = 0.5  # share of the speed error the standing feet push against
LEVEL = 0.5  # share of the body's lean the legs give way to, for the stiffness of the joints to right
HEADING_PER_S = 2.0
CONTACT_N = 25.0
SLOPE_S = 0.4  # how fast it takes on a new slope
MAX_SLOPE = 0.5
SETTLE_M_S = 0.45  # how fast a standing foot goes to the height of its ground...
REACH_M_S = 0.3  # ...and down to ground it has not met,
REACH_M = 0.1  # as far as this
CLEARANCE_M = 0.075  # above the highest ground seen on a foot's way
MOST_UNEVEN_M = 0.14  # highest step taken
OFFSETS_M = np.arange(-5, 6) * 0.02  # where a foot may land instead, ahead of or behind the place wanted
AROUND_M = 0.055 * np.array([[0, 0], [1, 0], [0, 1], [0.7, 0.7], [0.7, -0.7],  # a foot needs level ground here
                             [-1, 0], [0, -1], [-0.7, -0.7], [-0.7, 0.7]])
LEVEL_M = 0.02
STEEPEST = 0.6
OFFSET_M_S = 0.25  # how fast it changes its mind, for the map changes a little all the time
ANCHOR_S = 0.1  # how fast the map's heights are fitted to the standing feet's
GRAVITY = 9.81


def rotation(quaternion):
    x, y, z, w = quaternion
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def from_vector(v):
    """The rotation about `v` by its length."""
    angle = np.linalg.norm(v)
    if angle < 1e-9:
        return np.eye(3)
    return rotation([*(v / angle * math.sin(angle / 2)), math.cos(angle / 2)])


class Legs:
    """Kinematics of the four legs at once, in the body's frame."""

    def __init__(self, legs):
        self.hip = np.array([leg["hip"] for leg in legs])
        self.side = np.array([leg["thigh_offset_y"] for leg in legs])
        self.l1, self.l2 = legs[0]["thigh"], legs[0]["calf"]
        self.stand = np.array([leg["stand_foot"] for leg in legs])

    def feet(self, q):
        """Foot positions [4, 3] and their Jacobians [4, 3, 3] at joint angles q [4, 3]."""
        h, t, k = q.T
        x = -self.l1 * np.sin(t) - self.l2 * np.sin(t + k)
        z = -self.l1 * np.cos(t) - self.l2 * np.cos(t + k)
        sh, ch = np.sin(h), np.cos(h)
        feet = self.hip + np.stack([x, self.side * ch - z * sh, self.side * sh + z * ch], 1)
        kx, kz = -self.l2 * np.cos(t + k), self.l2 * np.sin(t + k)
        zero = np.zeros(4)
        jacobian = np.stack([
            np.stack([zero, -self.side * sh - z * ch, self.side * ch - z * sh], 1),
            np.stack([z, x * sh, -x * ch], 1),
            np.stack([kx, -kz * sh, kz * ch], 1)], 2)
        return feet, jacobian

    def angles(self, feet):
        """Joint angles that put the feet there, or as near as the legs reach."""
        x, y, z = (feet - self.hip).T
        down = -np.sqrt(np.maximum(y * y + z * z - self.side ** 2, 1e-6))
        hip = np.arctan2(z, y) - np.arctan2(down, self.side)
        reach = (x * x + down * down - self.l1 ** 2 - self.l2 ** 2) / (2 * self.l1 * self.l2)
        knee = -np.arccos(np.clip(reach, -1, 1))
        thigh = np.arctan2(-x, -down) - np.arctan2(self.l2 * np.sin(knee), self.l1 + self.l2 * np.cos(knee))
        return np.stack([(hip + math.pi) % (2 * math.pi) - math.pi, thigh, knee], 1)


class Ground:
    """The last map of the ground, which stays behind as the body moves on over it."""

    def __init__(self, about):
        self.cell, self.first = about["cell_m"], np.array(about["first"])
        self.heights = None

    def take(self, heights):
        # With a border that is not known, so that every look finds four neighbours.
        heights = np.pad(heights, 1, constant_values=np.nan)
        self.known = np.isfinite(heights).astype(float)
        self.heights = np.nan_to_num(heights)
        self.moved, self.turned = np.zeros(2), 0.0  # the body, since then

    def move(self, velocity, turn, dt):
        if self.heights is not None:
            self.moved += self.rotate(velocity[:2]) * dt
            self.turned += turn * dt

    def rotate(self, points):
        c, s = math.cos(self.turned), math.sin(self.turned)
        return points @ np.array([[c, s], [-s, c]])

    def at(self, points):
        """Heights at points [..., 2] of the level frame, NaN where nothing was seen."""
        u = (self.rotate(points) + self.moved - self.first) / self.cell + 1
        x, y = u[..., 0], u[..., 1]
        rows, columns = self.heights.shape
        i = np.minimum(np.maximum(x, 0), rows - 2).astype(int)
        j = np.minimum(np.maximum(y, 0), columns - 2).astype(int)
        x, y = np.minimum(np.maximum(x - i, 0), 1), np.minimum(np.maximum(y - j, 0), 1)
        k = i * columns + j
        heights, known = self.heights.ravel(), self.known.ravel()
        sums, weights = 0.0, 0.0
        for corner, share in ((k, (1 - x) * (1 - y)), (k + 1, (1 - x) * y), (k + columns, x * (1 - y)), (k + columns + 1, x * y)):
            weight = share * known[corner]
            sums, weights = sums + weight * heights[corner], weights + weight
        return np.where(weights > 0.2, sums / np.maximum(weights, 0.2), np.nan)

    def level(self, points):
        """Whether a foot would stand there: no edge near. What was not seen is taken to be level."""
        z = self.at(points[..., None, :] + AROUND_M)
        there = np.nan_to_num(z[..., 1:] - z[..., :1])
        there = there[..., :4], there[..., 4:]
        # On a slope the ground rises on one side as it falls on the other, at an edge it does not.
        flat = (np.abs(there[0] + there[1]) < LEVEL_M) & (np.abs(there[0] - there[1]) < 0.11 * STEEPEST)
        return flat.all(-1)


class GetUp:
    """Gets the robot up from any lie: folds the legs, rolls over a side onto the belly, and pushes up."""

    FOLDED, STANDING = np.array([0, 1.36, -2.72]), np.array([0, 0.8, -1.5])
    # Over the right side: seconds, and the hip, thigh and calf of the left and of the right legs.
    ROLL = [(0.47, [0.44, 2.98, -2.72], [0.48, 1.36, -2.72]),
            (0.61, [0.44, 3.48, -0.98], [0.48, 2.34, -2.72]),
            (0.60, [0.51, 3.48, -0.98], [-1.04, 2.34, -1.42]),
            (0.60, FOLDED, FOLDED)]

    def __init__(self, q, dt):
        self.dt, self.q, self.tries = dt, q, 0
        self.over_left = False
        self.plan = []
        self.fold()

    def go(self, seconds, *legs):
        """Adds a pose to go to: of all legs, or of the left and the right ones."""
        left, right = (np.array(leg, float) for leg in (legs[0], legs[-1]))
        if self.over_left:
            left, right = right * [-1, 1, 1], left * [-1, 1, 1]
        self.plan.append((seconds, np.stack([left, right, left, right])))

    def fold(self):
        self.plan.clear()
        self.go(0.7, self.FOLDED)
        self.go(0.4, self.FOLDED)
        self.begin()

    def begin(self):
        self.start, self.time = self.q, 0.0

    def frame(self, up):
        """The motors' commands; `up` is the direction up in the body's frame."""
        seconds, pose = self.plan[0]
        self.time += self.dt
        self.q = self.start + (pose - self.start) * min(1, self.time / seconds)
        if self.time >= seconds:
            self.plan.pop(0)
            self.begin()
            if not self.plan:
                self.think(up)
        return {"q": self.q.ravel(), "kp": KP, "kd": KD}

    def think(self, up):
        if up[2] > 0.8 and np.allclose(self.q, self.STANDING):
            self.go(0.2, self.STANDING)  # up: the simulator sees it, too
        elif up[2] > 0.8:
            self.go(1.0, self.STANDING)
            self.go(1.0, self.STANDING)
        elif np.allclose(self.q, self.STANDING):
            self.fold()
        else:
            # To the side it leans to, and if that did not do, to the other.
            self.over_left = not self.over_left if self.tries else up[1] < -0.1
            self.tries += 1
            for pose in self.ROLL:
                self.go(*pose)
            self.go(0.7, self.FOLDED)


class Trot:
    rate_hz = 100
    gets_up = True  # is asked after a fall, too

    def __init__(self, start):
        robot = start["robot"]
        self.legs = Legs(robot["legs"])
        self.foot_radius = robot["foot_radius_m"]
        self.weight = robot["mass_kg"] * GRAVITY
        self.dt = 1 / self.rate_hz
        self.resets = 0
        self.ground = Ground(start["ground"])
        self.rise = None  # while it gets up
        self.reset()

    def reset(self):
        self.velocity = np.zeros(3)  # in the level frame: the body's heading, but upright
        self.slope = np.zeros(2)  # rise of the ground per metre forward and to the left
        self.touched = self.legs.stand.copy()  # where each foot last pressed, level frame
        self.time = 0.0
        self.walking = False
        self.heading = None
        self.feet = self.legs.stand.copy()  # planned, level frame
        self.lifted = self.feet.copy()
        self.swung = np.zeros(4, bool)
        self.landed = np.zeros(4, bool)  # before the end of its swing, on something high
        self.uneven = np.zeros(4)  # height of the ground under each foot above the slope
        self.last_q = None
        self.ground.heights = None
        self.anchor = None  # height of a standing foot above the ground seen there
        self.offset = np.zeros(4)  # how far ahead of the place wanted each foot lands
        self.highest = np.zeros(4)  # ground on its way

    def frame(self, frame):
        info = frame.info
        if info["resets"] != self.resets:
            self.resets = info["resets"]
            self.reset()
        q, dq = (np.reshape(info[key], (4, 3)) for key in ("q", "dq"))
        body = rotation(info["attitude"])
        if info["getting_up"]:
            self.rise = self.rise or GetUp(q, self.dt)
            return self.rise.frame(body[2])
        self.rise = None
        heading = math.atan2(body[1, 0], body[0, 0])
        c, s = math.cos(heading), math.sin(heading)
        tilt = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ body  # body to level frame
        _, accel, gyro = frame.imu_array()
        gyro = gyro.mean(0) if len(gyro) else np.zeros(3)
        accel = accel.mean(0) if len(accel) else tilt.T @ [0, 0, GRAVITY]
        turn = (tilt @ gyro)[2]
        self.estimate(info, q, dq, tilt, accel, gyro, turn)
        self.look(frame.array("ground"), turn)
        self.steps(np.array(info["command"]), heading, turn, tilt)
        return self.motors(tilt)

    def estimate(self, info, q, dq, tilt, accel, gyro, turn):
        """The speed, and the slope under the feet."""
        v = self.velocity
        v += (tilt @ accel - [0, 0, GRAVITY] - np.cross([0, 0, turn], v)) * self.dt
        feet, jacobian = self.legs.feet(q)
        down = np.array(info["foot_force"]) > CONTACT_N
        level = feet @ tilt.T
        # Seen from the ground, the middle of a round foot on it moves only as the foot rolls.
        spin = dq[:, 1] + dq[:, 2]
        shank = gyro + np.stack([dq[:, 0], spin * np.cos(q[:, 0]), spin * np.sin(q[:, 0])], 1)
        rolls = np.cross(shank, self.foot_radius * tilt[2])
        seen = (rolls - np.einsum("nij,nj->ni", jacobian, dq) - np.cross(gyro, feet)) @ tilt.T
        # The others keep their place on the ground while the body moves over it.
        self.down = down
        self.touched -= (v + np.cross([0, 0, turn], self.touched)) * self.dt
        if down.any():
            v += 0.25 * (seen[down].mean(0) - v)
            self.touched[down] = level[down]
        # The plane through where the four feet last stood.
        a = np.column_stack([self.touched[:, :2], np.ones(4)])
        (sx, sy, _), *_ = np.linalg.lstsq(a, self.touched[:, 2], rcond=None)
        found = np.clip([sx, sy], -MAX_SLOPE, MAX_SLOPE)
        self.slope += (found - self.slope) * self.dt / SLOPE_S
        middle = self.touched - self.touched.mean(0)
        self.uneven = np.clip(middle[:, 2] - middle[:, :2] @ self.slope, -REACH_M, REACH_M)

    def look(self, heights, turn):
        """Fits the ground seen to the standing feet: only differences of height are known well."""
        self.ground.move(self.velocity, turn, self.dt)
        if heights is not None:
            self.ground.take(heights)
        if self.ground.heights is None:
            return
        feet = self.touched[self.down]
        off = (feet[:, 2] - self.ground.at(feet[:, :2]))[self.ground.level(feet[:, :2])]
        off = off[np.isfinite(off)]
        if len(off):
            self.anchor = off.mean() if self.anchor is None else self.anchor + (off.mean() - self.anchor) * self.dt / ANCHOR_S

    def above(self, points):
        """Height of the ground seen at points of the level frame above the slope under the feet."""
        middle = self.touched.mean(0)
        return self.ground.at(points) + self.anchor - middle[2] - (points - middle[:2]) @ self.slope

    def footholds(self, landing, progress, tilt):
        """Moves the `landing` of each foot beside edges, and gives how high to lift it."""
        landing, lift = landing.copy(), np.full(4, LIFT_M)
        if self.anchor is None:
            return landing, lift
        shift = np.array([*self.slope, 0.0]) * self.legs.stand[0, 2]
        place = lambda feet: ((feet + shift) @ tilt.T)[:, :2]
        # The ground comes towards the body until the foot lands.
        wanted = place(landing) + self.velocity[:2] * (1 - progress) * PERIOD_S / 2
        ways = np.stack([wanted[:, None, 0] + OFFSETS_M, np.repeat(wanted[:, 1:], len(OFFSETS_M), 1)], -1)
        price = np.abs(OFFSETS_M) + 0.5 * np.abs(OFFSETS_M - self.offset[:, None]) + np.where(self.ground.level(ways), 0, 9)
        best = price.argmin(1)
        better = np.where(price.min(1) < 9, OFFSETS_M[best], 0.0)
        most = OFFSET_M_S * self.dt
        change = np.clip(better - self.offset, -most, most)
        self.offset += np.where(progress[:, 0] < 0.7, change, 0)
        wanted[:, 0] += self.offset
        height = self.above(wanted)
        seen = np.isfinite(height)
        way = place(self.feet)[:, None] + (wanted - place(self.feet))[:, None] * np.linspace(0, 1, 11)[:, None]
        highest = np.fmax.reduce(self.above(way), 1, initial=-1.0)
        # What the foot has passed still counts, so that it does not sink.
        self.highest = np.maximum(self.highest, np.clip(highest, -MOST_UNEVEN_M, MOST_UNEVEN_M))
        landing[seen, 0] += self.offset[seen]
        landing[seen, 2] += np.clip(height, -MOST_UNEVEN_M, MOST_UNEVEN_M)[seen]
        lift[seen] = np.maximum(LIFT_M, self.highest + CLEARANCE_M)[seen]
        return landing, lift

    def steps(self, command, heading, turn, tilt):
        """Plans the feet in the level frame."""
        stand = self.legs.stand
        if self.heading is None:
            self.heading = heading
        moving = bool(np.any(command)) or np.linalg.norm(self.velocity[:2]) > 0.15
        half = PERIOD_S / 2
        if not self.walking and moving:
            self.walking, self.time = True, 0.0
            self.swung[:] = False
        elif self.walking and not moving and (self.time % half) < self.dt:
            self.walking = False
        if not self.walking:
            self.stance = np.ones(4, bool)
            self.feet += np.clip(stand - self.feet, -0.3 * self.dt, 0.3 * self.dt)
            return
        off = math.remainder(self.heading - heading, 2 * math.pi)
        self.heading += command[2] * self.dt
        spin = command[2] + HEADING_PER_S * off
        want = np.array([command[0], command[1], 0.0])
        error = self.velocity * [1, 1, 0] - want
        phase = (self.time / PERIOD_S + PHASE) % 1
        self.time += self.dt
        swing = phase < 0.5
        self.landed = swing & (self.landed | (self.down & (phase > 0.25)))
        self.stance = ~swing | self.landed
        begins = swing & ~self.swung
        self.lifted = np.where(begins[:, None], self.feet, self.lifted)
        self.offset[begins], self.highest[begins] = 0.0, -1.0
        self.swung = swing
        # The ground under each foot as it should pass: at the speed asked for, and pushing.
        push = spin + (spin - turn) * PUSH
        ground = want - error * PUSH + np.cross([0, 0, push], stand)
        stance = self.stance
        self.feet[stance] -= ground[stance] * self.dt
        height = stand[:, 2] + np.where(self.down, self.uneven, -REACH_M)
        most = np.where(self.down, SETTLE_M_S, REACH_M_S) * self.dt
        self.feet[stance, 2] += np.clip(height - self.feet[:, 2], -most, most)[stance]
        ahead = (ground + error) * half / 2 + error * CATCH_S
        length = np.linalg.norm(ahead, axis=1, keepdims=True)
        landing = stand + ahead * np.minimum(1, MAX_STEP_M / np.maximum(length, 1e-9))
        progress = np.minimum(1, 2 * (phase + self.dt / PERIOD_S))[:, None]
        landing, lift = self.footholds(landing, progress, tilt)
        path = self.lifted + (landing - self.lifted) * (1 - np.cos(np.pi * progress)) / 2
        side = np.where(progress[:, 0] < 0.5, self.lifted[:, 2], landing[:, 2])
        path[:, 2] = side + (stand[:, 2] + lift - side) * np.sin(np.pi * progress[:, 0])
        self.feet[~stance] = path[~stance]

    def motors(self, tilt):
        """The motors' commands: the feet through inverse kinematics, and the weight they carry."""
        # The body leans with the slope, and the feet stand on it below the body.
        sx, sy = self.slope
        along = from_vector(np.array([math.atan(sy), -math.atan(sx), 0.0]))
        lean = along.T @ tilt
        half_angle = np.array([lean[2, 1] - lean[1, 2], lean[0, 2] - lean[2, 0], lean[1, 0] - lean[0, 1]]) / 2
        fix = from_vector(half_angle * LEVEL).T
        # Seen along the slope, gravity pulls the body back: stand that much ahead under it.
        shift = np.array([sx, sy, 0.0]) * self.legs.stand[0, 2]
        q = self.legs.angles((self.feet + shift) @ fix.T)
        dq = np.zeros((4, 3)) if self.last_q is None else (q - self.last_q) / self.dt
        self.last_q = q
        _, jacobian = self.legs.feet(q)
        force = tilt.T @ [0, 0, self.weight / max(1, self.stance.sum())]
        tau = -np.einsum("nij,i->nj", jacobian, force) * self.stance[:, None]
        return {"q": q.ravel(), "dq": np.clip(dq, -20, 20).ravel(), "kp": KP, "kd": KD, "tau": tau.ravel(),
                "velocity": self.velocity[:2]}


if __name__ == "__main__":
    rne_bridge.main(Trot, "trot_gait", __doc__.splitlines()[0])
