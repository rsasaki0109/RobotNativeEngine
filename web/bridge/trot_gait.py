"""A small gait for the bridge: an example to replace with your own.

Walks the Unitree Go2 of web/legged_sim in numpy alone, from its joints, IMU and
foot forces. It estimates its speed from the feet on the ground and the
accelerometer, trots with each foot landing where it catches the speed error,
and tilts its steps to the slope that its feet have found. Run it, then press
Connect in web/legged_sim:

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
SETTLE_M_S = 0.25  # how fast a standing foot goes to the height of its ground...
REACH_M = 0.1  # ...and how far down it feels for ground it has not met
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


class Trot:
    rate_hz = 100

    def __init__(self, start):
        robot = start["robot"]
        self.legs = Legs(robot["legs"])
        self.foot_radius = robot["foot_radius_m"]
        self.weight = robot["mass_kg"] * GRAVITY
        self.dt = 1 / self.rate_hz
        self.resets = 0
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

    def frame(self, frame):
        info = frame.info
        if info["resets"] != self.resets:
            self.resets = info["resets"]
            self.reset()
        q, dq = (np.reshape(info[key], (4, 3)) for key in ("q", "dq"))
        body = rotation(info["attitude"])
        heading = math.atan2(body[1, 0], body[0, 0])
        c, s = math.cos(heading), math.sin(heading)
        tilt = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ body  # body to level frame
        _, accel, gyro = frame.imu_array()
        gyro = gyro.mean(0) if len(gyro) else np.zeros(3)
        accel = accel.mean(0) if len(accel) else tilt.T @ [0, 0, GRAVITY]
        turn = (tilt @ gyro)[2]
        self.estimate(info, q, dq, tilt, accel, gyro, turn)
        self.steps(np.array(info["command"]), heading, turn)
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

    def steps(self, command, heading, turn):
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
        self.lifted = np.where((swing & ~self.swung)[:, None], self.feet, self.lifted)
        self.swung = swing
        # The ground under each foot as it should pass: at the speed asked for, and pushing.
        push = spin + (spin - turn) * PUSH
        ground = want - error * PUSH + np.cross([0, 0, push], stand)
        stance = self.stance
        self.feet[stance] -= ground[stance] * self.dt
        height = stand[:, 2] + np.where(self.down, self.uneven, -REACH_M)
        most = SETTLE_M_S * self.dt
        self.feet[stance, 2] += np.clip(height - self.feet[:, 2], -most, most)[stance]
        ahead = (ground + error) * half / 2 + error * CATCH_S
        length = np.linalg.norm(ahead, axis=1, keepdims=True)
        landing = stand + ahead * np.minimum(1, MAX_STEP_M / np.maximum(length, 1e-9))
        progress = np.minimum(1, 2 * (phase + self.dt / PERIOD_S))[:, None]
        path = self.lifted + (landing - self.lifted) * (1 - np.cos(np.pi * progress)) / 2
        path[:, 2] = stand[:, 2] + LIFT_M * np.sin(np.pi * progress[:, 0])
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
