"""A small LiDAR-inertial odometry for the bridge: an example to replace with your own.

It levels the map with gravity while the platform stands still, turns the scan
by the gyro, and fits it to a map of planes, one per voxel (point-to-plane
Gauss-Newton). About 150 lines of numpy; no loop closure and no accelerometer
after the start. Run it, then start the page with "Your own estimator":

    python3 -m pip install numpy
    python3 ndt_lio.py
"""

import numpy as np

import rne_bridge

STILL_FRAMES = 10  # the platform stands still for the first 1.5 s
RANGE_M = (0.7, 60.0)
SCAN_VOXEL_M = 0.4
MAP_VOXEL_M = 1.0
MIN_POINTS = 8  # in a voxel, before its plane is used
MAX_THICKNESS_M = 0.1  # standard deviation across a voxel's plane
ITERATIONS = 12
GATE_M = 0.5


def exp(r):
    """Rotation matrices of rotation vectors [..., 3]."""
    r = np.asarray(r, float)
    a = np.linalg.norm(r, axis=-1)[..., None, None]
    k = np.zeros(r.shape[:-1] + (3, 3))
    k[..., 0, 1], k[..., 0, 2], k[..., 1, 2] = -r[..., 2], r[..., 1], -r[..., 0]
    k -= np.swapaxes(k, -1, -2)
    s = np.sinc(a / np.pi)
    c = 0.5 * np.sinc(a / (2 * np.pi)) ** 2
    return np.eye(3) + s * k + c * (k @ k)


def quaternion(m):
    """x y z w of a rotation matrix."""
    # The largest eigenvector of this matrix is the quaternion (Bar-Itzhack).
    k = np.array([
        [m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
        [m[1, 0] + m[0, 1], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
        [m[2, 0] + m[0, 2], m[2, 1] + m[1, 2], m[2, 2] - m[0, 0] - m[1, 1], 0],
        [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], np.trace(m)]])
    q = np.linalg.eigh(k)[1][:, -1]
    return q if q[3] >= 0 else -q


def voxel_keys(points, size):
    c = np.floor(points / size).astype(np.int64) + (1 << 20)
    return (c[:, 0] << 42) | (c[:, 1] << 21) | c[:, 2]


def thin(points, size):
    """The mean of the points in each voxel."""
    _, inverse, count = np.unique(voxel_keys(points, size), return_inverse=True, return_counts=True)
    return np.stack([np.bincount(inverse, points[:, k]) for k in range(3)], 1) / count[:, None]


class PlaneMap:
    """Per voxel: the count, mean and covariance of its points, and the plane through them."""

    def __init__(self):
        self.keys = np.zeros(0, np.int64)  # sorted
        self.n = np.zeros(0)
        self.mean = np.zeros((0, 3))
        self.scatter = np.zeros((0, 3, 3))
        self.normal = np.zeros((0, 3))
        self.good = np.zeros(0, bool)

    def add(self, points):
        keys, inverse, n = np.unique(voxel_keys(points, MAP_VOXEL_M), return_inverse=True, return_counts=True)
        new = np.setdiff1d(keys, self.keys, assume_unique=True)
        if len(new):
            at = np.searchsorted(self.keys, new)
            self.keys = np.insert(self.keys, at, new)
            for name in ("n", "mean", "scatter", "normal", "good"):
                setattr(self, name, np.insert(getattr(self, name), at, 0, axis=0))
        mean = np.stack([np.bincount(inverse, points[:, k]) for k in range(3)], 1) / n[:, None]
        d = points - mean[inverse]
        scatter = np.stack([np.bincount(inverse, d[:, i] * d[:, j]) for i in range(3) for j in range(3)], 1)
        i = np.searchsorted(self.keys, keys)
        # Two sets of points as one (Chan's update).
        total = self.n[i] + n
        step = mean - self.mean[i]
        self.scatter[i] += scatter.reshape(-1, 3, 3) + (self.n[i] * n / total)[:, None, None] * step[:, :, None] * step[:, None, :]
        self.mean[i] += step * (n / total)[:, None]
        self.n[i] = total
        values, vectors = np.linalg.eigh(self.scatter[i] / total[:, None, None])
        self.normal[i] = vectors[:, :, 0]
        # A plane: thin, and spread out in both of its directions.
        self.good[i] = (total >= MIN_POINTS) & (values[:, 0] < MAX_THICKNESS_M ** 2) & (values[:, 1] > 9 * values[:, 0])

    def find(self, points):
        """(which points lie in a voxel with a plane, that voxel's index)."""
        keys = voxel_keys(points, MAP_VOXEL_M)
        i = np.minimum(np.searchsorted(self.keys, keys), len(self.keys) - 1)
        ok = (self.keys[i] == keys) & self.good[i]
        return ok, i[ok]


class NdtLio:
    def __init__(self, start):
        self.still_a, self.still_g = [], []
        self.bias = np.zeros(3)
        self.R, self.p = np.eye(3), np.zeros(3)
        self.v = np.zeros(3)  # metres per frame, in the map
        self.map = PlaneMap()
        self.last_ns = None

    def frame(self, f):
        stamps, accel, gyro = f.imu_array()
        if f.seq < STILL_FRAMES:
            self.still_a.append(accel)
            self.still_g.append(gyro)
            self.last_ns = f.end_ns
            if f.seq == STILL_FRAMES - 1:
                self.level()
            return None
        # The rotation since the last frame's end at each IMU sample, from the gyro.
        t = np.concatenate([[self.last_ns], stamps]) - self.last_ns
        turns = [np.eye(3)]
        for dt, w in zip(np.diff(t) * 1e-9, gyro - self.bias):
            turns.append(turns[-1] @ exp(w * dt))
        turns = np.array(turns)
        end_turn = turns[-1]

        # The scan at the frame's end: turned by the gyro, moved at the last velocity.
        points = f.points_array()
        xyz = np.stack([points["x"], points["y"], points["z"]], 1).astype(float)
        r = np.linalg.norm(xyz, axis=1)
        keep = (r > RANGE_M[0]) & (r < RANGE_M[1])
        xyz = xyz[keep]
        at = np.clip(points["timestamp"][keep] - self.last_ns, 0, t[-1])
        i = np.searchsorted(t, at, side="right").clip(1, len(t) - 1) - 1
        # Between two samples the rotation is close to linear.
        part = ((at - t[i]) / (t[i + 1] - t[i]))[:, None]
        turned = np.einsum("nij,nj->ni", turns[i], xyz) * (1 - part) + np.einsum("nij,nj->ni", turns[i + 1], xyz) * part
        move = self.R.T @ self.v
        turned += move * (at / t[-1])[:, None]
        scan = (turned - move) @ end_turn  # end_turn^-1 * (x - move)

        R, p = self.R @ end_turn, self.p + self.v
        fine = thin(scan, SCAN_VOXEL_M / 2)
        if len(self.map.keys):
            R, p = self.fit(thin(scan, SCAN_VOXEL_M), R, p)
            self.v = p - self.p
        self.R, self.p, self.last_ns = R, p, f.end_ns
        self.map.add(fine @ R.T + p)
        return [*p, *quaternion(R)]

    def level(self):
        """The gyro's bias, and the attitude that puts gravity along -z with the yaw at zero."""
        self.bias = np.concatenate(self.still_g).mean(0)
        up = np.concatenate(self.still_a).mean(0)
        roll, pitch = np.arctan2(up[1], up[2]), np.arctan2(-up[0], np.hypot(up[1], up[2]))
        self.R = exp([0, pitch, 0]) @ exp([roll, 0, 0])

    def fit(self, scan, R, p):
        for _ in range(ITERATIONS):
            q = scan @ R.T
            ok, i = self.map.find(q + p)
            n = self.map.normal[i]
            e = np.einsum("ni,ni->n", n, q[ok] + p - self.map.mean[i])
            weight = np.where(np.abs(e) < GATE_M, 1 / (1 + (e / 0.05) ** 2), 0)
            J = np.concatenate([np.cross(q[ok], n), n], 1)
            H = (J * weight[:, None]).T @ J + 1e-3 * np.eye(6)
            step = -np.linalg.solve(H, J.T @ (weight * e))
            R, p = exp(step[:3]) @ R, p + step[3:]
            if np.abs(step).max() < 1e-4:
                break
        return R, p


if __name__ == "__main__":
    rne_bridge.main(NdtLio, "ndt_lio.py", "A small LiDAR-inertial odometry for the browser simulator.")
