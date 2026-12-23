"""A small visual-inertial odometry for the bridge: an example to replace with your own.

One camera and an IMU, in numpy alone: corners tracked from image to image
(pyramidal Lucas-Kanade) and a multi-state constraint Kalman filter (MSCKF),
whose errors are kept in the world frame so that it does not take false
confidence in its heading. No loop closure, and no map: a track is used once
and forgotten. Run it, then start web/vio_sim with "Your own (WebSocket)":

    python3 -m pip install numpy
    python3 msckf_vio.py
"""

import numpy as np

import rne_bridge

GRAVITY = np.array([0, 0, -9.81])
MAX_TRACKS = 120
CLONE_PERIOD_S = 0.1  # a camera pose is kept this often...
CLONES = 14  # ...and this many of them
MIN_VIEWS = 4  # of a track, before it is used
PIXEL_SIGMA = 1.0  # tracking noise the filter assumes
STILL_PX = 0.25  # median motion of the tracks between images when standing still
STILL_GYRO = 0.03  # rad/s
STILL_S = 0.5  # of standing still, to level the filter
# 95 % points of chi-square by degrees of freedom (Wilson-Hilferty).
CHI2 = np.array([0] + [k * (1 - 2 / (9 * k) + 1.645 * np.sqrt(2 / (9 * k))) ** 3 for k in range(1, 400)])


def skew(v):
    v = np.asarray(v)
    m = np.zeros(v.shape[:-1] + (3, 3))
    m[..., 0, 1], m[..., 0, 2], m[..., 1, 2] = -v[..., 2], v[..., 1], -v[..., 0]
    return m - np.swapaxes(m, -1, -2)


def exp(r):
    a = np.linalg.norm(r)
    k = skew(r)
    return np.eye(3) + np.sinc(a / np.pi) * k + 0.5 * np.sinc(a / (2 * np.pi)) ** 2 * (k @ k)


def matrix(q):
    """The rotation of a quaternion x y z w."""
    k = skew(np.asarray(q[:3], float))
    return np.eye(3) + 2 * q[3] * k + 2 * (k @ k)


def quaternion(m):
    """x y z w of a rotation matrix (the largest eigenvector of Bar-Itzhack's matrix)."""
    k = np.array([
        [m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
        [m[1, 0] + m[0, 1], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
        [m[2, 0] + m[0, 2], m[2, 1] + m[1, 2], m[2, 2] - m[0, 0] - m[1, 1], 0],
        [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], np.trace(m)]])
    q = np.linalg.eigh(k)[1][:, -1]
    return q if q[3] >= 0 else -q


class Camera:
    """Pixels to and from the plane z = 1, through radial-tangential distortion."""

    def __init__(self, c):
        self.f = np.array([c["fx"], c["fy"]])
        self.c = np.array([c["cx"], c["cy"]])
        self.d = c["distortion"]

    def distort(self, p):
        k1, k2, p1, p2 = self.d
        x, y = p.T
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 * r2
        return np.stack([x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
                         y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y], 1)

    def pixels(self, p):
        return self.distort(p) * self.f + self.c

    def plane(self, px):
        target = (px - self.c) / self.f
        p = target.copy()
        for _ in range(12):
            p += target - self.distort(p)
        return p


# --- the front end: corners and Lucas-Kanade -----------------------------------------------------

def box(a, r):
    """Sums over (2 r + 1)-squares; the border where they do not fit is zero."""
    s = np.pad(a, 1).cumsum(0, dtype=np.float64).cumsum(1)
    n = 2 * r + 1
    out = np.zeros_like(a)
    out[r:-r, r:-r] = s[n:-1, n:-1] - s[:-n - 1, n:-1] - s[n:-1, :-n - 1] + s[:-n - 1, :-n - 1]
    return out


def smooth(a):
    a = np.pad(a, 1, mode="edge")
    a = a[:-2] + 2 * a[1:-1] + a[2:]
    return (a[:, :-2] + 2 * a[:, 1:-1] + a[:, 2:]) / 16


def pyramid(image, levels=4):
    """[(image, its x and y gradients)], each half the size of the one before."""
    out = [smooth(image.astype(np.float32))]
    while len(out) < levels:
        out.append(smooth(out[-1])[::2, ::2])
    return [(a, *gradients(a)) for a in out]


def gradients(a):
    gx, gy = np.zeros_like(a), np.zeros_like(a)
    gx[:, 1:-1] = (a[:, 2:] - a[:, :-2]) / 2
    gy[1:-1] = (a[2:] - a[:-2]) / 2
    return gx, gy


def sample(a, x, y):
    """Bilinear, clamped to the image."""
    h, w = a.shape
    x = np.clip(x.astype(np.float32), 0, w - 1.01)
    y = np.clip(y.astype(np.float32), 0, h - 1.01)
    i, j = x.astype(np.int32), y.astype(np.int32)
    u, v = x - i, y - j
    k = j * w + i
    a = a.ravel()
    return (a[k] * (1 - u) + a[k + 1] * u) * (1 - v) + (a[k + w] * (1 - u) + a[k + w + 1] * u) * v


def track(old, new, points, guess, levels=4, radius=7, iterations=12):
    """Where `points` of the pyramid `old` are in `new`: (positions, which were found)."""
    dy, dx = np.mgrid[-radius:radius + 1, -radius:radius + 1].reshape(2, 1, -1).astype(np.float32)
    ok = np.ones(len(points), bool)
    at = guess.copy()
    for level in reversed(range(levels)):
        s = 0.5 ** level
        (a, *ab), b = old[level], new[level][0]
        px, py = points[:, :1] * s + dx, points[:, 1:] * s + dy
        gx, gy = (sample(g, px, py) for g in ab)
        patch = sample(a, px, py)
        H = np.stack([(gx * gx).sum(1), (gx * gy).sum(1), (gy * gy).sum(1)], 1) + [1e-3, 0, 1e-3]
        det = H[:, 0] * H[:, 2] - H[:, 1] ** 2
        q = at * s
        for _ in range(iterations):
            e = patch - sample(b, q[:, :1] + dx, q[:, 1:] + dy)
            e -= e.mean(1, keepdims=True)  # the exposure changes
            ex, ey = (gx * e).sum(1), (gy * e).sum(1)
            step = np.stack([H[:, 2] * ex - H[:, 1] * ey, H[:, 0] * ey - H[:, 1] * ex], 1) / det[:, None]
            step = np.clip(step, -2, 2)
            q = q + step
            if np.abs(step).max(initial=0) < 0.02:
                break
        at = q / s
        if level == 0:
            ok &= np.abs(e).mean(1) < 12
    h, w = old[0][0].shape
    ok &= (at > radius + 1).all(1) & (at[:, 0] < w - radius - 2) & (at[:, 1] < h - radius - 2)
    return at, ok


def corners(level, taken, count, distance=14, border=12):
    """Up to `count` corners (Shi-Tomasi) no closer than `distance` to each other or to `taken`."""
    image, gx, gy = level
    a, b, c = box(gx * gx, 3), box(gx * gy, 3), box(gy * gy, 3)
    score = (a + c) / 2 - np.sqrt(((a - c) / 2) ** 2 + b * b)
    score[:border] = score[-border:] = 0
    score[:, :border] = score[:, -border:] = 0
    peak = score > max(100.0, 0.005 * score.max())
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        peak &= (score >= np.roll(score, (dy, dx), (0, 1))) & (score > np.roll(score, (-dy, -dx), (0, 1)))
    y, x = np.nonzero(peak)
    order = np.argsort(-score[y, x], kind="stable")[:2000]
    free = np.ones(image.shape, bool)

    def take(px, py):
        free[max(0, py - distance):py + distance + 1, max(0, px - distance):px + distance + 1] = False

    for p in taken:
        take(int(p[0]), int(p[1]))
    found = []
    for i in order:
        if len(found) == count:
            break
        if free[y[i], x[i]]:
            found.append((x[i], y[i]))
            take(x[i], y[i])
    return np.array(found, float).reshape(-1, 2)


# --- the filter ------------------------------------------------------------------------------------

class Msckf:
    """State: attitude R (IMU to world), velocity, position, gyro and accelerometer bias, and past
    IMU poses ("clones"). A pose's error is a rotation and a shift of the world, the same for all of
    them (a right-invariant error): R = exp(dr) R^, p = exp(dr) p^ + dp, v = exp(dr) v^ + dv."""

    def __init__(self, imu):
        rate = imu["rate_hz"]
        # Densities as variances per second; more than told, for what is not modelled.
        self.q = np.repeat([
            (2 * imu["angular_velocity_noise_density"]) ** 2, (2 * imu["acceleration_noise_density"]) ** 2,
            imu["angular_velocity_bias_random_walk"] ** 2, imu["acceleration_bias_random_walk"] ** 2], 3)
        self.dt = 1 / rate
        self.R, self.v, self.p = np.eye(3), np.zeros(3), np.zeros(3)
        self.bg, self.ba = np.zeros(3), np.zeros(3)
        self.clones = []  # [id, R, p]
        self.P = np.zeros((15, 15))

    def level(self, accel, gyro):
        """Starts from readings at rest: gravity gives roll and pitch; the yaw is zero."""
        z = accel / np.linalg.norm(accel)
        # The world's x axis: the camera's view direction (-z of the IMU) or, looking up, its y.
        x = np.array([0, 0, -1.0]) if abs(z[2]) < 0.9 else np.array([0, 1.0, 0])
        x -= z * (x @ z)
        x /= np.linalg.norm(x)
        self.R = np.stack([x, np.cross(z, x), z])
        self.bg = gyro.copy()
        self.P = np.diag(np.repeat([0.02 ** 2, 0.05 ** 2, 1e-8, 0.002 ** 2, 0.1 ** 2], 3))
        self.P[2, 2] = 1e-8

    def propagate(self, gyro, accel, dt):
        w, a = gyro - self.bg, accel - self.ba
        R = self.R
        world_a = R @ exp(w * dt / 2) @ a + GRAVITY
        F = np.zeros((15, 15))
        F[0:3, 9:12] = -R
        F[3:6, 0:3] = skew(GRAVITY)
        F[3:6, 9:12] = -skew(self.v) @ R
        F[3:6, 12:15] = -R
        F[6:9, 3:6] = np.eye(3)
        F[6:9, 9:12] = -skew(self.p) @ R
        phi = np.eye(15) + F * dt + F @ F * (dt * dt / 2)
        G = np.zeros((15, 12))
        G[0:3, 0:3] = R
        G[3:6, 0:3], G[3:6, 3:6] = skew(self.v) @ R, R
        G[6:9, 0:3] = skew(self.p) @ R
        G[9:15, 6:12] = np.eye(6)
        self.p = self.p + self.v * dt + world_a * (dt * dt / 2)
        self.v = self.v + world_a * dt
        self.R = R @ exp(w * dt)
        P = self.P
        P[:15] = phi @ P[:15]
        P[:, :15] = P[:, :15] @ phi.T
        P[:15, :15] += (G * self.q) @ G.T * dt

    def clone(self, key):
        self.clones.append([key, self.R, self.p])
        n = len(self.P)
        J = np.zeros((n + 6, n))
        J[:n, :n] = np.eye(n)
        J[n:n + 3, 0:3] = J[n + 3:, 6:9] = np.eye(3)
        self.P = J @ self.P @ J.T

    def forget(self, index):
        keep = np.ones(len(self.P), bool)
        keep[15 + 6 * index:21 + 6 * index] = False
        self.P = self.P[np.ix_(keep, keep)]
        del self.clones[index]

    def update(self, H, r, noise):
        """`noise`: the variance of each row of the residual."""
        if len(r) > H.shape[1]:
            Q, H = np.linalg.qr(H)
            r = Q.T @ r
        PH = self.P @ H.T
        S = H @ PH + noise * np.eye(len(r))
        K = np.linalg.solve(S, PH.T).T
        dx = K @ r
        P = self.P - K @ PH.T
        self.P = (P + P.T) / 2
        d = exp(dx[0:3])
        self.R, self.v, self.p = d @ self.R, d @ self.v + dx[3:6], d @ self.p + dx[6:9]
        self.bg = self.bg + dx[9:12]
        self.ba = self.ba + dx[12:15]
        for i, c in enumerate(self.clones):
            e = dx[15 + 6 * i:21 + 6 * i]
            d = exp(e[:3])
            c[1], c[2] = d @ c[1], d @ c[2] + e[3:]

    def rest(self):
        """Standing still: the velocity is zero."""
        H = np.zeros((3, len(self.P)))
        H[:, 0:3], H[:, 3:6] = -skew(self.v), np.eye(3)
        self.update(H, -self.v, 0.01 ** 2)


def triangulate(R, p, z):
    """A point seen at `z` (plane z = 1) from cameras `R`, `p` (to world); None if it is not fixed."""
    # Linear: the point is on every ray.
    rays = np.einsum("nij,nj->ni", R, np.concatenate([z, np.ones((len(z), 1))], 1))
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    M = np.eye(3) - rays[:, :, None] * rays[:, None, :]
    A = M.sum(0)
    # The rays' spread fixes the depth: about 1 degree of parallax is needed.
    if np.linalg.eigvalsh(A)[0] < 2e-5 * len(z):
        return None
    f = np.linalg.solve(A, np.einsum("nij,nj->i", M, p))
    for _ in range(5):
        c = np.einsum("nji,nj->ni", R, f - p)
        if (c[:, 2] < 0.1).any():
            return None
        J, r = project(R, c, z)
        step = np.linalg.lstsq(J.reshape(-1, 3), r.ravel(), rcond=None)[0]
        f = f + step
        if np.abs(step).max() < 1e-4:
            break
    c = np.einsum("nji,nj->ni", R, f - p)
    if (c[:, 2] < 0.1).any() or (c[:, 2] > 100).any():
        return None
    return f


def project(R, c, z):
    """(the Jacobian of each view of a point by its world position, the residual)."""
    d = np.zeros((len(c), 2, 3))
    d[:, 0, 0] = d[:, 1, 1] = 1 / c[:, 2]
    d[:, :, 2] = -c[:, :2] / c[:, 2:] ** 2
    return d @ np.swapaxes(R, 1, 2), z - c[:, :2] / c[:, 2:]


# --- the estimator ---------------------------------------------------------------------------------

class MsckfVio:
    def __init__(self, start):
        self.camera = Camera(start["camera"])
        self.filter = Msckf(start["imu"])
        pose = start["camera_to_imu"]
        self.t_ic, self.R_ic = np.array(pose[:3]), matrix(pose[3:])
        self.noise = (PIXEL_SIGMA / self.camera.f[0]) ** 2
        self.images = None
        self.points = np.zeros((0, 2))
        self.ids = np.zeros(0, int)
        self.views = {}  # track -> {clone: its position on the plane z = 1}
        self.limit = {}  # track -> views after which it is used
        self.next_id = 0
        self.next_clone = 0
        self.last_clone_ns = 0
        self.imu = []  # samples not used yet: (stamp, accel, gyro)
        self.now_ns = None
        self.still = []  # readings while standing still, before the start
        self.level = False
        self.random = np.random.default_rng(1)

    def frame(self, f):
        self.imu.extend(zip(*(a.copy() for a in f.imu_array())))
        turn, used = self.integrate(f.stamp_ns)
        still = self.follow(pyramid(f.image_array()), turn)
        gyro = np.mean([g for _, _, g in used], 0) if used else np.zeros(3)
        still = still and np.linalg.norm(gyro - self.filter.bg) < STILL_GYRO
        if not self.level:
            self.still = self.still + used if still else []
            if len(self.still) * self.filter.dt < STILL_S:
                return None
            self.filter.level(np.mean([a for _, a, _ in self.still], 0), np.mean([g for _, _, g in self.still], 0))
            self.level = True
        elif still:
            self.filter.rest()
        if not still or not self.filter.clones:
            self.see(f.stamp_ns)
        R, p = self.filter.R, self.filter.p
        return [*(p + R @ self.t_ic), *quaternion(R @ self.R_ic)]

    def integrate(self, stamp_ns):
        """Takes the IMU samples up to an image. Returns the turn since the last one, and the samples."""
        if self.now_ns is None:
            self.now_ns = stamp_ns
        used, turn = [], np.eye(3)
        while self.imu and self.now_ns < stamp_ns:
            t, accel, gyro = self.imu[0]
            until = min(t, stamp_ns)
            dt = (until - self.now_ns) * 1e-9
            if dt > 0:
                if self.level:
                    self.filter.propagate(gyro, accel, dt)
                turn = turn @ exp((gyro - self.filter.bg) * dt)
                self.now_ns = until
            if t > stamp_ns:
                break  # the rest of this sample belongs to the next image
            used.append(self.imu.pop(0))
        return turn, used

    def follow(self, images, turn):
        """Tracks the points into a new image and finds new ones. Returns whether they stand still."""
        still = False
        if self.images is not None and len(self.points):
            # First guess: where the turn takes them.
            C = self.R_ic.T @ turn.T @ self.R_ic
            rays = np.concatenate([self.camera.plane(self.points), np.ones((len(self.points), 1))], 1) @ C.T
            guess = self.camera.pixels(rays[:, :2] / np.maximum(rays[:, 2:], 0.1))
            moved, ok = track(self.images, images, self.points, guess)
            back, ok2 = track(images, self.images, moved, self.points, levels=1)
            ok &= ok2 & (np.linalg.norm(back - self.points, axis=1) < 0.5)
            shift = np.linalg.norm(moved - self.points, axis=1)[ok]
            still = len(shift) > 10 and np.median(shift) < STILL_PX
            self.points, self.ids = moved[ok], self.ids[ok]
        self.images = images
        if len(self.points) < 0.8 * MAX_TRACKS:
            new = corners(images[0], self.points, MAX_TRACKS - len(self.points))
            self.points = np.concatenate([self.points, new])
            self.ids = np.concatenate([self.ids, np.arange(self.next_id, self.next_id + len(new))])
            self.next_id += len(new)
        return still

    def see(self, stamp_ns):
        """Keeps this pose with what it sees, and uses the tracks that have ended or are full."""
        if self.filter.clones and stamp_ns - self.last_clone_ns < CLONE_PERIOD_S * 1e9 - 1e6:
            return
        self.last_clone_ns = stamp_ns
        key = self.next_clone
        self.next_clone += 1
        self.filter.clone(key)
        for i, z in zip(self.ids.tolist(), self.camera.plane(self.points)):
            self.views.setdefault(i, {})[key] = z
            # Not all at once: tracks that began together end at different times.
            self.limit.setdefault(i, int(self.random.integers(CLONES // 2, CLONES)))
        alive = set(self.ids.tolist())
        full = len(self.filter.clones) >= CLONES
        oldest = self.filter.clones[0][0]
        done = [i for i, v in self.views.items()
                if i not in alive or len(v) >= self.limit[i] or (full and oldest in v)]
        self.use([self.views[i] for i in done if len(self.views[i]) >= MIN_VIEWS])
        for i in done:
            del self.views[i], self.limit[i]
        if full:
            self.filter.forget(0)

    def use(self, tracks):
        f = self.filter
        index = {c[0]: i for i, c in enumerate(f.clones)}
        R = np.array([c[1] @ self.R_ic for c in f.clones])
        p = np.array([c[2] + c[1] @ self.t_ic for c in f.clones])
        rows, residuals = [], []
        for views in tracks:
            i = np.array([index[k] for k in views])
            z = np.array(list(views.values()))
            point = triangulate(R[i], p[i], z)
            if point is None:
                continue
            Jf, r = project(R[i], np.einsum("nji,nj->ni", R[i], point - p[i]), z)
            H = np.zeros((2 * len(i), len(f.P)))
            turn = Jf @ skew(point)
            for n, k in enumerate(i):
                H[2 * n:2 * n + 2, 15 + 6 * k:18 + 6 * k] = turn[n]
                H[2 * n:2 * n + 2, 18 + 6 * k:21 + 6 * k] = -Jf[n]
            # Only what does not depend on where the point is.
            N = np.linalg.qr(Jf.reshape(-1, 3), mode="complete")[0][:, 3:]
            H, r = N.T @ H, N.T @ r.ravel()
            S = H @ f.P @ H.T + self.noise * np.eye(len(r))
            if r @ np.linalg.solve(S, r) < CHI2[len(r)]:
                rows.append(H)
                residuals.append(r)
        if rows:
            f.update(np.concatenate(rows), np.concatenate(residuals), self.noise)


if __name__ == "__main__":
    rne_bridge.main(MsckfVio, "msckf_vio.py", "A small visual-inertial odometry for the browser simulator.")
