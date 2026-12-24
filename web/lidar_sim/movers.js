// The people and vehicles that move in a scene: their shapes, which the LiDAR (sensor/src/movers.rs)
// and the page (robots.js) both take from here, and which of a scene's paths they follow.
// In a shape's own frame x is forward, y left and z up from the floor, in metres.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./scenes.js'));
  else root.LidarSimMovers = factory(root.LidarSimScenes);
})(typeof self !== 'undefined' ? self : this, function (scenes) {
  'use strict';

  const { rng, startOf } = scenes;
  const MAX_MOVERS = 12;

  const taper = (paint, z, x0, y0, x1 = x0, y1 = y0, reflectivity = 0.45) => ({
    type: 'taper', paint, z, x0, y0: [-y0, y0], x1, y1: [-y1, y1], reflectivity,
  });
  const beam = (paint, z, x, y, reflectivity = 0.45) => ({ type: 'taper', paint, z, x0: x, y0: y, x1: x, y1: y, reflectivity });
  const capsule = (paint, a, b, radius, reflectivity = 0.4) => ({ type: 'capsule', paint, a, b, radius, reflectivity });
  const wheels = (radius, width, xs, y) => xs.flatMap((x) => [y, -y].map((side) => (
    { type: 'wheel', paint: 'tyre', center: [x, side, radius], radius, width, reflectivity: 0.1 })));

  const SHAPES = {
    person: {
      radius_m: 0.25, smooth_m: 0.35, accel_m_s2: 1.2, room_m: 0.5, priority: 0,
      parts: [
        capsule('coat', [0, 0, 1.02], [0.02, 0, 1.36], 0.15),
        capsule('trousers', [0, -0.075, 0.95], [0, 0.075, 0.95], 0.092, 0.3),
        capsule('skin', [0.02, 0, 1.45], [0.03, 0, 1.55], 0.05, 0.5),
        capsule('skin', [0.05, 0, 1.66], [0.05, 0, 1.66], 0.105, 0.5),
        capsule('hair', [0.025, 0, 1.685], [0.025, 0, 1.685], 0.112, 0.15),
        capsule('coat', [0.02, 0.2, 1.39], [-0.02, 0.24, 1.1], 0.047),
        capsule('coat', [0.02, -0.2, 1.39], [-0.02, -0.24, 1.1], 0.047),
        capsule('coat', [-0.02, 0.24, 1.1], [0.1, 0.24, 0.87], 0.04),
        capsule('coat', [-0.02, -0.24, 1.1], [0.1, -0.24, 0.87], 0.04),
        capsule('skin', [0.12, 0.24, 0.83], [0.12, 0.24, 0.83], 0.045, 0.5),
        capsule('skin', [0.12, -0.24, 0.83], [0.12, -0.24, 0.83], 0.045, 0.5),
      ],
      gait: {
        legs: [{ hip: [0, 0.1, 0.9], phase: 0 }, { hip: [0, -0.1, 0.9], phase: 0.5 }],
        upper_m: 0.43, lower_m: 0.43, radius_m: 0.068, stride_m: 0.62, lift_m: 0.11, drop_m: 0.84, reflectivity: 0.3,
      },
    },
    car: {
      half_length_m: 1.3, radius_m: 0.92, smooth_m: 2.5, accel_m_s2: 1.5, room_m: 2.5, priority: 2,
      parts: [
        taper('body', [0.22, 0.62], [-2.1, 2.1], 0.88, [-2.12, 2.14], 0.9),
        taper('body', [0.62, 0.9], [-2.12, 2.14], 0.9, [-2.02, 1.9], 0.82),
        taper('glass', [0.9, 1.36], [-1.75, 1.0], 0.78, [-1.2, 0.3], 0.62, 0.12),
        taper('body', [1.36, 1.44], [-1.22, 0.32], 0.63, [-1.12, 0.2], 0.58),
        beam('lamp', [0.6, 0.74], [2.0, 2.13], [0.5, 0.82], 0.7),
        beam('lamp', [0.6, 0.74], [2.0, 2.13], [-0.82, -0.5], 0.7),
        beam('tail', [0.64, 0.78], [-2.14, -2.02], [0.5, 0.84], 0.7),
        beam('tail', [0.64, 0.78], [-2.14, -2.02], [-0.84, -0.5], 0.7),
        beam('dark', [0.95, 1.07], [0.62, 0.78], [0.8, 0.98], 0.3),
        beam('dark', [0.95, 1.07], [0.62, 0.78], [-0.98, -0.8], 0.3),
        ...wheels(0.33, 0.22, [1.32, -1.32], 0.8),
      ],
    },
    forklift: {
      half_length_m: 0.9, radius_m: 0.6, smooth_m: 0.9, accel_m_s2: 1.0, room_m: 1.2, priority: 2,
      parts: [
        taper('body', [0.16, 0.75], [-1.05, 0.55], 0.52),
        taper('body', [0.75, 1.05], [-1.05, -0.35], 0.52, [-0.95, -0.45], 0.45),
        beam('dark', [0.75, 0.85], [-0.35, 0.2], [-0.28, 0.28], 0.2),
        beam('dark', [0.85, 1.35], [-0.42, -0.32], [-0.25, 0.25], 0.2),
        // The overhead guard on its posts, and the mast.
        beam('dark', [2.05, 2.13], [-0.75, 0.5], [-0.5, 0.5], 0.3),
        ...[0.46, -0.46].flatMap((y) => [
          capsule('dark', [-0.72, y, 0.95], [-0.7, y, 2.07], 0.03, 0.3),
          capsule('dark', [0.48, y, 0.75], [0.35, y, 2.07], 0.03, 0.3),
          beam('mast', [0.08, 2.2], [0.6, 0.72], [y * 0.7 - 0.05, y * 0.7 + 0.05], 0.5),
          beam('mast', [0.12, 0.17], [0.72, 1.72], [y * 0.6 - 0.06, y * 0.6 + 0.06], 0.5),
        ]),
        beam('wood', [0.17, 0.31], [0.76, 1.76], [-0.55, 0.55], 0.5),
        beam('carton', [0.31, 1.05], [0.8, 1.72], [-0.5, 0.5], 0.55),
        // The driver.
        capsule('coat', [-0.2, 0, 0.98], [-0.18, 0, 1.38], 0.16),
        capsule('skin', [-0.15, 0, 1.66], [-0.15, 0, 1.66], 0.11, 0.5),
        capsule('helmet', [-0.16, 0, 1.71], [-0.16, 0, 1.71], 0.125, 0.6),
        capsule('coat', [-0.16, 0.2, 1.34], [0.2, 0.12, 1.15], 0.045),
        capsule('coat', [-0.16, -0.2, 1.34], [0.2, -0.12, 1.15], 0.045),
        ...wheels(0.27, 0.18, [0.32, -0.75], 0.45),
      ],
    },
  };
  const SPEED = { person: [1.0, 1.4], car: [4.0, 5.0], forklift: [1.6, 2.0] };

  /** The length of a closed path and the point at a distance along it. */
  function measure(path) {
    const lengths = path.map((a, k) => {
      const b = path[(k + 1) % path.length];
      return Math.hypot(b[0] - a[0], b[1] - a[1]);
    });
    const total = lengths.reduce((a, b) => a + b, 0);
    const point = (s) => {
      let rest = ((s % total) + total) % total;
      let k = 0;
      while (rest > lengths[k] && k < lengths.length - 1) rest -= lengths[k++];
      const a = path[k];
      const b = path[(k + 1) % path.length];
      const f = rest / lengths[k];
      return [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])];
    };
    return { total, point };
  }

  /** The longest stretch of a closed path farther than `room` from (x, y): where it starts along
   * the path, and its length. */
  function freeStretch(path, [x, y], room) {
    const { total, point } = measure(path);
    const n = Math.ceil(total / 0.25);
    const near = Array.from({ length: n }, (_, i) => {
      const p = point((i * total) / n);
      return Math.hypot(p[0] - x, p[1] - y) <= room;
    });
    if (!near.includes(true)) return [0, total];
    let best = [0, 0];
    for (let i = 0; i < n; i++) {
      if (!near[i] || near[(i + 1) % n]) continue;
      let k = 1;
      while (!near[(i + k + 1) % n]) k += 1;
      if (k > best[1]) best = [i + 1, k];
    }
    return best.map((v) => (v * total) / n);
  }

  /**
   * The first `count` movers of a scene (scenes.js `traffic`: { order: names of its lanes, in the
   * order they fill, lanes: { name: { shape, path } } }) for LidarSim.setMovers, or null for none.
   * Those of one lane start evenly spaced, away from the platform; `seed` varies their starts and speeds.
   */
  function sceneMovers(scene, count, seed) {
    const n = Math.min(MAX_MOVERS, Math.max(0, Math.floor(count) || 0));
    if (!n || !scene.traffic) return null;
    const { order, lanes } = scene.traffic;
    const rand = rng((seed ^ 0x6d6f7665) >>> 0);
    const chosen = Array.from({ length: n }, (_, i) => order[i % order.length]);
    const shapes = {};
    const placed = {};
    const movers = chosen.map((name) => {
      const lane = lanes[name];
      shapes[lane.shape] = SHAPES[lane.shape];
      const [from, length] = freeStretch(lane.path, startOf(scene), 3 + (SHAPES[lane.shape].half_length_m || 0));
      const k = placed[name] = (placed[name] ?? -1) + 1;
      const share = chosen.filter((other) => other === name).length;
      const [slow, fast] = SPEED[lane.shape];
      return {
        shape: lane.shape, path: lane.path,
        start_m: from + length * (k + 0.4 * rand()) / share,
        speed_m_s: slow + (fast - slow) * rand(),
      };
    });
    return { shapes, movers };
  }

  /** Where a scene's movers start, as LidarSim.movers() gives them: for the view before a run.
   * `floor(x, y)` is the floor's height. */
  function startStates(spec, floor) {
    if (!spec) return [];
    return spec.movers.flatMap((m) => {
      const { point } = measure(m.path);
      const r = spec.shapes[m.shape].smooth_m;
      const [a, b] = [point(m.start_m - r), point(m.start_m + r)];
      const [x, y] = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
      return [x, y, floor(x, y), Math.atan2(b[1] - a[1], b[0] - a[0]), m.start_m, m.speed_m_s];
    });
  }

  return { SHAPES, MAX_MOVERS, sceneMovers, startStates };
});
