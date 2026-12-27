// The people and vehicles that move in a scene: how each kind moves, which bodies there are of it
// (bodies.js; the LiDAR in sensor/src/movers.rs and the page in robots.js take the same ones), and
// which of a scene's paths they follow.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./scenes.js'), require('./bodies.js'));
  else root.LidarSimMovers = factory(root.LidarSimScenes, root.LidarSimBodies);
})(typeof self !== 'undefined' ? self : this, function (scenes, bodies) {
  'use strict';

  const { rng, startOf } = scenes;
  const MAX_MOVERS = 12;

  // How each kind moves, and the room it takes: its footprint holds all of its bodies (bodies.js).
  const SHAPES = {
    person: { radius_m: 0.25, smooth_m: 0.35, accel_m_s2: 1.2, room_m: 0.5, priority: 0 },
    car: { half_length_m: 1.3, radius_m: 0.92, smooth_m: 2.5, accel_m_s2: 1.5, room_m: 2.5, priority: 2 },
    forklift: { half_length_m: 0.9, radius_m: 0.6, smooth_m: 0.9, accel_m_s2: 1.0, room_m: 1.2, priority: 2 },
  };
  // The bodies of a kind, in the order a scene's movers get them.
  const BODIES = {
    person: ['commuter', 'student', 'caller'], worker: ['worker', 'carrier'],
    car: ['sedan', 'van', 'taxi', 'suv', 'pickup', 'hatchback'], forklift: ['cartons', 'drums', 'wrapped'],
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
   * order they fill, lanes: { name: { shape, path } }, people: 'worker' where they are at work })
   * for LidarSim.setMovers, or null for none.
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
    const counts = {};
    const movers = chosen.map((name) => {
      const lane = lanes[name];
      const names = BODIES[(lane.shape === 'person' && scene.traffic.people) || lane.shape];
      const body = names[(counts[lane.shape] = (counts[lane.shape] ?? -1) + 1) % names.length];
      const shape = `${lane.shape} ${body}`;
      shapes[shape] ??= { ...SHAPES[lane.shape], ...bodies.body(lane.shape, body) };
      const [from, length] = freeStretch(lane.path, startOf(scene), 3 + (SHAPES[lane.shape].half_length_m || 0));
      const k = placed[name] = (placed[name] ?? -1) + 1;
      const share = chosen.filter((other) => other === name).length;
      const [slow, fast] = SPEED[lane.shape];
      return {
        shape, kind: lane.shape, path: lane.path,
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
