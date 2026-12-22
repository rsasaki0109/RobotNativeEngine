// The simulator's worlds and platforms.
//
// A scene is z-up (metres): boxes { center, size, yaw_rad } and vertical cylinders { center,
// radius_m, z_m }, the JSON the sensor crate (sensor/src/lib.rs, SceneSpec) reads, plus a `kind`
// per primitive for drawing (a `hidden` one, such as a ceiling, is scanned but not drawn). Each
// scene has a closed route the autopilot follows; it starts at route[0] facing route[1] and comes
// back past the start, so the SLAM can close loops.
//
// Everything is built from a seeded generator, so a scene is the same on every load.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimScenes = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  function rng(seed) {
    let s = seed >>> 0;
    return () => {
      s = (s + 0x6d2b79f5) >>> 0;
      let t = s;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  class Builder {
    constructor() {
      this.boxes = [];
      this.cylinders = [];
    }
    box(cx, cy, cz, sx, sy, sz, kind, yaw = 0, extra = {}) {
      this.boxes.push(Object.assign({ center: [cx, cy, cz], size: [sx, sy, sz], yaw_rad: yaw, kind }, extra));
    }
    /** A box standing on the floor, from its footprint centre. */
    block(cx, cy, sx, sy, h, kind, yaw = 0) {
      this.box(cx, cy, h / 2, sx, sy, h, kind, yaw);
    }
    /** A wall from (x0, y0) to (x1, y1) with door openings at the given distances along it. */
    wall(x0, y0, x1, y1, h, kind = 'wall', doors = [], doorWidth = 1.2, thickness = 0.2) {
      const len = Math.hypot(x1 - x0, y1 - y0);
      const ux = (x1 - x0) / len;
      const uy = (y1 - y0) / len;
      const yaw = Math.atan2(uy, ux);
      const cuts = doors.slice().sort((a, b) => a - b);
      let s = 0;
      const pieces = [];
      for (const d of cuts) {
        pieces.push([s, d - doorWidth / 2]);
        s = d + doorWidth / 2;
      }
      pieces.push([s, len]);
      for (const [a, b] of pieces) {
        if (b - a < 0.05) continue;
        const m = (a + b) / 2;
        this.box(x0 + ux * m, y0 + uy * m, h / 2, b - a, thickness, h, kind, yaw);
      }
      // A lintel over each door.
      for (const d of cuts) {
        if (h > 2.3) this.box(x0 + ux * d, y0 + uy * d, (h + 2.1) / 2, doorWidth, thickness, h - 2.1, kind, yaw);
      }
    }
    cylinder(x, y, r, z0, z1, kind) {
      this.cylinders.push({ center: [x, y], radius_m: r, z_m: [z0, z1], kind });
    }
    tree(x, y, rand) {
      const h = 2.2 + rand() * 1.2;
      this.cylinder(x, y, 0.15 + rand() * 0.1, 0, h + 0.3, 'trunk');
      this.cylinder(x, y, 1.2 + rand() * 0.8, h, h + 2.5 + rand() * 2, 'crown');
    }
    build() {
      return { boxes: this.boxes, cylinders: this.cylinders };
    }
  }

  // --- an office floor: a ring corridor around a block of rooms ------------------------------
  function office() {
    const b = new Builder();
    const rand = rng(11);
    const W = 40;
    const H = 28;
    const ceiling = 3.0;
    b.box(W / 2, H / 2, -0.05, W + 2, H + 2, 0.1, 'floor');
    b.box(W / 2, H / 2, ceiling + 0.05, W + 2, H + 2, 0.1, 'ceiling', 0, { hidden: true });
    // Outer walls, with a few doors into closed side rooms (recesses).
    b.wall(0, 0, W, 0, ceiling, 'wall', [9, 21, 33]);
    b.wall(W, 0, W, H, ceiling, 'wall', [8, 19]);
    b.wall(W, H, 0, H, ceiling, 'wall', [6, 17, 29]);
    b.wall(0, H, 0, 0, ceiling, 'wall', [14]);
    // Recesses behind the outer doors (1.5 m deep alcoves).
    for (const x of [9, 21, 33]) b.block(x, -1.0, 2.2, 0.2, ceiling, 'wall');
    for (const x of [W - 6, W - 17, W - 29]) b.block(x, H + 1.0, 2.2, 0.2, ceiling, 'wall');
    // The inner block of rooms, 5 m in from the outer walls, with doors and inner partitions.
    const x0 = 5;
    const y0 = 5;
    const x1 = W - 5;
    const y1 = H - 5;
    b.wall(x0, y0, x1, y0, ceiling, 'wall', [4, 12, 22]);
    b.wall(x1, y0, x1, y1, ceiling, 'wall', [6]);
    b.wall(x1, y1, x0, y1, ceiling, 'wall', [7, 18, 25]);
    b.wall(x0, y1, x0, y0, ceiling, 'wall', [9]);
    b.wall(15, y0, 15, y1, ceiling, 'wall', [4, 12]);
    b.wall(26, y0, 26, y1, ceiling, 'wall', [9]);
    b.wall(x0, 14, 15, 14, ceiling, 'wall', [5]);
    // Desks and cabinets in the rooms.
    for (let i = 0; i < 28; i++) {
      const x = x0 + 1 + rand() * (x1 - x0 - 2);
      const y = y0 + 1 + rand() * (y1 - y0 - 2);
      const tall = rand() < 0.3;
      b.block(x, y, 0.6 + rand() * 1.2, 0.6 + rand() * 0.8, tall ? 1.9 : 0.75, tall ? 'cabinet' : 'desk', (rand() - 0.5) * 0.6);
    }
    // Along the corridor: pillars at the outer wall, cabinets, a printer, plants.
    for (let x = 4; x < W - 2; x += 7) {
      b.block(x, 0.35, 0.5, 0.5, ceiling, 'pillar');
      b.block(x + 2.5, H - 0.35, 0.5, 0.5, ceiling, 'pillar');
    }
    for (let y = 5; y < H - 3; y += 8) b.block(0.35, y, 0.5, 0.5, ceiling, 'pillar');
    for (let y = 8; y < H - 3; y += 9) b.block(W - 0.35, y, 0.5, 0.5, ceiling, 'pillar');
    b.block(13, 0.6, 1.8, 0.5, 1.9, 'cabinet');
    b.block(27, 0.5, 0.9, 0.7, 1.1, 'cabinet');
    b.block(W - 0.6, 13.5, 0.6, 1.6, 1.4, 'cabinet');
    b.block(18, H - 0.5, 2.4, 0.6, 0.9, 'cabinet');
    b.block(0.5, 21, 0.6, 1.2, 1.9, 'cabinet');
    for (const [x, y] of [[4.4, 4.4], [W - 4.4, 4.4], [W - 4.4, H - 4.4], [4.4, H - 4.4]]) {
      b.cylinder(x, y, 0.3, 0, 1.2, 'plant');
    }
    const c = 2.5;
    return {
      id: 'office',
      name: { en: 'Office floor', ja: 'オフィスフロア' },
      model: 'models/office.glb',  // models/src/make_office.py
      ...b.build(),
      bounds: [-1, -2, W + 1, H + 2],
      // Points above this height are scanned and mapped but not drawn (they would hide the view).
      drawBelow: 2.6,
      route: [[c, c], [W - c, c], [W - c, H - c], [c, H - c]],
      laps: 2,
      platforms: ['handheld', 'wheeled', 'quadruped'],
    };
  }

  // --- a warehouse: rack rows with pallets of different heights -------------------------------
  function warehouse() {
    const b = new Builder();
    const rand = rng(23);
    const W = 60;
    const H = 40;
    const roof = 9;
    b.box(W / 2, H / 2, -0.05, W + 2, H + 2, 0.1, 'floor');
    b.box(W / 2, H / 2, roof + 0.05, W + 2, H + 2, 0.1, 'ceiling', 0, { hidden: true });
    b.wall(0, 0, W, 0, roof, 'wall', [12, 30, 48], 4.0);
    b.wall(W, 0, W, H, roof, 'wall');
    b.wall(W, H, 0, H, roof, 'wall', [20], 4.0);
    b.wall(0, H, 0, 0, roof, 'wall');
    // Loading-dock recesses behind the big doors.
    for (const x of [12, 30, 48]) b.block(x, -2.0, 4.4, 0.3, roof, 'wall');
    b.block(W - 20, H + 2.0, 4.4, 0.3, roof, 'wall');
    // Rack rows along x, 2.7 m bays: uprights, beams and pallets at random levels.
    const rows = [9, 12.5, 20, 23.5, 31, 34.5];
    for (const y of rows) {
      for (let x = 12; x < 48; x += 2.7) {
        b.block(x, y - 0.5, 0.1, 0.1, 6, 'upright');
        b.block(x, y + 0.5, 0.1, 0.1, 6, 'upright');
        for (const z of [2, 4]) b.box(x + 1.35, y, z, 2.7, 1.1, 0.12, 'beam');
        for (const level of [0, 2.06, 4.06]) {
          if (rand() < 0.25) continue;
          const h = 0.6 + rand() * 1.2;
          b.box(x + 1.35, y, level + h / 2 + 0.02, 1.2 + rand() * 1.0, 1.0, h, 'pallet');
        }
      }
      b.block(48.05, y - 0.5, 0.1, 0.1, 6, 'upright');
      b.block(48.05, y + 0.5, 0.1, 0.1, 6, 'upright');
    }
    // Roof pillars, a forklift, stacked pallets in the open.
    for (let x = 6; x < W; x += 12) for (const y of [0.5, 39.5]) b.block(x, y, 0.5, 0.5, roof, 'pillar');
    for (const x of [5, 55]) for (const y of [16.25, 27.25]) b.block(x, y, 0.6, 0.6, roof, 'pillar');
    b.block(56, 22, 2.4, 1.2, 2.2, 'forklift', 0.4);
    for (let i = 0; i < 10; i++) {
      b.block(54.5 + rand() * 3, 6 + rand() * 6, 1.2, 1.0, 0.4 + rand() * 1.5, 'pallet', rand() * 0.5);
    }
    for (let i = 0; i < 6; i++) b.block(3 + rand() * 4, 10 + rand() * 20, 1.2, 1.0, 0.6 + rand(), 'pallet');
    return {
      id: 'warehouse',
      name: { en: 'Warehouse', ja: '倉庫' },
      model: 'models/warehouse.glb',  // models/src/make_warehouse.py
      ...b.build(),
      bounds: [-1, -3, W + 1, H + 3],
      drawBelow: 8.0,
      // Around the racks, then through the middle aisles (y = 16.25 and 27.25), crossing itself.
      route: [[9, 4], [51, 4], [51, 16.25], [9, 16.25], [9, 27.25], [51, 27.25], [51, 37.5], [9, 37.5]],
      laps: 2,
      platforms: ['wheeled', 'handheld', 'cart'],
    };
  }

  // --- a campus outdoors: buildings, trees, lamp posts, parked cars ---------------------------
  function campus() {
    const b = new Builder();
    const rand = rng(37);
    b.box(50, 40, -0.05, 160, 140, 0.1, 'ground');
    // Buildings around a loop road (the route), some turned.
    const buildings = [
      [20, 20, 18, 12, 9, 0.0], [50, 18, 14, 10, 14, 0.1], [78, 22, 16, 14, 7, -0.15],
      [82, 52, 12, 18, 11, 0.0], [76, 72, 20, 10, 6, 0.2], [48, 66, 16, 12, 18, 0.0],
      [18, 64, 14, 16, 8, -0.1], [14, 42, 10, 12, 5, 0.0], [48, 42, 18, 14, 10, 0.05],
      [-10, 40, 10, 30, 12, 0.0], [110, 40, 10, 30, 10, 0.0],
    ];
    for (const [x, y, sx, sy, h, yaw] of buildings) b.block(x, y, sx, sy, h, 'building', yaw);
    // Trees and lamp posts along the road, avoiding its centre line.
    const road = [[8, 6], [94, 6], [94, 84], [6, 84]];
    for (let i = 0; i < road.length; i++) {
      const [ax, ay] = road[i];
      const [bx, by] = road[(i + 1) % road.length];
      const len = Math.hypot(bx - ax, by - ay);
      const nx = -(by - ay) / len;
      const ny = (bx - ax) / len;
      for (let s = 6; s < len - 6; s += 9 + rand() * 6) {
        const side = rand() < 0.5 ? 1 : -1;
        const off = side * (5 + rand() * 3);
        const x = ax + (bx - ax) * s / len + nx * off;
        const y = ay + (by - ay) * s / len + ny * off;
        if (rand() < 0.7) b.tree(x, y, rand);
        else b.cylinder(x, y, 0.08, 0, 6, 'pole');
      }
      // Parked cars on one side.
      for (let s = 15; s < len - 10; s += 22 + rand() * 18) {
        const off = -3.6;
        const x = ax + (bx - ax) * s / len + nx * off;
        const y = ay + (by - ay) * s / len + ny * off;
        b.box(x, y, 0.75, 4.5, 1.8, 1.5, 'car', Math.atan2(by - ay, bx - ax));
      }
    }
    // Low walls and benches by the buildings.
    b.block(34, 11, 10, 0.4, 0.8, 'curb');
    b.block(62, 76, 0.4, 8, 0.8, 'curb', 0.1);
    b.block(88, 36, 2, 0.6, 0.5, 'bench');
    return {
      id: 'campus',
      name: { en: 'Campus (outdoors)', ja: 'キャンパス（屋外）' },
      model: 'models/campus.glb',  // models/src/make_campus.py
      ...b.build(),
      bounds: [-20, -10, 120, 95],
      drawBelow: Infinity,
      route: road,
      laps: 1,
      platforms: ['cart', 'handheld', 'quadruped'],
    };
  }

  // --- platforms -------------------------------------------------------------------------------
  // Sensor options for the sensor crate (sensor/src/lib.rs, Options) and the autopilot's cruise
  // speed. Heights are of the sensor; the gait numbers are of a person walking with the sensor held
  // up, of a small quadruped trotting, and none for wheels (which shake instead). On a model's
  // ramps and steps the platform follows the floor: up steps of max_step_m (a stair for a person, a
  // kerb for a quadruped, a threshold for wheels), tilted with the floor unless held by a person.
  const PLATFORMS = {
    handheld: {
      preset: 'walking',
      name: { en: 'Handheld (walking)', ja: '手持ち（歩行）' },
      options: {
        sensor_height_m: 1.3, max_speed_m_s: 1.6, max_accel_m_s2: 1.0, max_yaw_rate_rad_s: 1.2,
        max_yaw_accel_rad_s2: 3.0, radius_m: 0.3, bob_m: 0.03, sway_rad: 0.026, nod_rad: 0.017,
        step_hz: 1.8, cadence_speed_m_s: 1.2, vibration_rad: 0.0,
        max_step_m: 0.2, tilt_with_floor: false,
      },
      cruise: 1.3,
    },
    wheeled: {
      preset: 'mid360',
      name: { en: 'Wheeled robot', ja: '車輪ロボット' },
      options: {
        sensor_height_m: 0.6, max_speed_m_s: 1.2, max_accel_m_s2: 0.8, max_yaw_rate_rad_s: 1.0,
        max_yaw_accel_rad_s2: 2.0, radius_m: 0.35, bob_m: 0.0, sway_rad: 0.0, nod_rad: 0.0,
        step_hz: 0.0, cadence_speed_m_s: 1.0, vibration_rad: 0.003,
        max_step_m: 0.05, tilt_with_floor: true,
      },
      cruise: 1.0,
    },
    quadruped: {
      preset: 'walking',
      name: { en: 'Quadruped (trotting)', ja: '四足ロボット（トロット）' },
      options: {
        sensor_height_m: 0.45, max_speed_m_s: 1.5, max_accel_m_s2: 1.2, max_yaw_rate_rad_s: 1.2,
        max_yaw_accel_rad_s2: 4.0, radius_m: 0.35, bob_m: 0.015, sway_rad: 0.035, nod_rad: 0.02,
        step_hz: 3.0, cadence_speed_m_s: 0.8, vibration_rad: 0.002,
        max_step_m: 0.15, tilt_with_floor: true,
      },
      cruise: 1.2,
    },
    cart: {
      preset: 'mid360',
      name: { en: 'Cart (fast)', ja: '台車（高速）' },
      options: {
        sensor_height_m: 1.0, max_speed_m_s: 4.0, max_accel_m_s2: 1.0, max_yaw_rate_rad_s: 0.8,
        max_yaw_accel_rad_s2: 1.5, radius_m: 0.5, bob_m: 0.0, sway_rad: 0.0, nod_rad: 0.0,
        step_hz: 0.0, cadence_speed_m_s: 1.0, vibration_rad: 0.004,
        max_step_m: 0.05, tilt_with_floor: true,
      },
      cruise: 3.0,
    },
  };

  const SCENES = { office: office(), warehouse: warehouse(), campus: campus() };

  /** The start pose [x, y, yaw] of a scene: route[0], facing route[1]. */
  function startOf(scene) {
    const [a, b] = scene.route;
    return [a[0], a[1], Math.atan2(b[1] - a[1], b[0] - a[0])];
  }

  /** The JSON the sensor crate reads (the drawing fields stay out). */
  function sceneJson(scene) {
    return JSON.stringify({
      boxes: scene.boxes.map((x) => ({ center: x.center, size: x.size, yaw_rad: x.yaw_rad })),
      cylinders: scene.cylinders.map((c) => ({ center: c.center, radius_m: c.radius_m, z_m: c.z_m })),
    });
  }

  /**
   * Points along a scene's closed route, every `step_m`, where `blocked(x, y)` (a simulation's
   * footprint test) says the platform cannot be: a model that does not leave the route clear.
   */
  function blockedRoute(scene, blocked, stepM = 0.1) {
    const out = [];
    const r = scene.route;
    for (let i = 0; i < r.length; i++) {
      const [x0, y0] = r[i];
      const [x1, y1] = r[(i + 1) % r.length];
      const n = Math.max(1, Math.ceil(Math.hypot(x1 - x0, y1 - y0) / stepM));
      for (let k = 0; k < n; k++) {
        const x = x0 + ((x1 - x0) * k) / n;
        const y = y0 + ((y1 - y0) * k) / n;
        if (blocked(x, y)) out.push([x, y]);
      }
    }
    return out;
  }

  return { SCENES, PLATFORMS, startOf, sceneJson, blockedRoute };
});
