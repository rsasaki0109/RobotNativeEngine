// The simulator's worlds and platforms.
//
// A scene is z-up (metres): boxes { center, size, yaw_rad } and vertical cylinders { center,
// radius_m, z_m }, the JSON the sensor crate (sensor/src/lib.rs, SceneSpec) reads, plus a `kind`
// per primitive for drawing (a `hidden` one, such as a ceiling, is scanned but not drawn), and
// `ramps` { x, y, top, thickness_m }: slabs over the rectangle x[0]..x[1], y[0]..y[1] whose top
// rises from top[0] at x[0] to top[1] at x[1] (a mesh to the sensor crate, gltf.js sceneSim). Each
// scene has a closed route the autopilot follows; it starts at route[0] facing route[1] and comes
// back past the start, so the SLAM can close loops. A route point's third value is the floor's
// height there, for scenes with more than one storey (`storey_m`). `outdoor` gives daylight and a sky.
// `fittings` is the share of the tunnel's fittings that is there (tunnel.js, withFittings), and
// `mesh()` makes a scene's detailed model where it is generated and not a file (`model`).
// `traffic` holds the closed paths its people and vehicles can take (movers.js).
//
// Everything is built from a seeded generator, so a scene is the same on every load.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./tunnel.js'));
  else root.LidarSimScenes = factory(root.LidarSimTunnel);
})(typeof self !== 'undefined' ? self : this, function (tunnels) {
  'use strict';

  const { tunnel } = tunnels;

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
      this.ramps = [];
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
    ramp(x0, x1, y0, y1, z0, z1, thickness, kind) {
      this.ramps.push({ x: [x0, x1], y: [y0, y1], top: [z0, z1], thickness_m: thickness, kind });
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
      return { boxes: this.boxes, cylinders: this.cylinders, ramps: this.ramps };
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
      // Clockwise in the corridor, against the platform; and through the doors of two rooms.
      traffic: {
        order: ['corridor', 'rooms', 'corridor', 'corridor'],
        lanes: {
          corridor: { shape: 'person', path: [[1.65, 1.7], [1.65, 14.3], [1.35, 15.5], [1.35, 24.8], [36.6, 24.8], [36.6, 1.7]] },
          rooms: {
            shape: 'person',
            path: [[9.95, 24.8], [17.05, 24.8], [17.05, 20.9], [16.1, 20.2], [16, 17.3], [15, 16.95], [13, 17.2],
              [10.9, 17.6], [10.8, 20.4], [9.75, 21.2], [9.95, 22.3]],
          },
        },
      },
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
      // Forklifts around the middle racks, on the inner side of the aisles; people around the others.
      traffic: {
        people: 'worker',
        order: ['forklift', 'north', 'south', 'south', 'north', 'forklift', 'north', 'south'],
        lanes: {
          forklift: { shape: 'forklift', path: [[10.3, 17.8], [52, 17.8], [52, 25.7], [10.3, 25.7]] },
          north: { shape: 'person', path: [[9.95, 28.9], [51.9, 28.9], [51.9, 38.5], [9.95, 38.5]] },
          south: { shape: 'person', path: [[9.95, 2.95], [51.9, 2.95], [51.9, 14.9], [9.95, 14.9]] },
        },
      },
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
      outdoor: true,
      ...b.build(),
      bounds: [-20, -10, 120, 95],
      drawBelow: Infinity,
      route: road,
      // Cars the way the platform goes; people on the pavements and over the crossings.
      traffic: {
        order: ['road', 'south', 'road', 'east', 'north'],
        lanes: {
          road: { shape: 'car', path: road },
          south: { shape: 'person', path: [[20, 8.8], [61.5, 8.8], [61.5, -1.5], [20, -1.5]] },
          east: { shape: 'person', path: [[91.3, 35], [101.7, 35], [101.7, 66.7], [91.3, 66.7]] },
          north: { shape: 'person', path: [[33.5, 81.7], [33.5, 91.7], [65.5, 91.7], [65.5, 81.7]] },
        },
      },
      laps: 1,
      platforms: ['cart', 'handheld', 'quadruped'],
    };
  }

  // --- a parking garage: two covered storeys and a roof deck, joined by stacked ramps ----------
  // The storeys share one plan, so their columns, slabs and aisles look alike; the parked cars
  // tell them apart. The up ramps lie over each other in one strip, the down ramps in the next.
  function garage() {
    const b = new Builder();
    const rand = rng(53);
    const S = 3.2;  // storey height
    const T = 0.3;  // slab thickness
    const [X0, Y0, X1, Y1] = [-3, -3, 51, 33];
    const [RX0, RX1] = [14, 34];  // the ramps' ends: 3.2 m over 20 m, 16 %
    const [UP0, UP1, DOWN1] = [11, 15, 19];  // the up strip y 11..15, the down strip y 15..19
    const slab = (x0, y0, x1, y1, z0, z1, kind) => b.box((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, x1 - x0, y1 - y0, z1 - z0, kind);
    b.box(24, 15, -0.05, 130, 120, 0.1, 'ground');
    for (let level = 0; level < 3; level++) {
      const z = level * S;
      const wallKind = 'parapet';
      if (level > 0) {
        // The slab around the ramps' opening.
        slab(X0, Y0, X1, UP0, z - T, z, 'slab');
        slab(X0, DOWN1, X1, Y1, z - T, z, 'slab');
        slab(X0, UP0, RX0, DOWN1, z - T, z, 'slab');
        slab(RX1, UP0, X1, DOWN1, z - T, z, 'slab');
        // Guards along the opening; on the deck also where no ramp leaves.
        slab(RX0, UP0 - 0.2, RX1, UP0, z, z + 1.0, 'parapet');
        slab(RX0, DOWN1, RX1, DOWN1 + 0.2, z, z + 1.0, 'parapet');
        if (level === 2) {
          slab(RX0 - 0.2, UP0, RX0, UP1, z, z + 1.0, 'parapet');
          slab(RX1, UP1, RX1 + 0.2, DOWN1, z, z + 1.0, 'parapet');
        }
      }
      // The facade: a parapet all round, with the entrance on the ground floor's west side.
      slab(X0, Y0 - 0.2, X1, Y0, z, z + 1.1, wallKind);
      slab(X0, Y1, X1, Y1 + 0.2, z, z + 1.1, wallKind);
      slab(X1, Y0, X1 + 0.2, Y1, z, z + 1.1, wallKind);
      if (level === 0) {
        slab(X0 - 0.2, Y0, X0, 2, z, z + 1.1, wallKind);
        slab(X0 - 0.2, 8, X0, Y1, z, z + 1.1, wallKind);
      } else {
        slab(X0 - 0.2, Y0, X0, Y1, z, z + 1.1, wallKind);
      }
      if (level < 2) {
        // Columns between the stalls and the aisles, and along the ramps; beams under the slab.
        for (let x = -0.5; x < X1; x += 8.25) {
          for (const y of [1.6, 28.4]) b.box(x, y, z + (S - T) / 2, 0.6, 0.6, S - T, 'pillar');
          const beam = (y0, y1) => slab(x - 0.2, y0, x + 0.2, y1, z + S - T - 0.4, z + S - T, 'beam_concrete');
          if (x > RX0 - 0.3 && x < RX1 + 0.3) {
            beam(Y0, UP0);
            beam(DOWN1, Y1);
          } else {
            beam(Y0, Y1);
          }
        }
        for (const x of [14.4, 24, 33.6]) for (const y of [10.4, 19.6]) b.box(x, y, z + (S - T) / 2, 0.5, 0.5, S - T, 'pillar');
      }
      // Parked cars: a body and a cabin.
      const car = (x, y, yaw) => {
        const long = 4.0 + rand() * 0.8;
        const tall = rand() < 0.25;
        const zb = z + 0.2;
        const hb = tall ? 0.9 : 0.6;
        const hc = tall ? 0.8 : 0.55;
        const back = (rand() < 0.5 ? 1 : -1) * 0.25;
        b.box(x, y, zb + hb / 2, long, 1.75, hb, 'car', yaw);
        b.box(x + back * Math.cos(yaw), y + back * Math.sin(yaw), zb + hb + hc / 2, long * (tall ? 0.75 : 0.5), 1.55, hc, 'car', yaw);
      };
      const share = [0.7, 0.55, 0.35][level];
      for (let x = 1.6; x < 50; x += 2.75) {
        for (const y of [-0.6, 30.6]) {
          if (y > 0 && x > 44) continue;  // the stair core
          if (rand() < share) car(x, y, Math.PI / 2 + (rand() - 0.5) * 0.08);
        }
      }
      for (let y = 5.5; y < 26; y += 2.75) {
        if (level > 0 && rand() < share) car(-0.6, y, (rand() - 0.5) * 0.08);
        if (rand() < share) car(48.6, y, (rand() - 0.5) * 0.08);
      }
      for (let x = 17; x < 33; x += 5.6) {
        if (rand() < share) car(x, 9.2, (rand() - 0.5) * 0.06);
        if (rand() < share) car(x, 20.8, (rand() - 0.5) * 0.06);
      }
    }
    // Ramps with a guard on either side.
    for (let level = 0; level < 2; level++) {
      const z = level * S;
      b.ramp(RX0, RX1, UP0, UP1, z, z + S, T, 'ramp');
      b.ramp(RX0, RX1, UP1, DOWN1, z + S, z, T, 'ramp');
      for (const y of [UP0, UP1 - 0.15]) b.ramp(RX0, RX1, y, y + 0.15, z + 1, z + S + 1, 1.0, 'parapet');
      for (const y of [UP1, DOWN1 - 0.15]) b.ramp(RX0, RX1, y, y + 0.15, z + S + 1, z + 1, 1.0, 'parapet');
    }
    // The stair core in the north-east corner, a lift tower in the south-west one.
    slab(45.5, 28.5, X1, Y1, 0, 2 * S + 3, 'core');
    slab(X0, Y0, -0.4, -0.2, 0, 2 * S + 3.6, 'core');
    // The neighbourhood, seen through the facade and from the deck.
    for (const [x, y, sx, sy, h, yaw] of [
      [20, -24, 34, 14, 15, 0.0], [74, 10, 14, 30, 21, 0.05], [30, 56, 40, 14, 12, 0.0],
      [-30, 26, 16, 26, 9, -0.08], [-28, -18, 14, 12, 18, 0.2], [66, 52, 14, 16, 8, 0.3],
    ]) b.block(x, y, sx, sy, h, 'building', yaw);
    for (let x = -8; x < 60; x += 9 + rand() * 5) {
      b.tree(x, -10 - rand() * 2, rand);
      b.tree(x + 3, 41 + rand() * 2, rand);
    }
    const [W, E, SO, N] = [5, 43, 5, 25];  // the aisles
    const [UP, DOWN] = [13, 17];
    return {
      id: 'garage',
      name: { en: 'Parking garage (3 storeys)', ja: '立体駐車場（3 層）' },
      model: 'models/garage.glb',  // models/src/make_garage.py
      outdoor: true,
      ...b.build(),
      bounds: [X0 - 1, Y0 - 1, X1 + 1, Y1 + 1],
      drawBelow: Infinity,
      storey_m: S,
      // Round the ground floor, up to the deck, and back down to the start.
      route: [
        [W, SO, 0], [E, SO, 0], [E, N, 0], [W, N, 0], [W, UP, 0], [RX0, UP, 0],
        [RX1, UP, S], [E, UP, S], [E, N, S], [W, N, S], [W, UP, S], [RX0, UP, S],
        [RX1, UP, 2 * S], [E, UP, 2 * S], [E, N, 2 * S], [W, N, 2 * S], [W, DOWN, 2 * S], [RX0, DOWN, 2 * S],
        [RX1, DOWN, S], [E, DOWN, S], [E, SO, S], [W, SO, S], [W, DOWN, S], [RX0, DOWN, S],
        [RX1, DOWN, 0], [E, DOWN, 0], [E, N, 0], [W, N, 0],
      ],
      // On the lowest storey: cars around the aisles, people across them to their cars.
      traffic: {
        order: ['aisle', 'across', 'west', 'across'],
        lanes: {
          aisle: { shape: 'car', path: [[W, SO], [E, SO], [E, N], [W, N]] },
          across: { shape: 'person', path: [[11.5, 23.2], [36.3, 23.2], [36.3, 7], [11.5, 7]] },
          west: { shape: 'person', path: [[2.8, 8], [6.6, 8], [6.6, 26.4], [2.8, 26.4]] },
        },
      },
      laps: 1,
      platforms: ['handheld', 'wheeled', 'quadruped', 'cart'],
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

  const SCENES = { office: office(), warehouse: warehouse(), campus: campus(), garage: garage(), tunnel: tunnel(Builder, rng) };

  /** A scene with a share (0 to 1) of its fittings; the scene itself if it has none to take away. */
  const withFittings = (scene, share) => (scene.fittings === undefined ? scene : tunnel(Builder, rng, share));

  /**
   * The scene with a crate across its route, 16 m from the start (before the end of the first stretch,
   * if that is shorter), as `crate`. It reaches `above` metres over the floor.
   */
  function withCrate(scene, above) {
    const [a, b] = scene.route;
    const length = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const f = Math.min(16, 0.6 * length) / length;
    const floor = a[2] === undefined ? 0 : a[2] + f * (b[2] - a[2]);
    const crate = {
      center: [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), floor + above / 2],
      size: [0.5, 0.6, above], yaw_rad: Math.atan2(b[1] - a[1], b[0] - a[0]), kind: 'crate',
    };
    return { ...scene, boxes: [...scene.boxes, crate], crate };
  }

  /** How high a crate has to be for a platform's sensor to see it also from close by (m). */
  const crateFor = (platform) => platform.options.sensor_height_m + 0.3;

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
   * Points along a scene's closed route, every `step_m`, where `blocked(x, y, z)` (a simulation's
   * footprint test; z is the floor's height, or undefined for a route without heights) says the
   * platform cannot be: a model that does not leave the route clear.
   */
  function blockedRoute(scene, blocked, stepM = 0.1) {
    const out = [];
    const r = scene.route;
    for (let i = 0; i < r.length; i++) {
      const [x0, y0, z0] = r[i];
      const [x1, y1, z1] = r[(i + 1) % r.length];
      const n = Math.max(1, Math.ceil(Math.hypot(x1 - x0, y1 - y0) / stepM));
      for (let k = 0; k < n; k++) {
        const x = x0 + ((x1 - x0) * k) / n;
        const y = y0 + ((y1 - y0) * k) / n;
        const z = z0 === undefined ? undefined : z0 + ((z1 - z0) * k) / n;
        if (blocked(x, y, z)) out.push(z === undefined ? [x, y] : [x, y, z]);
      }
    }
    return out;
  }

  return { SCENES, PLATFORMS, withFittings, withCrate, crateFor, startOf, sceneJson, blockedRoute, rng };
});
