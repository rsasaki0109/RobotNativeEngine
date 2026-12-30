// The simulator's environments: geometry (textured quads), lights, the
// camera paths that fit each one, and the routes people walk.
//
// World frame: +z up, metres. A path is pose(s) -> { p, yaw, pitch, roll }
// with s the path parameter (seconds at speed 1); every path starts where
// the camera can see texture and keeps clear of the geometry.

/** Collects the quads of a scene, one batch per material. */
export class Builder {
  constructor(materials) {
    this.materials = materials;
    this.batches = new Map(); // material index -> number[] (pos3 uv2 normal3)
    this.outlines = []; // boxes for the map view: [x0, y0, z0, x1, y1, z1]
  }

  /** A quad from its corners as seen from its front: top-left, top-right,
   * bottom-right, bottom-left. `tile`: metres per texture repeat (u, v),
   * or null to stretch the texture over the quad. */
  quad(tl, tr, br, bl, mat, tile = null) {
    const m = this.materials.get(mat);
    if (!this.batches.has(m)) this.batches.set(m, []);
    const u = tr.map((v, i) => v - tl[i]), v = bl.map((x, i) => x - tl[i]);
    const n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    const ln = Math.hypot(...n) || 1;
    for (let i = 0; i < 3; i++) n[i] /= ln;
    let uv;
    if (tile) {
      const [tu, tv] = Array.isArray(tile) ? tile : [tile, tile];
      const lu = Math.hypot(...u) / tu, lv = Math.hypot(...v) / tv;
      // Offset by position so neighbouring quads do not repeat in step.
      const ou = ((tl[0] * 0.37 + tl[1] * 0.71 + tl[2] * 0.13) % 1 + 1) % 1;
      const ov = ((tl[2] * 0.53 + tl[0] * 0.19 + tl[1] * 0.29) % 1 + 1) % 1;
      uv = [[ou, ov], [ou + lu, ov], [ou + lu, ov + lv], [ou, ov + lv]];
    } else {
      uv = [[0, 0], [1, 0], [1, 1], [0, 1]];
    }
    const p = [tl, tr, br, bl];
    const b = this.batches.get(m);
    for (const i of [0, 1, 2, 0, 2, 3]) b.push(...p[i], ...uv[i], ...n);
  }

  /** A vertical rectangle facing direction `facing` (the way a viewer in
   * front of it looks: e.g. [0, 1] for a picture on a wall at +y), centred
   * at `c` ([x, y, z]), `w` wide and `h` high, standing `off` out from its
   * wall. */
  panel(facing, c, w, h, mat, tile = null, off = 0.005) {
    const [fx, fy] = facing;
    const right = [fy, -fx, 0]; // facing x up
    const o = [c[0] - fx * off, c[1] - fy * off, c[2]];
    const at = (a, b) => [o[0] + right[0] * a, o[1] + right[1] * a, o[2] + b];
    this.quad(at(-w / 2, h / 2), at(w / 2, h / 2), at(w / 2, -h / 2), at(-w / 2, -h / 2), mat, tile);
  }

  /** A horizontal rectangle (floor, ceiling, table top) at height z. */
  flat(x0, y0, x1, y1, z, mat, tile = null) {
    this.quad([x0, y1, z], [x1, y1, z], [x1, y0, z], [x0, y0, z], mat, tile);
  }

  /** An axis-aligned box. `mats`: a material name, or { side, top, xp, xn,
   * yp, yn } (faces by outward normal; missing ones fall back to `side`). */
  box(x0, y0, z0, x1, y1, z1, mats, tile = 1, { outline = true, bottom = false } = {}) {
    const m = typeof mats === "string" ? { side: mats } : mats;
    const side = (k) => m[k] ?? m.side;
    const t = (k) => (this.materials.isTile(side(k)) ? tile : null);
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, cz = (z0 + z1) / 2, h = z1 - z0;
    this.panel([0, 1], [cx, y0, cz], x1 - x0, h, side("yn"), t("yn"), 0);
    this.panel([0, -1], [cx, y1, cz], x1 - x0, h, side("yp"), t("yp"), 0);
    this.panel([1, 0], [x0, cy, cz], y1 - y0, h, side("xn"), t("xn"), 0);
    this.panel([-1, 0], [x1, cy, cz], y1 - y0, h, side("xp"), t("xp"), 0);
    const top = m.top ?? m.side;
    this.flat(x0, y0, x1, y1, z1, top, this.materials.isTile(top) ? tile : null);
    if (bottom) this.flat(x0, y0, x1, y1, z0, m.side, tile);
    if (outline) this.outlines.push([x0, y0, z0, x1, y1, z1]);
  }

  /** The inside of a room: floor, ceiling and four walls (with a
   * baseboard). */
  room(x0, y0, x1, y1, h, { floor, ceiling, walls, floorTile = 2, wallTile = 2.5, ceilingTile = 1.2 }) {
    this.flat(x0, y0, x1, y1, 0, floor, floorTile);
    if (ceiling) this.quad([x0, y0, h], [x1, y0, h], [x1, y1, h], [x0, y1, h], ceiling, ceilingTile);
    const w = Array.isArray(walls) ? walls : [walls, walls, walls, walls];
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    // Facing out from the middle: -y, +x, +y, -x walls.
    this.panel([0, -1], [cx, y0, h / 2], x1 - x0, h, w[0], wallTile, 0);
    this.panel([1, 0], [x1, cy, h / 2], y1 - y0, h, w[1], wallTile, 0);
    this.panel([0, 1], [cx, y1, h / 2], x1 - x0, h, w[2], wallTile, 0);
    this.panel([-1, 0], [x0, cy, h / 2], y1 - y0, h, w[3], wallTile, 0);
    this.panel([0, -1], [cx, y0, 0.05], x1 - x0, 0.1, "baseboard", 0.5, 0.004);
    this.panel([1, 0], [x1, cy, 0.05], y1 - y0, 0.1, "baseboard", 0.5, 0.004);
    this.panel([0, 1], [cx, y1, 0.05], x1 - x0, 0.1, "baseboard", 0.5, 0.004);
    this.panel([-1, 0], [x0, cy, 0.05], y1 - y0, 0.1, "baseboard", 0.5, 0.004);
    this.outlines.push([x0, y0, 0, x1, y1, h]);
  }

  /** A ceiling lamp: a glowing panel (the light itself is in the scene's
   * light list). */
  lamp(x, y, z, w = 0.6, d = 0.6) {
    this.quad([x - w / 2, y - d / 2, z - 0.01], [x + w / 2, y - d / 2, z - 0.01], [x + w / 2, y + d / 2, z - 0.01], [x - w / 2, y + d / 2, z - 0.01], "lamp");
  }
}

const smooth = (u) => (u <= 0 ? 0 : u >= 1 ? 1 : u * u * (3 - 2 * u));

/** A walk back and forth between x = a and x = b along a line, turning
 * round (slowing down) at each end: position along, heading, speed. */
function shuttle(s, a, b, speed) {
  const half = (b - a) / 2, w = speed / half;
  const x = a + half * (1 - Math.cos(w * s));
  const v = Math.sin(w * s); // direction of travel and its sign
  return { x, heading: (Math.PI / 2) * (1 - Math.tanh(3 * v)), v };
}

/** A stadium loop (two straights and two half circles), by arc length. */
function stadium(s, x0, x1, y0, y1) {
  const r = (y1 - y0) / 2, cy = (y0 + y1) / 2, L = x1 - x0, arc = Math.PI * r;
  const total = 2 * L + 2 * arc;
  let d = ((s % total) + total) % total;
  if (d < L) return { p: [x0 + d, y0], heading: 0 };
  d -= L;
  if (d < arc) { const a = -Math.PI / 2 + d / r; return { p: [x1 + r * Math.cos(a), cy + r * Math.sin(a)], heading: a + Math.PI / 2 }; }
  d -= arc;
  if (d < L) return { p: [x1 - d, y1], heading: Math.PI };
  d -= L;
  const a = Math.PI / 2 + d / r;
  return { p: [x0 + r * Math.cos(a), cy + r * Math.sin(a)], heading: a + Math.PI / 2 };
}

// ------------------------------------------------------------------ scenes

/** Yaw (rad) of quick turns: from `first` seconds on, every `period`, `angle`
 * radians at about `rate` rad/s, easing in and out over `ease` seconds. */
function quickTurns(s, { first, period, angle, rate, ease = 0.3 }) {
  // The integral of a smoothstep over [0, ease], then a constant 1.
  const ramp = (u) => (u <= 0 ? 0 : u >= ease ? u - ease / 2 : ease * ((u / ease) ** 3 - (u / ease) ** 4 / 2));
  const last = angle / rate; // where the rate starts to fall
  let yaw = 0;
  for (let t = first; t < s; t += period) yaw += rate * (ramp(s - t) - ramp(s - t - last));
  return yaw;
}

const ROOM_PATHS = {
  orbit: {
    label: "Orbit around the table",
    pose(s) {
      const a = 0.42 * s;
      return {
        p: [2.2 * Math.cos(a), 2.2 * Math.sin(a), 1.4 + 0.15 * Math.sin(1.3 * a)],
        yaw: a + Math.PI / 2 - 0.55,
        pitch: -0.05 + 0.12 * Math.sin(0.9 * s),
        roll: 0.05 * Math.sin(0.7 * s),
      };
    },
  },
  figure8: {
    label: "Figure eight, looking to the side",
    pose(s) {
      const w = 0.24;
      const dx = 3 * w * Math.cos(w * s), dy = 1.6 * 2 * w * Math.cos(2 * w * s);
      return {
        p: [3 * Math.sin(w * s), 1.6 * Math.sin(2 * w * s), 1.5 + 0.2 * Math.sin(0.5 * s)],
        // Looking 50° off the direction of travel: straight ahead, a single
        // camera sees little parallax near the centre of the image.
        yaw: Math.atan2(dy, dx) + 0.9,
        pitch: -0.08 + 0.08 * Math.sin(0.6 * s),
        roll: 0.06 * Math.sin(0.8 * s),
      };
    },
  },
  walk: {
    label: "Hand-held walk (steps and sway)",
    pose(s) {
      const step = 2 * Math.PI * 0.95 * s;
      return {
        p: [2.8 * Math.sin(0.3 * s) + 0.02 * Math.sin(step / 2), 2.0 * Math.sin(0.47 * s + 0.6) - 0.5, 1.45 + 0.025 * Math.cos(step)],
        // Looking around while turning slowly (the path's own heading
        // whips round at its corners).
        yaw: 0.6 + 0.22 * s + 0.5 * Math.sin(0.33 * s),
        pitch: -0.12 + 0.05 * Math.sin(0.7 * s) + 0.01 * Math.sin(step + 1),
        roll: 0.03 * Math.sin(step / 2),
      };
    },
  },
  rotate: {
    label: "Pan in place (almost no translation)",
    pose(s) {
      return {
        p: [0.03 * Math.sin(0.5 * s), -1.5 + 0.02 * Math.sin(0.37 * s), 1.4],
        yaw: -Math.PI / 2 + 1.3 * Math.sin(0.3 * s),
        pitch: 0.15 * Math.sin(0.23 * s),
        roll: 0,
      };
    },
  },
  turns: {
    label: "Slow walk with quick turns",
    pose(s) {
      const step = 2 * Math.PI * 0.95 * s;
      return {
        p: [1.6 * Math.sin(0.25 * s) + 0.01 * Math.sin(step / 2), 1.2 * Math.sin(0.19 * s) - 0.4, 1.45 + 0.012 * Math.cos(step)],
        yaw: 0.6 + 0.1 * Math.sin(0.33 * s) + quickTurns(s, { first: 5, period: 5.5, angle: 2.2, rate: 1.15 }),
        pitch: -0.12 + 0.03 * Math.sin(0.7 * s),
        roll: 0.015 * Math.sin(step / 2),
      };
    },
  },
};

function livingRoom(B) {
  B.room(-5, -4, 5, 4, 3, {
    floor: "roomFloor", ceiling: "roomCeiling",
    walls: ["roomPlaster#0", "roomPlasterSide#1", "roomPlaster#2", "roomPlasterSide#3"],
    // Explicit 0..1 UVs: one complete, independently seeded image per surface.
    floorTile: null, wallTile: null, ceilingTile: null,
  });
  // Local helpers leave the geometry and appearance of other scenes alone.
  const box = (...args) => B.box(...args);
  const round = (x, y, z, h, r0, r1, mat, n = 16) => {
    const ring = (r, zz, i) => [x + r * Math.cos(i * 2 * Math.PI / n), y + r * Math.sin(i * 2 * Math.PI / n), zz];
    for (let i = 0; i < n; i++) {
      B.quad(ring(r1, z + h, i), ring(r1, z + h, i + 1), ring(r0, z, i + 1), ring(r0, z, i), mat);
      B.quad([x, y, z + h], ring(r1, z + h, i + 1), ring(r1, z + h, i), [x, y, z + h], mat);
      B.quad([x, y, z], ring(r0, z, i), ring(r0, z, i + 1), [x, y, z], mat);
    }
  };
  // Bevelled upholstery: inset top/bottom, chamfered corners and broad seams.
  const cushion = (x, y, z, w, d, h, mat) => {
    const ring = (inset, zz) => {
      const a = w / 2 - inset, b = d / 2 - inset, c = Math.min(w, d) * 0.13;
      return [[-a+c,-b],[a-c,-b],[a,-b+c],[a,b-c],[a-c,b],[-a+c,b],[-a,b-c],[-a,-b+c]].map(([u,v]) => [x+u,y+v,zz]);
    };
    const rings = [ring(0.035,z), ring(0,z+0.04), ring(0,z+h-0.04), ring(0.035,z+h)];
    for (let j = 0; j < 3; j++) for (let i = 0; i < 8; i++) B.quad(rings[j+1][i], rings[j+1][(i+1)%8], rings[j][(i+1)%8], rings[j][i], mat);
    for (let i = 0; i < 8; i++) B.quad([x,y,z+h], rings[3][(i+1)%8], rings[3][i], [x,y,z+h], mat);
  };
  const plant = (x, y, z, scale = 1) => {
    round(x,y,z,0.34*scale,0.17*scale,0.23*scale,"roomCeramic");
    round(x,y,z+0.34*scale,0.015,0.20*scale,0.20*scale,"bark");
    round(x,y,z+0.35*scale,0.65*scale,0.025*scale,0.012*scale,"wood");
    // Individual pointed leaves, with air between them instead of a foliage cube.
    for (let i = 0; i < 11; i++) {
      const a = i * 2.4, h = z + (0.5 + i * 0.055)*scale;
      const dx = Math.cos(a)*scale, dy = Math.sin(a)*scale;
      B.quad([x,y,h], [x+dx*0.23-dy*0.10,y+dy*0.23+dx*0.10,h+0.16*scale],
        [x+dx*0.48,y+dy*0.48,h+0.10*scale], [x+dx*0.23+dy*0.10,y+dy*0.23-dx*0.10,h+0.03*scale], `roomLeaf#${i%3}`);
    }
  };
  const art = (f, c, w, h, k) => {
    B.panel(f,c,w+0.07,h+0.07,"roomOak",null,0.025);
    B.panel(f,c,w,h,`frame#${k}`,null,0.035);
  };
  // Architectural trim and small domestic fixtures make every wall identifiable.
  for (const y of [-3.97,3.97]) {
    box(-5,y-0.025,0,5,y+0.025,0.15,"roomOak",2);
    box(-5,y-0.025,2.91,5,y+0.025,3,"roomTrim#5",3);
  }
  for (const x of [-4.97,4.97]) {
    box(x-0.025,-3.94,0,x+0.025,3.94,0.15,"roomOak",2);
    box(x-0.025,-3.94,2.91,x+0.025,3.94,3,"roomTrim#5",3);
  }
  for (const [f,c] of [[[1,0],[4.96,-2.2,0.32]], [[0,-1],[2.5,-3.96,0.32]], [[-1,0],[-4.96,2,0.32]], [[0,1],[0,3.96,0.32]]]) B.panel(f,c,0.16,0.11,"roomSocket");
  B.panel([-1,0],[-4.96,1.5,1.15],0.10,0.15,"roomSwitch");

  // East: three-seat sofa, separated seat/back cushions, loose pillows, throw.
  for (const x of [4.05,4.70]) for (const y of [-1.5,1.5]) box(x,y,0,x+0.08,y+0.08,0.23,"roomOak");
  cushion(4.42,0,0.19,1.02,3.5,0.23,"roomLinen");
  for (const y of [-1.06,0,1.06]) {
    cushion(4.28,y,0.42,0.78,1.02,0.20,"roomLinen");
    cushion(4.77,y,0.57,0.23,1.02,0.55,"roomLinen");
  }
  for (const y of [-1.67,1.67]) cushion(4.40,y,0.38,1.03,0.22,0.38,"roomLinen");
  for (const [y,m] of [[-1.15,"roomCushion#1"],[-0.55,"roomCushion#2"],[1.1,"roomCushion#3"]]) cushion(4.55,y,0.61,0.21,0.43,0.43,m);
  box(3.96,0.45,0.625,4.55,0.91,0.65,"roomThrow",0.6);
  box(3.94,0.45,0.30,3.97,0.91,0.65,"roomThrow",0.6);
  art([1,0],[5,-0.65,2.03],1.25,0.92,21);
  art([1,0],[5,0.9,2.12],0.8,0.72,22);
  art([1,0],[5,-2.75,2.02],0.85,0.74,41);
  art([1,0],[5,1.9,1.57],0.48,0.64,42);
  art([1,0],[5,2.95,2.00],0.76,0.82,43);
  box(4.55,-3.12,1.19,4.96,-2.30,1.25,"roomOak");
  plant(4.72,-2.72,1.25,0.35);
  // Small photos break up the strip between the sofa backs and larger artwork.
  art([1,0],[5,-0.95,1.34],0.42,0.30,53);
  art([1,0],[5,0.14,1.42],0.46,0.37,54);
  round(4.35,-2.37,0,0.58,0.08,0.08,"roomOak");
  round(4.35,-2.37,0.58,0.06,0.38,0.38,"roomOak");
  plant(4.35,-2.37,0.64,0.40);

  // West: low media unit on feet, divided fronts, speakers and a textured TV.
  for (const y of [-2.8,-0.4]) box(-4.75,y,0,-4.25,y+0.07,0.18,"roomOak");
  box(-4.88,-3.0,0.18,-4.15,-0.18,0.64,"roomOak",1.3);
  for (const y of [-2.94,-2.02,-1.10]) {
    box(-4.14,y,0.23,-4.11,y+0.84,0.59,"roomOak",0.8);
    box(-4.10,y+0.32,0.49,-4.08,y+0.53,0.515,"metal");
  }
  box(-4.86,-2.63,0.90,-4.77,-0.55,2.10,"roomDark");
  B.panel([-1,0],[-4.76,-1.59,1.50],1.99,1.12,"roomTV",null,0.01);
  for (const y of [-2.98,-0.35]) box(-4.60,y,0.64,-4.30,y+0.16,0.99,"roomSpeaker");
  for (const y of [-2.25,-1]) box(-4.73,y,0.64,-4.40,y+0.06,0.91,"roomDark");
  B.panel([-1,0],[-5,0.85,1.08],1.05,2.16,"door#7",null,0.02);
  art([-1,0],[-5,2.1,1.78],0.55,0.8,23);
  art([-1,0],[-5,3.15,2.05],0.6,0.55,24);

  art([-1,0],[-5,-3.35,1.72],0.62,0.87,44);
  art([-1,0],[-5,-0.02,1.70],0.40,0.56,45);
  art([-1,0],[-5,2.15,1.03],0.53,0.42,46);

  // South: real open shelving with different book heights and breathing room.
  box(-2.85,-3.97,0.20,0.35,-3.89,2.46,"roomOak",1.5);
  for (const x of [-2.85,-1.8,-0.75,0.30]) box(x,-3.94,0.16,x+0.05,-3.48,2.5,"roomOak");
  for (const z of [0.19,0.72,1.27,1.83,2.46]) box(-2.85,-3.95,z,0.35,-3.47,z+0.05,"roomOak",1.5);
  for (let row = 0; row < 4; row++) for (let bay = 0; bay < 3; bay++) {
    const x = -2.72+bay*1.05, z = [0.24,0.77,1.32,1.88][row];
    for (let i = 0; i < 4 + (row+bay)%3; i++) {
      const w = 0.07 + (i%2)*0.025, h = 0.25 + ((i*7+row*3+bay)%5)*0.035;
      box(x+i*0.105,-3.85,z,x+i*0.105+w,-3.51,z+h,`roomBook#${row*21+bay*7+i}`);
    }
    if ((row+bay)%2 === 0) round(x+0.77,-3.67,z,0.25,0.09,0.06,"roomCeramic");
  }
  art([0,-1],[1.60,-4,1.85],0.95,1.12,25);
  art([0,-1],[2.73,-4,2.14],0.55,0.65,26);
  art([0,-1],[2.86,-4,1.3],0.70,0.48,27);
  art([0,-1],[-3.90,-4,1.90],0.65,0.85,28);
  plant(3.95,-3.38,0,1.0);
  art([0,-1],[3.95,-4,2.16],0.73,0.60,47);

  // North: smaller windows, distinct garden views and irregular printed folds.
  for (const [x,k] of [[-1.8,31],[1.4,32]]) {
    box(x-0.86,3.91,0.90,x+0.86,3.99,2.40,"roomOak");
    B.panel([0,1],[x,3.90,1.65],1.6,1.4,`roomGardenWindow#${k}`,null,0.01);
    box(x-0.96,3.66,0.88,x+0.96,3.99,0.95,"roomOak");
    box(x-1.22,3.64,2.56,x+1.22,3.69,2.61,"roomOak");
    for (const side of [-1,1]) {
      let offset = 0;
      const widths = side < 0 ? [0.055,0.092,0.067,0.105,0.074] : [0.081,0.058,0.098,0.071,0.092];
      for (const [j,width] of widths.entries()) {
        const cx = x + side * (0.78 + offset);
        const depth = [0.04,0.11,0.065,0.02,0.085][(j + k) % 5];
        box(Math.min(cx,cx+side*width),3.72+depth,0.20+(j%3)*0.017,
          Math.max(cx,cx+side*width),3.92,2.53,`roomCurtain#${k * 20 + (side + 1) * 3 + j}`);
        offset += width * 0.91;
      }
    }
    plant(x+0.50,3.77,0.95,0.38);
    box(x-0.59,3.70,0.95,x-0.31,3.88,1.00,`roomBook#${k+70}`);
    round(x-0.45,3.78,1.00,0.17,0.065,0.045,"roomCeramic");
  }
  art([0,1],[-4.40,4,2.13],0.64,0.64,48);
  art([0,1],[3.62,4,1.92],0.90,0.85,49);
  art([0,1],[3.72,4,1.12],0.68,0.42,50);
  B.panel([0,1],[-0.05,4,2.09],0.46,0.46,"roomClock",null,0.04);
  // Oak radiator enclosure: a single, irregular perforation pattern, no fin grid.
  box(0.5,3.70,0.18,2.35,3.95,0.73,{ side: "roomOak", yn: "roomRadiatorCover" });
  box(0.46,3.64,0.73,2.39,3.97,0.78,"roomOak");
  box(2.39,3.82,0.06,2.43,3.86,0.6,"metal");
  round(2.41,3.84,0.57,0.08,0.065,0.065,"roomCeramic");

  // Reading corner stays entirely west of the camera clearance envelope.
  for (const x of [-4.57,-3.84]) for (const y of [2.48,3.20]) box(x,y,0,x+0.07,y+0.07,0.24,"roomOak");
  cushion(-4.18,2.88,0.22,1.08,1.02,0.24,"roomCushion#4");
  cushion(-4.18,2.77,0.46,0.80,0.73,0.19,"roomCushion#4");
  cushion(-4.18,3.28,0.49,1.0,0.19,0.64,"roomCushion#4");
  for (const x of [-4.68,-3.68]) cushion(x,2.88,0.46,0.16,1.0,0.30,"roomCushion#4");
  cushion(-4.18,3.10,0.65,0.45,0.16,0.35,"roomLinen");
  round(-3.6,3.56,0,0.055,0.23,0.23,"roomDark");
  round(-3.6,3.56,0.055,1.57,0.025,0.025,"roomOak");
  round(-3.6,3.56,1.62,0.37,0.28,0.18,"roomLinen");
  B.lamp(-3.6,3.56,1.63,0.27,0.27);

  // Central objects all end below 0.8 m, including the mug and vase.
  B.flat(-1.8,-1.32,2.6,1.32,0.008,"roomRug");
  for (const x of [-0.65,0.65]) for (const y of [-0.38,0.38]) box(x,y,0.015,x+0.07,y+0.07,0.43,"roomOak");
  cushion(0.1,0,0.42,1.90,1.10,0.10,"roomOak");
  box(-0.55,-0.22,0.52,-0.12,0.12,0.56,"roomBook#51");
  box(-0.49,-0.19,0.56,-0.08,0.13,0.59,"roomBook#52");
  round(0.48,0.13,0.52,0.025,0.24,0.24,"roomDark");
  round(0.48,0.13,0.545,0.17,0.08,0.055,"roomCeramic");
  round(0.12,-0.25,0.52,0.12,0.065,0.065,"roomCeramic");
  round(0.12,-0.25,0.641,0.002,0.05,0.05,"bark");
  box(0.72,-0.30,0.52,0.79,-0.1,0.545,"roomDark");

  // Shallow pendant: its lowest face is above the 2.7 m safety plane.
  round(0,0,2.94,0.055,0.14,0.14,"roomOak");
  round(0,0,2.86,0.08,0.025,0.025,"roomDark");
  round(0,0,2.74,0.13,0.66,0.57,"roomLinen",24);
  B.lamp(0,0,2.75,0.85,0.85);
  for (const x of [-2.5,2.5]) for (const y of [-2,2]) B.lamp(x,y,2.99,0.18,0.18);
}

function testRoom(B) {
  B.room(-5, -4, 5, 4, 3, { floor: "test#4", ceiling: "test#5", walls: ["test#0", "test#1", "test#2", "test#3"], floorTile: 2.5, ceilingTile: 2.5 });
  for (const [cx, cy, sx, sy, h, k] of [[3.9, 2.9, 1.2, 1.0, 2.2, 6], [-3.9, -2.9, 1.0, 1.2, 1.4, 7], [4.1, -2.8, 0.8, 0.8, 1.0, 6], [-4.2, 2.7, 0.6, 0.6, 3.0, 7], [0, 0, 0.9, 0.9, 0.75, 6]])
    B.box(cx - sx / 2, cy - sy / 2, 0, cx + sx / 2, cy + sy / 2, h, `test#${k}`, 1);
}

function corridor(B) {
  const X = 20, Y = 1.2, H = 2.8;
  B.room(-X, -Y, X, Y, H, { floor: "tiles", ceiling: "ceiling", walls: ["concreteWall", "paint", "brick", "paint"], floorTile: 1.2, wallTile: 1.6 });
  // Wood dado up to a rail at 1 m, on both long walls.
  for (const side of [-1, 1]) {
    B.panel([0, side], [0, side * Y, 0.5], 2 * X, 1.0, "wood", 0.8, 0.002);
    B.panel([0, side], [0, side * Y, 1.02], 2 * X, 0.05, "metal", 0.5, 0.004);
  }
  for (let x = -18; x <= 18; x += 4) {
    const side = Math.round(x / 4) % 2 === 0 ? 1 : -1;
    B.panel([0, side], [x, side * Y, 1.05], 0.95, 2.1, `door#${x}`, null, 0.008);
    B.panel([0, side], [x + 0.8, side * Y, 1.75], 0.22, 0.12, "noticeBoard#1", null, 0.008);
    B.panel([0, side], [x - 0.7, side * Y, 1.2], 0.08, 0.12, "metal", null, 0.008);
    B.panel([0, -side], [x + 1.4, -side * Y, 1.6], 0.9, 0.6 + (x % 3 === 0 ? 0.3 : 0), x % 8 === 0 ? `noticeBoard#${x}` : `poster#${x + 40}`);
    B.panel([0, side], [x + 2.2, side * Y, 1.65], 0.6, 0.8, `frame#${x + 60}`);
    B.panel([0, -side], [x - 0.6, -side * Y, 1.55], 0.5, 0.7, `poster#${x + 80}`);
    if (x % 12 === 2) B.panel([0, side], [x + 2, side * Y, 0.6], 0.35, 0.6, "extinguisher", null, 0.008);
    B.lamp(x + 2, 0, H, 1.2, 0.3);
  }
  B.panel([1, 0], [X, 0, 1.2], 2.0, 2.4, "window#9");
  B.panel([-1, 0], [-X, 0, 1.05], 1.6, 2.1, "door#99");
  B.panel([-1, 0], [-X, 0, 2.4], 0.4, 0.2, "sign");
  B.box(-X, -Y, 0, -X + 0.5, -Y + 0.5, 0.9, "cardboard", 0.5);
  B.box(X - 0.6, Y - 0.45, 0, X, Y, 1.2, { side: "metal", top: "metal" }, 0.6);
}

function warehouse(B) {
  const X = 15, Y = 10, H = 8;
  B.room(-X, -Y, X, Y, H, { floor: "concrete", ceiling: "metal", walls: ["concreteWall", "brick", "concreteWall", "brick"], floorTile: 3, wallTile: 3, ceilingTile: 2 });
  // Racks in rows along x; aisles at y = 0 and y = +-4.
  for (const y of [-6.6, -2.6, 1.4, 5.4]) {
    B.box(-10, y, 0, 10, y + 1.2, 4.5, { side: "rackFront", top: "cardboard", xp: "metal", xn: "metal" }, 4.5);
  }
  for (const y of [-0.05, 3.95, -4.05]) B.flat(-12, y - 0.05, 12, y + 0.05, 0.003, "floorLine", 1);
  for (let x = -12; x <= 12; x += 6) B.panel([0, 1], [x, Y, 5.5], 2.4, 1.2, `window#${x + 20}`);
  B.panel([-1, 0], [-X, -3, 2.0], 4, 4, "metal");
  B.panel([1, 0], [X, 6, 1.5], 1.2, 1.6, "noticeBoard#7");
  B.box(12, -8.5, 0, 13.2, -7.3, 1.2, "cardboard", 0.6);
  B.box(12.3, -8.2, 1.2, 13.0, -7.5, 1.9, "cardboard", 0.6, { outline: false });
  B.box(-13.5, 7, 0, -12.3, 8.6, 1.0, "cardboard", 0.6);
  // The end walls the aisle loop turns towards: dock doors, pallets, pipes,
  // cabinets and signs, so a turn does not see only brick.
  for (const [sx, f] of [[X, -1], [-X, 1]]) {
    const at = (y, z, w, h, mat, tile = null) => B.panel([-f, 0], [sx, y, z], w, h, mat, tile, 0.02);
    for (const [y, k] of [[-5.5, 1], [3.0, 2]]) {
      at(y, 2.0, 3.2, 4.0, `rollDoor#${k + (sx > 0 ? 0 : 4)}`);
      B.box(sx + f * 0.25 - 0.15, y - 1.8, 0, sx + f * 0.25 + 0.15, y - 1.62, 1.1, "marking", 0.3, { outline: false });
      B.box(sx + f * 0.25 - 0.15, y + 1.62, 0, sx + f * 0.25 + 0.15, y + 1.8, 1.1, "marking", 0.3, { outline: false });
    }
    at(-1.2, 1.4, 0.9, 1.4, `cabinet#${sx}`);
    at(0.1, 1.2, 0.35, 0.6, "extinguisher");
    at(-1.0, 2.9, 0.8, 0.4, "sign");
    at(7.2, 1.6, 1.4, 1.0, `poster#${sx + 40}`);
    at(-8.3, 1.5, 1.2, 1.6, `noticeBoard#${sx + 3}`);
    // Pipes along the wall at two heights, and a downpipe.
    B.box(sx + f * 0.15 - 0.06, -Y + 0.2, 4.6, sx + f * 0.15 + 0.06, Y - 0.2, 4.72, "metal", 1, { outline: false });
    B.box(sx + f * 0.12 - 0.04, -Y + 0.2, 3.7, sx + f * 0.12 + 0.04, Y - 0.2, 3.78, "paintBlue", 1, { outline: false });
    B.box(sx + f * 0.12 - 0.05, 0.9 - 0.05, 0, sx + f * 0.12 + 0.05, 0.9 + 0.05, 4.6, "metal", 1, { outline: false });
    // Pallets of boxes waiting by the doors.
    const px = sx + f * 1.1;
    for (const [y, n] of [[-8.2, 2], [-2.6, 1], [6.6, 3], [8.4, 1]]) {
      B.box(px - 0.6, y - 0.5, 0, px + 0.6, y + 0.5, 0.15, "wood", 0.5, { outline: false });
      for (let j = 0; j < n; j++) {
        const w = 0.5 - 0.06 * j;
        B.box(px - w, y - 0.45 + 0.04 * j, 0.15 + 0.5 * j, px + w, y + 0.45 - 0.04 * j, 0.65 + 0.5 * j, `cardboard#${j + n}`, 0.6, { outline: j === 0 });
      }
    }
  }
  for (let x = -10; x <= 10; x += 5) for (const y of [-6, 0, 6]) B.lamp(x, y, H, 1.4, 0.4);
}

/** Along the sidewalk, looking across the street and ahead. */
function sidewalkPose(s) {
  const q = shuttle(s, -40, 40, 1.4);
  const step = 2 * Math.PI * 0.95 * s;
  return {
    p: [q.x, -5.9 + 0.2 * Math.sin(0.2 * s) + 0.03 * Math.sin(step / 2), 1.6 + 0.03 * Math.cos(step)],
    yaw: q.heading + Math.sign(q.v || 1) * (0.7 + 0.3 * Math.sin(0.3 * s)) * Math.tanh(3 * Math.abs(q.v)),
    pitch: 0.02 + 0.05 * Math.sin(0.4 * s),
    roll: 0.02 * Math.sin(step / 2),
  };
}

function street(B) {
  const X = 60;
  B.flat(-X, -4, X, 4, 0, "asphalt", 4);
  B.flat(-X, -7, X, -4, 0.12, "sidewalk", 2);
  B.flat(-X, 4, X, 7, 0.12, "sidewalk", 2);
  B.panel([0, 1], [0, -4, 0.06], 2 * X, 0.12, "concreteWall", 1, 0);
  B.panel([0, -1], [0, 4, 0.06], 2 * X, 0.12, "concreteWall", 1, 0);
  for (let x = -X + 3; x < X; x += 6) B.flat(x, -0.08, x + 3, 0.08, 0.004, "marking", 1);
  // Buildings: facades at y = -/+7, varied widths and heights.
  let k = 0;
  for (const side of [-1, 1]) {
    let x = -X;
    while (x < X) {
      const w = 8 + ((k * 7) % 5) * 2, h = 9 + ((k * 13) % 7) * 2.5;
      const look = ["facadeA", "facadeB", "facadeC"][k % 3];
      const y0 = side < 0 ? -17 : 7, y1 = side < 0 ? -7 : 17;
      B.box(x, y0, 0, Math.min(X, x + w - 0.6), y1, h, { side: `${look}#${k}` }, 8);
      if (k % 2 === 0) B.panel([0, side], [x + w / 2, side * 7, 1.8], Math.min(5, w - 2), 3.4, `shopfront#${k}`, null, 0.02);
      x += w;
      k++;
    }
  }
  // Parked cars, trees, lamp posts.
  for (const [x, y] of [[-35, -3.1], [-12, -3.1], [-5, 3.1], [9, -3.1], [22, 3.1], [38, -3.1], [45, 3.1]]) {
    B.box(x - 2.1, y - 0.85, 0.15, x + 2.1, y + 0.85, 1.45, { side: `carSide#${x}`, xp: "carEnd", xn: "carEnd", top: "metal" }, 1);
  }
  for (let x = -50; x <= 50; x += 12.5) {
    for (const y of [-4.5, 4.5]) {
      const xx = x + (y > 0 ? 6 : 0);
      B.box(xx - 0.15, y - 0.15, 0.12, xx + 0.15, y + 0.15, 2.6, "bark", 0.5, { outline: false });
      B.box(xx - 1.3, y - 1.1, 2.6, xx + 1.3, y + 1.1, 4.8, "leaves", 1.2, { bottom: true });
    }
    B.box(x + 3 - 0.06, -4.36, 0.12, x + 3 + 0.06, -4.24, 5.5, "metal", 1, { outline: false });
  }
  // Benches, bins, bollards, signs.
  for (let x = -54; x <= 54; x += 9) {
    for (const y of [-1, 1]) {
      const yy = y * 6.6, xx = x + (y > 0 ? 4 : 0);
      if ((x / 9) % 2 === 0) B.box(xx - 0.9, yy - 0.2, 0.12, xx + 0.9, yy + 0.2, 0.55, { side: "wood", top: "wood" }, 0.6, { outline: false });
      else B.box(xx - 0.25, yy - 0.25, 0.12, xx + 0.25, yy + 0.25, 1.0, { side: "metal", top: "metal" }, 0.5, { outline: false });
      B.box(xx + 2.4 - 0.08, y * 4.25 - 0.08, 0.12, xx + 2.4 + 0.08, y * 4.25 + 0.08, 0.9, "marking", 0.3, { outline: false });
      B.panel([0, y], [xx + 3.2, y * 7, 2.4], 0.8, 1.1, `poster#${x + 200 + y}`, null, 0.02);
    }
  }
  // Sky: a box far away.
  const S = 250;
  for (const [f, c] of [[[0, 1], [0, S, 60]], [[0, -1], [0, -S, 60]], [[1, 0], [S, 0, 60]], [[-1, 0], [-S, 0, 60]]]) B.panel(f, c, 2 * S, 180, "sky", null, 0);
  B.quad([-S, -S, 150], [S, -S, 150], [S, S, 150], [-S, S, 150], "sky#2");
  B.flat(-S, -S, S, S, -0.01, "concrete", 6);
}

export const SCENES = {
  room: {
    label: "Living room (10 × 8 m)",
    build: livingRoom,
    ambient: 0.38,
    lights: [
      ...[[-2.5, -2, 2.85], [2.5, -2, 2.85], [-2.5, 2, 2.85], [2.5, 2, 2.85]].map((p) => ({ p, i: 0.48, r: 3.2 })),
      { p: [0, 0, 2.73], i: 0.35, r: 3.5 },
      { p: [-3.6, 3.56, 1.61], i: 0.24, r: 1.8 },
    ],
    sun: null,
    aoBox: [-5, -4, 0, 5, 4, 3],
    bounds: [-5, -4, 0, 5, 4, 3],
    paths: ROOM_PATHS,
    manual: { p: [0, -2.4, 1.4], yaw: Math.PI / 2, min: [-3.25, -2.65, 0.9], max: [3.25, 2.65, 2.6] },
    people: [
      { a: [-3, 2.9], b: [3, 2.9], speed: 1.1, phase: 0 },
      { a: [-3.2, -2.9], b: [3.2, -2.9], speed: 0.9, phase: 4 },
      { a: [3.3, -2], b: [3.3, 2], speed: 0.8, phase: 1 },
    ],
    view: { pos: [-2, -10.5, 9], target: [0, 0, 0.8] },
  },
  corridor: {
    label: "Office corridor (40 × 2.4 m)",
    build: corridor,
    ambient: 0.3,
    lights: [-15, -9, -3, 3, 9, 15].map((x) => ({ p: [x, 0, 2.75], i: 0.7, r: 3.0 })),
    sun: null,
    aoBox: [-20, -1.2, 0, 20, 1.2, 2.8],
    bounds: [-20, -1.2, 0, 20, 1.2, 2.8],
    paths: {
      side: {
        label: "Walk the corridor, looking at the walls",
        pose(s) {
          const q = shuttle(s, -15, 15, 0.9);
          const step = 2 * Math.PI * 0.95 * s;
          return {
            p: [q.x, -0.4 * Math.tanh(3 * q.v) + 0.15 * Math.sin(0.3 * s), 1.5 + 0.02 * Math.cos(step)],
            // Looking at the wall on one side going out, the other coming back.
            yaw: (Math.PI / 2 - 0.4) * Math.tanh(3 * q.v) + 0.25 * Math.sin(0.3 * s),
            pitch: -0.05 + 0.04 * Math.sin(0.5 * s),
            roll: 0.02 * Math.sin(step / 2),
          };
        },
      },
      forward: {
        label: "Walk down the corridor and back (facing forward)",
        pose(s) {
          const q = shuttle(s, -15, 15, 1.0);
          const step = 2 * Math.PI * 0.95 * s;
          return {
            p: [q.x, 0.2 * Math.sin(0.27 * s), 1.5 + 0.025 * Math.cos(step)],
            yaw: q.heading + 0.25 * Math.sin(0.4 * s),
            pitch: -0.06 + 0.04 * Math.sin(0.5 * s),
            roll: 0.02 * Math.sin(step / 2),
          };
        },
      },
    },
    manual: { p: [-15, 0, 1.5], yaw: 0, min: [-19.4, -0.8, 0.9], max: [19.4, 0.8, 2.4] },
    people: [
      { a: [-18, 0.5], b: [18, 0.5], speed: 1.2, phase: 6 },
      { a: [-12, -0.6], b: [16, -0.6], speed: 1.0, phase: 20 },
      { a: [-5, 0.2], b: [10, 0.2], speed: 0.8, phase: 3 },
      { a: [-18, -0.2], b: [0, -0.2], speed: 1.4, phase: 9 },
    ],
    view: { pos: [-22, -12, 10], target: [-4, 0, 1] },
  },
  warehouse: {
    label: "Warehouse (30 × 20 × 8 m)",
    build: warehouse,
    ambient: 0.28,
    lights: [[-10, -2, 7.5], [0, -2, 7.5], [10, -2, 7.5], [-10, 4, 7.5], [0, 4, 7.5], [10, 4, 7.5]].map((p) => ({ p, i: 1.0, r: 7 })),
    sun: null,
    aoBox: [-15, -10, 0, 15, 10, 8],
    bounds: [-15, -10, 0, 15, 10, 8],
    paths: {
      aisles: {
        label: "Loop through two aisles (cart, 1.2 m/s)",
        pose(s) {
          const q = stadium(1.2 * s, -9, 9, 0, 4);
          return {
            p: [q.p[0], q.p[1], 1.6 + 0.01 * Math.sin(7 * s)],
            yaw: q.heading + 0.75 + 0.3 * Math.sin(0.35 * s),
            pitch: 0.05 + 0.08 * Math.sin(0.3 * s),
            roll: 0.01 * Math.sin(5 * s),
          };
        },
      },
      high: {
        label: "Fly along the racks (drone, 4 m up)",
        pose(s) {
          const q = shuttle(s, -9, 9, 1.4);
          return {
            p: [q.x, 0.2 * Math.sin(0.4 * s), 3.2 + 0.8 * Math.sin(0.21 * s)],
            yaw: -Math.PI / 2 + 0.9 * Math.sin(0.25 * s),
            pitch: -0.25 + 0.15 * Math.sin(0.33 * s),
            roll: 0.08 * Math.sin(0.9 * s),
          };
        },
      },
    },
    manual: { p: [-12, 0, 1.6], yaw: 0, min: [-14.3, -9.3, 0.9], max: [14.3, 9.3, 7.3] },
    people: [
      { a: [-12, 0.6], b: [12, 0.6], speed: 1.2, phase: 2 },
      { a: [-12, 3.4], b: [12, 3.4], speed: 1.0, phase: 12 },
      { a: [12.5, -8], b: [12.5, 8], speed: 1.1, phase: 5 },
      { a: [-12, -4], b: [12, -4], speed: 1.3, phase: 0 },
    ],
    view: { pos: [-6, -24, 20], target: [0, 0, 1] },
  },
  street: {
    label: "City street (outdoors)",
    build: street,
    ambient: 0.5,
    lights: [],
    sun: { dir: [-0.4, 0.5, -0.75], i: 0.75 },
    aoBox: null,
    bounds: [-60, -17, 0, 60, 17, 20],
    paths: {
      sidewalk: {
        label: "Walk along the sidewalk",
        pose: sidewalkPose,
      },
      crowd: {
        label: "Walk along the sidewalk, people crossing in front",
        pose: sidewalkPose,
        // In place of the scene's: to and fro in the road, 2-5 m from the
        // camera, the first three where it sets off.
        people: [
          { a: [-43, -3.7], b: [-37.6, -3.7], speed: 1.0, phase: 0 },
          { a: [-42.5, -3.1], b: [-37.6, -3.1], speed: 1.15, phase: 3.4 },
          { a: [-42, -2.6], b: [-37.6, -2.6], speed: 1.3, phase: 6.8 },
          { a: [-41, -1.8], b: [-31, -1.8], speed: 1.1, phase: 2 },
          { a: [-32.4, -3.4], b: [-25, -3.4], speed: 1.0, phase: 5 },
          { a: [-38, -1.2], b: [-25, -1.2], speed: 1.2, phase: 9 },
        ],
      },
      drive: {
        label: "Drive down the street (car, 6 m/s, facing forward)",
        // The VIO's watchdog takes over 3 m/s for a lost hand-held phone.
        maxSpeed: 10,
        // At a steady speed only the window's keyframes hold the scale: 12
        // rather than the phone's 7 let it decay more slowly.
        vio: { "config.vio_max_kfs": 12 },
        // Told the sensor's own noise, the VIO keeps the small error in tilt
        // and accelerometer bias it sets off with, and the speed drifts all
        // the way. The phone app's looser noise halves the error.
        toldNoise: "app",
        pose(s) {
          const q = shuttle(s, -45, 45, 6);
          return {
            p: [q.x, -1.8 * Math.tanh(3 * q.v), 1.3],
            yaw: q.heading + 0.05 * Math.sin(0.3 * s),
            pitch: 0.01 * Math.sin(2.1 * s),
            roll: 0.01 * Math.sin(1.7 * s),
          };
        },
      },
    },
    manual: { p: [-30, -5.5, 1.6], yaw: 0.6, min: [-58, -6.5, 0.9], max: [58, 6.5, 15] },
    people: [
      { a: [-50, -6.2], b: [50, -6.2], speed: 1.3, phase: 30 },
      { a: [-50, 5.6], b: [50, 5.6], speed: 1.2, phase: 0 },
      { a: [-30, -5.2], b: [40, -5.2], speed: 1.5, phase: 60 },
      { a: [-40, 6.3], b: [30, 6.3], speed: 1.0, phase: 50 },
      { a: [-20, -6.5], b: [20, -6.5], speed: 0.9, phase: 10 },
      { a: [-45, 5.3], b: [45, 5.3], speed: 1.4, phase: 80 },
    ],
    view: { pos: [-40, -40, 30], target: [-15, 0, 2] },
  },
  drjohnson: {
    label: "Dr Johnson's room (real 3DGS capture)",
    // A real room captured as 3D Gaussian Splatting (Deep Blending's Dr
    // Johnson, from Voxel51's dataset, Apache-2.0, via RNE's
    // assets/environments/voxel51_drjohnson_3dgs), turned so its length
    // runs along x. Its scale is COLMAP's, which looks like metres (a 3.2 m
    // ceiling) but has no measured anchor.
    splat: {
      url: "scenes/drjohnson.splat",
      credit: "Dr Johnson: Deep Blending capture, 3DGS from Voxel51's gaussian_splatting dataset (Apache-2.0)",
    },
    build() {},
    background: 0.3,
    ambient: 0,
    lights: [],
    sun: null,
    aoBox: null,
    bounds: [-7.4, -3.3, 0, 6.3, 3.2, 3.4],
    paths: {
      walk: {
        label: "Walk the length of the room, looking to the side",
        pose(s) {
          const q = shuttle(s, -4.8, 4.4, 0.7);
          const step = 2 * Math.PI * 0.9 * s;
          return {
            p: [q.x, 0.15 + 0.35 * Math.sin(0.23 * s), 1.5 + 0.02 * Math.cos(step)],
            // 50 degrees off the way it walks, for parallax, but not square
            // on to a wall: close up, a capture is blurred and blank
            // wherever its photos did not look.
            yaw: q.heading + 0.9 + 0.25 * Math.sin(0.31 * s),
            pitch: -0.08 + 0.08 * Math.sin(0.5 * s),
            roll: 0.02 * Math.sin(step / 2),
          };
        },
      },
      orbit: {
        label: "Circle in the far end, looking out",
        pose(s) {
          const a = 0.38 * s;
          return {
            p: [3.0 + 1.2 * Math.cos(a), 0.3 + 1.2 * Math.sin(a), 1.5 + 0.1 * Math.sin(1.1 * a)],
            yaw: a + Math.PI / 2 - 0.75,
            pitch: -0.05 + 0.1 * Math.sin(0.7 * s),
            roll: 0.04 * Math.sin(0.6 * s),
          };
        },
      },
    },
    manual: { p: [3.0, 0.3, 1.5], yaw: Math.PI, min: [-6.6, -1.2, 0.6], max: [5.6, 2.2, 2.8] },
    people: [],
    view: { pos: [-3, -12, 11], target: [0, 0, 1] },
  },
  test: {
    label: "Test room (random shapes, the first version)",
    build: testRoom,
    ambient: 1,
    lights: [],
    sun: null,
    aoBox: null,
    flat: true,
    bounds: [-5, -4, 0, 5, 4, 3],
    paths: ROOM_PATHS,
    manual: { p: [0, -2.4, 1.4], yaw: Math.PI / 2, min: [-4.5, -3.5, 0.9], max: [4.5, 3.5, 2.6] },
    people: [
      { a: [-4, 3.2], b: [3, 3.2], speed: 1.1, phase: 0 },
      { a: [-3.2, -3.0], b: [3.2, -3.0], speed: 0.9, phase: 4 },
      { a: [3.6, -2], b: [3.6, 2], speed: 0.8, phase: 1 },
    ],
    view: { pos: [-2, -10.5, 9], target: [0, 0, 0.8] },
  },
};

/** Where person `k` of a scene is at time t: position (feet), heading,
 * and the phase of their gait. */
export function personAt(route, t) {
  const [ax, ay] = route.a, [bx, by] = route.b;
  const L = Math.hypot(bx - ax, by - ay);
  const d = (((route.phase + route.speed * t) % (2 * L)) + 2 * L) % (2 * L);
  const back = d > L;
  const u = back ? 2 * L - d : d;
  // Ease the turn at each end over half a metre.
  const f = u / L;
  const heading = Math.atan2(by - ay, bx - ax) + (back ? Math.PI : 0);
  return {
    p: [ax + (bx - ax) * f, ay + (by - ay) * f, 0],
    heading,
    gait: (route.phase + route.speed * t) * 2.2,
    turn: smooth(Math.min(u, L - u) / 0.5),
  };
}
