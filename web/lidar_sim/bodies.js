// The bodies of the people and vehicles that move in a scene (movers.js), and of the platforms as
// they are drawn (robots.js): made here from curves and sizes, so there is no file to load.
//
// A Sculptor collects closed surfaces of triangles, each with the names of its paints. Its parts
// go to the LiDAR (sensor/src/movers.rs, `mesh`) and to the page, so both see the same surface.
// In a body's own frame x is forward, y left and z up from the floor, in metres.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimBodies = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  // Fraction of the laser's energy each paint reflects.
  const REFLECTIVITY = {
    body: 0.45, glass: 0.12, lamp: 0.7, lens: 0.6, tail: 0.7, dark: 0.2, chrome: 0.6, plate: 0.8, tyre: 0.1, mast: 0.5, wood: 0.5,
    carton: 0.55, tape: 0.6, wrap: 0.5, drum: 0.4, coat: 0.4, shirt: 0.5, trousers: 0.3, skin: 0.5, hair: 0.15, shoes: 0.2,
    helmet: 0.6, vest: 0.55, band: 0.9, bag: 0.25, sign: 0.6, bed: 0.45, seat: 0.2, beacon: 0.6,
  };

  const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
  const lerp = (a, b, f) => a + f * (b - a);
  const span = (a, b, n) => Array.from({ length: n + 1 }, (_, i) => lerp(a, b, i / n));
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const unit = (a) => { const l = Math.hypot(...a) || 1; return a.map((v) => v / l); };
  /** A curve through [x, value] points, straight between them, its corners rounded over `r`. */
  const curve = (points, r) => {
    const line = (x) => {
      if (x <= points[0][0]) return points[0][1];
      const i = points.findIndex((p) => p[0] >= x);
      if (i < 0) return points[points.length - 1][1];
      const [a, b] = [points[i - 1], points[i]];
      return lerp(a[1], b[1], (x - a[0]) / (b[0] - a[0]));
    };
    return (x) => [-3, -2, -1, 0, 1, 2, 3].reduce((s, k) => s + line(x + (k * r) / 3), 0) / 7;
  };

  class Sculptor {
    constructor() {
      this.byPaint = new Map();
      // Where what is added goes: { at: [x, y, z], turn: radians about z }.
      this.frame = null;
    }

    /** A closed surface: triangles [paint, a, b, c], all wound the same way round. */
    closed(tris) {
      let volume = 0;
      for (const [, a, b, c] of tris) volume += dot(a, cross(b, c));
      const f = this.frame;
      const [s, c] = f ? [Math.sin(f.turn || 0), Math.cos(f.turn || 0)] : [0, 1];
      const put = (p) => (f ? [f.at[0] + c * p[0] - s * p[1], f.at[1] + s * p[0] + c * p[1], f.at[2] + p[2]] : p);
      for (const [paint, p, q, r] of tris) {
        const t = (volume < 0 ? [p, r, q] : [p, q, r]).map((v) => put(v).map((x) => Math.round(x * 1e4) / 1e4));
        const [u, v, w] = t.map((x) => x.join());
        if (u === v || v === w || w === u) continue;  // where two corners of a side are one point
        if (!this.byPaint.has(paint)) this.byPaint.set(paint, []);
        this.byPaint.get(paint).push(t);
      }
      return this;
    }

    /** The surface over closed rings of equally many points, its two ends capped (`cap`: how, or
     * 'joined' for the last ring to meet the first). `paint`: a name, or (ring, point) => name. */
    loft(rings, paint, cap = null) {
      const of = typeof paint === 'function' ? paint : () => paint;
      const n = rings[0].length;
      const tris = [];
      const joined = cap === 'joined';
      for (let i = 0; i + (joined ? 0 : 1) < rings.length; i++) {
        const next = rings[(i + 1) % rings.length];
        for (let k = 0; k < n; k++) {
          const l = (k + 1) % n;
          const p = of(i, k);
          tris.push([p, rings[i][k], next[k], next[l]], [p, rings[i][k], next[l], rings[i][l]]);
        }
      }
      if (joined) return this.closed(tris);
      for (const [ring, turn, at] of [[rings[0], 1, 0], [rings[rings.length - 1], -1, rings.length - 2]]) {
        if (cap) {
          for (const [p, a, b, c] of cap(ring, at > 0)) tris.push(turn > 0 ? [p, a, b, c] : [p, a, c, b]);
          continue;
        }
        const mid = [0, 1, 2].map((j) => ring.reduce((s, p) => s + p[j], 0) / n);
        for (let k = 0; k < n; k++) {
          const [a, b] = [ring[k], ring[(k + 1) % n]];
          tris.push(turn > 0 ? [of(at, k), mid, a, b] : [of(at, k), mid, b, a]);
        }
      }
      return this.closed(tris);
    }

    /** A block with rounded upright edges (radius `r`) and bevelled ones round its top and bottom. */
    block(paint, [x0, x1], [y0, y1], [z0, z1], r = 0.02, bevel = Math.min(r, 0.02), top = 1) {
      const most = 0.499 * Math.min(x1 - x0, y1 - y0);
      const [cx, cy] = [(x0 + x1) / 2, (y0 + y1) / 2];
      const b = Math.min(bevel, 0.45 * (z1 - z0), 0.9 * most);
      const ring = (z, inset, k) => {
        const q = clamp(r - inset, 0.001, most - inset);
        const [hx, hy] = [((x1 - x0) / 2 - inset) * k, ((y1 - y0) / 2 - inset) * k];
        const out = [];
        for (const [sx, sy, from] of [[1, 1, 0], [-1, 1, 1], [-1, -1, 2], [1, -1, 3]]) {
          for (const i of r > 0.012 ? [0, 1, 2, 3] : [0, 1]) {
            const a = (from + i / (r > 0.012 ? 3 : 1)) * (Math.PI / 2);
            out.push([cx + sx * (hx - q) + q * Math.cos(a), cy + sy * (hy - q) + q * Math.sin(a), z]);
          }
        }
        return out;
      };
      return this.loft([ring(z0, b, 1), ring(z0 + b, 0, 1), ring(z1 - b, 0, top), ring(z1, b, top)], paint);
    }

    /** A round tube through `points` ([x, y, z, radius] or [x, y, z, radius forward, radius sideways]), its ends rounded. */
    tube(paint, points, n = 10) {
      const rings = [];
      const add = (i, along, k) => {
        const p = points[i];
        const axis = unit(sub(points[Math.min(i + 1, points.length - 1)], points[Math.max(i - 1, 0)]));
        const helper = Math.abs(axis[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
        const u = unit(cross(helper, axis));  // forward for an upright tube
        const v = cross(axis, u);
        const [ru, rv] = [p[3] * k, (p[4] ?? p[3]) * k];
        rings.push(Array.from({ length: n }, (_, j) => {
          const a = (2 * Math.PI * j) / n;
          return [0, 1, 2].map((c) => p[c] + along * axis[c] + ru * Math.cos(a) * u[c] + rv * Math.sin(a) * v[c]);
        }));
      };
      const last = points.length - 1;
      const round = [[1, 0.05], [0.8, 0.6], [0.4, 0.92]];
      for (const [d, k] of round) add(0, -d * Math.min(points[0][3], points[0][4] ?? 9), k);
      for (let i = 0; i <= last; i++) add(i, 0, 1);
      for (const [d, k] of round.reverse()) add(last, d * Math.min(points[last][3], points[last][4] ?? 9), k);
      return this.loft(rings, paint);
    }

    /** A tube of radius `r` that bends smoothly through `points`. */
    cable(paint, points, r, n = 6, steps = 5) {
      const at = (i) => points[clamp(i, 0, points.length - 1)];
      const out = [];
      for (let i = 0; i + 1 < points.length; i++) {
        for (let s = 0; s < steps; s++) {
          const f = s / steps;
          out.push([0, 1, 2].map((c) => {
            const [a, b, d, e] = [at(i - 1)[c], at(i)[c], at(i + 1)[c], at(i + 2)[c]];
            return b + 0.5 * f * (d - a + f * (2 * a - 5 * b + 4 * d - e + f * (3 * (b - d) + e - a)));
          }));
        }
      }
      return this.tube(paint, [...out, at(points.length)].map((p) => [...p.slice(0, 3), ...[r].flat()]), n);
    }

    /** Upright rings [z, radius forward, radius sideways, x, y]; `square` > 2 fills their corners. */
    stack(paint, rings, n = 18, square = 2) {
      return this.loft(rings.map(([z, rx, ry, x = 0, y = 0]) => Array.from({ length: n }, (_, j) => {
        const a = (2 * Math.PI * j) / n;
        const k = (Math.abs(Math.cos(a)) ** square + Math.abs(Math.sin(a)) ** square) ** (-1 / square);
        return [x + rx * k * Math.cos(a), y + ry * k * Math.sin(a), z];
      })), paint);
    }

    /** A profile [distance along, radius] turned about an axis ('x' or 'y') through `center`;
     * `cap`: 'joined' for a closed profile, which leaves a hole. */
    turned(paint, center, axis, profile, n = 20, cap = null) {
      return this.loft(profile.map(([d, r]) => Array.from({ length: n }, (_, j) => {
        const a = (2 * Math.PI * j) / n;
        const [c, s] = [r * Math.cos(a), r * Math.sin(a)];
        return axis === 'x' ? [center[0] + d, center[1] + c, center[2] + s] : [center[0] + c, center[1] + d, center[2] + s];
      })), paint, cap);
    }

    /** What the LiDAR and the page take: one `mesh` part per paint. */
    parts() {
      return [...this.byPaint].map(([paint, tris]) => {
        const at = new Map();
        const positions = [];
        const indices = tris.flat().map((p) => {
          const key = p.join();
          if (!at.has(key)) { at.set(key, at.size); positions.push(...p); }
          return at.get(key);
        });
        return { type: 'mesh', paint, positions, indices, reflectivity: REFLECTIVITY[paint] ?? 0.4 };
      });
    }
  }

  // --- cars ------------------------------------------------------------------------------------

  /** A car's body: the lower one with its wheel arches, and the cabin on it.
   * `deck`, `roof`: heights along x; `half`: half the width; `axles`, `wheel`: where and how big. */
  function carBody(m, o) {
    const [tail, nose] = o.ends;
    const deck = curve(o.deck, 0.12);
    const arch = o.wheel + 0.065;
    const sill = o.sill ?? 0.21;
    const floor = sill - 0.02;
    const ease = (x) => {  // 0 along the car, to 1 at its very ends
      const d = Math.min(x - tail, nose - x);
      const u = clamp(1 - d / o.round, 0, 1);
      return 1 - Math.sqrt(1 - u * u);
    };
    const seams = o.seams || [];
    const xs = [
      ...span(tail, nose, 24), ...[0.012, 0.04, 0.09, 0.16].flatMap((d) => [tail + d, nose - d]),
      ...seams.flatMap((x) => [x - 0.006, x + 0.006]), nose - o.lamps, tail + o.tails,
      ...o.axles.flatMap((a) => [-arch - 0.008, arch + 0.008, ...span(0, Math.PI, 12).map((t) => arch * Math.cos(t))].map((d) => a + d)),
    ].sort((a, b) => a - b).filter((x, i, all) => i === 0 || x - all[i - 1] > 0.003);
    const lampsFrom = nose - o.lamps - 0.001;
    const tailsTo = tail + o.tails + 0.001;
    const half = (x) => {
      const e = ease(x);
      const w = o.half * (1 - o.pinch * e);
      const top = deck(x) - o.drop * e;
      const axle = o.axles.find((a) => Math.abs(x - a) <= arch + 1e-9);
      const under = floor + 0.08 * e;
      const lip = Math.max(sill + 0.08 * e, axle === undefined ? 0 : o.wheel + Math.sqrt(Math.max(0, arch ** 2 - (x - axle) ** 2)));
      const mid = Math.max(top - o.lampBand[0], lip + 0.02);
      const shoulder = Math.max(top - o.lampBand[1], mid + 0.02);
      const inner = o.half - 0.27;
      return [
        [x, 0, under], [x, inner, under], [x, inner, axle === undefined ? under + 0.001 : lip], [x, w - 0.03, lip],
        [x, w, lerp(lip, mid, 0.45)], [x, w - 0.004, mid], [x, w - 0.02, shoulder], [x, w - 0.055, Math.max(top - 0.03, shoulder + 0.005)],
        [x, w - 0.12, top], [x, w * 0.5, top + 0.02], [x, 0, top + 0.028],
      ];
    };
    const rows = 10;
    const full = (h) => [...h, ...h.slice(1, -1).reverse().map(([x, y, z]) => [x, -y, z])];
    const row = (k) => (k < rows ? k : 2 * rows - 1 - k);
    const paint = (i, k) => {
      const x = (xs[i] + xs[i + 1]) / 2;
      const r = row(k);
      if (r <= 2) return 'dark';
      if (r === 3 && o.cladding) return 'dark';
      if (r === 5 && x > lampsFrom) return 'lens';
      if (r === 5 && x < tailsTo) return 'tail';
      if (r <= 7 && r >= 3 && seams.some((s) => Math.abs(x - s) < 0.006)) return 'dark';
      return 'body';
    };
    // The faces at the ends: strips across, with the lamps outside and the grille between them.
    const cap = (ring, front) => {
      const out = [];
      const h = ring.slice(0, rows + 1);
      const at = (p, f) => [p[0], p[1] * f, p[2]];
      const cols = [-1, -0.56, 0.56, 1];
      for (let r = 0; r < rows; r++) {
        for (let c = 0; c < 3; c++) {
          const name = r <= 2 ? 'dark' : r === 5 ? (c === 1 ? (front && !o.plain ? 'dark' : 'body') : front ? 'lens' : 'tail') : r === 3 && o.cladding ? 'dark' : 'body';
          const [a, b, c2, d] = [at(h[r], cols[c]), at(h[r], cols[c + 1]), at(h[r + 1], cols[c + 1]), at(h[r + 1], cols[c])];
          out.push([name, a, b, c2], [name, a, c2, d]);
        }
      }
      return out;
    };
    m.loft(xs.map((x) => full(half(x))), paint, cap);

    // The cabin.
    const roof = curve(o.roof, o.roofRound ?? 0.07);
    const line = o.roof;
    const [from, to] = [line[0][0], line[line.length - 1][0]];
    const [rearEnd, frontStart] = [line[1][0], line[line.length - 2][0]];
    const high = Math.max(...line.map((p) => p[1]));
    const pillars = o.pillars;
    const cx = [...span(from + 0.001, to - 0.001, 30), ...pillars.flat()].sort((a, b) => a - b).filter((x, i, all) => i === 0 || x - all[i - 1] > 0.004);
    const section = (x) => {
      const base = deck(x) - 0.015;
      const h = Math.max(roof(x), base + 0.006);
      const side = (z) => lerp(o.half - 0.1, o.half - 0.1 - o.lean, clamp((z - base) / (high - base), 0, 1));
      const z = Math.max(base + 0.45 * (h - base), h - 0.09);
      return [[x, 0, base], [x, side(base), base], [x, side(z), z], [x, side(h) - 0.035, h - 0.2 * (h - z)], [x, side(h) * 0.84, h + 0.004], [x, 0, h + 0.022]];
    };
    const crows = 5;
    const cabinPaint = (i, k) => {
      const x = (cx[i] + cx[i + 1]) / 2;
      const r = k < crows ? k : 2 * crows - 1 - k;
      if (r === 0) return 'dark';
      if (r === 1) return pillars.some(([a, b]) => x > a && x < b) ? 'body' : 'glass';
      if (r === 2) return 'body';
      const z = roof(x);
      const glazed = z > deck(x) + (o.rearSill ?? 0.03) && z < high - 0.05;
      if (x > frontStart - 0.02) return z < high - 0.03 ? 'glass' : 'body';
      if (x < rearEnd + 0.02) return glazed ? 'glass' : 'body';
      return 'body';
    };
    m.loft(cx.map((x) => full(section(x))), cabinPaint);
    // Two lights behind each lens, and a line across a front without a grille.
    const band = half(nose - 0.001);
    const [low, up, wide] = [band[5][2], band[6][2], band[5][1]];
    for (const s of [1, -1]) for (const f of [0.66, 0.84]) m.tube('lamp', [[nose - 0.03, s * f * wide, (low + up) / 2, 0.36 * (up - low)], [nose - 0.004, s * f * wide, (low + up) / 2, 0.36 * (up - low)]], 14);
    if (o.plain) m.block('dark', [nose - 0.03, nose + 0.006], [-0.5 * wide, 0.5 * wide], [(low + up) / 2 - 0.018, (low + up) / 2 + 0.018], 0.01, 0.005);
  }

  /** What every car has: mirrors, handles, plates, bumpers, lights low down. */
  function carTrim(m, o) {
    const [tail, nose] = o.ends;
    const w = o.half;
    const [mx, mz] = o.mirror;
    for (const s of [1, -1]) {
      const side = (a, b) => (s > 0 ? [a, b] : [-b, -a]);
      m.block(o.mirrorPaint || 'body', [mx - 0.06, mx + 0.07], side(w - 0.0, w + 0.13), [mz, mz + 0.13], 0.035, 0.03);
      m.block('dark', [mx - 0.02, mx + 0.03], side(w - 0.16, w + 0.02), [mz + 0.01, mz + 0.05], 0.01, 0.008);
      for (const [hx, hz] of o.handles || []) m.block('chrome', [hx - 0.08, hx + 0.08], side(w - 0.02, w + 0.018), [hz, hz + 0.026], 0.008, 0.008);
      m.block('dark', [nose - 0.1, nose + 0.012], side(0.4 * w, 0.72 * w), [0.3, 0.37], 0.02, 0.01);
      m.block('tail', [tail - 0.008, tail + 0.05], side(0.52 * w, 0.72 * w), [0.33, 0.36], 0.008, 0.005);
    }
    m.block('dark', [nose - 0.1, nose + 0.014], [-0.36 * w, 0.36 * w], [0.27, 0.38], 0.02, 0.012);
    m.block('plate', [nose, nose + 0.02], [-0.165, 0.165], [0.41, 0.515], 0.004, 0.004);
    m.block('plate', [tail - 0.012, tail + 0.02], [-0.165, 0.165], [o.tailPlate ?? 0.48, (o.tailPlate ?? 0.48) + 0.165], 0.004, 0.004);
    m.block('dark', [tail - 0.01, tail + 0.08], [-0.66 * w, 0.66 * w], [0.235, 0.31], 0.02, 0.012);
  }

  const wheelsOf = (radius, width, xs, y, rim) => xs.flatMap((x) => [y, -y].map((side) => (
    { type: 'wheel', paint: 'tyre', center: [x, side, radius], radius, width, rim, reflectivity: REFLECTIVITY.tyre })));

  const CARS = {
    sedan(m) {
      const o = {
        ends: [-2.1, 2.1], half: 0.9, round: 0.42, pinch: 0.15, drop: 0.07, lampBand: [0.21, 0.09], lamps: 0.3, tails: 0.24,
        axles: [1.3, -1.3], wheel: 0.33, deck: [[-2.1, 0.88], [-1.6, 0.93], [0.9, 0.9], [2.1, 0.76]],
        roof: [[-1.72, 0.92], [-0.95, 1.37], [-0.45, 1.425], [0.15, 1.41], [1.02, 0.9]], lean: 0.17,
        pillars: [[-1.73, -1.22], [-0.42, -0.34], [0.82, 1.03]], seams: [0.88, -0.38, -1.02], mirror: [0.68, 0.94], handles: [[-0.2, 0.75], [-1.2, 0.79]],
      };
      carBody(m, o);
      carTrim(m, o);
      m.block('dark', [-1.02, -0.86], [-0.02, 0.02], [1.38, 1.45], 0.015, 0.012);
      return wheelsOf(0.33, 0.21, o.axles, 0.79, 5);
    },
    hatchback(m) {
      const o = {
        ends: [-1.95, 1.95], half: 0.86, round: 0.4, pinch: 0.17, drop: 0.08, lampBand: [0.26, 0.1], lamps: 0.34, tails: 0.16,
        axles: [1.24, -1.3], wheel: 0.31, deck: [[-1.95, 0.95], [-1.0, 0.95], [0.8, 0.92], [1.95, 0.76]],
        roof: [[-1.93, 0.94], [-1.62, 1.42], [-0.7, 1.52], [0.1, 1.5], [1.12, 0.89]], lean: 0.15, rearSill: 0.06,
        pillars: [[-1.94, -1.42], [-0.47, -0.39], [0.9, 1.13]], seams: [0.9, -0.43, -1.05], mirror: [0.72, 0.95], handles: [[-0.26, 0.77], [-1.18, 0.8]],
        tailPlate: 0.62,
      };
      carBody(m, o);
      carTrim(m, o);
      m.block('body', [-1.8, -1.52], [-0.52, 0.52], [1.435, 1.475], 0.02, 0.015);
      return wheelsOf(0.31, 0.19, o.axles, 0.755, 7);
    },
    suv(m) {
      const o = {
        ends: [-2.1, 2.1], half: 0.92, round: 0.36, pinch: 0.12, drop: 0.07, lampBand: [0.24, 0.11], lamps: 0.32, tails: 0.2, cladding: true, sill: 0.29,
        axles: [1.32, -1.3], wheel: 0.37, deck: [[-2.1, 1.05], [-1.0, 1.06], [0.95, 1.03], [2.1, 0.94]],
        roof: [[-2.02, 1.05], [-1.75, 1.56], [-0.9, 1.68], [0.1, 1.67], [1.02, 1.02]], lean: 0.15, rearSill: 0.08,
        pillars: [[-2.03, -1.72], [-1.22, -1.13], [-0.4, -0.32], [0.82, 1.03]], seams: [0.92, -0.36, -1.18], mirror: [0.72, 1.05], handles: [[-0.18, 0.88], [-1.02, 0.9]],
        tailPlate: 0.7,
      };
      carBody(m, o);
      carTrim(m, o);
      for (const y of [0.6, -0.6]) {
        m.tube('chrome', [[-1.5, y, 1.7, 0.016], [-1.4, y, 1.745, 0.016], [-0.1, y, 1.745, 0.016], [0, y, 1.71, 0.016]], 8);
      }
      return wheelsOf(0.37, 0.23, o.axles, 0.8, 5);
    },
    taxi(m) {
      const o = {
        ends: [-2.1, 2.1], half: 0.85, round: 0.3, pinch: 0.12, drop: 0.06, lampBand: [0.24, 0.09], lamps: 0.24, tails: 0.14,
        axles: [1.36, -1.3], wheel: 0.32, deck: [[-2.1, 1.0], [-1.0, 0.99], [1.1, 0.97], [2.1, 0.88]],
        roof: [[-2.06, 1.0], [-1.86, 1.56], [-0.9, 1.72], [0.35, 1.7], [1.28, 0.96]], lean: 0.12, rearSill: 0.08,
        pillars: [[-2.07, -1.8], [-1.18, -1.1], [-0.1, -0.02], [1.08, 1.29]], seams: [1.12, -0.06, -1.14], mirror: [0.98, 1.0], handles: [[0.12, 0.84], [-0.9, 0.84]],
        tailPlate: 0.62, mirrorPaint: 'chrome',
      };
      carBody(m, o);
      carTrim(m, o);
      m.block('dark', [-0.28, -0.12], [-0.2, 0.2], [1.72, 1.755], 0.02, 0.01);
      m.block('sign', [-0.27, -0.13], [-0.18, 0.18], [1.75, 1.87], 0.05, 0.03);
      return wheelsOf(0.32, 0.19, o.axles, 0.745, 9);
    },
    van(m) {
      const o = {
        ends: [-1.7, 1.7], half: 0.74, round: 0.2, pinch: 0.1, drop: 0.05, lampBand: [0.27, 0.08], lamps: 0.16, tails: 0.09,
        axles: [1.18, -1.05], wheel: 0.28, deck: [[-1.7, 1.02], [0.8, 1.02], [1.25, 0.98], [1.7, 0.9]],
        roof: [[-1.68, 1.0], [-1.6, 1.8], [-0.8, 1.86], [0.7, 1.84], [1.46, 0.94]], lean: 0.08, rearSill: 0.1, roofRound: 0.05,
        pillars: [[-1.69, -1.5], [-0.72, -0.6], [0.12, 0.22], [1.18, 1.47]], seams: [1.02, 0.17, -0.68], mirror: [1.14, 1.05], handles: [[0.32, 0.84], [-0.52, 0.84]],
        tailPlate: 0.5, plain: true, mirrorPaint: 'dark',
      };
      carBody(m, o);
      carTrim(m, o);
      // The rail of the sliding door.
      for (const s of [1, -1]) m.block('dark', [-1.5, -0.7], s > 0 ? [0.715, 0.75] : [-0.75, -0.715], [0.93, 0.95], 0.004, 0.004);
      return wheelsOf(0.28, 0.16, o.axles, 0.645, 0);
    },
    pickup(m) {
      const o = {
        ends: [0.35, 1.7], half: 0.74, round: 0.14, pinch: 0.09, drop: 0.05, lampBand: [0.27, 0.09], lamps: 0.14, tails: 0.001,
        axles: [1.18], wheel: 0.28, deck: [[0.35, 1.0], [1.25, 0.98], [1.7, 0.9]],
        roof: [[0.36, 0.98], [0.42, 1.68], [0.6, 1.74], [0.98, 1.72], [1.52, 0.94]], lean: 0.08, rearSill: 0.1, roofRound: 0.04,
        pillars: [[0.35, 0.54], [1.28, 1.53]], seams: [1.02], mirror: [1.18, 1.04], handles: [[0.55, 0.84]], tailPlate: 0.5, plain: true, mirrorPaint: 'dark',
      };
      carBody(m, o);
      // The bed on its frame, with low sides, and what it carries.
      m.block('dark', [-1.62, 0.5], [-0.36, 0.36], [0.36, 0.56], 0.02);
      m.block('bed', [-1.7, 0.3], [-0.72, 0.72], [0.56, 0.62], 0.01, 0.01);
      for (const s of [1, -1]) {
        const side = (a, b) => (s > 0 ? [a, b] : [-b, -a]);
        m.block('bed', [-1.7, 0.3], side(0.69, 0.725), [0.62, 0.9], 0.006, 0.006);
        for (const x of [-1.3, -0.7, -0.1]) m.block('dark', [x - 0.02, x + 0.02], side(0.725, 0.738), [0.6, 0.86], 0.004, 0.004);
        m.block('dark', [-1.26, -0.84], side(0.46, 0.7), [0.55, 0.57], 0.01, 0.005);
        m.block('tail', [-1.715, -1.68], side(0.44, 0.68), [0.44, 0.53], 0.01, 0.008);
        m.tube('dark', [[0.32, s * 0.6, 0.6, 0.018], [0.32, s * 0.6, 1.62, 0.018]], 8);
        m.block('body', [1.12, 1.25], side(0.74, 0.86), [1.05, 1.22], 0.03, 0.02);
        m.block('dark', [1.14, 1.2], side(0.6, 0.76), [1.06, 1.1], 0.01, 0.008);
      }
      m.tube('dark', [[0.32, -0.6, 1.62, 0.018], [0.32, 0.6, 1.62, 0.018]], 8);
      m.block('bed', [0.27, 0.31], [-0.7, 0.7], [0.62, 1.0], 0.006, 0.006);
      m.block('bed', [-1.72, -1.685], [-0.72, 0.72], [0.62, 0.9], 0.006, 0.006);
      m.block('plate', [-1.735, -1.7], [-0.165, 0.165], [0.4, 0.535], 0.004, 0.004);
      m.block('plate', [1.69, 1.72], [-0.165, 0.165], [0.36, 0.465], 0.004, 0.004);
      cartons(m, [[-0.62, 0.24, 0.62, 0.62, 0.5, 0.42], [-0.6, -0.32, 0.62, 0.6, 0.55, 0.5], [0.0, 0.05, 0.62, 0.45, 0.9, 0.36], [-0.6, 0.2, 1.04, 0.45, 0.4, 0.3], [-1.3, -0.1, 0.62, 0.5, 0.7, 0.34]]);
      return wheelsOf(0.28, 0.16, [1.18, -1.05], 0.645, 0);
    },
  };

  /** Cartons [x, y, bottom, length, width, height], each closed with a strip of tape. */
  function cartons(m, list) {
    for (const [x, y, z, l, w, h] of list) {
      m.block('carton', [x - l / 2, x + l / 2], [y - w / 2, y + w / 2], [z, z + h], 0.006, 0.006);
      m.block('tape', [x - l / 2 - 0.002, x + l / 2 + 0.002], [y - 0.025, y + 0.025], [z + h - 0.09, z + h + 0.002], 0.002, 0.001);
    }
  }

  // --- people ----------------------------------------------------------------------------------

  const HEAD = [[1.5, 0.045, 0.045, 0.03], [1.53, 0.066, 0.05, 0.042], [1.56, 0.082, 0.062, 0.042], [1.6, 0.092, 0.07, 0.036], [1.65, 0.098, 0.076, 0.03],
    [1.69, 0.098, 0.077, 0.027], [1.73, 0.086, 0.069, 0.024], [1.757, 0.058, 0.047, 0.022], [1.77, 0.015, 0.012, 0.022]];

  /** A head with its face, ears and hair (`long`: down to the collar). */
  function head(m, { long = false, helmet = false } = {}) {
    m.tube('skin', [[-0.005, 0, 1.42, 0.056], [0.012, 0, 1.54, 0.052]], 12);
    m.stack('skin', HEAD, 20);
    m.tube('skin', [[0.124, 0, 1.655, 0.007, 0.007], [0.142, 0, 1.615, 0.013, 0.014], [0.128, 0, 1.6, 0.01, 0.015]], 8);
    for (const s of [1, -1]) {
      m.tube('skin', [[0.02, s * 0.077, 1.665, 0.018, 0.009], [0.026, s * 0.077, 1.625, 0.011, 0.008]], 8);
      m.tube('dark', [[0.115, s * 0.031, 1.656, 0.009], [0.115, s * 0.031, 1.654, 0.009]], 6);
      m.tube('hair', [[0.119, s * 0.018, 1.679, 0.006], [0.108, s * 0.048, 1.677, 0.005]], 6);
    }
    // The hair stands a centimetre off the skull; where there is none it hides below the skin.
    const low = long ? 1.43 : 1.555;
    const n = 24;
    const rows = [...span(low, 1.74, 12), 1.765, 1.784, 1.79];
    m.loft(rows.map((z) => Array.from({ length: n }, (_, j) => {
      const a = (2 * Math.PI * j) / n;
      const i = clamp(HEAD.findIndex((r) => r[0] >= z), 1, HEAD.length - 1);
      const f = clamp((z - HEAD[i - 1][0]) / (HEAD[i][0] - HEAD[i - 1][0]), 0, 1.2);
      let [rx, ry, x] = [1, 2, 3].map((c) => lerp(HEAD[i - 1][c], HEAD[i][c], f));
      if (z > 1.74) { const k = Math.sqrt(Math.max(0, 1 - ((z - 1.74) / 0.0505) ** 2)); [rx, ry, x] = [0.081 * k, 0.065 * k, 0.023]; }
      const back = Math.abs(a - Math.PI);  // 0 at the back of the head
      const line = back > 2.2 ? 1.708 : back > 1.35 ? lerp(long ? 1.45 : 1.63, 1.708, (back - 1.35) / 0.85) : low;
      if (long && z < 1.62) [rx, ry, x] = [0.094, 0.072, lerp(0.0, 0.034, clamp((z - 1.43) / 0.19, 0, 1))];
      if (long && z < 1.55 && back > 1.5) [rx, ry, x] = [0.02, 0.05, 0];  // none before the throat
      const off = z > line - 0.004 ? 0.014 : -0.012;
      return [x + Math.max(0.004, rx + off) * Math.cos(a), Math.max(0.004, ry + off) * Math.sin(a), z];
    })), 'hair');
    if (helmet) {
      m.stack('helmet', [[1.688, 0.118, 0.1, 0.02], [1.7, 0.124, 0.106, 0.02], [1.74, 0.12, 0.102, 0.018], [1.785, 0.1, 0.086, 0.015], [1.815, 0.062, 0.054, 0.012], [1.826, 0.01, 0.01, 0.012]], 22);
      m.stack('helmet', [[1.688, 0.05, 0.085, 0.115], [1.7, 0.052, 0.088, 0.115], [1.71, 0.03, 0.07, 0.1]], 18);
      m.tube('helmet', [[-0.07, 0, 1.79, 0.012], [0.0, 0, 1.828, 0.013], [0.09, 0, 1.79, 0.012]], 8);
    }
  }

  const UPPER_ARM = 0.29;
  const FOREARM = 0.27;
  const SHOULDER = [-0.002, 0.186, 1.372];

  /** An arm that does not swing, from the shoulder over the elbow to the hand. */
  function arm(m, s, elbow, hand, sleeve = 'coat', cuff = 0.8) {
    const at = (p, q, f) => p.map((v, i) => lerp(v, q[i], f));
    const shoulder = [SHOULDER[0], s * SHOULDER[1], SHOULDER[2]];
    m.tube(sleeve, [[...shoulder, 0.052], [...at(shoulder, elbow, 0.12), 0.055], [...at(shoulder, elbow, 0.5), 0.05], [...elbow, 0.043], [...at(elbow, hand, 0.4), 0.041], [...at(elbow, hand, cuff), 0.035]], 12);
    m.tube('skin', [[...at(elbow, hand, 0.7), 0.026], [...at(elbow, hand, 0.92), 0.03, 0.024], [...hand, 0.034, 0.02], [...at(elbow, hand, 1.2), 0.022, 0.014]], 10);
  }

  /** The trunk: trousers to the waist, and a jacket to the hips or a shirt tucked in. */
  function trunk(m, { jacket = true, top = 'coat', wide = 1 } = {}) {
    m.stack('trousers', [[0.8, 0.07, 0.13], [0.83, 0.105, 0.162], [0.9, 0.118, 0.172, -0.006], [0.97, 0.108, 0.16], [1.03, 0.098, 0.148], [1.05, 0.05, 0.08]], 20, 2.3);
    if (!jacket) m.stack('dark', [[0.985, 0.1, 0.15], [0.987, 0.12, 0.169], [1.022, 0.12, 0.167], [1.024, 0.1, 0.15]], 20, 2.3);
    const hem = jacket ? [[0.845, 0.115, 0.172], [0.85, 0.13, 0.186, -0.003], [0.95, 0.126, 0.182]] : [[1.0, 0.1, 0.148], [1.005, 0.114, 0.162]];
    m.stack(top, [...hem, [1.08, 0.115 * wide, 0.165 * wide], [1.2, 0.122 * wide, 0.176 * wide, 0.004], [1.3, 0.124 * wide, 0.19, 0.004], [1.36, 0.112, 0.196], [1.4, 0.097, 0.188, -0.002], [1.427, 0.082, 0.158, -0.004],
      [1.453, 0.07, 0.108, -0.005], [1.475, 0.064, 0.074, -0.002], [1.485, 0.05, 0.055]], 22, 2.4);
  }

  /** The swinging arms and walking legs that go with every person; `hold`: +1 or -1 for an arm that does not swing. */
  function gait(hold = 0, sleeve = 'coat') {
    const sides = [1, -1].filter((s) => s !== hold);
    return {
      legs: [{ hip: [0, 0.092, 0.9], phase: 0 }, { hip: [0, -0.092, 0.9], phase: 0.5 }],
      upper_m: 0.43, lower_m: 0.43, radius_m: 0.068, stride_m: 0.62, lift_m: 0.11, drop_m: 0.84, reflectivity: REFLECTIVITY.trousers,
      arms: {
        arms: sides.map((s) => ({ hip: [SHOULDER[0], s * SHOULDER[1], SHOULDER[2]], phase: s > 0 ? 0 : 0.5 })), sleeve,
        upper_m: UPPER_ARM, lower_m: FOREARM + 0.05, radius_m: 0.048, swing_rad: 0.42, bend_rad: 0.35, reflectivity: REFLECTIVITY[sleeve],
      },
    };
  }

  /** Work clothes with a helmet, and a vest with reflecting bands. */
  function vested(m) {
    trunk(m);
    head(m, { helmet: true });
    const ring = (k, g) => [[0.93, 0.136, 0.193], [0.94, 0.14, 0.197], [1.08, 0.13, 0.182], [1.2, 0.134, 0.188, 0.004], [1.3, 0.136, 0.198, 0.004], [1.37, 0.121, 0.186], [1.41, 0.101, 0.165, -0.002], [1.445, 0.084, 0.13, -0.004], [1.455, 0.07, 0.1, -0.004]].map(([z, a, b, x]) => [z, a * k + g, b * k + g, x]);
    m.stack('vest', ring(1, 0.004), 22, 2.4);
    for (const [z, a, b] of [[0.99, 0.145, 0.201], [1.12, 0.14, 0.193]]) m.stack('band', [[z, a - 0.02, b - 0.02], [z + 0.002, a, b, 0.002], [z + 0.048, a, b, 0.002], [z + 0.05, a - 0.02, b - 0.02]], 22, 2.4);
  }

  const PEOPLE = {
    // In a jacket, a bag over the shoulder.
    commuter(m) {
      trunk(m);
      head(m);
      m.tube('coat', [[-0.02, -0.11, 1.44, 0.02], [0.05, 0, 1.45, 0.018], [-0.02, 0.11, 1.44, 0.02]], 8);
      m.block('bag', [-0.17, 0.17], [-0.29, -0.2], [0.82, 1.06], 0.03, 0.02);
      m.cable('bag', [[0.09, -0.205, 1.05], [0.142, -0.07, 1.2], [0.135, 0.05, 1.35], [0.075, 0.115, 1.45], [-0.06, 0.11, 1.45], [-0.13, 0.03, 1.35], [-0.138, -0.08, 1.2], [-0.09, -0.205, 1.05]], 0.012, 8);
      return gait();
    },
    // In a shirt, a backpack on.
    student(m) {
      trunk(m, { jacket: false, top: 'shirt' });
      head(m, { long: true });
      m.block('bag', [-0.29, -0.115], [-0.15, 0.15], [1.0, 1.42], 0.06, 0.04);
      m.block('bag', [-0.335, -0.27], [-0.12, 0.12], [1.03, 1.22], 0.03, 0.025);
      for (const s of [1, -1]) m.tube('bag', [[-0.12, s * 0.09, 1.42, 0.016, 0.024], [0.0, s * 0.105, 1.465, 0.012, 0.024], [0.1, s * 0.1, 1.38, 0.012, 0.024], [0.122, s * 0.1, 1.24, 0.012, 0.022], [0.04, s * 0.165, 1.08, 0.01, 0.018], [-0.1, s * 0.13, 1.04, 0.01, 0.018]], 8);
      return gait(0, 'shirt');
    },
    // Reading a telephone.
    caller(m) {
      trunk(m, { jacket: false, top: 'shirt' });
      head(m);
      arm(m, -1, [0.03, -0.245, 1.12], [0.24, -0.1, 1.24], 'shirt', 0.35);
      m.frame = { at: [0.275, -0.075, 1.25], turn: 0 };
      m.block('dark', [-0.006, 0.006], [-0.037, 0.037], [-0.03, 0.12], 0.004, 0.003);
      m.frame = null;
      return gait(-1, 'shirt');
    },
    // Work clothes: a helmet, and a vest with reflecting bands.
    worker(m) {
      vested(m);
      arm(m, 1, [0.0, 0.25, 1.12], [0.2, 0.13, 1.09]);
      // A clipboard under a hand.
      m.block('wood', [0.17, 0.4], [0.02, 0.22], [1.06, 1.068], 0.01, 0.003);
      m.block('plate', [0.18, 0.38], [0.035, 0.205], [1.067, 1.073], 0.004, 0.002);
      return gait(1);
    },
    // At work too, with a carton before the chest.
    carrier(m) {
      vested(m);
      for (const s of [1, -1]) arm(m, s, [0.03, s * 0.25, 1.11], [0.26, s * 0.2, 1.0]);
      cartons(m, [[0.34, 0, 1.0, 0.32, 0.38, 0.26]]);
      return { ...gait(), arms: null };
    },
  };

  // --- forklifts ---------------------------------------------------------------------------------

  /** A counterbalanced truck, its forks loaded with cartons, with drums, or with a wrapped pallet. */
  function forklift(m, load) {
    // The chassis, the counterweight behind and the hood under the seat.
    m.block('body', [-0.62, 0.52], [-0.5, 0.5], [0.2, 0.52], 0.05, 0.03);
    m.loft([[0.17, 0], [0.2, 0.035], [0.62, 0.035], [0.86, 0.02], [0.95, -0.02], [0.98, -0.09]].map(([z, g]) => {
      const n = 9;
      const ring = [[-0.42, 0.53], ...Array.from({ length: n }, (_, i) => { const a = Math.PI / 2 + (i / (n - 1)) * Math.PI; return [-0.8 + 0.27 * Math.sign(Math.cos(a)) * Math.abs(Math.cos(a)) ** 0.6, 0.53 * Math.sign(Math.sin(a)) * Math.abs(Math.sin(a)) ** 0.5]; }), [-0.42, -0.53]];
      return ring.map(([x, y]) => [x - (x < -0.5 ? g : 0), y * (1 + g), z]);
    }), 'body');
    m.block('dark', [-1.112, -1.08], [-0.3, 0.3], [0.55, 0.72], 0.02, 0.01);
    for (const y of [-0.05, 0.05]) m.block('dark', [-1.118, -1.08], [y - 0.02, y + 0.02], [0.3, 0.42], 0.01, 0.01);
    m.block('dark', [-0.52, 0.1], [-0.36, 0.36], [0.5, 0.82], 0.05, 0.03);
    m.block('dark', [0.1, 0.5], [-0.46, 0.46], [0.52, 0.545], 0.02, 0.01);          // the floor plate
    m.block('body', [0.4, 0.54], [-0.46, 0.46], [0.5, 1.02], 0.04, 0.03);            // the dash
    for (const s of [1, -1]) {
      const side = (a, b) => (s > 0 ? [a, b] : [-b, -a]);
      m.block('dark', [0.14, 0.38], side(0.5, 0.56), [0.24, 0.28], 0.01, 0.01);     // the step
      // Mudguards over the front wheels.
      m.loft(span(0.15 * Math.PI, 0.95 * Math.PI, 8).map((a) => {
        const [c, si] = [Math.cos(a), Math.sin(a)];
        const p = (r, y) => [0.34 + r * c, s * y, 0.28 + r * si];
        return [p(0.31, 0.38), p(0.31, 0.6), p(0.335, 0.6), p(0.335, 0.38)];
      }), 'dark');
      m.tube('dark', [[0.5, s * 0.46, 0.95, 0.026], [0.42, s * 0.46, 1.5, 0.026], [0.28, s * 0.45, 2.07, 0.026]], 10);
      m.tube('dark', [[-0.68, s * 0.46, 0.9, 0.026], [-0.7, s * 0.46, 1.6, 0.026], [-0.62, s * 0.45, 2.07, 0.026]], 10);
      m.block('dark', [-0.72, 0.36], side(0.42, 0.49), [2.05, 2.1], 0.02, 0.012);
      m.block('lamp', [0.5, 0.56], side(0.33, 0.43), [1.52, 1.62], 0.03, 0.02);
      m.tube('dark', [[0.42, s * 0.46, 1.56, 0.012], [0.52, s * 0.4, 1.57, 0.012]], 6);
      m.block('tail', [-0.76, -0.7], side(0.4, 0.46), [1.7, 1.86], 0.01, 0.01);
      // The mast: a fixed channel, the inner one raised in it, a chain and a lift cylinder.
      m.block('dark', [0.62, 0.74], side(0.33, 0.41), [0.07, 2.12], 0.01, 0.008);
      m.block('mast', [0.65, 0.76], side(0.26, 0.32), [0.12, 2.2], 0.01, 0.008);
      m.tube('chrome', [[0.66, s * 0.22, 0.3, 0.024], [0.66, s * 0.22, 1.95, 0.024]], 10);
      m.block('dark', [0.7, 0.715], side(0.13, 0.16), [0.35, 2.02], 0.004, 0.003);
      m.tube('chrome', [[0.36, s * 0.3, 0.45, 0.028], [0.62, s * 0.36, 0.62, 0.028]], 8);  // tilt
      // The forks.
      m.block('mast', [0.8, 0.84], side(0.22, 0.34), [0.1, 0.62], 0.008, 0.006);
      m.loft([[0.8, 0.045], [1.5, 0.035], [1.86, 0.012]].map(([x, h]) => [[x, s * 0.22, 0.1], [x, s * 0.34, 0.1], [x, s * 0.34, 0.1 + h], [x, s * 0.22, 0.1 + h]]), 'mast');
    }
    for (const z of [0.12, 1.1, 2.08]) m.block('dark', [0.6, 0.66], [-0.4, 0.4], [z, z + 0.09], 0.01, 0.008);
    m.block('mast', [0.62, 0.74], [-0.32, 0.32], [2.12, 2.2], 0.01, 0.01);
    // The carriage and its backrest.
    for (const z of [0.18, 0.5]) m.block('dark', [0.76, 0.8], [-0.5, 0.5], [z, z + 0.09], 0.008, 0.006);
    for (const y of [-0.48, -0.24, 0, 0.24, 0.48]) m.block('dark', [0.765, 0.795], [y - 0.014, y + 0.014], [0.55, 1.2], 0.006, 0.005);
    m.block('dark', [0.765, 0.795], [-0.494, 0.494], [1.18, 1.21], 0.006, 0.005);
    // The overhead guard's bars, and the beacon.
    for (const x of span(-0.68, 0.32, 7)) m.block('dark', [x - 0.02, x + 0.02], [-0.45, 0.45], [2.065, 2.1], 0.008, 0.006);
    m.stack('beacon', [[2.1, 0.05, 0.05, -0.6, 0.3], [2.17, 0.048, 0.048, -0.6, 0.3], [2.2, 0.03, 0.03, -0.6, 0.3]], 14);
    // The seat, the wheel, the levers.
    m.block('seat', [-0.42, 0.06], [-0.23, 0.23], [0.8, 0.92], 0.06, 0.035);
    m.loft([[0.88, -0.36], [1.1, -0.4], [1.34, -0.44], [1.38, -0.45]].map(([z, x], i) => [[x, -0.21], [x, 0.21], [x - 0.09, 0.2], [x - 0.09, -0.2]].map(([a, y]) => [a, y * (i === 3 ? 0.8 : 1), z])), 'seat');
    m.tube('dark', [[0.44, 0, 0.98, 0.02], [0.3, 0, 1.12, 0.018]], 8);
    const wheel = Array.from({ length: 21 }, (_, i) => { const a = (2 * Math.PI * i) / 20; return [0.29 + 0.085 * Math.cos(a), 0.15 * Math.sin(a), 1.13 + 0.11 * Math.cos(a), 0.012]; });
    m.tube('dark', wheel, 6);
    for (const y of [-0.22, -0.28, -0.34]) m.tube('dark', [[0.42, y, 1.0, 0.008], [0.38, y, 1.13, 0.014]], 6);
    // The driver, seated: a person's trunk and head, 0.03 m lower and the legs forward.
    m.frame = { at: [-0.2, 0, 0.03] };
    const d = new Sculptor();
    trunk(d);
    head(d, { helmet: true });
    for (const [paint, tris] of d.byPaint) {
      const seated = tris.filter((t) => t.every((p) => p[2] > 0.835));
      if (seated.length === tris.length) m.closed(tris.map((t) => [paint, ...t]));
    }
    for (const s of [1, -1]) arm(m, s, [0.12, s * 0.27, 1.12], [0.44, s * 0.13, 1.12]);
    for (const s of [1, -1]) {
      m.tube('trousers', [[0, s * 0.09, 0.91, 0.08], [0.2, s * 0.11, 0.92, 0.074], [0.4, s * 0.12, 0.9, 0.06], [0.45, s * 0.12, 0.7, 0.052], [0.47, s * 0.12, 0.56, 0.047]], 12);
      m.block('shoes', [0.41, 0.58], [s * 0.12 - 0.045, s * 0.12 + 0.045], [0.52, 0.6], 0.03, 0.025);
    }
    m.frame = null;
    pallet(m, 1.3, 0.145);
    LOADS[load](m, 1.3, 0.145 + 0.144);
    return [...wheelsOf(0.28, 0.2, [0.34], 0.48, 1), ...wheelsOf(0.22, 0.16, [-0.72], 0.44, 1)];
  }

  /** A pallet of boards, its middle at x and its underside at z. */
  function pallet(m, x, z) {
    for (const y of [-0.45, 0, 0.45]) {
      m.block('wood', [x - 0.5, x + 0.5], [y - 0.05, y + 0.05], [z, z + 0.022], 0.002, 0.002);
      for (const d of [-0.43, 0, 0.43]) m.block('wood', [x + d - 0.07, x + d + 0.07], [y - 0.05, y + 0.05], [z + 0.022, z + 0.1], 0.002, 0.002);
    }
    for (const d of [-0.43, 0, 0.43]) m.block('wood', [x + d - 0.05, x + d + 0.05], [-0.55, 0.55], [z + 0.1, z + 0.122], 0.002, 0.002);
    for (const y of span(-0.5, 0.5, 6)) m.block('wood', [x - 0.5, x + 0.5], [y - 0.05, y + 0.05], [z + 0.122, z + 0.144], 0.002, 0.002);
  }

  const LOADS = {
    cartons(m, x, z) {
      const list = [];
      for (const dx of [-0.24, 0.24]) for (const y of [-0.35, 0, 0.35]) for (const k of [0, 1]) if (!(k && dx > 0 && y > 0)) list.push([x + dx, y, z + 0.33 * k, 0.465, 0.335, 0.325]);
      cartons(m, list);
    },
    drums(m, x, z) {
      for (const dx of [-0.25, 0.25]) {
        for (const y of [-0.27, 0.27]) {
          const at = (h, r) => [z + h, r, r, x + dx, y];
          m.stack('drum', [at(0, 0.215), at(0.01, 0.228), at(0.025, 0.222), at(0.24, 0.222), at(0.255, 0.23), at(0.27, 0.222), at(0.5, 0.222), at(0.515, 0.23), at(0.53, 0.222), at(0.75, 0.222), at(0.765, 0.228), at(0.77, 0.212), at(0.755, 0.205)], 20);
        }
      }
    },
    wrapped(m, x, z) {
      m.block('wrap', [x - 0.48, x + 0.48], [-0.52, 0.52], [z, z + 0.92], 0.05, 0.03);
      m.block('plate', [x + 0.48, x + 0.485], [-0.1, 0.11], [z + 0.5, z + 0.78], 0.002, 0.001);
    },
  };
  const FORKLIFTS = Object.fromEntries(Object.keys(LOADS).map((load) => [load, (m) => forklift(m, load)]));

  const KINDS = { car: CARS, person: PEOPLE, forklift: FORKLIFTS };
  const made = new Map();
  /** The body `name` of a kind of mover: { parts, gait? }, as sensor/src/movers.rs takes them. */
  function body(kind, name) {
    const key = `${kind} ${name}`;
    if (!made.has(key)) {
      const m = new Sculptor();
      const more = KINDS[kind][name](m);
      made.set(key, Array.isArray(more) ? { parts: [...m.parts(), ...more] } : { parts: m.parts(), gait: more });
    }
    return made.get(key);
  }

  return { Sculptor, KINDS, body, head, trunk, arm, gait };
});
