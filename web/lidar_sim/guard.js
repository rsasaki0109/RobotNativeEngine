// Finds the directions in which a scan cannot be trusted, such as those a spoofer falsifies, to keep
// their points from the odometry. Like moving.js, it knows only the scans so far and the poses the
// odometry gave them: it is not told of the spoofer.
//
//  - A point contradicts what is known if its ray went through something that stands, or if it is
//    where rays went through and nothing stood. It agrees if something stands there.
//  - A spoofer falsifies directions, not places. So the evidence is gathered for cells of azimuth and
//    elevation in the sensor's frame. Cells that go on contradicting are distrusted, together with
//    what lies between them.
//  - Distrusted points teach it nothing of the world. A region is trusted again once it agrees with
//    what was learnt before or from other directions, or once its points stay in their places while
//    the platform goes on.
//
// It cannot tell what is false from the first scan on, nor bring back returns that were removed.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./moving.js'));
  else root.LidarSimGuard = factory(root.LidarSimMoving);
})(typeof self !== 'undefined' ? self : this, function (Moving) {
  'use strict';
  const { Space, goOn, place } = Moving;
  const SCAN_S = 0.1;
  const VOXEL = 0.3;
  const MEMORY = 300;       // scans that what is known lasts
  const STRIDE = 2;         // every so many-th point is asked
  const RAY_FROM = 0.6;
  const BEYOND = 1.0;       // a point at least so far behind what stands went through it
  const SOLID = 10;         // scans that something stood, to be known to stand
  const THROUGH = -2;       // verdicts: the ray went through what stands,
  const CAME = -1;          // or the point is where nothing was
  // Cells of 5 degrees.
  const CELL = Math.PI / 36;
  const AZIMUTHS = 72;
  const LOW = -10 * Math.PI / 180;
  const ELEVATIONS = 14;
  const CELLS = AZIMUTHS * ELEVATIONS;
  const LEAST = 3;          // points with a say, for the cell to have one
  const AGAINST = 0.5;      // share of them that contradict
  const FOR = 0.15;
  const DISTRUST = 6;       // score at which a cell is distrusted; it goes up by 2, down by 1
  const TOP = 12;
  const REGION = 6;         // the least cells of a region: a person across the way is smaller
  const USUAL = 0.05;
  const LONG = 0.6;
  const RELEASE = 20;       // scans in which such cells agree, to be trusted again
  const SHADOW_STEP = 0.1;  // way travelled for a scan of the distrusted points to count

  function cellsOf(points) {
    const n = points.length / 4;
    const out = new Int16Array(n);
    for (let i = 0; i < n; i++) {
      const [x, y, z] = [points[4 * i], points[4 * i + 1], points[4 * i + 2]];
      const a = Math.floor((Math.atan2(y, x) + Math.PI) / CELL) % AZIMUTHS;
      const e = Math.max(0, Math.min(ELEVATIONS - 1, Math.floor((Math.atan2(z, Math.hypot(x, y)) - LOW) / CELL)));
      out[i] = a * ELEVATIONS + e;
    }
    return out;
  }

  class ScanGuard {
    constructor() {
      this.space = new Space(MEMORY);   // what the trusted points told
      this.shadow = new Space(MEMORY);  // and the distrusted ones, by the way travelled
      this.shadowAt = null;
      this.poses = [];
      this.score = new Float32Array(CELLS);
      this.distrusted = new Uint8Array(CELLS);
      this.regions = [];  // the cells of each
      this.usual = new Float32Array(CELLS);  // share of the time that the cell contradicted, lately
      this.core = new Uint8Array(CELLS);     // where it did for long
      this.agreed = 0;
      this.marks = null;
    }

    /** Whether something is known to stand at or right beside the point. */
    stands(x, y, z) {
      const { space } = this;
      for (const [a, b, c] of [[0, 0, 0], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]) {
        if (space.stood(x + a * VOXEL, y + b * VOXEL, z + c * VOXEL, SOLID)) return true;
      }
      return false;
    }

    /** What is known says of a point: 1 for; THROUGH or CAME against; 0 nothing. */
    verdict(o, w) {
      const { space } = this;
      if (this.stands(w[0], w[1], w[2])) return 1;
      const d = [w[0] - o[0], w[1] - o[1], w[2] - o[2]];
      const range = Math.hypot(d[0], d[1], d[2]);
      for (let r = RAY_FROM; r < range - BEYOND; r += VOXEL) {
        const g = r / range;
        if (space.stood(o[0] + g * d[0], o[1] + g * d[1], o[2] + g * d[2], SOLID)) return THROUGH;
      }
      return space.came(w[0], w[1], w[2]) ? CAME : 0;
    }

    /**
     * `points`: a scan as [x y z t ...], in the sensor's frame, t in seconds since its start.
     * Returns 1 for each point not to be trusted, else 0. Then tell learn() the scan's pose.
     */
    find(points) {
      const n = points.length / 4;
      const out = new Uint8Array(n);
      this.marks = out;
      if (this.poses.length < 2) return out;
      const from = this.poses[1];
      const to = goOn(this.poses[0], from);
      const world = place(points, from, to);
      const cell = cellsOf(points);
      const good = new Uint16Array(CELLS);
      const bad = new Uint16Array(CELLS);
      const still = new Uint16Array(CELLS);
      const unknown = new Uint16Array(CELLS);
      for (let i = this.space.now % STRIDE; i < n; i += STRIDE) {
        const f = points[4 * i + 3] / SCAN_S;
        const o = [0, 1, 2].map((k) => from[k] + (to[k] - from[k]) * f);
        const w = [world[3 * i], world[3 * i + 1], world[3 * i + 2]];
        const c = cell[i];
        const v = this.verdict(o, w);
        if (v > 0) good[c] += 1;
        else {
          // While a region is distrusted, nothing is learnt there. What stays in its place as the
          // platform goes on is then no evidence against it, though nothing was known to stand there.
          const stays = v !== THROUGH && this.score[c] + this.core[c] > 0 && this.shadow.stood(w[0], w[1], w[2], SOLID);
          if (stays) still[c] += 1;
          if (v < 0 && !stays) bad[c] += 1;
          else unknown[c] += 1;
        }
      }
      const calm = this.calm(good, bad);
      for (let c = 0; c < CELLS; c++) {
        const said = good[c] + bad[c];
        if (said >= LEAST && bad[c] > AGAINST * said) this.score[c] = Math.min(TOP, this.score[c] + 2);
        else if (said >= LEAST && bad[c] < FOR * said && good[c] >= unknown[c]) this.score[c] = Math.max(0, this.score[c] - 1);
        else if (calm[c] && still[c] > 0.5 * unknown[c] && bad[c] <= FOR * said) this.score[c] = Math.max(0, this.score[c] - 0.5);
      }
      this.remember(good, bad, unknown, still);
      this.draw();
      for (let i = 0; i < n; i++) out[i] = this.distrusted[cell[i]];
      return out;
    }

    /** 1 for each cell but those of a region in which much still contradicts. */
    calm(good, bad) {
      const out = new Uint8Array(CELLS).fill(1);
      for (const region of this.regions) {
        let g = 0;
        let b = 0;
        for (const c of region) { g += good[c]; b += bad[c]; }
        if (b > FOR * (g + b)) for (const c of region) out[c] = 0;
      }
      return out;
    }

    /** Keeps the cells that contradicted for long distrusted, until together they agree for a while.
     * In a new corridor or at a corner, little is known that could speak against a false return. */
    remember(good, bad, unknown, still) {
      const { usual, core, score } = this;
      let [g, b, u] = [0, 0, 0];
      for (let c = 0; c < CELLS; c++) {
        usual[c] += USUAL * ((score[c] >= DISTRUST ? 1 : 0) - usual[c]);
        if (usual[c] > LONG) core[c] = 1;
        if (core[c]) { g += good[c] + still[c]; b += bad[c]; u += unknown[c] - still[c]; }
      }
      this.agreed = g > 20 && b < FOR * (g + b) && g > 0.3 * (g + b + u) ? this.agreed + 1 : 0;
      if (this.agreed < RELEASE) return;
      for (let c = 0; c < CELLS; c++) if (core[c]) { core[c] = 0; usual[c] = 0; score[c] = 0; }
      this.agreed = 0;
    }

    /** Draws the distrusted regions round the cells that contradict. */
    draw() {
      const { score, core, distrusted } = this;
      const doubt = (c) => core[c] || score[c] >= DISTRUST;
      distrusted.fill(0);
      this.regions = [];
      const done = new Uint8Array(CELLS);
      for (let first = 0; first < CELLS; first++) {
        if (!doubt(first) || done[first]) continue;
        // Cells that hang together, gaps of one cell between them allowed.
        const open = [first];
        const group = [];
        done[first] = 1;
        while (open.length) {
          const c = open.pop();
          group.push(c);
          const [a, e] = [Math.floor(c / ELEVATIONS), c % ELEVATIONS];
          for (let da = -2; da <= 2; da++) for (let de = -2; de <= 2; de++) {
            if (e + de < 0 || e + de >= ELEVATIONS) continue;
            const next = ((a + da + AZIMUTHS) % AZIMUTHS) * ELEVATIONS + e + de;
            if (doubt(next) && !done[next]) { done[next] = 1; open.push(next); }
          }
        }
        if (group.length >= REGION) this.fill(group);
      }
    }

    /** Distrusts the cells `group` and what lies between them both across and up. */
    fill(group) {
      const turn = Math.floor(group[0] / ELEVATIONS) + AZIMUTHS / 2;
      const rows = new Map();
      const columns = new Map();
      const stretch = (map, k, v) => { const s = map.get(k) ?? [v, v]; map.set(k, [Math.min(s[0], v), Math.max(s[1], v)]); };
      for (const c of group) {
        const a = (Math.floor(c / ELEVATIONS) - turn + 2 * AZIMUTHS) % AZIMUTHS;
        stretch(rows, c % ELEVATIONS, a);
        stretch(columns, a, c % ELEVATIONS);
      }
      const region = [];
      for (const [e, [p, q]] of rows) for (let a = p; a <= q; a++) {
        const column = columns.get(a);
        if (column && e >= column[0] && e <= column[1]) region.push(((a + turn) % AZIMUTHS) * ELEVATIONS + e);
      }
      for (const c of region) this.distrusted[c] = 1;
      this.regions.push(region);
    }

    /** What the trusted points of the scan tell, once the odometry has its pose at the scan's end. */
    learn(points, pose) {
      const { space } = this;
      const from = this.poses[this.poses.length - 1];
      this.poses = [...this.poses.slice(-1), pose.slice()];
      space.now += 1;
      if (!from) return;
      const world = place(points, from, pose);
      space.see(points, world, from, pose, this.marks);
      // Of the distrusted, what stays in its place while the platform goes on is no phantom.
      if (this.shadowAt && Math.hypot(...[0, 1, 2].map((k) => pose[k] - this.shadowAt[k])) < SHADOW_STEP) return;
      this.shadowAt = pose.slice(0, 3);
      this.shadow.now += 1;
      if (this.marks.includes(1)) this.shadow.see(points, world, from, pose, this.marks.map((m) => 1 - m));
    }
  }

  return { ScanGuard };
});
