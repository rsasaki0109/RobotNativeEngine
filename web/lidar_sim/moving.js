// Finds the points of a scan that are on things that move, to keep them from the odometry. It knows
// only what an odometry knows: the scans so far and the poses it gave them.
//
//  - A voxel that rays went through and where nothing stood is free. A point there is on something
//    that came.
//  - Points off the ground are joined into clusters. One no larger than a car, that stands on the
//    ground, moves if enough of it came into free space.
//  - Something that drives away ahead shows only its back, which never comes into free space. So the
//    clusters are followed from scan to scan: one moves if both of its ends do and rays now go
//    through where it was.
//  - What moves is remembered with its size and velocity, and everything in its place in the next scan
//    is taken for it: far away it falls into pieces, and beside a wall it is one with the wall.
//
// The few points that such a filter misses matter most in a tunnel: see README.md.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimMoving = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';
  const SCAN_S = 0.1;

  // Free space. Times are in scans, lengths in metres.
  const VOXEL = 0.3;
  const SLOTS = 1 << 21;             // of the hash table
  const FULL = 1.1e6;                // used slots at which it drops what is forgotten
  const MEMORY = 100;                // what no ray told of for so long is forgotten: the odometry drifts
  const RAY_STRIDE = 2;              // every so many-th point's ray is followed
  const RAY_FROM = 0.6;
  const RAY_TO = 40;
  const RAY_MARGIN = 0.9;            // ends so far before its point
  const FREE_RAYS = 5;               // scans whose rays went through a free voxel
  const NEW = 10;                    // a hit is new for so long
  const GONE = 6;                    // scans that see through it, for a thing that stood briefly
  const GONE_LONG = 30;              // and for one that stood longer than
  const BRIEF = 40;
  // The ground, and how what moves stands on it.
  const GROUND_CELL = 0.6;
  const GROUND = 0.25;               // points lower than this over the cells' lowest are ground
  const SKIRT = 0.08;                // but what moves is taken down to here
  const STOREY = 3.2;                // the ground is no lower than this under the sensor
  const STANDS = 1.0;                // what moves reaches down to here, or out of view:
  const VIEW_SLOPE = 0.126;          // the Mid-360 sees 7 degrees down
  const VIEW_ROOM = 0.35;
  // Clusters.
  const LINK = 0.4;
  const MIN_POINTS = 4;
  const MAX_LENGTH = 6.5;
  const MAX_HEIGHT = 3.4;
  const CAME_SHARE = 0.35;           // of a cluster's points, for all of it to have come
  const PART_POINTS = 15;            // the least that came, of a part of something larger
  const PART_HEIGHT = 0.4;
  // Tracks.
  const HISTORY = 11;
  const GATE = 1.0;
  const GATE_YOUNG = 1.6;
  const KEEP_MOVING = 12;            // scans a track lasts unseen
  const KEEP = 4;
  const SURE = 4;                    // the score at which a track moves
  const BOX = 0.35;                  // room round it
  const STOOD = 40;                  // a point where something stood so long is on that
  const STOOD_WALL = 12;             // likewise, for something larger than what moves

  // --- poses [x y z qx qy qz qw] ----------------------------------------------------------------
  const multiply = (a, b) => [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ];
  const conjugate = (q) => [-q[0], -q[1], -q[2], q[3]];
  function rotate([x, y, z, w], [a, b, c]) {
    const tx = 2 * (y * c - z * b);
    const ty = 2 * (z * a - x * c);
    const tz = 2 * (x * b - y * a);
    return [a + w * tx + y * tz - z * ty, b + w * ty + z * tx - x * tz, c + w * tz + x * ty - y * tx];
  }
  /** The pose a scan after `b`, if it goes on as from `a` to `b`. */
  function goOn(a, b) {
    const back = conjugate(a.slice(3));
    const step = rotate(b.slice(3), rotate(back, [b[0] - a[0], b[1] - a[1], b[2] - a[2]]));
    return [b[0] + step[0], b[1] + step[1], b[2] + step[2], ...multiply(b.slice(3), multiply(back, b.slice(3)))];
  }

  /** Points [x y z t ...] of a scan (t: seconds since its start) in the frame of the poses `a` at its
   * start and `b` at its end. */
  function place(points, a, b) {
    const n = points.length / 4;
    const out = new Float32Array(3 * n);
    const qa = a.slice(3);
    let qb = b.slice(3);
    if (qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3] < 0) qb = qb.map((v) => -v);
    let last = -1;
    let q;
    let p;
    for (let i = 0; i < n; i++) {
      const bin = Math.floor(Math.max(0, Math.min(1, points[4 * i + 3] / SCAN_S)) * 50);
      if (bin !== last) {
        last = bin;
        const f = (bin + 0.5) / 50;
        q = qa.map((v, k) => v + f * (qb[k] - v));
        const norm = Math.hypot(...q);
        q = q.map((v) => v / norm);
        p = [0, 1, 2].map((k) => a[k] + f * (b[k] - a[k]));
      }
      // rotate(), spelled out: this runs for every point.
      const [x, y, z, w] = q;
      const u = points[4 * i];
      const v = points[4 * i + 1];
      const s = points[4 * i + 2];
      const tx = 2 * (y * s - z * v);
      const ty = 2 * (z * u - x * s);
      const tz = 2 * (x * v - y * u);
      out[3 * i] = p[0] + u + w * tx + y * tz - z * ty;
      out[3 * i + 1] = p[1] + v + w * ty + z * tx - x * tz;
      out[3 * i + 2] = p[2] + s + w * tz + x * ty - y * tx;
    }
    return out;
  }

  // --- free space -------------------------------------------------------------------------------
  /** What the rays told of each voxel lately: a hash table with a column for each thing known. */
  class Space {
    /** `memory`: scans after which what no ray told of is forgotten. */
    constructor(memory = MEMORY) {
      this.memory = memory;
      this.now = 0;
      this.clear();
    }

    clear() {
      this.used = 0;
      this.key = new Int32Array(SLOTS).fill(-1);
      this.rays = new Uint8Array(SLOTS);      // scans whose rays went through
      this.rayAt = new Int32Array(SLOTS).fill(-1);  // the last of them
      this.stands = new Int32Array(SLOTS).fill(-1);  // since when something stands there; -1: nothing
      this.hitAt = new Int32Array(SLOTS);
      this.through = new Uint8Array(SLOTS);   // scans whose rays went through since the last hit
      this.toldAt = new Int32Array(SLOTS);
    }

    /** The voxel's slot; -1 if it has none, unless `make`. */
    slot(x, y, z, make) {
      const key = ((Math.floor(x / VOXEL) & 2047) << 19) | ((Math.floor(y / VOXEL) & 2047) << 8) | (Math.floor(z / VOXEL) & 255);
      let s = Math.imul(key, 0x9e3779b1) >>> 11;
      for (; this.key[s] !== key; s = (s + 1) & (SLOTS - 1)) {
        if (this.key[s] !== -1) continue;
        if (!make || this.used > 0.75 * SLOTS) return -1;
        this.key[s] = key;
        this.used += 1;
        return s;
      }
      return s;
    }

    /** Drops what is forgotten from the table. */
    tidy() {
      const old = Object.assign({}, this);
      this.clear();
      for (let s = 0; s < SLOTS; s++) {
        if (old.key[s] === -1 || this.now - old.toldAt[s] > this.memory) continue;
        let to = Math.imul(old.key[s], 0x9e3779b1) >>> 11;
        while (this.key[to] !== -1) to = (to + 1) & (SLOTS - 1);
        this.used += 1;
        for (const column of ['key', 'rays', 'rayAt', 'stands', 'hitAt', 'through', 'toldAt']) this[column][to] = old[column][s];
      }
    }

    told(s) {
      if (this.now - this.toldAt[s] > this.memory) {
        this.rays[s] = 0;
        this.stands[s] = -1;
        this.through[s] = 0;
      }
      this.toldAt[s] = this.now;
    }

    hit(x, y, z) {
      const s = this.slot(x, y, z, true);
      if (s < 0) return;
      this.told(s);
      if (this.stands[s] < 0) this.stands[s] = this.now;
      this.hitAt[s] = this.now;
      this.through[s] = 0;
    }

    pass(x, y, z) {
      const s = this.slot(x, y, z, true);
      if (s < 0 || this.rayAt[s] === this.now) return;
      this.told(s);
      this.rayAt[s] = this.now;
      if (this.stands[s] < 0) {
        if (this.rays[s] < 250) this.rays[s] += 1;
        return;
      }
      if (this.hitAt[s] === this.now) return;
      if (this.rays[s] < 250) this.rays[s] += 1;
      this.through[s] += 1;
      if (this.through[s] >= GONE && (this.now - this.stands[s] < BRIEF || this.through[s] > GONE_LONG)) this.stands[s] = -1;
    }

    /** Learns a scan [x y z t ...], whose points are at `world`, from the poses at its start and end.
     * Points marked in `skip` teach nothing. */
    see(points, world, from, pose, skip = null) {
      if (this.used > FULL) this.tidy();
      const n = points.length / 4;
      for (let i = 0; i < n; i++) if (!skip?.[i]) this.hit(world[3 * i], world[3 * i + 1], world[3 * i + 2]);
      for (let i = this.now % RAY_STRIDE; i < n; i += RAY_STRIDE) {
        if (skip?.[i]) continue;
        const f = points[4 * i + 3] / SCAN_S;
        const o = [0, 1, 2].map((k) => from[k] + (pose[k] - from[k]) * f);
        const d = [0, 1, 2].map((k) => world[3 * i + k] - o[k]);
        const range = Math.hypot(d[0], d[1], d[2]);
        const end = Math.min(RAY_TO, range - RAY_MARGIN);
        for (let r = RAY_FROM; r < end; r += VOXEL) {
          const g = r / range;
          this.pass(o[0] + g * d[0], o[1] + g * d[1], o[2] + g * d[2]);
        }
      }
    }

    /** Whether something that is here now came: it was free. */
    came(x, y, z) {
      const s = this.slot(x, y, z, false);
      if (s < 0 || this.rays[s] < FREE_RAYS || this.now - this.toldAt[s] > this.memory) return false;
      return this.stands[s] < 0 || this.now - this.stands[s] < NEW;
    }

    /** Whether something has stood here for `scans`. */
    stood(x, y, z, scans) {
      const s = this.slot(x, y, z, false);
      return s >= 0 && this.stands[s] >= 0 && this.now - this.stands[s] >= scans && this.now - this.toldAt[s] <= this.memory;
    }

    /** Whether what was here left; null if nothing is known. */
    left(x, y, z) {
      const s = this.slot(x, y, z, false);
      return s < 0 ? null : this.stands[s] < 0 || this.through[s] >= 2;
    }
  }

  // --- clusters ---------------------------------------------------------------------------------
  /** The points `ids` in groups that hang together. */
  function clusters(world, ids) {
    const key = (a, b, c) => ((a & 2047) * 2048 + (b & 2047)) * 256 + (c & 255);
    const cells = new Map();
    for (const i of ids) {
      const k = key(Math.floor(world[3 * i] / LINK), Math.floor(world[3 * i + 1] / LINK), Math.floor(world[3 * i + 2] / LINK));
      const cell = cells.get(k);
      if (cell) cell.push(i);
      else cells.set(k, [i]);
    }
    const done = new Set();
    const out = [];
    for (const first of cells.keys()) {
      if (done.has(first)) continue;
      done.add(first);
      const open = [first];
      const group = [];
      while (open.length) {
        const k = open.pop();
        for (const i of cells.get(k)) group.push(i);
        const c = k % 256;
        const b = Math.floor(k / 256) % 2048;
        const a = Math.floor(k / 256 / 2048);
        for (let da = -1; da < 2; da++) for (let db = -1; db < 2; db++) for (let dc = -1; dc < 2; dc++) {
          const next = key(a + da, b + db, c + dc);
          if (done.has(next) || !cells.has(next)) continue;
          done.add(next);
          open.push(next);
        }
      }
      out.push(group);
    }
    return out;
  }

  /** A cluster: its points, box [x0 x1 y0 y1 z0 z1] and middle. */
  function clusterOf(world, ids) {
    const box = [Infinity, -Infinity, Infinity, -Infinity, Infinity, -Infinity];
    for (const i of ids) {
      for (let k = 0; k < 3; k++) {
        box[2 * k] = Math.min(box[2 * k], world[3 * i + k]);
        box[2 * k + 1] = Math.max(box[2 * k + 1], world[3 * i + k]);
      }
    }
    return {
      ids, box, x: (box[0] + box[1]) / 2, y: (box[2] + box[3]) / 2, z: (box[4] + box[5]) / 2,
      length: Math.hypot(box[1] - box[0], box[3] - box[2]), height: box[5] - box[4],
      part: false, came: false, moves: false, aloft: false,
    };
  }

  /** A few of a cluster's points, to ask later whether it left them. */
  function sample(world, ids) {
    const out = [];
    const stride = Math.max(1, ids.length / 16);
    for (let i = 0; i < ids.length; i += stride) {
      const j = ids[Math.floor(i)];
      out.push([world[3 * j], world[3 * j + 1], world[3 * j + 2]]);
    }
    return out;
  }

  // --- a cluster followed from scan to scan -------------------------------------------------------
  class Track {
    constructor(cluster, now, world) {
      Object.assign(this, { vx: 0, vy: 0, error: 1, width: [0, 0], score: cluster.came ? 2 : 0, moves: false, history: [] });
      this.see(cluster, now, world);
    }

    see(cluster, now, world) {
      this.history.push({ now, x: cluster.x, y: cluster.y, box: cluster.box, sample: sample(world, cluster.ids) });
      while (this.history.length > HISTORY) this.history.shift();
      Object.assign(this, { x: cluster.x, y: cluster.y, z: cluster.z, now });
      this.width = [0, 1].map((k) => Math.max(0.97 * this.width[k], cluster.box[2 * k + 1] - cluster.box[2 * k]));
      const n = this.history.length;
      if (n < 3) return;
      // The straight line through its places: the velocity (m per scan), and how far it is off it.
      const mean = (f) => this.history.reduce((sum, h) => sum + f(h), 0) / n;
      const at = mean((h) => h.now - now);
      const x = mean((h) => h.x);
      const y = mean((h) => h.y);
      const sum = (f) => this.history.reduce((total, h) => total + f(h.now - now - at, h.x - x, h.y - y), 0);
      const tt = sum((t) => t * t);
      this.vx = sum((t, dx) => t * dx) / tt;
      this.vy = sum((t, dx, dy) => t * dy) / tt;
      this.error = Math.sqrt(sum((t, dx, dy) => (dx - t * this.vx) ** 2 + (dy - t * this.vy) ** 2) / n);
    }

    /** Where it should be at `now`. */
    at(now) {
      const t = now - this.now;
      return [this.x + this.vx * t, this.y + this.vy * t];
    }

    /** Decides whether it moves, after see(). */
    judge(cluster, space) {
      const first = this.history[0];
      const seen = this.history.length;
      const speed = Math.hypot(this.vx, this.vy) / SCAN_S;
      const way = Math.hypot(this.x - first.x, this.y - first.y);
      const steady = seen >= 7 && way > 1 && speed > 0.7 && this.error < 0.12 + 0.05 * way;
      const more = () => { this.score = Math.min(10, this.score + 2); };
      if (cluster.came) more();
      if (cluster.part && seen >= 4 && speed > 0.4 && this.bothEnds() && this.left(space)) more();
      if (steady && cluster.ids.length >= 5 && this.bothEnds() && this.left(space)) more();
      if (!cluster.came && !steady && speed < 0.4) this.score = Math.max(0, this.score - 2);
      this.moves = this.score >= SURE;
    }

    /** Whether both of its ends went along. Of something that stands, more comes into view at one. */
    bothEnds() {
      const first = this.history[0];
      const last = this.history[this.history.length - 1];
      const speed = Math.hypot(this.vx, this.vy);
      const c = this.vx / speed;
      const s = this.vy / speed;
      const rear = ([x0, x1, y0, y1]) => c * (c > 0 ? x0 : x1) + s * (s > 0 ? y0 : y1);
      const front = ([x0, x1, y0, y1]) => c * (c > 0 ? x1 : x0) + s * (s > 0 ? y1 : y0);
      const half = 0.5 * speed * (this.now - first.now);
      return rear(last.box) - rear(first.box) > half && front(last.box) - front(first.box) > half;
    }

    /** Whether rays go through where it was. */
    left(space) {
      let known = 0;
      let gone = 0;
      for (const h of this.history) {
        if (space.now - h.now < 6) break;
        for (const [x, y, z] of h.sample) {
          const left = space.left(x, y, z);
          if (left === null) continue;
          known += 1;
          if (left) gone += 1;
        }
      }
      return known >= 4 && gone / known >= 0.4;
    }
  }

  // --- the filter ---------------------------------------------------------------------------------
  const groundKey = (a, b) => (a + 4096) * 8192 + b + 4096;

  class MovingPoints {
    constructor() {
      this.space = new Space();
      this.ground = new Map();  // the lowest point of each cell so far
      this.tracks = [];
      this.poses = [];  // at the end of the last two scans
    }

    /**
     * `points`: a scan as [x y z t ...], in the sensor's frame, t in seconds since its start.
     * Returns 1 for each point on something that moves, else 0. Then tell learn() the scan's pose.
     */
    find(points) {
      const n = points.length / 4;
      const out = new Uint8Array(n);
      if (this.poses.length < 2) return out;
      const pose = goOn(this.poses[0], this.poses[1]);
      const world = place(points, this.poses[1], pose);
      const { space } = this;
      const x = (i) => world[3 * i];
      const y = (i) => world[3 * i + 1];
      const z = (i) => world[3 * i + 2];
      const ground = this.groundUnder(world, pose[2] - STOREY);
      const above = [];
      const came = new Uint8Array(n);
      for (let i = 0; i < n; i++) {
        if (!(z(i) > ground[i] + GROUND)) continue;
        above.push(i);
        if (space.came(x(i), y(i), z(i))) came[i] = 1;
      }

      const wall = new Uint8Array(n);  // on something larger than what moves
      const found = [];
      const parts = [];
      for (const ids of clusters(world, above)) {
        if (ids.length < MIN_POINTS) continue;
        const cluster = clusterOf(world, ids);
        const those = ids.filter((i) => came[i]);
        if (cluster.length < MAX_LENGTH && cluster.height < MAX_HEIGHT) {
          cluster.came = those.length / ids.length >= CAME_SHARE;
          found.push(cluster);
          continue;
        }
        for (const i of ids) wall[i] = 1;
        // Beside a wall or a shelf: what came, if it hangs together.
        if (those.length < PART_POINTS) continue;
        for (const some of clusters(world, those)) {
          if (some.length < PART_POINTS) continue;
          const part = clusterOf(world, some);
          if (part.height > PART_HEIGHT && part.length < MAX_LENGTH) parts.push(Object.assign(part, { part: true }));
        }
      }
      // People and vehicles stand on the ground, as far down as the sensor sees; lamps and signs do not.
      const stands = (cluster) => {
        let low = Infinity;
        let near = Infinity;
        for (const i of cluster.ids) {
          low = Math.min(low, ground[i]);
          near = Math.min(near, Math.hypot(x(i) - pose[0], y(i) - pose[1]));
        }
        return cluster.box[4] <= Math.max(low + STANDS, pose[2] - VIEW_SLOPE * near + VIEW_ROOM);
      };
      const all = [...found, ...parts].filter(stands);
      this.follow(all, world);

      const stood = (i) => z(i) >= ground[i] + 0.4 && space.stood(x(i), y(i), z(i), wall[i] ? STOOD_WALL : STOOD);
      // Whatever is where something that moves should be by now is it, in pieces or joined to a wall.
      for (const track of this.tracks) {
        if (!track.moves || track.history.length < 5) continue;
        const [cx, cy] = track.at(space.now);
        const room = BOX + 0.05 * (space.now - track.now);
        for (let i = 0; i < n; i++) {
          if (Math.abs(x(i) - cx) < track.width[0] / 2 + room && Math.abs(y(i) - cy) < track.width[1] / 2 + room
            && z(i) > ground[i] + SKIRT && z(i) < ground[i] + STOREY && !stood(i)) out[i] = 1;
        }
      }
      // And the clusters themselves, with what is under them.
      const S = 0.25;
      const footKey = (a, b) => Math.floor(a / S) * 65536 + Math.floor(b / S);
      const feet = new Set();
      for (const cluster of all) {
        if (!cluster.came && !cluster.moves) continue;
        for (const i of cluster.ids) {
          if (stood(i)) continue;
          out[i] = 1;
          for (const [a, b] of [[0, 0], [S, 0], [-S, 0], [0, S], [0, -S]]) feet.add(footKey(x(i) + a, y(i) + b));
        }
      }
      if (!feet.size) return out;
      for (let i = 0; i < n; i++) {
        if (!out[i] && !(z(i) > ground[i] + GROUND) && z(i) > ground[i] + SKIRT && feet.has(footKey(x(i), y(i))) && !stood(i)) out[i] = 1;
      }
      return out;
    }

    /** The ground's height under each point: the lowest point in its cell and those around it, now or
     * before, if not below `under` (a lower storey). */
    groundUnder(world, under) {
      const n = world.length / 3;
      const cell = (v) => Math.floor(v / GROUND_CELL);
      const low = new Map();
      for (let i = 0; i < n; i++) {
        const k = groundKey(cell(world[3 * i]), cell(world[3 * i + 1]));
        const z = low.get(k);
        if (z === undefined || world[3 * i + 2] < z) low.set(k, world[3 * i + 2]);
      }
      const lowest = (k) => {
        const now = low.get(k) ?? Infinity;
        const before = this.ground.get(k);
        return before !== undefined && before > under && before < now ? before : now;
      };
      const around = new Map();
      const out = new Float32Array(n);
      for (let i = 0; i < n; i++) {
        const a = cell(world[3 * i]);
        const b = cell(world[3 * i + 1]);
        const k = groundKey(a, b);
        let z = around.get(k);
        if (z === undefined) {
          z = Infinity;
          for (let da = -1; da < 2; da++) for (let db = -1; db < 2; db++) z = Math.min(z, lowest(groundKey(a + da, b + db)));
          around.set(k, z);
        }
        out[i] = z;
      }
      return out;
    }

    /** Matches the clusters to the tracks, the nearest first, and marks those that move. */
    follow(found, world) {
      const { now } = this.space;
      const pairs = [];
      for (const track of this.tracks) {
        const [px, py] = track.at(now);
        const gate = (track.history.length > 5 ? GATE : GATE_YOUNG) + 0.1 * (now - track.now);
        for (const cluster of found) {
          const d = Math.hypot(cluster.x - px, cluster.y - py);
          if (d < gate && Math.abs(cluster.z - track.z) < 1) pairs.push([d - (track.moves ? 0.5 : 0), track, cluster]);
        }
      }
      pairs.sort((a, b) => a[0] - b[0]);
      const matched = new Set();
      const seen = [];
      for (const [, track, cluster] of pairs) {
        if (matched.has(track) || matched.has(cluster)) continue;
        matched.add(track).add(cluster);
        track.see(cluster, now, world);
        track.judge(cluster, this.space);
        cluster.moves = track.moves;
        seen.push(track);
      }
      const unseen = this.tracks.filter((t) => !matched.has(t) && now - t.now < (t.moves ? KEEP_MOVING : KEEP));
      const fresh = found.filter((c) => !matched.has(c)).map((c) => new Track(c, now, world));
      this.tracks = [...seen, ...unseen, ...fresh];
    }

    /** What the scan `points` tells of free space, once the odometry has its pose at the scan's end. */
    learn(points, pose) {
      const { space } = this;
      const from = this.poses[this.poses.length - 1];
      this.poses = [...this.poses.slice(-1), pose.slice()];
      space.now += 1;
      if (!from) return;
      const world = place(points, from, pose);
      const n = points.length / 4;
      const under = pose[2] - STOREY;
      for (let i = 0; i < n; i++) {
        const [x, y, z] = [world[3 * i], world[3 * i + 1], world[3 * i + 2]];
        const k = groundKey(Math.floor(x / GROUND_CELL), Math.floor(y / GROUND_CELL));
        const low = this.ground.get(k);
        if (z > under && (low === undefined || low < under || z < low)) this.ground.set(k, z);
      }
      space.see(points, world, from, pose);
    }
  }

  return { MovingPoints, Space, goOn, place };
});
