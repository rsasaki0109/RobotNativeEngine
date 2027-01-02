// Stops the platform for what stands in its way, as far as its LiDAR shows it, and optionally for what
// the LiDAR showed before and now does not (wary), as when a spoofer removes it. Like guard.js, it
// knows only the scans and the poses the odometry gave them: it is not told of the spoofer.
//
//  - Seen only: it brakes for the returns in the way of the speed and turn that are asked for.
//  - Wary: it also remembers what stood in the way, in the odometry's frame, until rays go through
//    the place. And when much of the view ahead disappears or jumps away from one moment to the next,
//    it goes on at a crawl until the view is back, and forgets nothing meanwhile.
//
// What was hidden before it was ever seen cannot be remembered. A false return still stops it.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./moving.js'));
  else root.LidarSimBrake = factory(root.LidarSimMoving);
})(typeof self !== 'undefined' ? self : this, function (Moving) {
  'use strict';
  const { place } = Moving;
  const DECEL = 0.6;        // m/s^2 it brakes with
  const GAP = 0.35;         // m it keeps from its footprint to what it stops for
  const BESIDE = 0.1;       // m of room on either side
  const CRAWL = 0.2;        // m/s while the view ahead is not to be trusted
  const LEAST = 5;          // points in the way, to be something
  const ABOVE = 0.3;        // m above the sensor that still touch the platform (sensor/src/lib.rs)
  const FLOOR = [0.1, 0.17];  // what is lower is floor: m, and m per m ahead (the garage's ramps)
  // The memory.
  const CUBE = 0.1;
  const REACH = [12, 2];    // m ahead and to either side that is remembered
  const GONE = 3;           // scans whose rays go through, for it to be gone
  const UNSEEN = 20;        // scans unseen and not hidden, for it to be forgotten
  const HIDDEN = 300;       // likewise behind something nearer
  const RAY = 3 * Math.PI / 180;
  // The view ahead: cells of 5 degrees, by their bearing in the odometry's frame.
  const CELL = Math.PI / 36;
  const AROUND = 72;
  const UP = 4;             // rows, from -5 degrees
  const VIEW = 25 * Math.PI / 180;
  const BACK = 3;           // scans ago it is compared with, and in a row that must say the same
  const LEAST_CELLS = 10;   // with returns, to tell anything from them
  const MOST = 0.6;         // share of the cells that change, for an alarm
  const JUMP = 0.5;         // m
  const CALM = 10;          // scans that it is as before, for the alarm to end,
  const NEARBY = 0.5;       // as long as it has gone no farther (m): beyond, a shift can look the same

  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const fifth = (a) => (a.length < LEAST ? Infinity : a.sort((x, y) => x - y)[LEAST - 1]);

  class Brake {
    /** Of a platform with its sensor at `sensorHeight` and a footprint of `radius` (m). */
    constructor({ sensorHeight, radius, wary = false }) {
      Object.assign(this, { sensorHeight, radius, wary });
      this.points = [];   // the scan's near points in the platform's frame, x ahead
      this.near = false;  // whether it stops the platform, or nearly
      this.memory = new Map();
      this.views = [];
      this.alarm = null;  // the view before it, while much of the view is not to be trusted
      Object.assign(this, { gone: 0, back: 0, calm: 0 });  // scans in a row that it was so
      this.came = false;  // whether much of the view came at once: it may be false, and its end no loss
      this.recalled = [];
    }

    get slow() { return !!this.alarm; }

    /** Takes a scan [x y z t ...] in the sensor's frame, and the odometry's poses at its start and end. */
    look(scan, from, to) {
      const world = place(scan, from, to);
      const [qx, qy, qz, qw] = to.slice(3);
      // The axes of the platform in the odometry's frame.
      const ax = [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy + qz * qw), 2 * (qx * qz - qy * qw)];
      const ay = [2 * (qx * qy - qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz + qx * qw)];
      const az = [2 * (qx * qz + qy * qw), 2 * (qy * qz - qx * qw), 1 - 2 * (qx * qx + qy * qy)];
      const toPlatform = (x, y, z) => {
        const d = [x - to[0], y - to[1], z - to[2]];
        return [ax, ay, az].map((a) => a[0] * d[0] + a[1] * d[1] + a[2] * d[2]);
      };
      const n = scan.length / 4;
      const local = new Float32Array(3 * n);
      for (let i = 0; i < n; i++) local.set(toPlatform(world[3 * i], world[3 * i + 1], world[3 * i + 2]), 3 * i);
      this.points = [];
      for (let i = 0; i < n; i++) {
        const [x, y, z] = [local[3 * i], local[3 * i + 1], local[3 * i + 2]];
        if (Math.abs(x) < REACH[0] && Math.abs(y) < 2 * REACH[1] && this.touches(x, z)) this.points.push([x, y]);
      }
      this.recalled = [];
      if (!this.wary) return;
      this.watch(world, to, Math.atan2(ax[1], ax[0]));
      this.remember(world, local, toPlatform);
    }

    /** Whether something at this height would touch the platform there, and is no floor. */
    touches(x, z) {
      return z + this.sensorHeight > FLOOR[0] + FLOOR[1] * Math.abs(x) && z < ABOVE;
    }

    /** Sets or ends the alarm by how the view ahead changed. */
    watch(world, to, yaw) {
      const cells = Array.from({ length: AROUND * UP }, () => []);
      // Level, so that it does not change as the platform tilts at a ramp.
      for (let i = 0; i < world.length; i += 3) {
        const [x, y, z] = [world[i] - to[0], world[i + 1] - to[1], world[i + 2] - to[2]];
        const bearing = Math.atan2(y, x);
        const a = wrap(bearing - yaw);
        const r = Math.hypot(x, y, z);
        const e = Math.floor(Math.asin(z / r) / CELL + 1);
        if (Math.abs(a) > VIEW + 2 * CELL || e < 0 || e >= UP) continue;
        cells[(Math.floor(bearing / CELL) + 2 * AROUND) % AROUND * UP + e].push(r);
      }
      const view = { at: to, yaw, cells: cells.map((c) => [c.length, c.sort((a, b) => a - b)[c.length >> 1]]) };
      this.views.push(view);
      if (this.views.length > BACK + 1) this.views.shift();
      if (this.views.length <= BACK) return;
      // One scan may look odd, as on a ramp; what a spoofer does stays. The view before it is then
      // still the oldest one kept.
      const old = this.views[0];
      this.gone = this.emptier(old, view) ? this.gone + 1 : 0;
      this.back = this.emptier(view, old) ? this.back + 1 : 0;
      if (this.alarm) {
        const { same, had } = this.compare(this.alarm, view);
        const way = Math.hypot(to[0] - this.alarm.at[0], to[1] - this.alarm.at[1]);
        this.calm = way < NEARBY && had >= LEAST_CELLS / 2 && same > 0.7 * had ? this.calm + 1 : 0;
        // Over once it is as before, or once as much comes back at once as had gone.
        if (this.calm < CALM && this.back < BACK) return;
        this.alarm = null;
      } else if (this.back >= BACK) {
        this.came = true;
      } else if (this.gone >= BACK) {
        if (!this.came) this.alarm = old;
        this.came = false;
      } else return;
      Object.assign(this, { views: [view], gone: 0, back: 0, calm: 0 });
    }

    /** Whether much of view `a` is empty or farther in `b`. */
    emptier(a, b) {
      const { had, away } = this.compare(a, b);
      return had >= LEAST_CELLS && away > MOST * had;
    }

    /** Of the cells with returns in view `a` and ahead in both: how many, how many are as they should
     * be in `b` after the way travelled, and how many are empty or farther there. What is ahead comes
     * nearer by the way travelled; the walls of a corridor look the same all along it. */
    compare(a, b) {
      const out = { had: 0, same: 0, away: 0 };
      for (let c = 0; c < AROUND * UP; c++) {
        const [n, r] = a.cells[c];
        if (n < 4) continue;
        const bearing = (Math.floor(c / UP) + 0.5) * CELL;
        if (Math.abs(wrap(bearing - a.yaw)) > VIEW || Math.abs(wrap(bearing - b.yaw)) > VIEW) continue;
        out.had += 1;
        const [m, s] = b.cells[c];
        const due = r - ((b.at[0] - a.at[0]) * Math.cos(bearing) + (b.at[1] - a.at[1]) * Math.sin(bearing));
        const [low, high] = [Math.min(r, due), Math.max(r, due)];
        if (m < 0.2 * n || s > high + JUMP) out.away += 1;
        else if (m > 0.5 * n && s > low - 0.8 * JUMP && s < high + 0.8 * JUMP) out.same += 1;
      }
      return out;
    }

    /** Remembers what stands near the way ahead, in cubes, and drops what is no longer there. */
    remember(world, local, toPlatform) {
      const { memory } = this;
      const seen = new Set();
      const nearest = new Map();  // how near each small cone's returns are, and how many
      const cone = (x, y, z, r) => Math.floor(Math.atan2(y, x) / RAY) * 1000 + Math.floor(Math.asin(z / r) / RAY);
      for (let i = 0; i < local.length; i += 3) {
        const [x, y, z] = [local[i], local[i + 1], local[i + 2]];
        const r = Math.hypot(x, y, z);
        if (x > 0) {
          const c = cone(x, y, z, r);
          const q = nearest.get(c);
          if (!q) nearest.set(c, [r, 1]);
          else { q[0] = Math.min(q[0], r); q[1] += 1; }
        }
        if (x < 0.1 || x > REACH[0] || Math.abs(y) > REACH[1] || z > ABOVE || z < -this.sensorHeight) continue;
        const p = [world[i], world[i + 1], world[i + 2]];
        const key = p.map((v) => Math.round(v / CUBE)).join();
        if (seen.has(key)) continue;
        seen.add(key);
        const m = memory.get(key);
        if (m) { m.scans += 1; m.unseen = 0; m.through = 0; } else memory.set(key, { p, scans: 1, unseen: 0, through: 0 });
      }
      for (const [key, m] of memory) {
        const [x, y, z] = toPlatform(...m.p);
        if (x < -1 || Math.abs(y) > 2 * REACH[1]) { memory.delete(key); continue; }
        if (!seen.has(key)) {
          m.unseen += 1;
          if (!this.alarm) {
            const r = Math.hypot(x, y, z);
            const q = nearest.get(cone(x, y, z, r));
            if (q && q[1] >= 2 && q[0] > r + 0.3) m.through += 1;
            const hidden = q && q[0] < r - 0.3;
            if (m.through >= GONE || m.unseen > (hidden ? HIDDEN : UNSEEN)) { memory.delete(key); continue; }
          }
          if (m.scans >= 2 && this.touches(x, z)) this.recalled.push([x, y, m.p]);
        }
      }
    }

    /** How far the platform can go at speed v and turn w before it meets one of the points [x, y]. */
    room(points, v, w) {
      const half = this.radius + BESIDE;
      const k = w / v;
      const way = [];
      for (const [px, y] of points) {
        const x = v < 0 ? -px : px;
        const turn = v < 0 ? -k : k;
        if (Math.abs(turn) < 0.02) {
          if (x > 0.1 && Math.abs(y) < half) way.push(x);
          continue;
        }
        // Along the arc, as far as a half turn.
        const radius = 1 / turn;
        if (Math.abs(Math.hypot(x, y - radius) - Math.abs(radius)) > half) continue;
        const s = Math.atan2(x, Math.sign(radius) * (radius - y)) * Math.abs(radius);
        if (s > 0.1) way.push(s);
      }
      return fifth(way);
    }

    /** The speed and turn [v, w] as far as the way ahead allows them. */
    limit(v, w) {
      this.near = false;
      if (!v) return [v, w];
      const gap = this.radius + GAP;
      const room = Math.min(this.room(this.points, v, w), v > 0 ? this.room(this.recalled, v, w) : Infinity);
      let most = room <= gap ? 0 : Math.sqrt(2 * DECEL * (room - gap));
      if (most < 0.03) most = 0;
      if (this.alarm) most = Math.min(most, CRAWL);
      if (most >= Math.abs(v)) return [v, w];
      this.near = most < CRAWL;
      const share = most / Math.abs(v);
      return [v * share, w * share];
    }

    /** What is remembered in the way and not seen now, as [x y z ...] in the odometry's frame. */
    unseen() {
      return Float32Array.from(this.recalled.flatMap(([, , p]) => p));
    }
  }

  return { Brake, CRAWL };
});
