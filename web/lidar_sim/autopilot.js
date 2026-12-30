// Drives the platform along a scene's closed route: pure pursuit on the true pose (the autopilot
// is part of the simulated world, the SLAM never sees it). It holds still first, as RKO-LIO's
// initialization levels the map with gravity from a sensor at rest, then runs the route's laps
// and stops back at the start.
//
//   const ap = new Autopilot(route, { laps, cruise, holdS });
//   const [v, w, done] = ap.command(state, t);   // state: [x, y, yaw, v, w]; t: s since the start
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimAutopilot = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  class Autopilot {
    constructor(route, { laps = 1, cruise = 1.0, holdS = 1.5 } = {}) {
      this.route = route;
      this.laps = laps;
      this.cruise = cruise;
      this.holdS = holdS;
      this.segment = 0;
      this.lap = 0;
      this.done = false;
    }

    point(i) {
      const n = this.route.length;
      return this.route[((i % n) + n) % n];
    }

    /** Where the platform is along segment i: parameter s (m) and its length. */
    project(i, x, y) {
      const a = this.point(i);
      const b = this.point(i + 1);
      const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
      const s = ((x - a[0]) * (b[0] - a[0]) + (y - a[1]) * (b[1] - a[1])) / len;
      return { s: Math.max(0, Math.min(len, s)), len };
    }

    command(state, t) {
      if (this.done || t < this.holdS) return [0, 0, this.done];
      const [x, y, yaw, v] = state;
      const lookahead = Math.max(1.6, 1.2 * Math.abs(v));
      let { s, len } = this.project(this.segment, x, y);
      // Next segment once the corner is within the lookahead (it would be cut there anyway).
      while (len - s < 0.5 * lookahead) {
        this.segment += 1;
        if (this.segment % this.route.length === 0) {
          this.lap += 1;
          if (this.lap >= this.laps) {
            this.done = true;
            return [0, 0, true];
          }
        }
        ({ s, len } = this.project(this.segment, x, y));
      }
      // The point a lookahead further along the route.
      let i = this.segment;
      let rest = lookahead + s;
      let a = this.point(i);
      let b = this.point(i + 1);
      let seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
      while (rest > seg) {
        rest -= seg;
        i += 1;
        a = this.point(i);
        b = this.point(i + 1);
        seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
      }
      const gx = a[0] + (b[0] - a[0]) * rest / seg;
      const gy = a[1] + (b[1] - a[1]) * rest / seg;
      const alpha = wrap(Math.atan2(gy - y, gx - x) - yaw);
      // Slow down for turns, and on the last lap's final metres.
      const speed = this.cruise * Math.max(0.25, Math.min(1, 1 - Math.abs(alpha) / 1.0));
      const w = 2 * Math.sin(alpha) * Math.max(Math.abs(v), 0.4) / lookahead;
      return [Math.abs(alpha) > 1.2 ? 0.2 * this.cruise : speed, w, false];
    }
  }

  return { Autopilot };
});
