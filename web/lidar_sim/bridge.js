// Your own estimator in place of RKO-LIO: the page's side of the protocol in web/bridge/README.md.
// BridgeOdometry has pipeline.js Odometry's step(), but sends each frame over a WebSocket and
// waits for the pose (lock-step: a slow estimator slows the simulation and loses no data). The
// ground truth is never sent. No DOM: the odometry worker uses it, and the test under Node.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./pipeline.js'), require('./bridge_client.js'));
  else root.LidarSimBridge = factory(root.LidarSimPipeline, root.RneBridgeClient);
})(typeof self !== 'undefined' ? self : this, function (pipeline, client) {
  'use strict';

  const { readSensors, compose, inverse, qrot, START_SEC } = pipeline;

  const { BridgeClient, encodeMessage, readPose } = client;
  const POINT_STEP = 26;
  const KIND_LIDAR_IMU = 1;
  const START_NS = BigInt(START_SEC) * 1000000000n;

  /** A frame message: the scan's stamp, the IMU samples (stamp and six values), the point records. */
  function encodeFrame({ seq, stampNs, imu, cloud }) {
    const samples = [];
    for (let i = 0; i < imu.length; i += 8) {
      samples.push({ ns: BigInt(imu[i]) * 1000000000n + BigInt(imu[i + 1]), v: imu.subarray(i + 2, i + 8) });
    }
    return encodeMessage({ kind: KIND_LIDAR_IMU, seq, stampNs, imu: samples, count: cloud.length / POINT_STEP, payload: cloud });
  }

  /**
   * The reply to frame `seq`, checked: null, or { t (s since the start), pose }. A pose without a
   * stamp is at the frame's end; a stamp must be inside the frame and after the last one.
   */
  function readResult(m, { seq, startNs, endNs, lastT }) {
    const pose = readPose(m, seq);
    if (!pose) return null;
    let ns = Number(endNs - START_NS);
    if (m.stamp_ns !== undefined && m.stamp_ns !== null) {
      if (!Number.isFinite(m.stamp_ns)) throw new Error('the estimator\'s stamp_ns is not a number');
      ns = Number(BigInt(Math.round(m.stamp_ns)) - START_NS);
      // JSON numbers round today's nanoseconds to 256: allow for it.
      if (ns < Number(startNs - START_NS) - 1000 || ns > Number(endNs - START_NS) + 1000) {
        throw new Error('the estimator\'s stamp_ns is outside the frame it answers');
      }
    }
    const t = ns * 1e-9;
    if (!(t > lastT)) throw new Error('the estimator\'s stamps do not increase');
    return { t, pose };
  }

  /**
   * The frame's points in the map frame, each moved by the pose at its own time: on the line from
   * the last estimate to this one (the rotation at a constant rate). Without a last estimate they
   * all take this one.
   */
  function deskew(cloud, now, last) {
    const n = cloud.length / POINT_STEP;
    const view = new DataView(cloud.buffer, cloud.byteOffset, cloud.byteLength);
    const out = new Float32Array(n * 3);
    // last^-1 * now as a translation and a rotation vector.
    let move = null;
    if (last && now.t - last.t < 0.5) {
      const d = compose(inverse(last.pose), now.pose);
      const s = d[6] < 0 ? -1 : 1;
      const v = [d[3] * s, d[4] * s, d[5] * s];
      const len = Math.hypot(...v);
      const k = len > 1e-9 ? 2 * Math.atan2(len, d[6] * s) / len : 2;
      move = { p: d.slice(0, 3), r: v.map((x) => x * k), dt: now.t - last.t };
    }
    const start = START_SEC * 1e9;
    for (let i = 0; i < n; i++) {
      const at = i * POINT_STEP;
      let p = [view.getFloat32(at, true), view.getFloat32(at + 4, true), view.getFloat32(at + 8, true)];
      let base = now.pose;
      if (move) {
        const f = ((view.getFloat64(at + 18, true) - start) * 1e-9 - last.t) / move.dt;
        const r = move.r.map((x) => x * f);
        const a = Math.hypot(...r);
        const s = a > 1e-9 ? Math.sin(a / 2) / a : 0.5;
        p = qrot([r[0] * s, r[1] * s, r[2] * s, Math.cos(a / 2)], p);
        for (let k = 0; k < 3; k++) p[k] += move.p[k] * f;
        base = last.pose;
      }
      const w = qrot(base.slice(3), p);
      out[3 * i] = w[0] + base[0];
      out[3 * i + 1] = w[1] + base[1];
      out[3 * i + 2] = w[2] + base[2];
    }
    return out;
  }

  /** What an estimator needs to know about the data: no scene, start pose or truth. */
  const sensorsOf = (fields) => ({
    sim: 'lidar_sim',
    frame_period_s: 0.1,
    lidar: { model: 'Livox Mid-360', point_step: POINT_STEP, fields: typeof fields === 'string' ? JSON.parse(fields) : fields },
    imu: { rate_hz: 200, acceleration_unit: 'g' },
    // The IMU and the LiDAR share one frame.
    lidar_to_imu: [0, 0, 0, 0, 0, 0, 1],
  });

  class BridgeOdometry {
    /** sim: a LidarSim; client: a started BridgeClient; recorder: null, or a BagRecorder. */
    constructor({ sim, client, recorder = null }) {
      this.sim = sim;
      this.client = client;
      this.recorder = recorder;
      this.warnings = [];
      this.seq = 0;
      this.count = 0;
      this.last = null;  // { t, pose } of the last estimate
    }

    free() {
      this.client.close();
    }

    /** One frame, as Odometry.step; odometryMs is the round trip to the estimator. */
    async step(v, w) {
      const { imu, cloud, stampNs, ...frame } = readSensors(this.sim, v, w, this.recorder);
      const o0 = performance.now();
      const seq = this.seq++;
      const k = imu.length - 8;
      const endNs = BigInt(imu[k]) * 1000000000n + BigInt(imu[k + 1]);
      const reply = await this.client.frame(encodeFrame({ seq, stampNs, imu, cloud }));
      const odometryMs = performance.now() - o0;
      const est = readResult(reply, { seq, startNs: stampNs, endNs, lastT: this.last ? this.last.t : -Infinity });
      const outputs = [];
      if (est) {
        outputs.push({ index: this.count++, t: est.t, pose: est.pose, points: deskew(cloud, est, this.last) });
        if (this.recorder) this.recorder.addEstimate(est.t, est.pose);
        this.last = est;
      }
      return { ...frame, outputs, odometryMs };
    }
  }

  return { encodeFrame, readResult, deskew, sensorsOf, BridgeOdometry };
});
