// Your own gait in place of the built-in one: the robot's sensors (sim/src/own.rs) go over a
// WebSocket, and the answer commands the motors (lock-step: a slow program slows the simulation and
// misses nothing; protocol: web/bridge/README.md). The ground truth is never sent.
// No DOM: the worker uses it, and the test under Node.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('../robot_sim/bridge_client.js'));
  else root.LeggedSimBridge = factory(root.RneBridgeClient);
})(typeof self !== 'undefined' ? self : this, function (client) {
  'use strict';

  const { BridgeClient, encodeMessage } = client;
  const KIND_ROBOT = 3;
  const NS = 1e9;

  /** A frame message from LeggedSim.ownFrame() (JSON text) and ownImu(). */
  function encodeFrame({ seq, timeS, frame, imu }) {
    const payload = new TextEncoder().encode(frame);
    const samples = [];
    for (let i = 0; i < imu.length; i += 7) {
      samples.push({ ns: BigInt(Math.round(imu[i] * NS)), v: imu.subarray(i + 1, i + 7) });
    }
    return encodeMessage({
      kind: KIND_ROBOT, seq, stampNs: BigInt(Math.round(timeS * NS)), imu: samples, count: payload.length, width: payload.length, payload,
    });
  }

  /** The answer to frame `seq` with its types checked, as LeggedSim.ownReply() takes it. */
  function readReply(m, seq) {
    if (m.seq !== seq) throw new Error(`the gait answered frame ${m.seq}, not ${seq}`);
    const numbers = (v, n) => Array.isArray(v) && v.length === n && v.every(Number.isFinite);
    const perJoint = [(v) => Number.isFinite(v) || numbers(v, 12), 'a finite number or twelve'];
    const out = {};
    for (const [key, ok, what] of [
      ['q', (v) => numbers(v, 12), 'twelve finite numbers (rad)'],
      ['dq', ...perJoint], ['kp', ...perJoint], ['kd', ...perJoint], ['tau', ...perJoint],
      ['velocity', (v) => numbers(v, 2), 'two finite numbers (m/s)'],
    ]) {
      if (m[key] === undefined || m[key] === null) continue;
      if (!ok(m[key])) throw new Error(`the gait's ${key} is not ${what}`);
      out[key] = m[key];
    }
    return out;
  }

  /** One connection, for one run of the simulation. */
  class BridgeGait {
    constructor(url, WebSocketImpl) {
      this.client = new BridgeClient(url, WebSocketImpl, 'gait');
      this.seq = 0;
      this.steps = 0;  // physics steps between two frames
    }

    /** Connects; `info` is LeggedSim.ownInfo(), parsed. Resolves to the gait's name. */
    async start(info) {
      await this.client.start(info);
      const rate = this.client.ready.rate_hz ?? info.default_rate_hz;
      if (!info.rates_hz.includes(rate)) {
        this.close();
        throw new Error(`the gait's rate_hz is not one of ${info.rates_hz.join(', ')}`);
      }
      this.steps = info.imu.rate_hz / rate;
      return this.client.name;
    }

    /** Asks the gait once about `sim`, a LeggedSim, and gives its motors the answer. Resolves to
     *  whether it was asked: not while the robot lies on the ground or is off the course. */
    async control(sim, timeS) {
      const frame = sim.ownFrame();
      if (frame === undefined) return false;
      const seq = this.seq++;
      const m = await this.client.frame(encodeFrame({ seq, timeS, frame, imu: sim.ownImu() }));
      if (this.client.failed) throw this.client.failed;  // closed meanwhile: `sim` may be gone
      sim.ownReply(JSON.stringify(readReply(m, seq)));
      return true;
    }

    close() {
      this.client.close();
    }
  }

  return { encodeFrame, readReply, BridgeGait };
});
