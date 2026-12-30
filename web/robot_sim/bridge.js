// Your own program in place of the built-in navigation or pick and place: each frame of the
// simulation (sim/src/own.rs) goes over a WebSocket, and the answer moves the robot (lock-step: a slow program slows the
// simulation and misses nothing; protocol: web/bridge/README.md). The ground truth is never sent.
// No DOM: the worker uses it, and the test under Node.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./bridge_client.js'));
  else root.RobotSimBridge = factory(root.RneBridgeClient);
})(typeof self !== 'undefined' ? self : this, function (client) {
  'use strict';

  const { BridgeClient, encodeMessage } = client;
  const KIND_ROBOT = 3;
  const TASKS = ['goto', 'explore', 'pick', 'place', 'fetch', 'tidy'];

  /** A frame message from RobotSim.ownFrame(): the length of its JSON part, that part, the arrays. */
  function encodeFrame({ seq, timeS, frame }) {
    const width = new DataView(frame.buffer, frame.byteOffset).getUint32(0, true);
    const payload = frame.subarray(4);
    return encodeMessage({ kind: KIND_ROBOT, seq, stampNs: BigInt(Math.round(timeS * 1e9)), imu: [], count: payload.length, width, payload });
  }

  /** The answer to frame `seq` with its types checked, as RobotSim.ownReply() takes it. */
  function readReply(m, seq) {
    if (m.seq !== seq) throw new Error(`the navigation answered frame ${m.seq}, not ${seq}`);
    const numbers = (v, ...n) => Array.isArray(v) && n.includes(v.length) && v.every(Number.isFinite);
    const out = {};
    for (const [key, ok, what] of [
      ['command', (v) => numbers(v, 2), 'two finite numbers (m/s, rad/s)'],
      ['pose', (v) => numbers(v, 3), 'three finite numbers (x y yaw)'],
      ['path', (v) => Array.isArray(v) && v.every((p) => numbers(p, 2)), 'a list of points (x y)'],
      ['drive_to', (v) => v === 'explore' || numbers(v, 2, 3), 'two or three finite numbers (x y yaw), or "explore"'],
      ['arm', (v) => numbers(v, 5), 'five finite numbers (rad)'],
      ['hand', (v) => numbers(v, 3, 4), 'three or four finite numbers (x y z yaw)'],
      ['pitch', (v) => Number.isFinite(v), 'a finite number (rad)'],
      ['closing', (v) => Number.isFinite(v), 'a finite number (rad)'],
      ['grip_force_n', (v) => Number.isFinite(v), 'a finite number (N)'],
      ['gripper', (v) => v === 'open' || v === 'close', '"open" or "close"'],
      ['note', (v) => typeof v === 'string', 'a string'],
      ['status', (v) => typeof v === 'string', 'a string'],
      ['reason', (v) => typeof v === 'string', 'a string'],
    ]) {
      if (m[key] === undefined || m[key] === null) continue;
      if (!ok(m[key])) throw new Error(`the navigation's ${key} is not ${what}`);
      out[key] = m[key];
    }
    return out;
  }

  /** One connection, for one run of the simulation. */
  class BridgeNavigation {
    constructor(url, WebSocketImpl) {
      this.client = new BridgeClient(url, WebSocketImpl, 'navigation');
      this.seq = 0;
      this.tasks = [];  // the kinds it takes
    }

    /** Connects; `info` is RobotSim.ownInfo(), parsed. Resolves to the navigation's name. */
    async start(info) {
      await this.client.start(info);
      const tasks = this.client.ready.tasks ?? ['goto', 'explore'];
      if (!Array.isArray(tasks) || !tasks.length || !tasks.every((x) => TASKS.includes(x))) {
        this.close();
        throw new Error(`the navigation's tasks are not some of ${TASKS.join(', ')}`);
      }
      this.tasks = tasks;
      return this.client.name;
    }

    /** Sends one frame and resolves to its checked answer. */
    async step(frame, timeS) {
      const seq = this.seq++;
      return readReply(await this.client.frame(encodeFrame({ seq, timeS, frame })), seq);
    }

    close() {
      this.client.close();
    }
  }

  return { encodeFrame, readReply, BridgeNavigation };
});
