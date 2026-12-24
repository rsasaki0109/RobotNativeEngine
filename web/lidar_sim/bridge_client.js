// The connection to your own estimator or navigation, a program on your machine: the page's side of the protocol in
// web/bridge/README.md, as much as every simulator shares. The same file is in web/lidar_sim,
// web/vio_sim and web/robot_sim (a test keeps the copies identical); each page's bridge.js adds its
// sensors.
//
// A script without exports, for classic and module workers and Node alike: it sets
// globalThis.RneBridgeClient.
(function () {
  'use strict';

  const PROTOCOL = 'rne-estimator';
  const VERSION = 1;
  const HEADER_BYTES = 32;
  const IMU_BYTES = 56;

  /** `url` as a WebSocket URL, or an error saying why not. `what` is at the other end. */
  function checkUrl(url, what = 'estimator') {
    let u = null;
    try { u = new URL(url); } catch { /* below */ }
    if (!u || (u.protocol !== 'ws:' && u.protocol !== 'wss:')) {
      throw new Error(`the ${what}'s address must be like ws://localhost:8765, not ${JSON.stringify(url)}`);
    }
    u.hash = '';
    return u.href;
  }

  /**
   * A frame message. imu: [{ ns (BigInt), v: [acceleration x y z, angular velocity x y z] }];
   * count: the payload's points, pixels or bytes; width: an image's, a JSON part's length, or 0.
   */
  function encodeMessage({ kind, seq, stampNs, imu, count, width = 0, payload }) {
    const bytes = new Uint8Array(HEADER_BYTES + imu.length * IMU_BYTES + payload.length);
    const view = new DataView(bytes.buffer);
    bytes.set([0x52, 0x4e, 0x45, 0x46]);  // RNEF
    view.setUint16(4, VERSION, true);
    view.setUint16(6, kind, true);
    view.setUint32(8, seq, true);
    view.setUint32(12, width, true);
    view.setBigInt64(16, stampNs, true);
    view.setUint32(24, imu.length, true);
    view.setUint32(28, count, true);
    imu.forEach(({ ns, v }, i) => {
      const at = HEADER_BYTES + i * IMU_BYTES;
      view.setBigInt64(at, ns, true);
      for (let k = 0; k < 6; k++) view.setFloat64(at + 8 + 8 * k, v[k], true);
    });
    bytes.set(payload, HEADER_BYTES + imu.length * IMU_BYTES);
    return bytes.buffer;
  }

  /** The pose in the reply `m` to frame `seq`, checked and with a unit quaternion; null: none yet. */
  function readPose(m, seq) {
    if (m.seq !== seq) throw new Error(`the estimator answered frame ${m.seq}, not ${seq}`);
    if (m.pose === null || m.pose === undefined) return null;
    if (!Array.isArray(m.pose) || m.pose.length !== 7 || !m.pose.every(Number.isFinite)) {
      throw new Error('the estimator\'s pose is not seven finite numbers (x y z qx qy qz qw)');
    }
    const n = Math.hypot(...m.pose.slice(3));
    if (Math.abs(n - 1) > 0.01) throw new Error(`the estimator's quaternion has length ${n.toFixed(3)}, not 1`);
    return [...m.pose.slice(0, 3), ...m.pose.slice(3).map((v) => v / n)];
  }

  /** One WebSocket to an estimator (or `what` else), for one run. */
  class BridgeClient {
    constructor(url, WebSocketImpl, what = 'estimator') {
      this.what = what;
      this.url = checkUrl(url, what);
      this.name = '';
      this.ready = null;  // its "ready" message
      this.waiting = null;  // { resolve, reject } of the message awaited
      this.failed = null;
      this.open = false;
      this.ws = new WebSocketImpl(this.url);
      this.ws.binaryType = 'arraybuffer';
      this.ws.onmessage = (e) => this.onMessage(e.data);
      const ended = () => this.fail(new Error(this.open
        ? `the ${what} closed the connection`
        : `cannot connect to the ${what} at ${this.url}. Is it running, and does the browser allow this page to reach it?`));
      this.ws.onclose = ended;
      this.ws.onerror = ended;  // Node sends no close after a failed connection
    }

    fail(err) {
      if (this.failed) return;  // closing below can report an error again
      this.failed = err;
      const w = this.waiting;
      this.waiting = null;
      if (w) w.reject(err);
      this.ws.close();
    }

    onMessage(data) {
      if (this.failed) return;
      let m;
      try { m = JSON.parse(data); } catch { m = null; }
      if (!m || typeof m !== 'object') { this.fail(new Error(`the ${this.what} sent something that is not a JSON object`)); return; }
      if (m.type === 'error') { this.fail(new Error(`the ${this.what} failed: ${String(m.message).slice(0, 500)}`)); return; }
      const w = this.waiting;
      if (!w) { this.fail(new Error(`the ${this.what} sent a message nobody asked for`)); return; }
      this.waiting = null;
      w.resolve(m);
    }

    /** The next message, which must be of `type`. */
    async receive(type) {
      if (this.failed) throw this.failed;
      const m = await new Promise((resolve, reject) => { this.waiting = { resolve, reject }; });
      if (m.type !== type) throw new Error(`the ${this.what} sent ${JSON.stringify(String(m.type).slice(0, 40))}, not "${type}"`);
      return m;
    }

    /** Opens the connection and starts a run. `sensors` describes the data (readable JSON). */
    async start(sensors) {
      await new Promise((resolve, reject) => {
        this.waiting = { resolve, reject };
        this.ws.onopen = () => { this.open = true; this.waiting = null; resolve(); };
      });
      const ready = this.receive('ready');
      this.ws.send(JSON.stringify({ type: 'start', protocol: PROTOCOL, version: VERSION, ...sensors }));
      const m = await ready;
      if (m.protocol !== PROTOCOL || m.version !== VERSION) {
        throw new Error(`the ${this.what} speaks ${m.protocol} version ${m.version}, not ${PROTOCOL} version ${VERSION}`);
      }
      this.ready = m;
      this.name = String(m.name || this.what).slice(0, 60);
    }

    async frame(buffer) {
      const reply = this.receive('result');
      if (!this.failed) this.ws.send(buffer);
      return reply;
    }

    /** Ends the run; a step still waiting for an answer fails. */
    close() {
      if (this.failed) return;
      if (this.open) this.ws.send(JSON.stringify({ type: 'end' }));
      this.fail(new Error('the run ended'));
    }
  }

  const api = { PROTOCOL, VERSION, checkUrl, encodeMessage, readPose, BridgeClient };
  globalThis.RneBridgeClient = api;
  if (typeof module === 'object' && module.exports) module.exports = api;
})();
