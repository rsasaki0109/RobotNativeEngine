// Your own gait or navigation in place of the built-in one: the robot's sensors (sim/src/own.rs,
// own_nav.rs) go over a WebSocket, and the answer commands the motors, or tells the built-in gait how
// to walk (lock-step: a slow program slows the simulation and misses nothing; protocol:
// web/bridge/README.md). The ground truth is never sent.
// No DOM: the worker uses it, and the test under Node.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('../robot_sim/bridge_client.js'));
  else root.LeggedSimBridge = factory(root.RneBridgeClient);
})(typeof self !== 'undefined' ? self : this, function (client) {
  'use strict';

  const { BridgeClient, encodeMessage } = client;
  const KIND_ROBOT = 3;
  const NS = 1e9;

  /** A frame message from LeggedSim.ownFrame() or ownNavFrame() (JSON text), ownImu() and ownArrays(). */
  function encodeFrame({ seq, timeS, frame, imu, arrays = new Uint8Array() }) {
    const text = new TextEncoder().encode(frame);
    const payload = new Uint8Array(text.length + arrays.length);
    payload.set(text);
    payload.set(arrays, text.length);
    const samples = [];
    for (let i = 0; i < imu.length; i += 7) {
      samples.push({ ns: BigInt(Math.round(imu[i] * NS)), v: imu.subarray(i + 1, i + 7) });
    }
    return encodeMessage({
      kind: KIND_ROBOT, seq, stampNs: BigInt(Math.round(timeS * NS)), imu: samples, count: payload.length, width: text.length, payload,
    });
  }

  const numbers = (v, n) => Array.isArray(v) && v.length === n && v.every(Number.isFinite);
  const perJoint = [(v) => Number.isFinite(v) || numbers(v, 12), 'a finite number or twelve'];
  const text = [(v) => typeof v === 'string', 'a text'];
  const states = ['driving', 'done', 'failed'];
  /** What each kind of program may answer: the key, what it must be, and that in words. */
  const ANSWERS = {
    gait: [
      ['q', (v) => numbers(v, 12), 'twelve finite numbers (rad)'],
      ['dq', ...perJoint], ['kp', ...perJoint], ['kd', ...perJoint], ['tau', ...perJoint],
      ['velocity', (v) => numbers(v, 2), 'two finite numbers (m/s)'],
    ],
    navigation: [
      ['command', (v) => numbers(v, 3), 'three finite numbers (m/s, m/s, rad/s)'],
      ['status', (v) => states.includes(v), `one of ${states.join(', ')}`],
      ['reason', ...text],
      ['pose', (v) => numbers(v, 3), 'three finite numbers (x, y, yaw)'],
      ['path', (v) => Array.isArray(v) && v.every((p) => numbers(p, 2)), 'a list of points of two finite numbers'],
    ],
  };

  const angle = [Number.isFinite, 'a finite number (rad)'];
  // One that takes the task "fetch" also moves the arm.
  ANSWERS.fetching = [
    ...ANSWERS.navigation,
    ['arm', (v) => numbers(v, 5), 'five finite numbers (rad)'],
    ['hand', (v) => numbers(v, 3), 'three finite numbers (m)'],
    ['pitch', ...angle], ['closing', ...angle],
    ['gripper', (v) => ['open', 'close'].includes(v), 'one of open, close'],
    ['note', ...text],
  ];
  const ARM_KEYS = ['arm', 'hand', 'pitch', 'closing', 'gripper'];

  /** The answer to frame `seq` with its types checked, as ownReply() or ownNavReply() takes it. */
  function readReply(m, seq, kind = 'gait', fetches = false) {
    if (m.seq !== seq) throw new Error(`the ${kind} answered frame ${m.seq}, not ${seq}`);
    const out = {};
    const moves = kind === 'navigation' && !fetches && ARM_KEYS.find((key) => m[key] !== undefined && m[key] !== null);
    if (moves) throw new Error(`the navigation's answer has ${moves}, but its tasks have no "fetch"`);
    for (const [key, ok, what] of ANSWERS[fetches ? 'fetching' : kind]) {
      if (m[key] === undefined || m[key] === null) continue;
      if (!ok(m[key])) throw new Error(`the ${kind}'s ${key} is not ${what}`);
      out[key] = m[key];
    }
    return out;
  }

  /** One connection, for one run of the simulation. */
  class BridgeProgram {
    constructor(url, WebSocketImpl) {
      this.client = new BridgeClient(url, WebSocketImpl, 'program');
      this.seq = 0;
      this.steps = 0;  // physics steps between two frames
      this.kind = null;  // 'gait' or 'navigation', once it has said so
      this.fetches = false;  // a navigation that also takes the task "fetch"
      this.getsUp = false;  // a gait that also gets the robot up after a fall
    }

    /** Connects; `info` is LeggedSim.ownInfo(), parsed. Resolves to the program's name. A program that
     *  takes the task "goto" navigates, and fetches if it takes "fetch" too; one without tasks is a gait. */
    async start(info) {
      await this.client.start(info);
      const { tasks, rate_hz: asked, gets_up: getsUp } = this.client.ready;
      const refuse = (why) => { this.close(); throw new Error(why); };
      if (tasks) {
        if (!Array.isArray(tasks) || !tasks.includes('goto')) refuse('the program takes none of the tasks here: "goto"');
        this.kind = 'navigation';
        this.fetches = tasks.includes('fetch');
        this.steps = info.navigation.steps;
      } else {
        const rate = asked ?? info.default_rate_hz;
        if (!info.rates_hz.includes(rate)) refuse(`the gait's rate_hz is not one of ${info.rates_hz.join(', ')}`);
        this.kind = 'gait';
        this.getsUp = getsUp === true;
        this.steps = info.imu.rate_hz / rate;
      }
      return this.client.name;
    }

    /** Gives `sim`, a LeggedSim, into the program's hands. */
    take(sim) {
      if (this.kind === 'gait') sim.setOwn(true, this.getsUp);
      else if (!sim.setOwnNav(true, this.fetches)) throw new Error('this program navigates, and only the house and the field are to be navigated: choose one of those courses');
    }

    /** Asks the program once about `sim` and passes on its answer. Resolves to whether it was asked:
     *  not while the robot lies on the ground, unless it gets it up, or is off the course, nor a navigation before time has passed. */
    async control(sim, timeS) {
      const navigates = this.kind === 'navigation';
      const frame = navigates ? sim.ownNavFrame() : sim.ownFrame();
      if (frame === undefined) return false;
      const seq = this.seq++;
      const arrays = sim.ownArrays();
      const m = await this.client.frame(encodeFrame({ seq, timeS, frame, imu: sim.ownImu(), arrays }));
      if (this.client.failed) throw this.client.failed;  // closed meanwhile: `sim` may be gone
      const reply = JSON.stringify(readReply(m, seq, this.kind, this.fetches));
      if (navigates) sim.ownNavReply(reply);
      else sim.ownReply(reply);
      return true;
    }

    close() {
      this.client.close();
    }
  }

  return { encodeFrame, readReply, BridgeProgram };
});
