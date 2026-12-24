// The simulation (pkg/, Rust) and the connection to your own gait, away from the drawing: a slow
// graphics card then slows neither.
importScripts('pkg/rne_legged_sim.js', 'pkg/bridge_client.js', 'bridge.js');

const TICK_MS = 8;
const POST_MS = 15;
/** Physics steps between two looks at the robot, so that the charts see every step of the feet. */
const LOOK_STEPS = 5;

let dt = 0;
let sim = null;
let run = 0;
let status = null;
let samples = [];
let rate = 1;
let paused = false;
let owed = 0;  // simulated seconds
let last = performance.now();
let posted = 0;
// While `url` is set your program has the motors; `link` is the connection once it is made.
let own = { url: null };

const tell = (more) => postMessage({ type: 'own', state: own.link ? 'on' : own.url !== null ? 'connecting' : 'off', ...more });

function look() {
  status = JSON.parse(sim.status());
  samples.push({
    time: status.time_s, asked: status.command[0], measured: status.measured[0],
    estimate: status.estimate && status.estimate[0], down: status.feet.map((f) => f.down),
  });
}
function post() {
  const poses = sim.poses();
  postMessage({ type: 'frame', run, status, samples, poses, answerMs: own.link ? own.ms : null }, [poses.buffer]);
  samples = [];
  posted = performance.now();
}

function start(options, gait) {
  if (sim) sim.free();
  sim = null;
  sim = new wasm_bindgen.LeggedSim(JSON.stringify(options));
  sim.setGait(...gait);
  run += 1;
  samples = [];
  owed = 0;
  const heights = sim.heights();
  postMessage({ type: 'course', run, heights, columns: sim.columns() }, [heights.buffer]);
  look();
  post();
  if (own.url !== null) connect(own.url);  // one connection for each run
}

/** The built-in gait takes over; `error`: why, if you did not ask for it. */
function drop(error = '') {
  const { gait } = own;
  own = { url: null };
  if (gait) gait.close();
  if (sim) sim.setOwn(false);
  tell({ error });
}
async function connect(url) {
  if (own.gait) own.gait.close();
  const mine = own = { url };
  tell();
  try {
    mine.gait = new LeggedSimBridge.BridgeGait(url, WebSocket);
    const name = await mine.gait.start(JSON.parse(sim.ownInfo()));
    if (own !== mine) return;
    sim.setOwn(true);
    Object.assign(mine, { link: mine.gait, next: 0, ms: null });
    tell({ name, hz: Math.round(1 / (mine.link.steps * dt)) });
  } catch (error) {
    if (own === mine) drop(error.message);
  }
}

/** Steps the simulated time owed, asking your program whenever its turn has come. */
async function advance() {
  const now = performance.now();
  owed += (Math.min(100, now - last) / 1000) * rate;
  last = now;
  if (!sim || paused || (own.url !== null && !own.link)) { owed = 0; return; }
  // What cannot be kept up with is not owed: the simulation slows.
  owed = Math.min(owed, 0.1 * rate);
  const mine = own;
  const mySim = sim;
  try {
    while (own === mine && sim === mySim && !paused && owed >= dt) {
      if (mine.link && mine.next === 0) {
        const asked = performance.now();
        if (await mine.link.control(sim, status.time_s)) {
          const took = performance.now() - asked;
          mine.ms = mine.ms === null ? took : mine.ms + 0.05 * (took - mine.ms);
        }
        mine.next = mine.link.steps;
      }
      const steps = Math.min(LOOK_STEPS, mine.link ? mine.next : Math.floor(owed / dt + 1e-9));
      sim.step(steps);
      if (mine.link) mine.next -= steps;
      owed -= steps * dt;
      look();
      if (performance.now() - posted > POST_MS) post();
    }
  } catch (error) {
    if (own === mine && mine.link) drop(error.message);
    else if (own === mine) throw error;
  }
}
async function tick() {
  try {
    await advance();
    if (samples.length && performance.now() - posted > POST_MS) post();
    setTimeout(tick, TICK_MS);
  } catch (error) {
    fail(error);
  }
}
function fail(error) {
  postMessage({ type: 'error', message: String(error.message || error) });
}

const CALLS = ['drive', 'walkCourse', 'push', 'setFriction', 'setGait', 'standUp'];
onmessage = ({ data: m }) => {
  try {
    if (m.type === 'start') start(m.options, m.gait);
    else if (m.type === 'rate') rate = m.rate;
    else if (m.type === 'pause') paused = m.paused;
    else if (m.type === 'own' && m.url === null) drop();
    else if (m.type === 'own') connect(m.url);
    else if (m.type === 'call' && CALLS.includes(m.name) && sim) {
      sim[m.name](...m.args);
      look();
      post();
    }
  } catch (error) {
    fail(error);
  }
};

wasm_bindgen({ module_or_path: 'pkg/rne_legged_sim_bg.wasm' }).then(() => {
  const about = JSON.parse(wasm_bindgen.about());
  dt = about.dt_s;
  postMessage({ type: 'ready', about });
  tick();
}).catch(fail);
