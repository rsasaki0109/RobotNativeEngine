// The simulation (pkg/, Rust) and the connection to your own program, away from the drawing: a slow
// graphics card then slows neither. The evaluation (bench.js) runs here too, on simulations of its own.
importScripts('pkg/rne_legged_sim.js', 'pkg/bridge_client.js', 'bridge.js', 'bench.js');

const TICK_MS = 8;
const POST_MS = 15;
/** What navigation sees and plans is shown this often, and its map. */
const NAV_MS = 120;
const MAP_MS = 600;
/** Physics steps between two looks at the robot, so that the charts see every step of the feet. */
const LOOK_STEPS = 5;

let dt = 0;
let sim = null;
let run = 0;
let status = null;
let samples = [];
let rate = 1;
let paused = false;
let hidden = false;  // the page, behind another tab: an evaluation goes on
let owed = 0;  // simulated seconds
let last = performance.now();
let posted = 0;
let navPosted = 0;
let mapPosted = 0;
// While `url` is set your program walks the robot or navigates; `link` is the connection once it is made.
let own = { url: null };
/** The evaluation running: { link: the connection of its run }. `sim` is null meanwhile. */
let bench = null;

const tell = (more) => postMessage({ type: 'own', state: own.link ? 'on' : own.url !== null ? 'connecting' : 'off', ...more });

function look(now = JSON.parse(sim.status())) {
  status = now;
  samples.push({
    time: status.time_s, asked: status.command[0], measured: status.measured[0],
    estimate: status.estimate && status.estimate[0], down: status.feet.map((f) => f.down),
  });
}
function post(of = sim) {
  const [poses, things] = [of.poses(), of.thingPoses()];
  postMessage({ type: 'frame', run, status, samples, poses, things, answerMs: own.link ? own.ms : null }, [poses.buffer, things.buffer]);
  samples = [];
  posted = performance.now();
  if (status.nav && posted - navPosted > NAV_MS) postNav(of);
}
function postNav(of) {
  navPosted = posted;
  const [origin, path, points, hand] = [of.navOrigin(), of.navPath(), of.navPoints(), of.handPoints()];
  const map = posted - mapPosted > MAP_MS ? of.navMap() : null;
  if (map) mapPosted = posted;
  postMessage({ type: 'nav', run, origin, path, points, hand, map }, [path.buffer, points.buffer, hand.buffer, ...(map ? [map.buffer] : [])]);
}

/** Shows the page a new simulation. */
function show(of, course) {
  run += 1;
  samples = [];
  navPosted = mapPosted = -Infinity;
  const heights = of.heights();
  postMessage({ type: 'course', run, course, heights, columns: of.columns(), things: JSON.parse(of.things()) }, [heights.buffer]);
  look(JSON.parse(of.status()));
  post(of);
}

function start(options, gait) {
  endBench();
  if (sim) sim.free();
  sim = null;
  sim = new wasm_bindgen.LeggedSim(JSON.stringify(options));
  sim.setGait(gait[0], gait[1]);
  sim.setLooks(gait[2]);
  owed = 0;
  show(sim, options.course);
  if (own.url !== null) connect(own.url);  // one connection for each run
}

/** The built-in gait and navigation take over; `error`: why, if you did not ask for it. */
function drop(error = '') {
  const { program, link } = own;
  own = { url: null };
  if (program) program.close();
  if (sim && link) {
    if (link.kind === 'gait') sim.setOwn(false, false);
    else sim.setOwnNav(false, false);
  }
  tell({ error });
}
async function connect(url) {
  if (own.program) own.program.close();
  const mine = own = { url };
  tell();
  try {
    mine.program = new LeggedSimBridge.BridgeProgram(url, WebSocket);
    const name = await mine.program.start(JSON.parse(sim.ownInfo()));
    if (own !== mine) return;
    mine.program.take(sim);
    Object.assign(mine, { link: mine.program, next: 0, ms: null });
    tell({ name, kind: mine.link.kind, fetches: mine.link.fetches, hz: Math.round(1 / (mine.link.steps * dt)) });
  } catch (error) {
    if (own === mine) drop(error.message);
  }
}

/** Steps the simulated time owed, asking your program whenever its turn has come. */
async function advance() {
  const now = performance.now();
  owed += (Math.min(100, now - last) / 1000) * rate;
  last = now;
  if (!sim || paused || hidden || (own.url !== null && !own.link)) { owed = 0; return; }
  // What cannot be kept up with is not owed: the simulation slows.
  owed = Math.min(owed, 0.1 * rate);
  const mine = own;
  const mySim = sim;
  try {
    while (own === mine && sim === mySim && !paused && !hidden && owed >= dt) {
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
function endBench() {
  if (bench && bench.link) bench.link.close();
  bench = null;
}
/** Runs the evaluation as fast as it goes, showing it meanwhile. The page starts a run after it. */
async function runBench(seeds, about) {
  endBench();
  const mine = bench = { link: null };
  const { url } = own;
  const { kind, fetches } = own.link || {};
  if (own.program) own.program.close();
  own = { url };  // start() connects anew
  if (sim) sim.free();
  sim = null;
  const items = LeggedSimBench.plan({ seeds, own: about === 'fetching' || about === 'tidying' ? !!fetches : kind === about, tasks: LeggedSimBench.TASKS_OF[about] });
  try {
    for (const [index, item] of items.entries()) {
      postMessage({ type: 'bench', index, count: items.length, item: { task: item.task.name, own: item.own } });
      let shown = null;
      const result = await LeggedSimBench.run({
        LeggedSim: wasm_bindgen.LeggedSim, WebSocketImpl: WebSocket, url, item,
        onSim(of) { shown = of; show(of, item.task.course || 'flat'); },
        onLink(link) { mine.link = link; },
        async tick(now) {
          look(now);
          if (performance.now() - posted < POST_MS && !paused) return bench === mine;
          post(shown);
          do await new Promise((resolve) => setTimeout(resolve, paused ? 50 : 0));
          while (paused && bench === mine);
          return bench === mine;
        },
      });
      if (bench !== mine) return;
      postMessage({ type: 'bench', result });
    }
    postMessage({ type: 'bench', done: true });
  } catch (error) {
    if (bench === mine) postMessage({ type: 'bench', done: true, error: String(error.message || error) });
  }
}

async function tick() {
  try {
    await advance();
    if (sim && samples.length && performance.now() - posted > POST_MS) post();
    setTimeout(tick, TICK_MS);
  } catch (error) {
    fail(error);
  }
}
function fail(error) {
  postMessage({ type: 'error', message: String(error.message || error) });
}

const CALLS = ['drive', 'walkCourse', 'push', 'setFriction', 'setGait', 'setLooks', 'standUp', 'getUp', 'throwDown', 'goRound', 'addPlace', 'fetch', 'tidy'];
onmessage = ({ data: m }) => {
  try {
    if (m.type === 'start') start(m.options, m.gait);
    else if (m.type === 'rate') rate = m.rate;
    else if (m.type === 'pause') ({ paused, hidden } = m);
    else if (m.type === 'bench') runBench(m.seeds, m.about);
    else if (m.type === 'own' && m.url === null) drop();
    else if (m.type === 'own') connect(m.url);
    else if (m.type === 'call' && CALLS.includes(m.name) && sim) {
      const taken = sim[m.name](...m.args);
      if (m.name === 'tidy' && !taken) postMessage({ type: 'no_room' });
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
