// The match (pkg/, Rust), away from the drawing: it plays in real time, or slower where the
// device is too slow, and posts what is to be drawn after every step of 1/50 s.
importScripts('pkg/rne_g1_party.js');

const STEP_MS = 20;
let party = null;
let run = 0;
let skill = [];  // empty: the coach plays
let on = false;
let paused = false;
let owed = 0;
let last = 0;
/** Milliseconds that a step takes, smoothed. */
let takes = 0;

function frame() {
  const [poses, moving] = [party.poses(), party.moving()];
  const status = JSON.parse(party.status());
  const { seen } = status;
  if (status.snow) {
    // Where it will be when a turn made now begins to show.
    const [over, heads] = [seen.speed * 1.3, seen.heads_aside];
    const x = 320 - seen.finish_ahead + over * Math.cos(heads);
    status.soon = [x, party.height(x), seen.from_middle + over * Math.sin(heads)];
    status.ground = party.height(status.follow[0] - 5);
  }
  postMessage({ type: 'frame', run, status, poses, moving, takes }, [poses.buffer, moving.buffer]);
}

function start({ game, seed, coach, wishes }) {
  if (party) party.free();
  party = null;
  run += 1;
  party = new wasm_bindgen.Party(game, seed);
  skill = coach ? [] : wishes;
  const still = party.still();
  postMessage({ type: 'start', run, spec: JSON.parse(party.spec()), meshes: JSON.parse(party.meshes()), still }, [still.buffer]);
  frame();
  on = true;
  owed = 0;
  last = performance.now();
}

function tick() {
  try {
    const now = performance.now();
    // What cannot be kept up with is not owed: the match slows.
    owed = Math.min(owed + Math.min(now - last, 100), 3 * STEP_MS);
    last = now;
    if (!on || paused) owed = 0;
    if (owed >= STEP_MS) {
      owed -= STEP_MS;
      on = party.play(new Float64Array(skill));
      frame();
      takes += 0.05 * (performance.now() - now - takes);
    }
    setTimeout(tick, owed >= STEP_MS ? 0 : 4);
  } catch (error) {
    fail(error);
  }
}
function fail(error) {
  on = false;
  postMessage({ type: 'error', message: String(error.message || error) });
}

onmessage = ({ data }) => {
  try {
    if (data.type === 'start') start(data);
    else if (data.type === 'skill') { if (skill.length) skill = data.skill; }
    else if (data.type === 'pause') paused = data.paused;
  } catch (error) {
    fail(error);
  }
};
wasm_bindgen({ module_or_path: 'pkg/rne_g1_party_bg.wasm' }).then(() => {
  postMessage({ type: 'ready' });
  last = performance.now();
  tick();
}).catch(fail);
