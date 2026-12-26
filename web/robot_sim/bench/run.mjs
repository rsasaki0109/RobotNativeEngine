// Runs the evaluation of navigation, or of pick and place, (../bench.js) without a browser and prints its table.
//
//   node web/robot_sim/bench/run.mjs [--own ws://localhost:8765] [--kind navigation|pick-place]
//     [--no-rne] [--seeds 1,2,3] [--only bedroom,explore] [--place apartment|office] [--jobs N] [--out results.json]
//
// Needs web/robot_sim/pkg (build.sh) and Node.js 22 or newer. --own also evaluates the program
// listening there. A run depends on its seed only, not on --jobs or the computer's speed, as long
// as your program does not use the wall clock.
import fs from 'node:fs';
import { createRequire } from 'node:module';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import vm from 'node:vm';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';

const here = path.dirname(fileURLToPath(import.meta.url));
const bench = createRequire(import.meta.url)('../bench.js');

async function work() {
  const pkg = path.join(here, '../pkg/rne_robot_sim');
  const api = vm.runInThisContext(`${fs.readFileSync(`${pkg}.js`, 'utf8')}\nwasm_bindgen`);
  api.initSync({ module: fs.readFileSync(`${pkg}_bg.wasm`) });
  parentPort.on('message', async (item) => {
    try {
      parentPort.postMessage({ result: await bench.run({ RobotSim: api.RobotSim, WebSocketImpl: WebSocket, url: workerData.url, item }) });
    } catch (e) {
      parentPort.postMessage({ error: String(e.message || e) });
    }
  });
}

function usage(message) {
  console.error(`run.mjs: ${message}`);
  process.exit(2);
}

async function main() {
  let args;
  try {
    args = parseArgs({
      options: {
        own: { type: 'string' }, 'no-rne': { type: 'boolean' }, seeds: { type: 'string', default: '1,2,3' },
        only: { type: 'string' }, place: { type: 'string' }, kind: { type: 'string' }, jobs: { type: 'string' }, out: { type: 'string' },
      },
    }).values;
  } catch (e) {
    usage(e.message);
  }
  const seeds = args.seeds.split(',').map(Number);
  if (!seeds.every((s) => Number.isSafeInteger(s) && s >= 0)) usage('--seeds takes whole numbers, as 1,2,3');
  if (args.place && !['apartment', 'office'].includes(args.place)) usage('--place is apartment or office');
  if (args.kind && !bench.KINDS[args.kind]) usage(`--kind is ${Object.keys(bench.KINDS).join(' or ')}`);
  const names = args.only ? args.only.split(',')
    : bench.tasksIn(args.place, args.kind).map((x) => x.name);
  const unknown = names.find((n) => !bench.TASKS.some((x) => x.name === n));
  if (unknown !== undefined) usage(`no task "${unknown}"; there are ${bench.TASKS.map((x) => x.name).join(', ')}`);
  const jobs = args.jobs ? Number(args.jobs) : Math.min(4, Math.max(1, os.availableParallelism() - 1));
  if (!Number.isInteger(jobs) || jobs < 1) usage('--jobs takes a whole number from 1');
  if (args['no-rne'] && !args.own) usage('--no-rne leaves nothing to run without --own');
  const tasks = bench.TASKS.filter((x) => names.includes(x.name));
  if (new Set(tasks.map(bench.kindOf)).size > 1) usage('--only takes tasks of one kind: driving, pick and place, or household things');
  if (!fs.existsSync(path.join(here, '../pkg/rne_robot_sim_bg.wasm'))) usage('run web/robot_sim/build.sh first');

  const items = bench.plan({ seeds, own: !!args.own, rne: !args['no-rne'], tasks });
  const results = new Array(items.length);
  let next = 0;
  let done = 0;
  await new Promise((resolve, reject) => {
    for (let k = 0; k < Math.min(jobs, items.length); k++) {
      const worker = new Worker(fileURLToPath(import.meta.url), { workerData: { url: args.own } });
      let at = -1;
      const give = () => {
        if (next < items.length) worker.postMessage(items[at = next++]);
        else worker.terminate();
      };
      worker.on('error', reject);
      worker.on('message', (m) => {
        if (m.error) { reject(new Error(m.error)); return; }
        const r = results[at] = m.result;
        done++;
        console.error(`${done}/${items.length} ${r.name}, ${r.task}, seed ${r.seed}: ${r.success ? 'success' : `no success (${r.outcome})`}, ${r.time_s.toFixed(1)} s, ${r.distance_m.toFixed(1)} m, ${r.bumps} bumps`);
        if (done === items.length) resolve();
        give();
      });
      give();
    }
  });
  console.log(bench.markdown(results));
  if (args.out) fs.writeFileSync(args.out, `${JSON.stringify({ goal_m: bench.GOAL_M, place_m: bench.PLACE_M, area_m: bench.AREA_M, results }, null, 1)}\n`);
}

if (isMainThread) main().then(() => process.exit(0), (e) => { console.error(`run.mjs: ${e.message}`); process.exit(1); });
else work();
