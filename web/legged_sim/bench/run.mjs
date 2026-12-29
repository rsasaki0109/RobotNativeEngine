// Runs the evaluation of a gait or, with --nav, of a navigation or, with --fetch, of fetching things, or with --tidy, of tidying up (../bench.js) without a browser and
// prints its table.
//
//   node web/legged_sim/bench/run.mjs [--nav | --fetch | --tidy] [--own ws://localhost:8765] [--no-rne] [--seeds 1,2,3]
//     [--only stairs-6,slope-16] [--jobs N] [--blind] [--out results.json]
//
// Needs web/legged_sim/pkg (build.sh) and Node.js 22 or newer. --own also evaluates the program
// listening there. A run depends on its seed only, not on --jobs or the computer's speed, as long
// as your program does not use the wall clock. With --blind the built-in gait does not look at the ground
// ahead.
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
  const pkg = path.join(here, '../pkg/rne_legged_sim');
  const api = vm.runInThisContext(`${fs.readFileSync(`${pkg}.js`, 'utf8')}\nwasm_bindgen`);
  api.initSync({ module: fs.readFileSync(`${pkg}_bg.wasm`) });
  parentPort.on('message', async (item) => {
    try {
      parentPort.postMessage({ result: await bench.run({ LeggedSim: api.LeggedSim, WebSocketImpl: WebSocket, url: workerData.url, item }) });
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
        own: { type: 'string' }, nav: { type: 'boolean' }, fetch: { type: 'boolean' }, tidy: { type: 'boolean' }, 'no-rne': { type: 'boolean' }, blind: { type: 'boolean' }, seeds: { type: 'string', default: '1,2,3' },
        only: { type: 'string' }, jobs: { type: 'string' }, out: { type: 'string' },
      },
    }).values;
  } catch (e) {
    usage(e.message);
  }
  const seeds = args.seeds.split(',').map(Number);
  if (!seeds.every((s) => Number.isSafeInteger(s) && s >= 0)) usage('--seeds takes whole numbers, as 1,2,3');
  const all = bench.TASKS_OF[args.tidy ? 'tidying' : args.fetch ? 'fetching' : args.nav ? 'navigation' : 'gait'];
  const names = args.only ? args.only.split(',') : all.map((x) => x.name);
  const unknown = names.find((n) => !all.some((x) => x.name === n));
  if (unknown !== undefined) usage(`no task "${unknown}"; there are ${all.map((x) => x.name).join(', ')}`);
  const jobs = args.jobs ? Number(args.jobs) : Math.min(4, Math.max(1, os.availableParallelism() - 1));
  if (!Number.isInteger(jobs) || jobs < 1) usage('--jobs takes a whole number from 1');
  if (args['no-rne'] && !args.own) usage('--no-rne leaves nothing to run without --own');
  const tasks = all.filter((x) => names.includes(x.name));
  if (!fs.existsSync(path.join(here, '../pkg/rne_legged_sim_bg.wasm'))) usage('run web/legged_sim/build.sh first');

  const items = bench.plan({ seeds, own: !!args.own, rne: !args['no-rne'], tasks, blind: args.blind });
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
        console.error(`${done}/${items.length} ${r.name}, ${r.task}, seed ${r.seed}: ${r.success ? 'success' : `no success (${r.outcome})`}, ${r.time_s.toFixed(1)} s`);
        if (done === items.length) resolve();
        give();
      });
      give();
    }
  });
  console.log(bench.markdown(results));
  if (args.out) fs.writeFileSync(args.out, `${JSON.stringify({ results }, null, 1)}\n`);
}

if (isMainThread) main().then(() => process.exit(0), (e) => { console.error(`run.mjs: ${e.message}`); process.exit(1); });
else work();
