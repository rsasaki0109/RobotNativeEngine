// Runs the simulator's benchmark cases in headless Chromium and reports each
// case's 4-DoF ATE, resets and scale against an optional baseline.
//
//   node web/vio_sim/bench/run.mjs [--cases FILE] [--only NAME,...] [--jobs N]
//     [--seeds 1,2,...] [--out results.json] [--baseline baseline.json]
//     [--markdown FILE] [--ci]
//   ... --shard K/N --runs shard.json   (the Kth of N parts of the runs, no report)
//   node web/vio_sim/bench/run.mjs --merge a.json,b.json,... [--cases ...]
//     [--out ...] [--baseline ...] [--markdown ...]   (report the parts' runs)
//
// Each case runs once per seed (the page's Random seed: image and IMU noise,
// frame stamps and drops), `seeds` in the case or the defaults, or --seeds.
// One seed's noise can move a run's ATE by 2x, so a case reports the median
// over its seeds (and the range), and its resets summed over them.
//
// Needs web/vio_sim/pkg (build.sh), web/vio_sim/scenes (tools/make_scenes.sh)
// and Playwright's Chromium. A case's `query` is added to the page's URL, and
// its `cover` ([from, seconds] of simulated time) covers the lens. Each case sets
// the page's controls (by element id), runs to `seconds` of simulated time
// and reads window.simResult. A run fails when it errors, when no frame comes
// for `stallS` (default 300) of wall time, or when it takes over `timeoutS`
// (default 120 x seconds + 120). The latter only bounds a hopeless run: hosted
// runners differ by 2x in speed, which says nothing about the estimator. Runs
// are deterministic for a given browser and renderer: simulated time does not
// depend on wall-clock speed.
//
// --ci skips the cases marked `"ci": false` (the splat scene: SwiftShader on a
// hosted runner draws it about 20x slower than on a desktop CPU, over an hour
// a case) and lists them as skipped.
//
// With --baseline, a gated case fails when it resets more often than its
// baseline (over all its seeds), or when its median ATE exceeds 1.5 x the
// baseline's + 3 cm.
import { createRequire } from "node:module";
import { createServer } from "node:http";
import { readFile, writeFile, appendFile } from "node:fs/promises";
import { extname, join, normalize, dirname } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const root = join(here, "..");
const require = createRequire(import.meta.url);

const args = process.argv.slice(2);
const opt = (name, def) => {
  const i = args.indexOf(`--${name}`);
  return i >= 0 ? args[i + 1] : def;
};
const casesFile = opt("cases", join(here, "cases.json"));
const only = opt("only", "") ? opt("only").split(",") : null;
const ci = args.includes("--ci");
const jobs = +opt("jobs", 2);
const outFile = opt("out", null);
const baselineFile = opt("baseline", null);
const markdownFile = opt("markdown", process.env.GITHUB_STEP_SUMMARY || null);
const seedsArg = opt("seeds", null);
const shard = opt("shard", null);
const runsFile = opt("runs", null);
const mergeFiles = opt("merge", null);

const spec = JSON.parse(await readFile(casesFile, "utf8"));
const selected = spec.cases.filter((c) => !only || only.includes(c.name));
const skipped = ci ? selected.filter((c) => c.ci === false).map((c) => c.name) : [];
const cases = selected
  .filter((c) => !skipped.includes(c.name))
  .map((c) => ({
    gate: true,
    ...spec.defaults,
    ...c,
    controls: { ...spec.defaults.controls, ...(c.controls ?? {}) },
  }));
const baseline = baselineFile ? JSON.parse(await readFile(baselineFile, "utf8")) : null;
const seedsOf = (c) => (seedsArg ? seedsArg.split(",").map(Number) : c.seeds ?? [1]);

// One run per case and seed; a shard takes every Nth.
let runs = cases.flatMap((c) =>
  seedsOf(c).map((seed) => ({ ...c, seed, controls: { ...c.controls, "s-seed": seed } })),
);
if (shard) {
  const [k, n] = shard.split("/").map(Number);
  if (!(k >= 1 && k <= n)) throw new Error(`--shard ${shard}: want K/N with 1 <= K <= N`);
  runs = runs.filter((_, i) => i % n === k - 1);
}

// A static server for the page (module scripts and wasm need http).
const MIME = { ".html": "text/html", ".js": "text/javascript", ".mjs": "text/javascript", ".wasm": "application/wasm", ".json": "application/json" };
const server = createServer(async (req, res) => {
  const path = normalize(decodeURIComponent(new URL(req.url, "http://x").pathname)).replace(/^(\.\.[/\\])+/, "");
  const file = join(root, path.endsWith("/") ? `${path}index.html` : path);
  if (!file.startsWith(root)) return res.writeHead(403).end();
  try {
    const body = await readFile(file);
    res.writeHead(200, { "content-type": MIME[extname(file)] ?? "application/octet-stream" }).end(body);
  } catch {
    res.writeHead(404).end();
  }
});
let url = null; // set once the server listens (not when merging)

// Playwright only when running (merging needs no browser).
const launch = () => require("playwright").chromium.launch({ args: ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"] });

// Each case gets its own browser: pages of one browser share its GPU process,
// so one heavy case (a splat scene on SwiftShader) would starve the others.
async function runCase(c) {
  const browser = await launch();
  try {
    return await runCaseIn(browser, c);
  } finally {
    await browser.close();
  }
}

async function runCaseIn(browser, c) {
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  const errors = [];
  page.on("pageerror", (e) => errors.push(e.message));
  const consoleErrors = []; // diagnostics only (a missing favicon logs one)
  page.on("console", (m) => m.type() === "error" && consoleErrors.push(m.text()));
  await page.goto(c.query ? `${url}?${c.query}` : url);
  await page.waitForFunction(() => typeof window.simSummary === "function");
  await page.evaluate(({ c }) => {
    const set = (id, v) => {
      const el = document.getElementById(id);
      if (!el) throw new Error(`no control ${id}`);
      if (el.type === "checkbox") el.checked = !!v;
      else el.value = String(v);
      if (el.tagName === "SELECT" && el.value !== String(v)) throw new Error(`${id} has no option ${v}`);
      el.dispatchEvent(new Event("input", { bubbles: true }));
      el.dispatchEvent(new Event("change", { bubbles: true }));
    };
    set("s-scene", c.scene); // fills the path list
    set("s-path", c.path);
    for (const [id, v] of Object.entries(c.controls)) set(id, v);
    window.simStopAt = c.seconds;
    window.simCover = c.cover;
    window.simMap = false; // the view of the world; the camera's images are drawn all the same
    document.getElementById("b-start").click();
  }, { c });
  const t0 = Date.now();
  const timeoutMs = (c.timeoutS ?? c.seconds * 120 + 120) * 1000;
  const stallMs = (c.stallS ?? 300) * 1000;
  let lastFrames = null, lastFrameAt = t0;
  // Poll for the result; log progress now and then, and say how far a case
  // got when it times out.
  const state = () =>
    page.evaluate(() => {
      const s = window.simSummary?.();
      return { done: window.simResult ?? null, t: s?.t ?? null, frames: s?.frames ?? null, status: document.getElementById("status")?.textContent?.trim() ?? null };
    });
  let r = null;
  for (let lastLog = Date.now(); ; ) {
    const st = await state();
    if (st.done) {
      r = st.done;
      break;
    }
    const where = `sim t ${st.t?.toFixed(1) ?? "–"} s, ${st.frames ?? "–"} frames, status ${JSON.stringify(st.status)}`;
    const errs = [...errors, ...consoleErrors.map((e) => `console: ${e}`)].map((e) => `; ${e}`).join("").slice(0, 600);
    if (Date.now() - t0 > timeoutMs) throw new Error(`timed out after ${(timeoutMs / 1000).toFixed(0)} s at ${where}${errs}`);
    if (st.frames !== lastFrames) {
      lastFrames = st.frames;
      lastFrameAt = Date.now();
    }
    if (Date.now() - lastFrameAt > stallMs) throw new Error(`no new frame for ${(stallMs / 1000).toFixed(0)} s at ${where}${errs}`);
    if (Date.now() - lastLog > 120000) {
      console.error(`  ${c.name}: ${((Date.now() - t0) / 1000).toFixed(0)} s, ${where}${errs}`);
      lastLog = Date.now();
    }
    await new Promise((ok) => setTimeout(ok, 1000));
  }
  if (errors.length) throw new Error(`${c.name}: ${errors.join("; ")}`);
  return {
    name: c.name,
    seed: c.seed,
    ate: r.ate,
    finalError: r.finalError,
    driftPct: r.driftPct,
    dropped: r.dropped,
    resets: r.resets,
    scale: r.lengthTrue > 0 ? r.lengthEst / r.lengthTrue : null,
    trackedFrames: r.tracked,
    frames: r.frames,
    vioMs: r.vioMs,
    wallS: (Date.now() - t0) / 1000,
  };
}

let runResults = [];
if (mergeFiles) {
  for (const f of mergeFiles.split(",")) runResults.push(...JSON.parse(await readFile(f, "utf8")));
} else {
  await new Promise((ok) => server.listen(0, "127.0.0.1", ok));
  url = `http://127.0.0.1:${server.address().port}/`;
  // The slowest cases (the longest timeouts) first, so they overlap the rest.
  const queue = [...runs].sort((a, b) => (b.timeoutS ?? 0) - (a.timeoutS ?? 0));
  await Promise.all(
    Array.from({ length: Math.max(1, jobs) }, async () => {
      for (let c; (c = queue.shift()); ) {
        const label = `${c.name} (seed ${c.seed})`;
        let r;
        try {
          r = await runCase(c);
          console.error(`${label}: ATE ${fmt(r.ate)} m, resets ${r.resets}, scale ${fmt(r.scale, 3)} (${r.wallS.toFixed(0)} s)`);
        } catch (e) {
          // A run that errors or times out fails its case (gated or not) but
          // the others still run and report.
          r = { name: c.name, seed: c.seed, error: String(e.message ?? e).split("\n")[0] };
          console.error(`${label}: ${r.error}`);
        }
        runResults.push(r);
      }
    }),
  );
  server.close();
}
if (shard) {
  if (runsFile) await writeFile(runsFile, JSON.stringify(runResults, null, 2) + "\n");
  process.exit(runResults.some((r) => r.error) ? 1 : 0);
}

const median = (v) => {
  const s = v.filter((x) => x != null && Number.isFinite(x)).sort((a, b) => a - b);
  if (!s.length) return null;
  const m = s.length >> 1;
  return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2;
};
// A case's runs, in seed order, summed up.
const results = cases.map((c) => {
  const mine = runResults.filter((r) => r.name === c.name).sort((a, b) => a.seed - b.seed);
  const failed = mine.find((r) => r.error);
  const missing = seedsOf(c).filter((seed) => !mine.some((r) => r.seed === seed));
  const base = { name: c.name, gate: c.gate, note: c.note, seconds: c.seconds, seeds: mine.map((r) => r.seed) };
  if (failed || missing.length) {
    return { ...base, gate: true, error: failed ? `seed ${failed.seed}: ${failed.error}` : `no run for seed ${missing.join(", ")}`, ate: null, resets: null, scale: null, finalError: null, runs: mine };
  }
  const ates = mine.map((r) => r.ate);
  return {
    ...base,
    ate: median(ates),
    ateMin: Math.min(...ates),
    ateMax: Math.max(...ates),
    finalError: median(mine.map((r) => r.finalError)),
    driftPct: median(mine.map((r) => r.driftPct)),
    dropped: mine.reduce((n, r) => n + (r.dropped ?? 0), 0),
    resets: mine.reduce((n, r) => n + r.resets, 0),
    scale: median(mine.map((r) => r.scale)),
    runs: mine,
  };
});

function fmt(v, d = 3) {
  return v == null || !Number.isFinite(v) ? "–" : v.toFixed(d);
}
function verdict(r) {
  if (r.error) return { ok: false, why: r.error };
  const b = baseline?.[r.name];
  if (!b) return { ok: true, why: baseline ? "no baseline" : "" };
  const bad = [];
  if (r.resets > b.resets) bad.push(`resets ${b.resets} → ${r.resets}`);
  if (r.ate == null) bad.push("no ATE");
  else if (b.ate != null && r.ate > 1.5 * b.ate + 0.03) bad.push(`ATE ${fmt(b.ate)} → ${fmt(r.ate)} m`);
  return { ok: !r.gate || bad.length === 0, why: bad.join(", ") || "ok" };
}

const rows = results.map((r) => ({ r, v: verdict(r), b: baseline?.[r.name] }));
const seedsNote = [...new Set(results.map((r) => r.seeds.join(", ")))].join(" / ");
const md = [
  "## Simulator benchmark",
  "",
  `${results.length} cases, ${runResults.length} runs of ${cases[0]?.seconds ?? "?"} s each, seeds ${seedsNote || "–"}. Per case, the median over its seeds of the 4-DoF ATE over the run (and the range), scale (estimated / true path length), final error and drift (final error / distance travelled); resets over all its seeds.`,
  "",
  "| case | ATE (m) | range | baseline | resets | scale | final error (m) | drift | verdict |",
  "|---|---:|---:|---:|---:|---:|---:|---:|---|",
  ...rows.map(({ r, v, b }) =>
    `| ${r.name}${r.gate ? "" : " (not gated)"} | ${fmt(r.ate)} | ${r.ateMin == null ? "–" : `${fmt(r.ateMin)}–${fmt(r.ateMax)}`} | ${b ? fmt(b.ate) : "–"} | ${r.resets ?? "–"} | ${fmt(r.scale)} | ${fmt(r.finalError)} | ${r.driftPct == null ? "–" : `${r.driftPct.toFixed(1)} %`} | ${v.ok ? "✅" : "❌"} ${v.why} |`,
  ),
  "",
  ...(skipped.length ? [`Skipped on CI (too slow on a hosted runner; run them locally): ${skipped.join(", ")}.`, ""] : []),
].join("\n");
console.log(md);
if (markdownFile) await appendFile(markdownFile, md + "\n");
if (outFile) await writeFile(outFile, JSON.stringify(Object.fromEntries(results.map((r) => [r.name, r])), null, 2) + "\n");
const failed = rows.filter(({ v }) => !v.ok);
if (failed.length) {
  // A run that did not finish says nothing about the numbers.
  const names = (rows) => rows.map(({ r }) => r.name).join(", ");
  const unfinished = failed.filter(({ r }) => r.error), regressed = failed.filter(({ r }) => !r.error);
  if (unfinished.length) console.error(`did not finish: ${names(unfinished)}`);
  if (regressed.length) console.error(`regressed: ${names(regressed)}`);
  process.exit(1);
}
