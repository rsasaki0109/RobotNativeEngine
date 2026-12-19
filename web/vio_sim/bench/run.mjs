// Runs the simulator's benchmark cases in headless Chromium and reports each
// run's 4-DoF ATE, resets and scale against an optional baseline.
//
//   node web/vio_sim/bench/run.mjs [--cases FILE] [--only NAME,...] [--jobs N]
//     [--out results.json] [--baseline baseline.json] [--markdown FILE] [--ci]
//
// Needs web/vio_sim/pkg (build.sh), web/vio_sim/scenes (tools/make_scenes.sh)
// and Playwright's Chromium. A case's `query` is added to the page's URL. Each case sets
// the page's controls (by element id), runs to `seconds` of simulated time
// and reads window.simResult; `timeoutS` (default 60 x seconds + 120) bounds
// its wall time. A case that errors or times out fails. Runs are deterministic for a given browser and
// renderer: simulated time does not depend on wall-clock speed.
//
// --ci skips the cases marked `"ci": false` (the splat scene: SwiftShader on a
// hosted runner draws it about 20x slower than on a desktop CPU, over an hour
// a case) and lists them as skipped.
//
// With --baseline, a gated case fails when it resets more often than its
// baseline, or when its ATE exceeds 1.5 x the baseline's + 3 cm.
import { createRequire } from "node:module";
import { createServer } from "node:http";
import { readFile, writeFile, appendFile } from "node:fs/promises";
import { extname, join, normalize, dirname } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const root = join(here, "..");
const require = createRequire(import.meta.url);
const { chromium } = require("playwright");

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
await new Promise((ok) => server.listen(0, "127.0.0.1", ok));
const url = `http://127.0.0.1:${server.address().port}/`;

const launch = () => chromium.launch({ args: ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"] });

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
    document.getElementById("b-start").click();
  }, { c });
  const t0 = Date.now();
  const timeoutMs = (c.timeoutS ?? c.seconds * 60 + 120) * 1000;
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
    if (Date.now() - lastLog > 120000) {
      console.error(`  ${c.name}: ${((Date.now() - t0) / 1000).toFixed(0)} s, ${where}${errs}`);
      lastLog = Date.now();
    }
    await new Promise((ok) => setTimeout(ok, 1000));
  }
  if (errors.length) throw new Error(`${c.name}: ${errors.join("; ")}`);
  return {
    name: c.name,
    gate: c.gate,
    note: c.note,
    seconds: c.seconds,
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

const results = [];
// The slowest cases (the longest timeouts) first, so they overlap the rest.
const queue = [...cases].sort((a, b) => (b.timeoutS ?? 0) - (a.timeoutS ?? 0));
await Promise.all(
  Array.from({ length: Math.max(1, jobs) }, async () => {
    for (let c; (c = queue.shift()); ) {
      let r;
      try {
        r = await runCase(c);
        console.error(`${r.name}: ATE ${fmt(r.ate)} m, resets ${r.resets}, scale ${fmt(r.scale, 3)} (${r.wallS.toFixed(0)} s)`);
      } catch (e) {
        // A case that errors or times out fails (gated or not) but the
        // others still run and report.
        r = { name: c.name, gate: true, error: String(e.message ?? e).split("\n")[0], ate: null, resets: null, scale: null, finalError: null };
        console.error(`${c.name}: ${r.error}`);
      }
      results.push(r);
    }
  }),
);
server.close();
results.sort((a, b) => cases.findIndex((c) => c.name === a.name) - cases.findIndex((c) => c.name === b.name));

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
const md = [
  "## Simulator benchmark",
  "",
  `${results.length} runs of ${cases[0]?.seconds ?? "?"} s each (4-DoF ATE over the run; scale = estimated / true path length; drift = final error / distance travelled).`,
  "",
  "| case | ATE (m) | baseline | resets | scale | final error (m) | drift | verdict |",
  "|---|---:|---:|---:|---:|---:|---:|---|",
  ...rows.map(({ r, v, b }) =>
    `| ${r.name}${r.gate ? "" : " (not gated)"} | ${fmt(r.ate)} | ${b ? fmt(b.ate) : "–"} | ${r.resets ?? "–"} | ${fmt(r.scale)} | ${fmt(r.finalError)} | ${r.driftPct == null ? "–" : `${r.driftPct.toFixed(1)} %`} | ${v.ok ? "✅" : "❌"} ${v.why} |`,
  ),
  "",
  ...(skipped.length ? [`Skipped on CI (too slow on a hosted runner; run them locally): ${skipped.join(", ")}.`, ""] : []),
].join("\n");
console.log(md);
if (markdownFile) await appendFile(markdownFile, md + "\n");
if (outFile) await writeFile(outFile, JSON.stringify(Object.fromEntries(results.map((r) => [r.name, r])), null, 2) + "\n");
const failed = rows.filter(({ v }) => !v.ok);
if (failed.length) {
  console.error(`regressed: ${failed.map(({ r }) => r.name).join(", ")}`);
  process.exit(1);
}
