// Owns the simulator's VIO session: visloc-rs's single-threaded wasm build
// (./pkg, from build.sh), fed one synthetic frame at a time.
//
// In:  start { rig, watchdog }, step { imu: Float64Array, t, gray:
//      Uint8Array, landmarks: bool }, watchdog { ... }. start's
//      estimateOffset turns on the online time offset estimate.
// Out: ready, started, result { ...update, ms, landmarks?, offset? }, error { message }.

let wasm = null;
let vio = null;
let session = 0;
let offset = false;

const text = (v) => (v instanceof Error ? `${v.name}: ${v.message}` : String(v)).slice(0, 2000);

self.onmessage = async (e) => {
  const m = e.data;
  try {
    if (m.type === "start") {
      if (!wasm) {
        wasm = await import("./pkg/visloc_wasm.js");
        await wasm.default();
      }
      vio?.free();
      vio = new wasm.Vio(m.rig, undefined);
      session = m.session;
      vio.setWatchdog(m.watchdog);
      if (m.estimateOffset) vio.setEstimateTimeOffset(true);
      offset = !!m.estimateOffset;
      postMessage({ type: "started", id: m.id });
    } else if (m.type === "watchdog") {
      vio?.setWatchdog(m.watchdog);
    } else if (m.type === "step") {
      if (!vio) throw new Error("no session");
      if (m.session !== session) {
        postMessage({ type: "result", stale: true, id: m.id });
        return;
      }
      vio.pushImu(m.imu);
      if (!vio.ready(m.t)) {
        postMessage({ type: "result", skipped: true, id: m.id });
        return;
      }
      const t0 = performance.now();
      const u = vio.process(m.t, m.gray);
      const ms = performance.now() - t0;
      const out = {};
      for (const k of Object.keys(u)) out[k] = u[k];
      out.ms = ms;
      if (m.landmarks) out.landmarks = vio.landmarks();
      if (offset) out.offset = vio.timeOffset();
      postMessage({ type: "result", ...out, id: m.id });
    }
  } catch (err) {
    postMessage({ type: "error", message: text(err), id: m.id });
  }
};

postMessage({ type: "ready" });
