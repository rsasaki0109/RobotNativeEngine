// Owns the simulator's VIO session: visloc-rs's single-threaded wasm build
// (./pkg, from build.sh), or your own estimator over a WebSocket (bridge.js),
// fed one synthetic frame at a time.
//
// In:  start { rig, overrides (Basalt "config.*" keys, or undefined), watchdog, estimatorUrl (null: visloc-rs) }, step { imu: Float64Array, t, gray:
//      Uint8Array, landmarks: bool }, watchdog { ... }.
// Out: ready, started { estimator: its name, or null }, result { ...update, ms, landmarks? }, error { message }.

import { BridgeVio } from "./bridge.js";

let wasm = null;
let vio = null;
let own = null; // the BridgeVio of the run
let session = 0;

const text = (v) => (v instanceof Error ? `${v.name}: ${v.message}` : String(v)).slice(0, 2000);

self.onmessage = async (e) => {
  const m = e.data;
  try {
    if (m.type === "start") {
      own?.close();
      own = null;
      session = m.session;
      if (m.estimatorUrl != null) {
        const mine = new BridgeVio(m.estimatorUrl, m.rig);
        own = mine;
        let name = null;
        try {
          name = await mine.start();
        } catch (err) {
          mine.close();
          if (own === mine) throw err; // else a newer start replaced it
        }
        postMessage({ type: "started", estimator: name, id: m.id });
        return;
      }
      if (!wasm) {
        wasm = await import("./pkg/visloc_wasm.js");
        await wasm.default();
      }
      vio?.free();
      vio = new wasm.Vio(m.rig, m.overrides);
      vio.setWatchdog(m.watchdog);
      postMessage({ type: "started", estimator: null, id: m.id });
    } else if (m.type === "watchdog") {
      vio?.setWatchdog(m.watchdog);
    } else if (m.type === "step") {
      if (m.session !== session) {
        postMessage({ type: "result", stale: true, id: m.id });
        return;
      }
      if (own) {
        postMessage({ type: "result", ...(await own.step(m)), id: m.id });
        return;
      }
      if (!vio) throw new Error("no session");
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
      postMessage({ type: "result", ...out, id: m.id });
    }
  } catch (err) {
    postMessage({ type: "error", message: text(err), id: m.id });
  }
};

postMessage({ type: "ready" });
