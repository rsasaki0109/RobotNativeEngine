// lidar_slam's graph_based_slam backend (pipeline.js Backend: submaps, loop closure, pose-graph
// optimization) in a Web Worker of its own, so a slow loop search does not stop the simulation.
// The odometry worker sends its outputs over a MessagePort, in order; this worker adds them one by
// one, acknowledges each batch, and tells the page which submap each output went to, the new
// submaps, the map points to draw (thinned per submap) and, after an optimization, the graph.
//
// In (page):  start { run, port }
// In (port):  outputs { run, outputs: [{ index, t, pose, points }] }, end { run }
// Out (port): ack { run, processed }
// Out (page): ready, backend { run, results: [{ index, submap, newSubmap, graph }] (Backend.add's,
//             in order), map: [{ index, submap, points }], optimized, ms, processed },
//             backend-done { run }, error { message }
/* global importScripts, createBackendModule, LidarSimPipeline */
'use strict';
importScripts('pkg/slam_backend.js', 'pipeline.js');

const locateFile = (path) => `pkg/${path}`;
let modules = null;
function loadModules() {
  if (!modules) {
    modules = Promise.all([
      createBackendModule({ locateFile, print: () => {}, printErr: (m) => console.debug(m) }),
      fetch('pkg/backend_params.json').then((r) => r.json()),
    ]).then(([backend, backendParams]) => ({ backend, backendParams }));
  }
  return modules;
}

const text = (v) => (v instanceof Error ? v.message : String(v)).slice(0, 2000);
let current = null;

self.onmessage = (e) => {
  if (e.data.type === 'start') start(e.data).catch((err) => self.postMessage({ type: 'error', message: text(err) }));
};

async function start(m) {
  const mods = await loadModules();
  if (current) current.backend.free();
  const backendParams = Object.assign({}, mods.backendParams, LidarSimPipeline.SIM_BACKEND_PARAMS, m.backendParams || {});
  const state = {
    run: m.run,
    backend: new LidarSimPipeline.Backend({ backend: mods.backend, backendParams }),
    thinner: new LidarSimPipeline.MapThinner(),
    processed: 0,
  };
  current = state;
  m.port.onmessage = (ev) => {
    const msg = ev.data;
    if (current !== state || msg.run !== state.run) return;
    try {
      if (msg.type === 'end') {
        self.postMessage({ type: 'backend-done', run: state.run });
        return;
      }
      const results = [];
      const map = [];
      let graph = null;
      let ms = 0;
      for (const out of msg.outputs) {
        const r = state.backend.add(out);
        ms += r.ms;
        graph = r.graph || graph;
        results.push({ index: out.index, submap: r.submap, newSubmap: r.newSubmap, graph: r.graph });
        map.push({ index: out.index, submap: r.submap, points: state.thinner.thin(out.points, r.submap) });
        state.processed += 1;
      }
      self.postMessage({ type: 'backend', run: state.run, results, map, optimized: !!graph, ms, processed: state.processed },
        map.map((x) => x.points.buffer));
      m.port.postMessage({ type: 'ack', run: state.run, processed: state.processed });
    } catch (err) {
      self.postMessage({ type: 'error', message: text(err) });
    }
  };
}

loadModules().then(() => self.postMessage({ type: 'ready' }),
  (err) => self.postMessage({ type: 'error', message: text(err) }));
