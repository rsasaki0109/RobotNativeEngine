// Read the same scene and poses as worker.js using the local no-modules build.
const { readFileSync } = require('node:fs');
const { join } = require('node:path');
const { runInThisContext } = require('node:vm');
const { createHash } = require('node:crypto');

const pkg = join(__dirname, '../pkg/rne_robot_sim');
const api = runInThisContext(readFileSync(pkg + '.js', 'utf8') + '\nwasm_bindgen');
api.initSync({ module: readFileSync(pkg + '_bg.wasm') });

if (process.argv.includes('--smoke')) {
  for (const scenario of ['drive', 'ready', 'fetch']) {
    const sim = new api.RobotSim('{}');
    if (scenario === 'drive') sim.drive(0.3, 0.1);
    if (scenario === 'ready') sim.armPreset('ready');
    if (scenario === 'fetch') sim.fetch('red cube', 7.6, 5.42);
    const hash = createHash('sha256');
    for (let i = 0; i < (scenario === 'fetch' ? 1000 : 50); ++i) {
      sim.step(20);
      hash.update(sim.poses());
      hash.update(sim.status());
    }
    console.log(scenario, hash.digest('hex'), JSON.parse(sim.status()).job);
    sim.free();
  }
} else {
  const sim = new api.RobotSim('{}');
  console.log(JSON.stringify({
    bodies: JSON.parse(sim.scene()), layout: JSON.parse(sim.layout()), poses: [...sim.poses()],
  }));
  sim.free();
}
