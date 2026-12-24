// The navigation evaluation: a fixed set of drives through the apartment, each from a fresh start
// with an empty map, scored by the truth in the same way for your own navigation (bridge.js) and
// the built-in one. The page's worker and bench/run.mjs both run it from here. No DOM.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./bridge.js'));
  else root.RobotSimBench = factory(root.RobotSimBridge);
})(typeof self !== 'undefined' ? self : this, function (bridge) {
  'use strict';

  /** Closer to the goal than this, by the truth, is there. */
  const GOAL_M = 0.25;
  const CELL_M2 = 0.05 * 0.05;
  /** The robot stands still for so many scans before it gets the task. */
  const WARM_UP_SCANS = 10;

  // World x, y (and yaw); limitS is simulated time; people is how many walk around (0).
  // mapped is an exploration's free floor to have seen, in m²: the built-in one sees about 60 and 100.
  const TASKS = [
    { name: 'living-room', start: [1.4, 1.2, 0.3], goal: [3.4, 5.6], limitS: 60 },
    { name: 'behind', start: [3.6, 2.0, 0.0], goal: [0.8, 1.6], limitS: 60 },
    { name: 'bedroom', start: [1.4, 1.2, 0.3], goal: [8.0, 2.5], limitS: 60 },
    { name: 'kitchen', start: [1.4, 1.2, 0.3], goal: [8.9, 6.5], limitS: 90 },
    { name: 'around-table', start: [6.0, 6.4, -1.57], goal: [8.9, 4.7], limitS: 60 },
    { name: 'kitchen-to-bedroom', start: [6.0, 6.4, 3.14], goal: [5.8, 1.3], limitS: 90 },
    { name: 'bedroom-to-shelf', start: [8.0, 2.8, 0.0], goal: [2.4, 7.2], limitS: 90 },
    { name: 'explore', start: [1.4, 1.2, 0.3], goal: null, limitS: 180, mapped: 55 },
    { name: 'people-bedroom', start: [1.4, 1.2, 0.3], goal: [8.0, 2.5], limitS: 90, people: 3 },
    { name: 'people-kitchen', start: [1.4, 1.2, 0.3], goal: [8.9, 6.5], limitS: 120, people: 3 },
    { name: 'people-kitchen-to-bedroom', start: [6.0, 6.4, 3.14], goal: [5.8, 1.3], limitS: 120, people: 3 },
    { name: 'people-bedroom-to-shelf', start: [8.0, 2.8, 0.0], goal: [2.4, 7.2], limitS: 120, people: 3 },
    { name: 'office-room', place: 'office', start: [1.0, 5.0, 0.0], goal: [8.0, 2.4], limitS: 90 },
    { name: 'office-next-room', place: 'office', start: [1.7, 2.4, 0.0], goal: [5.2, 2.4], limitS: 60 },
    { name: 'office-cubicle', place: 'office', start: [12.25, 3.4, 1.57], goal: [1.3, 7.2], limitS: 120 },
    { name: 'office-store', place: 'office', start: [1.0, 5.0, 0.0], goal: [9.1, 6.4], limitS: 120 },
    { name: 'office-explore', place: 'office', start: [1.0, 5.0, 0.0], goal: null, limitS: 300, mapped: 90 },
    { name: 'office-people-room', place: 'office', start: [1.0, 5.0, 0.0], goal: [8.0, 2.4], limitS: 120, people: 3 },
    { name: 'office-people-cubicle', place: 'office', start: [12.25, 3.4, 1.57], goal: [1.3, 7.2], limitS: 150, people: 3 },
    { name: 'office-people-store', place: 'office', start: [1.0, 5.0, 0.0], goal: [9.1, 6.4], limitS: 150, people: 3 },
  ];

  /**
   * One drive on a new simulation of `task`: `link` is a started BridgeNavigation for `sim`, or
   * null for the built-in navigation. `tick(sim)` runs after every scan and stops the run when it
   * resolves to false (the result is then null). A navigation that fails ends its drive only.
   */
  async function drive({ sim, task, seed, link, tick }) {
    if (link) sim.useOwn(true);
    const scan = async () => {
      sim.step(sim.stepsToFrame());
      if (link) sim.ownReply(JSON.stringify(await link.step(sim.ownFrame(), sim.timeS())));
      return !tick || (await tick(sim)) !== false;
    };
    let trial = null;
    let reason = '';
    try {
      for (let i = 0; i < WARM_UP_SCANS; i++) if (!(await scan())) return null;
      if (task.goal) sim.goTo(task.goal[0], task.goal[1]);
      else sim.explore();
      do {
        if (!(await scan())) return null;
        const status = JSON.parse(sim.status());
        trial = status.trial;
        if (trial.outcome === 'failed') reason = status.nav.failed ? status.nav.failed.reason : '';
      } while (trial.outcome === 'driving' && trial.time_s < task.limitS);
      if (trial.outcome === 'driving') trial.outcome = 'timeout';
    } catch (e) {
      if (!link) throw e;
      sim.stop();
      trial = { ...(trial || JSON.parse(sim.status()).trial || { time_s: 0, distance_m: 0, bumps: 0, person_bumps: 0, error_m: null }), outcome: 'error' };
      reason = String(e.message || e);
    }
    let mapped = null;
    if (!task.goal) {
      let cells = 0;
      for (const c of sim.map()) if (c === 1 || c === 4) cells++;
      mapped = cells * CELL_M2;
    }
    const there = task.goal ? trial.error_m <= GOAL_M : mapped >= task.mapped;
    return {
      task: task.name, seed, navigation: link ? 'own' : 'rne', success: trial.outcome === 'done' && there && trial.person_bumps === 0,
      outcome: trial.outcome, reason, time_s: trial.time_s, distance_m: trial.distance_m, bumps: trial.bumps, person_bumps: trial.person_bumps,
      error_m: trial.error_m ?? null, mapped_m2: mapped,
    };
  }

  /** The runs of an evaluation in order: { task, seed, own } each. */
  function plan({ seeds, own, rne = true, tasks = TASKS }) {
    const out = [];
    for (const seed of seeds) {
      for (const task of tasks) {
        if (own) out.push({ task, seed, own: true });
        if (rne) out.push({ task, seed, own: false });
      }
    }
    return out;
  }

  /** The tasks in 'apartment' or 'office'. */
  const tasksIn = (place) => TASKS.filter((x) => (x.place || 'apartment') === place);

  /**
   * One run of plan(): makes its simulation, connects to `url` when it is for your navigation, and
   * drives. `onSim(sim)` gets the simulation before it moves. Rejects when it cannot connect.
   */
  async function run({ RobotSim, WebSocketImpl, url, item, onSim, onLink, tick }) {
    const sim = new RobotSim(JSON.stringify({ seed: item.seed, start: item.task.start, people: item.task.people || 0, place: item.task.place || 'apartment' }));
    let link = null;
    try {
      if (onSim) onSim(sim);
      if (item.own) {
        link = new bridge.BridgeNavigation(url, WebSocketImpl);
        if (onLink) onLink(link);
        await link.start(JSON.parse(sim.ownInfo()));
        if (!['goto', 'explore'].every((x) => link.tasks.includes(x))) {
          throw new Error(`${link.client.name} does not take goals and exploration, which the evaluation is made of`);
        }
      }
      const result = await drive({ sim, task: item.task, seed: item.seed, link, tick });
      return result && { ...result, name: link ? link.client.name : 'RNE' };
    } finally {
      if (onLink) onLink(null);
      if (link) link.close();
      sim.free();
    }
  }

  const mean = (rows, key) => (rows.length ? rows.reduce((n, r) => n + r[key], 0) / rows.length : null);

  /**
   * What `results` come to for one navigation ('own' or 'rne'), over all runs or one task's. Time
   * and distance are means over the successful runs; bumps are of all.
   */
  function summarize(results, navigation, task = null) {
    const runs = results.filter((r) => r.navigation === navigation && (task === null || r.task === task));
    const good = runs.filter((r) => r.success);
    return {
      runs: runs.length, successes: good.length, time_s: mean(good, 'time_s'), distance_m: mean(good, 'distance_m'),
      bumps: runs.reduce((n, r) => n + r.bumps, 0), person_bumps: runs.reduce((n, r) => n + r.person_bumps, 0),
    };
  }

  /** The results as Markdown tables. */
  function markdown(results) {
    const navs = ['own', 'rne'].filter((n) => results.some((r) => r.navigation === n));
    const names = navs.map((n) => results.find((r) => r.navigation === n).name);
    const f = (v, unit) => (v === null ? '–' : `${v.toFixed(1)} ${unit}`);
    const cell = (s) => (s.runs ? `${s.successes}/${s.runs} · ${f(s.time_s, 's')} · ${f(s.distance_m, 'm')} · ${s.bumps}` : '–');
    const row = (label, task) => `| ${label} | ${navs.map((n) => cell(summarize(results, n, task))).join(' | ')} |`;
    const tasks = [...new Set(results.map((r) => r.task))];
    const lines = [`| Successes · time · distance · bumps | ${names.join(' | ')} |`, `| --- |${' --- |'.repeat(navs.length)}`,
      ...tasks.map((x) => row(x, x)), row('**All**', null)];
    const bad = results.filter((r) => !r.success);
    if (bad.length) lines.push('', 'Not successful:', '');
    for (const r of bad) {
      const where = r.error_m !== null ? `, ${r.error_m.toFixed(2)} m from the goal` : r.mapped_m2 !== null ? `, ${r.mapped_m2.toFixed(0)} m² mapped` : '';
      lines.push(`- ${r.name}, ${r.task}, seed ${r.seed}: ${r.outcome} after ${r.time_s.toFixed(1)} s${where}${r.person_bumps ? ', touched a person' : ''}${r.reason ? ` (${r.reason.replace(/\s+/g, ' ')})` : ''}`);
    }
    return `${lines.join('\n')}\n`;
  }

  return { GOAL_M, TASKS, tasksIn, plan, run, summarize, markdown };
});
