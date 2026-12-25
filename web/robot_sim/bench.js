// The evaluations of navigation, of pick and place, and of household things: fixed sets of tasks, each from a fresh start
// with an empty map, scored by the truth in the same way for your own program (bridge.js) and
// the built-in one. The page's worker and bench/run.mjs both run it from here. No DOM.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./bridge.js'));
  else root.RobotSimBench = factory(root.RobotSimBridge);
})(typeof self !== 'undefined' ? self : this, function (bridge) {
  'use strict';

  /** Closer to the goal than this, by the truth, is there. */
  const GOAL_M = 0.25;
  /** A cube set down closer than this to the place asked for, by the truth, is there. */
  const PLACE_M = 0.15;
  /** Things tidied up lie closer than this to the middle of the place asked for, on the floor. */
  const AREA_M = 0.4;
  const FLOOR_M = 0.2;
  /** The cube's centre may be this far off its height at rest: more, and it lies on something else. */
  const REST_M = 0.02;
  const HALF_CUBE_M = 0.025;
  /** A cube held this far above where it lay is picked up. */
  const LIFT_M = 0.05;
  /** What a program says is done must still be so after this many scans. */
  const SETTLE_SCANS = 10;
  const CELL_M2 = 0.05 * 0.05;
  /** The robot stands still for so many scans before it gets the task. */
  const WARM_UP_SCANS = 10;

  // World x, y (and yaw); limitS is simulated time; in is the place ('apartment');
  // people is how many walk around (0).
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
    { name: 'office-room', in: 'office', start: [1.0, 5.0, 0.0], goal: [8.0, 2.4], limitS: 90 },
    { name: 'office-next-room', in: 'office', start: [1.7, 2.4, 0.0], goal: [5.2, 2.4], limitS: 60 },
    { name: 'office-cubicle', in: 'office', start: [12.25, 3.4, 1.57], goal: [1.3, 7.2], limitS: 120 },
    { name: 'office-store', in: 'office', start: [1.0, 5.0, 0.0], goal: [9.1, 6.4], limitS: 120 },
    { name: 'office-explore', in: 'office', start: [1.0, 5.0, 0.0], goal: null, limitS: 300, mapped: 90 },
    { name: 'office-people-room', in: 'office', start: [1.0, 5.0, 0.0], goal: [8.0, 2.4], limitS: 120, people: 3 },
    { name: 'office-people-cubicle', in: 'office', start: [12.25, 3.4, 1.57], goal: [1.3, 7.2], limitS: 150, people: 3 },
    { name: 'office-people-store', in: 'office', start: [1.0, 5.0, 0.0], goal: [9.1, 6.4], limitS: 150, people: 3 },
    // Pick and place: pick is the cube; place is where to, on a surface of that height (else it is kept in the hand).
    { name: 'pick-near', start: [1.4, 1.2, 0.3], pick: 'red cube', limitS: 60 },
    { name: 'pick-floor', start: [8.0, 2.8, 0.0], pick: 'yellow cube', limitS: 60 },
    { name: 'pick-high', start: [6.0, 6.4, -1.57], pick: 'green cube', limitS: 240 },
    { name: 'to-floor', start: [1.4, 1.2, 0.3], pick: 'red cube', place: [3.0, 1.5], height: 0, limitS: 90 },
    { name: 'to-low-table', start: [8.0, 2.8, 0.0], pick: 'yellow cube', place: [2.25, 3.3], height: 0.42, limitS: 150 },
    { name: 'to-high-table', start: [1.4, 1.2, 0.3], pick: 'blue cube', place: [7.1, 5.65], height: 0.74, limitS: 180 },
    { name: 'from-far', start: [1.4, 1.2, 0.3], pick: 'green cube', place: [2.3, 3.3], height: 0.42, limitS: 300 },
    { name: 'people-to-floor', start: [1.4, 1.2, 0.3], pick: 'red cube', place: [8.0, 2.5], height: 0, limitS: 180, people: 3 },
    { name: 'office-pick-floor', in: 'office', start: [4.6, 3.4, -1.57], pick: 'yellow cube', limitS: 90 },
    { name: 'office-pick-low', in: 'office', start: [12.05, 6.3, 1.57], pick: 'red cube', limitS: 90 },
    { name: 'office-to-room', in: 'office', start: [12.05, 6.3, 1.57], pick: 'red cube', place: [12.25, 3.4], height: 0, limitS: 180 },
    { name: 'office-to-desk', in: 'office', start: [4.6, 3.4, -1.57], pick: 'yellow cube', place: [1.6, 0.68], height: 0.74, limitS: 240 },
    // Household things, of other sizes and in other places from seed to seed: pick is one to take off
    // where it stands; tidy are those (null: all) to bring to around a place on the floor.
    ...[['can', 'near'], ['paper cup', 'near'], ['sponge', 'near'], ['ball', 'near'], ['banana', 'bedroom'], ['snack box', 'bedroom'],
      ['bottle', 'near'], ['cup', 'near']].map(([pick, from]) => (
      { name: `take-${pick.replace(' ', '-')}`, things: 'household', start: from === 'near' ? [1.4, 1.2, 0.3] : [8.0, 2.8, 0.0], pick, limitS: 300 })),
    { name: 'tidy-five', things: 'household', start: [1.4, 1.2, 0.3], tidy: ['can', 'paper cup', 'sponge', 'ball', 'banana'], place: [3.3, 1.0], limitS: 600 },
    { name: 'tidy-all', things: 'household', start: [1.4, 1.2, 0.3], tidy: null, place: [3.3, 1.0], limitS: 1200 },
    { name: 'office-tidy', in: 'office', things: 'household', start: [4.6, 3.4, -1.57], tidy: null, place: [12.3, 6.9], limitS: 900 },
  ];

  const isPickPlace = (task) => !!task.pick;
  const isTidy = (task) => task.tidy !== undefined;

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

  /** Like drive(), for a task with a cube to pick. */
  async function pickPlace({ sim, task, seed, link, tick }) {
    if (link) sim.useOwn(true, link.tasks);
    const scan = async () => {
      sim.step(sim.stepsToFrame());
      if (link) sim.ownReply(JSON.stringify(await link.step(sim.ownFrame(), sim.timeS())));
      return !tick || (await tick(sim)) !== false;
    };
    const body = JSON.parse(sim.scene()).findIndex((b) => b.name === task.pick);
    const cube = () => [...sim.poses().slice(7 * body, 7 * body + 3)];
    let outcome = 'working';
    let reason = '';
    let from = JSON.parse(sim.status());
    let end = from;  // when it was over
    let lay = cube();
    try {
      for (let i = 0; i < WARM_UP_SCANS; i++) if (!(await scan())) return null;
      from = JSON.parse(sim.status());
      lay = cube();
      if (task.place) sim.fetch(task.pick, task.place[0], task.place[1]);
      else sim.pick(task.pick);
      while (outcome === 'working') {
        if (!(await scan())) return null;
        end = JSON.parse(sim.status());
        const { stage } = end.job;
        if (stage === 'done') outcome = 'done';
        else if (stage.failed) [outcome, reason] = ['failed', stage.failed.reason];
        else if (end.time_s - from.time_s >= task.limitS) outcome = 'timeout';
      }
      if (outcome === 'done') for (let i = 0; i < SETTLE_SCANS; i++) if (!(await scan())) return null;
    } catch (e) {
      if (!link) throw e;
      sim.stop();
      end = JSON.parse(sim.status());
      outcome = 'error';
      reason = String(e.message || e);
    }
    const now = JSON.parse(sim.status());
    const at = cube();
    const held = now.holding === task.pick;
    const off = task.place ? Math.hypot(at[0] - task.place[0], at[1] - task.place[1]) : null;
    const there = task.place
      ? !held && off <= PLACE_M && Math.abs(at[2] - task.height - HALF_CUBE_M) <= REST_M
      : held && at[2] - lay[2] >= LIFT_M;
    const touched = now.person_bumps - from.person_bumps;
    const { crushed } = now;
    return {
      task: task.name, seed, navigation: link ? 'own' : 'rne', success: outcome === 'done' && there && touched === 0 && !crushed.length,
      outcome, reason, time_s: end.time_s - from.time_s, distance_m: end.distance_m - from.distance_m,
      bumps: now.bumps - from.bumps, person_bumps: touched, error_m: off, mapped_m2: null, held, cube: at, crushed,
    };
  }

  /** Like drive(), for a task to tidy things up. */
  async function tidyUp({ sim, task, seed, link, tick }) {
    if (link) sim.useOwn(true, link.tasks);
    const scan = async () => {
      sim.step(sim.stepsToFrame());
      if (link) sim.ownReply(JSON.stringify(await link.step(sim.ownFrame(), sim.timeS())));
      return !tick || (await tick(sim)) !== false;
    };
    const bodies = JSON.parse(sim.scene());
    const names = task.tidy || JSON.parse(sim.status()).objects.map((o) => o.name);
    let outcome = 'working';
    let reason = '';
    let from = JSON.parse(sim.status());
    let end = from;
    try {
      for (let i = 0; i < WARM_UP_SCANS; i++) if (!(await scan())) return null;
      from = JSON.parse(sim.status());
      sim.tidy(task.place[0], task.place[1], names);
      while (outcome === 'working') {
        if (!(await scan())) return null;
        end = JSON.parse(sim.status());
        const { stage } = end.job;
        if (stage === 'done') outcome = 'done';
        else if (stage.failed) [outcome, reason] = ['failed', stage.failed.reason];
        else if (end.time_s - from.time_s >= task.limitS) outcome = 'timeout';
      }
      for (let i = 0; i < SETTLE_SCANS; i++) if (!(await scan())) return null;
    } catch (e) {
      if (!link) throw e;
      sim.stop();
      end = JSON.parse(sim.status());
      outcome = 'error';
      reason = String(e.message || e);
    }
    const now = JSON.parse(sim.status());
    const poses = sim.poses();
    const there = names.filter((name) => {
      const at = 7 * bodies.findIndex((b) => b.name === name);
      return now.holding !== name && !now.crushed.includes(name) && poses[at + 2] < FLOOR_M
        && Math.hypot(poses[at] - task.place[0], poses[at + 1] - task.place[1]) <= AREA_M;
    });
    const touched = now.person_bumps - from.person_bumps;
    return {
      task: task.name, seed, navigation: link ? 'own' : 'rne', success: outcome === 'done' && there.length === names.length && touched === 0,
      outcome, reason, time_s: end.time_s - from.time_s, distance_m: end.distance_m - from.distance_m,
      bumps: now.bumps - from.bumps, person_bumps: touched, error_m: null, mapped_m2: null,
      tidied: there.length, of: names.length, left: names.filter((n) => !there.includes(n)), crushed: now.crushed,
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

  /** The kinds of evaluation, and the kinds of task a program must take for each. */
  const KINDS = { navigation: ['goto', 'explore'], 'pick-place': ['pick', 'fetch'], household: ['pick', 'tidy'] };
  const kindOf = (task) => (task.things === 'household' ? 'household' : isPickPlace(task) ? 'pick-place' : 'navigation');
  /** The tasks of `kind` in 'apartment' or 'office', or in both. */
  const tasksIn = (place, kind = 'navigation') => TASKS.filter((x) => kindOf(x) === kind && (!place || (x.in || 'apartment') === place));

  /**
   * One run of plan(): makes its simulation, connects to `url` when it is for your navigation, and
   * drives. `onSim(sim)` gets the simulation before it moves. Rejects when it cannot connect.
   */
  async function run({ RobotSim, WebSocketImpl, url, item, onSim, onLink, tick }) {
    const sim = new RobotSim(JSON.stringify({ seed: item.seed, start: item.task.start, people: item.task.people || 0, place: item.task.in || 'apartment', things: item.task.things || 'cubes' }));
    let link = null;
    try {
      if (onSim) onSim(sim);
      if (item.own) {
        link = new bridge.BridgeNavigation(url, WebSocketImpl);
        if (onLink) onLink(link);
        await link.start(JSON.parse(sim.ownInfo()));
        const needs = KINDS[kindOf(item.task)];
        if (!needs.every((x) => link.tasks.includes(x))) {
          throw new Error(`${link.client.name} does not take the tasks this evaluation is made of: ${needs.join(', ')}`);
        }
      }
      const result = await (isPickPlace(item.task) ? pickPlace : isTidy(item.task) ? tidyUp : drive)({ sim, task: item.task, seed: item.seed, link, tick });
      return result && { ...result, name: link ? link.client.name : 'RNE' };
    } finally {
      if (onLink) onLink(null);
      if (link) link.close();
      sim.free();
    }
  }

  const mean = (rows, key) => (rows.length ? rows.reduce((n, r) => n + r[key], 0) / rows.length : null);

  /**
   * What `results` come to for one side ('own' or 'rne'), over all runs or one task's. Time,
   * distance and how far off a cube was put are means over the successful runs; bumps are of all.
   */
  function summarize(results, navigation, task = null) {
    const runs = results.filter((r) => r.navigation === navigation && (task === null || r.task === task));
    const good = runs.filter((r) => r.success);
    return {
      runs: runs.length, successes: good.length, time_s: mean(good, 'time_s'), distance_m: mean(good, 'distance_m'),
      bumps: runs.reduce((n, r) => n + r.bumps, 0), person_bumps: runs.reduce((n, r) => n + r.person_bumps, 0),
      off_m: mean(good.filter((r) => r.held !== undefined && r.error_m !== null), 'error_m'),
      tidied: runs.reduce((n, r) => n + (r.tidied || 0), 0), of: runs.reduce((n, r) => n + (r.of || 0), 0),
      crushed: runs.reduce((n, r) => n + (r.crushed ? r.crushed.length : 0), 0),
    };
  }

  /** The results as Markdown tables. */
  function markdown(results) {
    const navs = ['own', 'rne'].filter((n) => results.some((r) => r.navigation === n));
    const names = navs.map((n) => results.find((r) => r.navigation === n).name);
    const f = (v, unit) => (v === null ? '–' : `${v.toFixed(1)} ${unit}`);
    const arm = results.some((r) => r.held !== undefined && r.error_m !== null);
    const things = results.some((r) => r.of);
    const off = (s) => (arm ? ` · ${f(s.off_m === null ? null : 100 * s.off_m, 'cm')}` : '');
    const tidied = (s) => (things ? ` · ${s.of ? `${s.tidied}/${s.of}` : '–'} · ${s.crushed}` : '');
    const cell = (s) => (s.runs ? `${s.successes}/${s.runs} · ${f(s.time_s, 's')} · ${f(s.distance_m, 'm')}${off(s)}${tidied(s)} · ${s.bumps}` : '–');
    const row = (label, task) => `| ${label} | ${navs.map((n) => cell(summarize(results, n, task))).join(' | ')} |`;
    const tasks = [...new Set(results.map((r) => r.task))];
    const lines = [`| Successes · time · distance${arm ? ' · off the place' : ''}${things ? ' · things tidied · crushed' : ''} · bumps | ${names.join(' | ')} |`, `| --- |${' --- |'.repeat(navs.length)}`,
      ...tasks.map((x) => row(x, x)), row('**All**', null)];
    const bad = results.filter((r) => !r.success);
    if (bad.length) lines.push('', 'Not successful:', '');
    for (const r of bad) {
      const where = r.error_m !== null ? `, ${r.error_m.toFixed(2)} m from the ${r.held === undefined ? 'goal' : 'place'}` : r.mapped_m2 !== null ? `, ${r.mapped_m2.toFixed(0)} m² mapped` : r.of ? `, ${r.tidied} of ${r.of} tidied` : '';
      lines.push(`- ${r.name}, ${r.task}, seed ${r.seed}: ${r.outcome} after ${r.time_s.toFixed(1)} s${where}${r.person_bumps ? ', touched a person' : ''}${r.crushed && r.crushed.length ? `, crushed the ${r.crushed.join(', ')}` : ''}${r.reason ? ` (${r.reason.replace(/\s+/g, ' ')})` : ''}`);
    }
    return `${lines.join('\n')}\n`;
  }

  return { GOAL_M, PLACE_M, AREA_M, TASKS, KINDS, tasksIn, kindOf, plan, run, summarize, markdown };
});
