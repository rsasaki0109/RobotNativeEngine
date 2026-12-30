// The evaluation of a gait or a navigation: fixed tasks, scored by the truth in the same way for your own program
// (bridge.js) and the built-in one. The page's worker and bench/run.mjs both run it from here. No DOM.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./bridge.js'));
  else root.LeggedSimBench = factory(root.LeggedSimBridge);
})(typeof self !== 'undefined' ? self : this, function (bridge) {
  'use strict';

  /** Physics steps between two looks at the built-in gait's robot. */
  const LOOK_STEPS = 5;
  const FULL_FRICTION = 0.8;
  /** It stands this long before it gets the task. */
  const WARM_UP_S = 1;
  /** A run over a course may take this many times what the speed asked for would need. */
  const SLACK = 1.5;
  const COURSE_M = 15;
  /** Following commands: how far off the speeds may be, root mean square. */
  const FOLLOW = { speed: 0.15, turn: 0.3 };
  /** Pushes of PUSH_STEP, 2 PUSH_STEP... N·s from alternate sides, each PUSH_EVERY_S after the last. */
  const PUSH_STEP = 5;
  const PUSH_MOST = 40;
  const PUSH_EVERY_S = 3;
  const PUSH_LATER_S = 0.36;
  /** Withstanding pushes up to this counts as a success. */
  const PUSH_ENOUGH = 15;

  /** Getting up: it lies this long after a throw, has so long to stand, and then stands this long, in seconds. */
  const GET_UP = { liesS: 1.5, mostS: 45, standsS: 2 };

  // course, level (cm, or degrees), speed in m/s: walks from the start to the finish. moves: follows
  // [seconds, forward, left, turn] in turn. push: is pushed ever harder until it falls.
  // throws: is thrown down so often, `at` metres along the course, and gets up by itself.
  const TASKS = [
    { name: 'commands', moves: [
      [4, 0.3, 0, 0], [4, 0.9, 0, 0], [4, 0, 0.3, 0], [4, 0, -0.3, 0], [4, 0, 0, 0.8], [4, -0.3, 0, 0], [4, 0, 0, -0.8], [4, 0.5, 0, 0.8], [2, 0, 0, 0]] },
    { name: 'fast', speed: 0.9 },
    { name: 'slippery', speed: 0.5, friction: 0.25 },
    { name: 'bumps-6', course: 'rough', level: 6, speed: 0.5 },
    { name: 'bumps-14', course: 'rough', level: 14, speed: 0.5 },
    { name: 'slope-12', course: 'slope', level: 12, speed: 0.5 },
    { name: 'slope-16', course: 'slope', level: 16, speed: 0.5 },
    { name: 'slope-20', course: 'slope', level: 20, speed: 0.5 },
    { name: 'steps-4', course: 'blocks', level: 4, speed: 0.5 },
    { name: 'steps-6', course: 'blocks', level: 6, speed: 0.5 },
    { name: 'steps-8', course: 'blocks', level: 8, speed: 0.5 },
    { name: 'steps-10', course: 'blocks', level: 10, speed: 0.5 },
    { name: 'steps-12', course: 'blocks', level: 12, speed: 0.5 },
    { name: 'stairs-4', course: 'stairs', level: 4, speed: 0.5 },
    { name: 'stairs-6', course: 'stairs', level: 6, speed: 0.5 },
    { name: 'stairs-8', course: 'stairs', level: 8, speed: 0.5 },
    { name: 'stairs-10', course: 'stairs', level: 10, speed: 0.5 },
    { name: 'stairs-12', course: 'stairs', level: 12, speed: 0.5 },
    { name: 'push-standing', push: true, speed: 0 },
    { name: 'push-walking', push: true, speed: 0.5 },
    { name: 'get-up', throws: 3, at: -4 },
    { name: 'get-up-bumps-14', course: 'rough', level: 14, throws: 3, at: 0 },
    { name: 'get-up-slope-12', course: 'slope', level: 12, throws: 3, at: -2.5 },
    { name: 'get-up-stairs-8', course: 'stairs', level: 8, throws: 3, at: -2 },
  ];

  /** A navigation has arrived when it says so this near the goal, by the truth, in metres. */
  const NEAR_M = 0.5;
  /** For each goal it has 30 s, and three times what the straight way needs at the speed asked for. */
  const GOAL_TIME = { fixedS: 30, straight: 3 };
  const UPSTAIRS = [8.3, 2.4];
  /** Of a round: to the hall, upstairs and back to the first room. */
  const ROUND = [[-2.5, -3.0], UPSTAIRS, [-8.0, -2.5]];
  /** Beyond the bank and the gully of the field. */
  const ACROSS = [7.5, 0.0];
  /** A push of a round that topples it, in N·s, the time it has more for each, and how much later at most a seed makes it. */
  const TOPPLE = { push: 45, moreS: 20, laterS: 5 };
  // In the house, level in cm, and on the field, in degrees: goes to each of the goals (x and y on the course) in turn. people:
  // so many walk around, and it must not touch them. nowhere: the goal cannot be reached, and it has to say so.
  // round: it knows all the goals from the start, and gets up after a fall. pushes: so many seconds after the start.
  const NAV_TASKS = [
    { name: 'hall', course: 'house', level: 6, speed: 0.5, goals: [[-2.5, -3.0]] },
    { name: 'up-2', course: 'house', level: 2, speed: 0.5, goals: [UPSTAIRS] },
    { name: 'up-6', course: 'house', level: 6, speed: 0.5, goals: [UPSTAIRS] },
    { name: 'up-8', course: 'house', level: 8, speed: 0.5, goals: [UPSTAIRS] },
    { name: 'up-10', course: 'house', level: 10, speed: 0.5, goals: [UPSTAIRS] },
    { name: 'up-12', course: 'house', level: 12, speed: 0.5, goals: [UPSTAIRS] },
    { name: 'up-fast', course: 'house', level: 6, speed: 1, goals: [UPSTAIRS] },
    { name: 'round-trip', course: 'house', level: 8, speed: 0.5, goals: [UPSTAIRS, [-8.0, -2.5]] },
    { name: 'people-hall', course: 'house', level: 6, speed: 0.5, people: 3, goals: [[-2.5, -3.0]] },
    { name: 'people-up-6', course: 'house', level: 6, speed: 0.5, people: 3, goals: [UPSTAIRS] },
    { name: 'people-up-10', course: 'house', level: 10, speed: 0.5, people: 3, goals: [UPSTAIRS] },
    { name: 'people-round-trip', course: 'house', level: 8, speed: 0.5, people: 3, goals: [UPSTAIRS, [-8.0, -2.5]] },
    { name: 'nowhere', course: 'house', level: 6, speed: 0.5, goals: [[1.7, -0.2]], nowhere: true },
    { name: 'round', course: 'house', level: 6, speed: 0.5, goals: ROUND, round: true },
    { name: 'people-round', course: 'house', level: 6, speed: 0.5, people: 3, goals: ROUND, round: true },
    { name: 'pushed-round', course: 'house', level: 6, speed: 0.5, goals: ROUND, round: true, pushes: [8, 45] },
    { name: 'field-8', course: 'field', level: 8, speed: 0.5, goals: [ACROSS] },
    { name: 'field-14', course: 'field', level: 14, speed: 0.5, goals: [ACROSS] },
    { name: 'field-20', course: 'field', level: 20, speed: 0.5, goals: [ACROSS] },
    { name: 'field-fast', course: 'field', level: 14, speed: 1, goals: [ACROSS] },
    { name: 'pushed-field', course: 'field', level: 14, speed: 0.5, goals: [ACROSS, [-8.0, 0.0]], round: true, pushes: [12, 57] },
  ];
  /** What was fetched stands so near to where it was to go, in metres, and no more than this off upright (the cosine). */
  const PUT = { nearM: 0.2, upright: 0.95 };
  /** Fetching: on top of the time for a goal, there and back, so long to find it, take it and put it down; and how far
   *  the place told is from the thing at most, along x and y. */
  const FETCH = { moreS: 40, offM: 0.2 };
  /** It has let go of it for so long before it is looked at, in seconds. */
  const SETTLES_S = 1;
  /** Where nothing stands. */
  const EMPTY_PLACE = [-6.0, 2.0];
  // In the house, with the arm: fetches a thing to where it stands at the start. The seed says where the things are, and how
  // far from it the place told is. nothing: there is none, and it has to say so. tables: they stand on low tables, not on the floor.
  const FETCH_TASKS = [
    { name: 'can', course: 'house', level: 6, speed: 0.5, fetch: 'can' },
    { name: 'carton', course: 'house', level: 6, speed: 0.5, fetch: 'carton' },
    { name: 'block', course: 'house', level: 6, speed: 0.5, fetch: 'block' },
    { name: 'jar', course: 'house', level: 6, speed: 0.5, fetch: 'jar' },
    { name: 'can-12', course: 'house', level: 12, speed: 0.5, fetch: 'can' },
    { name: 'block-12', course: 'house', level: 12, speed: 0.5, fetch: 'block' },
    { name: 'people-carton', course: 'house', level: 6, speed: 0.5, people: 3, fetch: 'carton' },
    { name: 'people-jar', course: 'house', level: 6, speed: 0.5, people: 3, fetch: 'jar' },
    { name: 'pushed-can', course: 'house', level: 6, speed: 0.5, fetch: 'can', pushes: [8] },
    { name: 'nothing', course: 'house', level: 6, speed: 0.5, fetch: null, nowhere: true },
    { name: 'table-can', course: 'house', level: 6, speed: 0.5, tables: true, fetch: 'can' },
    { name: 'table-carton', course: 'house', level: 6, speed: 0.5, tables: true, fetch: 'carton' },
    { name: 'table-block-12', course: 'house', level: 12, speed: 0.5, tables: true, fetch: 'block' },
    { name: 'table-jar', course: 'house', level: 6, speed: 0.5, tables: true, fetch: 'jar' },
    { name: 'people-table-block', course: 'house', level: 6, speed: 0.5, people: 3, tables: true, fetch: 'block' },
    { name: 'pushed-table-jar', course: 'house', level: 6, speed: 0.5, tables: true, fetch: 'jar', pushes: [8] },
  ];
  // In the house, with the arm: brings all four things into a row near where it starts, told roughly where each stands. With
  // `pushes` it is pushed over at those times; what falls over with it cannot be stood up again, and may be `lying` in the row.
  const TIDY_TASKS = [
    { name: 'tidy', course: 'house', level: 6, speed: 0.5, tidy: [-7.0, 0.0] },
    { name: 'tidy-12', course: 'house', level: 12, speed: 0.5, tidy: [-7.0, 0.0] },
    { name: 'people-tidy', course: 'house', level: 6, speed: 0.5, people: 3, tidy: [-7.0, 0.0] },
    { name: 'pushed-tidy', course: 'house', level: 6, speed: 0.5, tidy: [-7.0, 0.0], pushes: [20, 90], lying: true },
    { name: 'table-tidy', course: 'house', level: 6, speed: 0.5, tables: true, tidy: [-7.0, 0.0] },
    { name: 'people-table-tidy', course: 'house', level: 6, speed: 0.5, people: 3, tables: true, tidy: [-7.0, 0.0] },
  ];
  const TASKS_OF = { gait: TASKS, navigation: NAV_TASKS, fetching: FETCH_TASKS, tidying: TIDY_TASKS };
  /** Whether it needs the arm. */
  const carries = (task) => task.fetch !== undefined || task.tidy !== undefined;

  /** What a seed changes besides the bumps, the boxes in the house, the falls and the sensors' noise: the start, and when pushes come. */
  function vary(seed) {
    let a = Math.imul(seed + 1, 0x9e3779b1);
    const next = () => {  // mulberry32
      a = (a + 0x6d2b79f5) | 0;
      let x = Math.imul(a ^ (a >>> 15), 1 | a);
      x = (x + Math.imul(x ^ (x >>> 7), 61 | x)) ^ x;
      return ((x ^ (x >>> 14)) >>> 0) / 2 ** 32;
    };
    const within = (most) => (2 * next() - 1) * most;
    return { start: [within(0.3), within(0.2), within(0.05)], pushDelayS: PUSH_LATER_S * next(), told: Array.from({ length: 8 }, () => within(FETCH.offM)) };
  }

  /** Where a course starts, along it. */
  const START_M = -8;
  const startOf = (task, seed) => {
    const [along, ...rest] = vary(seed).start;
    return [along + (task.at === undefined ? 0 : task.at - START_M), ...rest];
  };
  const optionsOf = ({ task, seed }) => ({
    course: task.course || 'flat', level: task.level || 0, friction: task.friction || FULL_FRICTION, seed, start: startOf(task, seed), people: task.people || 0, arm: carries(task), tables: !!task.tables,
  });

  /**
   * One run on a new simulation of `task`: `link` is a started BridgeProgram for `sim`, or null for
   * the built-in gait and navigation. `tick(status)` runs after every few steps and stops the run when it
   * resolves to false (the result is then null). A program that fails ends its run only.
   */
  async function walk({ sim, task, seed, link, tick }) {
    if (link) link.take(sim);
    let status = JSON.parse(sim.status());
    let outcome = null;  // of the run, once it is over
    let reason = '';
    let stopped = false;
    const steps = link ? Math.min(link.steps, LOOK_STEPS) : LOOK_STEPS;
    let untilAsked = 0;
    /** Goes on to time `untilS`, or until the run is over or `there()`. */
    const go = async (untilS, there = () => false) => {
      while (outcome === null && !stopped && status.time_s < untilS - 1e-9 && !there()) {
        if (link && untilAsked === 0) {
          await link.control(sim, status.time_s);
          untilAsked = link.steps;
        }
        const n = link ? Math.min(steps, untilAsked) : steps;
        sim.step(n);
        untilAsked -= n;
        status = JSON.parse(sim.status());
        if (status.phase === 'left' || (status.phase !== 'up' && !task.round && !task.throws && !carries(task))) outcome = status.phase;
        else if (status.finished_s !== null) outcome = 'finished';
        if (status.nav && status.nav.error_m !== null) offs.push(status.nav.error_m);
        if (tick && (await tick(status)) === false) stopped = true;
      }
    };
    let withstood = null;
    let gotUp = null;  // by itself, so often
    const took = [];  // seconds, each time
    let missed = null;  // furthest from a goal at the end, by the truth
    const offs = [];  // of the position it believes in
    let tookS = null;  // to fetch
    let stand = null;  // of the things to tidy up, as many
    const things = carries(task) ? JSON.parse(sim.things()) : [];
    const place = (i) => [...sim.thingPoses().slice(7 * i, 7 * i + 7)];
    /** Whether thing `i` stands on the floor as it did, how far from `to`. */
    const stood = (i, to) => {
      const [x, y, , qx, qy, qz, qw] = place(i);
      const { half_m: half } = things[i];
      // How much each of its axes points up. A cube stands on any side.
      const up = [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)].map(Math.abs);
      const cube = half && half.every((v) => v === half[0]);
      return { offM: Math.hypot(x - to[0], y - to[1]), stands: (cube ? Math.max(...up) : up[2]) > PUT.upright && status.arm.holds !== i };
    };
    try {
      await go(WARM_UP_S);
      sim.beginTally();
      const from = status.time_s;
      if (task.moves) {
        let until = from;
        for (const [seconds, ...speeds] of task.moves) {
          if (outcome !== null || stopped) break;
          sim.drive(...speeds);
          await go(until += seconds);
        }
      } else if (task.throws) {
        gotUp = 0;
        if (link && !link.getsUp) [outcome, reason] = ['gave_up', 'it does not get up: gets_up is not set'];
        for (let i = 0; i < task.throws && outcome === null && !stopped; i++) {
          sim.throwDown(100 * seed + i);
          await go(status.time_s + GET_UP.liesS);
          const { placed } = status;
          const lies = status.time_s;
          sim.getUp();
          status = JSON.parse(sim.status());
          await go(lies + GET_UP.mostS, () => status.phase === 'up');
          const s = status.time_s - lies;
          if (outcome !== null || stopped) break;
          if (status.placed > placed) outcome = 'gave_up';
          else if (status.phase !== 'up') outcome = 'timeout';
          else {
            await go(status.time_s + GET_UP.standsS, () => status.phase !== 'up');
            if (outcome === null && status.phase !== 'up') outcome = 'fallen';
            else if (outcome === null) {
              gotUp++;
              took.push(s);
            }
          }
        }
      } else if (task.fetch !== undefined) {
        const index = things.findIndex((thing) => thing.name === task.fetch);
        const { told, pushDelayS } = vary(seed);
        const near = index < 0 ? EMPTY_PLACE : place(index).slice(0, 2).map((v, i) => v + told[i]);
        const pushes = task.pushes || [];
        const away = Math.hypot(near[0] - status.position_m[0], near[1] - status.position_m[1]);
        const most = GOAL_TIME.fixedS + FETCH.moreS + (2 * GOAL_TIME.straight * away) / task.speed + pushes.length * TOPPLE.moreS;
        if (!sim.fetch(...near, task.speed)) throw new Error('it cannot fetch');
        status = JSON.parse(sim.status());
        const over = () => status.arm.fetch.outcome !== null;
        for (const atS of pushes) {
          await go(from + atS + (pushDelayS / PUSH_LATER_S) * TOPPLE.laterS, over);
          if (outcome === null && !stopped) sim.push(0, TOPPLE.push);
        }
        await go(from + most, over);
        if (outcome === null && !stopped) {
          const { outcome: how, to_m: to, took_s: s } = status.arm.fetch;
          tookS = s;
          if (how === null) outcome = 'timeout';
          else if (how !== 'brought') outcome = how === 'fell' ? 'fallen' : 'gave_up';
          reason = how === 'gave_up' ? (status.nav.reason || '') : how && how !== 'brought' ? how : '';
          if (index >= 0) {
            if (outcome === null) await go(status.time_s + SETTLES_S);
            const { offM, stands } = stood(index, to);
            missed = offM;
            if (outcome === null) outcome = missed > PUT.nearM ? 'elsewhere' : stands ? 'finished' : 'dropped';
          } else if (outcome === null) outcome = 'finished';
        }
      } else if (task.tidy) {
        const { told, pushDelayS } = vary(seed);
        const near = things.map((_, i) => place(i).slice(0, 2).map((v, k) => v + told[2 * i + k]));
        const pushes = task.pushes || [];
        let most = pushes.length * TOPPLE.moreS;
        for (const at of near) most += GOAL_TIME.fixedS + FETCH.moreS + (2 * GOAL_TIME.straight * Math.hypot(at[0] - task.tidy[0], at[1] - task.tidy[1])) / task.speed;
        if (!sim.tidy(Float64Array.from(near.flat()), ...task.tidy, task.speed)) throw new Error('it cannot tidy up');
        status = JSON.parse(sim.status());
        const over = () => status.tidy.took_s !== null;
        for (const [i, atS] of pushes.entries()) {
          await go(from + atS + (pushDelayS / PUSH_LATER_S) * TOPPLE.laterS, over);
          if (outcome === null && !stopped) sim.push(0, i % 2 ? -TOPPLE.push : TOPPLE.push);
        }
        await go(from + most, over);
        if (!stopped) {
          tookS = status.tidy.took_s;
          if (outcome === null && !over()) outcome = 'timeout';
          if (outcome === null) await go(status.time_s + SETTLES_S);
          const { jobs } = status.tidy;
          const ends = jobs.map(({ to_m: to }, i) => stood(i, to));
          const good = ends.filter(({ offM, stands }) => offM <= PUT.nearM && (stands || (task.lying && status.arm.holds === null)));
          stand = good.length;
          missed = good.length ? good.reduce((sum, { offM }) => sum + offM, 0) / good.length : null;
          reason = jobs.map((job, i) => (good.includes(ends[i]) ? '' : `${things[i].name}: ${job.outcome === 'brought' ? (ends[i].offM > PUT.nearM ? 'elsewhere' : 'toppled') : job.outcome || '-'}`)).filter(Boolean).join(', ');
          if (outcome === null) outcome = stand === things.length ? 'finished' : 'some_missing';
        }
      } else if (task.round) {
        const pushes = task.pushes || [];
        let [most, at] = [pushes.length * TOPPLE.moreS, status.position_m];
        for (const goal of task.goals) {
          most += GOAL_TIME.fixedS + (GOAL_TIME.straight * Math.hypot(at[0] - goal[0], at[1] - goal[1])) / task.speed;
          at = goal;
        }
        sim.goRound(Float64Array.from(task.goals.flat()), task.speed);
        status = JSON.parse(sim.status());
        const over = () => status.round.stops.every((stop) => stop.outcome);
        const later = (vary(seed).pushDelayS / PUSH_LATER_S) * TOPPLE.laterS;
        for (const [i, atS] of pushes.entries()) {
          await go(from + atS + later, over);
          if (outcome === null && !stopped) sim.push(0, i % 2 ? -TOPPLE.push : TOPPLE.push);
        }
        await go(from + most, over);
        const { stops } = status.round;
        missed = Math.max(...stops.map((stop) => stop.off_m ?? 0));
        const bad = stops.findIndex((stop) => stop.outcome !== 'arrived');
        if (outcome === null) {
          if (!over()) outcome = 'timeout';
          else if (bad >= 0) outcome = stops[bad].outcome === 'fell' ? 'fallen' : 'gave_up';
          else outcome = missed > NEAR_M ? 'elsewhere' : 'finished';
        }
        if (bad >= 0) reason = `${bad + 1}: ${stops[bad].reason || stops[bad].outcome || '-'}`;
      } else if (task.goals) {
        for (const goal of task.goals) {
          if (outcome !== null || stopped) break;
          const distance = () => Math.hypot(status.position_m[0] - goal[0], status.position_m[1] - goal[1]);
          const most = GOAL_TIME.fixedS + (GOAL_TIME.straight * distance()) / task.speed;
          sim.goTo(...goal, task.speed);
          status = JSON.parse(sim.status());
          await go(status.time_s + most, () => status.nav.state !== 'walking');
          missed = Math.max(missed ?? 0, distance());
          if (outcome !== null) break;
          const { state } = status.nav;
          if (state === 'walking') outcome = 'timeout';
          else if (state !== 'arrived') {
            outcome = 'gave_up';
            reason = status.nav.reason || '';
          } else if (missed > NEAR_M) outcome = 'elsewhere';
        }
        if (outcome === null) outcome = 'finished';
      } else {
        if (task.speed) sim.walkCourse(task.speed);
        if (task.push) {
          withstood = 0;
          let until = from + PUSH_EVERY_S + vary(seed).pushDelayS;
          await go(until);
          for (let i = 1; i * PUSH_STEP <= PUSH_MOST && outcome === null && !stopped; i++) {
            sim.push(0, i * PUSH_STEP * (i % 2 ? 1 : -1));
            await go(until += PUSH_EVERY_S);
            if (outcome === null) withstood = i * PUSH_STEP;
          }
        } else {
          await go(from + (SLACK * COURSE_M) / task.speed);
          if (outcome === null) outcome = 'timeout';
        }
      }
      if (outcome === null) outcome = 'done';
    } catch (e) {
      if (!link) throw e;
      outcome = 'error';
      reason = String(e.message || e);
    }
    if (stopped) return null;
    const bumps = status.person_bumps;
    const tally = JSON.parse(sim.tally());
    let success;
    if (task.moves) success = outcome === 'done' && tally.speed_error_m_s <= FOLLOW.speed && tally.turn_error_rad_s <= FOLLOW.turn;
    else if (task.throws) success = gotUp === task.throws;
    // One that does not walk when asked has not withstood pushes while walking.
    else if (task.push) success = outcome !== 'error' && withstood >= PUSH_ENOUGH && tally.distance_m >= 0.7 * task.speed * tally.time_s;
    else success = outcome === (task.nowhere ? 'gave_up' : 'finished') && bumps === 0;
    return {
      task: task.name, seed, gait: link ? 'own' : 'rne', success, outcome, reason, withstood_n_s: withstood, got_up: gotUp, get_up_s: took.length ? took.reduce((a, b) => a + b, 0) / took.length : null, along_m: status.position_m[0], ...tally,
      ...(tookS !== null && { time_s: tookS }),
      ...(stand !== null && { things: things.length, things_stand: stand }),
      ...((task.goals || carries(task)) && { person_bumps: bumps, falls: status.falls, placed: status.placed, goal_error_m: missed, position_error_m: offs.length ? offs.reduce((a, b) => a + b, 0) / offs.length : null }),
    };
  }

  /** The runs of an evaluation in order: { task, seed, own } each. */
  function plan({ seeds, own, rne = true, tasks = TASKS, blind = false }) {
    const out = [];
    for (const seed of seeds) {
      for (const task of tasks) {
        if (own) out.push({ task, seed, own: true, blind });
        if (rne) out.push({ task, seed, own: false, blind });
      }
    }
    return out;
  }

  /**
   * One run of plan(): makes its simulation, connects to `url` when it is for your program, and
   * walks. `onSim(sim)` gets the simulation before it moves. Rejects when it cannot connect.
   */
  async function run({ LeggedSim, WebSocketImpl, url, item, onSim, onLink, tick }) {
    const sim = new LeggedSim(JSON.stringify(optionsOf(item)));
    let link = null;
    try {
      sim.setLooks(!item.blind);
      if (onSim) onSim(sim);
      if (item.own) {
        link = new bridge.BridgeProgram(url, WebSocketImpl);
        if (onLink) onLink(link);
        await link.start(JSON.parse(sim.ownInfo()));
        const fetches = carries(item.task);
        const wanted = item.task.goals || fetches ? 'navigation' : 'gait';
        if (link.kind !== wanted) throw new Error(`the program is a ${link.kind}, and these tasks are for a ${wanted}`);
        if (fetches && !link.fetches) throw new Error('the program does not take the task "fetch"');
      }
      const result = await walk({ sim, task: item.task, seed: item.seed, link, tick });
      return result && { ...result, name: link ? link.client.name : 'RNE' };
    } finally {
      if (onLink) onLink(null);
      if (link) link.close();
      sim.free();
    }
  }

  const mean = (rows, key) => {
    const values = rows.map((r) => r[key]).filter((v) => v !== null);
    return values.length ? values.reduce((n, v) => n + v, 0) / values.length : null;
  };

  const sum = (rows, key) => rows.reduce((n, r) => n + (r[key] ?? 0), 0);

  /**
   * What `results` come to for one side ('own' or 'rne'), over all runs or one task's. The speed
   * error and the cost are means over the successful runs without pushes, the push withstood over
   * all runs with them. For a navigation, the time, the distance from the goal and the error of its
   * own position are means over the successful runs with a goal that can be reached.
   */
  function summarize(results, gait, task = null) {
    const runs = results.filter((r) => r.gait === gait && (task === null || r.task === task));
    const pushed = runs.filter((r) => r.withstood_n_s !== null);
    const good = runs.filter((r) => r.success && r.withstood_n_s === null && r.got_up === null);
    const there = good.filter((r) => r.goal_error_m !== undefined && r.outcome === 'finished');
    return {
      runs: runs.length, successes: runs.filter((r) => r.success).length,
      speed_error_m_s: mean(good, 'speed_error_m_s'), cost: mean(good, 'cost'), withstood_n_s: mean(pushed, 'withstood_n_s'), get_up_s: mean(runs, 'get_up_s'),
      things: sum(runs, 'things'), things_stand: sum(runs, 'things_stand'),
      time_s: mean(there, 'time_s'), goal_error_m: mean(there, 'goal_error_m'), position_error_m: mean(there, 'position_error_m'),
    };
  }

  /** The results as Markdown tables. */
  function markdown(results) {
    const gaits = ['own', 'rne'].filter((n) => results.some((r) => r.gait === n));
    const names = gaits.map((n) => results.find((r) => r.gait === n).name);
    const navigates = results.some((r) => r.goal_error_m !== undefined);
    const f = (v, digits, unit) => (v === null ? '–' : `${v.toFixed(digits)}${unit}`);
    const cell = (s) => {
      if (!s.runs) return '–';
      const parts = [`${s.successes}/${s.runs}`];
      if (navigates) return [...parts, f(s.time_s, 1, ' s'), f(s.goal_error_m, 2, ' m'), f(s.position_error_m, 2, ' m'), ...(s.things ? [`${s.things_stand}/${s.things} things`] : [])].join(' · ');
      if ((s.withstood_n_s === null && s.get_up_s === null) || s.speed_error_m_s !== null) parts.push(f(s.speed_error_m_s && 100 * s.speed_error_m_s, 1, ' cm/s'), f(s.cost, 2, ''));
      if (s.withstood_n_s !== null) parts.push(f(s.withstood_n_s, 1, ' N·s'));
      if (s.get_up_s !== null) parts.push(f(s.get_up_s, 1, ' s'));
      return parts.join(' · ');
    };
    const row = (label, task) => `| ${label} | ${gaits.map((n) => cell(summarize(results, n, task))).join(' | ')} |`;
    const tasks = [...new Set(results.map((r) => r.task))];
    const what = navigates ? 'Successes · time · distance from the goal · error of its position' : 'Successes · speed error · cost of transport, push withstood, or time to get up';
    const lines = [`| ${what} | ${names.join(' | ')} |`, `| --- |${' --- |'.repeat(gaits.length)}`,
      ...tasks.map((x) => row(x, x)), row('**All**', null)];
    const bad = results.filter((r) => !r.success);
    if (bad.length) lines.push('', 'Not successful:', '');
    for (const r of bad) {
      const where = navigates ? `, ${r.goal_error_m === null ? '–' : r.goal_error_m.toFixed(2)} m from the goal` : r.got_up !== null ? `, got up ${r.got_up} times` : r.withstood_n_s !== null ? `, withstood ${r.withstood_n_s} N·s` : `, at ${r.along_m.toFixed(1)} m, off by ${(100 * r.speed_error_m_s).toFixed(0)} cm/s and ${r.turn_error_rad_s.toFixed(2)} rad/s`;
      lines.push(`- ${r.name}, ${r.task}, seed ${r.seed}: ${r.outcome} after ${r.time_s.toFixed(1)} s${where}${r.person_bumps ? ', walked into someone' : ''}${r.reason ? ` (${r.reason.replace(/\s+/g, ' ')})` : ''}`);
    }
    return `${lines.join('\n')}\n`;
  }

  return { TASKS, NAV_TASKS, FETCH_TASKS, TIDY_TASKS, TASKS_OF, NEAR_M, FOLLOW, PUSH_ENOUGH, plan, optionsOf, run, summarize, markdown };
});
