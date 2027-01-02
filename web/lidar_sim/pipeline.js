// The simulator's data path, shared by the page's workers and the headless test:
//
//   LidarSim (pkg/rne_lidar_sim: RNE's Livox Mid-360 model and IMU over a scene)
//     -> Odometry: lidar_slam's RKO-LIO (pkg/slam_web: slam_add_imu, slam_add_cloud)
//     -> Backend: lidar_slam's graph_based_slam (pkg/slam_backend: submaps, loop closure,
//        pose-graph optimization)
//
// one 0.1 s LiDAR frame at a time. bridge.js replaces the odometry with an estimator of your own. The page runs Odometry and Backend in two workers (the backend
// can take seconds on a loop search, and the simulation goes on meanwhile); Pipeline runs them one
// after the other, for the test. Either way the backend gets the same outputs in the same order,
// so the results are the same.
//
// Track keeps the ground truth and the estimates and works out the errors: the odometry's, and
// the SLAM's (each odometry pose moved by its submap's pose-graph correction).
//
// Poses are [x, y, z, qx, qy, qz, qw]: in the world (z-up) for the truth, in the odometry's map
// frame for the estimates. RKO-LIO's map frame is the first sensor pose levelled with gravity, so
// the estimates are drawn in the world through the start pose's position and yaw
// (Track.startTransform): the drift view, with no alignment to the truth.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimPipeline = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());

  // --- poses ---------------------------------------------------------------------------------
  const qmul = (a, b) => [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ];
  const qrot = (q, v) => {
    const w = q[3];
    const c = [q[1] * v[2] - q[2] * v[1], q[2] * v[0] - q[0] * v[2], q[0] * v[1] - q[1] * v[0]];
    const cc = [q[1] * c[2] - q[2] * c[1], q[2] * c[0] - q[0] * c[2], q[0] * c[1] - q[1] * c[0]];
    return [v[0] + 2 * (w * c[0] + cc[0]), v[1] + 2 * (w * c[1] + cc[1]), v[2] + 2 * (w * c[2] + cc[2])];
  };
  const IDENTITY = [0, 0, 0, 0, 0, 0, 1];
  /** a * b for poses [x y z qx qy qz qw]. */
  const compose = (a, b) => {
    const t = qrot(a.slice(3), b.slice(0, 3));
    return [a[0] + t[0], a[1] + t[1], a[2] + t[2], ...qmul(a.slice(3), b.slice(3))];
  };
  const inverse = (a) => {
    const qi = [-a[3], -a[4], -a[5], a[6]];
    const t = qrot(qi, a.slice(0, 3));
    return [-t[0], -t[1], -t[2], ...qi];
  };
  const apply = (a, p) => {
    const t = qrot(a.slice(3), p);
    return [a[0] + t[0], a[1] + t[1], a[2] + t[2]];
  };
  const yawPose = (x, y, z, yaw) => [x, y, z, 0, 0, Math.sin(yaw / 2), Math.cos(yaw / 2)];

  /** Least-squares yaw and translation taking points a onto points b (arrays of [x, y, z]). */
  function align4(a, b) {
    const n = a.length;
    if (!n) return IDENTITY.slice();
    const ca = [0, 0, 0];
    const cb = [0, 0, 0];
    for (let i = 0; i < n; i++) for (let k = 0; k < 3; k++) { ca[k] += a[i][k] / n; cb[k] += b[i][k] / n; }
    let sxx = 0;
    let sxy = 0;
    for (let i = 0; i < n; i++) {
      const ax = a[i][0] - ca[0];
      const ay = a[i][1] - ca[1];
      const bx = b[i][0] - cb[0];
      const by = b[i][1] - cb[1];
      sxx += ax * bx + ay * by;
      sxy += ax * by - ay * bx;
    }
    const yaw = Math.atan2(sxy, sxx);
    const c = Math.cos(yaw);
    const s = Math.sin(yaw);
    return yawPose(cb[0] - (c * ca[0] - s * ca[1]), cb[1] - (s * ca[0] + c * ca[1]), cb[2] - ca[2], yaw);
  }
  function rmse(a, b, transform) {
    if (!a.length) return NaN;
    let sum = 0;
    for (let i = 0; i < a.length; i++) {
      const p = apply(transform, a[i]);
      sum += (p[0] - b[i][0]) ** 2 + (p[1] - b[i][1]) ** 2 + (p[2] - b[i][2]) ** 2;
    }
    return Math.sqrt(sum / a.length);
  }

  const POINT_STEP = 26;  // bytes of a point in LidarSim.cloud(), see its cloudFields()

  // --- RKO-LIO parameters ---------------------------------------------------------------------
  // On top of the browser demo's odometry parameters (lidar_slam's docs/demo/params.json), one of
  // lidar_slam's Livox Mid-360 presets: 'mid360' is ros/lidarslam/param/rko_lio_mid360.yaml (the
  // indoor default, for wheels), 'walking' is rko_lio_mid360_walking.yaml (a person or a legged
  // robot carrying the sensor). The simulated IMU is at the LiDAR's origin, so both extrinsics are
  // the identity (the real Mid-360's IMU is 5 cm away), and it reports acceleration in g, as the
  // Mid-360's does.
  const ODOMETRY_PRESETS = {
    mid360: {
      initialization_phase: true,
      samplewise_gyro_prediction: true,
      max_tilt_correction_deg: 1.0,
    },
    walking: {
      initialization_phase: true,
      deskew: true,
      voxel_size: 0.25,
      min_range: 0.7,
      max_range: 100.0,
      double_downsample: true,
      enable_kidnap_relocalization: false,
      reset_on_registration_failure: false,
      relocalize_after_scan_gap: false,
      max_iterations: 50,
      convergence_criterion: 3.0e-05,
      icp_keypoint_voxel_multiplier: 2.25,
      initialization_max_gyro_rad_s: 0.02,
      max_expected_jerk: 1000.0,
      max_correspondence_distance: 0.25,
      localizability_weighting: true,
      localizability_boost: 10.0,
      localizability_normal_only: true,
    },
  };
  const ODOMETRY_COMMON = {
    extrinsic_imu2base_quat_xyzw_xyz: [0, 0, 0, 1, 0, 0, 0],
    extrinsic_lidar2base_quat_xyzw_xyz: [0, 0, 0, 1, 0, 0, 0],
    imu_acceleration_unit: 'g',
    // The points carry absolute stamps. A frame's first return can come well after its stamp
    // (the first firings see only sky outdoors), which the automatic detection rejects.
    'lidar_timestamps.force_absolute': true,
    publish_deskewed_scan: true,
  };
  // The simulator's clock starts at this absolute time (s): sensor/src/lib.rs START_SEC.
  const START_SEC = 1700000000;

  const heap = (M, Type) => new Type(M.HEAPU8.buffer);

  /**
   * Runs the simulator one frame under the command (m/s, rad/s) and reads its sensors. Returns
   * { truth: [{ t, pose }], collided, scan, plain (the scan as it
   * would be without the scan window and spoofers; empty without either), spoofed, imu, cloud, stampNs
   * (BigInt), simMs }: imu, cloud and
   * stampNs are what an estimator gets.
   */
  function readSensors(sim, v, w, recorder) {
    const s0 = now();
    sim.step(v, w);
    const imu = sim.imu();
    const truthRaw = sim.truth();
    const cloud = sim.cloud();
    const scan = sim.worldPoints();
    const plain = sim.plainPoints();
    const stampNs = BigInt(sim.stampSec()) * 1000000000n + BigInt(sim.stampNsec());
    if (recorder) recorder.addFrame({ stampNs, cloud, imu, truth: truthRaw });
    const simMs = now() - s0;
    const truth = [];
    for (let i = 0; i < truthRaw.length; i += 8) {
      truth.push({ t: truthRaw[i], pose: Array.from(truthRaw.subarray(i + 1, i + 8)) });
    }
    return { truth, collided: sim.collided(), scan, plain, spoofed: sim.spoofed(), imu, cloud, stampNs, simMs };
  }

  /** A cloud's points (LidarSim.cloud()) as [x y z t ...], t in seconds since its stamp. */
  function pointsOf(cloud, sec, nsec) {
    const data = new DataView(cloud.buffer, cloud.byteOffset, cloud.length);
    const out = new Float32Array(4 * (cloud.length / POINT_STEP));
    for (let i = 0, at = 0; at < cloud.length; i += 4, at += POINT_STEP) {
      for (let k = 0; k < 3; k++) out[i + k] = data.getFloat32(at + 4 * k, true);
      out[i + 3] = data.getFloat64(at + 18, true) * 1e-9 - (sec + nsec * 1e-9);
    }
    return out;
  }

  /** The cloud without the points that `left` marks. */
  function without(cloud, left) {
    const out = new Uint8Array(cloud.length);
    let n = 0;
    for (let i = 0; i < left.length; i++) {
      if (left[i]) continue;
      out.set(cloud.subarray(i * POINT_STEP, (i + 1) * POINT_STEP), n);
      n += POINT_STEP;
    }
    return out.subarray(0, n);
  }

  // --- the odometry: simulation and RKO-LIO -----------------------------------------------------
  class Odometry {
    /**
     * sim: a LidarSim; odometry: the instantiated slam_web module; odometryParams: lidar_slam's
     * demo parameters; preset: a key of ODOMETRY_PRESETS; fields: LidarSim.cloudFields();
     * recorder: null, or a rosbag.js BagRecorder that gets every frame and output; moving: null, or
     * a moving.js MovingPoints that keeps the points on what moves from the odometry; guard: null, or
     * a guard.js ScanGuard that keeps from it what contradicts the scans before; brake: null, or a
     * brake.js Brake that gets every scan and the odometry's poses (the caller asks it for the limit).
     */
    constructor({ sim, odometry, odometryParams, preset, fields, recorder = null, moving = null, guard = null, brake = null }) {
      this.sim = sim;
      this.brake = brake;
      this.poses = [IDENTITY, IDENTITY];  // the odometry's last two
      this.guard = guard;
      this.moving = moving;
      this.recorder = recorder;
      this.M = odometry;
      this.fields = fields;
      this.params = Object.assign({}, odometryParams || {}, ODOMETRY_PRESETS[preset || 'mid360'], ODOMETRY_COMMON);
      if (!this.M.ccall('slam_create', 'number', ['string'], [JSON.stringify(this.params)])) {
        throw new Error('slam_create failed (see the console)');
      }
      this.imuPtr = this.M._malloc(48);
      this.cloudPtr = 0;
      this.cloudCap = 0;
      this.warnings = [];
      this.count = 0;  // outputs so far
    }

    /** Frees the buffers this object holds in the module. */
    free() {
      this.M._free(this.imuPtr);
      if (this.cloudPtr) this.M._free(this.cloudPtr);
      this.cloudPtr = 0;
    }

    /**
     * Runs one frame under the command (m/s, rad/s). Returns { truth: [{ t, pose }] (at every IMU
     * sample of the frame), collided, scan (Float32Array, the raw scan in the world), outputs:
     * [{ index, t, pose, points (Float32Array, the deskewed scan in the map frame) }], simMs,
     * odometryMs, left (null without `moving`; else 1 for each point of the scan kept from the
     * odometry), doubted (likewise for `guard`), spoofed (1 for each point a spoofer made or moved;
     * empty without spoofers) }. t is
     * in seconds since the start.
     */
    step(v, w) {
      const sim = this.sim;
      const { truth, collided, scan, plain, spoofed, imu, cloud: seen, simMs } = readSensors(sim, v, w, this.recorder);

      const o0 = now();
      const all = (this.moving || this.guard || this.brake) && pointsOf(seen, sim.stampSec(), sim.stampNsec());
      const doubted = this.guard && this.guard.find(all);
      // What the guard distrusts does not reach the search for what moves either.
      const trusted = doubted ? without(seen, doubted) : seen;
      const points = this.moving && (doubted ? pointsOf(trusted, sim.stampSec(), sim.stampNsec()) : all);
      const moves = this.moving && this.moving.find(points);
      const cloud = moves ? without(trusted, moves) : trusted;
      let left = moves;
      if (moves && doubted) {
        left = new Uint8Array(doubted.length);
        for (let i = 0, k = 0; i < left.length; i++) if (!doubted[i]) left[i] = moves[k++];
      }
      const M = this.M;
      for (let i = 0; i < imu.length; i += 8) {
        heap(M, Float64Array).set(imu.subarray(i + 2, i + 8), this.imuPtr / 8);
        M._slam_add_imu(imu[i], imu[i + 1], this.imuPtr);
      }
      if (cloud.length > this.cloudCap) {
        if (this.cloudPtr) M._free(this.cloudPtr);
        this.cloudCap = cloud.length;
        this.cloudPtr = M._malloc(this.cloudCap);
      }
      heap(M, Uint8Array).set(cloud, this.cloudPtr);
      const ok = M.ccall('slam_add_cloud', 'number',
        ['number', 'number', 'number', 'number', 'number', 'number', 'number', 'string'],
        [sim.stampSec(), sim.stampNsec(), cloud.length / POINT_STEP, 1, POINT_STEP, this.cloudPtr, cloud.length, this.fields]);
      if (!ok) throw new Error('slam_add_cloud failed (see the console)');
      const outputs = [];
      const count = M._slam_output_count();
      for (let i = 0; i < count; i++) {
        const p = M._slam_output_pose(i) / 8;
        const f64 = heap(M, Float64Array);
        const t = f64[p] - START_SEC;
        const pose = Array.from(f64.subarray(p + 1, p + 8));
        const np = M._slam_output_point_count(i);
        const pp = M._slam_output_points(i) / 4;
        outputs.push({ index: this.count++, t, pose, points: heap(M, Float32Array).slice(pp, pp + np * 3) });
        if (this.recorder) this.recorder.addEstimate(t, pose);
      }
      M._slam_clear_outputs();
      if (this.moving && outputs.length) this.moving.learn(points, outputs[outputs.length - 1].pose);
      if (this.guard && outputs.length) this.guard.learn(all, outputs[outputs.length - 1].pose);
      if (outputs.length) this.poses = [this.poses[1], outputs[outputs.length - 1].pose];
      if (this.brake) this.brake.look(all, ...this.poses);
      const nw = M._slam_warning_count();
      for (let i = 0; i < nw; i++) this.warnings.push(M.UTF8ToString(M._slam_warning_text(i)));
      if (nw) M._slam_clear_warnings();
      return { truth, collided, scan, plain, spoofed, left, doubted, outputs, simMs, odometryMs: now() - o0 };
    }
  }

  // --- drift added to an odometry ---------------------------------------------------------------
  /**
   * Turns an odometry's estimates further by `degPer100m` for every 100 m they travel (positive:
   * to the left), as a heading that drifts would, to show what the loops make of it. The deskewed
   * scans move with their poses. At 0 the outputs pass through untouched.
   */
  class Drift {
    constructor(degPer100m) {
      this.radPerM = (degPer100m || 0) * Math.PI / 180 / 100;
      this.last = null;  // the odometry's latest pose
      this.pose = null;  // the same with the drift
    }

    add(out) {
      if (!this.radPerM) return out;
      if (this.last) {
        const step = compose(inverse(this.last), out.pose);
        const turn = this.radPerM * Math.hypot(step[0], step[1], step[2]);
        this.pose = compose(compose(this.pose, step), yawPose(0, 0, 0, turn));
      } else {
        this.pose = out.pose.slice();
      }
      this.last = out.pose.slice();
      const move = compose(this.pose, inverse(out.pose));
      const points = new Float32Array(out.points.length);
      for (let i = 0; i < points.length; i += 3) {
        points.set(apply(move, [out.points[i], out.points[i + 1], out.points[i + 2]]), i);
      }
      return { ...out, pose: this.pose.slice(), points };
    }
  }

  // --- the backend: graph_based_slam ----------------------------------------------------------
  // The simulator's changes to lidar_slam's demo parameters, over the file and under the page's
  // own settings. A loop registration must fit to a mean squared point distance of 2.5 m² (the
  // demo allows 15): true loops here fit to 0.01-0.02 m² indoors and 1.6 m² on the campus, while
  // the office as a 32-sided mesh model once closed a loop between places 7.4 m apart at 3.5 m²,
  // inside the drift gate's allowance for a 1.9 degree correction over 104 m.
  // Loops are registered by NDT and then GICP, and weighted as lidar_slam's walking preset does
  // (lidarslam_mid360_rko_graph_walking.yaml). The demo's 5 m NDT alone left loops 6 cm off on
  // average where the odometry was within 1 cm, and closing them made most runs worse.
  // The NDT cells are the preset's 2 m: from 5 m cells, on real MID-360 recordings of parking
  // garages, NDT slid along the aisles and loops 1 to 3 m off were closed with a good fit.
  // Those weights trust the odometry to about a centimetre a submap. When it has drifted by
  // metres, its true loops look like outliers and hardly pull; then its weight is lowered.
  const SIM_BACKEND_PARAMS = {
    threshold_loop_closure_score: 2.5,
    registration_method: 'NDT_SMALL_GICP',
    ndt_resolution: 2.0,
    gicp_max_correspondence_distance: 0.5,
    gicp_transformation_epsilon: 1e-4,
    adjacent_edge_info_auto_scale_split_trans_rot: true,
    adjacent_edge_info_weight_trans: 1e4,
    adjacent_edge_info_weight_rot: 1e6,
    loop_edge_info_constant_trans: 200,
    loop_edge_info_constant_rot: 1e5,
    soften_odometry_to_loops: true,
  };

  // A scene with storeys (storey_m) also has lidar_slam's multi-floor gate: no loop joins two
  // floors. In the parking garage, loops between places one above the other passed every other
  // check, 0.2 m off in height, and made the SLAM worse than the odometry.
  const sceneBackendParams = (scene) => (scene.storey_m
    ? { ...SIM_BACKEND_PARAMS, multi_floor_loop_gate: true, floor_height_prior: scene.storey_m }
    : SIM_BACKEND_PARAMS);

  class Backend {
    /** backend: the instantiated slam_backend module; backendParams: lidar_slam's demo ones. */
    constructor({ backend, backendParams }) {
      this.B = backend;
      if (!this.B.ccall('backend_create', 'number', ['string'], [JSON.stringify(backendParams || {})])) {
        throw new Error('backend_create failed (see the console)');
      }
      this.posePtr = this.B._malloc(56);
      this.pointsPtr = 0;
      this.pointsCap = 0;
    }

    /** Frees the buffers this object holds in the module. */
    free() {
      this.B._free(this.posePtr);
      if (this.pointsPtr) this.B._free(this.pointsPtr);
      this.pointsPtr = 0;
    }

    pose7(ptr) {
      return Array.from(heap(this.B, Float64Array).subarray(ptr / 8, ptr / 8 + 7));
    }

    /**
     * Adds one odometry output. Returns { submap (the output's submap), newSubmap: null |
     * { id, odometry, optimized }, graph: null | { submaps: [{ odometry, optimized }], loops:
     * [[a, b]], optimizations } after an optimization, ms }.
     */
    add(out) {
      const b0 = now();
      const B = this.B;
      const n = out.points.length / 3;
      if (out.points.length > this.pointsCap) {
        if (this.pointsPtr) B._free(this.pointsPtr);
        this.pointsCap = out.points.length;
        this.pointsPtr = B._malloc(this.pointsCap * 4);
      }
      heap(B, Float32Array).set(out.points, this.pointsPtr / 4);
      heap(B, Float64Array).set(out.pose, this.posePtr / 8);
      const status = B._backend_add_frame(out.t + START_SEC, this.posePtr, n, this.pointsPtr);
      if (status < 0) throw new Error('backend_add_frame failed (see the console)');
      const submap = B._backend_submap_count() - 1;
      let newSubmap = null;
      if (status >= 1) {
        newSubmap = {
          id: submap,
          odometry: this.pose7(B._backend_submap_odometry_pose(submap)),
          optimized: this.pose7(B._backend_submap_optimized_pose(submap)),
        };
      }
      const graph = status === 2 ? this.graph() : null;
      return { submap, newSubmap, graph, ms: now() - b0 };
    }

    graph() {
      const B = this.B;
      const submaps = [];
      for (let i = 0; i < B._backend_submap_count(); i++) {
        submaps.push({
          odometry: this.pose7(B._backend_submap_odometry_pose(i)),
          optimized: this.pose7(B._backend_submap_optimized_pose(i)),
        });
      }
      const loops = [];
      for (let i = 0; i < B._backend_loop_count(); i++) {
        const p = B._backend_loop_pair(i) / 4;
        const i32 = heap(B, Int32Array);
        loops.push([i32[p], i32[p + 1]]);
      }
      return { submaps, loops, optimizations: B._backend_optimization_count() };
    }
  }

  // --- drawing the map: per submap, only points in voxels it does not have yet -------------------
  const MAP_VOXEL_M = 0.25;
  class MapThinner {
    constructor(leaf = MAP_VOXEL_M) {
      this.leaf = leaf;
      this.voxels = new Map();
    }

    thin(points, submap) {
      let seen = this.voxels.get(submap);
      if (!seen) {
        seen = new Set();
        this.voxels.set(submap, seen);
        this.voxels.delete(submap - 3);  // a submap stops growing once the next ones start
      }
      const out = [];
      const leaf = this.leaf;
      for (let i = 0; i < points.length; i += 3) {
        const key = `${Math.floor(points[i] / leaf)},${Math.floor(points[i + 1] / leaf)},${Math.floor(points[i + 2] / leaf)}`;
        if (seen.has(key)) continue;
        seen.add(key);
        out.push(points[i], points[i + 1], points[i + 2]);
      }
      return Float32Array.from(out);
    }
  }

  // --- ground truth, estimates and errors -------------------------------------------------------
  class Track {
    /** start: [x, y, yaw] of the run; sensorHeight: the sensor's height at the start (m). */
    constructor(start, sensorHeight) {
      this.startTransform = yawPose(start[0], start[1], sensorHeight, start[2]);
      this.truth = [];  // { t, pose }, every IMU sample
      this.outputs = [];  // { t, pose (map frame), submap (-1: none yet) }
      this.submaps = [];  // { odometry, optimized } (map frame)
      this.loops = [];
      this.optimizations = 0;
    }

    addTruth(samples) {
      for (const s of samples) this.truth.push(s);
    }

    addOutput(out) {
      this.outputs[out.index] = { t: out.t, pose: out.pose, submap: -1 };
    }

    /** What the backend made of output `index` (Backend.add's result). */
    addBackend(index, result) {
      if (this.outputs[index]) this.outputs[index].submap = result.submap;
      if (result.newSubmap) {
        this.submaps[result.newSubmap.id] = { odometry: result.newSubmap.odometry, optimized: result.newSubmap.optimized };
      }
      if (result.graph) this.setGraph(result.graph);
    }

    setGraph(graph) {
      this.submaps = graph.submaps.map((s) => ({ odometry: s.odometry, optimized: s.optimized }));
      this.loops = graph.loops;
      this.optimizations = graph.optimizations;
    }

    /** The pose-graph correction of a submap (optimized * odometry^-1), or the identity. */
    correction(submap) {
      const s = this.submaps[submap];
      return s ? compose(s.optimized, inverse(s.odometry)) : IDENTITY.slice();
    }

    /** The latest submap the backend has assigned. */
    latestSubmap() {
      return this.submaps.length - 1;
    }

    /** An estimate in the map frame, in the world through the start pose. */
    toWorld(pose) {
      return compose(this.startTransform, pose);
    }

    /**
     * The SLAM's pose of an output: its odometry pose moved by its submap's correction (by the
     * latest submap's while the backend has not reached the output yet).
     */
    slamPose(output) {
      const submap = output.submap >= 0 ? output.submap : this.latestSubmap();
      return compose(this.correction(submap), output.pose);
    }

    /** The truth at time t (s since the start), position interpolated. */
    truthAt(t) {
      const tr = this.truth;
      if (!tr.length) return null;
      const dt = tr.length > 1 ? tr[1].t - tr[0].t : 0.005;
      const k = Math.max(0, Math.min(tr.length - 1, Math.floor((t - tr[0].t) / dt + 1e-9)));
      const a = tr[k];
      const b = tr[Math.min(tr.length - 1, k + 1)];
      const f = b.t > a.t ? Math.max(0, Math.min(1, (t - a.t) / (b.t - a.t))) : 0;
      const pose = a.pose.slice();
      for (let i = 0; i < 3; i++) pose[i] = a.pose[i] + f * (b.pose[i] - a.pose[i]);
      return pose;
    }

    /**
     * Errors over the run so far, in metres, for the odometry and for the SLAM: ate, the RMSE
     * after the best yaw-and-translation alignment to the truth; drift, the RMSE with the start
     * pose alone; final, the latest output's error with the start pose alone. Also the distance
     * travelled (m, horizontal) and the loop count.
     */
    errors() {
      const odom = [];
      const slam = [];
      const truth = [];
      for (const o of this.outputs) {
        if (!o) continue;
        const tp = this.truthAt(o.t);
        if (!tp) continue;
        truth.push(tp.slice(0, 3));
        odom.push(this.toWorld(o.pose).slice(0, 3));
        slam.push(this.toWorld(this.slamPose(o)).slice(0, 3));
      }
      const last = (a) => {
        if (!a.length) return NaN;
        const p = a[a.length - 1];
        const q = truth[truth.length - 1];
        return Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
      };
      const summary = (est) => ({ ate: rmse(est, truth, align4(est, truth)), drift: rmse(est, truth, IDENTITY), final: last(est) });
      let distance = 0;
      for (let i = 1; i < this.truth.length; i++) {
        const a = this.truth[i - 1].pose;
        const b = this.truth[i].pose;
        distance += Math.hypot(b[0] - a[0], b[1] - a[1]);
      }
      return { odometry: summary(odom), slam: summary(slam), distance, outputs: truth.length, loops: this.loops.length };
    }
  }

  // --- all of it in one thread, for the test ----------------------------------------------------
  class Pipeline {
    /** Odometry's and Backend's arguments (backend null for the odometry alone), start,
     * sensorHeight, drift (Drift's degrees per 100 m, 0 by default). */
    constructor(args) {
      this.odometry = new Odometry(args);
      this.backend = args.backend ? new Backend(args) : null;
      this.track = new Track(args.start, args.sensorHeight);
      this.drift = new Drift(args.drift);
    }

    /** One frame: Odometry.step's result with backendMs and graph (the latest, if any). */
    step(v, w) {
      const r = this.odometry.step(v, w);
      r.outputs = r.outputs.map((o) => this.drift.add(o));
      this.track.addTruth(r.truth);
      let backendMs = 0;
      let graph = null;
      for (const out of r.outputs) {
        this.track.addOutput(out);
        if (this.backend) {
          const b = this.backend.add(out);
          this.track.addBackend(out.index, b);
          backendMs += b.ms;
          graph = b.graph || graph;
        }
      }
      return Object.assign(r, { backendMs, graph });
    }

    errors() {
      return this.track.errors();
    }
  }

  return {
    SIM_BACKEND_PARAMS, sceneBackendParams,
    Odometry, Drift, Backend, Track, MapThinner, Pipeline,
    readSensors, qrot, compose, inverse, apply, yawPose, align4, ODOMETRY_PRESETS, MAP_VOXEL_M, START_SEC,
  };
});
