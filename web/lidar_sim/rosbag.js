// A run of the simulator as a ROS 2 bag: one MCAP file (rosbag2's storage format) with the
// topics a Livox Mid-360 driver (livox_ros_driver2, PointCloud2 output) records, plus the
// ground truth and RKO-LIO's estimate, so `ros2 bag play` feeds any ROS 2 LiDAR(-inertial) SLAM
// exactly what the in-page odometry got:
//
//   /livox/lidar        sensor_msgs/msg/PointCloud2  livox_frame, every 0.1 s frame, the driver's
//                                                     point layout (x y z intensity tag line
//                                                     timestamp), stamped at its first point
//   /livox/imu          sensor_msgs/msg/Imu          livox_frame, 200 Hz, acceleration in g as the
//                                                     Mid-360's driver publishes it
//   /ground_truth/pose  geometry_msgs/msg/PoseStamped world, the sensor's exact pose at every IMU
//                                                     sample (z up)
//   /rko_lio/pose       geometry_msgs/msg/PoseStamped odom, the in-page RKO-LIO estimate, or
//   /estimator/pose     your own estimator's (bridge.js), when that ran instead
//
// plus an MCAP metadata record `rne_lidar_sim` with the scenario. Messages are in log-time order
// (a cloud is logged when its frame ends), unchunked and uncompressed, with no summary section:
// MCAP readers, rosbag2's included, scan such a file from the start.
//
// No DOM: the odometry worker records, and the test runs it under Node.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimBag = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  // The simulator's clock starts at this absolute time (s): sensor/src/lib.rs START_SEC.
  const START_SEC = 1700000000;
  const START_NS = BigInt(START_SEC) * 1000000000n;
  const FRAME_NS = 100000000n;
  const enc = new TextEncoder();

  // --- a growable little-endian byte buffer -------------------------------------------------------
  class Bytes {
    constructor(capacity = 256) {
      this.buf = new Uint8Array(capacity);
      this.view = new DataView(this.buf.buffer);
      this.n = 0;
    }
    reserve(k) {
      if (this.n + k <= this.buf.length) return;
      let cap = this.buf.length * 2;
      while (cap < this.n + k) cap *= 2;
      const next = new Uint8Array(cap);
      next.set(this.buf.subarray(0, this.n));
      this.buf = next;
      this.view = new DataView(next.buffer);
    }
    u8(v) { this.reserve(1); this.buf[this.n++] = v; }
    u16(v) { this.reserve(2); this.view.setUint16(this.n, v, true); this.n += 2; }
    u32(v) { this.reserve(4); this.view.setUint32(this.n, v, true); this.n += 4; }
    i32(v) { this.reserve(4); this.view.setInt32(this.n, v, true); this.n += 4; }
    u64(v) { this.reserve(8); this.view.setBigUint64(this.n, BigInt(v), true); this.n += 8; }
    f64(v) { this.reserve(8); this.view.setFloat64(this.n, v, true); this.n += 8; }
    raw(bytes) { this.reserve(bytes.length); this.buf.set(bytes, this.n); this.n += bytes.length; }
    bytes() { return this.buf.slice(0, this.n); }
  }

  // --- CDR (XCDR1, little endian), as ROS 2's rmw serializes ---------------------------------------
  class Cdr extends Bytes {
    constructor(capacity) {
      super(capacity);
      this.raw(Uint8Array.of(0, 1, 0, 0)); // encapsulation: CDR_LE
    }
    /** Pads to a multiple of `k` from the end of the encapsulation header. */
    align(k) {
      const pad = (k - ((this.n - 4) % k)) % k;
      for (let i = 0; i < pad; i++) this.u8(0);
    }
    a32(v) { this.align(4); this.u32(v); }
    ai32(v) { this.align(4); this.i32(v); }
    af64(v) { this.align(8); this.f64(v); }
    string(s) {
      const b = enc.encode(s);
      this.a32(b.length + 1);
      this.raw(b);
      this.u8(0);
    }
    header(stampNs, frameId) {
      const ns = BigInt(stampNs);
      this.ai32(Number(ns / 1000000000n));
      this.a32(Number(ns % 1000000000n));
      this.string(frameId);
    }
    pose(p) { for (const v of p) this.af64(v); } // x y z, then qx qy qz qw: geometry_msgs/Pose
  }

  /** sensor_msgs/msg/PointCloud2 of one unorganized cloud. */
  function pointCloud2(stampNs, frameId, fields, pointStep, data) {
    const c = new Cdr(data.length + 256);
    c.header(stampNs, frameId);
    const width = data.length / pointStep;
    c.a32(1); // height
    c.a32(width);
    c.a32(fields.length);
    for (const f of fields) {
      c.string(f.name);
      c.a32(f.offset);
      c.u8(f.datatype);
      c.a32(f.count);
    }
    c.u8(0); // is_bigendian
    c.a32(pointStep);
    c.a32(pointStep * width); // row_step
    c.a32(data.length);
    c.raw(data);
    c.u8(1); // is_dense
    return c.bytes();
  }

  /** sensor_msgs/msg/Imu without an orientation (covariance[0] = -1, as REP 145 says). */
  function imu(stampNs, frameId, gyro, accel) {
    const c = new Cdr(400);
    c.header(stampNs, frameId);
    for (const v of [0, 0, 0, 1]) c.af64(v);
    for (let i = 0; i < 9; i++) c.af64(i === 0 ? -1 : 0);
    for (const v of gyro) c.af64(v);
    for (let i = 0; i < 9; i++) c.af64(0);
    for (const v of accel) c.af64(v);
    for (let i = 0; i < 9; i++) c.af64(0);
    return c.bytes();
  }

  /** geometry_msgs/msg/PoseStamped of [x y z qx qy qz qw]. */
  function poseStamped(stampNs, frameId, pose) {
    const c = new Cdr(128);
    c.header(stampNs, frameId);
    c.pose(pose);
    return c.bytes();
  }

  // --- message definitions (ros2msg, dependencies after a line of '=') ------------------------------
  const SEP = '\n' + '='.repeat(80) + '\n';
  const HEADER = 'MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id' +
    SEP + 'MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec';
  const QUATERNION = 'MSG: geometry_msgs/Quaternion\nfloat64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1';
  const SCHEMAS = {
    'sensor_msgs/msg/PointCloud2': 'std_msgs/Header header\nuint32 height\nuint32 width\nPointField[] fields\n' +
      'bool is_bigendian\nuint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense' + SEP + HEADER + SEP +
      'MSG: sensor_msgs/PointField\nuint8 INT8 = 1\nuint8 UINT8 = 2\nuint8 INT16 = 3\nuint8 UINT16 = 4\n' +
      'uint8 INT32 = 5\nuint8 UINT32 = 6\nuint8 FLOAT32 = 7\nuint8 FLOAT64 = 8\n' +
      'string name\nuint32 offset\nuint8 datatype\nuint32 count',
    'sensor_msgs/msg/Imu': 'std_msgs/Header header\ngeometry_msgs/Quaternion orientation\n' +
      'float64[9] orientation_covariance\ngeometry_msgs/Vector3 angular_velocity\n' +
      'float64[9] angular_velocity_covariance\ngeometry_msgs/Vector3 linear_acceleration\n' +
      'float64[9] linear_acceleration_covariance' + SEP + HEADER + SEP + QUATERNION + SEP +
      'MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z',
    'geometry_msgs/msg/PoseStamped': 'std_msgs/Header header\ngeometry_msgs/Pose pose' + SEP + HEADER + SEP +
      'MSG: geometry_msgs/Pose\nPoint position\nQuaternion orientation' + SEP +
      'MSG: geometry_msgs/Point\nfloat64 x\nfloat64 y\nfloat64 z' + SEP + QUATERNION,
  };

  // --- MCAP -----------------------------------------------------------------------------------------
  const MAGIC = Uint8Array.of(0x89, 0x4d, 0x43, 0x41, 0x50, 0x30, 0x0d, 0x0a);
  const OP = { header: 0x01, footer: 0x02, schema: 0x03, channel: 0x04, message: 0x05, metadata: 0x0c, dataEnd: 0x0f };

  /** An MCAP file written record by record into a list of byte arrays. */
  class McapWriter {
    constructor(profile, library) {
      this.parts = [MAGIC];
      this.bytes = MAGIC.length;
      this.schemas = new Map();
      this.channels = 0;
      this.sequence = new Map();
      this.record(OP.header, (b) => { str(b, profile); str(b, library); });
    }
    record(op, fill) {
      const body = new Bytes(64);
      fill(body);
      const head = new Bytes(9);
      head.u8(op);
      head.u64(body.n);
      this.push(head.bytes());
      this.push(body.bytes());
    }
    push(bytes) {
      this.parts.push(bytes);
      this.bytes += bytes.length;
    }
    /** The id of a ros2msg schema, written on first use. */
    schema(name) {
      if (!this.schemas.has(name)) {
        const id = this.schemas.size + 1;
        const text = enc.encode(SCHEMAS[name]);
        this.record(OP.schema, (b) => { b.u16(id); str(b, name); str(b, 'ros2msg'); b.u32(text.length); b.raw(text); });
        this.schemas.set(name, id);
      }
      return this.schemas.get(name);
    }
    channel(topic, type) {
      const id = ++this.channels;
      const schemaId = this.schema(type);
      this.record(OP.channel, (b) => { b.u16(id); b.u16(schemaId); str(b, topic); str(b, 'cdr'); map(b, {}); });
      this.sequence.set(id, 0);
      return id;
    }
    /** A message on `channel` logged at `logNs`; the payload is not copied. */
    message(channel, logNs, data) {
      const seq = this.sequence.get(channel);
      this.sequence.set(channel, seq + 1);
      const head = new Bytes(31);
      head.u8(OP.message);
      head.u64(22 + data.length);
      head.u16(channel);
      head.u32(seq);
      head.u64(logNs);
      head.u64(logNs); // publish time
      this.push(head.bytes());
      this.push(data);
    }
    metadata(name, entries) {
      this.record(OP.metadata, (b) => { str(b, name); map(b, entries); });
    }
    /** The finished file's parts (this writer takes no more records). */
    finish() {
      this.record(OP.dataEnd, (b) => b.u32(0));
      this.record(OP.footer, (b) => { b.u64(0); b.u64(0); b.u32(0); });
      this.push(MAGIC);
      return this.parts;
    }
  }
  function str(b, s) {
    const bytes = enc.encode(s);
    b.u32(bytes.length);
    b.raw(bytes);
  }
  function map(b, entries) {
    const body = new Bytes(64);
    for (const [k, v] of Object.entries(entries)) { str(body, k); str(body, v); }
    b.u32(body.n);
    b.raw(body.bytes());
  }

  // --- the recorder -----------------------------------------------------------------------------
  const TOPICS = {
    lidar: ['/livox/lidar', 'sensor_msgs/msg/PointCloud2'],
    imu: ['/livox/imu', 'sensor_msgs/msg/Imu'],
    truth: ['/ground_truth/pose', 'geometry_msgs/msg/PoseStamped'],
    estimate: ['/rko_lio/pose', 'geometry_msgs/msg/PoseStamped'],
  };

  /**
   * Records a run frame by frame into an MCAP file as it goes (the messages are encoded once and
   * kept). `info`: anything to keep in the `rne_lidar_sim` metadata record. Recording stops at
   * `maxBytes`; `full` says so. `estimator`: the name of your own estimator, null for RKO-LIO.
   */
  class BagRecorder {
    constructor({ info = {}, fields, maxBytes = 1.5e9, estimator = null }) {
      this.estimator = estimator;
      this.fields = typeof fields === 'string' ? JSON.parse(fields) : fields;
      this.pointStep = Math.max(...this.fields.map((f) => f.offset + (f.datatype === 8 ? 8 : f.datatype <= 2 ? 1 : f.datatype <= 4 ? 2 : 4) * f.count));
      this.info = info;
      this.maxBytes = maxBytes;
      this.mcap = new McapWriter('ros2', 'RobotNativeEngine web/lidar_sim');
      this.channels = {};
      for (const [key, [topic, type]] of Object.entries(TOPICS)) {
        this.channels[key] = this.mcap.channel(key === 'estimate' && estimator ? '/estimator/pose' : topic, type);
      }
      this.frames = 0;
      this.counts = { lidar: 0, imu: 0, truth: 0, estimate: 0 };
      this.full = false;
      this.finished = null;
      this.lastLogNs = 0n;
    }

    get bytes() { return this.mcap.bytes; }

    /**
     * One 0.1 s frame as LidarSim returns it: `stampNs` (BigInt or number, absolute), `cloud`
     * (bytes in the fields' layout), `imu` (8 numbers a sample: sec, nsec, acceleration in g,
     * angular velocity in rad/s), `truth` (8 a sample: seconds since the start, x y z, qx qy qz
     * qw). False once the recording is full.
     */
    addFrame({ stampNs, cloud, imu: imuRows, truth }) {
      if (this.full || this.finished) return false;
      if (this.bytes + cloud.length + 400 * (imuRows.length / 8) > this.maxBytes) {
        this.full = true;
        return false;
      }
      const c = this.channels;
      const n = Math.min(imuRows.length, truth.length) / 8;
      for (let i = 0; i < n; i++) {
        const r = imuRows.subarray ? imuRows.subarray(i * 8, i * 8 + 8) : imuRows.slice(i * 8, i * 8 + 8);
        const t = BigInt(r[0]) * 1000000000n + BigInt(r[1]);
        this.log(c.imu, t, imu(t, 'livox_frame', [r[5], r[6], r[7]], [r[2], r[3], r[4]]));
        this.counts.imu++;
        const g = truth.subarray ? truth.subarray(i * 8, i * 8 + 8) : truth.slice(i * 8, i * 8 + 8);
        const tg = START_NS + BigInt(Math.round(g[0] * 1e9));
        this.log(c.truth, tg, poseStamped(tg, 'world', Array.from(g.subarray ? g.subarray(1, 8) : g.slice(1, 8))));
        this.counts.truth++;
      }
      const stamp = BigInt(stampNs);
      // The driver publishes a frame once it is complete.
      this.log(c.lidar, stamp + FRAME_NS, pointCloud2(stamp, 'livox_frame', this.fields, this.pointStep, cloud));
      this.counts.lidar++;
      this.frames++;
      return true;
    }

    /** An odometry output: `t` seconds since the start, pose [x y z qx qy qz qw] in its map. */
    addEstimate(t, pose) {
      if (this.full || this.finished) return;
      const stamp = START_NS + BigInt(Math.round(t * 1e6)) * 1000n;
      this.log(this.channels.estimate, this.lastLogNs, poseStamped(stamp, 'odom', pose));
      this.counts.estimate++;
    }

    log(channel, logNs, data) {
      if (logNs > this.lastLogNs) this.lastLogNs = logNs;
      this.mcap.message(channel, logNs, data);
    }

    /** The MCAP file as byte-array parts; ends the recording. */
    finish() {
      if (!this.finished) {
        const meta = {
          notes: `Exactly what ${this.estimator ? 'the estimator' : 'the in-page RKO-LIO'} got. /livox/imu acceleration is in g (as the Mid-360 driver publishes it); IMU and LiDAR share livox_frame (extrinsics identity). /ground_truth/pose is the sensor in the z-up world; ${this.estimator ? '/estimator/pose is in the estimator\'s own map' : '/rko_lio/pose is in RKO-LIO\'s gravity-levelled map'}.`,
          estimator: this.estimator || 'RKO-LIO',
          frames: String(this.frames),
          truncated: String(this.full),
        };
        for (const [k, v] of Object.entries(this.info)) meta[k] = typeof v === 'string' ? v : JSON.stringify(v);
        this.mcap.metadata('rne_lidar_sim', meta);
        this.finished = this.mcap.finish();
      }
      return this.finished;
    }
  }

  return { BagRecorder, McapWriter, Cdr, pointCloud2, imu, poseStamped, SCHEMAS, TOPICS, START_SEC };
});
