// A run of the simulator as a dataset in the EuRoC MAV (ASL) layout, so any
// VIO or SLAM system that reads EuRoC can run on exactly what the in-page
// estimator got, against exact ground truth:
//
//   mav0/cam0/data.csv, mav0/cam0/data/<t_ns>.png, mav0/cam0/sensor.yaml
//   mav0/imu0/data.csv, mav0/imu0/sensor.yaml
//   mav0/state_groundtruth_estimate0/data.csv, .../sensor.yaml
//   groundtruth_cam0_tum.txt, visloc_cam0_tum.txt   (for evo and the like)
//   rne_vio_sim.json                                 (settings and true rig)
//
// Packed as an uncompressed ZIP (the PNGs are compressed already). No DOM
// here: the test runs it under Node.

// ---------------------------------------------------------------- CRC, PNG

const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    t[n] = c >>> 0;
  }
  return t;
})();

/** CRC-32 (ISO-HDLC, as ZIP and PNG use) of `bytes`, continuing from `crc`. */
export function crc32(bytes, crc = 0) {
  let c = ~crc >>> 0;
  for (let i = 0; i < bytes.length; i++) c = CRC_TABLE[(c ^ bytes[i]) & 0xff] ^ (c >>> 8);
  return ~c >>> 0;
}

function adler32(bytes) {
  let a = 1, b = 0;
  for (let i = 0; i < bytes.length; ) {
    const end = Math.min(bytes.length, i + 5552);
    for (; i < end; i++) { a += bytes[i]; b += a; }
    a %= 65521;
    b %= 65521;
  }
  return ((b << 16) | a) >>> 0;
}

/** zlib-wrapped deflate of `bytes`: CompressionStream where there is one,
 * else stored (uncompressed) deflate blocks, which every reader accepts. */
export async function zlib(bytes) {
  if (typeof CompressionStream === "function") {
    const out = new Response(new Blob([bytes]).stream().pipeThrough(new CompressionStream("deflate")));
    return new Uint8Array(await out.arrayBuffer());
  }
  const blocks = Math.max(1, Math.ceil(bytes.length / 65535));
  const out = new Uint8Array(2 + bytes.length + 5 * blocks + 4);
  out[0] = 0x78; out[1] = 0x01;
  let o = 2;
  for (let b = 0; b < blocks; b++) {
    const s = b * 65535, n = Math.min(65535, bytes.length - s);
    out[o++] = b === blocks - 1 ? 1 : 0;
    out[o++] = n & 0xff; out[o++] = n >>> 8;
    out[o++] = ~n & 0xff; out[o++] = (~n >>> 8) & 0xff;
    out.set(bytes.subarray(s, s + n), o);
    o += n;
  }
  new DataView(out.buffer).setUint32(o, adler32(bytes));
  return out;
}

/** An 8-bit greyscale PNG of a `width` × `height` row-major image. */
export async function pngGray(width, height, gray) {
  // Each row: filter type 0 (none), then its pixels.
  const raw = new Uint8Array((width + 1) * height);
  for (let y = 0; y < height; y++) raw.set(gray.subarray(y * width, (y + 1) * width), y * (width + 1) + 1);
  const idat = await zlib(raw);
  const chunk = (type, data) => {
    const c = new Uint8Array(12 + data.length), v = new DataView(c.buffer);
    v.setUint32(0, data.length);
    for (let i = 0; i < 4; i++) c[4 + i] = type.charCodeAt(i);
    c.set(data, 8);
    v.setUint32(8 + data.length, crc32(c.subarray(4, 8 + data.length)));
    return c;
  };
  const ihdr = new Uint8Array(13), h = new DataView(ihdr.buffer);
  h.setUint32(0, width);
  h.setUint32(4, height);
  ihdr[8] = 8; // bit depth
  ihdr[9] = 0; // greyscale
  const parts = [Uint8Array.of(0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a), chunk("IHDR", ihdr), chunk("IDAT", idat), chunk("IEND", new Uint8Array(0))];
  return concat(parts);
}

function concat(parts) {
  const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
  let o = 0;
  for (const p of parts) { out.set(p, o); o += p.length; }
  return out;
}

// ---------------------------------------------------------------- ZIP

/** ZIP's limits without ZIP64. */
export const ZIP_MAX_ENTRIES = 65535;
export const ZIP_MAX_BYTES = 0xffffffff;

/** Stored (uncompressed) ZIP of `entries` ({ name, data: Uint8Array }), as a
 * list of byte arrays to concatenate (a Blob takes them as they are). Every
 * entry is dated 1980-01-01, so the same run gives the same bytes. */
export function zipStore(entries) {
  if (entries.length > ZIP_MAX_ENTRIES) throw new Error(`a ZIP without ZIP64 holds ${ZIP_MAX_ENTRIES} files, not ${entries.length}`);
  const enc = new TextEncoder();
  const parts = [], central = [];
  let offset = 0;
  const DOS_DATE = (0 << 9) | (1 << 5) | 1; // 1980-01-01
  for (const e of entries) {
    const name = enc.encode(e.name), crc = crc32(e.data), size = e.data.length;
    const head = new Uint8Array(30 + name.length), v = new DataView(head.buffer);
    v.setUint32(0, 0x04034b50, true);
    v.setUint16(4, 20, true); // version needed
    v.setUint16(6, 0x0800, true); // UTF-8 names
    v.setUint16(8, 0, true); // stored
    v.setUint16(10, 0, true);
    v.setUint16(12, DOS_DATE, true);
    v.setUint32(14, crc, true);
    v.setUint32(18, size, true);
    v.setUint32(22, size, true);
    v.setUint16(26, name.length, true);
    head.set(name, 30);
    const cd = new Uint8Array(46 + name.length), c = new DataView(cd.buffer);
    c.setUint32(0, 0x02014b50, true);
    c.setUint16(4, 20, true);
    c.setUint16(6, 20, true);
    c.setUint16(8, 0x0800, true);
    c.setUint16(10, 0, true);
    c.setUint16(12, 0, true);
    c.setUint16(14, DOS_DATE, true);
    c.setUint32(16, crc, true);
    c.setUint32(20, size, true);
    c.setUint32(24, size, true);
    c.setUint16(28, name.length, true);
    c.setUint32(42, offset, true);
    cd.set(name, 46);
    parts.push(head, e.data);
    central.push(cd);
    offset += head.length + size;
    if (offset > ZIP_MAX_BYTES) throw new Error("the dataset is over 4 GB, more than a ZIP without ZIP64 holds");
  }
  const cdSize = central.reduce((n, p) => n + p.length, 0);
  const end = new Uint8Array(22), v = new DataView(end.buffer);
  v.setUint32(0, 0x06054b50, true);
  v.setUint16(8, entries.length, true);
  v.setUint16(10, entries.length, true);
  v.setUint32(12, cdSize, true);
  v.setUint32(16, offset, true);
  return [...parts, ...central, end];
}

// ---------------------------------------------------------------- rotations

/** [w, x, y, z] of a row-major rotation matrix, w ≥ 0. */
export function quatFromMat(R) {
  const [a, b, c, d, e, f, g, h, i] = R;
  const tr = a + e + i;
  let q;
  if (tr > 0) {
    const s = 2 * Math.sqrt(1 + tr);
    q = [s / 4, (h - f) / s, (c - g) / s, (d - b) / s];
  } else if (a > e && a > i) {
    const s = 2 * Math.sqrt(1 + a - e - i);
    q = [(h - f) / s, s / 4, (b + d) / s, (c + g) / s];
  } else if (e > i) {
    const s = 2 * Math.sqrt(1 + e - a - i);
    q = [(c - g) / s, (b + d) / s, s / 4, (f + h) / s];
  } else {
    const s = 2 * Math.sqrt(1 + i - a - e);
    q = [(d - b) / s, (c + g) / s, (f + h) / s, s / 4];
  }
  const n = Math.hypot(...q) * (q[0] < 0 ? -1 : 1);
  return q.map((v) => v / n);
}

/** Row-major 4 × 4 of a [qw, qx, qy, qz, tx, ty, tz] pose. */
function poseMatrix([w, x, y, z, tx, ty, tz]) {
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), tx,
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), ty,
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y), tz,
    0, 0, 0, 1,
  ];
}

// ---------------------------------------------------------------- recorder

const num = (v) => (Object.is(v, -0) ? 0 : +v.toPrecision(12));
const yamlList = (v) => `[${v.map(num).join(", ")}]`;
const tumLine = (tNs, p, q) => `${(tNs / 1e9).toFixed(9)} ${p.map(num).join(" ")} ${num(q[1])} ${num(q[2])} ${num(q[3])} ${num(q[0])}`;

/**
 * Collects one run while it plays and writes it as a EuRoC dataset.
 *
 * - `addImu` takes the readings exactly as the VIO gets them (stamps on the
 *   IMU's clock, so a camera-IMU offset stays in the data).
 * - `addFrame` takes each grey frame the VIO gets, with its stamp; dropped
 *   frames are not there, as they are not for the VIO.
 * - `addTruth` takes the IMU body's true state on the camera's clock.
 * - `addEstimate` takes the in-page estimator's camera pose, for comparison.
 */
export class EurocRecorder {
  /** `rig`: what the VIO is told ({ width, height, fx, fy, cx, cy,
   * distortion, imuFromCamera, imuRateHz, frameRateHz, accelNoise, ... }).
   * `info`: anything to keep beside it in rne_vio_sim.json. `estimator`: the
   * name of your own estimator (bridge.js), null for visloc-rs. Recording stops
   * at `maxFrames` or `maxBytes` of raw frames; `full` says so. */
  constructor({ rig, info = {}, estimator = null, maxFrames = 20000, maxBytes = 1.5e9 }) {
    this.rig = rig;
    this.estimator = estimator;
    this.info = info;
    this.maxFrames = Math.min(maxFrames, ZIP_MAX_ENTRIES - 16);
    this.maxBytes = maxBytes;
    this.imu = [];
    this.frames = []; // { t, gray }
    this.truth = [];
    this.truthCam = [];
    this.estimate = [];
    this.bytes = 0;
    this.full = false;
  }

  /** [t_ns, gx, gy, gz, ax, ay, az] (rad/s, m/s², IMU frame). */
  addImu(row) {
    if (!this.full) this.imu.push(row);
  }

  /** A grey frame stamped `tNs`; false once the recording is full. */
  addFrame(tNs, gray) {
    if (this.full) return false;
    if (this.frames.length >= this.maxFrames || this.bytes + gray.length > this.maxBytes) {
      this.full = true;
      return false;
    }
    this.frames.push({ t: tNs, gray });
    this.bytes += gray.length;
    return true;
  }

  /** The IMU body's state at `tNs`: position p and velocity v (world, m and
   * m/s), R_world_imu (row-major), true biases bg (rad/s) and ba (m/s²). */
  addTruth(tNs, p, R, v, bg, ba) {
    if (!this.full) this.truth.push([tNs, ...p, ...quatFromMat(R), ...v, ...bg, ...ba]);
  }

  /** The camera's true pose (R_world_cam) at a frame stamped `tNs`. */
  addTruthCam(tNs, p, R) {
    if (!this.full) this.truthCam.push(tumLine(tNs, p, quatFromMat(R)));
  }

  /** The estimator's camera pose at a frame: [qw, qx, qy, qz, x, y, z]. */
  addEstimate(tNs, pose) {
    if (!this.full) this.estimate.push(tumLine(tNs, pose.slice(4, 7), pose.slice(0, 4)));
  }

  /** The dataset's files, the frames encoded as PNG. `progress(done, total)`
   * is called as frames are encoded. */
  async files(progress = () => {}) {
    const enc = new TextEncoder(), text = (name, s) => ({ name, data: enc.encode(s) });
    const r = this.rig, out = [];
    // A snapshot: the run may go on while the frames are encoded.
    const frames = this.frames.slice(), imu = this.imu.slice(), truth = this.truth.slice();
    const truthCam = this.truthCam.slice(), estimate = this.estimate.slice();
    const imuCsv = ["#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]"];
    for (const [t, ...v] of imu) imuCsv.push(`${Math.round(t)},${v.map(num).join(",")}`);
    const gtCsv = ["#timestamp, p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z [], v_RS_R_x [m s^-1], v_RS_R_y [m s^-1], v_RS_R_z [m s^-1], b_w_RS_S_x [rad s^-1], b_w_RS_S_y [rad s^-1], b_w_RS_S_z [rad s^-1], b_a_RS_S_x [m s^-2], b_a_RS_S_y [m s^-2], b_a_RS_S_z [m s^-2]"];
    for (const [t, ...v] of truth) gtCsv.push(`${Math.round(t)},${v.map(num).join(",")}`);
    const camCsv = ["#timestamp [ns],filename"];
    for (const f of frames) camCsv.push(`${Math.round(f.t)},${Math.round(f.t)}.png`);

    out.push(text("mav0/cam0/data.csv", camCsv.join("\n") + "\n"));
    out.push(text("mav0/cam0/sensor.yaml", [
      "# The calibration the in-page VIO was told (errors included). The true",
      "# one is in rne_vio_sim.json.",
      "sensor_type: camera",
      "comment: RobotNativeEngine vio_sim synthetic camera",
      "T_BS:",
      "  cols: 4",
      "  rows: 4",
      `  data: ${yamlList(poseMatrix(r.imuFromCamera))}`,
      `rate_hz: ${num(r.frameRateHz)}`,
      `resolution: [${r.width}, ${r.height}]`,
      "camera_model: pinhole",
      `intrinsics: ${yamlList([r.fx, r.fy, r.cx, r.cy])}`,
      "distortion_model: radial-tangential",
      `distortion_coefficients: ${yamlList(r.distortion)}`,
      "",
    ].join("\n")));
    out.push(text("mav0/imu0/data.csv", imuCsv.join("\n") + "\n"));
    out.push(text("mav0/imu0/sensor.yaml", [
      "# Noise densities and bias random walks as the in-page VIO was told.",
      "sensor_type: imu",
      "comment: RobotNativeEngine vio_sim synthetic IMU",
      "T_BS:",
      "  cols: 4",
      "  rows: 4",
      "  data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]",
      `rate_hz: ${num(r.imuRateHz)}`,
      `gyroscope_noise_density: ${num(r.gyroNoise)}`,
      `gyroscope_random_walk: ${num(r.gyroBiasWalk)}`,
      `accelerometer_noise_density: ${num(r.accelNoise)}`,
      `accelerometer_random_walk: ${num(r.accelBiasWalk)}`,
      "",
    ].join("\n")));
    out.push(text("mav0/state_groundtruth_estimate0/data.csv", gtCsv.join("\n") + "\n"));
    out.push(text("mav0/state_groundtruth_estimate0/sensor.yaml", [
      "# Exact: the IMU body's simulated state, world z up, stamped on the camera's clock.",
      "sensor_type: visual-inertial",
      "comment: RobotNativeEngine vio_sim ground truth",
      "T_BS:",
      "  cols: 4",
      "  rows: 4",
      "  data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]",
      "",
    ].join("\n")));
    out.push(text("groundtruth_cam0_tum.txt", "# timestamp tx ty tz qx qy qz qw (cam0 in the world, at each frame)\n" + truthCam.join("\n") + "\n"));
    const own = this.estimator?.replace(/\s+/g, " "); // it goes into a comment line
    out.push(text(own == null ? "visloc_cam0_tum.txt" : "estimator_cam0_tum.txt", `# timestamp tx ty tz qx qy qz qw (${own ?? "visloc-rs"}'s cam0 estimate in its own world frame)\n` + estimate.join("\n") + "\n"));
    out.push(text("rne_vio_sim.json", JSON.stringify({
      format: "EuRoC MAV (ASL) layout",
      notes: [
        "cam0 and imu0 hold exactly what the estimator got: same stamps, same pixels, same readings.",
        "Ground truth is exact and on the camera's clock; the IMU's stamps carry the scenario's camera-IMU offset.",
        "Dropped frames are missing from cam0, as they were for the VIO; their IMU readings are there.",
      ],
      frames: frames.length,
      imu: imu.length,
      truncated: this.full,
      estimator: this.estimator ?? "visloc-rs",
      toldRig: r,
      ...this.info,
    }, null, 2) + "\n"));
    for (let i = 0; i < frames.length; i++) {
      const f = frames[i];
      out.push({ name: `mav0/cam0/data/${Math.round(f.t)}.png`, data: await pngGray(r.width, r.height, f.gray) });
      if (i % 20 === 0) progress(i, frames.length);
    }
    progress(frames.length, frames.length);
    return out;
  }

  /** The dataset as ZIP parts (see `zipStore`). */
  async zip(progress) {
    return zipStore(await this.files(progress));
  }
}
