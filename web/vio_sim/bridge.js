// Your own estimator in place of visloc-rs: what the page tells it about the camera and the IMU, and
// a session that takes worker.js's steps (protocol: web/bridge/README.md). The ground truth is never
// sent, nor that the calibration told is off when the scenario says so. No DOM.
import "./bridge_client.js";

const { BridgeClient, encodeMessage, readPose } = globalThis.RneBridgeClient;
const KIND_CAMERA_IMU = 2;

/** The start message's sensors, from the rig the VIO is told (sim.js believedRig). */
export function sensorsOf(rig) {
  const [w, x, y, z, ...t] = rig.imuFromCamera;
  return {
    sim: "vio_sim",
    frame_period_s: 1 / rig.frameRateHz,
    camera: {
      width: rig.width, height: rig.height, fx: rig.fx, fy: rig.fy, cx: rig.cx, cy: rig.cy,
      distortion_model: "plumb_bob", distortion: [...rig.distortion], // k1 k2 p1 p2
    },
    imu: {
      rate_hz: rig.imuRateHz, acceleration_unit: "m/s^2",
      acceleration_noise_density: rig.accelNoise, angular_velocity_noise_density: rig.gyroNoise,
      acceleration_bias_random_walk: rig.accelBiasWalk, angular_velocity_bias_random_walk: rig.gyroBiasWalk,
    },
    camera_to_imu: [...t, x, y, z, w],
  };
}

/** A frame message: a grey image stamped `tNs` and worker.js's IMU rows [t_ns, gyro, accel]. */
export function encodeFrame({ seq, tNs, imu, gray, width }) {
  const samples = [];
  for (let i = 0; i < imu.length; i += 7) {
    samples.push({ ns: BigInt(imu[i]), v: [imu[i + 4], imu[i + 5], imu[i + 6], imu[i + 1], imu[i + 2], imu[i + 3]] });
  }
  return encodeMessage({ kind: KIND_CAMERA_IMU, seq, stampNs: BigInt(tNs), imu: samples, count: gray.length, width, payload: gray });
}

export class BridgeVio {
  constructor(url, rig, WebSocketImpl = WebSocket) {
    this.client = new BridgeClient(url, WebSocketImpl);
    this.rig = rig;
    this.seq = 0;
    this.tracking = false;
  }

  /** Connects; resolves to the estimator's name. */
  async start() {
    await this.client.start(sensorsOf(this.rig));
    return this.client.name;
  }

  /** One frame. Returns { status: "init" (no pose yet), "track" or "lost", camera: [qw, qx, qy, qz,
   * x, y, z] or null, ms (the round trip) }. */
  async step({ imu, t, gray }) {
    const seq = this.seq++;
    const t0 = performance.now();
    const reply = await this.client.frame(encodeFrame({ seq, tNs: t, imu, gray, width: this.rig.width }));
    const ms = performance.now() - t0;
    const pose = readPose(reply, seq);
    // JSON numbers round today's nanoseconds to 256: allow for it.
    if (pose && reply.stamp_ns != null && !(Math.abs(reply.stamp_ns - t) < 1000)) {
      throw new Error("the estimator's stamp_ns is not the frame's: a pose is the camera's at its own frame");
    }
    if (!pose) return { status: this.tracking ? "lost" : "init", camera: null, ms };
    this.tracking = true;
    return { status: "track", camera: [pose[6], ...pose.slice(3, 6), ...pose.slice(0, 3)], ms };
  }

  close() {
    this.client.close();
  }
}
