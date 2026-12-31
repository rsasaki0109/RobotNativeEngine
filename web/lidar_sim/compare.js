// The scan beside itself: on the left as the LiDAR would report it, on the right as it does with the
// scan window and the spoofer. Both from the same camera, with nothing of the map, and with the
// scene as faint edges, which hide no point. Only drawing.
import * as THREE from './vendor/three.js';

const PLAIN = { toneMapped: false, fog: false };
const SPOOFED = [1, 0.54, 0.12];
const DOUBTED = [0.66, 0.55, 1];
const REACH = 9;                // of the drawn sector, in metres
const HALF = Math.PI / 6;       // the spoofer acts within this of its direction
const FLAT = 0.25;              // a box no higher is floor, ceiling or curb, whose edges tell nothing

const cloud = () => {
  const points = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ size: 0.055, vertexColors: true, sizeAttenuation: true, ...PLAIN }));
  points.frustumCulled = false;
  return points;
};

/** A colour as on the screen, turned into the linear one that the renderer takes of a point. */
const linear = (c) => c.map((v) => (v <= 0.04045 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4));

export class Compare {
  constructor() {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0c0e12);
    this.sides = [cloud(), cloud()];
    this.edges = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x3a424d, ...PLAIN }));
    this.edges.frustumCulled = false;
    // The LiDAR: a dot on a staff.
    this.lidar = new THREE.Group();
    const white = new THREE.MeshBasicMaterial({ color: 0xffffff, ...PLAIN });
    this.staff = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 1, 8), white);
    this.staff.rotation.x = Math.PI / 2;
    this.lidar.add(new THREE.Mesh(new THREE.SphereGeometry(0.09, 16, 12), white), this.staff);
    // Where the spoofer acts.
    const rim = [];
    for (let i = 0; i < 24; i++) {
      const [a, b] = [i, i + 1].map((k) => HALF * (k / 12 - 1));
      rim.push(0, 0, 0, REACH * Math.cos(a), REACH * Math.sin(a), 0, REACH * Math.cos(b), REACH * Math.sin(b), 0);
    }
    const sector = new THREE.BufferGeometry();
    sector.setAttribute('position', new THREE.BufferAttribute(new Float32Array(rim), 3));
    this.sector = new THREE.Mesh(sector, new THREE.MeshBasicMaterial({ color: 0xff5a30, transparent: true, opacity: 0.2, depthWrite: false, side: THREE.DoubleSide, ...PLAIN }));
    this.scene.add(...this.sides, this.edges, this.lidar, this.sector);
    this.materials = [this.edges.material, ...this.sides.map((s) => s.material)];
  }

  /** Draws the edges of a scene's boxes from now on. */
  setWorld(boxes) {
    const at = [];
    for (const b of boxes) {
      if (b.hidden || b.size[2] < FLAT) continue;
      const [cos, sin] = [Math.cos(b.yaw_rad), Math.sin(b.yaw_rad)];
      const corner = (k) => {
        const [x, y, z] = [0, 1, 2].map((j) => ((k >> j) & 1 ? 0.5 : -0.5) * b.size[j]);
        return [b.center[0] + cos * x - sin * y, b.center[1] + sin * x + cos * y, b.center[2] + z];
      };
      // The corners that differ in one bit share an edge.
      for (let k = 0; k < 8; k++) for (const j of [1, 2, 4]) if (!(k & j)) at.push(...corner(k), ...corner(k | j));
    }
    this.edges.geometry.dispose();
    this.edges.geometry = new THREE.BufferGeometry();
    this.edges.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(at), 3));
    this.clear();
  }

  clear() {
    for (const side of this.sides) this.fill(side, new Float32Array(0), Infinity, () => null);
  }

  /**
   * Shows a frame: `scan` as reported and `plain` as it would be (null: the same), x y z in the world;
   * `spoofed` and `doubted` mark points of `scan` (or null). Leaves out what is at `below` or higher.
   */
  show({ scan, plain, spoofed, doubted }, below, heightColor) {
    const byHeight = (z) => linear(heightColor(z));
    const [fake, doubt] = [linear(SPOOFED), linear(DOUBTED)];
    this.fill(this.sides[0], plain || scan, below, (i, z) => byHeight(z));
    this.fill(this.sides[1], scan, below, (i, z) => (doubted?.[i] ? doubt : spoofed?.[i] ? fake : byHeight(z)));
  }

  fill(side, points, below, colorOf) {
    const at = new Float32Array(points.length);
    const colors = new Float32Array(points.length);
    let n = 0;
    for (let i = 0; i < points.length; i += 3) {
      if (points[i + 2] >= below) continue;
      at.set(points.subarray(i, i + 3), n);
      colors.set(colorOf(i / 3, points[i + 2]), n);
      n += 3;
    }
    side.geometry.setAttribute('position', new THREE.BufferAttribute(at.subarray(0, n), 3));
    side.geometry.setAttribute('color', new THREE.BufferAttribute(colors.subarray(0, n), 3));
  }

  /**
   * Draws both sides into a canvas of `w` by `h` CSS pixels. `pose`: the LiDAR's [x y z qx qy qz qw];
   * `height`: over the floor; `bearing`: the spoofer's direction from straight ahead (rad), or null.
   */
  draw(renderer, camera, w, h, pose, height, bearing) {
    const [x, y, z, qx, qy, qz, qw] = pose;
    this.lidar.position.set(x, y, z);
    this.staff.scale.y = height;
    this.staff.position.z = -height / 2;
    this.sector.position.set(x, y, z - height + 0.03);
    this.sector.rotation.z = Math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)) + (bearing ?? 0);
    const half = Math.floor(w / 2);
    renderer.setScissorTest(true);
    this.sides.forEach((side, k) => {
      this.sides[1 - k].visible = false;
      side.visible = true;
      this.sector.visible = k === 1 && bearing !== null;
      renderer.setViewport(k * half, 0, half, h);
      renderer.setScissor(k * half, 0, half, h);
      renderer.render(this.scene, camera);
    });
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, w, h);
  }
}
