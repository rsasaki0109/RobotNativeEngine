// How the view looks: daylight and sky outdoors, ceiling light indoors, shadows, reflections, and
// a finish (gloss, metal; surface.js for their grain) for the bundled models' materials. Only drawing: the LiDAR sees the
// model file as it is (gltf.js), so nothing here changes a run.
import * as THREE from './vendor/three.js';
import { addSurface, showLamps, showSurfaces } from './surface.js';

// Finishes by material name, for the models in models/ (their files have one gloss for all).
// [pattern, roughness, metalness]; the first match counts.
const FINISHES = [
  [/glass|glazing|atrium/i, 0.06, 0],
  [/photovoltaic|display/i, 0.12, 0],
  [/car paint|coachwork/i, 0.24, 0.1],
  [/lens|headlamp|diffuser|lamp/i, 0.3, 0],
  [/aluminium|galvani[sz]ed|zinc|brushed/i, 0.38, 0.85],
  [/steel|extrusion/i, 0.45, 0.6],
  [/shrink wrap/i, 0.25, 0],
  [/power floated|trowelled/i, 0.42, 0],
  [/linoleum|enamel|safety|fire red|rack|laminate|powder coat|abs|signs|plates|thermoplastic/i, 0.4, 0],
  [/oak|cedar/i, 0.5, 0],
];

const DAY = { zenith: 0x4a7fb5, horizon: 0xc9d8e2, ground: 0x7f8a80 };
// What the daylight's shade is lit by: the sky and what the ground throws back, so less blue.
const SHADE = { zenith: 0x93a5b8, horizon: 0xd8dad8, ground: 0x8d8a80 };
const DARK = 0x14171a;

/** A gradient sky with the sun in it, drawn behind everything. */
function skyMesh(sun, colors = DAY) {
  return new THREE.Mesh(new THREE.SphereGeometry(900, 32, 24), new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false, fog: false,
    uniforms: {
      zenith: { value: new THREE.Color(colors.zenith) }, horizon: { value: new THREE.Color(colors.horizon) },
      ground: { value: new THREE.Color(colors.ground) }, sun: { value: sun.clone().normalize() },
    },
    vertexShader: 'varying vec3 d; void main() { d = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: `varying vec3 d; uniform vec3 zenith, horizon, ground, sun;
      void main() {
        vec3 n = normalize(d);
        vec3 c = n.z > 0.0 ? mix(horizon, zenith, pow(n.z, 0.55)) : mix(horizon, ground, min(1.0, -n.z * 6.0));
        float s = max(dot(n, sun), 0.0);
        c += vec3(1.0, 0.92, 0.78) * (0.25 * pow(s, 24.0) + 6.0 * smoothstep(0.9992, 0.9997, s));
        gl_FragColor = vec4(c, 1.0);
        #include <colorspace_fragment>
      }`,
  }));
}

/** What an indoor surface mirrors: pale walls and rows of ceiling light. */
function roomScene() {
  const room = new THREE.Scene();
  const flat = (color, k = 1) => new THREE.MeshBasicMaterial({ color: new THREE.Color(color).multiplyScalar(k), side: THREE.DoubleSide });
  const walls = new THREE.Mesh(new THREE.BoxGeometry(20, 20, 6), flat(0x8f9498, 0.75));
  room.add(walls);
  const floor = new THREE.Mesh(new THREE.BoxGeometry(20, 20, 0.1), flat(0x55585a, 0.6));
  floor.position.z = -2.9;
  room.add(floor);
  for (let i = -2; i <= 2; i++) {
    const strip = new THREE.Mesh(new THREE.BoxGeometry(14, 0.7, 0.1), flat(0xfff4e2, 9));
    strip.position.set(0, i * 3.6, 2.9);
    room.add(strip);
  }
  return room;
}

export class Look {
  constructor(renderer, scene) {
    this.renderer = renderer;
    this.scene = scene;
    this.rich = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    // The world stands still: its shadows are drawn when it changes, not every frame.
    renderer.shadowMap.autoUpdate = false;
    this.fill = new THREE.HemisphereLight(0xdde6ee, 0x2a2622, 1.6);
    this.sun = new THREE.DirectionalLight(0xffffff, 1.4);
    this.sun.shadow.bias = -0.0004;
    this.sun.shadow.normalBias = 0.04;
    this.sun.shadow.mapSize.set(4096, 4096);
    scene.add(this.fill, this.sun, this.sun.target);
    this.environments = {};
    this.sky = null;
    this.world = null;
  }

  environment(outdoor) {
    const key = outdoor ? 'day' : 'room';
    if (!this.environments[key]) {
      const maker = new THREE.PMREMGenerator(this.renderer);
      const from = outdoor ? new THREE.Scene().add(skyMesh(new THREE.Vector3(0.45, -0.5, 0.75), SHADE)) : roomScene();
      this.environments[key] = maker.fromScene(from, 0.02, 0.1, 1000).texture;
      maker.dispose();
    }
    return this.environments[key];
  }

  /** Lights a scene of scenes.js; `detailed` when a model is drawn rather than the boxes. */
  light(world, detailed) {
    this.world = world;
    this.detailed = detailed;
    const rich = this.rich && detailed;
    const outdoor = !!world.outdoor;
    const { renderer, scene, sun, fill } = this;
    renderer.toneMapping = detailed ? THREE.ACESFilmicToneMapping : THREE.NoToneMapping;
    renderer.toneMappingExposure = !outdoor ? 0.68 : world.storey_m ? 0.78 : 0.92;
    scene.environment = rich ? this.environment(outdoor) : null;
    scene.environmentIntensity = outdoor ? 0.8 : 0.6;
    showLamps(rich && world.fittings !== undefined ? world.fittings : -1);
    fill.intensity = !detailed ? 1.6 : rich ? 0.45 : 2.2;
    sun.intensity = !detailed ? 1.4 : outdoor ? 3.0 : 2.0;
    sun.color.set(!detailed ? 0xffffff : outdoor ? 0xfff0d8 : 0xfff6ea);
    // Outdoors a high afternoon sun, indoors nearly from straight above, as the ceiling's light is.
    const [x0, y0, x1, y1] = world.bounds;
    const c = [(x0 + x1) / 2, (y0 + y1) / 2];
    // A storey that is cut open lies in soft light, as under its slab.
    const open = outdoor && !world.storey_m;
    const dir = open ? new THREE.Vector3(0.45, -0.5, 0.75) : new THREE.Vector3(0.16, -0.22, 1);
    sun.shadow.intensity = open ? 0.9 : 0.65;
    sun.shadow.radius = open ? 1.5 : 3;
    dir.normalize();
    const reach = 0.5 * Math.hypot(x1 - x0, y1 - y0) + 8;
    sun.target.position.set(c[0], c[1], 0);
    sun.position.copy(sun.target.position).addScaledVector(dir, reach + 60);
    const cam = sun.shadow.camera;
    cam.left = cam.bottom = -reach;
    cam.right = cam.top = reach;
    cam.near = 1;
    cam.far = 2 * reach + 120;
    cam.updateProjectionMatrix();
    sun.castShadow = rich;
    renderer.shadowMap.enabled = rich;
    this.shadows();
    // The sky and the haze towards the horizon.
    if (this.sky) { scene.remove(this.sky); this.sky.geometry.dispose(); this.sky.material.dispose(); this.sky = null; }
    scene.fog = null;
    scene.background = new THREE.Color(detailed ? DARK : 0x0e1012);
    if (outdoor && detailed) {
      this.sky = skyMesh(dir);
      this.sky.frustumCulled = false;
      this.sky.renderOrder = -10;
      this.sky.position.set(c[0], c[1], 0);
      scene.add(this.sky);
      scene.fog = new THREE.Fog(DAY.horizon, 120, 700);
    }
  }

  /** The world, or what is cut away of it, has changed: draw its shadows again. */
  shadows() { this.renderer.shadowMap.needsUpdate = true; }

  setRich(on) {
    this.rich = on;
    showSurfaces(on);
    if (this.world) this.light(this.world, this.detailed);
  }

  /** Prepares a loaded glTF scene for drawing; `finish` gives the bundled models their gloss. */
  dress(root, finish) {
    root.traverse((o) => {
      if (!o.isMesh) return;
      const mats = [].concat(o.material);
      const clear = mats.every((m) => m.transparent);
      o.castShadow = !clear;
      o.receiveShadow = true;
      for (const m of mats) {
        m.clipShadows = true;
        if (m.map) m.map.anisotropy = 8;
        const f = finish && FINISHES.find(([name]) => name.test(m.name));
        if (f) [, m.roughness, m.metalness] = f;
        if (finish) addSurface(m);
      }
    });
  }
}
