// The page: the 3D view (three.js), the robot's map and depth image, and the controls. The
// simulation runs in worker.js; this file only draws what it sends and forwards the controls.
import {
  AmbientLight, ArrowHelper, BoxGeometry, BufferAttribute, BufferGeometry, CapsuleGeometry, Color,
  CylinderGeometry, DirectionalLight, Group, HemisphereLight, Line,
  LineBasicMaterial, Mesh, MeshStandardMaterial, OrbitControls, PCFShadowMap, PerspectiveCamera,
  Plane, Points, PointsMaterial, Raycaster, RingGeometry, MeshBasicMaterial, Scene, SphereGeometry,
  SRGBColorSpace, Vector2, Vector3, WebGLRenderer,
} from './vendor/three.js';

const $ = (id) => document.getElementById(id);

// ---- Language ---------------------------------------------------------------------------------
const JA = {
  back: '← シミュレータ一覧',
  title: '移動マニピュレータ',
  lede: '家具のある部屋で、アーム付きの車輪ロボットが Rapier の物理で動きます。ロボットが知っているのは自分の LiDAR、深度カメラ、ジャイロ、車輪エンコーダから得たことだけです。RNE の 2D SLAM で地図を作り、RNE のコストマップ、A*、Dynamic Window で経路を計画して走ります。',
  'h-drive': '台車', manual: '手動で運転', goal: 'ゴールをクリック', explore: '自動で探索', stop: '停止',
  'drive-hint': 'W A S D か矢印キーで運転します。ゴールモードでは床か地図をクリックします。',
  'h-arm': 'アームとグリッパ', stow: '収納', ready: '構え', carry: '運搬', close: 'グリッパを閉じる', open: 'グリッパを開く',
  'reach-x': '台車からの前方距離', 'reach-y': '台車からの左方向', 'reach-z': '床からの高さ',
  reach: '手先をそこへ動かす', 'reach-hint': '手先は下向きです。スライダで指の間の点を指定します。',
  'reach-fail': '届きません。台車を近づけるか高さを変えてください。',
  'h-map': 'ロボットの地図', 'l-wall': 'LiDAR (SLAM)', 'l-depth': '深度カメラのみ', 'l-free': '空き',
  'l-near': '台車には近すぎる', 'l-est': '推定位置', 'l-truth': '真の位置',
  'h-depth': '深度カメラ', 'h-sim': 'シミュレーション', speed: '速度', pause: '一時停止', resume: '再開',
  restart: '最初から', follow: 'ロボットを追う',
  note: '物理、センサ、ロボットのソフトウェアは、RNE の Rust クレート (rne_slam, rne_nav, rne_explore) と Rapier から作った 1 つの WebAssembly として Web Worker で動きます。ロボットはシミュレータの真値を読みません。表は推定と真値を比べたものです。',
  't-time': 'シミュレーション時間', 't-rtf': '実時間比', 't-slam': 'SLAM の位置誤差', 't-odom': 'オドメトリのみの誤差',
  't-kf': 'キーフレーム · ループ閉じ込み', 't-dist': '走行距離', 't-bumps': '家具への接触', 't-hold': '把持中',
  tip: '床をクリックするとロボットがそこへ向かいます',
  s_loading: '読み込み中…', s_manual: '手動運転', s_idle: '待機中', s_driving: '走行中', s_turning: '向きを合わせています',
  s_recovering: '後退して立て直し中', s_reached: 'ゴールに着きました', s_explored: '探索が終わりました', s_failed: '失敗: ',
  s_explore: '探索中', s_paused: '一時停止中', nothing: 'なし',
};
const EN_STATE = {
  s_loading: 'Loading…', s_manual: 'Driving by hand', s_idle: 'Idle', s_driving: 'Driving', s_turning: 'Turning to the goal heading',
  s_recovering: 'Backing off to recover', s_reached: 'Reached the goal', s_explored: 'Exploration finished', s_failed: 'Failed: ',
  s_explore: 'Exploring', s_paused: 'Paused', nothing: 'nothing', open: 'Open gripper', close: 'Close gripper',
  resume: 'Resume', pause: 'Pause', 'reach-fail': 'Out of reach: drive closer or change the height.',
};
const english = new Map();
document.querySelectorAll('[data-i18n]').forEach((el) => english.set(el, el.textContent));
let lang = new URLSearchParams(location.search).get('lang')
  || ((navigator.language || '').startsWith('ja') ? 'ja' : 'en');
const t = (key) => (lang === 'ja' ? JA[key] : EN_STATE[key]) ?? key;
function applyLanguage() {
  document.documentElement.lang = lang;
  document.querySelectorAll('[data-i18n]').forEach((el) => {
    const key = el.dataset.i18n;
    el.textContent = lang === 'ja' && JA[key] ? JA[key] : english.get(el);
  });
  $('lang').textContent = lang === 'ja' ? 'English' : '日本語';
  $('back-link').href = `../?lang=${lang}`;
  $('grip').textContent = gripperClosed ? t('open') : t('close');
  $('pause').textContent = paused ? t('resume') : t('pause');
}
$('lang').onclick = () => {
  lang = lang === 'ja' ? 'en' : 'ja';
  const url = new URL(location.href);
  url.searchParams.set('lang', lang);
  history.replaceState(null, '', url);
  applyLanguage();
};

// ---- 3D view ------------------------------------------------------------------------------------
const canvas = $('view');
const renderer = new WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.outputColorSpace = SRGBColorSpace;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = PCFShadowMap;
const scene = new Scene();
scene.background = new Color(0x0e1012);
const camera = new PerspectiveCamera(50, 1, 0.05, 100);
camera.up.set(0, 0, 1);
camera.position.set(-0.6, -2.2, 3.2);
const controls = new OrbitControls(camera, canvas);
controls.target.set(1.6, 1.6, 0.3);
controls.enableDamping = true;
scene.add(new HemisphereLight(0xdfe7ef, 0x2a2622, 1.1));
scene.add(new AmbientLight(0xffffff, 0.25));
const sun = new DirectionalLight(0xffffff, 1.6);
sun.position.set(3, -2, 9);
sun.target.position.set(5, 4, 0);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -8, right: 8, top: 8, bottom: -8, near: 1, far: 20 });
scene.add(sun, sun.target);

let bodies = [];
let robotBase = -1;
function buildScene(desc) {
  for (const b of bodies) scene.remove(b);
  bodies = desc.map((body, i) => {
    const group = new Group();
    if (body.name === 'robot base') robotBase = i;
    for (const part of body.parts) {
      const [a, b, c] = part.size;
      let geometry;
      if (part.kind === 'box') geometry = new BoxGeometry(2 * a, 2 * b, 2 * c);
      else if (part.kind === 'cylinder') geometry = new CylinderGeometry(a, a, 2 * b, 28);
      else if (part.kind === 'ball') geometry = new SphereGeometry(a, 24, 16);
      else geometry = new CapsuleGeometry(a, 2 * b, 8, 16);
      const robot = body.name.startsWith('robot');
      const material = new MeshStandardMaterial({
        color: part.color,
        roughness: robot ? 0.45 : 0.8,
        metalness: robot ? 0.15 : 0.0,
        transparent: body.name === 'walls',
        opacity: body.name === 'walls' ? 0.92 : 1,
      });
      const mesh = new Mesh(geometry, material);
      mesh.position.fromArray(part.pos);
      mesh.quaternion.fromArray(part.quat);
      mesh.castShadow = body.name !== 'floor';
      mesh.receiveShadow = true;
      group.add(mesh);
    }
    scene.add(group);
    return group;
  });
}

function points(color, size) {
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(new Float32Array(0), 3));
  const p = new Points(geometry, new PointsMaterial({ color, size, sizeAttenuation: true, depthWrite: false }));
  p.frustumCulled = false;
  scene.add(p);
  return p;
}
const lidarPoints = points(0xff5d8f, 0.045);
const depthPoints = points(0x4fb6e0, 0.03);
function setPoints(p, data) {
  p.geometry.setAttribute('position', new BufferAttribute(data, 3));
}
const pathLine = new Line(new BufferGeometry(), new LineBasicMaterial({ color: 0x6cc48a }));
pathLine.frustumCulled = false;
scene.add(pathLine);
const goalRing = new Mesh(new RingGeometry(0.14, 0.2, 32), new MeshBasicMaterial({ color: 0xf2c14e }));
goalRing.visible = false;
scene.add(goalRing);
const estimateArrow = new ArrowHelper(new Vector3(1, 0, 0), new Vector3(), 0.45, 0x5aa9f0, 0.14, 0.1);
scene.add(estimateArrow);

function resize() {
  const { clientWidth: w, clientHeight: h } = canvas.parentElement;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
resize();

// ---- The robot's map ------------------------------------------------------------------------------
const mapCanvas = $('map');
const mapCtx = mapCanvas.getContext('2d');
const VIEW = { x0: -0.5, y0: -0.5, x1: 10.5, y1: 8.5 };
const mapScale = mapCanvas.width / (VIEW.x1 - VIEW.x0);
const toMapPx = (x, y) => [(x - VIEW.x0) * mapScale, (VIEW.y1 - y) * mapScale];
const fromMapPx = (px, py) => [VIEW.x0 + px / mapScale, VIEW.y1 - py / mapScale];
const CELL_RGB = [[21, 24, 28], [74, 82, 92], [242, 242, 238], [79, 182, 224], [48, 54, 62]];
let mapImage = null;
let mapInfo = null;
function setMap(map) {
  const { width, height } = map.info;
  const off = new OffscreenCanvas(width, height);
  const ctx = off.getContext('2d');
  const image = ctx.createImageData(width, height);
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const v = map.cells[y * width + x];
      // Grid rows go up in y; image rows go down.
      const o = ((height - 1 - y) * width + x) * 4;
      const rgb = CELL_RGB[v];
      image.data[o] = rgb[0]; image.data[o + 1] = rgb[1]; image.data[o + 2] = rgb[2]; image.data[o + 3] = 255;
    }
  }
  ctx.putImageData(image, 0, 0);
  mapImage = off;
  mapInfo = map.info;
}
function triangle(ctx, pose, color, size) {
  const [x, y] = toMapPx(pose[0], pose[1]);
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-pose[2]);
  ctx.beginPath();
  ctx.moveTo(size, 0); ctx.lineTo(-size * 0.7, size * 0.6); ctx.lineTo(-size * 0.7, -size * 0.6); ctx.closePath();
  ctx.fillStyle = color;
  ctx.fill();
  ctx.restore();
}
function drawMap(status) {
  mapCtx.fillStyle = '#0b0d0f';
  mapCtx.fillRect(0, 0, mapCanvas.width, mapCanvas.height);
  if (mapImage) {
    const { origin, resolution_m: res, height } = mapInfo;
    const [ox, oy] = toMapPx(origin[0], origin[1]);
    mapCtx.save();
    mapCtx.imageSmoothingEnabled = false;
    mapCtx.translate(ox, oy);
    mapCtx.rotate(-origin[2]);
    mapCtx.scale(res * mapScale, res * mapScale);
    mapCtx.drawImage(mapImage, 0, -height);
    mapCtx.restore();
  }
  if (status.path.length >= 4) {
    mapCtx.beginPath();
    for (let i = 0; i < status.path.length; i += 2) {
      const [x, y] = toMapPx(status.path[i], status.path[i + 1]);
      if (i === 0) mapCtx.moveTo(x, y); else mapCtx.lineTo(x, y);
    }
    mapCtx.strokeStyle = '#6cc48a';
    mapCtx.lineWidth = 2;
    mapCtx.stroke();
  }
  if (status.goal) {
    const [x, y] = toMapPx(status.goal[0], status.goal[1]);
    mapCtx.beginPath();
    mapCtx.arc(x, y, 6, 0, 2 * Math.PI);
    mapCtx.strokeStyle = '#f2c14e';
    mapCtx.lineWidth = 2;
    mapCtx.stroke();
  }
  triangle(mapCtx, status.truth, '#ffffff', 9);
  triangle(mapCtx, status.estimate, '#5aa9f0', 7);
}
mapCanvas.addEventListener('click', (e) => {
  const r = mapCanvas.getBoundingClientRect();
  const [x, y] = fromMapPx((e.clientX - r.left) * mapCanvas.width / r.width, (e.clientY - r.top) * mapCanvas.height / r.height);
  sendGoal(x, y);
});

// ---- Depth image ------------------------------------------------------------------------------------
const depthCtx = $('depth').getContext('2d');
function drawDepth(rgba) {
  if (rgba.length !== 64 * 40 * 4) return;
  depthCtx.putImageData(new ImageData(new Uint8ClampedArray(rgba.buffer, rgba.byteOffset, rgba.length), 64, 40), 0, 0);
}

// ---- Controls -----------------------------------------------------------------------------------------
const worker = new Worker('worker.js');
let mode = 'manual';
let gripperClosed = false;
let paused = false;
let follow = true;
const keys = new Set();
const send = (m) => worker.postMessage(m);

function setMode(m) {
  mode = m;
  document.querySelectorAll('#modes [data-mode]').forEach((b) => b.classList.toggle('on', b.dataset.mode === m));
  $('tip').hidden = m !== 'goal';
}
document.querySelectorAll('#modes [data-mode]').forEach((b) => {
  b.onclick = () => {
    setMode(b.dataset.mode);
    if (b.dataset.mode === 'manual') send({ type: 'stop' });
  };
});
$('explore').onclick = () => { setMode('auto'); send({ type: 'explore' }); };
$('stop').onclick = () => { send({ type: 'stop' }); setMode('manual'); };
function sendGoal(x, y) {
  if (mode !== 'goal') setMode('goal');
  send({ type: 'goTo', x, y });
}

const DRIVE = { forward: 0.45, turn: 1.1 };
function updateDrive() {
  const f = (keys.has('w') || keys.has('arrowup') ? 1 : 0) - (keys.has('s') || keys.has('arrowdown') ? 1 : 0);
  const r = (keys.has('a') || keys.has('arrowleft') ? 1 : 0) - (keys.has('d') || keys.has('arrowright') ? 1 : 0);
  if (f !== 0 || r !== 0) setMode('manual');
  if (mode === 'manual') send({ type: 'drive', v: f * DRIVE.forward, w: r * DRIVE.turn });
}
const DRIVE_KEYS = ['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright'];
addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  const k = e.key.toLowerCase();
  if (!DRIVE_KEYS.includes(k) || keys.has(k)) return;
  e.preventDefault();
  keys.add(k);
  updateDrive();
});
addEventListener('keyup', (e) => {
  const k = e.key.toLowerCase();
  if (keys.delete(k)) updateDrive();
});
addEventListener('blur', () => { if (keys.size) { keys.clear(); updateDrive(); } });

// Clicking the floor in goal mode; dragging still orbits.
const raycaster = new Raycaster();
const floorPlane = new Plane(new Vector3(0, 0, 1), 0);
let down = null;
canvas.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; });
canvas.addEventListener('pointerup', (e) => {
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5 || mode !== 'goal') return;
  const r = canvas.getBoundingClientRect();
  const ndc = new Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  raycaster.setFromCamera(ndc, camera);
  const hit = new Vector3();
  if (raycaster.ray.intersectPlane(floorPlane, hit)) sendGoal(hit.x, hit.y);
});

$('stow').onclick = () => send({ type: 'arm', preset: 'stow' });
$('ready').onclick = () => send({ type: 'arm', preset: 'ready' });
$('carry').onclick = () => send({ type: 'arm', preset: 'carry' });
$('grip').onclick = () => {
  gripperClosed = !gripperClosed;
  send({ type: 'gripper', closed: gripperClosed });
  applyLanguage();
};
const BASE_Z = 0.13;
for (const id of ['reach-x', 'reach-y', 'reach-z']) {
  const update = () => { $(`${id}-out`).textContent = `${Number($(id).value).toFixed(2)} m`; };
  $(id).addEventListener('input', update);
  update();
}
$('reach').onclick = () => {
  send({ type: 'reach', x: Number($('reach-x').value), y: Number($('reach-y').value), z: Number($('reach-z').value) - BASE_Z, yaw: 0 });
};
$('speed').onchange = () => send({ type: 'speed', factor: Number($('speed').value) });
$('pause').onclick = () => { paused = !paused; send({ type: 'pause', paused }); applyLanguage(); };
$('restart').onclick = () => start();
$('follow').onclick = () => { follow = !follow; $('follow').classList.toggle('on', follow); };

// ---- Frames from the worker --------------------------------------------------------------------------------
let latest = null;
let rate = null;
const fmt = (v, d = 2) => (v == null || !Number.isFinite(v) ? '–' : v.toFixed(d));
function stateText(s) {
  if (paused) return [t('s_paused'), 'warn'];
  if (!s.autonomous) return [t('s_manual'), ''];
  const nav = typeof s.nav === 'string' ? s.nav : Object.keys(s.nav)[0];
  if (nav === 'failed') return [t('s_failed') + s.nav.failed.reason, 'bad'];
  if (nav === 'driving' && s.task === 'explore') return [t('s_explore'), ''];
  return [t(`s_${nav}`), nav === 'reached' || nav === 'explored' ? 'good' : ''];
}
function showStatus(s) {
  const [text, cls] = stateText(s);
  $('state').textContent = text;
  $('state').className = `state ${cls}`;
  $('v-time').textContent = `${fmt(s.time_s, 1)} s`;
  $('v-rtf').textContent = rate ? `${fmt(rate.rtf, 2)}×` : '–';
  $('v-slam').textContent = `${fmt(s.slam_error_m * 100, 1)} cm`;
  $('v-odom').textContent = `${fmt(s.odometry_error_m * 100, 1)} cm`;
  $('v-kf').textContent = `${s.keyframes} · ${s.loop_closures}`;
  $('v-dist').textContent = `${fmt(s.distance_m, 1)} m`;
  $('v-bumps').textContent = String(s.bumps);
  $('v-hold').textContent = s.holding ?? t('nothing');
  const deg = (r) => (r * 180 / Math.PI).toFixed(0).padStart(4);
  $('joints').textContent = `q° ${s.arm.map(deg).join(' ')} · gap ${fmt(s.gripper_gap_m * 100, 1)} cm`;
}

worker.onmessage = (event) => {
  const m = event.data;
  if (m.type === 'ready') start();
  else if (m.type === 'scene') buildScene(m.scene);
  else if (m.type === 'error') { $('error').hidden = false; $('error').textContent = m.message; }
  else if (m.type === 'reach') $('reach-note').textContent = m.ok ? (lang === 'ja' ? JA['reach-hint'] : english.get($('reach-note'))) : t('reach-fail');
  else if (m.type === 'frame') {
    const p = m.poses;
    for (let i = 0; i < bodies.length; i++) {
      bodies[i].position.set(p[7 * i], p[7 * i + 1], p[7 * i + 2]);
      bodies[i].quaternion.set(p[7 * i + 3], p[7 * i + 4], p[7 * i + 5], p[7 * i + 6]);
    }
    if (m.lidar) setPoints(lidarPoints, m.lidar);
    if (m.depth) setPoints(depthPoints, m.depth);
    if (m.depthImage) drawDepth(m.depthImage);
    if (m.map) setMap(m.map);
    if (m.rate) rate = m.rate;
    latest = m.status;
  }
};

function start() {
  latest = null;
  mapImage = null;
  gripperClosed = false;
  setMode('manual');
  applyLanguage();
  send({ type: 'start', options: {} });
}

let followed = null;
function render() {
  requestAnimationFrame(render);
  if (latest) {
    const s = latest;
    showStatus(s);
    drawMap(s);
    const path = s.path;
    const pts = new Float32Array((path.length / 2) * 3);
    for (let i = 0; i < path.length / 2; i++) pts.set([path[2 * i], path[2 * i + 1], 0.012], 3 * i);
    pathLine.geometry.setAttribute('position', new BufferAttribute(pts, 3));
    goalRing.visible = !!s.goal;
    if (s.goal) goalRing.position.set(s.goal[0], s.goal[1], 0.01);
    estimateArrow.position.set(s.estimate[0], s.estimate[1], 1.15);
    estimateArrow.setDirection(new Vector3(Math.cos(s.estimate[2]), Math.sin(s.estimate[2]), 0));
    if (follow && robotBase >= 0) {
      const target = bodies[robotBase].position;
      const shift = new Vector3(target.x, target.y, 0).sub(followed ?? new Vector3(target.x, target.y, 0));
      camera.position.add(shift);
      controls.target.add(shift);
      followed = new Vector3(target.x, target.y, 0);
    } else {
      followed = null;
    }
  }
  controls.update();
  renderer.render(scene, camera);
}
applyLanguage();
render();
