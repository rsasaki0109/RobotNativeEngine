// The page: draws the simulation (worker.js) with three.js and passes on the controls.
import {
  AmbientLight, ArrowHelper, BufferAttribute, BufferGeometry, CanvasTexture, Color, DirectionalLight,
  DynamicDrawUsage, GLTFLoader, Group, HemisphereLight, Line, LineBasicMaterial, Mesh,
  MeshStandardMaterial, OrbitControls, PCFShadowMap, PerspectiveCamera, Scene, SRGBColorSpace,
  Vector3, WebGLRenderer,
} from './pkg/three.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);

// ---- Language ---------------------------------------------------------------------------------
const JA = {
  back: '← シミュレータ一覧', title: '脚ロボット',
  lede: '坂、段差、でこぼこの上を、四足ロボット Unitree Go2 が歩きます。RNE の接触物理で動き、内蔵の歩行（トロット）がモーターのトルクだけで歩かせます。地面が難しすぎると転びます。',
  'h-course': 'コース', course: '地面', seed: 'でこぼこの形', friction: '滑りにくさ（摩擦）',
  walk: 'ゴールまで歩く', stop: '止まる', restart: '最初から',
  'h-drive': '操縦', speed: '歩く速さ', 'turn-left': '左を向く', 'turn-right': '右を向く', forward: '前', 'back-up': '後ろ', left: '左', right: '右',
  'drive-hint': 'ボタンを押し続けるか、W A S D で歩き、Q E で向きを変えます。矢印キーでも歩いて曲がれます。',
  'h-push': '押す', push: '強さ', 'push-left': '左へ', 'push-right': '右へ', 'push-front': '前へ', 'push-back': '後ろへ', 'stand-up': '立たせる',
  'h-gait': '歩き方', 'l-gait': '帯は足が地面に着いている間（直近 3 秒）', lift: '足を上げる高さ', period: '1 歩の周期',
  'h-speed': '速度', 'l-asked': '指示', 'l-measured': '実際', 'l-span': '前向き、直近 10 秒',
  'h-own': '自作の歩行プログラム', 'own-url': 'アドレス', own_connect: '接続', own_disconnect: '切断', 'own-protocol': 'プロトコル', 'l-estimate': '自作の推定',
  'own-hint': '手元のプログラムに、関節・IMU・足裏の力を毎秒最大 500 回送り、内蔵の歩行の代わりに 12 個のモーターを動かしてもらいます。正しい位置や速度は送りません。試すには、次の 2 つを同じフォルダに保存して trot_gait.py を実行します（numpy が必要）:',
  own_off: '内蔵の歩行が動かします。', own_connecting: '接続中… シミュレーションは待っています。', own_on: '{name} が歩かせています（毎秒 {hz} 回、返事は {ms} ms）。',
  'h-bench': '評価', 'bench-runs': '課題ごとの回数', bench_start: '評価を始める', bench_stop: '評価をやめる', 'bench-save': '結果を保存 (JSON)',
  'bench-hint': '18 の課題です。指示どおりに動く、だんだん難しくなるコースを歩く、横から押される（転ぶまで強くなる）、の 3 種類です。自作の歩行を接続していると、同じ課題を自作と RNE の両方が行います。出発位置は毎回少し変わります。コースは時間内に転ばずゴールすれば成功、押しは 15 N·s まで耐えれば成功です。RNE の歩行は胴体の正しい速度と傾きを知っているので、その分有利です。自作は 1 回に数秒かかります。',
  b_running: '{i}/{n}: {task}（{who}）', b_own: '自作', b_rne: 'RNE', b_done: '評価が終わりました', b_stopped: '途中でやめました', b_all: '全体: 成功', b_error: '指示とのずれ', b_cost: '移動の仕事量', b_push: '耐えた押し', b_bad: '成功しなかったもの: ',
  k_commands: '指示どおりに動く', k_fast: '平地を速く', k_slippery: '滑る床', 'k_push-standing': '立って押される', 'k_push-walking': '歩いて押される',
  o_fallen: '転倒', o_left: 'コースの外', o_timeout: '時間切れ', o_done: '指示とのずれが大きい', o_error: 'プログラムの失敗',
  'h-sim': 'シミュレーション', rate: '再生速度', follow: 'ロボットを追う', forces: '地面からの力を表示',
  note: '物理と歩行は、RNE の Rust クレート rne_locomotion を WebAssembly にしたものです。ロボットは 12 個の関節モーターだけで、トルクの上限内で動き、足は摩擦だけで踏ん張ります。内蔵の歩行は胴体の正しい位置・速度・傾きと、足が触れた地面を知っていますが、先の地面は知りません。同じ設定なら同じ結果になります。',
  't-time': 'シミュレーション時間', 't-speed': '速さ', 't-lean': '傾き', 't-height': '胴体の高さ', 't-torque': '最も重いモーターの負荷', 't-left': 'ゴールまで', 't-falls': '転倒',
  c_flat: '平地', c_rough: 'でこぼこ', c_slope: '坂', c_blocks: '段差', c_stairs: '階段',
  v_rough: 'でこぼこの大きさ', v_slope: '坂の角度', v_blocks: '段の高さ', v_stairs: '1 段の高さ',
  s_loading: '読み込み中…', s_standing: '立っています', s_walking: '歩いています', s_course: 'ゴールへ歩いています', s_fallen: '転びました', s_left: 'コースの外に出ました', s_paused: '一時停止中',
  r_finished: 'ゴールしました: {t} 秒', r_fallen: '転びました（ゴールまで {d} m）', r_left: 'コースの外に出ました。「最初から」で戻ります。',
  pause: '一時停止', resume: '再開', FL: '左前', FR: '右前', RL: '左後', RR: '右後',
};
const EN = {
  c_flat: 'Flat', c_rough: 'Bumps', c_slope: 'Slope', c_blocks: 'Steps', c_stairs: 'Stairs',
  v_rough: 'Size of the bumps', v_slope: 'Angle', v_blocks: 'Height of a step', v_stairs: 'Height of a stair',
  s_loading: 'Loading…', s_standing: 'Standing', s_walking: 'Walking', s_course: 'Walking to the finish', s_fallen: 'Fallen', s_left: 'Off the course', s_paused: 'Paused',
  r_finished: 'Finished in {t} s', r_fallen: 'Fell {d} m from the finish', r_left: 'It walked off the course. “Start over” puts it back.',
  own_connect: 'Connect', own_disconnect: 'Disconnect', own_off: 'The built-in gait walks it.', own_connecting: 'Connecting… the simulation waits.',
  own_on: '{name} walks it, {hz} times a second. It answers in {ms} ms.',
  bench_start: 'Run the evaluation', bench_stop: 'Stop the evaluation', b_running: '{i} of {n}: {task} ({who})', b_own: 'yours', b_rne: 'RNE', b_done: 'The evaluation is done', b_stopped: 'Stopped before the end',
  b_all: 'All: successes', b_error: 'Off the command', b_cost: 'Cost of transport', b_push: 'Push withstood', b_bad: 'Not successful: ',
  k_commands: 'Follow commands', k_fast: 'Fast', k_slippery: 'Slippery', 'k_push-standing': 'Pushed, standing', 'k_push-walking': 'Pushed, walking',
  o_fallen: 'fell', o_left: 'left the course', o_timeout: 'out of time', o_done: 'did not follow', o_error: 'the program failed',
  pause: 'Pause', resume: 'Resume', FL: 'FL', FR: 'FR', RL: 'RL', RR: 'RR',
};
const english = new Map();
document.querySelectorAll('[data-i18n]').forEach((el) => english.set(el, el.textContent));
let lang = params.get('lang') || ((navigator.language || '').startsWith('ja') ? 'ja' : 'en');
const t = (key) => (lang === 'ja' ? JA : EN)[key] ?? key;
const fmt = (x, digits = 2) => (Object.is(Number(x.toFixed(digits)), -0) ? 0 : x).toFixed(digits);
function applyLanguage() {
  document.documentElement.lang = lang;
  document.querySelectorAll('[data-i18n]').forEach((el) => {
    el.textContent = (lang === 'ja' && JA[el.dataset.i18n]) || english.get(el);
  });
  $('lang').textContent = lang === 'ja' ? 'English' : '日本語';
  $('back-link').href = `../?lang=${lang}`;
  $('pause').textContent = t(paused ? 'resume' : 'pause');
  for (const o of $('course').options) o.textContent = t(`c_${o.value}`);
  showValues();
  showOwn();
  showBench();
}
function keepInUrl(values) {
  const url = new URL(location.href);
  for (const [key, value] of Object.entries(values)) url.searchParams.set(key, value);
  history.replaceState(null, '', url);
}
$('lang').onclick = () => {
  lang = lang === 'ja' ? 'en' : 'ja';
  keepInUrl({ lang });
  applyLanguage();
  if (status) showStatus();
};

// ---- 3D view ----------------------------------------------------------------------------------
const canvas = $('view');
const renderer = new WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.outputColorSpace = SRGBColorSpace;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = PCFShadowMap;
const scene = new Scene();
scene.background = new Color(0x242e3a);
const camera = new PerspectiveCamera(42, 1, 0.05, 100);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.maxPolarAngle = 1.5;
const sky = new HemisphereLight(0xfff9f1, 0x8d8a86, 1.7);
sky.position.set(0, 0, 1);
const sun = new DirectionalLight(0xffeddb, 2.4);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
sun.shadow.normalBias = 0.01;
Object.assign(sun.shadow.camera, { left: -2.5, right: 2.5, top: 2.5, bottom: -2.5, near: 1, far: 14 });
scene.add(sky, new AmbientLight(0xd9ebff, 0.4), sun, sun.target);

function gridTexture() {
  const c = document.createElement('canvas');
  c.width = c.height = 256;
  const g = c.getContext('2d');
  g.fillStyle = '#ffffff';
  g.fillRect(0, 0, 256, 256);
  g.strokeStyle = 'rgba(30,40,50,0.16)';
  g.lineWidth = 1.5;
  for (let i = 0; i <= 4; i += 1) {
    g.beginPath();
    g.moveTo(i * 64, 0); g.lineTo(i * 64, 256);
    g.moveTo(0, i * 64); g.lineTo(256, i * 64);
    g.stroke();
  }
  g.strokeStyle = 'rgba(30,40,50,0.5)';
  g.lineWidth = 4;
  g.strokeRect(0, 0, 256, 256);
  const texture = new CanvasTexture(c);
  texture.wrapS = texture.wrapT = 1000; // RepeatWrapping
  texture.anisotropy = 8;
  return texture;
}
const grid = gridTexture();
let ground = null;
/** The course as a mesh, coloured by height, with the start and finish painted on. */
function buildGround({ heights, columns }) {
  if (ground) {
    scene.remove(ground);
    ground.geometry.dispose();
    ground.material.dispose();
  }
  const rows = heights.length / columns;
  const [w, d] = about.size_m;
  const [positions, uvs, colors] = [3, 2, 3].map((n) => new Float32Array(heights.length * n));
  const low = new Color(0x9aa7ad);
  const high = new Color(0xd9b9a0);
  const top = Math.max(0.06, heights.reduce((a, b) => Math.max(a, b), 0));
  const color = new Color();
  for (let i = 0; i < heights.length; i += 1) {
    const x = ((i % columns) / (columns - 1) - 0.5) * w;
    const y = (0.5 - Math.floor(i / columns) / (rows - 1)) * d;
    positions.set([x, y, heights[i]], i * 3);
    uvs.set([x, y], i * 2);
    color.copy(low).lerp(high, Math.max(0, heights[i] / top));
    // Risers darker, so that an edge shows from any side.
    const steep = Math.abs((heights[i + 1] ?? 0) - heights[i]) > 0.018 && (i + 1) % columns ? 0.45 : 1;
    color.multiplyScalar(steep);
    if (Math.abs(x - about.start_x_m + 0.6) < 0.05) color.set(0x5aa9f0);
    if (Math.abs(x - about.finish_x_m) < 0.09) color.set((Math.floor(y / 0.2) + (x > about.finish_x_m ? 1 : 0)) % 2 ? 0x14181c : 0xffffff);
    color.toArray(colors, i * 3);
  }
  const index = new Uint32Array((rows - 1) * (columns - 1) * 6);
  let k = 0;
  for (let r = 0; r + 1 < rows; r += 1) {
    for (let c = 0; c + 1 < columns; c += 1) {
      const a = r * columns + c;
      const e = a + columns;
      // The diagonal of the physics' triangles.
      index.set([a, e + 1, a + 1, a, e, e + 1], k);
      k += 6;
    }
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(positions, 3));
  geometry.setAttribute('uv', new BufferAttribute(uvs, 2));
  geometry.setAttribute('color', new BufferAttribute(colors, 3));
  geometry.setIndex(new BufferAttribute(index, 1));
  ground = new Mesh(geometry, new MeshStandardMaterial({ vertexColors: true, map: grid, roughness: 0.95, flatShading: true }));
  ground.receiveShadow = true;
  scene.add(ground);
}

// The drawn links, in the order of the simulation's poses, with the URDF's mesh for each and the
// half turns its hips are mounted with.
const HALF = Math.PI;
const LINKS = [['base'],
  ['hip', 0, 0], ['thigh'], ['calf'], ['foot'],
  ['hip', HALF, 0], ['thigh_mirror'], ['calf_mirror'], ['foot'],
  ['hip', 0, HALF], ['thigh'], ['calf'], ['foot'],
  ['hip', HALF, HALF], ['thigh_mirror'], ['calf_mirror'], ['foot']];
const links = LINKS.map(() => scene.add(new Group()) && scene.children.at(-1));
const loader = new GLTFLoader();
async function loadRobot() {
  const files = new Map();
  await Promise.all(LINKS.map(async ([name, roll = 0, pitch = 0], i) => {
    if (!files.has(name)) files.set(name, loader.loadAsync(`./pkg/models/${name}.glb`));
    const body = (await files.get(name)).scene.clone();
    body.rotation.set(roll, pitch, 0, 'ZYX');
    body.traverse((mesh) => {
      if (mesh.isMesh) mesh.castShadow = mesh.receiveShadow = true;
    });
    links[i].add(body);
  }));
}

const arrows = [0, 1, 2, 3].map(() => {
  const arrow = new ArrowHelper(new Vector3(0, 0, 1), new Vector3(), 0.1, 0x6cc48a, 0.04, 0.025);
  scene.add(arrow);
  return arrow;
});
const pushArrow = new ArrowHelper(new Vector3(1, 0, 0), new Vector3(), 0.5, 0xe5655b, 0.12, 0.08);
pushArrow.visible = false;
scene.add(pushArrow);
let pushShown = { until: 0, direction: new Vector3() };

const TRAIL = 3000;
const trailPoints = new BufferAttribute(new Float32Array(TRAIL * 3), 3).setUsage(DynamicDrawUsage);
const trail = new Line(new BufferGeometry().setAttribute('position', trailPoints), new LineBasicMaterial({ color: 0x5aa9f0 }));
trail.frustumCulled = false;
scene.add(trail);
let trailCount = 0;

let followed = null;
/** Draws the robot at the simulation's poses, and moves the camera and the sun's shadow along. */
function drawRobot() {
  links.forEach((link, i) => {
    const p = i * 7;
    link.position.fromArray(poses, p);
    link.quaternion.fromArray(poses, p + 3);
  });
  const base = links[0].position;
  sun.target.position.copy(base);
  sun.position.set(base.x + 1.6, base.y - 3.2, base.z + 5.5);
  if (followed && $('follow').classList.contains('on')) {
    const step = base.clone().sub(followed);
    step.z *= 0.1;
    camera.position.add(step);
    controls.target.add(step);
  }
  followed = base.clone();
  status.feet.forEach((foot, leg) => {
    const force = new Vector3().fromArray(foot.force_n);
    const arrow = arrows[leg];
    arrow.visible = force.length() > 5 && $('forces').classList.contains('on');
    if (!arrow.visible) return;
    arrow.position.copy(links[4 + leg * 4].position);
    arrow.setLength(force.length() * 0.003, 0.05, 0.03);
    arrow.setDirection(force.normalize());
  });
  pushArrow.visible = status.time_s < pushShown.until;
  if (pushArrow.visible) {
    pushArrow.setDirection(pushShown.direction);
    pushArrow.position.copy(base).addScaledVector(pushShown.direction, -0.75);
  }
  const last = (trailCount - 1) * 3;
  const far = trailCount ? Math.hypot(base.x - trailPoints.array[last], base.y - trailPoints.array[last + 1]) : 1;
  if (far > 0.02 && trailCount < TRAIL) {
    trailPoints.setXYZ(trailCount, base.x, base.y, base.z - status.height_m + 0.012);
    trailPoints.needsUpdate = true;
    trailCount += 1;
  }
  trail.geometry.setDrawRange(0, trailCount);
}
function lookAtRobot() {
  const narrow = canvas.clientWidth < canvas.clientHeight;
  const [x, y, z] = status.position_m;
  controls.target.set(x + 0.25, y, z + (narrow ? 0.2 : -0.05));
  // From behind its right side, so that the risers ahead show.
  camera.position.set(x - (narrow ? 1.6 : 1.3), y - (narrow ? 2.7 : 2.2), z + (narrow ? 1.2 : 0.95));
  followed = null;
}
function resize() {
  const { clientWidth: w, clientHeight: h } = canvas.parentElement;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(canvas.parentElement);

// ---- Charts -----------------------------------------------------------------------------------
let history10s = [];
function chart(id) {
  const c = $(id);
  const ratio = Math.min(devicePixelRatio, 2);
  const [w, h] = [c.clientWidth, c.clientHeight];
  if (c.width !== Math.round(w * ratio)) {
    c.width = Math.round(w * ratio);
    c.height = Math.round(h * ratio);
  }
  const g = c.getContext('2d');
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, w, h);
  g.font = '11px system-ui, sans-serif';
  return [g, w, h];
}
function drawCharts() {
  const now = status.time_s;
  {
    const [g, w, h] = chart('gait');
    const left = 34;
    const at = (time) => left + (1 - (now - time) / 3) * (w - left - 4);
    ['FL', 'FR', 'RL', 'RR'].forEach((leg, i) => {
      const y = 5 + (i * (h - 6)) / 4;
      g.fillStyle = '#9aa3ac';
      g.fillText(t(leg), 5, y + 12);
      g.fillStyle = i === 0 || i === 3 ? '#5aa9f0' : '#e0835c';
      let from = null;
      history10s.forEach(({ time, down }, k) => {
        if (down[i]) from ??= k ? history10s[k - 1].time : time;
        if (from === null || (down[i] && k + 1 < history10s.length)) return;
        const x = Math.max(left, at(from));
        const end = at(down[i] ? time : history10s[k - 1].time);
        if (end > x) g.fillRect(x, y, end - x, (h - 6) / 4 - 5);
        from = null;
      });
    });
  }
  const [g, w, h] = chart('speeds');
  const all = history10s.flatMap((s) => [s.asked, s.measured, s.estimate ?? 0]);
  const hi = Math.max(0.5, ...all) * 1.12;
  const lo = Math.min(0, ...all) * 1.12;
  const y = (v) => 4 + ((hi - v) / (hi - lo)) * (h - 8);
  g.strokeStyle = '#343a41';
  g.fillStyle = '#9aa3ac';
  g.lineWidth = 1;
  const every = hi - lo > 1.2 ? 0.5 : 0.25;
  for (let v = Math.ceil(lo / every) * every; v < hi; v += every) {
    g.beginPath(); g.moveTo(34, y(v)); g.lineTo(w, y(v)); g.stroke();
    g.fillText(fmt(v), 5, Math.min(h - 3, y(v) + 4));
  }
  for (const [key, color] of [['asked', '#9aa3ac'], ['measured', '#6cc48a'], ['estimate', '#5aa9f0']]) {
    g.strokeStyle = color;
    g.lineWidth = 1.6;
    g.beginPath();
    for (const s of history10s) if (s[key] !== null) g.lineTo(34 + (1 - (now - s.time) / 10) * (w - 38), y(s[key]));
    g.stroke();
  }
}

// ---- The run ----------------------------------------------------------------------------------
const worker = new Worker('worker.js');
const send = (type, more) => worker.postMessage({ type, ...more });
/** Calls a method of the simulation, sim/src/lib.rs. */
const call = (name, ...args) => send('call', { name, args });
let about = null;
let status = null;  // null until a new run's first frame
let poses = null;
let run = null;  // what is shown; null: the worker is starting it
let paused = false;
/** Outcome shown under the course: finished, fallen or left. */
let result = null;

function readFrame(m) {
  if (m.run !== run) return;  // of the run before
  const before = status;
  ({ status, poses } = m);
  own.ms = m.answerMs;
  if (!before) lookAtRobot();
  if (status.finished_s !== null && !(before && before.finished_s !== null)) result = 'finished';
  if (status.phase !== 'up' && !(before && before.phase === status.phase)) result = status.phase;
  history10s.push(...m.samples);
  while (history10s.length && history10s[0].time < status.time_s - 10) history10s.shift();
}
function showStatus() {
  const s = status;
  const state = paused ? 'paused' : s.phase === 'up' ? (s.on_course ? 'course' : s.stepping ? 'walking' : 'standing') : s.phase;
  $('state').textContent = t(`s_${state}`);
  $('state').className = `state ${s.phase === 'up' ? (s.stepping ? 'good' : '') : s.phase === 'left' ? 'warn' : 'bad'}`;
  $('t-time').textContent = `${fmt(s.time_s, 1)} s`;
  $('t-speed').textContent = `${fmt(Math.hypot(s.measured[0], s.measured[1]))} m/s`;
  $('t-lean').textContent = `${fmt((s.tilt_rad * 180) / Math.PI, 1)}°`;
  $('t-height').textContent = `${fmt(s.height_m * 100, 1)} cm`;
  $('t-torque').textContent = `${fmt(s.torque_share * 100, 0)} %`;
  const left = Math.max(0, about.finish_x_m - s.position_m[0]);
  $('t-left').textContent = `${fmt(left, 1)} m`;
  $('t-falls').textContent = s.falls;
  $('result').textContent = result
    ? t(`r_${result}`).replace('{t}', fmt(s.finished_s ?? 0, 1)).replace('{d}', fmt(left, 1)) : '';
  $('result').className = `job ${result === 'finished' ? 'good' : 'bad'}`;
  $('l-estimate').hidden = own.state !== 'on';
  if (own.state === 'on' && Math.abs(s.time_s - own.shown) > 0.5) {
    own.shown = s.time_s;
    showOwn();
  }
  $('stand-up').disabled = s.phase === 'left' || !!(bench && bench.running);
  $('walk').classList.toggle('on', s.on_course);
}

const number = (id) => Number($(id).value);
function showValues() {
  const course = $('course').value;
  $('level-name').textContent = t(`v_${course}`);
  $('level-out').textContent = `${number('level')} ${course === 'slope' ? '°' : 'cm'}`;
  $('seed-out').textContent = number('seed');
  $('friction-out').textContent = fmt(number('friction'));
  $('speed-out').textContent = `${fmt(number('speed'))} m/s`;
  $('push-out').textContent = `${number('push')} N·s`;
  $('lift-out').textContent = `${number('lift')} cm`;
  $('period-out').textContent = `${fmt(number('period'))} s`;
}
function clearView() {
  status = null;
  result = null;
  history10s = [];
  trailCount = 0;
  pushShown.until = 0;
}
function start() {
  const options = { course: $('course').value, level: number('level'), seed: number('seed'), friction: number('friction') };
  send('start', { options, gait: [number('period'), number('lift') / 100] });
  run = null;
  clearView();
  keepInUrl(options);
  $('level-row').hidden = options.course === 'flat';
  $('seed-row').hidden = options.course !== 'rough';
  showValues();
}
function setLevels(level) {
  const [low, usual, high] = about.courses.find((c) => c.name === $('course').value).levels;
  Object.assign($('level'), { min: low, max: high, step: 1, value: level ?? usual });
}

$('course').onchange = () => { setLevels(); start(); };
$('level').oninput = $('seed').oninput = showValues;
$('level').onchange = $('seed').onchange = start;
$('friction').oninput = () => {
  call('setFriction', number('friction'));
  keepInUrl({ friction: number('friction') });
  showValues();
};
$('restart').onclick = start;
$('walk').onclick = () => {
  if (!status) return;
  if (status.phase === 'left' || status.position_m[0] > about.finish_x_m) start();
  else if (status.phase === 'fallen') call('standUp');
  result = null;
  call('walkCourse', number('speed'));
};
$('stop').onclick = () => call('drive', 0, 0, 0);
$('speed').oninput = () => {
  showValues();
  if (held.size) drive();
};
$('push').oninput = showValues;
$('lift').oninput = $('period').oninput = () => {
  call('setGait', number('period'), number('lift') / 100);
  showValues();
};
$('pushes').onclick = ({ target }) => {
  if (!target.dataset.push || !status) return;
  const [forward, left] = target.dataset.push.split(',').map(Number);
  call('push', forward * number('push'), left * number('push'));
  const a = status.heading_rad;
  pushShown = {
    until: status.time_s + 0.4,
    direction: new Vector3(Math.cos(a) * forward - Math.sin(a) * left, Math.sin(a) * forward + Math.cos(a) * left, 0),
  };
};
$('stand-up').onclick = () => { call('standUp'); result = null; };
$('pause').onclick = () => {
  paused = !paused;
  $('pause').textContent = t(paused ? 'resume' : 'pause');
  $('pause').classList.toggle('on', paused);
  sendPause();
};
const sendPause = () => send('pause', { paused, hidden: document.hidden });
document.addEventListener('visibilitychange', sendPause);
$('rate').onchange = () => send('rate', { rate: number('rate') });
for (const id of ['follow', 'forces']) $(id).onclick = () => $(id).classList.toggle('on');

// Driving: while a key or a button of the pad is held.
const MOVES = {
  KeyW: [1, 0, 0], KeyS: [-1, 0, 0], KeyA: [0, 1, 0], KeyD: [0, -1, 0], KeyQ: [0, 0, 1], KeyE: [0, 0, -1],
  ArrowUp: [1, 0, 0], ArrowDown: [-1, 0, 0], ArrowLeft: [0, 0, 1], ArrowRight: [0, 0, -1],
};
const held = new Set();
function drive() {
  const sum = [0, 0, 0];
  for (const code of held) MOVES[code].forEach((v, i) => { sum[i] += v; });
  const v = number('speed');
  call('drive', sum[0] * v, sum[1] * Math.min(v, about.max_command[1]), sum[2] * 0.8);
  document.querySelectorAll('#drive button').forEach((b) => b.classList.toggle('on', held.has(b.dataset.key)));
}
function hold(code, down) {
  if (!about || down === held.has(code)) return;
  if (down) held.add(code);
  else held.delete(code);
  drive();
}
const typing = (el) => el.matches('select, input');
addEventListener('keydown', (e) => {
  if (!MOVES[e.code] || e.ctrlKey || e.metaKey || e.altKey || typing(e.target)) return;
  e.preventDefault();
  hold(e.code, true);
});
addEventListener('keyup', (e) => MOVES[e.code] && hold(e.code, false));
addEventListener('blur', () => [...held].forEach((code) => hold(code, false)));
document.querySelectorAll('#drive button').forEach((b) => {
  b.onpointerdown = (e) => { b.setPointerCapture(e.pointerId); hold(b.dataset.key, true); };
  b.onpointerup = b.onpointercancel = b.onlostpointercapture = () => hold(b.dataset.key, false);
  b.oncontextmenu = (e) => e.preventDefault();
  b.onkeydown = (e) => ['Space', 'Enter'].includes(e.code) && (e.preventDefault(), hold(b.dataset.key, true));
  b.onkeyup = b.onblur = () => hold(b.dataset.key, false);
});
// A slider or menu that keeps the focus would take the arrow keys and letters.
document.querySelectorAll('input, select').forEach((el) => el.addEventListener('change', () => el.blur()));

// ---- Your own gait: what the worker last said about it ----------------------------------------
let own = { state: 'off', shown: 0 };
function showOwn() {
  const text = t(`own_${own.state}`);
  $('own').textContent = t(own.state === 'off' ? 'own_connect' : 'own_disconnect');
  $('own-url').disabled = $('lift').disabled = $('period').disabled = own.state !== 'off' || !!(bench && bench.running);
  $('own-state').textContent = own.error || text.replace('{name}', own.name).replace('{hz}', own.hz)
    .replace('{ms}', own.ms == null ? '…' : fmt(own.ms, 1));
  $('own-state').className = `job ${own.error ? 'bad' : own.state === 'on' ? 'good' : ''}`;
}
$('own').onclick = () => send('own', { url: own.state === 'off' ? $('own-url').value.trim() : null });

// ---- The evaluation (bench.js): { results, running: the worker's last { index, count, item }, end, error } ----
const { summarize, TASKS } = globalThis.LeggedSimBench;
let bench = null;
function taskName(name) {
  const { course, level } = TASKS.find((x) => x.name === name);
  return course ? `${t(`c_${course}`)} ${level}${course === 'slope' ? '°' : ' cm'}` : t(`k_${name}`);
}
function showBench() {
  const running = bench && bench.running;
  $('bench').textContent = t(running ? 'bench_stop' : 'bench_start');
  for (const id of ['bench-runs', 'course', 'level', 'seed', 'friction', 'walk', 'stop', 'restart', 'speed', 'push', 'own', 'rate']) $(id).disabled = !!running;
  document.querySelectorAll('#drive button, #pushes button').forEach((b) => { b.disabled = !!running; });
  if (!bench) return;
  let text = bench.error || (bench.end ? t(bench.end) : '');
  if (running && running.item) {
    text = t('b_running').replace('{i}', running.index + 1).replace('{n}', running.count)
      .replace('{task}', taskName(running.item.task)).replace('{who}', t(running.item.own ? 'b_own' : 'b_rne'));
  }
  $('bench-state').textContent = text;
  $('bench-state').className = `job ${bench.error ? 'bad' : bench.end === 'b_done' ? 'good' : ''}`;
  const { results } = bench;
  $('bench-save').hidden = !!running || !results.length;
  $('bench-table').hidden = !results.length;
  const gaits = ['own', 'rne'].filter((n) => results.some((r) => r.gait === n));
  const row = (label, cells, tag = 'td') => {
    const tr = document.createElement('tr');
    for (const [i, c] of [label, ...cells].entries()) {
      const el = tr.appendChild(document.createElement(i ? tag : 'th'));
      el.textContent = c.text ?? c;
      if (c.bad) el.className = 'bad';
    }
    return tr;
  };
  const value = (v, digits, unit) => (v === null ? '–' : `${fmt(v, digits)}${unit}`);
  const count = (s) => ({ text: `${s.successes}/${s.runs}`, bad: s.successes < s.runs });
  const cell = (n, task) => {
    const s = summarize(results, n, task);
    if (!s.runs) return '–';
    const more = s.withstood_n_s !== null ? value(s.withstood_n_s, 1, ' N·s') : value(s.speed_error_m_s && s.speed_error_m_s * 100, 1, ' cm/s');
    return { text: `${count(s).text} · ${more}`, bad: count(s).bad };
  };
  const head = document.createElement('thead');
  head.append(row('', gaits.map((n) => results.find((r) => r.gait === n).name), 'th'));
  const tasks = document.createElement('tbody');
  tasks.append(...[...new Set(results.map((r) => r.task))].map((x) => row(taskName(x), gaits.map((n) => cell(n, x)))));
  const total = document.createElement('tbody');
  const sums = gaits.map((n) => summarize(results, n));
  total.append(
    row(t('b_all'), sums.map(count)),
    row(t('b_error'), sums.map((s) => value(s.speed_error_m_s && s.speed_error_m_s * 100, 1, ' cm/s'))),
    row(t('b_cost'), sums.map((s) => value(s.cost, 2, ''))),
    row(t('b_push'), sums.map((s) => value(s.withstood_n_s, 1, ' N·s'))),
  );
  total.firstChild.className = 'total';
  $('bench-table').replaceChildren(head, tasks, total);
  const bad = results.filter((r) => !r.success && r.withstood_n_s === null)
    .map((r) => [r.name, taskName(r.task), t(`o_${r.outcome}`), ...(r.reason ? [r.reason] : [])].join(' · '));
  $('bench-bad').textContent = bad.length ? t('b_bad') + bad.join(' / ') : '';
}
$('bench').onclick = () => {
  if (bench && bench.running) {
    bench.running = null;
    bench.end = 'b_stopped';
    start();
  } else {
    bench = { results: [], running: { item: null } };
    if (paused) $('pause').click();
    run = null;
    clearView();
    send('bench', { seeds: Array.from({ length: number('bench-runs') }, (_, i) => i + 1) });
  }
  showOwn();
  showBench();
};
function onBench(m) {
  if (!bench || !bench.running) return;  // stopped meanwhile
  if (m.done) {
    bench.running = null;
    bench.end = 'b_done';
    bench.error = m.error;
    start();
    showOwn();
  } else if (m.result) bench.results.push(m.result);
  else bench.running = m;
  showBench();
}
$('bench-save').onclick = () => {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([JSON.stringify({ results: bench.results }, null, 1)], { type: 'application/json' }));
  a.download = 'gait.json';
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
};

function frame() {
  requestAnimationFrame(frame);
  if (!status) return;
  drawRobot();
  drawCharts();
  showStatus();
  controls.update();
  renderer.render(scene, camera);
}
function fail(error) {
  $('error').hidden = false;
  $('error').textContent = String(error.message || error);
}

const ready = new Promise((resolve) => {
  worker.onmessage = ({ data: m }) => {
    if (m.type === 'ready') resolve(m.about);
    else if (m.type === 'course') { run = m.run; clearView(); buildGround(m); }
    else if (m.type === 'frame') readFrame(m);
    else if (m.type === 'own') { own = { ...m, shown: 0 }; showOwn(); }
    else if (m.type === 'bench') onBench(m);
    else if (m.type === 'error') fail(m);
  };
  worker.onerror = fail;
});
try {
  applyLanguage();
  $('state').textContent = t('s_loading');
  [about] = await Promise.all([ready, loadRobot()]);
  $('course').append(...about.courses.map(({ name }) => Object.assign(document.createElement('option'), { value: name })));
  if (about.courses.some((c) => c.name === params.get('course'))) $('course').value = params.get('course');
  setLevels(params.get('level') ?? undefined);
  for (const id of ['seed', 'friction']) if (params.has(id)) $(id).value = params.get(id);
  applyLanguage();
  $('rate').onchange();
  start();
  requestAnimationFrame(frame);
} catch (error) {
  fail(error);
}
