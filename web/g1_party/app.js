// The page: draws the match (worker.js) with three.js, and passes on what the player wants.
import {
  BufferAttribute, BufferGeometry, CanvasTexture, Color, DirectionalLight, GLTFLoader, Group, HemisphereLight, Mesh,
  MeshBasicMaterial, MeshStandardMaterial, PCFShadowMap, PerspectiveCamera, Points, PointsMaterial, Quaternion, RingGeometry,
  Scene, SphereGeometry, SRGBColorSpace, Vector3, WebGLRenderer,
} from './pkg/three.js';
import { flipWindow, rank, tally, unpack } from './rules.js';

const $ = (id) => document.getElementById(id);

// ---- Words ------------------------------------------------------------------------------------
const WORDS = {
  en: {
    about: 'Steer the Unitree G1 through the gates and take the coins. It turns a moment after you press. Then call for the flip before the big jump!',
    loading: 'Loading', play: 'Ride!', watch: 'Watch the snowboard', bar: 'Play the bar jump', others: { stones: 'Watch: stones', race: 'Watch: race', bowling: 'Watch: bowling', archery: 'Watch: archery' },
    note: 'The robot is simulated in your browser: contacts, motors and balance, 1000 times a second or more.',
    best: 'Best', again: 'Again', next: 'Next course', menu: 'Menu', gates: 'Gates', coins: 'Coins', flips: 'Flip', time: 'Time', score: 'Score',
    won: 'Finish!', over: 'Time is up', fell: 'It fell', 'hit a tree': 'Hit a tree', 'left the deck': 'Off the deck', slow: 'slow motion', coach: 'The computer plays', lang: '日本語',
    says: {}, jump: 'JUMP!', flip: 'FLIP!', failed: 'This browser could not run the game: ',
  },
  ja: {
    about: '人型ロボット Unitree G1 をスノーボードで操縦します。旗の間を通ってコインを集めよう。曲がり始めは押してから一瞬遅れます。大ジャンプの前に「宙返り」を押そう！',
    loading: '読み込み中', play: '滑る！', watch: 'スノーボードを見る', bar: '棒ジャンプで遊ぶ', others: { stones: '足場渡りを見る', race: '障害物競走を見る', bowling: 'ボウリングを見る', archery: 'アーチェリーを見る' },
    note: 'ロボットの接触・モーター・バランスを、このブラウザの中で毎秒 1000 回以上計算しています。',
    best: 'ベスト', again: 'もう一回', next: '次のコース', menu: 'メニュー', gates: '旗', coins: 'コイン', flips: '宙返り', time: 'タイム', score: 'スコア',
    won: 'ゴール！', over: '時間切れ', fell: '転んだ！', 'hit a tree': '木にぶつかった！', 'left the deck': '台から出た！', slow: 'スロー再生中', coach: 'コンピュータが操縦中', lang: 'English',
    says: { 'Gate!': '通過！', BACKFLIP: '宙返り！', Coin: 'コイン' }, jump: 'ジャンプ！', flip: '宙返り！', failed: 'このブラウザではゲームを動かせませんでした: ',
  },
};
const keep = {
  get(key) { try { return localStorage.getItem(`g1_party_${key}`); } catch { return null; } },
  set(key, value) { try { localStorage.setItem(`g1_party_${key}`, value); } catch { /* It then forgets. */ } },
};
// The top page asks for its own language with ?lang=.
const asked = new URLSearchParams(location.search).get('lang');
let lang = WORDS[asked] ? asked : keep.get('lang') || (navigator.language.startsWith('ja') ? 'ja' : 'en');
const say = (key) => WORDS[lang][key] ?? key;

// ---- Drawing ----------------------------------------------------------------------------------
const renderer = new WebGLRenderer({ canvas: $('view'), antialias: true });
renderer.outputColorSpace = SRGBColorSpace;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = PCFShadowMap;
const scene = new Scene();
const camera = new PerspectiveCamera(41, 1, 0.1, 420);
const daylight = new HemisphereLight(0xdcebff, 0xc4d4ea, 1.9);
const sun = new DirectionalLight(0xfff3de, 2.6);
sun.castShadow = true;
sun.shadow.mapSize.set(1024, 1024);
sun.shadow.normalBias = 0.02;
sun.shadow.bias = -0.0005;
Object.assign(sun.shadow.camera, { left: -4, right: 4, top: 4, bottom: -4, near: 1, far: 30 });
const still = new Group();
const moving = new Group();
const robot = new Group();
scene.add(daylight, sun, sun.target, still, moving, robot);

/** A sky to look around in: `paint(up, turn)` gives the color at an elevation and a heading. */
function dome(paint) {
  const [width, height] = [1024, 512];
  const canvas = Object.assign(document.createElement('canvas'), { width, height });
  const context = canvas.getContext('2d');
  const image = context.createImageData(width, height);
  for (let row = 0; row < height; row++) {
    const up = (0.5 - (row + 0.5) / height) * Math.PI;
    for (let column = 0; column < width; column++) {
      image.data.set([...paint(up, (column / width) * 2 * Math.PI), 255], 4 * (row * width + column));
    }
  }
  context.putImageData(image, 0, 0);
  const map = new CanvasTexture(canvas);
  map.colorSpace = SRGBColorSpace;
  const mesh = new Mesh(new SphereGeometry(400, 48, 24), new MeshBasicMaterial({ map, side: 1, depthWrite: false, fog: false }));
  mesh.renderOrder = -1;
  mesh.visible = false;
  scene.add(mesh);
  return mesh;
}
const mix = (a, b, u) => a.map((v, k) => v + (b[k] - v) * Math.min(Math.max(u, 0), 1));
const day = dome((up, turn) => {
  const jag = (times, by) => (1 - Math.abs(Math.sin(turn * times + by))) ** 1.3;
  const ridge = 0.03 + 0.1 * jag(3.5, 0.4) + 0.05 * jag(9.5, 1.1) + 0.016 * jag(31, 0.2);
  if (up < 0) return [214, 230, 250];
  if (up < ridge) return mix([124, 158, 208], [244, 249, 255], up / ridge + 0.35 * jag(57, 0) - 0.2);
  return mix([176, 219, 255], [23, 105, 210], Math.sqrt(up / 1.1));
});
const night = dome((up) => mix([44, 62, 110], [8, 10, 26], Math.abs(up) * 1.6));

function dress(mesh, item) {
  mesh.material.color.setRGB(...item.color);
  // Without the film's exposure, glowing things would be white.
  mesh.material.emissive.setRGB(...item.glow).multiplyScalar(0.4);
  Object.assign(mesh.material, { roughness: item.roughness, metalness: item.metallic });
}
function shape(item) {
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(item.positions.slice(), 3));
  geometry.setAttribute('normal', new BufferAttribute(item.normals.slice(), 3));
  geometry.setIndex(new BufferAttribute(Uint32Array.from(item.indices), 1));
  return geometry;
}
function thing(item) {
  const mesh = new Mesh(shape(item), new MeshStandardMaterial({ side: 2 }));
  dress(mesh, item);
  return mesh;
}
function empty(group) {
  for (const mesh of [...group.children]) {
    group.remove(mesh);
    if (mesh.geometry) mesh.geometry.dispose();
    if (mesh.material) mesh.material.dispose();
  }
}

/** Sets an object to a place between two, each of 10 numbers from `at` on. */
const [turnA, turnB] = [new Quaternion(), new Quaternion()];
function place(object, a, b, u, at = 0) {
  object.position.set(...[0, 1, 2].map((k) => a[at + k] + (b[at + k] - a[at + k]) * u));
  turnA.fromArray(a, at + 3);
  object.quaternion.copy(turnA.slerp(turnB.fromArray(b, at + 3), u));
  object.scale.fromArray(a, at + 7);
}

const loader = new GLTFLoader();
const files = new Map();
const load = (name) => {
  if (!files.has(name)) files.set(name, loader.loadAsync(`./pkg/models/${name}`).then((file) => file.scene));
  return files.get(name);
};
let parts = [];
/** The robot's parts by name, once loaded; each game lists them in an order of its own. */
const holders = new Map();
async function dressRobot(names, run) {
  parts = [];
  const loaded = await Promise.all(names.map(load));
  if (run !== match.run) return;
  names.forEach((name, k) => {
    if (holders.has(name)) return;
    const mine = loaded[k].clone();
    mine.traverse((mesh) => { mesh.castShadow = mesh.isMesh; });
    const holder = new Group();
    holder.add(mine);
    robot.add(holder);
    holders.set(name, holder);
  });
  parts = names.map((name) => holders.get(name));
}

/** Snow from the board and sparks from coins: a pool of points. */
const SPECKS = 400;
const specks = { next: 0, at: new Float32Array(3 * SPECKS).fill(-1e4), color: new Float32Array(3 * SPECKS), goes: new Float32Array(3 * SPECKS), left: new Float32Array(SPECKS) };
const cloud = new Points(new BufferGeometry(), new PointsMaterial({ size: 0.055, vertexColors: true }));
cloud.geometry.setAttribute('position', new BufferAttribute(specks.at, 3));
cloud.geometry.setAttribute('color', new BufferAttribute(specks.color, 3));
cloud.frustumCulled = false;
scene.add(cloud);
function speck(at, goes, color, lasts) {
  const k = specks.next;
  specks.next = (k + 1) % SPECKS;
  specks.at.set(at, 3 * k);
  specks.goes.set(goes, 3 * k);
  specks.color.set(color, 3 * k);
  specks.left[k] = lasts;
}
const spread = (by) => (Math.random() - 0.5) * 2 * by;
function drift(dt) {
  for (let k = 0; k < SPECKS; k++) {
    if (specks.left[k] <= 0) continue;
    specks.left[k] -= dt;
    specks.goes[3 * k + 1] -= 6 * dt;
    for (let axis = 0; axis < 3; axis++) specks.at[3 * k + axis] += specks.goes[3 * k + axis] * dt;
    if (specks.left[k] <= 0) specks.at[3 * k + 1] = -1e4;
  }
  cloud.geometry.attributes.position.needsUpdate = true;
  cloud.geometry.attributes.color.needsUpdate = true;
}

/** Where the board will be when a turn made now shows. */
const aim = new Mesh(new RingGeometry(0.22, 0.34, 28), new MeshBasicMaterial({ color: new Color(0xff4a1c), transparent: true, opacity: 0.85, side: 2, depthWrite: false }));
aim.rotation.x = -Math.PI / 2;
aim.visible = false;
scene.add(aim);

// ---- Sound ------------------------------------------------------------------------------------
let sound = null;
/** On iPhones only a touch may begin it. */
function hear() {
  const Context = window.AudioContext || window.webkitAudioContext;
  if (!Context) return;
  if (!sound) {
    const context = new Context();
    const noise = context.createBuffer(1, 2 * context.sampleRate, context.sampleRate);
    const samples = noise.getChannelData(0);
    for (let k = 0; k < samples.length; k++) samples[k] = Math.random() * 2 - 1;
    const wind = Object.assign(context.createBufferSource(), { buffer: noise, loop: true });
    const filter = Object.assign(context.createBiquadFilter(), { type: 'bandpass' });
    const loud = context.createGain();
    loud.gain.value = 0;
    wind.connect(filter).connect(loud).connect(context.destination);
    wind.start();
    sound = { context, filter, loud };
  }
  sound.context.resume().catch(() => {});
}
function notes(pitches, each = 0.07, type = 'square') {
  if (!sound) return;
  const { context } = sound;
  pitches.forEach((pitch, k) => {
    const [tone, loud] = [context.createOscillator(), context.createGain()];
    const at = context.currentTime + k * each;
    tone.type = type;
    tone.frequency.value = pitch;
    loud.gain.setValueAtTime(0.07, at);
    loud.gain.exponentialRampToValueAtTime(0.001, at + each * 2.2);
    tone.connect(loud).connect(context.destination);
    tone.start(at);
    tone.stop(at + each * 2.3);
  });
}
function wind(status) {
  if (!sound) return;
  const speed = status && status.snow && !ended ? status.seen.speed : 0;
  const now = sound.context.currentTime;
  sound.loud.gain.setTargetAtTime(Math.min(speed / 16, 1) * (status?.seen.in_air ? 0.05 : 0.1), now, 0.1);
  sound.filter.frequency.setTargetAtTime(300 + 90 * speed, now, 0.1);
}

// ---- The match --------------------------------------------------------------------------------
const worker = new Worker('worker.js');
let match = { run: 0, game: 'snowboard', seed: 1, coach: true };
let frames = [];
let shown = null;  // the status that is drawn
let clock = 0;     // simulated seconds drawn
let events = [];
let ended = false;
let demo = true;   // behind the title
const pressed = { left: false, right: false };
let steer = 0;
let flip = false;
let jump = 0;

const course = () => Number(keep.get('course') || 1);
function start(game, coach, seed = game === 'snowboard' ? course() : 1 + Math.floor(Math.random() * 1000)) {
  match = { run: match.run + 1, game, coach, seed };
  frames = [];
  shown = null;
  clock = 0;
  events = [];
  ended = false;
  steer = 0;
  flip = false;
  jump = 0;
  $('cheers').replaceChildren();
  $('end').hidden = true;
  $('title').hidden = !demo;
  $('lang').hidden = !demo;
  $('hud').hidden = demo;
  $('way').hidden = demo || game !== 'snowboard';
  $('pads').hidden = demo || coach;
  $('pads').className = game === 'snowboard' ? '' : 'one';
  // `wishes`: as many numbers as the game's skill has.
  worker.postMessage({ type: 'start', game, seed, coach, wishes: game === 'snowboard' ? [0, 0] : [0] });
  words();
}
function play(game, coach, seed) {
  demo = false;
  hear();
  start(game, coach, seed);
}

worker.onmessage = ({ data }) => {
  if (data.type === 'ready') {
    start('snowboard', true, 3);
    $('play').disabled = false;
    words();
  } else if (data.type === 'start' && data.run === match.run) {
    empty(still);
    empty(moving);
    for (const item of unpack(data.still)) {
      const mesh = thing(item);
      mesh.receiveShadow = true;
      still.add(mesh);
    }
    dressRobot(data.meshes, data.run).catch(fail);
  } else if (data.type === 'frame' && data.run === match.run) {
    frames.push({ ...data, items: unpack(data.moving) });
  } else if (data.type === 'error') fail(new Error(data.message));
};
worker.onerror = (event) => fail(new Error(event.message || 'worker'));
function fail(error) {
  $('error').hidden = false;
  $('error').textContent = say('failed') + error.message;
}

function cheer(event) {
  events.push(event);
  if (demo) return;
  const { text, points } = event;
  const great = text.startsWith('BACKFLIP') || text.startsWith('Finish');
  const line = document.createElement('p');
  // One line for a row of coins.
  if (text === 'Coin') for (const old of $('cheers').querySelectorAll('.coin')) old.remove();
  line.className = great ? 'big great' : text === 'Coin' ? 'big coin' : 'big';
  line.textContent = `${say('says')[text.replace(/!$/, '')] ?? say('says')[text] ?? text}${points ? ` +${points}` : ''}`;
  $('cheers').append(line);
  line.addEventListener('animationend', () => line.remove());
  setTimeout(() => line.remove(), 2000);
  if (text === 'Coin') notes([988, 1319]);
  else if (great) notes([523, 659, 784, 1047, 1319], 0.09);
  else notes([659, 880]);
  if (text === 'Coin' && shown) {
    for (let k = 0; k < 14; k++) speck([shown.follow[0] + spread(0.3), shown.follow[1] - 0.2 + spread(0.3), shown.follow[2] + spread(0.4)], [shown.seen.speed ?? 0, 2 + spread(2), spread(2)], [1, 0.72, 0.05], 0.7);
  }
}

function finish(status) {
  ended = true;
  if (demo) {
    const run = match.run;
    setTimeout(() => { if (demo && run === match.run) start('snowboard', true, 1 + Math.floor(Math.random() * 10)); }, 2500);
    return;
  }
  const won = status.outcome.end === 'won';
  if (!won) notes([330, 262, 196], 0.16, 'triangle');
  const best = Number(keep.get(`best_${match.game}`) || 0);
  if (!match.coach && status.score > best) keep.set(`best_${match.game}`, status.score);
  const run = match.run;
  setTimeout(() => {
    if (run !== match.run) return;
    const { gates, coins, flips } = tally(events);
    const lines = match.game === 'snowboard' ? [['gates', `${gates} / 4`], ['coins', `${coins} / 12`], ['flips', flips ? '+50' : '–']] : [];
    lines.push(['time', `${status.time_s.toFixed(1)} s`], ['score', status.score], ['best', match.coach ? best : Math.max(best, status.score)]);
    $('rank').hidden = match.game !== 'snowboard';
    $('rank').textContent = rank(status.score, won);
    $('result').textContent = won ? say('won') : status.outcome.end === 'lost' ? say(status.outcome.why) : say('over');
    $('sums').replaceChildren(...lines.map(([name, value]) => {
      const line = document.createElement('li');
      line.append(Object.assign(document.createElement('span'), { textContent: say(name) }), Object.assign(document.createElement('span'), { textContent: value }));
      return line;
    }));
    $('pads').hidden = true;
    $('end').hidden = false;
    $('again').focus();
  }, won ? 1500 : 1300);
}

/** What the player wants, for the next steps of the match. */
function wish(dt) {
  if (match.coach || ended || !shown) return;
  if (match.game === 'snowboard') {
    const to = Number(pressed.right) - Number(pressed.left);
    // A tap steers a little, holding steers fully.
    const by = (to === 0 ? 5 : 3.2) * dt;
    steer += Math.min(Math.max(to - steer, -by), by);
    worker.postMessage({ type: 'skill', skill: [steer, Number(flip)] });
  } else {
    jump = Math.max(0, jump - dt);
    worker.postMessage({ type: 'skill', skill: [Number(jump > 0)] });
  }
}
function act() {
  if (match.game !== 'snowboard') jump = 0.1;
  else if (shown && flipWindow(shown.seen) !== null) {
    if (!flip) notes([440, 880]);
    flip = true;
  }
}

const HELD = { ArrowLeft: 'left', a: 'left', ArrowRight: 'right', d: 'right' };
addEventListener('keydown', (event) => {
  if (HELD[event.key]) pressed[HELD[event.key]] = true;
  if ((event.key === ' ' || event.key === 'ArrowUp') && !$('pads').hidden) {
    event.preventDefault();
    act();
  }
});
addEventListener('keyup', (event) => { if (HELD[event.key]) pressed[HELD[event.key]] = false; });
for (const side of ['left', 'right']) {
  const button = $(side);
  const hold = (on) => (event) => {
    event.preventDefault();
    pressed[side] = on;
    button.classList.toggle('on', on);
  };
  button.addEventListener('pointerdown', hold(true));
  for (const name of ['pointerup', 'pointercancel', 'lostpointercapture']) button.addEventListener(name, hold(false));
}
$('act').addEventListener('pointerdown', (event) => { event.preventDefault(); act(); });
addEventListener('contextmenu', (event) => event.preventDefault());
addEventListener('blur', () => { pressed.left = pressed.right = false; });
document.addEventListener('visibilitychange', () => {
  worker.postMessage({ type: 'pause', paused: document.hidden });
  if (sound) sound.context[document.hidden ? 'suspend' : 'resume']().catch(() => {});
});

$('play').onclick = () => play('snowboard', false);
$('again').onclick = () => play(match.game, match.coach, match.game === 'snowboard' ? match.seed : undefined);
$('next').onclick = () => {
  if (match.game === 'snowboard') keep.set('course', (match.seed % 10) + 1);
  play(match.game, match.coach);
};
$('menu').onclick = () => { demo = true; start('snowboard', true, 3); };
$('lang').onclick = () => { lang = lang === 'ja' ? 'en' : 'ja'; keep.set('lang', lang); words(); };
function words() {
  document.documentElement.lang = lang;
  for (const id of ['about', 'note', 'again', 'next', 'menu', 'lang']) $(id).textContent = say(id);
  $('play').textContent = say($('play').disabled ? 'loading' : 'play');
  $('act').textContent = say(match.game === 'snowboard' ? 'flip' : 'jump');
  const choices = [['bar', false, say('bar')], ['snowboard', true, say('watch')], ...Object.entries(say('others')).map(([game, name]) => [game, true, name])];
  $('more').replaceChildren(...choices.map(([game, coach, name]) => {
    const button = Object.assign(document.createElement('button'), { type: 'button', textContent: name, disabled: $('play').disabled });
    button.onclick = () => play(game, coach);
    return button;
  }));
}

// ---- Each picture -----------------------------------------------------------------------------
const follow = new Vector3();
const eye = new Vector3();
const focus = new Vector3();
const glide = (at, to, share, dt) => at.lerp(new Vector3(...to), 1 - (1 - share) ** (25 * dt));

function draw(dt) {
  // A step or two behind the match, so that there is one to go on to.
  const newest = frames.at(-1);
  if (!newest) return;
  const behind = newest.status.time_s - clock;
  clock += dt * (behind > 0.12 ? 1.5 : behind < 0.03 && !ended ? 0.8 : 1);
  clock = Math.min(Math.max(clock, newest.status.time_s - 0.3), newest.status.time_s);
  while (frames.length > 2 && frames[1].status.time_s <= clock) next(frames.shift());
  if (frames.length === 2 && frames[1].status.time_s <= clock) next(frames.shift());
  const [a, b] = [frames[0], frames[1] ?? frames[0]];
  const first = !shown;
  if (first || (frames.length === 1 && !a.told)) next(a);
  const span = b.status.time_s - a.status.time_s;
  const u = span > 0 ? Math.min(Math.max((clock - a.status.time_s) / span, 0), 1) : 0;
  robot.visible = parts.length > 0;
  parts.forEach((part, k) => place(part, a.poses, b.poses, u, 10 * k));
  a.items.forEach((item, k) => {
    let mesh = moving.children[k];
    if (!mesh) {
      mesh = thing(item);
      mesh.castShadow = true;
      mesh.frustumCulled = false;
      moving.add(mesh);
    } else if (mesh.from !== item) {
      const { position, normal } = mesh.geometry.attributes;
      if (position.array.length === item.positions.length) {
        position.array.set(item.positions);
        normal.array.set(item.normals);
        position.needsUpdate = normal.needsUpdate = true;
      } else {
        mesh.geometry.dispose();
        mesh.geometry = shape(item);
      }
      dress(mesh, item);
    }
    mesh.from = item;
    mesh.visible = true;
    place(mesh, item.place, (b.items[k] ?? item).place, u);
  });
  moving.children.slice(a.items.length).forEach((mesh) => { mesh.visible = false; });

  const { status } = a;
  const at = status.follow.map((v, k) => v + (b.status.follow[k] - v) * u);
  if (first) {
    follow.fromArray(at);
    eye.fromArray(status.eye);
    focus.fromArray(status.focus);
  }
  glide(follow, at, 0.3, dt);
  glide(eye, status.eye, 0.07, dt);
  glide(focus, status.focus, 0.07, dt);
  camera.position.copy(follow).add(eye);
  if (status.snow) camera.position.y = Math.max(camera.position.y, status.ground + 0.55);
  camera.lookAt(follow.clone().add(focus));
  [day.visible, night.visible] = [status.snow, !status.snow];
  day.position.copy(camera.position);
  night.position.copy(camera.position);
  daylight.intensity = status.snow ? 1.9 : 1.5;
  sun.target.position.copy(follow);
  sun.position.copy(follow).add(new Vector3(5, 12, 7));
  aim.visible = status.snow && !match.coach && !ended && status.seen.may_steer > 0.5;
  if (aim.visible) {
    aim.position.lerp(new Vector3(...status.soon).add(new Vector3(0, 0.05, 0)), Math.min(1, 12 * dt));
    if (aim.position.x < follow.x - 2) aim.position.fromArray(status.soon);
  }
  if (status.snow && status.seen.in_air < 0.5 && !ended && a.items[0]) {
    const [x, y, z] = a.items[0].place;
    const { speed } = status.seen;
    for (let k = 0; k < Math.floor(speed * dt * 14 + Math.random()); k++) {
      speck([x + spread(0.5), y + 0.03, z + spread(0.12)], [speed * 0.35, 0.6 + Math.random() * 1.2, spread(1.1)], [0.95, 0.98, 1], 0.5);
    }
  }
}

/** Takes note of a frame as it comes to be shown. */
function next(frame) {
  if (frame.told) return;
  frame.told = true;
  shown = frame.status;
  shown.score = Math.round(shown.score);
  shown.events.forEach(cheer);
  if (shown.outcome.end !== 'playing' && !ended) finish(shown);
}

let marked = 0;
function board(now) {
  if (!shown || demo) return;
  const window = match.game === 'snowboard' ? flipWindow(shown.seen) : null;
  const button = $('act');
  button.disabled = match.game === 'snowboard' && (window === null || flip);
  button.classList.toggle('now', window !== null && !flip);
  if (now - marked < 90) return;
  marked = now;
  $('score').textContent = shown.score;
  const best = keep.get(`best_${match.game}`);
  $('best').textContent = match.coach ? say('coach') : best ? `${say('best')} ${best}` : '';
  $('speed').textContent = shown.snow ? `${Math.round(shown.seen.speed * 3.6)} km/h` : '';
  // A step has to take less than the 20 ms that it plays.
  const slow = !ended && frames.at(-1)?.takes > 21;
  $('time').textContent = `${shown.time_s.toFixed(1)} s${slow ? ` · ${say('slow')}` : ''}`;
  if (shown.snow) $('way').firstElementChild.style.width = `${(100 * (320 - shown.seen.finish_ahead)) / 320}%`;
}

/** Fewer pixels where the graphics are too slow. */
let sharp = Math.min(devicePixelRatio, 2);
let slowness = 0;
function resize() {
  const [width, height] = [innerWidth, innerHeight];
  renderer.setPixelRatio(sharp);
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  // On a tall screen it is the width that has to show enough.
  camera.fov = Math.max(41, (Math.atan(Math.tan((20 * Math.PI) / 180) / camera.aspect) * 360) / Math.PI);
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
resize();
words();

let before = performance.now();
renderer.setAnimationLoop((now) => {
  const real = (now - before) / 1000;
  const dt = Math.min(Math.max(real, 0), 0.1);
  before = now;
  if (!document.hidden) slowness += 0.02 * (dt - slowness);
  if (slowness > 0.03 && sharp > 1 && now > 6000) {
    sharp = Math.max(1, sharp - 0.5);
    slowness = 0;
    resize();
  }
  wish(dt);
  draw(dt);
  drift(dt);
  wind(shown);
  board(now);
  renderer.render(scene, camera);
});
