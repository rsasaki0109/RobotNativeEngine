// The page: the 3D view (three.js), the robot's map and depth image, and the controls. The
// simulation runs in worker.js; this file only draws what it sends and forwards the controls.
import {
  AmbientLight, ArrowHelper, BoxGeometry, BufferAttribute, BufferGeometry, CanvasTexture, CapsuleGeometry, Color,
  CylinderGeometry, DirectionalLight, GLTFLoader, Group, HemisphereLight, Line,
  LineBasicMaterial, Mesh, MeshStandardMaterial, OrbitControls, PCFShadowMap, PerspectiveCamera,
  PlaneGeometry, Points, PointsMaterial, Raycaster, RingGeometry, MeshBasicMaterial, Scene, SphereGeometry,
  SRGBColorSpace, Vector2, Vector3, WebGLRenderer,
} from './vendor/three.js';
import { THINGS, drawThing } from './things.js';

const $ = (id) => document.getElementById(id);

// ---- Language ---------------------------------------------------------------------------------
const JA = {
  back: '← シミュレータ一覧',
  title: '移動マニピュレータ',
  lede: '家具のある部屋やオフィスで、アーム付きの車輪ロボットが Rapier の物理で動きます。ロボットが知っているのは自分の LiDAR、深度カメラ、ハンドカメラ、ジャイロ、車輪エンコーダから得たことだけです。RNE の 2D SLAM で地図を作り、RNE のコストマップ、A*、Dynamic Window で経路を計画して走り、物を自分で見つけて拾い、置きます。',
  'h-manip': 'ピック・アンド・プレース', item: '対象', pick: '拾う', fetch: '持ってくる…', place: 'ここに置く…', tidy: '全部片付ける…',
  'manip-hint': 'ロボットはカメラで対象を探し、近づいてつかみ、運びます。「持ってくる」と「ここに置く」は、続けて 3D ビューか地図で床またはテーブルの上の置き場所をクリックします。「全部片付ける」は広い床をクリックすると、すべての物をそこに並べて置きます。「シミュレーション」で日用品を選ぶと、キューブの代わりに日用品が置かれます。ロボットは大きさを知らないので、1 つずつハンドカメラで測り、上か横からつかみ、指で感じる必要な分だけの力で握ります。紙コップ、お菓子の箱、バナナは、強く握りすぎるとつぶれます。',
  'place-tip': '置き場所をクリック: 床かテーブルの上', 't-job': 'ピック・アンド・プレース',
  'c-depth': '台車の深度カメラ', 'c-wrist': 'ハンドカメラ', 'l-seen': 'ロボットが見た物体',
  can: '缶', bottle: 'ペットボトル', cup: 'コップ', 'snack box': 'お菓子の箱', ball: 'ボール', sponge: 'スポンジ', banana: 'バナナ', 'paper cup': '紙コップ',
  'red cube': '赤いキューブ', 'blue cube': '青いキューブ', 'green cube': '緑のキューブ', 'yellow cube': '黄色いキューブ',
  j_searching: '{item}を探しています', j_approaching: '{item}に近づいています', j_looking: 'ハンドカメラで{item}を見ています',
  j_grasping: '{item}をつかんでいます', j_lifting: '{item}を持ち上げています', j_place_approaching: '{item}を置き場所へ運んでいます',
  j_place_looking: '空いている平らな場所を探しています', j_placing: '{item}を置いています', j_retreating: 'アームを戻しています',
  j_done: '完了', j_failed: '失敗: ', j_none: 'なし', j_held: '持っている物', j_tidy: '片付け {n}/{of}: ',
  things: '拾う物', 'th-cubes': '色つきのキューブ', 'th-household': '日用品', 't-force': '握る力', 't-crushed': 'つぶれた物', 't-seen': '見分けた物と確かさ',
  'kind-things': '日用品', b_tidied: '片付けた数', b_crushed: 'つぶした数', o_tidied: '{of} 個のうち {n} 個', o_crushed: 'つぶした: {what}',
  'take-can': '缶を拾う', 'take-paper-cup': '紙コップを拾う', 'take-sponge': 'スポンジを拾う', 'take-ball': 'ボールを拾う', 'take-banana': 'バナナを拾う', 'take-snack-box': 'お菓子の箱を拾う',
  'take-bottle': 'ペットボトルを拾う', 'take-cup': 'コップを拾う', 'tidy-five': '5 個を片付ける', 'tidy-all': '8 個全部を片付ける', 'office-tidy': '4 個全部を片付ける',
  'bench-hint-things': '日用品: 部屋では、8 種類の物を 1 回に 1 つずつ拾い、続けて 5 個と 8 個全部を片付けます。オフィスでは 4 個全部を片付けます。大きさ、場所、向きは回ごとに変わります。頼んだ場所から 40 cm 以内の床に、つぶさずに置けた物を片付いたと数えます。',
  'h-drive': '台車', manual: '手動で運転', goal: 'ゴールをクリック', explore: '自動で探索', stop: '停止',
  'drive-hint': 'W A S D か矢印キーで運転します。ゴールモードでは床か地図をクリックします。',
  'h-own': '自作のプログラム', 'own-url': 'アドレス', 'own-connect': '接続', 'own-disconnect': '切断',
  'own-hint': '手元のプログラムに、センサの値とロボットの地図を毎回送り、内蔵の代わりに動かしてもらいます。真値は送りません。試すには、rne_bridge.py と見本のどちらかを同じフォルダに保存して実行します（numpy が必要）。dwa_nav.py は「ゴールをクリック」と「自動で探索」、pick_place.py は「拾う」「持ってくる」「ここに置く」を受け持ちます:',
  'own-protocol': 'プロトコル', own_off: 'すべて内蔵のプログラムが動かします。', own_connecting: '接続中… シミュレーションは待っています。',
  own_on: '{name} の担当: {tasks}。ほかは内蔵が動かします。', own_all: '{name} がすべて動かします。',
  k_goto: 'ゴールへの走行', k_explore: '探索', k_pick: '拾う', k_place: '置く', k_fetch: '持ってくる', k_tidy: '片付ける', j_own: '{name}: ', own_waiting: '{name} の返事を待っています…',
  't-own': '自作の推定誤差', 't-trial': '最後の走行', by_own: '自作', by_rne: 'RNE',
  o_driving: '走行中', o_done: '完了', o_failed: '失敗', o_stopped: '中止', o_bumps: '接触 {n}', o_error: 'ゴールまで {d} cm',
  'h-bench': '評価', 'bench-kind': '評価するもの', 'kind-nav': 'ナビゲーション', 'kind-arm': 'ピック・アンド・プレース', 'bench-runs': '課題ごとの回数', 'bench-start': '評価を始める', 'bench-stop': '評価をやめる',
  'bench-save': '結果を保存 (JSON)',
  'bench-hint': '「シミュレーション」で選んだ場所で、毎回、地図が空の状態から始め、このコンピュータで出せる速さで進めます。担当する自作のプログラムを接続していると、同じ課題を自作と RNE の両方が行います。人に触れたら失敗です。時間と距離とずれは成功した回の平均です。',
  'bench-hint-nav': 'ナビゲーション: 部屋は 12 課題、オフィスは 8 課題で、最後の 4 つ（オフィスは 3 つ）では 3 人が歩き回ります。時間内にゴールから 25 cm 以内で止まれば成功です（探索は床を 55 m²、オフィスでは 90 m² 見れば成功）。',
  'bench-hint-arm': 'ピック・アンド・プレース: 部屋は 8 課題（最後の 1 つは 3 人が歩き回る）、オフィスは 4 課題です。時間内にキューブを持ち上げるか、頼んだ場所から 15 cm 以内の正しい高さに置いて放せば成功です。',
  b_running: '{i}/{n}: {task}（{who}）', b_done: '評価が終わりました', b_stopped: '途中でやめました', b_all: '全体', b_time: '時間', b_dist: '距離', b_bumps: '接触', b_off: '置いた位置のずれ', o_off: '頼んだ場所から {d} cm',
  b_success: '成功', b_bad: '成功しなかった回: ', o_timeout: '時間切れ', o_error_run: 'エラー',
  'pick-near': '近くの物を拾う', 'pick-floor': '床の物を拾う', 'pick-high': '高いテーブルの物を拾う', 'to-floor': 'テーブル→床',
  'to-low-table': '床→低いテーブル', 'to-high-table': '別室の高いテーブルへ', 'from-far': '遠い部屋から持ってくる', 'people-to-floor': '人あり: 寝室の床へ',
  'office-pick-floor': '床の物を拾う', 'office-pick-low': '低いテーブルの物を拾う', 'office-to-room': '会議室の床へ', 'office-to-desk': '別の部屋の机へ',
  'living-room': 'リビングの奥', behind: '真後ろ', bedroom: '寝室', kitchen: 'キッチン', 'around-table': 'テーブルを回る',
  'kitchen-to-bedroom': 'キッチン→寝室', 'bedroom-to-shelf': '寝室→本棚', explore_task: '探索',
  'office-room': '奥の部屋', 'office-next-room': '隣の部屋', 'office-cubicle': '仕切り席', 'office-store': '倉庫', 'office-explore': '探索',
  'office-people-room': '人あり: 奥の部屋', 'office-people-cubicle': '人あり: 仕切り席', 'office-people-store': '人あり: 倉庫',
  'place-in': '場所', 'pl-apartment': '部屋', 'pl-office': 'オフィス',
  'people-bedroom': '人あり: 寝室', 'people-kitchen': '人あり: キッチン', 'people-kitchen-to-bedroom': '人あり: キッチン→寝室',
  'people-bedroom-to-shelf': '人あり: 寝室→本棚', b_people: '人への接触', o_person: '人に接触',
  people: '歩き回る人の数', 'l-people': '人 (真の位置)', 't-people': '人への接触',
  'h-arm': 'アームとグリッパ', stow: '収納', ready: '構え', carry: '運搬', close: 'グリッパを閉じる', open: 'グリッパを開く',
  'reach-x': '台車からの前方距離', 'reach-y': '台車からの左方向', 'reach-z': '床からの高さ',
  reach: '手先をそこへ動かす', 'reach-hint': '手先は下向きです。スライダで指の間の点を指定します。',
  'reach-fail': '届きません。台車を近づけるか高さを変えてください。',
  'h-map': 'ロボットの地図', 'l-wall': 'LiDAR (SLAM)', 'l-depth': '深度カメラのみ', 'l-free': '空き',
  'l-near': '台車には近すぎる', 'l-est': '推定位置', 'l-truth': '真の位置',
  'h-depth': 'カメラ', 'h-sim': 'シミュレーション', speed: '速度', pause: '一時停止', resume: '再開',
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
  s_explore: 'Exploring', s_paused: 'Paused', nothing: 'nothing',
  'own-connect': 'Connect', 'own-disconnect': 'Disconnect', own_off: 'The built-in programs do everything.', own_all: '{name} does everything.',
  k_goto: 'driving to goals', k_explore: 'exploring', k_pick: 'picking up', k_place: 'putting down', k_fetch: 'fetching', k_tidy: 'tidying up', j_own: '{name}: ',
  own_connecting: 'Connecting… the simulation waits.', own_on: '{name} takes: {tasks}. The built-in programs do the rest.', own_waiting: 'Waiting for {name}…',
  by_own: 'yours', by_rne: 'RNE', o_driving: 'driving', o_done: 'done', o_failed: 'failed', o_stopped: 'stopped',
  o_bumps: '{n} bumps', o_error: '{d} cm from the goal', open: 'Open gripper', close: 'Close gripper',
  'bench-start': 'Run the evaluation', 'bench-stop': 'Stop the evaluation',
  b_running: '{i} of {n}: {task} ({who})', b_done: 'The evaluation is done', b_stopped: 'Stopped before the end', b_all: 'All', b_time: 'Time',
  b_dist: 'Distance', b_bumps: 'Bumps', b_off: 'Off the place', o_off: '{d} cm from the place', b_success: 'Success', b_bad: 'Not successful: ', o_timeout: 'out of time', o_error_run: 'error',
  'pick-near': 'Pick up nearby', 'pick-floor': 'Pick up off the floor', 'pick-high': 'Pick up off a high table', 'to-floor': 'Table to floor',
  'to-low-table': 'Floor to low table', 'to-high-table': 'To a high table next door', 'from-far': 'Fetch from a far room', 'people-to-floor': 'People: to the bedroom floor',
  'office-pick-floor': 'Pick up off the floor', 'office-pick-low': 'Pick up off a low table', 'office-to-room': 'To the meeting room floor', 'office-to-desk': 'To a desk in another room',
  'living-room': 'Far end of the room', behind: 'Right behind', bedroom: 'Bedroom', kitchen: 'Kitchen', 'around-table': 'Around the table',
  'kitchen-to-bedroom': 'Kitchen to bedroom', 'bedroom-to-shelf': 'Bedroom to shelf', explore_task: 'Explore',
  'office-room': 'Third room', 'office-next-room': 'Next room', 'office-cubicle': 'Cubicle', 'office-store': 'Store', 'office-explore': 'Explore',
  'office-people-room': 'People: third room', 'office-people-cubicle': 'People: cubicle', 'office-people-store': 'People: store',
  'people-bedroom': 'People: bedroom', 'people-kitchen': 'People: kitchen', 'people-kitchen-to-bedroom': 'People: kitchen to bedroom',
  'people-bedroom-to-shelf': 'People: bedroom to shelf', b_people: 'Bumps into people', o_person: 'touched a person',
  resume: 'Resume', pause: 'Pause', 'reach-fail': 'Out of reach: drive closer or change the height.',
  j_searching: 'Looking for the {item}', j_approaching: 'Driving up to the {item}', j_looking: 'Looking at the {item} with the hand camera',
  j_grasping: 'Grasping the {item}', j_lifting: 'Lifting the {item}', j_place_approaching: 'Carrying the {item} to the place',
  j_place_looking: 'Looking for a clear, flat spot', j_placing: 'Putting the {item} down', j_retreating: 'Pulling the arm back',
  j_done: 'Done', j_failed: 'Failed: ', j_none: 'none', j_held: 'what it holds', j_tidy: 'Tidying up, {n} of {of}: ',
  b_tidied: 'Things tidied up', b_crushed: 'Crushed', o_tidied: '{n} of {of}', o_crushed: 'crushed the {what}',
  'take-can': 'Take the can', 'take-paper-cup': 'Take the paper cup', 'take-sponge': 'Take the sponge', 'take-ball': 'Take the ball', 'take-banana': 'Take the banana',
  'take-snack-box': 'Take the snack box', 'take-bottle': 'Take the bottle', 'take-cup': 'Take the cup', 'tidy-five': 'Tidy up five', 'tidy-all': 'Tidy up all eight', 'office-tidy': 'Tidy up all four',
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
  showOwn();
  showBench();
  for (const o of $('item').options) o.textContent = itemName(o.value);
}
// Your own navigation: what the worker last said about it.
let own = { state: 'off' };
function showOwn() {
  const name = own.name || '';
  $('own').textContent = t(own.state === 'off' ? 'own-connect' : 'own-disconnect');
  $('own-url').disabled = own.state !== 'off';
  const tasks = own.tasks || [];
  const text = t(own.state === 'on' && tasks.length === 6 ? 'own_all' : `own_${own.state}`);
  $('own-state').textContent = own.error || text.replace('{name}', name).replace('{tasks}', tasks.map((x) => t(`k_${x}`)).join(lang === 'ja' ? '、' : ', '));
  $('own-state').className = `job ${own.error ? 'bad' : own.state === 'on' ? 'good' : ''}`;
}

// The evaluation (bench.js): { results, seeds, running: the worker's last { index, count, item }, end, error }.
const { summarize, GOAL_M, PLACE_M, AREA_M, KINDS } = globalThis.RobotSimBench;
let bench = null;
const taskName = (name) => t(name === 'explore' ? 'explore_task' : name);
function showBench() {
  const running = bench && bench.running;
  $('bench').textContent = t(running ? 'bench-stop' : 'bench-start');
  $('bench-runs').disabled = $('bench-kind').disabled = !!running;
  for (const id of ['pick', 'fetch', 'place', 'tidy', 'explore', 'stop', 'own', 'stow', 'ready', 'carry', 'grip', 'reach', 'speed', 'place-in', 'things', 'people', 'restart']) $(id).disabled = !!running;
  document.querySelectorAll('#modes button').forEach((b) => { b.disabled = !!running; });
  if (!bench) return;
  let text = bench.error || (bench.end ? t(bench.end) : '');
  if (running && running.item) {
    text = t('b_running').replace('{i}', running.index + 1).replace('{n}', running.count)
      .replace('{task}', taskName(running.item.task)).replace('{who}', t(running.item.own ? 'by_own' : 'by_rne'));
  }
  $('bench-state').textContent = text;
  $('bench-state').className = `job ${bench.error ? 'bad' : bench.end === 'b_done' ? 'good' : ''}`;
  const { results } = bench;
  $('bench-save').hidden = !!running || !results.length;
  $('bench-table').hidden = !results.length;
  const navs = ['own', 'rne'].filter((n) => results.some((r) => r.navigation === n));
  const row = (label, cells, tag = 'td') => {
    const tr = document.createElement('tr');
    for (const [i, c] of [label, ...cells].entries()) {
      const el = tr.appendChild(document.createElement(i ? tag : 'th'));
      el.textContent = c.text ?? c;
      if (c.bad) el.className = 'bad';
    }
    return tr;
  };
  const cell = (n, task) => {
    const s = summarize(results, n, task);
    if (!s.runs) return '–';
    return { text: `${s.successes}/${s.runs} · ${fmt(s.time_s, 1)} s`, bad: s.successes < s.runs };
  };
  const head = document.createElement('thead');
  head.append(row('', navs.map((n) => results.find((r) => r.navigation === n).name), 'th'));
  const tasks = document.createElement('tbody');
  tasks.append(...[...new Set(results.map((r) => r.task))].map((x) => row(taskName(x), navs.map((n) => cell(n, x)))));
  const total = document.createElement('tbody');
  const sums = navs.map((n) => summarize(results, n));
  total.append(
    row(`${t('b_all')}: ${t('b_success')}`, sums.map((s) => ({ text: `${s.successes}/${s.runs}`, bad: s.successes < s.runs }))),
    row(t('b_time'), sums.map((s) => `${fmt(s.time_s, 1)} s`)),
    row(t('b_dist'), sums.map((s) => `${fmt(s.distance_m, 1)} m`)),
    row(t('b_bumps'), sums.map((s) => ({ text: String(s.bumps), bad: s.bumps > 0 }))),
    row(t('b_people'), sums.map((s) => ({ text: String(s.person_bumps), bad: s.person_bumps > 0 }))),
  );
  if (bench.kind === 'pick-place') {
    total.append(row(t('b_off'), sums.map((s) => (s.off_m === null ? '–' : `${fmt(s.off_m * 100, 1)} cm`))));
  }
  if (bench.kind === 'household') {
    total.append(
      row(t('b_tidied'), sums.map((s) => (s.of ? { text: `${s.tidied}/${s.of}`, bad: s.tidied < s.of } : '–'))),
      row(t('b_crushed'), sums.map((s) => ({ text: String(s.crushed), bad: s.crushed > 0 }))),
    );
  }
  total.firstChild.className = 'total';
  $('bench-table').replaceChildren(head, tasks, total);
  const bad = results.filter((r) => !r.success).map((r) => {
    const parts = [r.name, taskName(r.task), t(r.outcome === 'error' ? 'o_error_run' : `o_${r.outcome}`)];
    if (r.error_m !== null) parts.push(t(bench.kind === 'pick-place' ? 'o_off' : 'o_error').replace('{d}', fmt(r.error_m * 100, 0)));
    if (r.mapped_m2 !== null) parts.push(`${fmt(r.mapped_m2, 0)} m²`);
    if (r.of) parts.push(t('o_tidied').replace('{n}', r.tidied).replace('{of}', r.of));
    if (r.crushed && r.crushed.length) parts.push(t('o_crushed').replace('{what}', r.crushed.map(itemName).join(', ')));
    if (r.person_bumps) parts.push(t('o_person'));
    if (r.reason) parts.push(r.reason);
    return parts.join(' · ');
  });
  $('bench-bad').textContent = bad.length ? t('b_bad') + bad.join(' / ') : '';
}
$('bench').onclick = () => {
  if (bench && bench.running) {
    bench.running = null;
    bench.end = 'b_stopped';
    start();
    return;
  }
  const seeds = Array.from({ length: Number($('bench-runs').value) }, (_, i) => i + 1);
  const kind = $('bench-kind').value;
  bench = { results: [], kind, seeds, running: { index: 0, count: 0, item: null } };
  latest = null;
  setMode('manual');
  if (paused) $('pause').click();
  showBench();
  send({ type: 'bench', seeds, place: $('place-in').value, kind });
};
function onBench(m) {
  if (!bench || !bench.running) return;  // stopped meanwhile
  if (m.done) {
    bench.running = null;
    bench.end = 'b_done';
    bench.error = m.error;
    start();
  } else if (m.result) {
    bench.results.push(m.result);
  } else {
    bench.running = m;
  }
  showBench();
}
$('bench-save').onclick = () => {
  const data = JSON.stringify({ goal_m: GOAL_M, place_m: PLACE_M, area_m: AREA_M, results: bench.results }, null, 1);
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([data], { type: 'application/json' }));
  a.download = `${bench.kind}.json`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
};
const itemName = (name) => (lang === 'ja' && JA[name]) || name;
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
scene.background = new Color(0x242e3a);
const camera = new PerspectiveCamera(50, 1, 0.05, 100);
camera.up.set(0, 0, 1);
const portrait = canvas.parentElement.clientWidth < canvas.parentElement.clientHeight;
camera.position.set(3.68, -0.45, 2.18);
const controls = new OrbitControls(camera, canvas);
controls.target.set(1.54, 2.35, 0.39);
if (portrait) {
  camera.position.set(0.26, -0.55, 2.06);
  controls.target.set(1.85, 2.37, 0.44);
}
controls.enableDamping = true;
const sky = new HemisphereLight(0xfff9f1, 0xbcafab, 1.85);
sky.position.set(0, 0, 1);
scene.add(sky);
scene.add(new AmbientLight(0xd9ebff, 0.52));
const sun = new DirectionalLight(0xffeddb, 2.0);
sun.castShadow = true;
sun.shadow.normalBias = 0.006;
sun.shadow.bias = -0.00015;
sun.shadow.radius = 3;
sun.shadow.mapSize.set(2048, 2048);
scene.add(sun, sun.target);

/** Fits the sun's shadows and the map to a plan of `w` by `d` metres. */
function fitPlan([w, d]) {
  sun.target.position.set(w / 2, d / 2, 0);
  sun.position.set(w / 2 + 3, d / 2 - 4, 8);
  const r = Math.hypot(w, d) / 2 + 1.6;
  Object.assign(sun.shadow.camera, { left: -r, right: r, top: r, bottom: -r, near: 1, far: 20 });
  sun.shadow.camera.updateProjectionMatrix();
  view = { x0: -0.5, y0: -0.5, x1: w + 0.5, y1: d + 0.5 };
  mapScale = mapCanvas.width / (view.x1 - view.x0);
  mapCanvas.height = Math.round(mapScale * (view.y1 - view.y0));
}

let bodies = [];
let robotBase = -1;
// Cache promises too, so a restart (or the second chair) can join a pending load.
// Clones share the cached geometry, materials and textures for the page's lifetime.
const models = new Map();
const loader = new GLTFLoader();
function model(name) {
  const file = name.replace(/ (left|right|1|2)$/, '').replaceAll(' ', '_');
  if (!models.has(file)) {
    const load = loader.loadAsync(`./models/${file}.glb`).then(({ scene: root }) => {
      root.rotation.x = Math.PI / 2; // glTF Y up to body Z up
      root.traverse((mesh) => {
        if (!mesh.isMesh) return;
        mesh.castShadow = name !== 'floor';
        mesh.receiveShadow = true;
        if (name === 'walls') {
          mesh.material.transparent = true;
          mesh.material.opacity = 0.68;
          mesh.material.depthWrite = false;
        }
      });
      return root;
    }).catch(() => null);
    models.set(file, load);
  }
  return models.get(file);
}

// Start the foreground assets while the worker initializes.
for (const name of ['floor', 'sofa', 'coffee table']) model(name);

// Soften the contact shadow under the chassis and tyres.
// Share a single decal across runs. It never participates in picking.
function contactShadow() {
  const texture = document.createElement('canvas');
  texture.width = texture.height = 128;
  const ctx = texture.getContext('2d');
  const fade = ctx.createRadialGradient(64, 64, 20, 64, 64, 64);
  fade.addColorStop(0, 'rgba(0,0,0,0.54)');
  fade.addColorStop(1, 'rgba(0,0,0,0)');
  ctx.fillStyle = fade;
  ctx.fillRect(0, 0, 128, 128);
  const material = new MeshBasicMaterial({ map: new CanvasTexture(texture), transparent: true, depthWrite: false });
  return new Mesh(new PlaneGeometry(0.82, 0.76), material);
}
const contact = contactShadow();
contact.visible = false;
scene.add(contact);

let surfaces = [];
let tableTops = [];
function markDestination(marker, [x, y]) {
  // Status has XY only. Drawing the ring at floor height shifts it in perspective.
  const top = tableTops.find(({ min, max }) =>
    x >= min[0] && x <= max[0] && y >= min[1] && y <= max[1]);
  marker.position.set(x, y, (top?.height_m ?? 0) + 0.01);
}

function buildScene(desc, layout) {
  tableTops = layout.surfaces;
  fitPlan(layout.size_m);
  for (const group of bodies) {
    scene.remove(group);
    // Only the first child (the collider proxy) owns its resources.
    group.children[0].traverse((mesh) => {
      if (mesh.isMesh) {
        mesh.geometry.dispose();
        for (const material of [mesh.material].flat()) material.dispose();
      }
    });
  }
  surfaces = [];
  bodies = desc.map((body, i) => {
    const group = new Group();
    group.userData.name = body.name;
    const thing = THINGS.includes(body.name);
    const proxy = thing ? drawThing(body) : new Group();
    group.add(proxy);
    if (body.name === 'robot base') robotBase = i;
    const plain = /^(person|office) /.test(body.name);  // no models: drawn by their colliders
    const walls = body.name === 'walls' || body.name === 'office walls';
    if (!body.dynamic && !walls) surfaces.push(proxy);
    for (const part of thing ? [] : body.parts) {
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
        transparent: walls,
        opacity: !walls ? 1 : plain ? 0.6 : 0.92,
        depthWrite: !(walls && plain),
      });
      const mesh = new Mesh(geometry, material);
      mesh.position.fromArray(part.pos);
      mesh.quaternion.fromArray(part.quat);
      mesh.castShadow = !/floor$/.test(body.name);
      mesh.receiveShadow = true;
      proxy.add(mesh);
    }
    scene.add(group);
    if (plain || thing) return group;
    model(body.name).then((root) => {
      if (!root || !group.parent) return; // failed or replaced by Restart
      const visual = root.clone();
      // The fixed fridge replaces the removable bay at the end of the counter.
      if (body.name === 'counter' && desc.some((b) => b.name === 'fridge')) {
        visual.traverse((part) => {
          if (part.material?.name === 'End bay') part.visible = false;
        });
      }
      // Half a turn around body X puts the tread hub and the pad on the opposite side.
      if (body.name.endsWith(' right')) visual.rotateX(Math.PI);
      group.add(visual);
      proxy.visible = false;
    });
    return group;
  });
}

function points(color, size) {
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(new Float32Array(0), 3));
  const p = new Points(geometry, new PointsMaterial({ color, size, sizeAttenuation: true, transparent: true, depthWrite: false }));
  p.frustumCulled = false;
  p.renderOrder = 1; // Keep returns bright through translucent walls.
  scene.add(p);
  return p;
}
const lidarPoints = points(0xff5d8f, 0.045);
const depthPoints = points(0x4fb6e0, 0.03);
// Reuse the GPU buffers across sensor updates and restarts.
function setPoints(p, data) {
  let position = p.geometry.getAttribute('position');
  if (!position || position.array.length < data.length) {
    p.geometry.dispose();
    position = new BufferAttribute(new Float32Array(data.length), 3);
    p.geometry.setAttribute('position', position);
  }
  position.array.set(data);
  position.needsUpdate = true;
  p.geometry.setDrawRange(0, data.length / 3);
}
const pathLine = new Line(new BufferGeometry(), new LineBasicMaterial({ color: 0x6cc48a }));
pathLine.frustumCulled = false;
scene.add(pathLine);
const goalRing = new Mesh(new RingGeometry(0.14, 0.2, 32), new MeshBasicMaterial({ color: 0xf2c14e }));
goalRing.visible = false;
scene.add(goalRing);
// Where the robot believes each object is: a ring around it in the object's colour.
const seenMarkers = new Map();
function showSeen(objects) {
  // Those of the other set, before Restart.
  for (const [name, ring] of seenMarkers) ring.visible = objects.some((o) => o.name === name);
  for (const o of objects) {
    let ring = seenMarkers.get(o.name);
    if (!ring) {
      ring = new Mesh(new RingGeometry(0.06, 0.08, 24), new MeshBasicMaterial({ color: o.rgb, depthTest: false, transparent: true, opacity: 0.9 }));
      ring.renderOrder = 2;
      scene.add(ring);
      seenMarkers.set(o.name, ring);
    }
    ring.visible = !!o.at && !o.held;
    ring.material.opacity = 0.25 + 0.65 * o.sure;  // faint while it is not sure
    if (o.at) ring.position.set(o.at[0], o.at[1], o.at[2] + 0.04);
  }
}
const placeMarker = new Mesh(new RingGeometry(0.08, 0.12, 4), new MeshBasicMaterial({ color: 0xf2c14e, depthTest: false }));
placeMarker.renderOrder = 2;
placeMarker.visible = false;
scene.add(placeMarker);
// The area things are tidied up to.
const areaRing = new Mesh(new RingGeometry(AREA_M - 0.012, AREA_M, 64), new MeshBasicMaterial({ color: 0xf2c14e }));
areaRing.visible = false;
scene.add(areaRing);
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
let view = { x0: -0.5, y0: -0.5, x1: 10.5, y1: 8.5 };  // the part of the world on it
let mapScale = mapCanvas.width / (view.x1 - view.x0);
const toMapPx = (x, y) => [(x - view.x0) * mapScale, (view.y1 - y) * mapScale];
const fromMapPx = (px, py) => [view.x0 + px / mapScale, view.y1 - py / mapScale];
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
  for (const o of status.objects) {
    if (!o.at || o.held) continue;
    const [x, y] = toMapPx(o.at[0], o.at[1]);
    mapCtx.fillStyle = `#${o.rgb.toString(16).padStart(6, '0')}`;
    mapCtx.fillRect(x - 4, y - 4, 8, 8);
    mapCtx.strokeStyle = '#0b0d0f';
    mapCtx.lineWidth = 1;
    mapCtx.strokeRect(x - 4, y - 4, 8, 8);
  }
  if (status.job && status.job.place) {
    const [x, y] = toMapPx(status.job.place[0], status.job.place[1]);
    mapCtx.beginPath();
    mapCtx.moveTo(x - 6, y - 6); mapCtx.lineTo(x + 6, y + 6);
    mapCtx.moveTo(x + 6, y - 6); mapCtx.lineTo(x - 6, y + 6);
    mapCtx.strokeStyle = '#f2c14e';
    mapCtx.lineWidth = 2;
    mapCtx.stroke();
  }
  triangle(mapCtx, status.truth, '#ffffff', 9);
  triangle(mapCtx, status.estimate, '#5aa9f0', 7);
  for (const [x, y] of status.people) {
    mapCtx.fillStyle = '#e08ad0';
    mapCtx.beginPath();
    mapCtx.arc(...toMapPx(x, y), 5, 0, 2 * Math.PI);
    mapCtx.fill();
  }
  if (status.own_pose) triangle(mapCtx, status.own_pose, '#f2c14e', 5);
}
mapCanvas.addEventListener('click', (e) => {
  const r = mapCanvas.getBoundingClientRect();
  const [x, y] = fromMapPx((e.clientX - r.left) * mapCanvas.width / r.width, (e.clientY - r.top) * mapCanvas.height / r.height);
  if (PLACING.includes(mode)) sendPlace(x, y);
  else sendGoal(x, y);
});

// ---- Depth image ------------------------------------------------------------------------------------
const depthCtx = $('depth').getContext('2d');
function drawDepth(rgba) {
  if (rgba.length !== 64 * 40 * 4) return;
  depthCtx.putImageData(new ImageData(new Uint8ClampedArray(rgba.buffer, rgba.byteOffset, rgba.length), 64, 40), 0, 0);
}
const wristCtx = $('wrist').getContext('2d');
function drawWrist(rgba) {
  if (rgba.length !== 48 * 48 * 4) return;
  wristCtx.putImageData(new ImageData(new Uint8ClampedArray(rgba.buffer, rgba.byteOffset, rgba.length), 48, 48), 0, 0);
}

// ---- Controls -----------------------------------------------------------------------------------------
const worker = new Worker('worker.js');
let mode = 'manual';
let gripperClosed = false;
let paused = false;
let follow = true;
const keys = new Set();
const send = (m) => worker.postMessage(m);

/** The modes that wait for a click on a place to put things. */
const PLACING = ['fetch', 'place', 'tidy'];
function setMode(m) {
  mode = m;
  document.querySelectorAll('[data-mode]').forEach((b) => b.classList.toggle('on', b.dataset.mode === m));
  $('tip').hidden = m !== 'goal';
  $('place-tip').hidden = !PLACING.includes(m);
}
document.querySelectorAll('#modes [data-mode]').forEach((b) => {
  b.onclick = () => {
    setMode(b.dataset.mode);
    if (b.dataset.mode === 'manual') send({ type: 'stop' });
  };
});
$('explore').onclick = () => { setMode('auto'); send({ type: 'explore' }); };
$('pick').onclick = () => { setMode('auto'); send({ type: 'pick', item: $('item').value }); };
$('fetch').onclick = () => setMode(mode === 'fetch' ? 'manual' : 'fetch');
$('place').onclick = () => setMode(mode === 'place' ? 'manual' : 'place');
$('tidy').onclick = () => setMode(mode === 'tidy' ? 'manual' : 'tidy');
function sendPlace(x, y) {
  if (mode === 'fetch') send({ type: 'fetch', item: $('item').value, x, y });
  else send({ type: mode, x, y });
  setMode('auto');
}
$('stop').onclick = () => { send({ type: 'stop' }); setMode('manual'); };
function sendGoal(x, y) {
  if (bench && bench.running) return;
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

// Picking a destination in the 3D view; dragging still orbits.
const raycaster = new Raycaster();
let down = null;
canvas.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; });
canvas.addEventListener('pointerup', (e) => {
  const placing = PLACING.includes(mode);
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5 || (mode !== 'goal' && !placing)) return;
  const r = canvas.getBoundingClientRect();
  const ndc = new Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  raycaster.setFromCamera(ndc, camera);
  // Raycaster visits invisible children. The fixed collider proxies keep the exact
  // work surfaces pickable through trim, markers, the arm and loose objects.
  const [hit] = raycaster.intersectObjects(surfaces, true);
  if (hit) (placing ? sendPlace : sendGoal)(hit.point.x, hit.point.y);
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
$('own').onclick = () => {
  const url = own.state === 'off' ? $('own-url').value.trim() : null;
  send({ type: 'own', url });
};
$('speed').onchange = () => send({ type: 'speed', factor: Number($('speed').value) });
$('pause').onclick = () => { paused = !paused; send({ type: 'pause', paused }); applyLanguage(); };
$('people').onchange = $('things').onchange = $('place-in').onchange = () => start();
$('restart').onclick = () => start();
$('follow').onclick = () => { follow = !follow; $('follow').classList.toggle('on', follow); };

// ---- Frames from the worker --------------------------------------------------------------------------------
let latest = null;
let rate = null;
const fmt = (v, d = 2) => (v == null || !Number.isFinite(v) ? '–' : v.toFixed(d));
function jobText(job) {
  if (!job) return ['', ''];
  const stage = typeof job.stage === 'string' ? job.stage : Object.keys(job.stage)[0];
  const ended = stage === 'done' || stage === 'failed';
  const item = job.item ? itemName(job.item) : t('j_held');
  let text = t(`j_${stage}`).replace('{item}', item).replace('{name}', own.name || '');
  if (job.tidy && !ended) text = t('j_tidy').replace('{n}', job.tidy.tidied).replace('{of}', job.tidy.of) + text;
  if (stage === 'own') text += job.stage.own.note || '…';
  if (stage === 'failed') text += job.stage.failed.reason;
  if (job.attempts > 0 && !ended) text += ` (${job.attempts + 1})`;
  return [text, stage === 'done' ? 'good' : stage === 'failed' ? 'bad' : ''];
}
function stateText(s) {
  if (paused) return [t('s_paused'), 'warn'];
  if (s.job) return jobText(s.job);
  if (!s.autonomous) return [t('s_manual'), ''];
  const nav = typeof s.nav === 'string' ? s.nav : Object.keys(s.nav)[0];
  if (nav === 'failed') return [t('s_failed') + s.nav.failed.reason, 'bad'];
  if (nav === 'driving' && s.task === 'explore') return [t('s_explore'), ''];
  return [t(`s_${nav}`), nav === 'reached' || nav === 'explored' ? 'good' : ''];
}
function trialText(r) {
  if (!r) return t('j_none');
  const parts = [t(r.own ? 'by_own' : 'by_rne'), t(`o_${r.outcome}`), `${fmt(r.time_s, 1)} s`, `${fmt(r.distance_m, 1)} m`,
    t('o_bumps').replace('{n}', r.bumps)];
  if (r.error_m != null) parts.push(t('o_error').replace('{d}', fmt(r.error_m * 100, 0)));
  return parts.join(' · ');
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
  $('r-people').hidden = !s.people.length;
  $('v-people').textContent = String(s.person_bumps);
  $('r-own').hidden = s.own_error_m == null;
  $('v-own').textContent = s.own_error_m == null ? '–' : `${fmt(s.own_error_m * 100, 1)} cm`;
  $('v-trial').textContent = trialText(s.trial);
  $('v-hold').textContent = s.holding ? itemName(s.holding) : t('nothing');
  $('v-force').textContent = s.gripper_closed ? `${fmt(s.grip_force_n, 0)} N` : '–';
  $('r-crushed').hidden = !s.crushed.length;
  $('v-crushed').textContent = s.crushed.map(itemName).join(', ');
  const seen = s.objects.filter((o) => o.at && !o.held);
  $('v-seen').textContent = seen.map((o) => `${itemName(o.name)} ${fmt(o.sure * 100, 0)} %`).join(', ') || '–';
  const [job, jobCls] = jobText(s.job);
  // While it tidies up, what it is doing now is in the title above.
  const tidied = s.job && s.job.tidy && t('o_tidied').replace('{n}', s.job.tidy.tidied).replace('{of}', s.job.tidy.of);
  $('v-job').textContent = tidied || (s.job ? job : t('j_none'));
  $('job').textContent = job;
  $('job').className = `job ${jobCls}`;
  if (s.objects.map((o) => o.name).join() !== [...$('item').options].map((o) => o.value).join()) {
    $('item').replaceChildren(...s.objects.map((o) => new Option(itemName(o.name), o.name)));
  }
  const deg = (r) => (r * 180 / Math.PI).toFixed(0).padStart(4);
  $('joints').textContent = `q° ${s.arm.map(deg).join(' ')} · gap ${fmt(s.gripper_gap_m * 100, 1)} cm`;
}

worker.onmessage = (event) => {
  const m = event.data;
  if (m.type === 'ready') start();
  else if (m.type === 'scene') buildScene(m.scene, m.layout);
  else if (m.type === 'error') { $('error').hidden = false; $('error').textContent = m.message; }
  else if (m.type === 'bench') onBench(m);
  else if (m.type === 'own') {
    if (own.state === 'connecting' && m.state === 'on') {
      if (m.tasks.includes('goto')) setMode('goal');
      // The evaluation it can take part in.
      const kind = Object.keys(KINDS).find((k) => KINDS[k].every((x) => m.tasks.includes(x)));
      if (kind) $('bench-kind').value = kind;
    }
    own = m;
    showOwn();
  }
  else if (m.type === 'reach') $('reach-note').textContent = m.ok ? (lang === 'ja' ? JA['reach-hint'] : english.get($('reach-note'))) : t('reach-fail');
  else if (m.type === 'frame') {
    const p = m.poses;
    for (let i = 0; i < bodies.length; i++) {
      bodies[i].position.set(p[7 * i], p[7 * i + 1], p[7 * i + 2]);
      bodies[i].quaternion.set(p[7 * i + 3], p[7 * i + 4], p[7 * i + 5], p[7 * i + 6]);
    }
    const base = bodies[robotBase];
    contact.visible = true;
    contact.position.set(base.position.x, base.position.y, 0.001);
    contact.rotation.z = base.rotation.z;
    if (m.lidar) setPoints(lidarPoints, m.lidar);
    if (m.depth) setPoints(depthPoints, m.depth);
    if (m.depthImage) drawDepth(m.depthImage);
    if (m.wristImage) drawWrist(m.wristImage);
    bodies.forEach((body) => {
      // Squeezed flat between the fingers, more or less.
      if (m.status.crushed.includes(body.userData.name)) body.scale.set(0.75, 0.75, 1);
    });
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
  send({ type: 'start', options: { place: $('place-in').value, things: $('things').value, people: Number($('people').value) } });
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
    setPoints(pathLine, pts);
    showSeen(s.objects);
    const tidying = !!(s.job && s.job.tidy);
    areaRing.visible = tidying;
    if (tidying) markDestination(areaRing, s.job.place);
    placeMarker.visible = !!(s.job && s.job.place) && !tidying;
    if (placeMarker.visible) markDestination(placeMarker, s.job.place);
    goalRing.visible = !!s.goal;
    if (s.goal) markDestination(goalRing, s.goal);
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
