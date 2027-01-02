// The page: controls, the two workers (worker.js: sensors and odometry; backend_worker.js: the
// graph backend) and the three.js view of the scene, the scan, the map, the trajectories and the
// loop edges. The world is z-up, in metres.
import * as THREE from './vendor/three.js';
import { OrbitControls, GLTFLoader } from './vendor/three.js';
import * as share from './share.js';
import { Look } from './look.js';
import { Compare } from './compare.js';
import { batch } from './batch.js';
import { Robot, Crowd } from './robots.js';

const { SCENES, PLATFORMS, withFittings, withCrate, crateFor, startOf } = self.LidarSimScenes;
const { readGlb, writeGlb, triangulateScene } = self.LidarSimGltf;
const { Track, compose } = self.LidarSimPipeline;
const { sceneMovers, startStates } = self.LidarSimMovers;

// --- text --------------------------------------------------------------------------------------
const TEXT = {
  ja: {
    title: 'LiDAR SLAM シミュレータ',
    lede: 'Robot Native Engine が模擬する Livox Mid-360 と IMU を持ってシーンを移動し、lidar_slam の RKO-LIO オドメトリと graph_based_slam バックエンド（ROS 2 ノードと同じ C++ を WebAssembly にしたもの）が地図を作ります。真値と比べて誤差を見られます。',
    h_world: 'ワールド', scene: 'シーン', platform: 'プラットフォーム', drive: '移動',
    drive_auto: 'ルートを自動走行', drive_manual: '手動（W A S D または矢印キー）', laps: '周回数',
    brake: 'スキャンに映った物の前で止まる', brake_off: '止まらない（ぶつかる）', brake_seen: 'いま見えている物で止まる', brake_wary: '前に見た物も覚えて止まる',
    brake_hint: '進む先に点があれば、手前で止まります（よけません）。「前に見た物も覚えて」では、スプーフィングで隠されても、そこにあった物を覚えています（緑色で描きます）。前方の多くが急に見えなくなった間は、ゆっくり進みます。一度も見ていない物は防げません。走行中も変更できます（オドメトリが RKO-LIO のとき）。',
    crate: 'ルートに箱を置く', crate_hint: '開始位置から 16 m 先です。停止とスプーフィングを試すときに使います。', l_recalled: '覚えている物（いまは見えない）',
    s_near: 'すぐ前に物があるので、止まっています。', s_slow_view: '前方が急に見えなくなったので、ゆっくり進んでいます。',
    movers: '動く人と車',
    movers_n: (n) => (n ? `${n}` : 'なし'),
    movers_hint: 'シーンの中を人・車・フォークリフトが動き回ります。LiDAR にも当たるので、地図に通った跡が残ります。SLAM は動かないものを手がかりに位置を合わせるので、誤差は数 cm しか変わりません（手がかりの少ないトンネルでは 1 m 以上増えることもあります）。ぶつかりそうなときは、向こうが待ちます。',
    fittings: 'トンネルの設備',
    fittings_hint: '照明・ジェットファン・標識・消火栓・非常口・カメラなどのうち、どれだけを付けるかです。何もないトンネルはどこも同じ形に見えるので、LiDAR では前後の位置が決まらず、オドメトリはトンネルに沿って滑ります。減らすと、どこで崩れるかを見られます。',
    h_sensors: 'センサ', imu_noise: 'IMU ノイズとバイアス', range_noise: 'LiDAR 測距ノイズ（1σ）', seed: '乱数シード',
    h_window: 'スキャン範囲とスプーフィング（走行中も変更可）',
    window_hint: '動かすとすぐに効きます。走行中でもかまいません。初期値のままなら、ふつうの Mid-360 です。',
    fov: '水平視野', fov_at: '視野の向き', fov_low: '仰角の下限', fov_high: '仰角の上限', max_range: '最大距離',
    spoof: 'LiDAR スプーフィング', spoof_none: 'なし', spoof_phantom: '幻影: ないはずの板を見せる', spoof_remove: '消去: あるものを消す', spoof_shift: 'ずらし: 本物の点を遠ざける',
    spoof_hint: '模擬の送信機がプラットフォームから 5 m 以内を並走し、その方向から 30° 以内の反射を偽ります。SLAM には知らせません。偽の点はオレンジ色で描きます。',
    spoof_at: '送信機の向き', spoof_range: '幻影までの距離、またはずらす量',
    side: (d) => (Math.abs(d) === 180 ? '後ろ' : d === 0 ? '正面' : `${d > 0 ? '左' : '右'} ${Math.abs(d)}°`), l_spoofed: '偽の点',
    h_slam: 'SLAM', backend: 'ループ閉じ込み（graph_based_slam）', place: '場所認識（ScanContext）',
    place_hint: 'オドメトリがずれていても再訪を見つけます。倉庫の通路のような似た場所は、ドリフトゲート（オドメトリの向きのずれで説明できる分しか補正を許さない）で除きます。オフではオドメトリの位置の近くだけを探します。',
    skip_moving: '動くものを除く',
    skip_moving_hint: '動いている人や車に当たった点を、スキャンとオドメトリだけから見つけて、オドメトリと地図から除きます。除いた点は黄色で描きます。車のいるトンネルで効きます。ほかのシーンでは動かないものが十分にあるので、ほとんど変わりません。',
    guard: '過去のスキャンと矛盾する方向を除く',
    guard_hint: '既知の壁の向こうや、何もなかったはずの場所に点が出る方向（スプーフィングで起きます）を、スキャンとオドメトリだけから見つけて、オドメトリと地図から除きます。除いた点は紫で描くので、オレンジのまま残る点は見逃しです。最初の数秒は正しいスキャンが必要です。',
    l_doubted: '除いた点（矛盾）',
    drift: 'オドメトリに加えるずれ',
    drift_hint: '進むほどオドメトリの向きを少しずつ回し、精度の低い推定器のようにずらします。ループが閉じた瞬間に地図がまっすぐに直る様子を見られます。ループとループの間では、またずれがたまります。キャンパスのループは周回の最後に 1 本だけで、2° を超えると閉じないことがあります。0 ならオドメトリに手を加えません。',
    t_drift: (name, d) => `${name} ＋ ${d}°/100 m`,
    estimator: 'オドメトリ', est_bridge: '自作の推定器（WebSocket）', bridge_url: 'アドレス',
    bridge_hint: 'スキャンと IMU を手元のプログラムへ毎フレーム送り、返ってきた姿勢を真値と比べます（真値は送りません）。試すには <a href="bridge/rne_bridge.py" download>rne_bridge.py</a> とサンプルの <a href="bridge/ndt_lio.py" download>ndt_lio.py</a> を同じフォルダに保存し、<code>python3 ndt_lio.py</code> を実行します（numpy が必要）。ローカルネットワークへの接続許可をブラウザに求められることがあります。<a href="https://github.com/rsasaki0109/RobotNativeEngine/blob/main/web/bridge/README.md">プロトコル</a>',
    t_odom_own: (name) => `オドメトリ（${name}）`, own: '自作の推定器',
    s_connecting: '推定器に接続中…', s_still: '最初の 1.5 秒は静止しています…', s_slow: '推定器の返答を待っています…',
    back: '← シミュレータ一覧',
    model: '3D モデル', model_none: 'なし（箱と円柱）', model_bundled: 'シーンのモデル', model_file: '.glb ファイルから…',
    rich: '影・反射・表面の質感', rich_off: '描画が遅いため、影・反射・質感を切りました。', s_model: '3D モデルを読み込み中…',
    model_keep: 'モデルに加えて箱と円柱も残す', blockout: 'シーンのレイアウトをダウンロード（.glb）',
    m_loading: (name, mb) => `${name} を読み込み中…${mb ? ` ${mb} MB` : ''}`,
    m_info: (name, tris, mats, size) => `${name}: 三角形 ${tris.toLocaleString()}、マテリアル ${mats}、${size} m。LiDAR はこのモデルに当たり、プラットフォームは床の坂（30° まで）や段差（人 0.2 m、四足 0.15 m、車輪 0.05 m まで）に沿って進み、壁は通れません。`,
    m_blocked: (n) => `ルートの ${(n / 10).toFixed(1)} m 分がモデルでふさがっています（赤い点）。ルート沿いに幅を空けてください。`,
    m_clear: 'ルートは通れます。',
    m_error: (msg) => `モデルを読めません: ${msg}`,
    m_none_bundled: 'このシーンにはまだモデルがありません（models/README.md）。',
    link: '設定のリンクをコピー', results: '結果をダウンロード（.json）',
    link_loaded: 'このリンクの設定を読み込みました。開始を押すと実行します。', link_copied: 'コピーしました。', link_manual: '上のリンクをコピーしてください。',
    record: '走行を ROS 2 bag（MCAP）として記録', bag: 'bag をダウンロード（.mcap）',
    rec_info: (n, mb, full) => `${n} フレーム、${mb} MB${full ? '（上限に達したので記録を止めました）' : ''}`,
    rec_done: 'ダウンロードした時点で記録を終えました。',
    rec_hint: '/livox/lidar と /livox/imu（livox_ros_driver2 と同じ形式）、真値、RKO-LIO の推定を ros2 bag play で再生できます。開始から記録します。',
    start: '開始', pause: '一時停止', resume: '再開', stop: '停止', speed: '速度', speed_max: '最速',
    h_view: '表示', camera: 'カメラ', cam_chase: 'プラットフォームの後ろ', cam_orbit: '自由回転（ドラッグ）', cam_top: '真上から',
    compare: 'スキャンを左右で比べる',
    compare_hint: '現在のスキャンだけを描きます。左は本来のスキャン、右は上で設定したスキャン範囲とスプーフィングを受けたスキャンです。走行中も切り替えられます。',
    half_left: '本来のスキャン', half_right: '実際に届くスキャン', half_none: '変更なし（左と同じ）', half_window: 'スキャン範囲を変更中',
    show_world: 'シーンの形状', show_scan: '現在のスキャン', show_map: 'SLAM の地図', show_odom: 'オドメトリの軌跡',
    about: 'センサ: <a href="https://github.com/rsasaki0109/RobotNativeEngine">Robot Native Engine</a> の Livox Mid-360 モデル（<code>rne_sensor</code>: 実機に合わせた非繰り返しパターン、測距ノイズ、検出しきい値、移動中のスイープでの点ごとの時刻）と 200 Hz の IMU を Rust からコンパイルしたもの。SLAM: <a href="https://github.com/rsasaki0109/lidar_slam">lidar_slam</a> の RKO-LIO と graph_based_slam（<code>LIDARSLAM_REV</code> のコミット）。地図は開始姿勢だけで世界に置いているので、見えるずれは推定そのもののずれです。ATE はヨーと並進の最良の位置合わせ後の値です。',
    vio_link: 'Visual-inertial SLAM シミュレータ', js_link: 'lidar_slam の 3D 解説版（JavaScript の SLAM）',
    loading: 'WebAssembly モジュールを読み込み中…',
    t_time: '時間', t_dist: '移動距離', t_points: '点 / スキャン', t_submaps: 'サブマップ', t_ate: 'ATE', t_now: '現在の誤差',
    t_odom: 'オドメトリ（RKO-LIO）', t_slam: 'SLAM（ループ閉じ込み後）', t_loops: '閉じたループ',
    t_ms: 'ms / フレーム: センサ · オドメトリ · バックエンド', t_rt: 'シミュレーション時間 / 実時間',
    l_truth: '真値', l_odom: 'オドメトリ', l_slam: 'SLAM', l_loop: 'ループ', l_scan: '現在のスキャン', l_moving: '除いた点（動くもの）',
    keys: 'W/↑ 前進 · S/↓ 後退 · A D/← → 旋回',
    s_ready: '開始を押してください。', s_init: '静止して重力方向を推定中（RKO-LIO の初期化）…',
    s_running: '走行中', s_done: '完了: ルートを走り終えました。', s_stopped: '停止しました。',
    s_backend: (n) => `バックエンドが ${n} フレーム遅れています（ループ探索中）。`,
    s_waiting: 'バックエンドを待っています（ループ探索中）…', s_collided: '障害物に当たりました。',
    s_error: 'エラー: ', lap: (a, b) => `周回 ${a} / ${b}`,
    p_handheld: '人が手で持って歩く: 1.3 m の高さ、歩行の上下動と揺れ。RKO-LIO は歩行用プリセット。',
    p_wheeled: '0.6 m の高さの車輪ロボット: 平坦な床の上の小さな振動だけ。RKO-LIO は Mid-360 の標準プリセット。',
    p_quadruped: '0.45 m の高さの四足ロボット（トロット 3 Hz）: 細かい上下動と揺れ。RKO-LIO は歩行用プリセット。',
    p_cart: '1.0 m の高さの台車、最大 4 m/s: 速く、振動あり。RKO-LIO は Mid-360 の標準プリセット。',
  },
  en: {
    half_none: 'Nothing changed: the same as on the left', half_window: 'Narrower scan range',
    s_near: 'Stopping: something is right ahead.', s_slow_view: 'Much of the view ahead is suddenly gone: going slowly.',
    resume: 'Resume', movers_n: (n) => (n ? `${n}` : 'none'),
    rec_info: (n, mb, full) => `${n} frames, ${mb} MB${full ? ' (full: stopped recording)' : ''}`,
    link_loaded: 'Settings from this link: press Start to run them.', link_copied: 'Copied.', link_manual: 'Copy the link above.',
    rec_done: 'The recording ended with the download.',
    rec_hint: '/livox/lidar and /livox/imu as livox_ros_driver2 publishes them, the ground truth and RKO-LIO\'s estimate, for ros2 bag play. Records from Start.',
    side: (d) => (Math.abs(d) === 180 ? 'behind' : d === 0 ? 'ahead' : `${Math.abs(d)}° ${d > 0 ? 'left' : 'right'}`),
    t_drift: (name, d) => `${name} + ${d}°/100 m`,
    t_odom_own: (name) => `Odometry (${name})`, own: 'your estimator',
    s_connecting: 'Connecting to the estimator…', s_still: 'Standing still for the first 1.5 s…', s_slow: 'Waiting for the estimator\'s answer…',
    s_ready: 'Press Start.', s_init: 'Standing still while RKO-LIO estimates gravity…',
    s_running: 'Running', s_done: 'Done: the route is complete.', s_stopped: 'Stopped.',
    s_backend: (n) => `The backend is ${n} frames behind (searching for loops).`,
    s_waiting: 'Waiting for the backend (searching for loops)…', s_collided: 'Ran into an obstacle.',
    s_error: 'Error: ', lap: (a, b) => `lap ${a} of ${b}`,
    p_handheld: 'Carried by a person walking: 1.3 m up, with the bob and sway of the gait. RKO-LIO walking preset.',
    p_wheeled: 'A wheeled robot, 0.6 m up: only a little vibration on a flat floor. RKO-LIO Mid-360 default preset.',
    p_quadruped: 'A quadruped trotting at 3 Hz, 0.45 m up: quick bob and sway. RKO-LIO walking preset.',
    p_cart: 'A cart, 1.0 m up, up to 4 m/s: fast, with vibration. RKO-LIO Mid-360 default preset.',
    m_loading: (name, mb) => `Loading ${name}…${mb ? ` ${mb} MB` : ''}`,
    rich_off: 'Drawing was slow: shadows, reflections and surface detail are off.', s_model: 'Loading the 3D model…',
    m_info: (name, tris, mats, size) => `${name}: ${tris.toLocaleString()} triangles, ${mats} materials, ${size} m. The LiDAR sees the model. The platform follows its floor up slopes (to 30°) and steps (a person 0.2 m, the quadruped 0.15 m, wheels 0.05 m), and cannot pass through its walls.`,
    m_blocked: (n) => `The model blocks ${(n / 10).toFixed(1)} m of the route (red dots): leave the route clear.`,
    m_clear: 'The route is clear.',
    m_error: (msg) => `Cannot read the model: ${msg}`,
    m_none_bundled: 'This scene has no model yet (models/README.md).',
  },
};
const english = {};
for (const el of document.querySelectorAll('[data-i18n]')) english[el.dataset.i18n] = el.textContent;
for (const el of document.querySelectorAll('[data-i18n-html]')) english[el.dataset.i18nHtml] = el.innerHTML;
const langParam = new URLSearchParams(location.search).get('lang');
let lang = langParam ? (langParam === 'ja' ? 'ja' : 'en') : ((navigator.language || '').startsWith('ja') ? 'ja' : 'en');
const tr = (key, ...args) => {
  const v = (TEXT[lang] && TEXT[lang][key]) ?? TEXT.en[key] ?? english[key] ?? key;
  return typeof v === 'function' ? v(...args) : v;
};
function applyLanguage() {
  document.documentElement.lang = lang;
  for (const el of document.querySelectorAll('[data-i18n]')) el.textContent = tr(el.dataset.i18n);
  for (const el of document.querySelectorAll('[data-i18n-html]')) el.innerHTML = tr(el.dataset.i18nHtml);
  $('lang').textContent = lang === 'ja' ? 'English' : '日本語';
  fillSelects();
  updateLabels();
  showEstimator();
  setStatus(statusKey, statusArgs, statusClass);
  $('pause').textContent = tr(paused ? 'resume' : 'pause');
  $('back-link').href = `../?lang=${lang}`;
  if (modelNote) $('model-info').textContent = tr(...modelNote);
  showRecording();
}

const $ = (id) => document.getElementById(id);
let recording = null;  // { frames, bytes, full, finished } of the last recorded run (see below)
let bagWaiters = [];

// --- controls ----------------------------------------------------------------------------------
let fitted = null;  // the last scene with fittings, as its slider had it
/** The scene of the controls: the tunnel with its share of fittings. */
let crated = null;
/** The scene as it is set, with the crate if there is to be one. */
function chosenScene() {
  const scene = layout();
  if (!$('crate').checked) return scene;
  const height = crateFor(PLATFORMS[$('platform').value] ?? PLATFORMS[scene.platforms[0]]);
  if (crated?.of !== scene || crated.height !== height) crated = { of: scene, height, scene: withCrate(scene, height) };
  return crated.scene;
}
function layout() {
  const scene = SCENES[$('scene').value];
  if (scene.fittings === undefined) return scene;
  const share = Number($('fittings').value) / 100;
  if (fitted?.fittings !== share) fitted = withFittings(scene, share);
  return fitted;
}
function fillSelects() {
  const scene = $('scene').value || 'office';
  $('scene').innerHTML = '';
  for (const s of Object.values(SCENES)) $('scene').add(new Option(s.name[lang], s.id, false, s.id === scene));
  const platform = $('platform').value;
  $('platform').innerHTML = '';
  for (const id of chosenScene().platforms) {
    $('platform').add(new Option(PLATFORMS[id].name[lang], id, false, id === platform));
  }
  $('platform-hint').textContent = tr(`p_${$('platform').value}`);
  $('fittings-row').hidden = chosenScene().fittings === undefined;
}
// The scan window and the spoofer (interference.js). They change the sensor while a run goes on.
const INTERFERENCE = ['fov', 'fov-at', 'fov-low', 'fov-high', 'max-range', 'spoof', 'spoof-at', 'spoof-range'];
const interference = () => {
  const v = (id) => Number($(id).value);
  return {
    fov: v('fov'), fovAt: v('fov-at'), elevation: [v('fov-low'), v('fov-high')], maxRange: v('max-range'),
    spoof: $('spoof').value, spoofRange: v('spoof-range'), spoofAt: v('spoof-at'),
  };
};
function updateInterferenceLabels() {
  const s = interference();
  $('fov-out').textContent = `${s.fov}°`;
  $('fov-at-out').textContent = tr('side', s.fovAt);
  $('fov-low-out').textContent = `${s.elevation[0]}°`;
  $('fov-high-out').textContent = `${s.elevation[1]}°`;
  $('max-range-out').textContent = `${s.maxRange} m`;
  $('spoof-at-out').textContent = tr('side', s.spoofAt);
  $('spoof-range-out').textContent = `${s.spoofRange.toFixed(1)} m`;
  $('fov-at-row').hidden = s.fov === 360;
  $('spoof-at-row').hidden = !s.spoof;
  $('spoof-range-row').hidden = !s.spoof || s.spoof === 'remove';
  $('legend-spoofed').hidden = !s.spoof;
  // What makes the right side of the comparison differ from the left.
  const changes = [];
  if (s.spoof) changes.push($('spoof').selectedOptions[0].textContent + (s.spoof === 'remove' ? '' : ` (${s.spoofRange.toFixed(1)} m)`));
  if (LidarSimInterference.windowOf(s)) changes.push(tr('half_window'));
  $('half-note').textContent = changes.join(' · ') || tr('half_none');
  $('half-right').classList.toggle('changed', changes.length > 0);
}
function updateLabels() {
  updateInterferenceLabels();
  $('movers-out').textContent = tr('movers_n', Number($('movers').value));
  $('laps-out').textContent = $('laps').value;
  $('imu-out').textContent = `× ${Number($('imu').value).toFixed(1)}`;
  $('fittings-out').textContent = `${$('fittings').value} %`;
  $('drift-out').textContent = `${Number($('drift').value).toFixed(1)}° / 100 m`;
  $('range-out').textContent = `${Number($('range').value).toFixed(1)} cm`;
}
// Whose odometry runs: the switch shows its address; the table names the one of the current run.
function showEstimator() {
  $('bridge-row').hidden = $('estimator').value !== 'bridge';
  $('guard-row').hidden = $('estimator').value === 'bridge';
  $('brake').disabled = $('estimator').value === 'bridge';  // it needs every frame's pose at once
  $('skip-moving-row').hidden = $('estimator').value === 'bridge';  // that one gets every point
  const own = config ? config.estimator : null;
  const name = own ? tr('t_odom_own', own.name || tr('own')) : tr('t_odom');
  document.querySelector('[data-i18n="t_odom"]').textContent = config?.drift ? tr('t_drift', name, config.drift) : name;
}
$('estimator').addEventListener('change', showEstimator);
$('scene').addEventListener('change', () => {
  $('platform').value = '';
  fillSelects();
  $('laps').value = chosenScene().laps;
  updateLabels();
  $('model').options[1].disabled = !hasModel();
  // The new scene's boxes stand in until its model has loaded.
  if ($('model').value === 'bundled') { dropModel(null); loadModel(); }
  else buildWorld(chosenScene());
});
const hasModel = () => !!(chosenScene().model || chosenScene().mesh);
$('fittings').addEventListener('change', () => {
  if (chosenScene().fittings === undefined) return;
  // The model that is shown stays until the next is made.
  if ($('model').value === 'bundled') loadModel();
  else buildWorld(chosenScene());
});
// --- world models (gltf.js; models/README.md) --------------------------------------------------
// The model in use: { name, buffer (the GLB), mesh (readGlb's triangles), source ('bundled' or
// 'file') }, or null for the scene's boxes and cylinders.
let model = null;
let modelNote = null;  // [key, ...args] of the model's line under the select
let modelLoad = 0;     // counts loads: only the latest may finish
let modelBusy = false;  // Start waits for the model
let modelFetch = null;
function showModelNote(key, ...args) {
  modelNote = key ? [key, ...args] : null;
  $('model-info').textContent = key ? tr(key, ...args) : '';
}
function modelSummary() {
  const b = model.mesh.bounds;
  const size = [b[3] - b[0], b[4] - b[1], b[5] - b[2]].map((v) => v.toFixed(1)).join(' × ');
  return [model.name, model.mesh.triangles, model.mesh.materialTable.length, size];
}
function showBlocked(points, count) {
  const flat = new Float32Array(points.length * 3);
  points.forEach(([x, y, z = 0], i) => flat.set([x, y, z + 0.08], 3 * i));
  blockedPoints.geometry.setAttribute('position', new THREE.BufferAttribute(flat, 3));
  $('model-info').textContent = `${tr('m_info', ...modelSummary())} ${count ? tr('m_blocked', count) : tr('m_clear')}`;
  modelNote = null;
}
function clearModelView() {
  modelGroup.traverse((o) => {
    o.geometry?.dispose();
    for (const mat of [].concat(o.material || [])) {
      for (const v of Object.values(mat)) if (v && v.isTexture) v.dispose();
      mat.dispose();
    }
  });
  modelGroup.clear();
  blockedPoints.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
}
async function setModel(name, buffer, source, id) {
  const mesh = readGlb(buffer);  // throws on a file the simulator cannot use
  if (!mesh.triangles) throw new Error('no triangles');
  // The view: three.js's loader, for textures and colours as authored.
  const gltf = await new GLTFLoader().parseAsync(buffer.slice(0), '');
  if (id !== modelLoad) return;
  clearModelView();
  look.dress(gltf.scene, source === 'bundled');
  // Ceilings and roofs are scanned but not drawn: they would hide the view (models/README.md).
  gltf.scene.traverse((o) => {
    const names = [o.name, ...[].concat(o.material || []).map((mat) => mat.name)];
    if (names.some((n) => /ceiling|roof/i.test(n || ''))) o.visible = false;
  });
  if (source === 'bundled') batch(gltf.scene);
  modelGroup.add(gltf.scene);
  model = { name, buffer, mesh, source };
  $('model').value = source;
  showModelNote('m_info', ...modelSummary());
  buildWorld(chosenScene());
}
function dropModel(note) {
  modelLoad += 1;
  modelFetch?.abort();
  setBusy(false);
  model = null;
  clearModelView();
  showModelNote(note);
  buildWorld(chosenScene());
}
function setBusy(busy) {
  modelBusy = busy;
  showStart();
  if (!running && readyCount === 2) {
    if (busy) setStatus('s_model');
    else if (statusKey === 's_model') setStatus('s_ready');
  }
}
/** The bytes at `url`; `progress` gets the megabytes so far. */
async function download(url, signal, progress) {
  const response = await fetch(url, { signal });
  if (!response.ok) throw new Error(`${url}: HTTP ${response.status}`);
  const chunks = [];
  let bytes = 0;
  for (const reader = response.body.getReader(); ;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    bytes += value.length;
    progress((bytes / 1e6).toFixed(1));
  }
  return new Blob(chunks).arrayBuffer();
}
/** Runs `load(id)` as the latest load; a failure leaves the boxes and says why. */
async function loading(load) {
  modelFetch?.abort();
  const id = ++modelLoad;
  setBusy(true);
  try {
    await load(id);
    if (id === modelLoad) setBusy(false);
  } catch (err) {
    if (id !== modelLoad) return;  // a later load took over
    $('model').value = '';
    dropModel(null);
    showModelNote('m_error', String(err?.message ?? err));
  }
}
function loadModel(e) {
  const choice = $('model').value;
  const scene = chosenScene();
  if (choice === 'file') {
    // A file picker needs the user's click; a settings link cannot bring a file along.
    if (e && e.isTrusted === false) { $('model').value = model?.source ?? ''; return; }
    $('model-file').click();
  } else if (choice === 'bundled') {
    if (!hasModel()) { $('model').value = ''; dropModel('m_none_bundled'); return; }
    loading(async (id) => {
      if (scene.mesh) {
        await setModel(scene.name[lang], writeGlb(scene.mesh()), 'bundled', id);
        return;
      }
      modelFetch = new AbortController();
      showModelNote('m_loading', scene.model);
      const buffer = await download(scene.model, modelFetch.signal,
        (mb) => { if (id === modelLoad) showModelNote('m_loading', scene.model, mb); });
      if (id === modelLoad) await setModel(scene.model, buffer, 'bundled', id);
    });
  } else {
    dropModel(null);
  }
}
$('model').addEventListener('change', loadModel);
$('model-file').addEventListener('change', async () => {
  const file = $('model-file').files[0];
  $('model-file').value = '';
  if (!file) { $('model').value = model?.source ?? ''; return; }
  await loading(async (id) => {
    showModelNote('m_loading', file.name);
    await setModel(file.name, await file.arrayBuffer(), 'file', id);
  });
});
// A file input's dialog can close without a change event: put the select back on focus.
window.addEventListener('focus', () => setTimeout(() => {
  if ($('model').value === 'file' && model?.source !== 'file') $('model').value = model?.source ?? '';
}, 500));
$('model-keep').addEventListener('change', () => buildWorld(chosenScene()));
$('blockout').addEventListener('click', () => {
  const scene = chosenScene();
  const glb = writeGlb(triangulateScene(scene, { reflectivity: { floor: 0.3, ground: 0.25, wall: 0.6, building: 0.55 } }));
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([glb], { type: 'model/gltf-binary' }));
  a.download = `${scene.id}_layout.glb`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
});

$('platform').addEventListener('change', () => {
  $('platform-hint').textContent = tr(`p_${$('platform').value}`);
  if (!running && $('crate').checked) buildWorld(chosenScene());  // its height is the platform's
  else if (!running) showRobot($('platform').value, startPose(chosenScene(), $('platform').value));
});
for (const id of ['laps', 'movers', 'fittings', 'imu', 'range', 'drift']) $(id).addEventListener('input', updateLabels);
for (const id of INTERFERENCE) {
  $(id).addEventListener('input', () => {
    updateInterferenceLabels();
    if (!running) return;
    const settings = interference();
    odometryWorker.postMessage({ type: 'sensor', settings });
    // One entry per moment, however far a slider was dragged in it.
    const last = config.interference[config.interference.length - 1];
    if (last.from_s === simTime) last.settings = settings;
    else config.interference.push({ from_s: simTime, settings });
  });
}
$('brake').addEventListener('change', () => {
  if (!running || config.estimator) return;
  const mode = $('brake').value;
  odometryWorker.postMessage({ type: 'brake', mode });
  config.brakes.push({ from_s: simTime, mode });
});
$('crate').addEventListener('change', () => { if (!running) buildWorld(chosenScene()); });
for (const id of ['movers', 'seed']) $(id).addEventListener('change', () => { if (!running) showCrowd(chosenScene()); });
$('lang').addEventListener('click', () => { lang = lang === 'ja' ? 'en' : 'ja'; applyLanguage(); });

let statusKey = 's_ready';
let statusArgs = [];
let statusClass = '';
function setStatus(key, args = [], cls = '') {
  statusKey = key;
  statusArgs = args;
  statusClass = cls;
  const el = $('status');
  el.textContent = key === 'raw' ? args[0] : tr(key, ...args);
  el.className = `status ${cls}`;
}

// --- three.js ----------------------------------------------------------------------------------
const canvas = $('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
const scene3 = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(55, 1, 0.1, 2000);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
const look = new Look(renderer, scene3);
const compare = new Compare();
const comparing = () => $('compare').checked;

const COLORS = {
  floor: 0x2a2e33, ground: 0x263228, wall: 0xb9c0c7, pillar: 0x9aa3ac, cabinet: 0x8c7a62, desk: 0x7d6a52,
  slab: 0x3a3f45, ramp: 0x4a5058, parapet: 0x9aa3ac, core: 0x8e98a3, beam_concrete: 0x7f8890,
  crate: 0xd7a84e, plant: 0x4f8a55, upright: 0x3d6fb3, beam: 0xd9822b, pallet: 0xb58b57, forklift: 0xe0b23c,
  building: 0x8e98a3, car: 0x7a8fb0, curb: 0x777777, bench: 0x8c7a62, trunk: 0x6b4f37, crown: 0x4d7f46, pole: 0xaaaaaa,
};
// Lines and points keep their colours whatever the light and the haze.
const OVERLAY = { toneMapped: false, fog: false };
// The scene's geometry: the primitives (worldGroup, rebuilt per scene) and a model (modelGroup).
const worldRoot = new THREE.Group();
scene3.add(worldRoot);
const worldGroup = new THREE.Group();
const modelGroup = new THREE.Group();
// glTF is +Y up; the world is z-up.
modelGroup.rotation.x = Math.PI / 2;
worldRoot.add(worldGroup, modelGroup);
const blockedPoints = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xe5655b, size: 7, sizeAttenuation: false, depthTest: false, ...OVERLAY }));
// Drawn over the model: the dots are inside what blocks the route.
blockedPoints.renderOrder = 10;
blockedPoints.frustumCulled = false;
worldRoot.add(blockedPoints);
function buildWorld(scene) {
  for (const c of [...worldGroup.children]) {
    worldGroup.remove(c);
    c.geometry?.dispose();
  }
  const materials = new Map();
  const material = (kind) => {
    if (!materials.has(kind)) {
      const ground = ['floor', 'ground', 'slab', 'ramp'].includes(kind);
      materials.set(kind, new THREE.MeshLambertMaterial({
        color: COLORS[kind] ?? 0x999999, transparent: !ground, opacity: ground ? 1 : kind === 'crate' ? 0.7 : kind === 'wall' || kind === 'building' ? 0.16 : 0.45,
        depthWrite: ground,
      }));
    }
    return materials.get(kind);
  };
  const edges = new THREE.LineBasicMaterial({ color: 0x6d7680, transparent: true, opacity: 0.55 });
  const primitives = !model || $('model-keep').checked;
  for (const b of primitives ? scene.boxes : scene.crate ? [scene.crate] : []) {
    if (b.hidden) continue;
    const geometry = new THREE.BoxGeometry(...b.size);
    const mesh = new THREE.Mesh(geometry, material(b.kind));
    mesh.position.set(...b.center);
    mesh.rotation.z = b.yaw_rad;
    if (b.kind === 'floor' || b.kind === 'ground') mesh.position.z -= 0.02;
    worldGroup.add(mesh);
    if (b.kind === 'wall' || b.kind === 'building') {
      const lines = new THREE.LineSegments(new THREE.EdgesGeometry(geometry), edges);
      lines.position.copy(mesh.position);
      lines.rotation.z = b.yaw_rad;
      worldGroup.add(lines);
    }
  }
  for (const c of primitives ? scene.cylinders : []) {
    const h = c.z_m[1] - c.z_m[0];
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(c.radius_m, c.radius_m, h, 16), material(c.kind));
    mesh.rotation.x = Math.PI / 2;
    mesh.position.set(c.center[0], c.center[1], c.z_m[0] + h / 2);
    worldGroup.add(mesh);
  }
  if (primitives && scene.ramps?.length) {
    const m = triangulateScene({ ramps: scene.ramps });
    const at = new THREE.BufferAttribute(m.positions, 3);
    m.materialTable.forEach(({ name }, k) => {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', at);
      geometry.setIndex(Array.from(m.indices).filter((_, i) => m.materials[Math.floor(i / 3)] === k));
      geometry.computeVertexNormals();
      worldGroup.add(new THREE.Mesh(geometry, material(name)));
    });
  }
  // The route, faintly.
  const route = scene.route.concat([scene.route[0]]).map(([x, y, z = 0]) => new THREE.Vector3(x, y, z + 0.02));
  worldGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(route),
    new THREE.LineBasicMaterial({ color: 0x4b545d, transparent: true, opacity: 0.6, ...OVERLAY })));
  compare.setWorld(scene.boxes);
  look.light(scene, !!model);
  cutAbove(scene, 0);
  const platform = $('platform').value;
  const pose = startPose(scene, platform);
  showRobot(platform, pose);
  showCrowd(scene);
  resetCamera(pose, startOf(scene)[2]);
}

// A scene of several storeys is drawn up to under the slab over the platform's storey, so that it
// is not hidden by the ones above. The lines (truth, estimates, loops) stay whole.
// The bundled three.js exports no Plane; the renderer copies a plane's normal and constant.
const cutPlane = { normal: new THREE.Vector3(0, 0, -1), constant: 0 };
renderer.localClippingEnabled = true;
let cutScene = null;
let cutDrawn = 0;  // the cut the shadows were drawn with
function clipWith(root, planes) {
  root.traverse((o) => { for (const mat of [].concat(o.material || [])) if (mat.clippingPlanes !== planes) { mat.clippingPlanes = planes; mat.needsUpdate = true; } });
}
/** Cuts the view above the storey of a floor at the height `floor` (nothing on other scenes). */
function cutAbove(scene, floor) {
  if (cutScene !== scene || floor === 0) {
    cutScene = scene;
    const planes = scene.storey_m ? [cutPlane] : null;
    clipWith(worldGroup, planes);
    clipWith(modelGroup, planes);
    for (const mat of [mapMaterial, scanPoints.material, movingPoints.material, spoofedPoints.material, doubtedPoints.material, recalledPoints.material, ...compare.materials]) { mat.clippingPlanes = planes; mat.needsUpdate = true; }
  }
  // Just under the beams of the slab above, following the platform up a ramp.
  if (scene.storey_m) {
    cutPlane.constant = floor + 0.75 * scene.storey_m;
    if (Math.abs(cutPlane.constant - cutDrawn) > 0.4 || floor === 0) { cutDrawn = cutPlane.constant; look.shadows(); }
  }
}

/** A growing line or point buffer. */
class Growing {
  constructor(object, capacity = 4096) {
    this.object = object;
    this.count = 0;
    this.allocate(capacity);
  }
  allocate(capacity) {
    const old = this.object.geometry.getAttribute('position');
    const positions = new Float32Array(capacity * 3);
    if (old) positions.set(old.array.subarray(0, this.count * 3));
    const attribute = new THREE.BufferAttribute(positions, 3);
    attribute.setUsage(THREE.DynamicDrawUsage);
    this.object.geometry.setAttribute('position', attribute);
    if (this.colors) {
      const colors = new Float32Array(capacity * 3);
      const oldColors = this.object.geometry.getAttribute('color');
      if (oldColors) colors.set(oldColors.array.subarray(0, this.count * 3));
      this.object.geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    }
    this.capacity = capacity;
  }
  push(x, y, z, color) {
    if (this.count >= this.capacity) this.allocate(this.capacity * 2);
    const p = this.object.geometry.getAttribute('position');
    p.array[this.count * 3] = x;
    p.array[this.count * 3 + 1] = y;
    p.array[this.count * 3 + 2] = z;
    if (color) this.object.geometry.getAttribute('color').array.set(color, this.count * 3);
    this.count += 1;
  }
  clear() { this.count = 0; this.commit(); }
  commit() {
    const geometry = this.object.geometry;
    geometry.setDrawRange(0, this.count);
    geometry.getAttribute('position').needsUpdate = true;
    if (this.colors) geometry.getAttribute('color').needsUpdate = true;
    geometry.computeBoundingSphere();
  }
}
const line = (color, opacity = 1) => new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity, ...OVERLAY }));
const truthLine = new Growing(line(0xd9dde1));
const odomLine = new Growing(line(0xf0a04b, 0.9));
const slamLine = new Growing(line(0x5aa9f0));
for (const g of [truthLine, odomLine, slamLine]) { g.object.frustumCulled = false; scene3.add(g.object); }
slamLine.object.position.z = 0.01;

const scanPoints = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xff5d8f, size: 0.035, sizeAttenuation: true, ...OVERLAY }));
scanPoints.frustumCulled = false;
scene3.add(scanPoints);
// Those of its points that were kept from the odometry (moving.js).
const movingPoints = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xffe14d, size: 0.06, sizeAttenuation: true, ...OVERLAY }));
movingPoints.frustumCulled = false;
scanPoints.add(movingPoints);  // shown and hidden with the scan
// Those that a spoofer made or moved.
const spoofedPoints = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xff8a1f, size: 0.06, sizeAttenuation: true, ...OVERLAY }));
spoofedPoints.frustumCulled = false;
scanPoints.add(spoofedPoints);
// Those that contradict the scans before (guard.js).
const doubtedPoints = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xa98bff, size: 0.06, sizeAttenuation: true, ...OVERLAY }));
doubtedPoints.frustumCulled = false;
scanPoints.add(doubtedPoints);
// Those that the platform stops for though it no longer sees them (brake.js), in the map's frame.
const recalledPoints = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0x4be08a, size: 0.09, sizeAttenuation: true, ...OVERLAY }));
recalledPoints.frustumCulled = false;
recalledPoints.matrixAutoUpdate = false;
scene3.add(recalledPoints);
const loopLines = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0xe05ad0, ...OVERLAY }));
loopLines.frustumCulled = false;
scene3.add(loopLines);
const nodePoints = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0x5aa9f0, size: 6, sizeAttenuation: false, ...OVERLAY }));
nodePoints.frustumCulled = false;
scene3.add(nodePoints);

// The platform (robots.js) at the true pose.
let robot = null;
let robotId = null;
/** The sensor's pose at a scene's start. */
function startPose(scene, platform) {
  const [x, y, yaw] = startOf(scene);
  return [x, y, PLATFORMS[platform].options.sensor_height_m, 0, 0, Math.sin(yaw / 2), Math.cos(yaw / 2)];
}
function showRobot(id, pose) {
  if (robotId !== id) {
    if (robot) { scene3.remove(robot.group); robot.dispose(); }
    robot = new Robot(id, PLATFORMS[id].options.sensor_height_m);
    robotId = id;
    scene3.add(robot.group);
  }
  motion = null;
  robot.place(pose);
}
// The people and vehicles in the scene, where they start until a run moves them.
let crowd = null;
function showCrowd(scene) {
  if (crowd) { scene3.remove(crowd.group); crowd.dispose(); }
  const spec = sceneMovers(scene, Number($('movers').value), Number($('seed').value) || 0);
  crowd = new Crowd(spec);
  crowd.place(startStates(spec, floorUnder));
  scene3.add(crowd.group);
}
/** The height of the drawn model's ground at (x, y), a kerb's height at most; 0 without one. */
function floorUnder(x, y) {
  const mesh = model?.mesh;
  let best = 0;
  if (!mesh) return best;
  const { positions: p, indices } = mesh;
  for (let i = 0; i < indices.length; i += 3) {
    const [a, b, c] = [3 * indices[i], 3 * indices[i + 1], 3 * indices[i + 2]];
    const d = (p[b] - p[a]) * (p[c + 1] - p[a + 1]) - (p[c] - p[a]) * (p[b + 1] - p[a + 1]);
    if (!d) continue;
    const u = ((x - p[a]) * (p[c + 1] - p[a + 1]) - (p[c] - p[a]) * (y - p[a + 1])) / d;
    const v = ((p[b] - p[a]) * (y - p[a + 1]) - (x - p[a]) * (p[b + 1] - p[a + 1])) / d;
    if (u < 0 || v < 0 || u + v > 1) continue;
    const z = p[a + 2] + u * (p[b + 2] - p[a + 2]) + v * (p[c + 2] - p[a + 2]);
    if (z > best && z < 0.3) best = z;
  }
  return best;
}
// Frames come ten times a second: between two of them the platform, and all that moves, glides
// from the one pose to the next, a frame behind the scan.
let motion = null;  // { from, to: { pose, t, movers }, start, wall (ms) }
function moveRobot(pose, t, movers) {
  const now = performance.now();
  const to = { pose, t, movers };
  // From where it is by now, whether or not that was drawn: on a slow display several frames
  // come between two drawings.
  motion = motion
    ? { from: between(now), to, start: now, wall: Math.min(400, Math.max(1, 0.7 * motion.wall + 0.3 * (now - motion.start))) }
    : { from: to, to, start: now, wall: 100 };
}
/** The state at the time `now` on the way from the last frame to this one. */
function between(now) {
  const { from, to } = motion;
  const f = Math.min(1, (now - motion.start) / motion.wall);
  const mix = (a, b) => a + f * (b - a);
  const near = from.pose[3] * to.pose[3] + from.pose[4] * to.pose[4] + from.pose[5] * to.pose[5] + from.pose[6] * to.pose[6] < 0 ? -1 : 1;
  const pose = to.pose.map((v, k) => mix((k < 3 ? 1 : near) * from.pose[k], v));
  const n = Math.hypot(...pose.slice(3));
  for (let k = 3; k < 7; k++) pose[k] /= n;
  return { pose, t: mix(from.t, to.t), movers: Array.from(to.movers, (v, k) => mix(from.movers[k], v)) };
}
/** Draws the platform and the movers where they are now; returns the platform's pose, or null before the first frame. */
function glide() {
  if (!motion) return null;
  const shown = between(performance.now());
  crowd.place(shown.movers);
  robot.place(shown.pose, shown.t);
  return shown.pose;
}

// The map: points of each submap under its pose-graph correction, all under the start transform.
const mapRoot = new THREE.Group();
mapRoot.matrixAutoUpdate = false;
scene3.add(mapRoot);
const submapClouds = new Map();
let mapHeight = [0, 3];
let drawBelow = Infinity;
function heightColor(z) {
  const f = Math.max(0, Math.min(1, (z - mapHeight[0]) / (mapHeight[1] - mapHeight[0])));
  // Blue (low) through cyan and green to yellow (high).
  const stops = [[0.15, 0.35, 0.85], [0.1, 0.75, 0.85], [0.35, 0.85, 0.35], [0.95, 0.85, 0.3]];
  const s = f * (stops.length - 1);
  const i = Math.min(stops.length - 2, Math.floor(s));
  const u = s - i;
  return stops[i].map((c, k) => c + (stops[i + 1][k] - c) * u);
}
const mapMaterial = new THREE.PointsMaterial({ size: 0.045, vertexColors: true, sizeAttenuation: true, ...OVERLAY });
function addMapPoints(submap, points, sensorHeight) {
  let cloud = submapClouds.get(submap);
  if (!cloud) {
    const object = new THREE.Points(new THREE.BufferGeometry(), mapMaterial);
    object.matrixAutoUpdate = false;
    object.frustumCulled = false;
    cloud = new Growing(object, 2048);
    cloud.colors = true;
    cloud.allocate(2048);
    submapClouds.set(submap, cloud);
    mapRoot.add(object);
    setSubmapMatrix(submap);
  }
  for (let i = 0; i < points.length; i += 3) {
    const z = points[i + 2] + sensorHeight;
    if (z < drawBelow) cloud.push(points[i], points[i + 1], points[i + 2], heightColor(z));
  }
  cloud.commit();
}
const matrixOf = (pose) => new THREE.Matrix4().compose(
  new THREE.Vector3(pose[0], pose[1], pose[2]), new THREE.Quaternion(pose[3], pose[4], pose[5], pose[6]), new THREE.Vector3(1, 1, 1));
function setSubmapMatrix(submap) {
  const cloud = submapClouds.get(submap);
  if (!cloud || !track) return;
  cloud.object.matrix.copy(matrixOf(track.correction(submap)));
  cloud.object.matrixWorldNeedsUpdate = true;
}

// --- camera ------------------------------------------------------------------------------------
let followed = new THREE.Vector3();
/** What the camera looks at: the platform; ahead of it beside each other, where the spoofer acts. */
function aimOf(p, yaw) {
  const ahead = comparing() && $('camera').value === 'chase' ? 4 : 0;
  return new THREE.Vector3(p[0] + ahead * Math.cos(yaw), p[1] + ahead * Math.sin(yaw), p[2]);
}
let chaseYaw = 0;
function resetCamera(p, yaw) {
  followed.set(p[0], p[1], p[2]);
  controls.target.copy(aimOf(p, yaw));
  const mode = $('camera').value;
  if (mode === 'top') camera.position.set(p[0], p[1] - 0.01, p[2] + topHeight());
  else {
    const [back, up] = chaseFrom();
    camera.position.set(p[0] - back * Math.cos(yaw), p[1] - back * Math.sin(yaw), p[2] + up);
  }
  chaseYaw = yaw;
  controls.update();
}
/**
 * How far behind and above the platform the camera is: steeper indoors, to look over the walls, and
 * low in the tunnel, to pass under its signs and fans.
 */
function chaseFrom() {
  const scene = chosenScene();
  if (scene.fittings !== undefined) return [6.5, 2.3];
  if (comparing()) return [5, 3.3];  // nothing hides the scan: lower, to see what is far
  return scene.outdoor && !scene.storey_m ? [7.5, 4.8] : [4.6, 6.2];
}
/** How high the top view looks from: about half the scene's size. */
function topHeight() {
  const [x0, y0, x1, y1] = chosenScene().bounds;
  return Math.max(30, Math.min(110, 0.55 * Math.max(x1 - x0, y1 - y0)));
}
function followCamera(pose, dt) {
  const p = new THREE.Vector3(pose[0], pose[1], pose[2]);
  const mode = $('camera').value;
  const q = pose.slice(3);
  const yaw = Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
  if (mode === 'chase') {
    let d = yaw - chaseYaw;
    d = Math.atan2(Math.sin(d), Math.cos(d));
    chaseYaw += d * Math.min(1, dt * 2.5);
    const [back, up] = chaseFrom();
    const target = new THREE.Vector3(p.x - back * Math.cos(chaseYaw), p.y - back * Math.sin(chaseYaw), p.z + up);
    camera.position.lerp(target, Math.min(1, dt * 4));
    controls.target.lerp(aimOf(pose, chaseYaw), Math.min(1, dt * 6));
  } else {
    const delta = p.clone().sub(followed);
    camera.position.add(delta);
    controls.target.add(delta);
    if (mode === 'top') {
      camera.position.set(controls.target.x, controls.target.y - 0.01, Math.max(camera.position.z, controls.target.z + 15));
    }
  }
  followed.copy(p);
}
function turnCamera() {
  if (lastTruth) resetCamera(lastTruth, chaseYaw);
  else resetCamera([followed.x, followed.y, followed.z], chaseYaw);
}
$('camera').addEventListener('change', turnCamera);
let hitAt = -Infinity;  // the distance travelled when it last ran into something
let lastScan = null;  // the last frame's points, to compare
/** Switches between the whole view and the scan beside itself. */
function showCompare() {
  const on = comparing();
  document.body.classList.toggle('compare', on);
  $('half-left').hidden = !on;
  $('half-right').hidden = !on;
  fitCamera();
  turnCamera();
  if (on && lastScan) compare.show(lastScan, drawBelow, heightColor);
  if (!on) drawChart();
}
$('compare').addEventListener('change', showCompare);

// --- error chart -------------------------------------------------------------------------------
const chart = $('chart');
const chartCtx = chart.getContext('2d');
let errorSeries = { odom: [], slam: [] };  // [distance, error]
function drawChart() {
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const w = chart.clientWidth;
  const h = chart.clientHeight;
  if (chart.width !== w * dpr) { chart.width = w * dpr; chart.height = h * dpr; }
  const c = chartCtx;
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, w, h);
  const all = errorSeries.odom.concat(errorSeries.slam);
  const maxD = Math.max(10, ...errorSeries.odom.map((p) => p[0]));
  const maxE = Math.max(0.1, ...all.map((p) => p[1])) * 1.1;
  const L = 44;
  const R = 10;
  const T = 18;
  const B = 18;
  c.font = '11px system-ui, sans-serif';
  c.fillStyle = '#9aa3ac';
  c.fillText(lang === 'ja' ? '誤差 (m) / 移動距離 (m)' : 'error (m) over distance (m)', L, 12);
  c.strokeStyle = '#343a41';
  c.beginPath();
  c.moveTo(L, T);
  c.lineTo(L, h - B);
  c.lineTo(w - R, h - B);
  c.stroke();
  c.fillText(maxE.toFixed(2), 4, T + 8);
  c.fillText('0', L - 12, h - B);
  c.fillText(maxD.toFixed(0), w - R - 24, h - 4);
  const plot = (series, color) => {
    if (series.length < 2) return;
    c.strokeStyle = color;
    c.lineWidth = 1;
    c.beginPath();
    series.forEach(([d, e], i) => {
      const x = L + (d / maxD) * (w - L - R);
      const y = h - B - (e / maxE) * (h - T - B);
      if (i) c.lineTo(x, y); else c.moveTo(x, y);
    });
    c.stroke();
  };
  plot(errorSeries.odom, '#f0a04b');
  plot(errorSeries.slam, '#5aa9f0');
}

// --- the run -----------------------------------------------------------------------------------
const odometryWorker = new Worker('worker.js');
const backendWorker = new Worker('backend_worker.js');
let readyCount = 0;
let runId = 0;
let running = false;
let paused = false;
let track = null;
let config = null;
let lastTruth = null;
let lastMs = { sim: 0, odometry: 0, backend: 0 };
let backendMsAvg = 0;
let distance = 0;
let wallStart = 0;
let simTime = 0;
let latestErrors = null;
let graphDirty = false;
let behind = 0;

function showStart() {
  $('start').disabled = running || modelBusy || readyCount < 2;
  $('fittings').disabled = running;
}
function onReady() {
  readyCount += 1;
  showStart();
  if (readyCount === 2) {
    $('loading').hidden = true;
    setStatus(modelBusy ? 's_model' : 's_ready');
  }
}
const onError = (message) => {
  setStatus('raw', [tr('s_error') + message], 'bad');
  window.lidarSim.error = message;
  finish();
};

odometryWorker.onmessage = (e) => {
  const m = e.data;
  if (m.type === 'ready') onReady();
  else if (m.type === 'error') onError(m.message);
  else if (m.type === 'bag') onBag(m);
  else if (m.run !== runId) return;
  else if (m.type === 'started') onStarted(m);
  else if (m.type === 'waiting') setStatus('s_slow', [], 'warn');
  else if (m.type === 'frame') onFrame(m);
  else if (m.type === 'done') {
    window.lidarSim.odometryDone = true;
    if (config.backend && !backendDone) setStatus('s_waiting');
    maybeDone();
  }
};
backendWorker.onmessage = (e) => {
  const m = e.data;
  if (m.type === 'ready') onReady();
  else if (m.type === 'error') onError(m.message);
  else if (m.run !== runId) return;
  else if (m.type === 'backend') onBackend(m);
  else if (m.type === 'backend-done') {
    backendDone = true;
    maybeDone();
  }
};

function clearRun() {
  lastScan = null;
  compare.clear();
  movingPoints.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
  for (const p of [spoofedPoints, doubtedPoints, recalledPoints]) p.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
  for (const g of [truthLine, odomLine, slamLine]) g.clear();
  for (const cloud of submapClouds.values()) { mapRoot.remove(cloud.object); cloud.object.geometry.dispose(); }
  submapClouds.clear();
  scanPoints.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
  blockedPoints.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
  loopLines.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
  nodePoints.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
  errorSeries = { odom: [], slam: [] };
  pendingBackend = [];
  latestErrors = null;
  distance = 0;
  hitAt = -Infinity;
  simTime = 0;
  behind = 0;
  backendMsAvg = 0;
  drawChart();
}

function startRun() {
  runId += 1;
  const sceneId = $('scene').value;
  const scene = chosenScene();
  config = {
    run: runId, scene: sceneId, platform: $('platform').value, seed: Number($('seed').value) || 0,
    imuNoise: Number($('imu').value), rangeNoise: Number($('range').value) / 100,
    drift: Number($('drift').value), movers: Number($('movers').value),
    ...(scene.fittings !== undefined && { fittings: scene.fittings }),
    backend: $('backend').checked, manual: $('drive').value === 'manual', laps: Number($('laps').value),
    speed: Number($('speed').value), record: $('record').checked,
    skipMoving: $('skip-moving').checked && $('estimator').value !== 'bridge',
    guard: $('guard').checked && $('estimator').value !== 'bridge',
    crate: $('crate').checked,
    brakes: [{ from_s: 0, mode: $('estimator').value === 'bridge' ? '' : $('brake').value }],  // and what it was changed to
    estimator: $('estimator').value === 'bridge' ? { name: '' } : null,  // null: RKO-LIO
    interference: [{ from_s: 0, settings: interference() }],  // and what it was changed to, when
    model: model ? { name: model.name, keepScene: $('model-keep').checked } : null,
  };
  track = null;  // until the worker has started
  recording = config.record ? { frames: 0, bytes: 0, full: false, finished: false } : recording;
  showRecording();
  showEstimator();
  $('legend-moving').hidden = !config.skipMoving;
  $('legend-doubted').hidden = !config.guard;
  buildWorld(scene);
  clearRun();
  mapHeight = { campus: [0, 10], warehouse: [0, 8], garage: [0, 9], tunnel: [0, 7] }[sceneId] ?? [0, 2.6];
  drawBelow = scene.drawBelow;
  const channel = new MessageChannel();
  if (config.backend) {
    backendWorker.postMessage({ type: 'start', run: runId, port: channel.port2,
      backendParams: { ...LidarSimPipeline.sceneBackendParams(scene), use_scan_context: $('place').checked } }, [channel.port2]);
  }
  const start = Object.assign({
    type: 'start', port: channel.port1, estimatorUrl: config.estimator && $('bridge-url').value.trim(),
  }, config, { interference: config.interference[0].settings, brake: config.brakes[0].mode });
  const transfer = [channel.port1];
  if (model) {
    // A copy: the page keeps the model for the next run.
    start.model = Object.assign({ buffer: model.buffer.slice(0) }, config.model);
    transfer.push(start.model.buffer);
  }
  odometryWorker.postMessage(start, transfer);
  running = true;
  paused = false;
  window.lidarSim.done = false;
  window.lidarSim.odometryDone = false;
  backendDone = false;
  showStart();
  $('results').disabled = false;
  $('stop').disabled = false;
  $('pause').disabled = false;
  $('pause').textContent = tr('pause');
  $('keys').hidden = !config.manual;
  setStatus(config.estimator ? 's_connecting' : 's_init');
}

function onStarted(m) {
  if (config.estimator) {
    config.estimator.name = m.estimator;
    showEstimator();
  }
  if (m.model) {
    config.model = Object.assign(config.model, { triangles: m.model.triangles, materials: m.model.materials, blocked_route_m: m.model.blockedCount / 10 });
    showBlocked(m.model.blocked, m.model.blockedCount);
  }
  track = new Track(m.start, m.sensorHeight);
  config.sensorHeight = m.sensorHeight;
  mapRoot.matrix.copy(matrixOf(track.startTransform));
  mapRoot.matrixWorldNeedsUpdate = true;
  recalledPoints.matrix.copy(mapRoot.matrix);
  recalledPoints.matrixWorldNeedsUpdate = true;
  wallStart = performance.now();
  simTime = 0;
}

function onFrame(m) {
  track.addTruth(m.truth);
  for (const o of m.outputs) track.addOutput(o);
  // Truth and odometry lines.
  for (const s of m.truth) truthLine.push(s.pose[0], s.pose[1], s.pose[2]);
  truthLine.commit();
  if (lastTruth) distance += Math.hypot(m.truth[m.truth.length - 1].pose[0] - lastTruth[0], m.truth[m.truth.length - 1].pose[1] - lastTruth[1]);
  lastTruth = m.truth[m.truth.length - 1].pose;
  for (const o of m.outputs) {
    const p = track.toWorld(o.pose);
    odomLine.push(p[0], p[1], p[2]);
    const tp = track.truthAt(o.t);
    errorSeries.odom.push([distance, Math.hypot(p[0] - tp[0], p[1] - tp[1], p[2] - tp[2])]);
    if (!config.backend) errorSeries.slam.push([distance, Math.hypot(p[0] - tp[0], p[1] - tp[1], p[2] - tp[2])]);
  }
  odomLine.commit();
  if (!config.backend) {
    for (const o of m.outputs) { const p = track.toWorld(o.pose); slamLine.push(p[0], p[1], p[2]); }
    slamLine.commit();
  }
  if (m.map) for (const x of m.map) addMapPoints(x.submap, x.points, config.sensorHeight);
  flushBackend();
  // The current scan.
  const drawn = (wanted) => {
    const kept = new Float32Array(m.scan.length);
    let n = 0;
    for (let i = 0; i < m.scan.length; i += 3) {
      const kind = m.doubted?.[i / 3] ? 3 : m.spoofed?.[i / 3] ? 2 : m.left?.[i / 3] ? 1 : 0;
      if (m.scan[i + 2] >= drawBelow || kind !== wanted) continue;
      kept[n++] = m.scan[i];
      kept[n++] = m.scan[i + 1];
      kept[n++] = m.scan[i + 2];
    }
    return new THREE.BufferAttribute(kept.subarray(0, n), 3);
  };
  scanPoints.geometry.setAttribute('position', m.left || m.doubted || m.spoofed || Number.isFinite(drawBelow) ? drawn(0) : new THREE.BufferAttribute(m.scan, 3));
  if (m.left) movingPoints.geometry.setAttribute('position', drawn(1));
  if (m.doubted) doubtedPoints.geometry.setAttribute('position', drawn(3));
  spoofedPoints.geometry.setAttribute('position', m.spoofed ? drawn(2) : new THREE.BufferAttribute(new Float32Array(0), 3));
  recalledPoints.geometry.setAttribute('position', new THREE.BufferAttribute(m.brake?.unseen ?? new Float32Array(0), 3));
  $('legend-recalled').hidden = !m.brake?.unseen.length;
  scanPoints.geometry.computeBoundingSphere();
  lastScan = { scan: m.scan, plain: m.plain, spoofed: m.spoofed, doubted: m.doubted };
  if (comparing()) compare.show(lastScan, drawBelow, heightColor);
  moveRobot(lastTruth, m.t, m.movers);
  cutAbove(chosenScene(), Math.max(0.001, lastTruth[2] - config.sensorHeight));
  lastMs.sim = m.ms.sim;
  lastMs.odometry = m.ms.odometry;
  behind = m.behind;
  simTime = m.t + 0.1;
  $('h-points').textContent = (m.scan.length / 3).toLocaleString();
  if (m.rec) {
    recording = m.rec;
    if (m.frame % 5 === 0 || m.rec.full) showRecording();
  }
  if (m.frame % 5 === 0) refreshHud();
  if (m.warnings.length) console.warn(m.warnings.join('\n'));
  const lapOf = config.manual ? '' : ` · ${tr('lap', Math.min(m.lap + 1, config.laps), config.laps)}`;
  // Once it ran into something, that is why it stands, not the brake.
  if (m.collided) hitAt = distance;
  if (distance - hitAt < 0.05) setStatus('s_collided', [], 'warn');
  else if (m.t < 1.5) setStatus(config.estimator ? 's_still' : 's_init');
  else if (m.brake?.near) setStatus('s_near', [], 'warn');
  else if (m.brake?.slow) setStatus('s_slow_view', [], 'warn');
  else if (behind > 10) setStatus('s_backend', [behind], 'warn');
  else setStatus('raw', [tr('s_running') + lapOf]);
}

// The backend's results can arrive before the odometry worker's frame with those outputs: they
// wait for it.
let pendingBackend = [];
function onBackend(m) {
  pendingBackend.push(m);
  if (track) flushBackend();
}
function flushBackend() {
  while (pendingBackend.length && !pendingBackend[0].results.some((r) => !track.outputs[r.index])) {
    applyBackend(pendingBackend.shift());
  }
}
function applyBackend(m) {
  for (const r of m.results) track.addBackend(r.index, r);
  backendMsAvg = backendMsAvg ? 0.9 * backendMsAvg + 0.1 * (m.ms / Math.max(1, m.results.length)) : m.ms;
  lastMs.backend = m.ms / Math.max(1, m.results.length);
  for (const x of m.map) addMapPoints(x.submap, x.points, config.sensorHeight);
  for (const r of m.results) if (r.newSubmap) setSubmapMatrix(r.newSubmap.id);
  if (m.optimized) {
    for (const id of submapClouds.keys()) setSubmapMatrix(id);
    graphDirty = true;
  }
  // The SLAM line: appended while the graph holds, redrawn after an optimization.
  if (graphDirty) rebuildSlam();
  else {
    for (const r of m.results) {
      const o = track.outputs[r.index];
      const p = track.toWorld(track.slamPose(o));
      slamLine.push(p[0], p[1], p[2]);
      const tp = track.truthAt(o.t);
      errorSeries.slam.push([errorSeries.odom[r.index]?.[0] ?? distance, Math.hypot(p[0] - tp[0], p[1] - tp[1], p[2] - tp[2])]);
    }
    slamLine.commit();
  }
  drawGraph();
}

function rebuildSlam() {
  graphDirty = false;
  slamLine.clear();
  errorSeries.slam = [];
  for (let i = 0; i < track.outputs.length; i++) {
    const o = track.outputs[i];
    if (!o || o.submap < 0) break;
    const p = track.toWorld(track.slamPose(o));
    slamLine.push(p[0], p[1], p[2]);
    const tp = track.truthAt(o.t);
    errorSeries.slam.push([errorSeries.odom[i]?.[0] ?? 0, Math.hypot(p[0] - tp[0], p[1] - tp[1], p[2] - tp[2])]);
  }
  slamLine.commit();
}

function drawGraph() {
  const world = track.submaps.map((s) => track.toWorld(s.optimized));
  nodePoints.geometry.setAttribute('position', new THREE.BufferAttribute(Float32Array.from(world.flatMap((p) => p.slice(0, 3))), 3));
  const segs = [];
  for (const [a, b] of track.loops) {
    if (!world[a] || !world[b]) continue;
    segs.push(...world[a].slice(0, 3), ...world[b].slice(0, 3));
  }
  loopLines.geometry.setAttribute('position', new THREE.BufferAttribute(Float32Array.from(segs), 3));
}

function fmt(v, unit = ' m') {
  return Number.isFinite(v) ? v.toFixed(v < 1 ? 3 : 2) + unit : '–';
}
function refreshHud() {
  if (!track) return;
  latestErrors = track.errors();
  window.lidarSim.errors = latestErrors;
  const e = latestErrors;
  $('h-time').textContent = `${simTime.toFixed(1)} s`;
  $('h-dist').textContent = `${e.distance.toFixed(1)} m`;
  $('h-submaps').textContent = config.backend ? String(track.submaps.length) : '–';
  $('h-odom-ate').textContent = fmt(e.odometry.ate);
  $('h-odom-now').textContent = fmt(e.odometry.final);
  $('h-slam-ate').textContent = config.backend ? fmt(e.slam.ate) : '–';
  $('h-slam-now').textContent = config.backend ? fmt(e.slam.final) : '–';
  $('h-loops').textContent = config.backend ? String(e.loops) : '–';
  $('h-ms').textContent = `${lastMs.sim.toFixed(0)} · ${lastMs.odometry.toFixed(0)} · ${config.backend ? backendMsAvg.toFixed(0) : '–'}`;
  const wall = (performance.now() - wallStart) / 1000;
  $('h-rt').textContent = wall > 0 ? `${(simTime / wall).toFixed(2)}×` : '–';
  drawChart();
}

let backendDone = false;
function maybeDone() {
  if (!window.lidarSim.odometryDone || (config.backend && !backendDone)) return;
  flushBackend();
  onDone();
}
function onDone() {
  refreshHud();
  setStatus('s_done', [], '');
  window.lidarSim.done = true;
  finish();
}
function finish() {
  running = false;
  showStart();
  $('stop').disabled = true;
  $('pause').disabled = true;
}

$('start').addEventListener('click', startRun);

// --- the recording (rosbag.js, in the odometry worker) --------------------------------------------
function showRecording() {
  $('bag').disabled = !recording || recording.frames === 0;
  $('rec-info').textContent = !recording ? tr('rec_hint')
    : recording.finished ? `${tr('rec_info', recording.frames, (recording.bytes / 1e6).toFixed(0), recording.full)} ${tr('rec_done')}`
      : tr('rec_info', recording.frames, (recording.bytes / 1e6).toFixed(0), recording.full);
}
/** The last recording as an MCAP Blob (null without one); ends that recording. */
function requestBag() {
  return new Promise((resolve) => {
    bagWaiters.push(resolve);
    odometryWorker.postMessage({ type: 'bag' });
  });
}
function onBag(m) {
  if (!m.none && recording) {
    recording.finished = true;
    showRecording();
  }
  const waiters = bagWaiters;
  bagWaiters = [];
  for (const w of waiters) w(m.none ? null : m.blob);
}
$('bag').addEventListener('click', async () => {
  const blob = await requestBag();
  if (!blob) return;
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = `lidar_sim_${config.scene}_${config.platform}_seed${config.seed}.mcap`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 60000);
});
$('stop').addEventListener('click', () => {
  odometryWorker.postMessage({ type: 'stop' });
  runId += 1;  // ignore what is still on its way
  refreshHud();
  setStatus('s_stopped');
  finish();
});
$('pause').addEventListener('click', () => {
  paused = !paused;
  odometryWorker.postMessage({ type: 'pause', paused });
  $('pause').textContent = tr(paused ? 'resume' : 'pause');
});
$('speed').addEventListener('change', () => odometryWorker.postMessage({ type: 'speed', factor: Number($('speed').value) }));
for (const [id, object] of [['show-world', worldRoot], ['show-scan', scanPoints], ['show-map', mapRoot], ['show-odom', odomLine.object]]) {
  $(id).addEventListener('change', () => { object.visible = $(id).checked; });
}

// Manual driving.
const keys = new Set();
function sendControl() {
  if (!running || !config.manual) return;
  const p = PLATFORMS[config.platform];
  const fwd = (keys.has('w') || keys.has('arrowup') ? 1 : 0) - (keys.has('s') || keys.has('arrowdown') ? 1 : 0);
  const turn = (keys.has('a') || keys.has('arrowleft') ? 1 : 0) - (keys.has('d') || keys.has('arrowright') ? 1 : 0);
  odometryWorker.postMessage({ type: 'control', v: fwd * p.cruise, w: turn * p.options.max_yaw_rate_rad_s * 0.8 });
}
window.addEventListener('keydown', (e) => {
  if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement) return;
  const k = e.key.toLowerCase();
  if (['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright'].includes(k)) {
    if (running && config.manual) e.preventDefault();
    keys.add(k);
    sendControl();
  }
});
window.addEventListener('keyup', (e) => { keys.delete(e.key.toLowerCase()); sendControl(); });

// --- render loop -------------------------------------------------------------------------------
/** The camera's shape: the canvas's, or half of it. */
function fitCamera() {
  camera.aspect = canvas.clientWidth / (comparing() ? 2 : 1) / Math.max(1, canvas.clientHeight);
  camera.updateProjectionMatrix();
}
function resize() {
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (canvas.width !== Math.floor(w * renderer.getPixelRatio()) || canvas.height !== Math.floor(h * renderer.getPixelRatio())) {
    renderer.setSize(w, h, false);
    fitCamera();
    drawChart();
  }
}
// When drawing is slow the view first gets coarser on dense screens, where a finer picture shows
// least, down to one pixel per CSS pixel. Then the shadows, reflections and surface detail go,
// unless the user has set them.
const SMOOTH_FPS = 25;
const SLOW_FPS = 10;
const WATCH_MS = 4000;
let richChosen = false;
let slowSince = null;
let framesSince = 0;
$('rich').addEventListener('change', () => { richChosen = true; $('rich-note').textContent = ''; look.setRich($('rich').checked); });
function watchSpeed(t) {
  const coarser = renderer.getPixelRatio() > 1;
  const plainer = !richChosen && look.rich && model;
  if (!(coarser || plainer) || modelBusy || document.hidden) { slowSince = null; return; }
  if (slowSince === null) { slowSince = t + 1500; framesSince = 0; return; }  // past the first frames' compiling
  if (t < slowSince) return;
  framesSince += 1;
  if (t - slowSince < WATCH_MS) return;
  const fps = framesSince * 1000 / (t - slowSince);
  if (fps < SMOOTH_FPS && coarser) {
    // Half the pixels, or all that can be spared.
    renderer.setPixelRatio(fps < SLOW_FPS ? 1 : Math.max(1, renderer.getPixelRatio() / 1.4));
  } else if (fps < SLOW_FPS && plainer) {
    $('rich').checked = false;
    look.setRich(false);
    $('rich-note').textContent = tr('rich_off');
  }
  slowSince = t;
  framesSince = 0;
}
let lastFrame = performance.now();
function animate() {
  const t = performance.now();
  const dt = Math.min(0.1, (t - lastFrame) / 1000);
  lastFrame = t;
  resize();
  const shown = glide();
  if (shown && running) followCamera(shown, dt);
  watchSpeed(t);
  controls.update();
  if (comparing()) {
    const s = interference();
    const at = shown || startPose(chosenScene(), $('platform').value);
    compare.draw(renderer, camera, canvas.clientWidth, canvas.clientHeight, at,
      PLATFORMS[$('platform').value].options.sensor_height_m, s.spoof ? s.spoofAt * Math.PI / 180 : null);
  } else renderer.render(scene3, camera);
  requestAnimationFrame(animate);
}

// For scripted checks (tools in this directory, or a browser console).
window.lidarSim = { get ready() { return readyCount === 2 && !modelBusy; }, done: false, errors: null, error: null, start: startRun, bag: requestBag };

applyLanguage();
$('laps').value = chosenScene().laps;
updateLabels();

// --- links and results (share.js) -------------------------------------------------------------
// What a settings link carries: the world, the sensors, the SLAM and the speed, in the order
// they depend on each other (a scene sets its platforms and laps). Not an estimator's address: a
// link must not choose where the data goes.
const SHARED = ['scene', 'platform', 'drive', 'brake', 'laps', 'movers', 'crate', 'fittings', 'model', 'model-keep', 'imu', 'range', 'seed', ...INTERFERENCE, 'estimator', 'skip-moving', 'guard', 'drift', 'backend', 'place', 'speed', 'compare'];
let linkNote = null;
const settingsLink = () => share.link(location.href, document, 'lidar_sim', SHARED);
function showLink(url, note) {
  linkNote = note;
  $('link-row').hidden = false;
  $('link-out').value = url;
  $('link-note').textContent = tr(note);
}
try {
  const shared = share.decode(location.hash, 'lidar_sim');
  if (shared) {
    // A link from before there were movers means a run without them.
    if (!('movers' in shared)) $('movers').value = 0;
    if (!('skip-moving' in shared)) $('skip-moving').checked = false;
    if (!('guard' in shared)) $('guard').checked = false;
    if (!('brake' in shared)) $('brake').value = '';
    if (!('crate' in shared)) $('crate').checked = false;
    if (!('compare' in shared)) $('compare').checked = false;
    // One from before there were these means the plain sensor, as the page starts with.
    for (const id of INTERFERENCE) if (!(id in shared)) shared[id] = $(id).tagName === 'SELECT' ? '' : $(id).defaultValue;
    share.apply(document, shared, SHARED);
    updateLabels();
    showLink(location.href, 'link_loaded');
  }
} catch (err) {
  // The page keeps its defaults; the link's problem stays next to it.
  showLink(location.href, String(err?.message ?? err));
}
$('lang').addEventListener('click', () => { if (linkNote) $('link-note').textContent = tr(linkNote); });
$('link').addEventListener('click', async () => {
  const url = settingsLink();
  showLink(url, '');
  let copied = false;
  try { await navigator.clipboard.writeText(url); copied = true; } catch { /* shown for copying by hand */ }
  showLink(url, copied ? 'link_copied' : 'link_manual');
});
/** The run so far: its settings link and conditions, errors and error over distance. */
function results() {
  if (!config || !track) return null;
  return {
    sim: 'lidar_sim', link: settingsLink(), config, simulated_s: simTime, distance_m: distance,
    errors: track.errors(),
    error_over_distance: {
      odometry: errorSeries.odom.map(([d, e]) => ({ distance_m: d, error_m: e })),
      slam: errorSeries.slam.map(([d, e]) => ({ distance_m: d, error_m: e })),
    },
  };
}
$('results').addEventListener('click', () => {
  const r = results();
  if (r) share.downloadJson(document, `lidar_sim_${config.scene}_${config.platform}_seed${config.seed}_results.json`, r);
});
window.lidarSim.results = results;
$('model').options[1].disabled = !hasModel();
buildWorld(chosenScene());
if (comparing()) showCompare();
if ($('model').value === 'bundled' && !modelBusy && !model) loadModel();
requestAnimationFrame(animate);
