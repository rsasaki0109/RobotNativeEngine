// The page: draws the simulation (worker.js) with three.js and passes on the controls.
import {
  AmbientLight, ArrowHelper, BoxGeometry, BufferAttribute, BufferGeometry, CanvasTexture, CapsuleGeometry, Color, CylinderGeometry, DirectionalLight,
  DynamicDrawUsage, GLTFLoader, Group, HemisphereLight, Line, LineBasicMaterial, Mesh,
  MeshStandardMaterial, OrbitControls, PCFShadowMap, PerspectiveCamera, PlaneGeometry, Points, PointsMaterial, Raycaster, Scene, SphereGeometry, SRGBColorSpace,
  Vector2, Vector3, WebGLRenderer,
} from './pkg/three.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);

// ---- Language ---------------------------------------------------------------------------------
const JA = {
  back: '← シミュレータ一覧', title: '脚ロボット',
  lede: '坂、段差、でこぼこの上を、四足ロボット Unitree Go2 が歩きます。RNE の接触物理で動き、内蔵の歩行（トロット）がモーターのトルクだけで歩かせます。地面が難しすぎると転びます。「家」と「野原」では自分で道を見つけて歩き、背中に腕を付けると「家」で物を取って来ます。',
  'h-course': 'コース', course: '地面', x_rough: 'でこぼこの形', x_house: '箱の置き方', x_field: '地形', friction: '滑りにくさ（摩擦）', people: '歩き回る人の数', 't-bumps': '人への接触', o_bumped: '人に接触',
  walk: 'ゴールまで歩く', stop: '止まる', restart: '最初から',
  'h-drive': '操縦', speed: '歩く速さ', 'turn-left': '左を向く', 'turn-right': '右を向く', forward: '前', 'back-up': '後ろ', left: '左', right: '右',
  'drive-hint': 'ボタンを押し続けるか、W A S D で歩き、Q E で向きを変えます。矢印キーでも歩いて曲がれます。',
  'h-push': '押す', push: '強さ', 'push-left': '左へ', 'push-right': '右へ', 'push-front': '前へ', 'push-back': '後ろへ', 'throw-down': '投げ倒す', 'get-up': '起き上がる', 'stand-up': '立った姿勢で置き直す',
  'fall-hint': '投げ倒すと、力の抜けた体がいろいろな向きで落ちます。起き上がるときに使うのは自分のモーターとセンサーだけです。5 回試してだめなら、立った姿勢で置き直します。',
  'h-gait': '歩き方', 'l-gait': '帯は足が地面に着いている間（直近 3 秒）', lift: '足を上げる高さ', looks: '先の地面を LiDAR で見る', 'looks-about': '見ると、段の角を避けて足を置き、段より高く足を上げます。外すと、足が当たって初めて段に気づきます。自作の歩行にも、外すと地図を送りません。どちらも、本当の位置や速さは使いません。', period: '1 歩の周期',
  'h-speed': '速度', 'l-asked': '指示', 'l-measured': '実際', 'l-span': '前向き、直近 10 秒',
  'h-own': '自作プログラム', 'own-url': 'アドレス', own_connect: '接続', own_disconnect: '切断', 'own-protocol': 'プロトコル', 'l-estimate': '自作の推定',
  'own-hint': '手元のプログラムに、内蔵の歩行か自律移動の代わりをしてもらいます。歩行には、関節・IMU・足裏の力を毎秒最大 500 回と、LiDAR から作った足元の高さの地図を毎秒最大 20 回送り、12 個のモーターを動かしてもらいます。自律移動（「家」と「野原」）には、関節などに加えて LiDAR の点と行き先を 0.1 秒ごとに送り、歩く速さと向きを内蔵の歩行に指示してもらいます。腕を付けると、手の深度カメラの画像も送り、腕と指を動かして物を取って来てもらえます。どちらにも正しい位置や速度は送りません。試すには、1 つ目と、残りのどちらかを同じフォルダに保存し、後のほうを実行します（numpy が必要です。fetch_nav.py には lidar_nav.py も要ります）:',
  own_off: '内蔵の歩行と自律移動が動かします。', own_house: '道を決めるプログラムは、LiDAR で道を探す「家」と「野原」のコースだけで動きます。コースをどちらかにして、もう一度接続してください。', own_connecting: '接続中… シミュレーションは待っています。', own_gait: '{name} が歩かせています（毎秒 {hz} 回、返事は {ms} ms）。', own_navigation: '{name} が道を決めています（毎秒 {hz} 回、返事は {ms} ms）。',
  'p_can': '缶を取って来る', 'p_carton': '紙パックを取って来る', 'p_block': '積み木を取って来る', 'p_jar': 'びんを取って来る', 'p_can-12': '12 cm の階段の家で缶', 'p_block-12': '12 cm の階段の家で積み木', 'p_people-carton': '人が歩く中で紙パック', 'p_people-jar': '人が歩く中でびん', 'p_pushed-can': '押し倒されても缶', 'p_nothing': '何もない場所',
  'p_table-can': '机の上の缶', 'p_table-carton': '机の上の紙パック', 'p_table-block-12': '12 cm の階段の家で机の上の積み木', 'p_table-jar': '机の上のびん', 'p_people-table-block': '人が歩く中で机の上の積み木', 'p_pushed-table-jar': '押し倒されても机の上のびん', 'p_table-tidy': '机の上から片付ける', 'p_people-table-tidy': '人が歩く中で机の上から',
  o_dropped: '倒したか、離していない', f_yours: '自作プログラムが取りに行っています。', f_not_yours: '接続中の自作プログラムは、物を取って来る課題（"fetch"）を受け取りません。クリックした場所へは歩いて行きます。', g_gave_up: 'あきらめました。{r}', 'ba-fetching': '物を取って来る（16）',
  'fetch-bench-hint': '16 の課題です。腕を付けた四足ロボットが「家」で、缶・紙パック・積み木・びんを取って来ます。12 cm の階段の家、3 人が歩き回る中、途中で押し倒される場合もあります。6 つでは、物が高さ 25〜40 cm の机の上にあります。1 つは何もない場所で、「ない」と言えば成功です。教えるのは、物から左右と前後に最大 20 cm ずれた場所です。時間内に、置くはずの場所から 20 cm 以内に立てて置き、手を離せば成功です。"fetch" を受け取る自作プログラムを接続していると、同じ課題を自作と RNE の両方が行います。1 回に 5〜30 秒かかります。',
  tidy: '全部片付ける…', tidy_where: 'どこに並べるか、床をクリックしてください', 'tidy-hint': '「全部片付ける…」を押して、空いた床をクリックします。床や机にある物を 1 つずつ取って来て、そこに横一列に並べます。教えるのは、それぞれの物のおおよその場所（25 cm 刻み）だけです。失敗した物は、後でもう一度取りに行きます。',
  t_no_room: 'そこには、物を並べて前に立てるだけの平らな床がありません。別の場所をクリックしてください。', t_going: '片付け中: {n} 個のうち {k} 個を並べました。', t_over: '片付けが終わりました: {n} 個のうち {k} 個を並べました（{t} 秒）。',
  j_now: '取りかかっています', j_later: 'これから', j_again: 'もう一度取りに行きます', j_brought: '並べました（ずれ {d} cm）', j_not_found: '見つかりませんでした', j_too_wide: '大きすぎます', j_no_way: '道が見つかりませんでした', j_lost: 'つかみそこねました', j_fell: '何度も転びました', j_gave_up: 'あきらめました',
  'ba-tidying': 'お片付け（6）', p_tidy: '全部片付ける', 'p_tidy-12': '12 cm の階段の家で', 'p_people-tidy': '人が歩く中で', 'p_pushed-tidy': '2 回押し倒されても', o_some_missing: '並んでいない物がある', b_things: '並べた物',
  'tidy-bench-hint': '6 つの課題です。腕を付けた四足ロボットが「家」で、4 つの物を全部、出発地点の近くに横一列に並べます。ふつうの家、12 cm の階段の家、3 人が歩き回る中、途中で 2 回押し倒される場合があります。2 つでは、物が机の上にあります。教えるのは、物から左右と前後に最大 20 cm ずれた場所です。時間内に、4 つとも決めた位置から 20 cm 以内に立っていれば成功です（ロボットと一緒に倒れた物は、横倒しでもかまいません）。"fetch" を受け取る自作プログラムを接続していると、同じ課題を自作と RNE の両方が行います。1 回に 30 秒ほどかかります。',
  n_failed: 'あきらめました。', 'bench-about': '課題', 'ba-gait': '歩行（24）', 'ba-navigation': '自律移動（21）',
  'nav-bench-hint': '21 の課題です。「家」が 16、「野原」が 5 です。「家」では、1 階の広間へ、2〜12 cm の階段の家で 2 階へ、速く、往復、3 人が歩き回る中を、たどり着けない場所へ、3 か所の巡回（1 台だけ、3 人が歩き回る中、途中で 2 回押し倒される）があります。「野原」では、3 段階の急さの土手と溝を越える、速く越える、往復の途中で 2 回押し倒される、があります。人に触れたら失敗です。自作の自律移動を接続していると、同じ課題を自作と RNE の両方が、どちらも内蔵の歩行で行います。時間内に転ばず（押し倒される巡回を除く）、ゴールから 50 cm 以内で「着いた」と言えば成功です。たどり着けない場所では、あきらめれば成功です。1 回に 5〜30 秒かかります。',
  b_time: '時間', b_goal: 'ゴールとのずれ', b_position: '自己位置のずれ', o_gave_up: 'あきらめた', o_elsewhere: '違う場所で着いたと判断', o_finished: '着けないのに着いたと判断',
  'n_hall': '広間へ', 'n_up-2': '2 階へ（2 cm）', 'n_up-6': '2 階へ（6 cm）', 'n_up-8': '2 階へ（8 cm）', 'n_up-10': '2 階へ（10 cm）', 'n_up-12': '2 階へ（12 cm）', 'n_up-fast': '2 階へ速く', 'n_round-trip': '往復（8 cm）', 'n_people-hall': '人あり: 広間へ', 'n_people-up-6': '人あり: 2 階へ（6 cm）', 'n_people-up-10': '人あり: 2 階へ（10 cm）', 'n_people-round-trip': '人あり: 往復（8 cm）', n_nowhere: '着けない場所へ', n_round: '3 か所の巡回', 'n_people-round': '人あり: 3 か所の巡回', 'n_pushed-round': '押し倒される巡回', 'n_field-8': '野原を越える（8°）', 'n_field-14': '野原を越える（14°）', 'n_field-20': '野原を越える（20°）', 'n_field-fast': '野原を速く', 'n_pushed-field': '野原: 押し倒される往復',
  arm: '背中に腕を付ける', tables: '物を机の上に置く', fetches: 'クリックした物を取って来る',
  'fetch-hint': '床や机にある物か、その近くをクリックします。そこまで歩き、手の深度カメラで物を見つけて大きさを測り、拾って、クリックしたときにいた場所へ持ち帰って置きます。教えるのはクリックした場所だけで、何があるかも、それが床の上か机の上かも教えません。オレンジの点は、カメラに見えているものです。',
  f_none: '取って来る物を待っています。', f_going: 'その場所へ向かっています。', f_searching: 'その場で見回して探しています。', f_rounding: '机の、手が届く側へ回り込んでいます。', f_approaching: '見つけた物に近づいています。', f_measuring: '上から見て、大きさを測っています。',
  f_reaching: '手を物の上に伸ばしています。',
  f_drawing: '接している箱などから引き離しています。', f_lowering: '手を下ろしています。', f_closing: '指を閉じています。', f_lifting: '持ち上げています。', f_returning: '持ち帰っています。',
  f_placing: '置く場所に手を伸ばしています。', f_setting: '床に下ろしています。', f_releasing: '指を開いています。', f_leaving: '手を引いています。', f_down: '転びました。起き上がって続けます。',
  g_brought: '持ち帰りました（{t} 秒、置いた場所のずれ {d} cm）。', g_not_found: 'そこには、つかめる物が見つかりませんでした。', g_too_wide: '幅 {w} cm の物は、つかめません（手は 8 cm まで開きます）。', g_no_way: '道が見つからず、あきらめました。', g_lost: '何度かつかみそこね、あきらめました。', g_fell: '何度も転び、あきらめました。', f_size: '測った大きさ: {w} × {l} × {h} cm',
  'in-turn': 'クリックした順に回る', n_down: '転びました。起き上がって続けます。', n_round_over: '巡回が終わりました: {n} か所のうち {k} か所に着きました。',
  s_next: '向かっています', s_later: 'これから', s_arrived: '着きました（ずれ {d} cm）', s_no_way: '道が見つからず、飛ばしました', s_stuck: '近づけず、飛ばしました', s_failed: 'あきらめて、飛ばしました', s_fell: '何度も転んだので、飛ばしました', s_falls: '転倒 {n}',
  'h-bench': '評価', 'bench-runs': '課題ごとの回数', bench_start: '評価を始める', bench_stop: '評価をやめる', 'bench-save': '結果を保存 (JSON)',
  'bench-hint': '24 の課題です。指示どおりに動く、だんだん難しくなるコースを歩く、横から押される（転ぶまで強くなる）、投げ倒されて起き上がる、の 4 種類です。自作の歩行を接続していると、同じ課題を自作と RNE の両方が行います。出発位置は毎回少し変わります。コースは時間内に転ばずゴールすれば成功、押しは 15 N·s まで耐えれば成功、起き上がりは 3 回とも自力で立てば成功です。自作は 1 回に数秒かかります。',
  b_running: '{i}/{n}: {task}（{who}）', b_own: '自作', b_rne: 'RNE', b_done: '評価が終わりました', b_stopped: '途中でやめました', b_all: '全体: 成功', b_error: '指示とのずれ', b_cost: '移動の仕事量', b_push: '耐えた押し', b_bad: '成功しなかったもの: ',
  k_commands: '指示どおりに動く', k_fast: '平地を速く', k_slippery: '滑る床', 'k_push-standing': '立って押される', 'k_push-walking': '歩いて押される', k_get_up: '起き上がる', b_get_up: '起き上がる時間',
  o_fallen: '転倒', o_left: 'コースの外', o_timeout: '時間切れ', o_done: '指示とのずれが大きい', o_error: 'プログラムの失敗',
  'h-sim': 'シミュレーション', rate: '再生速度', follow: 'ロボットを追う', forces: '地面からの力を表示',
  note: '物理と歩行は、RNE の Rust クレート rne_locomotion を WebAssembly にしたものです。ロボットは 12 個の関節モーターだけで、トルクの上限内で動き、足は摩擦だけで踏ん張ります。内蔵の歩行が頼るのは、ノイズのある関節・IMU・足裏・LiDAR の値だけです。同じ設定なら同じ結果になります。',
  't-time': 'シミュレーション時間', 't-speed': '速さ', 't-lean': '傾き', 't-height': '胴体の高さ', 't-torque': '最も重いモーターの負荷', 't-left': 'ゴールまで', 't-falls': '転倒',
  'h-nav': '自律移動', 'nav-hint': '床か地図をクリックすると、そこへ歩きます。続けてクリックした場所へは順に回ります。道が見つからない場所は飛ばし、転んだら起き上がり、地図の上で自分の位置を探し直して続けます。LiDAR と脚と IMU だけで地図を作りながら道を見つけ、11 cm までの段は越え、それより高いものは避けます。階段が 12 cm なら、スロープを探します。壁のない「野原」では、地面の起伏を地図と照らし合わせて自分の位置を知り、23° より急な斜面を避けて、ゆるい所を探します。歩いている人は LiDAR の点の動きで見分け、よけるか、通り過ぎるのを待ちます。',
  'l-floor': '地面（明るいほど高い）', 'l-high': '高すぎて登れない', 'l-way': '進む道', points: 'LiDAR の点を表示', 't-off': '自己位置のずれ',
  n_idle: '行き先を待っています。', n_walking: '行き先へ歩いています。', n_arrived: '着きました。', n_no_way: 'そこへ行ける道が見つかりません。', n_stuck: '近づけないので、あきらめました。',
  walk_house: '2 階の奥の部屋へ', walk_field: '土手と溝の向こうへ', c_flat: '平地', c_rough: 'でこぼこ', c_slope: '坂', c_blocks: '段差', c_stairs: '階段', c_house: '家（自律移動）', c_field: '野原（自律移動）',
  v_rough: 'でこぼこの大きさ', v_slope: '坂の角度', v_blocks: '段の高さ', v_stairs: '1 段の高さ', v_house: '階段 1 段の高さ', v_field: 'ゆるい所の角度',
  s_loading: '読み込み中…', s_standing: '立っています', s_walking: '歩いています', s_course: 'ゴールへ歩いています', s_fallen: '転びました', s_getting_up: '起き上がっています', s_left: 'コースの外に出ました', s_paused: '一時停止中',
  r_placed: '自力で起き上がれなかったので、立った姿勢で置き直しました。',
  r_finished: 'ゴールしました: {t} 秒', r_fallen: '転びました（ゴールまで {d} m）', r_left: 'コースの外に出ました。「最初から」で戻ります。',
  pause: '一時停止', resume: '再開', FL: '左前', FR: '右前', RL: '左後', RR: '右後',
};
const EN = {
  x_rough: 'Shape of the bumps', x_house: 'Arrangement of the boxes', x_field: 'Shape of the field', walk_house: 'To the far room upstairs', walk_field: 'Beyond the bank and the gully',
  n_idle: 'It waits for a place to go.', n_walking: 'On its way.', n_arrived: 'It is there.', n_no_way: 'It finds no way there.', n_stuck: 'It got no nearer and gave up.',
  c_flat: 'Flat', c_rough: 'Bumps', c_slope: 'Slope', c_blocks: 'Steps', c_stairs: 'Stairs', c_house: 'House (finds its way)', c_field: 'Field (finds its way)',
  v_rough: 'Size of the bumps', v_slope: 'Angle', v_blocks: 'Height of a step', v_stairs: 'Height of a stair', v_house: 'Height of a stair', v_field: 'Angle of the gentle ways',
  s_loading: 'Loading…', s_standing: 'Standing', s_walking: 'Walking', s_course: 'Walking to the finish', s_fallen: 'Fallen', s_getting_up: 'Getting up', s_left: 'Off the course', s_paused: 'Paused',
  'stand-up': 'Set it on its feet',
  r_placed: 'It could not get up by itself and was set on its feet.',
  r_finished: 'Finished in {t} s', r_fallen: 'Fell {d} m from the finish', r_left: 'It walked off the course. “Start over” puts it back.',
  own_connect: 'Connect', own_disconnect: 'Disconnect', own_off: 'The built-in gait and navigation have it.', own_house: 'This program navigates, and only the house and the field are to be navigated. Choose one of those courses and connect again.', own_connecting: 'Connecting… the simulation waits.',
  own_gait: '{name} walks it, {hz} times a second. It answers in {ms} ms.', own_navigation: '{name} finds the way, {hz} times a second. It answers in {ms} ms.',
  n_failed: 'It gave up.', b_time: 'Time', b_goal: 'Off the goal', b_position: 'Off its position', o_gave_up: 'gave up', o_elsewhere: 'arrived elsewhere', o_finished: 'arrived where nobody can',
  'n_hall': 'To the hall', 'n_up-2': 'Upstairs (2 cm)', 'n_up-6': 'Upstairs (6 cm)', 'n_up-8': 'Upstairs (8 cm)', 'n_up-10': 'Upstairs (10 cm)', 'n_up-12': 'Upstairs (12 cm)', 'n_up-fast': 'Upstairs, fast', 'n_round-trip': 'There and back (8 cm)', 'n_people-hall': 'People: to the hall', 'n_people-up-6': 'People: upstairs (6 cm)', 'n_people-up-10': 'People: upstairs (10 cm)', 'n_people-round-trip': 'People: there and back (8 cm)', o_bumped: 'walked into someone', n_nowhere: 'Out of reach', n_round: 'Round of three places', 'n_people-round': 'People: round of three places', 'n_pushed-round': 'Round, pushed over', 'n_field-8': 'Across the field (8°)', 'n_field-14': 'Across the field (14°)', 'n_field-20': 'Across the field (20°)', 'n_field-fast': 'Across the field, fast', 'n_pushed-field': 'Field: there and back, pushed over',
  f_none: 'It waits for something to fetch.', f_going: 'On its way there.', f_searching: 'Turning round to look for it.', f_rounding: 'Going round the table to where its arm reaches.', f_approaching: 'Walking up to what it sees.', f_measuring: 'Looking from above to measure it.',
  f_reaching: 'Reaching over it.', f_drawing: 'Drawing it away from what it lies against.', f_lowering: 'Lowering the hand.', f_closing: 'Closing the fingers.', f_lifting: 'Lifting it.', f_returning: 'Bringing it back.',
  f_placing: 'Reaching to where it goes.', f_setting: 'Setting it down.', f_releasing: 'Opening the fingers.', f_leaving: 'Taking the hand away.', f_down: 'It fell, gets up and goes on.',
  g_brought: 'Brought it in {t} s, {d} cm from where it was to go.', g_not_found: 'It found nothing there that it could take.', g_too_wide: 'It is {w} cm wide: too wide for the hand, which opens 8 cm.', g_no_way: 'It found no way and gave up.', g_lost: 'It missed the thing too often and gave up.', g_fell: 'It fell too often and gave up.', f_size: 'It measured {w} × {l} × {h} cm',
  n_down: 'It fell, gets up and goes on.', n_round_over: 'The round is over: it got to {k} of {n} places.',
  s_next: 'on its way', s_later: 'later', s_arrived: 'was there ({d} cm off)', s_no_way: 'left out: no way there', s_stuck: 'left out: it got no nearer', s_failed: 'left out: it gave up', s_fell: 'left out: it fell too often', s_falls: 'falls: {n}',
  'p_can': 'Fetch the can', 'p_carton': 'Fetch the carton', 'p_block': 'Fetch the block', 'p_jar': 'Fetch the jar', 'p_can-12': 'Can, 12 cm stairs', 'p_block-12': 'Block, 12 cm stairs', 'p_people-carton': 'Carton, among people', 'p_people-jar': 'Jar, among people', 'p_pushed-can': 'Can, pushed over', 'p_nothing': 'Nothing there',
  'p_table-can': 'Can on a table', 'p_table-carton': 'Carton on a table', 'p_table-block-12': 'Block on a table, 12 cm stairs', 'p_table-jar': 'Jar on a table', 'p_people-table-block': 'Block on a table, among people', 'p_pushed-table-jar': 'Jar on a table, pushed over', 'p_table-tidy': 'From the tables', 'p_people-table-tidy': 'From the tables, among people',
  o_dropped: 'not standing, or not let go of', f_yours: 'Your program fetches it.', f_not_yours: 'Your program does not take the task "fetch". Clicks send it there.', g_gave_up: 'It gave up. {r}',
  tidy_where: 'Click where they are to stand', t_no_room: 'There is not enough level floor there for the row and to stand before it. Click somewhere else.', t_going: 'Tidying up: {k} of {n} things stand in the row.', t_over: 'Tidied up: {k} of {n} things stand in the row ({t} s).',
  j_now: 'on it', j_later: 'later', j_again: 'to be tried again', j_brought: 'in the row ({d} cm off)', j_not_found: 'not found', j_too_wide: 'too wide', j_no_way: 'no way there or back', j_lost: 'missed too often', j_fell: 'fell too often', j_gave_up: 'gave up',
  p_tidy: 'Tidy it all up', 'p_tidy-12': '12 cm stairs', 'p_people-tidy': 'Among people', 'p_pushed-tidy': 'Pushed over twice', o_some_missing: 'some not in the row', b_things: 'Things in the row',
  bench_start: 'Run the evaluation', bench_stop: 'Stop the evaluation', b_running: '{i} of {n}: {task} ({who})', b_own: 'yours', b_rne: 'RNE', b_done: 'The evaluation is done', b_stopped: 'Stopped before the end',
  b_all: 'All: successes', b_error: 'Off the command', b_cost: 'Cost of transport', b_push: 'Push withstood', b_bad: 'Not successful: ',
  k_commands: 'Follow commands', k_fast: 'Fast', k_slippery: 'Slippery', 'k_push-standing': 'Pushed, standing', 'k_push-walking': 'Pushed, walking', k_get_up: 'Get up', b_get_up: 'Time to get up',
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
let walls = null;
/** What is known of a course: nothing before the simulation is loaded. */
const courseOf = (name) => (about ? about.courses.find((c) => c.name === name) : null) || {};
/** The course as a mesh, coloured by height, with the start and finish painted on. */
function buildGround({ course, heights, columns }) {
  for (const mesh of [ground, walls]) {
    if (!mesh) continue;
    scene.remove(mesh);
    mesh.geometry.dispose();
    mesh.material.dispose();
  }
  walls = null;
  // Walls are drawn apart, to be seen through. On the field the only things so high are trees.
  const wallFrom = about.wall_m / 2;
  const field = course === 'field';
  const finish = !courseOf(course).goal_m;
  const rows = heights.length / columns;
  const [w, d] = about.size_m;
  const [positions, uvs, colors] = [3, 2, 3].map((n) => new Float32Array(heights.length * n));
  const low = new Color(field ? 0x5d7350 : 0x9aa7ad);
  const high = new Color(field ? 0xc3c88a : 0xd9b9a0);
  const isHedge = (x, y) => field && Math.min(w / 2 - Math.abs(x), d / 2 - Math.abs(y)) < 0.33;
  let [bottom, top] = [0, 0.06];
  for (const height of heights) if (height < wallFrom) [bottom, top] = [Math.min(bottom, height), Math.max(top, height)];
  const color = new Color();
  for (let i = 0; i < heights.length; i += 1) {
    const x = ((i % columns) / (columns - 1) - 0.5) * w;
    const y = (0.5 - Math.floor(i / columns) / (rows - 1)) * d;
    positions.set([x, y, heights[i]], i * 3);
    uvs.set([x, y], i * 2);
    color.copy(low).lerp(high, (heights[i] - bottom) / (top - bottom));
    // Risers darker, so that an edge shows from any side.
    const steep = Math.abs((heights[i + 1] ?? 0) - heights[i]) > (field ? 0.03 : 0.018) && (i + 1) % columns ? 0.45 : 1;
    color.multiplyScalar(steep);
    if (Math.abs(x - about.start_x_m + 0.6) < 0.05) color.set(0x5aa9f0);
    if (isHedge(x, y)) color.set(0x38593a);
    if (heights[i] >= wallFrom) color.set(field ? 0x7a5a40 : 0x9fb4c4);
    else if (finish && Math.abs(x - about.finish_x_m) < 0.09) color.set((Math.floor(y / 0.2) + (x > about.finish_x_m ? 1 : 0)) % 2 ? 0x14181c : 0xffffff);
    color.toArray(colors, i * 3);
  }
  const index = new Uint32Array((rows - 1) * (columns - 1) * 6);
  const tallCells = [];
  let k = 0;
  for (let r = 0; r + 1 < rows; r += 1) {
    for (let c = 0; c + 1 < columns; c += 1) {
      const a = r * columns + c;
      const e = a + columns;
      // The diagonal of the physics' triangles.
      const cell = [a, e + 1, a + 1, a, e, e + 1];
      if (Math.max(heights[a], heights[a + 1], heights[e], heights[e + 1]) >= wallFrom && !field) tallCells.push(...cell);
      else { index.set(cell, k); k += 6; }
    }
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(positions, 3));
  geometry.setAttribute('uv', new BufferAttribute(uvs, 2));
  geometry.setAttribute('color', new BufferAttribute(colors, 3));
  if (tallCells.length) {
    const tall = geometry.clone();
    tall.setIndex(tallCells);
    walls = new Mesh(tall, new MeshStandardMaterial({ vertexColors: true, roughness: 0.95, flatShading: true, transparent: true, opacity: 0.3, depthWrite: false }));
    scene.add(walls);
    // What they stand on.
    const base = new Mesh(new PlaneGeometry(w, d), new MeshStandardMaterial({ color: 0x4a555f, roughness: 1 }));
    base.position.z = -0.01;
    walls.add(base);
  }
  geometry.setIndex(new BufferAttribute(index.slice(0, k), 1));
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

function solid(geometry, color, at = [0, 0, 0], turn = [0, 0, 0]) {
  const mesh = new Mesh(geometry, new MeshStandardMaterial({ color, roughness: 0.6 }));
  mesh.position.set(...at);
  mesh.rotation.set(...turn);
  mesh.castShadow = mesh.receiveShadow = true;
  return mesh;
}
// The arm's links, after the others in the poses, with the shapes of its URDF and the camera on the hand.
const [DARK, LIGHT, UP, ACROSS, ALONG] = [0x2a2d31, 0xb9bdc6, [HALF / 2, 0, 0], [0, 0, 0], [0, 0, HALF / 2]];
const drum = (radius, length, color, at, turn) => solid(new CylinderGeometry(radius, radius, length, 24), color, at, turn);
const block = (size, color, at) => solid(new BoxGeometry(...size), color, at);
const arm = [
  [drum(0.045, 0.08, DARK, [0, 0, 0.04], UP)],
  [drum(0.04, 0.06, LIGHT, [0, 0, 0.03], UP)],
  [block([0.28, 0.05, 0.05], LIGHT, [0.14, 0, 0]), drum(0.035, 0.07, DARK, [0, 0, 0], ACROSS)],
  [block([0.28, 0.04, 0.04], LIGHT, [0.14, 0, 0]), drum(0.03, 0.06, DARK, [0, 0, 0], ACROSS)],
  [drum(0.025, 0.06, DARK, [0.03, 0, 0], ALONG)],
  [block([0.05, 0.1, 0.05], LIGHT, [0.025, 0, 0]), block([0.03, 0.06, 0.02], DARK, [0.01, 0, 0.045])],
  [block([0.05, 0.012, 0.03], DARK, [0.025, 0.006, 0])],
  [block([0.05, 0.012, 0.03], DARK, [0.025, -0.006, 0])],
].map((parts) => {
  const link = new Group();
  link.add(...parts);
  link.visible = false;
  scene.add(link);
  return link;
});
// The things to fetch.
let things = [];
let thingPoses = [];
function buildThings(kinds) {
  for (const thing of things) {
    scene.remove(thing);
    thing.children.forEach((mesh) => { mesh.geometry.dispose(); mesh.material.dispose(); });
  }
  things = kinds.map(({ color, half_m: half, radius_m: radius, half_height_m: high }) => {
    const thing = new Group();
    thing.add(half ? block(half.map((v) => 2 * v), color, [0, 0, 0]) : drum(radius, 2 * high, color, [0, 0, 0], UP));
    scene.add(thing);
    return thing;
  });
}
const pose = (part, numbers, i) => {
  part.position.fromArray(numbers, i * 7);
  part.quaternion.fromArray(numbers, i * 7 + 3);
};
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

// The people, as the simulation has them, not as the robot sees them.
const SHIRTS = [0x7a3f6b, 0x4f7f7a, 0xa8703a];
const people = SHIRTS.map((shirt) => {
  const solid = (geometry, color, z) => {
    const mesh = new Mesh(geometry, new MeshStandardMaterial({ color, roughness: 0.9 }));
    mesh.rotation.x = Math.PI / 2;
    mesh.position.z = z;
    mesh.castShadow = mesh.receiveShadow = true;
    return mesh;
  };
  const legs = [0, 1].map(() => solid(new CapsuleGeometry(0.07, 0.72, 6, 14), 0x37415a, 0));
  const body = new Group();
  body.add(solid(new CapsuleGeometry(0.17, 0.32, 8, 20), shirt, 1.16), solid(new SphereGeometry(0.11, 20, 14), 0xc99a76, 1.6));
  scene.add(body, ...legs);
  return { body, legs };
});
function drawPeople() {
  people.forEach(({ body, legs }, i) => {
    const person = status.people[i];
    for (const part of [body, ...legs]) part.visible = !!person;
    if (!person) return;
    body.position.fromArray(person.position_m);
    body.rotation.z = person.heading_rad;
    legs.forEach((leg, k) => leg.position.fromArray(person.soles_m[k]).setZ(person.soles_m[k][2] + 0.43));
  });
}

const TRAIL = 3000;
const trailPoints = new BufferAttribute(new Float32Array(TRAIL * 3), 3).setUsage(DynamicDrawUsage);
const trail = new Line(new BufferGeometry().setAttribute('position', trailPoints), new LineBasicMaterial({ color: 0x5aa9f0 }));
trail.frustumCulled = false;
scene.add(trail);
let trailCount = 0;

// What navigation sees and plans, in its map, which lies in the world as `origin` says.
const mapped = scene.add(new Group()) && scene.children.at(-1);
const cloud = new Points(new BufferGeometry(), new PointsMaterial({ color: 0x6cd0f0, size: 2.5, sizeAttenuation: false }));
const way = new Line(new BufferGeometry(), new LineBasicMaterial({ color: 0xf0c05a }));
const flag = new ArrowHelper(new Vector3(0, 0, -1), new Vector3(), 0.5, 0xf0c05a, 0.18, 0.12);
flag.visible = false;
for (const part of [cloud, way]) part.frustumCulled = false;
mapped.add(cloud, way);
// What the hand's camera sees, in the world.
const handCloud = new Points(new BufferGeometry(), new PointsMaterial({ color: 0xf28a3c, size: 2, sizeAttenuation: false }));
handCloud.frustumCulled = false;
scene.add(flag, handCloud);
const laterFlags = [];
let nav = null;
/** Bytes of the navigator's map as a picture, one pixel a cell. */
const mapPicture = document.createElement('canvas');
function readNav(m) {
  if (m.run !== run) return;
  const map = m.map || (nav && nav.map);
  nav = { ...m, map };
  mapped.position.set(m.origin[0], m.origin[1], 0);
  mapped.rotation.z = m.origin[2];
  const geometry = (points) => new BufferGeometry().setAttribute('position', new BufferAttribute(points, 3));
  cloud.geometry.dispose();
  cloud.geometry = geometry(m.points);
  handCloud.geometry.dispose();
  handCloud.geometry = geometry(m.hand);
  const [columns, rows] = about.map.cells;
  const path = new Float32Array((m.path.length / 2) * 3);
  let z = 0;
  for (let i = 0; i < m.path.length / 2; i += 1) {
    const [x, y] = [m.path[2 * i], m.path[2 * i + 1]];
    const byte = map ? map[Math.floor(y / about.map.cell_m + rows / 2) * columns + Math.floor(x / about.map.cell_m + columns / 2)] : 0;
    if (byte > 0 && byte < 255) z = (byte - 100) / 100;
    path.set([x, y, z + 0.05], i * 3);
  }
  way.geometry.dispose();
  way.geometry = geometry(path);
  if (!m.map) return;
  [mapPicture.width, mapPicture.height] = [columns, rows];
  const image = new ImageData(columns, rows);
  m.map.forEach((byte, i) => {
    const light = 90 + Math.min(1, Math.max(0, (byte - 100) / 60)) * 130;
    if (byte) image.data.set(byte === 255 ? [229, 101, 91, 255] : [light * 0.88, light, light * 1.05, 255], i * 4);
  });
  mapPicture.getContext('2d').putImageData(image, 0, 0);
}
/** Pixels of the map's canvas per metre, and the middle of the course in it. */
const mapScale = (w, h) => Math.min(w / about.size_m[0], h / about.size_m[1]);
function drawMap() {
  const [g, w, h] = chart('map');
  if (!nav) return;
  const { cells, cell_m: cell } = about.map;
  const robot = status.nav.pose;
  const s = mapScale(w, h);
  g.save();
  g.translate(w / 2, h / 2);
  g.scale(s, -s);
  g.save();
  g.translate(nav.origin[0], nav.origin[1]);
  g.rotate(nav.origin[2]);
  g.imageSmoothingEnabled = false;
  g.drawImage(mapPicture, -cells[0] * cell / 2, -cells[1] * cell / 2, cells[0] * cell, cells[1] * cell);
  g.strokeStyle = '#f0c05a';
  g.lineWidth = 0.1;
  g.beginPath();
  for (let i = 0; i < nav.path.length; i += 2) g.lineTo(nav.path[i], nav.path[i + 1]);
  g.stroke();
  g.restore();
  const { goal } = status.nav;
  const stops = status.tidy ? status.tidy.jobs.map((job) => (job.outcome === 'brought' ? { at: job.to_m, outcome: 'arrived' } : { at: job.from_m, outcome: job.outcome }))
    : status.round ? status.round.stops : goal ? [{ at: goal }] : [];
  g.font = '0.55px sans-serif';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  stops.forEach(({ at, outcome }, i) => {
    g.fillStyle = !outcome ? '#f0c05a' : outcome === 'arrived' ? '#5fc48a' : '#e5655b';
    g.beginPath(); g.arc(at[0], at[1], status.tidy ? 0.14 : stops.length > 1 ? 0.36 : 0.2, 0, 7); g.fill();
    if (stops.length < 2 || status.tidy) return;
    g.save();
    g.translate(at[0], at[1]);
    g.scale(1, -1);
    g.fillStyle = '#10161a';
    g.fillText(i + 1, 0, 0.03);
    g.restore();
  });
  if (robot) {
    g.translate(robot[0], robot[1]);
    g.rotate(robot[2]);
    g.fillStyle = '#ffffff';
    g.beginPath(); g.moveTo(0.45, 0); g.lineTo(-0.3, 0.27); g.lineTo(-0.3, -0.27); g.fill();
  }
  g.restore();
}
const ray = new Raycaster();
/** Height of the floor drawn at (x, y). */
function floorAt(x, y) {
  ray.set(new Vector3(x, y, 1.5), new Vector3(0, 0, -1));
  const hit = ground && ray.intersectObject(ground)[0];
  return hit ? hit.point.z : 0;
}
/** Whether the next click says where everything goes, and whether there was no room there. */
let tidying = false;
let noRoom = false;
/** Where the things stand, roughly, but for those that are on the floor at `at` already. */
function roughPlaces(at) {
  const places = things.map((_, i) => [...thingPoses.slice(7 * i, 7 * i + 3)]);
  const onTable = floorAt(...at) + 0.2;
  const away = places.filter((one) => one[2] > onTable || Math.hypot(one[0] - at[0], one[1] - at[1]) > 0.7);
  return (away.length ? away : places).flatMap((one) => one.slice(0, 2)).map((v) => Math.round(v * 4) / 4);
}
/** Whether a click fetches: your own program has to take that task. */
const fetches = () => $('fetches').classList.contains('on') && (own.state !== 'on' || !!own.fetches);
const inTurn = () => $('in-turn').classList.contains('on');
/** The place among the round's to go to next, or -1. */
const nextStop = (stops) => stops.findIndex((stop) => !stop.outcome);
function goTo(x, y) {
  noRoom = false;
  if (!status || !status.nav || (bench && bench.running)) return;
  if (status.arm && tidying) {
    tidying = false;
    result = null;
    call('tidy', roughPlaces([x, y]), x, y, number('speed'));
    return;
  }
  if (status.arm && fetches()) {
    result = null;
    call('fetch', x, y, number('speed'));
    return;
  }
  const adds = inTurn();
  // On a round it gets up by itself.
  const onRound = status.round && nextStop(status.round.stops) >= 0;
  if (status.phase === 'fallen' && !(adds && onRound)) call('getUp');
  result = null;
  if (adds) call('addPlace', x, y, number('speed'));
  else call('goRound', [x, y], number('speed'));
}
let pressed = null;
canvas.addEventListener('pointerdown', (e) => { pressed = [e.clientX, e.clientY]; });
canvas.addEventListener('pointerup', (e) => {
  // A click, not a turn of the view.
  if (!pressed || Math.hypot(e.clientX - pressed[0], e.clientY - pressed[1]) > 4 || e.button !== 0 || !ground) return;
  const box = canvas.getBoundingClientRect();
  ray.setFromCamera(new Vector2(((e.clientX - box.left) / box.width) * 2 - 1, 1 - ((e.clientY - box.top) / box.height) * 2), camera);
  const [hit] = ray.intersectObjects([ground, ...things]);
  if (hit) goTo(hit.point.x, hit.point.y);
});
$('map').onclick = (e) => {
  const { width: w, height: h, left, top } = $('map').getBoundingClientRect();
  const s = mapScale(w, h);
  goTo((e.clientX - left - w / 2) / s, (h / 2 - (e.clientY - top)) / s);
};

let followed = null;
/** Draws the robot at the simulation's poses, and moves the camera and the sun's shadow along. */
function drawRobot() {
  links.forEach((link, i) => pose(link, poses, i));
  arm.forEach((link, i) => {
    link.visible = !!status.arm;
    if (status.arm) pose(link, poses, links.length + i);
  });
  things.forEach((thing, i) => pose(thing, thingPoses, i));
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
  drawPeople();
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
  mapped.visible = !!nav;
  cloud.visible = $('points').classList.contains('on');
  handCloud.visible = !!nav && cloud.visible;
  const goal = status.nav && status.nav.goal;
  flag.visible = !!goal && status.nav.state !== 'arrived';
  if (flag.visible && String(goal) !== flag.name) {
    flag.name = String(goal);
    flag.position.set(goal[0], goal[1], floorAt(...goal) + 0.55);
  }
  // The places after the next one, smaller.
  const later = status.round ? status.round.stops.filter((stop) => !stop.outcome).slice(1) : [];
  while (laterFlags.length < later.length) {
    const more = flag.clone();
    more.scale.setScalar(0.6);
    laterFlags.push(more);
    scene.add(more);
  }
  laterFlags.forEach((one, i) => {
    one.visible = i < later.length;
    if (!one.visible || one.name === String(later[i].at)) return;
    one.name = String(later[i].at);
    one.position.set(...later[i].at, floorAt(...later[i].at) + 0.35);
  });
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
  const far = status.nav ? 1.6 : 1;
  camera.position.set(x - (narrow ? 1.6 : 1.3) * far, y - (narrow ? 2.7 : 2.2) * far, z + (narrow ? 1.2 : 0.95) * far * far);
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
  if (status.nav) drawMap();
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
  ({ status, poses, things: thingPoses } = m);
  own.ms = m.answerMs;
  if (!before) lookAtRobot();
  if (status.finished_s !== null && !(before && before.finished_s !== null)) result = 'finished';
  if (status.phase === 'left' || (status.phase === 'fallen' && !status.round && !(status.arm && status.arm.fetch && !status.arm.fetch.outcome))) {
    if (!(before && before.phase === status.phase)) result = status.phase;
  } else if (status.phase === 'up' && result === 'fallen') result = null;
  if (before && status.placed > before.placed) result = 'placed';
  if (status.nav && !status.nav.goal) way.geometry.setDrawRange(0, 0);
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
  const to = s.nav && (s.nav.goal || courseOf($('course').value).goal_m);
  const left = to ? Math.hypot(to[0] - s.position_m[0], to[1] - s.position_m[1]) : Math.max(0, about.finish_x_m - s.position_m[0]);
  $('nav').hidden = $('points').hidden = $('off-row').hidden = !s.nav;
  if (s.nav) {
    $('t-off').textContent = s.nav.error_m === null ? '–' : `${fmt(s.nav.error_m * 100, 0)} cm`;
    showRound(s);
    showFetch(s);
  }
  $('t-left').textContent = `${fmt(left, 1)} m`;
  $('bumps-row').hidden = !s.people.length;
  $('t-bumps').textContent = s.person_bumps;
  $('t-falls').textContent = s.falls;
  $('result').textContent = result
    ? t(`r_${result}`).replace('{t}', fmt(s.finished_s ?? 0, 1)).replace('{d}', fmt(left, 1)) : '';
  $('result').className = `job ${result === 'finished' ? 'good' : 'bad'}`;
  $('l-estimate').hidden = own.kind !== 'gait';
  if (own.state === 'on' && Math.abs(s.time_s - own.shown) > 0.5) {
    own.shown = s.time_s;
    showOwn();
  }
  $('stand-up').textContent = t(s.phase === 'fallen' ? 'get-up' : 'stand-up');
  $('stand-up').disabled = $('throw-down').disabled = s.phase === 'left' || !!(bench && bench.running);
  $('walk').classList.toggle('on', s.on_course);
}

/** What it fetches, and how that goes. */
function showFetch({ arm: has, phase, nav, tidy }) {
  $('fetching').hidden = !has;
  $('in-turn').disabled = !!has && fetches();
  $('fetches').disabled = $('tidy').disabled = own.state === 'on' && !own.fetches;
  if (!has || $('tidy').disabled) tidying = false;
  $('tidy').textContent = tidying ? t('tidy_where') : lang === 'ja' ? JA.tidy : english.get($('tidy'));
  $('tidy').classList.toggle('on', tidying);
  $('tidy').setAttribute('aria-pressed', tidying);
  if (!has) return;
  const { fetch } = has;
  $('nav-state').hidden = !!fetch && !fetch.outcome;
  let [line, look] = [t($('fetches').disabled ? 'f_not_yours' : 'f_none'), ''];
  if (fetch) {
    const cm = (v) => fmt((v ?? 0) * 100, 0);
    line = t(fetch.outcome ? `g_${fetch.outcome}` : phase !== 'up' ? 'f_down' : fetch.stage ? `f_${fetch.stage}` : 'f_yours')
      .replace('{t}', fmt(fetch.took_s ?? 0, 0)).replace('{d}', cm(fetch.brought && fetch.brought[1])).replace('{w}', cm(fetch.size && fetch.size.width_m))
      .replace('{r}', (nav && nav.reason) || '');
    look = fetch.outcome === 'brought' ? 'good' : fetch.outcome || phase !== 'up' ? 'bad' : '';
    if (fetch.note && !fetch.outcome && phase === 'up') line += ` ${fetch.note}`;
    if (fetch.size) line += ` ${t('f_size').replace('{w}', cm(fetch.size.width_m)).replace('{l}', cm(fetch.size.length_m)).replace('{h}', cm(fetch.size.height_m))}`;
  }
  if (tidy) {
    const { jobs, took_s: took } = tidy;
    const good = jobs.filter((job) => job.outcome === 'brought').length;
    const fill = (text) => text.replace('{n}', jobs.length).replace('{k}', good).replace('{t}', fmt(took ?? 0, 0));
    if (took === null) line = `${fill(t('t_going'))} ${line}`;
    else [line, look] = [fill(t('t_over')), good === jobs.length ? 'good' : 'bad'];
  }
  if (noRoom) [line, look] = [t('t_no_room'), 'bad'];
  $('fetch-state').textContent = line;
  $('fetch-state').className = `job ${look}`;
}

/** What navigation is doing, and how it went with each place of the round. */
function showRound(s) {
  const stops = s.round ? s.round.stops : [];
  const next = nextStop(stops);
  let line = [t(`n_${s.nav.state}`), s.nav.reason].filter(Boolean).join(' ');
  let look = { arrived: 'good', no_way: 'bad', stuck: 'bad', failed: 'bad' }[s.nav.state] ?? '';
  if (next >= 0 && (s.phase === 'fallen' || s.phase === 'getting_up')) [line, look] = [t('n_down'), 'bad'];
  else if (stops.length > 1 && next < 0) {
    const there = stops.filter((stop) => stop.outcome === 'arrived').length;
    line = t('n_round_over').replace('{n}', stops.length).replace('{k}', there);
    look = there === stops.length ? 'good' : 'bad';
  } else if (stops.length === 1 && stops[0].outcome === 'fell') [line, look] = [t('s_fell'), 'bad'];
  $('nav-state').textContent = line;
  $('nav-state').className = `job ${look}`;
  const rows = s.tidy ? s.tidy.jobs.map((job, i) => {
    const at = i === s.tidy.now && s.tidy.took_s === null;
    const again = !at && job.outcome && !['brought', 'too_wide'].includes(job.outcome) && s.tidy.took_s === null;
    const how = t(`j_${at ? 'now' : again ? 'again' : job.outcome ?? 'later'}`).replace('{d}', fmt((job.brought ? job.brought[1] : 0) * 100, 0));
    return { text: `(${job.from_m.map((v) => fmt(v, 1)).join(', ')}) ${how}`, look: at || !job.outcome ? '' : job.outcome === 'brought' ? 'good' : 'bad' };
  }) : stops.length < 2 ? [] : stops.map((stop, i) => {
    const how = t(`s_${stop.outcome ?? (i === next ? 'next' : 'later')}`).replace('{d}', fmt((stop.off_m ?? 0) * 100, 0));
    const falls = stop.falls ? t('s_falls').replace('{n}', stop.falls) : '';
    return { text: [`(${stop.at.map((v) => fmt(v, 1)).join(', ')}) ${how}`, falls, stop.reason].filter(Boolean).join(' · '), look: !stop.outcome ? '' : stop.outcome === 'arrived' ? 'good' : 'bad' };
  });
  const list = $('stops');
  const key = JSON.stringify(rows);
  if (list.dataset.key === key) return;
  list.dataset.key = key;
  list.replaceChildren(...rows.map(({ text, look: className }) => Object.assign(document.createElement('li'), { textContent: text, className })));
}

const number = (id) => Number($(id).value);
function showValues() {
  const course = $('course').value;
  $('seed-name').textContent = t(`x_${course}`);
  $('walk').textContent = courseOf(course).goal_m ? t(`walk_${course}`) : (lang === 'ja' && JA.walk) || english.get($('walk'));
  $('level-name').textContent = t(`v_${course}`);
  $('level-out').textContent = `${number('level')} ${['slope', 'field'].includes(course) ? '°' : 'cm'}`;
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
  nav = null;
  for (const one of [flag, ...laterFlags]) Object.assign(one, { visible: false, name: '' });
  history10s = [];
  trailCount = 0;
  pushShown.until = 0;
}
function start() {
  const options = { course: $('course').value, level: number('level'), seed: number('seed'), friction: number('friction'), people: $('course').value === 'house' ? number('people') : 0, arm: $('arm').checked, tables: $('arm').checked && $('course').value === 'house' && $('tables').checked };
  send('start', { options, gait: [number('period'), number('lift') / 100, $('looks').checked] });
  run = null;
  clearView();
  keepInUrl(options);
  $('level-row').hidden = options.course === 'flat';
  $('people-row').hidden = options.course !== 'house';
  $('tables-row').hidden = options.course !== 'house' || !options.arm;
  $('seed-row').hidden = !['rough', 'house', 'field'].includes(options.course);
  showValues();
}
function setLevels(level) {
  const [low, usual, high] = courseOf($('course').value).levels;
  Object.assign($('level'), { min: low, max: high, step: 1, value: level ?? usual });
}

$('course').onchange = () => { setLevels(); start(); };
$('level').oninput = $('seed').oninput = showValues;
$('level').onchange = $('seed').onchange = $('people').onchange = $('arm').onchange = $('tables').onchange = start;
$('friction').oninput = () => {
  call('setFriction', number('friction'));
  keepInUrl({ friction: number('friction') });
  showValues();
};
$('restart').onclick = start;
$('walk').onclick = () => {
  if (!status) return;
  if (status.phase === 'left' || (!status.nav && status.position_m[0] > about.finish_x_m)) start();
  else if (status.phase === 'fallen') call('getUp');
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
$('looks').onchange = () => call('setLooks', $('looks').checked);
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
$('stand-up').onclick = () => {
  if (!status) return;
  call(status.phase === 'fallen' ? 'getUp' : 'standUp');
  result = null;
};
$('throw-down').onclick = () => { if (status) call('throwDown', 100 * number('seed') + status.falls); };
$('in-turn').onclick = () => {
  const on = $('in-turn').classList.toggle('on');
  $('in-turn').setAttribute('aria-pressed', on);
};
$('tidy').onclick = () => {
  tidying = !tidying;
  noRoom = false;
  if (status) showFetch(status);
};
$('fetches').onclick = () => {
  const on = $('fetches').classList.toggle('on');
  $('fetches').setAttribute('aria-pressed', on);
};
$('pause').onclick = () => {
  paused = !paused;
  $('pause').textContent = t(paused ? 'resume' : 'pause');
  $('pause').classList.toggle('on', paused);
  sendPause();
};
const sendPause = () => send('pause', { paused, hidden: document.hidden });
document.addEventListener('visibilitychange', sendPause);
$('rate').onchange = () => send('rate', { rate: number('rate') });
for (const id of ['follow', 'forces', 'points']) $(id).onclick = () => $(id).classList.toggle('on');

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

// ---- Your own program: what the worker last said about it ----------------------------------------
let own = { state: 'off', shown: 0 };
function showOwn() {
  const text = t(`own_${own.kind ?? own.state}`);
  $('own').textContent = t(own.state === 'off' ? 'own_connect' : 'own_disconnect');
  $('own-url').disabled = own.state !== 'off' || !!(bench && bench.running);
  $('lift').disabled = $('period').disabled = own.kind === 'gait' || !!(bench && bench.running);
  $('l-high').parentElement.hidden = own.kind === 'navigation';  // only the program knows
  const error = own.error && own.error.startsWith('this program navigates') ? t('own_house') : own.error;
  $('own-state').textContent = error || text.replace('{name}', own.name).replace('{hz}', own.hz)
    .replace('{ms}', own.ms == null ? '…' : fmt(own.ms, 1));
  $('own-state').className = `job ${own.error ? 'bad' : own.state === 'on' ? 'good' : ''}`;
}
$('own').onclick = () => send('own', { url: own.state === 'off' ? $('own-url').value.trim() : null });

// ---- The evaluation (bench.js): { results, running: the worker's last { index, count, item }, end, error } ----
const { summarize, TASKS, NAV_TASKS, FETCH_TASKS, TIDY_TASKS } = globalThis.LeggedSimBench;
let bench = null;
function taskName(name) {
  if (NAV_TASKS.some((x) => x.name === name)) return t(`n_${name}`);
  if ([...FETCH_TASKS, ...TIDY_TASKS].some((x) => x.name === name)) return t(`p_${name}`);
  const { course, level } = TASKS.find((x) => x.name === name);
  return course ? `${t(`c_${course}`)} ${level}${course === 'slope' ? '°' : ' cm'}` : t(`k_${name}`);
}
function showBench() {
  const running = bench && bench.running;
  $('bench').textContent = t(running ? 'bench_stop' : 'bench_start');
  for (const id of ['bench-runs', 'bench-about', 'course', 'level', 'seed', 'people', 'arm', 'tables', 'friction', 'walk', 'stop', 'restart', 'speed', 'push', 'own', 'rate']) $(id).disabled = !!running;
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
  const navigates = results.some((r) => r.goal_error_m !== undefined);
  const value = (v, digits, unit) => (v === null ? '–' : `${fmt(v, digits)}${unit}`);
  const count = (s) => ({ text: `${s.successes}/${s.runs}`, bad: s.successes < s.runs });
  const cell = (n, task) => {
    const s = summarize(results, n, task);
    if (!s.runs) return '–';
    if (navigates) return { text: `${count(s).text} · ${value(s.time_s, 0, ' s')}`, bad: count(s).bad };
    const more = s.get_up_s !== null ? value(s.get_up_s, 1, ' s') : s.withstood_n_s !== null ? value(s.withstood_n_s, 1, ' N·s') : value(s.speed_error_m_s && s.speed_error_m_s * 100, 1, ' cm/s');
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
    ...(navigates ? [
      row(t('b_time'), sums.map((s) => value(s.time_s, 1, ' s'))),
      ...(sums.some((s) => s.things) ? [row(t('b_things'), sums.map((s) => ({ text: `${s.things_stand}/${s.things}`, bad: s.things_stand < s.things })))] : []),
      row(t('b_goal'), sums.map((s) => value(s.goal_error_m, 2, ' m'))),
      row(t('b_position'), sums.map((s) => value(s.position_error_m, 2, ' m'))),
    ] : [
      row(t('b_error'), sums.map((s) => value(s.speed_error_m_s && s.speed_error_m_s * 100, 1, ' cm/s'))),
      row(t('b_cost'), sums.map((s) => value(s.cost, 2, ''))),
      row(t('b_push'), sums.map((s) => value(s.withstood_n_s, 1, ' N·s'))),
      row(t('b_get_up'), sums.map((s) => value(s.get_up_s, 1, ' s'))),
    ]),
  );
  total.firstChild.className = 'total';
  $('bench-table').replaceChildren(head, tasks, total);
  const bad = results.filter((r) => !r.success && r.withstood_n_s === null)
    .map((r) => [r.name, taskName(r.task), t(r.person_bumps ? 'o_bumped' : `o_${r.outcome}`), ...(r.reason ? [r.reason] : [])].join(' · '));
  $('bench-bad').textContent = bad.length ? t('b_bad') + bad.join(' / ') : '';
}
$('bench').onclick = () => {
  if (bench && bench.running) {
    bench.running = null;
    bench.end = 'b_stopped';
    start();
  } else {
    bench = { results: [], running: { item: null }, about: $('bench-about').value };
    if (paused) $('pause').click();
    run = null;
    clearView();
    send('bench', { seeds: Array.from({ length: number('bench-runs') }, (_, i) => i + 1), about: $('bench-about').value });
  }
  showOwn();
  showBench();
};
$('bench-about').onchange = () => {
  for (const kind of ['gait', 'navigation', 'fetching', 'tidying']) $(`hint-${kind}`).hidden = $('bench-about').value !== kind;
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
  a.download = `${bench.about}.json`;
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
    else if (m.type === 'course') { run = m.run; clearView(); buildGround(m); buildThings(m.things); }
    else if (m.type === 'frame') readFrame(m);
    else if (m.type === 'nav') readNav(m);
    else if (m.type === 'own') {
      own = { ...m, shown: 0 };
      if (own.kind) $('bench-about').value = own.fetches ? 'fetching' : own.kind;
      $('bench-about').onchange();
      showOwn();
    }
    else if (m.type === 'no_room') { noRoom = true; if (status) showFetch(status); }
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
  for (const id of ['seed', 'friction', 'people']) if (params.has(id)) $(id).value = params.get(id);
  $('arm').checked = params.get('arm') === 'true';
  $('tables').checked = params.get('tables') === 'true';
  applyLanguage();
  $('rate').onchange();
  start();
  requestAnimationFrame(frame);
} catch (error) {
  fail(error);
}
