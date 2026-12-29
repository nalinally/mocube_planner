# mocube_planner

mocube の変形計画と、その実行を受け持つ ROS 2 パッケージです。
初期形状と目標形状から手の列を探し、サーボ指令の列 (計画) にして、確かめながら実行します。

```
初期形状と目標形状 -> 探索器 -> 手の列 -> 検査 -> サーボ指令 -> estimator で再生確認 -> plan_executor
```

| ファイル | 役割 |
|---|---|
| `model.py` | 状態 (ID -> 格子座標)、手の検査 (1 台・塊)、シナリオの読み込み |
| `stability.py` | 重さと床の検査 (接地の範囲、手の途中も含めた重心) |
| `backends/pathfinder.py` | 探索器。Pathfinder を外部プロセスとして呼ぶ |
| `backends/search.py` | 探索器。重さと床の条件つきで、塊の手も探す (`plan --stable`) |
| `commands.py` | 手 -> サーボ指令、`mocube_estimator` の積算での再生確認 |
| `executor.py` / `plan_executor.py` | 計画を 1 手ずつ頼む (中身 / action クライアントのノード) |
| `render_plan.py` | 計画を GIF にする |
| `draw_plan.py` | 絵を描くと、似た形への計画を作って実行する (画面とコマンド) |
| `shape_fit.py` / `planar.py` | 絵を形に当てはめる / x-z 平面の手で行ける形を幅優先探索ですべて調べ、最短の手の列を計画にする。ID1 も動かす |

探索器は `find_moves(initial, goal)` を持つクラスで、`{ID: 座標}` と目標の座標の集合から
手の列 `[(ID, 移動量), ...]` を返します。別の探索器は `backends/` に足します。

## 計画を作る

Pathfinder は WS の `external/modular-robotics` にあり、`external/build_pathfinder.sh` でビルドします。
WS 直下で実行するか、`--pathfinder` または環境変数 `MOCUBE_PATHFINDER` で実行ファイルを指定します。

```bash
S=src/mocube_planner/scenarios
ros2 run mocube_planner plan $S/l_wall_to_floor_initial.json $S/l_wall_to_floor_final.json -o plan.json
ros2 run mocube_planner render_plan plan.json -o plan.gif
```

各手が mocube の動きとして実行できるか、目標形状に着くかを検査し、積算で再生して確かめます
(誤差が 1 mm を超えると異常終了)。

シナリオの JSON は `static` のモジュールが ID1 で、その座標が原点です。残りは並び順に ID2, ID3, ... になります
(実機の ID と同じく 1 から振ります)。

### 倒れず、接地の範囲から出ない計画にする (`--stable`)

`--stable` をつけると、次の条件を満たす手の列にします。

1. 床は z = 0 で、床より下には入らない。床に接しているモジュールは、全時刻で同じ 3×3 マス (`--area-size`) に収まる。
   範囲は初期と目標の接地を含むものから選びます (`--area X0 Y0` で指定もできます)
2. 全体の重心 (各モジュールの中心に同じ重さ) を床に落とした点が、床に接しているモジュールの底面を
   すべて囲む凸多角形の中 (縁を含む) にある。手の途中も 20 等分して確かめます。
   床の上を滑るモジュールは途中も支えになり、上下に動くモジュールは途中では支えになりません

探すときは Pathfinder の代わりに `backends/search.py` を使います。1 台の手と、`--max-group` 台 (既定 2) までの
塊の手を A* で探し、見つけた手は 1 手ずつ積算で再生して、指令どおりに動かない手があれば除いて探し直します。
`--sequence` と一緒に使うと、渡した手の列をこの条件でも検査します。計画には接地の範囲が `ground_area` として入ります。

```bash
S=src/mocube_planner/scenarios
ros2 run mocube_planner plan $S/bench_to_tower_initial.json $S/bench_to_tower_final.json --stable -o plan.json
```

`l_wall_to_floor` の今の計画 (Pathfinder の 10 手) は、もともとこの条件を満たしています (`test_l_wall_plan_is_stable`)。
`--stable` で探すと塊の手を使った 6 手になりますが、多くのサーボを同時に回す手が入るので、今の 10 手のままにしています。

### 手の列を自分で書く (塊ごとの手)

Pathfinder は 1 台ずつの手しか探しません。1 台ずつの手では外形を広げられない (高さを伸ばせない) ので、
そういう変形は `--sequence` で手の列を JSON で渡します。探さずに、その手の列を検査・再生して計画にします。

```bash
S=src/mocube_planner/scenarios
ros2 run mocube_planner plan $S/bench_to_tower_initial.json $S/bench_to_tower_final.json \
    --sequence $S/bench_to_tower_moves.json -o plan.json
```

```json
{"moves": [{"modules": [5], "step": [1, 0, 0]}, {"modules": [3, 4], "step": [0, 0, 1]}]}
```

`modules` に 2 台以上書くと **塊ごとの手** で、その組 (ID1 を含まない組) をまとめて 1 マス動かします。
組はつながっていなくてもよく、離れた塊がいくつかあれば、それらを同じ向きに同時に動かす手になります (支えは塊ごとに要ります)。
塊と残りの間の面 (動く向きと平行なもの) のサーボをすべて回し、塊の中の面は回しません。
検査は 1 台の手と同じで、移動の前後とも同じ側に支えがあること、移動先が空いていること、動かしたあとも全体がつながることです。
計画のその手には `modules` (塊の全 ID) が入り、`module`・`from`・`to` は先頭のモジュールのものです。

検査を通っても、残りや塊が、動く向きと平行な面だけでつながっていないと、`mocube_estimator` はその一部も押されて
動くとみなすので、再生の誤差で落ちます (実機でも、押されたときに支えているのが磁石だけになります)。

`bench_to_tower`: 床に 3 台並べ、左の 2 台の上に 1 台ずつ載せたベンチ (高さ 2) から、逆 T 字の塔 (高さ 3) への 4 手。
`--stable` で探したもので、接地はずっと x 0..2 に収まり、途中も倒れません。x-z 平面だけで動きます。

1. 上の 2 台 (ID4, ID5) を右へ 1 マス
2. 右端の縦の 2 台 (ID3, ID5) を上へ 1 マス
3. いちばん上の ID5 を左へ 1 マス (塔の 3 段目)
4. ID3 を床へ戻す

シミュレータ (止まったら格子点に寄せる `snap_range` あり) では 4 手とも成功します (ROS を使わない再生で確認)。
以前の 6 手の版は、初期のベンチが床に 4 台並んでいて 3×3 に収まらないので作り直しました。
計画の ID は実機の ID と同じ 1..5 です。ID1 の位置 (左端の床) には実機の ID1 を置きます
(`state_estimator` は ID1 を原点に置いて固定するため)。

`u_to_t`: 床に 3 台並べ、両端の上に 1 台ずつ載せた U 字 (高さ 2) から、T 字 (高さ 3) への 4 手。
T 字は床の 1 台から縦に 3 台積み、いちばん上の左右に 1 台ずつつけた形で、床に接するのは ID1 だけです。
`--stable` で探した 6 手のうち、同じ向き (上) に動く 2 手ずつを同時に動かす手にまとめたものです。
接地はずっと ID1 の左右 1 マス (x −1..1) に収まり、途中も倒れません。
動かない ID1 が T 字の根元になるので、**ID1 は U 字の床の真ん中** に置きます (`bench_to_tower` と違います)。
ID1 を左端に置くと、条件を満たす手の列はありません。座標は ID1 が原点で、左が x −1、右が x +1 です。

1. 右上の ID5 を左へ 1 マス (ID1 の上)
2. 左端の縦の 2 台 (ID2, ID4) と右端の ID3 を同時に上へ 1 マス (ID2・ID4 の f 面を正、ID1・ID5 の f 面を負に回す)
3. いちばん上の ID4 を右へ 1 マス (T 字の 3 段目の真ん中)
4. ID2 と ID3 を同時に上へ 1 マス (T 字の左右の腕)

シミュレータ (`snap_range` 0.1、`ir_range` 0.1) では 4 手とも成功します (ROS を使わない再生で確認)。
2 手目だけを試す計画は `results/u_to_t_step2_commands.json` (シナリオは `scenarios/u_to_t_step2_*.json`) です。

`dog_to_cat` / `cat_to_dog`: 犬と猫の間の変形 (5 台、行きも帰りも 4 手、`--stable --max-group 3`)。
モチーフは `motifs/` のシルエット (CC0) で、重ねた図と途中の形は `results/dog_to_cat_steps.png` です。
犬は横長 (高さ 2) で、床の胴 3 台・頭・前に出た鼻先。猫は縦長 (高さ 3) で、2×2 の胴の上に頭を載せた、座った姿です。
ID1 (左下) をそろえて重ねると、共通のマスは 5 つのうち 2 つです。猫の尻尾は表せていません。
塊の手を 2 台までにすると、この形と ID1 の位置では解がありません。`cat_to_dog` は `dog_to_cat` を逆にたどる手の列です。

1. 頭と鼻先の ID4, ID5 を左へ 1 マス
2. 右端の縦の 2 台 (ID3, ID5) を上へ 1 マス
3. 上の 3 台 (ID3, ID4, ID5) を左へ 1 マス
4. いちばん上の ID5 を左へ 1 マス (猫の頭)

どちらも `sim_offline` では成功します (実機では未実行)。
`cat_to_dog` の 3 手目 (右端の縦の 2 台を下へ 1 マス) だけを試す計画は `results/cat_to_dog_step3_commands.json`
(シナリオは `scenarios/cat_to_dog_step3_*.json`) です。

`desk_bridge`: 机と机の間の 2 マス (約 226 mm) の隙間に橋を架けて渡る計画 (7 台・29 手、環境は `environments/desk_gap.yaml`)。
初期の形のまま渡ろうとすると、先が奥の机に届く前に重心が机の外に出る幅です。全部の手が水平で、上下には動きません。

1. 1〜6 手: 4 台の列を伸ばし、残り 3 台を重りにして手前の机に重心を残したまま、先を奥の机に載せる (橋)
2. 7〜13 手: 残りの 3 台を橋の横に並べる
3. 14〜20 手: 3 台が橋の横を伝って 1 台ずつ渡る。前の 1 台が奥の机に着いてから次が出るので、
   隙間の上にいるのは橋の 2 台と渡る 1 台まで
4. 21〜29 手: 重心が奥の机に移ったので、橋の 4 台を奥へ引き取り、並べ直す

重心から支えの縁までの距離 (重心の余裕) は、途中も含めて最小 0.50 マス (約 57 mm)、片持ちで張り出すのは 2 台までです。
`plan --environment` は、この余裕の最小を表示します。

台数の下限は、手前の机で立つ全部の形から 1 マスずつの手を探し尽くして調べました (手の決まりは `terrain.py` と同じ。
奥行き 3 マス・高さ 3 段まで)。隙間が 2 マスのとき、5 台以下では渡れません。6 台では渡れますが、必ず余裕が 0 の手が入ります
(0.05 マスの余裕を求めると解なし)。そこで 7 台にしています。隙間が 3 マスだと 6 台では渡れません。

`sim_offline` では、`--ir-range` 0.1 / 0.05 / 0.02 と `--origin-id` 1 / 3 の全部の組み合わせで成功します (実機では未実行)。
**ID の割り振りを変えると 0.1 で失敗することがある** ので、実機でも計画の ID どおりに並べてください。
サーボの進み方が `speed_gain_mm` から 5〜10 % ずれると止まることがあります (`gap_cross` も同じ傾向)。

```bash
P=src/mocube_planner
ros2 run mocube_planner plan $P/scenarios/desk_bridge_initial.json $P/scenarios/desk_bridge_final.json \
    --environment $P/environments/desk_gap.yaml --sequence $P/sequences/desk_bridge_moves.json -o plan.json
```

## 絵から計画を作って実行する (`draw_plan`)

計画では、原点の ID1 も含めてどの台も動きます (4 台の組が 1 台の上を滑る手もあります)。手数は必ず最少です。
座標は推定と同じく ID1 から見たものなので、ID1 が動く手は「ほかの全員が逆に動く手」として書き、
床に対する動きを計画の `moves` に残します。床に対してどちらの組が動くかは `mocube_estimator` の `ground.py` の決まりです。

絵を描くと、いちばん似ている 5 台の形を選び、計画を作って実行します。
まず倒れるかどうかを考えずに 63 通り全部から選びます。それが倒れる形や行けない形なら、
「この形は倒れるので、代わりにこの形にします」と示し、行ける形の中でいちばん似たものに替えます。

```bash
ros2 run mocube_planner draw_plan                                 # 描く画面を開く
ros2 run mocube_planner draw_plan 絵.png --run sim                # 画像から作り、シミュレータで実行
ros2 run mocube_planner draw_plan --initial live                  # 動いている実機かシミュレータの今の形 (/module_states) から始める
ros2 run mocube_planner draw_plan --initial 前の/plan.json        # 前の計画を終えた形から始める
```

- 絵の右が x の正、上が z の正です。線だけでも、塗りつぶしでも、輪郭だけでもかまいません。大きさと位置も問いません
- 絵は、画面にマウスで描くか、画像ファイル (PNG・JPEG など Pillow で読めるもの) で渡します。
  白地に黒でも、黒地に白でもかまいません
- 描くたびに、使う形が青いマスで重なります。右側には、絵に似た形 (使えなければ赤) と使う形が並びます。
  違うときは「次の候補」で選び直せます
- 今の形 (`--initial`) の既定は猫 (`cat_to_dog_initial.json`) です。**実機が別の形なら、必ず指定してください**
- 始めの形で、ID1 はどこにいてもかまいません (床でも上の段でもよい)。いちばん下の段を床とみなします
- 計画は、必ず先に `sim_offline` で通しで確かめ、失敗したら実行しません
- 画面の「実行」は、今の `ROS_DOMAIN_ID` で動いているもの (`real.launch.py` の実機か、`demo.launch.py` のシミュレータ) で
  実行します。画面は実機とシミュレータで同じです。**確認は出ません。実機では、計画の確かめが済むと、すぐにサーボが回ります**
- 画面は閉じるまで開いたままです。実行が終わると今の形を `/module_states` から読み直すので、そのまま次の絵を描けます。
  手で並べ直したときや、位置が揃わなかったときは「現在の形状を再取得」を押します
- 画面の大きさを変えると、描く枠も文字も合わせて伸び縮みします (最大化もできます)
- 実行中に「全サーボFree」か端末の Enter を押すと脱力します。画面を閉じるのは、終わるか止めてからです
- 画像を渡したときの `--run sim` は `demo.launch.py` を `ROS_DOMAIN_ID=77`、`ir_range:=0.02` で起動します。`ir_range` が 0.1 だと、
  赤外線を受けた時刻によって `state_estimator` が塊の一部の位置を直し損ね、手が失敗することがあります
  `--no-launch` をつけると、起動せず、もう動いているもの (`ROS_DOMAIN_ID=77`) で実行します
- 画像を渡したときの `--run real` には `real.launch.py` が動いている必要があります。確認に答えると **すぐにサーボが回ります**
- 絵 (`drawing.png`)・重ねた絵 (`shape.png`、替えたときは元の形の `rejected.png` も)・計画 (`plan.json`) を `~/.ros/mocube/drawings/<日時>/` に残します

手は x-z 平面の中だけで、条件は `--stable` と同じです (接地の幅は既定で 5 マス)。5 台の平面の形 63 通りの内訳は次のとおりです。
猫から始めても犬から始めても同じです。

| 分類 | 通り |
|---|---|
| 行ける (始めの形も含む) | 47 |
| 最終形が倒れる | 14 |
| 立つが行けない (横 1 列と縦 1 列) | 2 |

`--area-size 3` にすると、床に 4 台並ぶ 4 通りには行かず、43 通りになります。
猫と犬から行ける形すべて (始めの形を除く計 92 通り) が、`sim_offline` の `ir_range` 0.1 と 0.02 の両方で成功します (実機では未実行)。

## 動きの定義 (`moves/Mocube.json`)

```
?!
##
```

`?` が動くモジュール、`!` が移動先、`#` が必要な支えです。`permGen` で全方向に展開されます。

- 支えは移動の前後とも同じ側に必要です。角の回り込みはできません
- 移動の向きの前後に接触があってもかまいません。面に垂直な向きはサーボで動かせませんが、拘束もされません

## 実行する

`plan_executor` は計画を 1 手ずつ `mocube_executor` の `move_server` に頼む action クライアントです。
1 手の止め方は [mocube_executor の README](../mocube_executor/README.md) にあります。

```bash
ros2 run mocube_bridge device_manager
ros2 run mocube_estimator state_estimator
ros2 run mocube_executor move_server
ros2 run mocube_planner plan_executor --ros-args -p plan_file:=plan.json
```

開始すると **すぐにサーボが回ります**。

1. `move_server` が見え、全モジュールの位置が決まるまで待ちます
2. 実機の形が計画の初期形状と同じか確かめ、計画の ID を実機の ID に座標で読み替えます
3. 1 手を送り、結果を受け取ってから次の手を送ります
4. 手が失敗したら、全モジュールの位置を出して異常終了します

実行中に `plan_executor` の端末で **Enter を押すと、手をキャンセルし、オンラインの全モジュールの全サーボを
脱力 (FREE) して異常終了します**。Ctrl+C は脱力せず、サーボを止める (0) だけです。

結果が届かないとき (`move_server` が消えた、時間を超えた) は、実行されたか分からないので **送り直しません**。
キャンセルを頼んで今の位置を見て、手の後の形で `move_server` も生きていれば次へ進み、それ以外は異常終了します。

| パラメータ | 既定値 | 内容 |
|---|---|---|
| `plan_file` | | 計画の JSON |
| `position_tolerance_mm` | 10.0 | 形の判定のずれの許容 |
| `start_timeout` | 30.0 | 開始の条件が揃うのを待つ時間 [s] |
| `result_timeout_ratio` / `result_timeout_margin` | 4.0 / 40.0 | 結果を待つ上限 = `duration_s` × ratio + margin [s]。`move_server` の待ち時間より長くします |
| `server_lost_timeout` | 0.5 | `move_server` が見えなくなってから、消えたと判断するまでの時間 [s] |
| `lost_wait` | 1.0 | キャンセルを頼んでから位置を見るまでの時間 [s] |

計画には作ったときの `edge_length_mm` と `speed_gain_mm` が入っていて、`move_server` が自分の設定と照合します。
これらが無い古い計画は読めないので、`plan` で作り直してください。

### 実機なしで試す

`device_manager` の代わりに `mocube_sim` の `module_sim` を使います。
推定とは別に本当の位置を持つシミュレータです ([mocube_sim の README](../mocube_sim/README.md))。

```bash
export ROS_DOMAIN_ID=77   # 実機と混ざらないよう、全ターミナルで同じ値
ros2 run mocube_sim module_sim --ros-args -p layout_file:=plan.json
ros2 run mocube_estimator state_estimator
ros2 run mocube_executor move_server
ros2 run mocube_planner plan_executor --ros-args -p plan_file:=plan.json
```

## 制限

- 1 手で動くのは 1 台だけです。塊ごとの移動は表せません
- 移動先にも同じ軸の座標の支えが必要なので、全体の外形は広がりません。
  `block_to_chair` は外形が広がるので、`plan` は探索せずに「解がありません」と答えます
- `--stable` をつけないときは、重力も接地の範囲も考えません
- `--stable` の重心は、全モジュールが同じ重さで中心に重心があるとしています。磁石やかみ合いで
  支えられるか (モジュールどうしの力) は見ていません。また ID1 が床に対して動かないとしています
- Pathfinder の A* は `Heuristic exhibited non-consistent behavior` で異常終了することがあります。
  これは解がないことの証明ではありません (探し尽くして解がないときは、空の出力で終わります)
- 行き過ぎの判定と戻す量は推定位置 (`speed_gain_mm` の仮の値での積算) を見ています。
  `speed_gain_mm` (2.5705) は「速さ 10 で 3.5 秒 + 速さ 3 で 3 秒で 1 マス」として決めた値で、実際の位置とずれることがあります
- 赤外線が格子点の手前で受かると、その場で止まります。受かる範囲は実機で測っていません
- 2 マス先が空いている手では、行き過ぎた先で接する面のサーボも最初から回します。
  かみ合う相手のいないサーボも回るので、実機で問題がないか確かめる必要があります
