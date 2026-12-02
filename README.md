# vlm_kidnapping_detect

移動ロボットの「誘拐」（自己位置推定が本当の位置とずれたまま気づかない状態）を、VLM（画像を読める大規模言語モデル。ここでは Claude）に見つけさせ、自己位置推定をリセットする ROS 2 パッケージです。

地図・推定位置の候補（パーティクル）・LiDAR の点を 1 枚の画像に重ね、「点が地図の壁と合っているか」を VLM に判定させます。判定は確率にまとめ、しきい値を超えたら自己位置推定をリセットします。

```mermaid
flowchart LR
  sim["ロボット / Gazebo<br/>LiDAR・オドメトリ"] --> mcl["自己位置推定<br/>emcl2 / amcl"]
  mcl --> sp["重畳画像<br/>地図＋パーティクル＋LiDAR"]
  sp --> vlm["VLM（Claude）<br/>正常 / 誘拐状態"]
  vlm --> bel["誘拐の確率<br/>（ベイズ更新）"]
  bel -- "しきい値を超えたら" --> reset["リセット<br/>/initialpose → 全域"]
  reset --> mcl
```

## 試してみる

**→ [docs/setup.md](docs/setup.md)**：Ubuntu 22.04・ROS 2 Humble の PC で、シミュレータの中で誘拐を起こし、検知・リセットするまでの手順です。API の鍵がなくても、シミュレータと誘拐の起こし方までは試せます。

| 文書 | 内容 | 向いている人 |
| --- | --- | --- |
| [docs/setup.md](docs/setup.md) | 環境をそろえて sim で動かすまで。何を固定しているか（再現のため） | 初めての人・再現したい研究者 |
| [docs/launch_guide.md](docs/launch_guide.md) | `make` のコマンド、sim・実機での起動の手順、トラブルシューティング | 動かしたことがある人・実機の人 |
| この README の下の節 | ノード・パラメータ・トピック・確率の計算・リセットの段階 | 中身を知りたい・変えたい人 |

## 研究で使う人へ

- 手法の流れ
  1. `superposition`：地図に、直近 5 回分のパーティクルと最新の LiDAR の点を重ねた画像を 1 秒ごとに作る
  2. `vlm_judge_node`：その画像を一定の間隔（既定 5 秒）で Claude に送り、「正常／誘拐状態」の 2 択で答えさせる。応答を待たずに並列に送り、返った順に使う
  3. `kidnap_recovery_node`：判定を 2 状態（正常／誘拐）のベイズフィルタで確率にまとめる（予測で「その間に誘拐されたかもしれない」分を足し、判定の尤度で更新）。しきい値を超えたら、まず「最後に正常だった位置＋オドメトリの差」に `/initialpose`、それでもだめなら全域リセット
- emcl2・amcl 自体には手を入れず、トピックとサービスだけでつないでいます（どちらでも動きます）
- 再現に固定しているもの（パッケージの版・モデル・プロンプト・パラメータ）と記録の残り方、作者の数値と比べるにはまだ足りないものは [docs/setup.md の 10「研究で使う人へ」](docs/setup.md#10-研究で使う人へ) にまとめています
- VLM の応答は同じ入力でも毎回同じとは限りません。API の料金がかかります

## ノード一覧

| 実行ファイル名 | ノード名（`ros2 run` / launch） | 役割 |
| --- | --- | --- |
| `superposition` | `superposition` / `superposition_node` | 地図・パーティクル・LiDARを重畳した画像を配信し、保存サービスを提供 |
| `camera_server` | `camera_publisher` / `camera_server_node` | USBカメラの画像を `/camera/color/image_raw` へ配信 |
| `vlm_judge_node` | `vlm_judge_node` | 重畳画像を一定の間隔で Claude に送り、「正常／誘拐状態」を `/vlm_judgment` へ配信。起動したときは停止中で、RViz の検知パネルの「開始」（`enabled`）で送り始める |
| `kidnap_recovery_node` | `kidnap_recovery_node` | 判定から誘拐の確率を更新し、しきい値を超えたら `/initialpose`・`/global_localization` でリセット。確率のグラフを `/kidnap_belief_plot`（Image）に出す。`~/reset_belief` で確率を初期値に戻す |
| `emcl2_log_relay` | `emcl2_log_relay` | emcl2 のログファイルから WARN 以上の行だけをターミナルに出し直す（bringup で `emcl2_quiet:=true` のとき） |
| `sim_motor_keeper` | `sim_motor_keeper` | sim で 1 分ごとに `/motor_power`（`data: true`）を呼び、モーターを入れておく（bringup の sim のとき） |
| `sim_teleporter` | `sim_teleporter` | sim で、RViz の「Teleport」ツール（`rviz_plugins/`）が出す `/teleport_pose` の位置に、Gazebo のロボットを運ぶ（bringup の sim のとき） |

## 重畳画像だけを使う（superposition・camera_server）

検知・リセットまで動かすときは [docs/setup.md](docs/setup.md) を見てください。この節は、重畳画像を作るノードだけを単独で使うときの説明です。

```bash
colcon build --packages-select vlm_kidnapping_detect
source install/setup.bash

# superposition と camera_server を同時に起動
ros2 launch vlm_kidnapping_detect image_collection.launch.py

```

launch 時の superposition のパラメータは `config/superposition.yaml` で設定します。
YAML を編集したら `colcon build` で install 先へ反映してください（`--symlink-install` でビルドしている場合は不要）。

```yaml
superposition_node:  # launch で付けているノード名と一致させる
  ros__parameters:
    capture_interval_sec: 1.0   # double は 1 ではなく 1.0 と書く
    snapshot_count: 5
    particle_topic: /particle_cloud
    particle_msg_type: ParticleCloud
    ...
```

ノードを個別に起動する場合:

```bash
ros2 run vlm_kidnapping_detect superposition
ros2 run vlm_kidnapping_detect camera_server

```

パラメータを指定して起動する場合:

```bash
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p capture_interval_sec:=2.0 \
  -p snapshot_count:=3

```

### パーティクルトピックの指定（AMCL / EMCL 対応）

**AMCL（デフォルト）を使用する場合:**

```bash
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p particle_topic:='/particle_cloud' \
  -p particle_msg_type:='ParticleCloud'

```

**[emcl2](https://github.com/ryuichiueda/emcl2)（または PoseArray 型のパーティクル）を使用する場合:**

```bash
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p particle_topic:=/particlecloud \
  -p particle_msg_type:=PoseArray

```

### 表示内容のカスタマイズ

各要素の表示/非表示をパラメータで制御できます：

```bash
# パーティクルのみ表示
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p show_particles:=true \
  -p show_laser_scan:=false \
  -p show_best_pose:=false

# パーティクル + センサデータ表示
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p show_particles:=true \
  -p show_laser_scan:=true \
  -p show_best_pose:=false

# パーティクル + 代表位置表示
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p show_particles:=true \
  -p show_laser_scan:=false \
  -p show_best_pose:=true

# 全て表示（デフォルト）
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p show_particles:=true \
  -p show_laser_scan:=true \
  -p show_best_pose:=true

```

### LiDAR点群の色

LiDAR点群はパーティクルと区別するため、世代カラーではなく固定色で描画されます。
デフォルトはマゼンタ `(255, 0, 255)` です（パーティクルの世代カラーが使う色相
青→シアン→緑→黄→赤 に含まれないため）。

`laser_point_color` パラメータに **BGR順** の整数配列を渡すと変更できます:

```bash
# LiDAR点群を黄色にする
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p laser_point_color:="[0, 255, 255]"

```

要素数が3でない、または0〜255の範囲外の値を含む場合は警告を出してデフォルト色に戻ります。

### 半透明で描く（アルファ合成）

`laser_alpha`・`particle_alpha`（0〜1）を 1.0 未満にすると、LiDAR点群とパーティクルを半透明で重ね、下の地図の色が透けて見えます。
たとえば 0.5 では、点群が地図の壁（黒）に重なった部分は暗い紫、通れる空間（白）の上は薄いピンクになり、点群が壁を隠さなくなります。
同じ画素に何度描いても1回分しか混ぜないので、点が重なっても濃くはなりません。1.0（ノードの既定値）は従来どおりの上書きです。

```bash
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p laser_alpha:=0.5 -p particle_alpha:=0.5
```

**EMCL + パーティクル非表示の例:**

```bash
ros2 run vlm_kidnapping_detect superposition \
  --ros-args \
  -p particle_topic:='/particles' \
  -p particle_msg_type:='PoseArray' \
  -p show_particles:=false \
  -p show_laser_scan:=true \
  -p show_best_pose:=true

```

### 画像の保存（カスタムサービス）

サービスを呼び出すことで、現在の重畳画像を保存できます。引数により1枚のみの保存、または指定間隔での連続保存が可能です。

**1枚だけ保存する場合:**

```bash
ros2 service call /save_overlay_image vlm_kidnapping_detect/srv/SaveOverlayImage "{num_images: 1, interval_sec: 0.0}"

```

**指定間隔で連続保存する場合（例: 5秒ごとに合計5枚）:**

```bash
ros2 service call /save_overlay_image vlm_kidnapping_detect/srv/SaveOverlayImage "{num_images: 5, interval_sec: 5.0}"

```

保存先: `/tmp`

#### 保存される2種類の画像
 
1回の保存につき、同じタイムスタンプを持つ以下の2枚のPNG画像が `/tmp` に保存されます。
 
| ファイル名 | 内容 | 元トピック |
| --- | --- | --- |
| `{timestamp}_overlay.png` | マップに自己位置・パーティクル・LiDAR点群を重畳した俯瞰画像 | `/map`, `/particle_cloud`(または`/particles`), `/scan` から生成 |
| `{timestamp}_perspective.png` | 重畳画像と同時刻（スキャンの時刻に最も近い、`camera_sync_tolerance_sec` 以内）のロボット搭載カメラの画像（一人称視点） | `/camera/color/image_raw` |
 
- `{timestamp}` は重畳画像の時刻（描画に使ったスキャンの時刻）を `YYYY_MMDD_HHMMSS_mmm` 形式（例: `2026_0906_135042_123`）にしたもので、組になる2枚には同一の値が使われます。
- 重畳画像は `capture_interval_sec` ごとに更新されるため、それより短い `interval_sec` で連続保存すると同じ組が同じファイル名で保存し直されます。
- 重畳画像と `camera_sync_tolerance_sec` 以内のカメラ画像が無い場合（カメラ未受信・途絶など）は `overlay.png` のみが保存され、`perspective.png` は生成されません。
- 保存ログに、カメラ画像の時刻 − 重畳画像の時刻（例: `時刻差 +0.031秒`）が出ます。
- カメラ画像は重畳画像より遅れて届く（高解像度だと 0.1〜0.3 秒程度）ため、組にするカメラ画像は
  重畳画像の時刻より後の画像が届くまで確定せず、カメラ画像を受信するたびに選び直します。
  重畳画像の生成直後に保存した場合は、その時点で最も近い画像が使われます。

## 誘拐の検知と復帰（vlm_judge_node・kidnap_recovery_node）

emcl2 は改造せず、2 つのノードを足すだけで動きます。superposition（`/vlm_context_image`）と emcl2 が動いている前提です。

### 全体のつながり（トピック・サービス）

```mermaid
flowchart TB
  subgraph robot["ロボット / シミュレータ"]
    scan["/scan"]
    odom["/odom（TF odom→base_footprint）"]
    map["/map"]
    cam["/camera/color/image_raw"]
    emcl2["emcl2"]
  end
  scan --> emcl2
  odom --> emcl2
  map --> emcl2
  sp["superposition_node<br/>地図＋パーティクル＋LiDAR の重畳"]
  scan --> sp
  map --> sp
  cam --> sp
  emcl2 -- "/particlecloud" --> sp
  sp -- "/vlm_context_image" --> judge
  judge["vlm_judge_node<br/>interval_sec ごとに画像を送る<br/>送った瞬間に TF から位置を控える<br/>map→base_footprint（推定位置）<br/>odom→base_footprint（オドメトリ）"]
  claude["Claude（API に直接 / Worker 経由）"]
  judge -- "HTTPS" --> claude
  claude -- "「判定：正常 / 誘拐状態」" --> judge
  rec["kidnap_recovery_node<br/>誘拐の確率を更新し、<br/>しきい値を超えたらリセットする"]
  judge -- "/vlm_judgment（VlmJudgment：sent → done）" --> rec
  rec -- "/kidnap_belief（KidnapBelief）<br/>holding の間は送らない" --> judge
  rec -- "/initialpose" --> emcl2
  rec -- "/global_localization（std_srvs/Empty）" --> emcl2
```

### 判定は返った順に使う

応答の時間はばらつく（数秒〜100 秒）ので、待たずに返った順に使います。すでに使った判定より前の時刻の画像の判定が後から返ったら、記録だけして使いません。

応答が `timeout_sec`（既定 60 秒）を超えた回は、`max_retries`（既定 2 回）まで送り直し、それでも返らなければ失敗として使いません。答えが読めなかった回も使いません。そのため、確率の予測（q）は「時間あたり」ではなく「使えた判定 1 回あたり」に掛かります。

```mermaid
sequenceDiagram
  participant J as vlm_judge_node
  participant C as Claude
  participant R as kidnap_recovery_node
  J->>C: #0（画像の時刻 0 s）
  J->>C: #1（5 s）
  J->>C: #2（10 s）
  C-->>R: ① #1 が返る → 使う
  J->>C: #3（15 s）
  C-->>R: ② #2 が返る → 使う
  C-->>R: #0 が返る → #2 より古いので使わない
  C-->>R: ③ #3 が返る → 使う
```

（応答は vlm_judge_node が受け取り、`/vlm_judgment` で kidnap_recovery_node に渡す）

### 誘拐の確率（予測 → 更新）

判定 1 回ごとに、まず「その間に誘拐されたかもしれない」分（q）を足し、次に VLM の答えで更新します。
予測があるので、「正常」が長く続いても確率は 0 に張り付きません。

```
誘拐の確率
 1.0 ┤                                   ● 0.84 ← しきい値を超えた → リセット
 0.6 ┤─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─  threshold
     │                           ● 0.41
0.04 ┤ ●──●──●──●──●──●──●──●            ← 「正常」が続くと落ち着く値
 0.0 ┼──┬──┬──┬──┬──┬──┬──┬──┬───┬───┬──
       正常 …                    誘拐  誘拐
                                 状態  状態
  予測：b ← b + (1 − b)·q
  更新：b ← L·b / (L·b + L'·(1 − b))
（数値は config/vlm_detector.yaml の既定値のとき）
```

### リセットの段階

```mermaid
flowchart TD
  over["しきい値を超えた"] --> s0{"今の段階は？"}
  s0 -- "段階 0" --> anchor["戻す先 = 最後に「正常」と答えた画像の推定位置<br/>⊕ そこから今までの odom の差"]
  anchor -- "戻す先がある" --> ip["/initialpose を送る → 段階 1"]
  anchor -- "戻す先がない・odom が引けない" --> gl
  s0 -- "段階 1・2" --> gl["/global_localization を呼ぶ → 段階 2"]
  ip --> hold["hold_sec 待つ"]
  gl --> hold
  hold --> watch["監視を続ける"]
  watch -- "また超えた" --> over
  watch -- "「正常」が stage_reset_sec 続いた" --> back["段階 0 に戻る"]
```

- 体ごと運ばれる誘拐（ぶつかる・持ち上げられるなど）は odom に出ないので、段階 1 では戻せず、段階 2 に頼ることになる
- `hold_sec` の間は画像を送らず、それより前の時刻の画像の判定は使わない（リセット直後の、パーティクルが散らばった画像を誘拐と判定し続けないため）

### まとめて起動する（vlm_detector_bringup.launch.py）

sim か実機の一式と、検知の 2 つのノードを 1 回で起動します。手順を順番に追うときは [docs/launch_guide.md](docs/launch_guide.md) を見てください。

- `robot:=sim`：`sim_collection.launch.py`（Gazebo＋nav2＋superposition）。地図は iscas_museum に固定です（Gazebo の world とロボットを置く位置が、この地図と組みになっているため）
- `robot:=real`：`raspicat_navigation` のナビの launch ＋ superposition（`use_camera:=true` なら camera_server も）。raspicat とは ssh でつなぐ前提で、ドライバと LiDAR は raspicat 側で別に起動しておきます

#### 引数

| 引数 | 既定 | 内容 |
| --- | --- | --- |
| `robot` | `sim` | `sim` か `real` |
| `localizer` | `emcl2` | `emcl2` か `amcl`。検知のノードにも渡り、全域リセットの service が変わる |
| `gui` | `false` | sim のとき Gazebo の画面（gzclient）も開く（Makefile の `make sim` などでは `GUI=true` が既定）。最初の視点は重畳画像と同じく、地図全体を真上から（地図の +y が上） |
| `use_rviz` | `true` | rviz を開く（sim・real とも。設定は `config/rviz/vlm_detector.rviz`＝`nav2.rviz` に誘拐の確率のグラフと「Teleport」ツールを足したもの）。2D Pose Estimate で初期位置、Nav2 Goal でゴール、Navigation 2 パネルの Waypoint モードでチェックポイントを置ける。sim では「Teleport」（ショートカット t、このパッケージの `rviz_plugins/`）で置いた位置に、`sim_teleporter` が Gazebo のロボットを運ぶ（体ごと運ばれる誘拐） |
| `emcl2_quiet` | `true` | emcl2 のとき、emcl2 のログ（ALPHA・RESET・「10 10」など）をターミナルに出さず、`emcl2_log_relay` がログファイルから WARN 以上の行だけを出し直す。`false` なら今までどおり全部出す（下の「emcl2 のログ」） |
| `motor_keeper` | `true` | sim のとき、`sim_motor_keeper` が 1 分ごとに `/motor_power`（`data: true`）を呼ぶ。sim のドライバは cmd_vel が 60 秒来ないとモーターを切るため。実機では起動しない |
| `nav2_launch` | 空 | real だけ。`raspicat_navigation/launch/` の中のファイル名。空なら emcl2 は `real_nav2_emcl2.launch.py`、amcl は `amcl_raspciat_nav2.launch.py`（綴りは実際のファイル名のまま） |
| `map` | 空 | real だけ・**必須**。地図の yaml の絶対パス |
| `params_file` | 空 | real だけ。nav2・emcl2 のパラメータの yaml。空ならナビの launch の既定（`emcl2_nav2.param.yaml`。初期位置・パーティクル数は津田沼向けなので、自分の場所のものを渡す） |
| `video_device` | 空 | real で `use_camera:=true` のとき。カメラのデバイス。空なら `config/camera_server.yaml` の値 |
| `use_vlm` | `true` | false なら検知の 2 つのノード（`vlm_judge_node`・`kidnap_recovery_node`）を起動しない。API に送らずに sim・実機・superposition・rviz だけ動かす（Makefile の `make sim.novlm`・`make real.novlm`、または `VLM=false`） |
| `detect_on_start` | `false` | true なら起動したらすぐ API に送り始める。false なら RViz の検知パネルの「開始」を待つ |
| `dry_run` | `false` | true ならリセットを呼ばない（判定と確率だけ）。しきい値を超えたときの確率の扱い（初期値に戻す・段階を進める）はリセットありと同じで、待つこと（`hold_sec`）だけしない |
| `use_camera` | `false` | カメラ画像も VLM に送るか。real では true のときだけ camera_server を起動する（false ならカメラがつながっていなくてよい） |
| `interval_sec` | `5.0` | 判定の間隔 [s] |
| `model` | `claude-opus-5-5` | モデル名 |
| `api` | `auto` | `auto` / `anthropic`（Claude の API に直接）/ `worker`。下の「API の設定」 |
| `out_dir` | 空 | 検知ノードの記録先。空なら `~/.ros/vlm_detector/<起動した日時>/` |

#### 誘拐の確率のグラフと、止めたときに出るもの

- rviz の「Kidnap belief plot」に、誘拐の確率のグラフが 1 秒ごとに描き直されて出ます（`kidnap_recovery_node` の `/kidnap_belief_plot`。横軸は直近 300 秒、`plot_window_sec` で変える）
  - 点：VLM の判定（オレンジ＝誘拐状態、緑＝正常）。線：判定ごとに更新した誘拐の確率
  - 赤い横線：しきい値
  - 紫の太い縦線と「KIDNAPPED -> RESET (initialpose / global_localization / dry run)」：しきい値を超えて誘拐と判断し、リセットを始めた時刻。その後の薄い紫の帯はリセット後の待ち（hold_sec）
- Ctrl+C で止めると、次が出ます
  - `vlm_judge_node`：この回の API の合計（判定の回数、入力・出力のトークン数、金額の目安 [USD]）。`judge/usage_total.json` にも残す。金額は `config/vlm_detector.yaml` の `prices`（モデルごとの入力・出力・キャッシュの読みの料金 / 100 万トークン）で、送ったときのモデルごとに計算する。キャッシュの書き込みは入力の料金の 1.25 倍（保持 1 時間は 2 倍）で入れる。止めたときに応答を待っている判定があれば、届くまで最大 25 秒待ってから出す（それでも届かなかった分は入らない。launch はこのノードにだけ 30 秒待ってから SIGTERM を送る）
  - `kidnap_recovery_node`：起動からすべての確率のグラフを `recovery/belief.png` に保存し、そのパスを出す

#### emcl2 のログ

`emcl2_quiet:=true`（既定）のとき、emcl2 のログは次のように扱います（emcl2 の中身は変えず、`raspicat_navigation` の `sim_nav2_emcl2.launch.py`・`real_nav2_emcl2.launch.py` の `emcl2_quiet` 引数で切り替えます。その launch の既定は `false`）。

| ログ | 行き先 |
| --- | --- |
| ROS のログ（INFO 以上すべて） | `~/.ros/log/emcl2_node_<pid>_<時刻>.log` と `/rosout`。ターミナルには出さない（`--disable-stdout-logs`） |
| そのうち WARN・ERROR・FATAL の行 | `emcl2_log_relay` がログファイルを読んで、ターミナルに出し直す |
| std::cout の出力（「10 10」など） | `~/.ros/log/<launch の日時>/launch.log` |
| stderr（落ちたときの出力など） | ターミナル |

- ログの置き場所は `ROS_LOG_DIR`、なければ `ROS_HOME/log`、なければ `~/.ros/log` です
- emcl2 の NO PARTICLE・RESAMPLING FAILED は `emcl2_node` というロガーで出ていて、Humble では `/rosout` に流れません。ファイルには残ります
- 実機で `nav2_launch:=` に `emcl2_quiet` を持たない launch を渡すと、emcl2 はそのままターミナルに出し、WARN 以上は `emcl2_log_relay` からも出て重なります。そのときは `emcl2_quiet:=false` にしてください

sim で real だけの引数（`nav2_launch`・`map`・`params_file`・`video_device`）を渡すと、無視したことを表示して起動します。一覧は `ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py --show-args` でも見られます。

#### 書き方の例

```bash
# sim（既定のまま）
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py

# sim で、判定と確率だけ見る（リセットしない）・Gazebo の画面も開く
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py dry_run:=true gui:=true

# sim で amcl
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py localizer:=amcl

# 実機（地図・パラメータ・カメラは自分の環境のものに置き換える）
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py robot:=real \
  map:=/home/<user>/maps/my_map.yaml \
  params_file:=/home/<user>/maps/my_emcl2_nav2.param.yaml

# 実機で、カメラ画像も送る（camera_server も起動する）
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py robot:=real \
  map:=/home/<user>/maps/my_map.yaml use_camera:=true \
  video_device:=/dev/v4l/by-id/usb-XXXX-video-index0

# 実機でナビの launch を変える（中身が amcl なら localizer:=amcl も合わせる）
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py robot:=real \
  nav2_launch:=amcl_raspciat_nav2.launch.py localizer:=amcl map:=/home/<user>/maps/my_map.yaml

# カメラ画像も送り、2 秒おきに判定する
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py use_camera:=true interval_sec:=2.0

# Claude の API に直接送る（Worker の環境変数があっても直接にする）
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py api:=anthropic
```

カメラは、番号（`/dev/video0`）ではなく `/dev/v4l/by-id/` の名前で指定するのがおすすめです。番号は抜き差しで変わりますが、by-id はカメラごとに固定です。

```bash
ls /dev/v4l/by-id/            # ...-video-index0 が映像用
v4l2-ctl --list-devices       # カメラごとのデバイスの一覧
```

いつも同じカメラなら、`config/camera_server.yaml` の `video_device` に書いておけば、毎回渡さずに済みます。

> 起動直後（MCL が収束する前）の画像も判定に送られます。気になるときは `dry_run:=true` で様子を見るか、下の `vlm_detector.launch.py` を、ナビが落ち着いてから別の端末で起動してください。

### API の設定

`vlm_judge_node` は、次のどちらかの環境変数を設定した端末で起動します。値はリポジトリに載せないでください。

```bash
# Claude の API を直接使う（多くの人はこちら）
pip install anthropic
export ANTHROPIC_API_KEY=<your-key>

# Claude Cloudflare Worker 経由で使う
export WORKER_URL=https://<your-worker>
export APP_ACCESS_TOKEN=<token>
```

- `api:=auto`（既定）は、`WORKER_URL`・`APP_ACCESS_TOKEN` があれば Worker、なければ `ANTHROPIC_API_KEY` で直接送ります。`api:=anthropic`・`api:=worker` で決めることもできます
- どちらの環境変数もないと、`vlm_judge_node` は設定の仕方を表示して止まります
- 使った送り先は、起動時の `[準備] 送り先 …` と `judgments.jsonl` の `api` に出ます
- API の料金がかかります。`interval_sec` を短くするほど増えます

### 他の PC で動かすとき

- 依存するパッケージは [vlm_kidnapping_detect.repos](vlm_kidnapping_detect.repos) にコミットで固定して並べてあります。取得とビルドの手順は [docs/setup.md](docs/setup.md)（`vcs import`・`rosdep install`・`colcon build`）
  - `raspicat_navigation`：fork の [wadajun8/raspicat_slam_navigation](https://github.com/wadajun8/raspicat_slam_navigation)（`vlm_kidnapping_detect` ブランチ）。`sim_nav2_emcl2.launch.py`・`sim_nav2.launch.py`・`real_nav2_emcl2.launch.py`・`amcl_raspciat_nav2.launch.py` と `emcl2_quiet` 引数は、本家（CIT-Autonomous-Robot-Lab/raspicat_slam_navigation の `ros2`）にはありません
  - `emcl2`：[CIT-Autonomous-Robot-Lab/emcl2_ros2](https://github.com/CIT-Autonomous-Robot-Lab/emcl2_ros2)（公開版）。作者の実験では手を入れた版（map→odom の計算の変更など）を使っています
  - `raspicat_gazebo`（sim のとき）・`raspicat`・`raspicat_description`・`raspimouse_msgs`：CIT-Autonomous-Robot-Lab の公開版
  - Nav2・amcl・`gazebo_ros` などは apt（rosdep）
- 名前が違うときに変えるところ
  - 実機のナビの launch・地図・パラメータ・カメラ：`nav2_launch:=`・`map:=`・`params_file:=`・`video_device:=`
  - sim の world・URDF・ナビの launch：`data_collection/launch/sim_collection.launch.py` の中で名前を指定しています
- 実機の前提：raspicat とは ssh でつなぎ、ドライバと LiDAR は raspicat 側で起動しておきます。要るトピックと TF は `/scan`、`odom→base_footprint` です。`camera_server` はカメラをつないだ機械で動かします

### 検知のノードだけ起動する（vlm_detector.launch.py）

sim や実機を別に起動してあるときは、検知の 2 つのノードだけを起動できます。

```bash
# API の環境変数（上の「API の設定」）を設定した端末で
ros2 launch vlm_kidnapping_detect vlm_detector.launch.py                 # リセットあり
ros2 launch vlm_kidnapping_detect vlm_detector.launch.py dry_run:=true   # 判定と確率だけ（リセットしない）
ros2 launch vlm_kidnapping_detect vlm_detector.launch.py use_camera:=true interval_sec:=2.0 model:=claude-haiku-5-5
ros2 launch vlm_kidnapping_detect vlm_detector.launch.py detect_on_start:=true  # RViz を使わず、起動したらすぐ送る
ros2 launch vlm_kidnapping_detect vlm_detector.launch.py localizer:=amcl     # amcl のとき（全域リセットは /reinitialize_global_localization）
ros2 launch vlm_kidnapping_detect vlm_detector.launch.py api:=anthropic use_sim_time:=false   # 実機で、API に直接
```

パラメータの既定値は `config/vlm_detector.yaml` にあります。記録は `~/.ros/vlm_detector/<起動した日時>/` の `judge/`（judgments.jsonl・送った画像・応答・止めたときの API の合計と金額の目安 usage_total.json）と `recovery/`（belief.jsonl）に残ります。

### vlm_judge_node

- `interval_sec`（既定 5 秒）ごとに、最新の重畳画像（`use_camera` のときはカメラ画像も）を並列に送る
- 送る瞬間に、画像の時刻の `map→base_footprint`（推定位置）と `odom→base_footprint` を TF から控え、判定と一緒に出す
- `enabled` が false のあいだは送らない（既定 false。起動したときは停止中）
- プロンプトは `prompts/v3_overlay.md`・`prompts/v3_overlay_camera.md`。重ねる回数・間隔・色の並びの所が穴になっていて、`/superposition_node` の `snapshot_count`・`capture_interval_sec` を読んで（`/parameter_events` で変化も追う）送るたびに埋める。既定（5 回分・1 秒ごと）なら v2（`prompts/v2_overlay*.md`）と同じ文。値が変わったら、変わる前の時刻の重畳画像は送らない。`prompt_file` を指定すると、その文をそのまま送る
- `/kidnap_belief` の `holding` が true のあいだ（リセット後に待っているあいだ）は送らない
- 動いている間に変えられるパラメータ：`enabled`・`interval_sec`・`use_camera`・`model`（ほかは起動のときだけ。変えようとすると断る）。変えたことは `judgments.jsonl` に `{"event": "param", ...}` として残す

### kidnap_recovery_node

- 判定は返ってきたらすぐ使い、誘拐の確率 b を更新する。前のリセット（か起動）の後に使った判定を画像の時刻順に並べ、「正常」が続いたときの値から計算し直して、最新の値に従う。すでに使った判定より前の時刻の画像の判定が後から返っても、時刻順の位置に入れて計算し直す（読めなかった回は使わない）
  - 予測：`b ← b + (1 − b)·q`（判定 1 回の間に誘拐される確率 q）
  - 更新：`b ← L·b / (L·b + L'·(1 − b))`（L・L' は `p_kid_given_kid`・`p_kid_given_normal` から）
- 最新の b が `threshold` を超えたら（計算し直す途中で超えていても、最新の値がしきい値以下ならリセットしない）
  - 段階 0 → 1：戻す先の判定（`anchor_mode`）の推定位置に、そこから今までの odom の差を足して `/initialpose` に送る
  - 段階 1・2 → 2：`/global_localization` を呼ぶ
  - その後 `hold_sec` 待ち、それまでの時刻の画像の判定は使わない。「正常」が `stage_reset_sec` 続いたら段階 0 に戻る
- `anchor_mode`：`last_normal`（最後に「正常」と答えた画像、既定）／`last_below_baseline`／`last_below_threshold`
- 動いている間に変えられるパラメータ：`threshold`・`dry_run`。サービス `~/reset_belief`（`std_srvs/Trigger`）で、確率を「正常」が続いたときの値に、段階を 0 に、履歴を空に戻す（グラフに灰色の縦線）

### 検知パネル（RViz、Kidnap detector）

`rviz_plugins/detector_panel.cpp`。各ノードのパラメータを書き換えるだけなので、`ros2 param set` でも同じことができます。

| パネルの項目 | 書き換えるもの |
| --- | --- |
| 開始／停止 | `/vlm_judge_node` の `enabled` |
| API を呼ぶ間隔・モデル・カメラ画像も送る | `/vlm_judge_node` の `interval_sec`・`model`・`use_camera` |
| 重ねる回数・重ねる間隔 | `/superposition_node` の `snapshot_count`・`capture_interval_sec`（変えると履歴を空にし、たまるまで配信しない） |
| しきい値・しきい値を超えたらリセットする | `/kidnap_recovery_node` の `threshold`・`dry_run` |
| 確率を初期値に戻す | `/kidnap_recovery_node/reset_belief` |

パネルの上には、今の状態と `/kidnap_belief`（確率・段階・待っているか）を出します。検知のノードが動いていない（`make sim.novlm` など）ときは、入力欄を使えなくします。

### メッセージ

| topic | 型 | 内容 |
| --- | --- | --- |
| `/vlm_judgment` | `vlm_kidnapping_detect/msg/VlmJudgment` | 判定 1 回分（送ったとき `sent`、返ったとき `done`） |
| `/kidnap_belief` | `vlm_kidnapping_detect/msg/KidnapBelief` | 誘拐の確率・段階・待っているか |

## ログ出力

両ノードとも、同じログを周期的に出し続けるのではなく、**状態が変化したタイミングで1回だけ**ログを出します。
同じエラーが続いても1回しか表示されないため、切断や復帰に気付きやすくなっています。

### superposition

起動時に動作の説明とパラメータを表示します:

```
[INFO] 1.0秒ごと、直近5個の重畳画像を、1.0秒ごとに /vlm_context_image へパブリッシュ
[INFO] 起動 (particle_topic=/particle_cloud, particle_msg_type=ParticleCloud, capture_interval=1.0s, topic_timeout=3.0s, snapshot_count=5, ...)
```

その後は以下のタイミングでログが出ます（`{データ}` は パーティクル / LiDARスキャン / カメラ画像）。

| タイミング | レベル | ログ例 |
| --- | --- | --- |
| 起動時にpublisherがいない | WARN | `カメラ画像のpublisherがいません (/camera/color/image_raw)` |
| publisherを検出 | INFO | `カメラ画像のpublisherを検出 (/camera/color/image_raw)` |
| publisherが消えた | WARN | `カメラ画像のpublisherがいなくなりました (/camera/color/image_raw)` |
| 初回受信 | INFO | `{データ}の受信開始 ({トピック})` |
| `topic_timeout_sec` 以上受信なし | WARN | `{データ}の受信途絶 ({トピック}, 3.0秒以上受信なし)` |
| 途絶から復帰 | INFO | `{データ}の受信再開 ({トピック})` |
| マップ受信（サイズ・解像度・原点が変わった時のみ） | INFO | `マップ受信 (/map, 100x100, resolution=0.050)` |
| マップ／パーティクル待ち | WARN | `マップ未受信のためキャプチャを待機中` |
| `snapshot_count` 枚たまるまで | INFO | `スナップショット収集中 (5枚たまったらパブリッシュ開始)` |
| パブリッシュ開始・再開 | INFO | `重畳画像のパブリッシュ開始 (/vlm_context_image)` |
| 画像生成・配信で例外 | ERROR | `重畳画像の生成・配信に失敗: ...` |
| 推定姿勢が地図外へ出た／戻った | WARN / INFO | `推定姿勢が地図の範囲外です` / `推定姿勢が地図内に戻りました` |
| `/vlm_context_image` の購読者の有無が変化 | INFO | `/vlm_context_image の購読者を検出` |
| 保存サービスの受信 | INFO | `保存要求を受信 (num_images=3, interval_sec=0.5)` |
| 保存時のカメラ画像の有無が変化 | INFO / WARN | `カメラ画像未受信のため、オーバーレイ画像のみ保存します` |
| 終了 | INFO | `終了` |

- publisherの有無は1秒ごとに確認します。
- AMCLはロボット静止中にパーティクルを配信しないため、パーティクルトピックは受信途絶の判定対象外です（切断はpublisherの有無で検知します）。
- 保存サービスでは、保存したファイルパスは1枚ごとに表示されます。

### camera_server

| タイミング | レベル | ログ |
| --- | --- | --- |
| 起動 | INFO | `カメラサーバを起動しました` |
| カメラと接続した（再接続を含む） | INFO | `カメラと接続しました` |
| カメラを開けない／途中で切断された | ERROR | `カメラと接続できません！接続を確認してください。` |

切断中は1秒ごとに再接続を試み、つながると自動で配信を再開します。
再接続を試すたびにOpenCVが出す警告は抑制しています（`OPENCV_LOG_LEVEL=ERROR`）。

## camera_server

USBカメラ（V4L2）の画像を 10Hz で `/camera/color/image_raw`（bgr8）へ配信します。
使用するデバイス番号はパラメータではなく、`camera_server_node.py` の `self.camera_index`（デフォルト `0` = `/dev/video0`）で指定します。
接続されているデバイスは `ls /dev/video*` で確認できます。

## サブスクライブ（superposition）

| トピック | 型 | QoS | 説明 |
| --- | --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | RELIABLE / TRANSIENT_LOCAL | 背景マップ |
| `/particle_cloud` (デフォルト) | `nav2_msgs/msg/ParticleCloud` | BEST_EFFORT / VOLATILE | AMCLパーティクル群 |
| `/particles` (EMCL時) | `geometry_msgs/msg/PoseArray` | BEST_EFFORT / VOLATILE | EMCLパーティクル群 |
| `/scan` | `sensor_msgs/msg/LaserScan` | BEST_EFFORT (sensor_data) | LiDARスキャン |
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | BEST_EFFORT (sensor_data) | カメラ画像（保存時の `perspective.png` に使用） |

※ パーティクルトピック名はパラメータで変更可能

## パブリッシュ

| ノード | トピック | 型 | 説明 |
| --- | --- | --- | --- |
| `superposition` | `/vlm_context_image` | `sensor_msgs/msg/Image` | 重畳画像(bgr8) |
| `camera_server` | `/camera/color/image_raw` | `sensor_msgs/msg/Image` | カメラ画像(bgr8, 10Hz) |

## その他

### パラメータ（superposition）

| パラメータ名 | 型 | デフォルト | 説明 |
| --- | --- | --- | --- |
| `capture_interval_sec` | double | `1.0` | スナップショット取得間隔 [秒] |
| `topic_timeout_sec` | double | `3.0` | この秒数以上受信が無ければ受信途絶とみなす [秒]（0以下で無効） |
| `snapshot_count` | int | `5` | 重ねる世代数（この枚数たまるまでパブリッシュしない） |
| `particle_topic` | string | `/particle_cloud` | パーティクルトピック名 |
| `particle_msg_type` | string | `ParticleCloud` | パーティクルメッセージ型 (`ParticleCloud` または `PoseArray`) |
| `show_particles` | bool | `True` | パーティクルを描画するか |
| `show_laser_scan` | bool | `True` | LiDAR点群を描画するか |
| `show_best_pose` | bool | `True` | 自己位置マーカーを描画するか |
| `particle_radius` | int | `2` | （現在未使用。パーティクルは1画素で描画される） |
| `best_pose_radius` | int | `4` | 自己位置マーカーの基準半径 [px] |
| `laser_point_radius` | int | `1` | LiDAR点群の描画半径 [px] |
| `laser_point_color` | int[] | `[255, 0, 255]` | LiDAR点群の描画色（**BGR順**、各0〜255） |
| `laser_alpha` | double | `1.0` | LiDAR点群の不透明度（0〜1）。1.0 未満で下の地図の色が透ける（`config/superposition.yaml` では 0.5） |
| `particle_alpha` | double | `1.0` | パーティクルの不透明度（0〜1）。同上（`config/superposition.yaml` では 0.5） |

### サービス

| サービス名 | 型 | 説明 |
| --- | --- | --- |
| `/save_overlay_image` | `vlm_kidnapping_detect/srv/SaveOverlayImage` | 重畳画像を `/tmp` に保存（枚数・間隔指定可） |

### 描画仕様

* **Jetグラデーション**: 青(古) → シアン → 緑 → 黄 → 赤(新)で世代を色分け
* **描画順序**: 古い→新しい順で描画し、新しいものが最前面に表示される
* **パーティクル**: 1画素ずつ直接描画。重み(weight)は点の大きさ・色には反映されない
* **LiDAR点群**: 最新の1世代分（現在時刻のもの）のみを小さな円で描画。
  パーティクルと区別するため世代カラーではなく `laser_point_color` の固定色を使う
* **自己位置マーカー**: LiDAR点群より前面に表示。新しいものほど半径が大きく、向きを矢印で表示

### 依存パッケージ

- ROS のパッケージは `package.xml` に書いてあり、`rosdep install` で入ります。ワークスペースにそろえるほかのリポジトリは [vlm_kidnapping_detect.repos](vlm_kidnapping_detect.repos)
- Python：`anthropic`（Claude の API に直接送るときだけ。`pip install anthropic`）。`requests`・`numpy`・`opencv`・`yaml` は ROS と rosdep で入ります
- RViz のツール「Teleport」（`rviz_plugins/`）は C++ で、`rviz_common`・`rviz_default_plugins`・`pluginlib`・Qt5 を使います

## ライセンス

BSD-3-Clause © 2026 Junya Wada

