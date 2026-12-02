# 起動の手順書（VLM で誘拐を検知・復帰させる）

sim か実機で、VLM の誘拐の検知と復帰を動かすまでの手順です。まだワークスペースを作っていない（依存するパッケージをそろえていない）ときは、先に [setup.md](setup.md) を見てください。引数の詳しい説明は [README の「まとめて起動する」](../README.md#まとめて起動するvlm_detector_bringuplaunchpy) にあります。

- 使う launch：`vlm_detector_bringup.launch.py`（sim／実機の一式と、検知の 2 つのノードを 1 回で起動する）
- 端末の数：sim は 1 つ、実機は 2 つ（raspicat 側と PC 側）
- 近道：パッケージの直下の `Makefile` を使うと、`source` から起動までを 1 つのコマンドで行えます（下の「Makefile で起動する」）

---

## Makefile で起動する

パッケージの直下（`src/vlm_kidnapping_detect/`）で `make <ターゲット>` を打ちます。中で次の順に行います。
1. ROS の環境とワークスペースの `install/setup.bash` を `source` する
2. API の鍵のファイル（既定 `~/.config/vlm_api.env`）があれば `source` する。なければ、今の端末の環境変数を使う
3. `vlm_detector_bringup.launch.py` を起動する

実行するコマンドは、そのまま端末に表示されます（鍵の値は出ません）。

```bash
cd ~/vlm_ws/src/vlm_kidnapping_detect
make help                    # ターゲットと変数の一覧（今の値も出る）
```

| ターゲット | すること |
| --- | --- |
| `make sim.dry` | sim で判定と確率だけ見る（リセットしない） |
| `make sim` | sim でリセットまで動かす |
| `make real.dry MAP=…` | 実機で判定と確率だけ見る（リセットしない）。`MAP` は必須 |
| `make real MAP=…` | 実機でリセットまで動かす。`MAP` は必須 |
| `make sim.novlm` / `make real.novlm MAP=…` | API に送らない。検知の 2 つのノードを起動せず、sim（実機）・nav2・superposition・rviz だけ動かす（`VLM=false` と同じ。確率のグラフは出ない） |
| `make detector.dry` / `make detector` | 検知の 2 つのノードだけ（sim・実機は別に起動してある前提） |
| `make build` | このパッケージと `raspicat_navigation` をビルドする |
| `make test` | 単体テスト（API には送らない） |
| `make show.args` | bringup の launch の引数の一覧 |

変数で中身を変えられます（`make real.dry MAP=… VIDEO=…` のように後ろに書く）。

| 変数 | 既定 | 内容 |
| --- | --- | --- |
| `WS` | Makefile の 2 つ上のディレクトリ | ワークスペース（`install/` がある所） |
| `ROS_SETUP` | `/opt/ros/humble/setup.bash` | ROS の環境 |
| `API_ENV` | `~/.config/vlm_api.env` | API の鍵を書いたファイル（[setup.md](setup.md) の 6） |
| `LOCALIZER` | `emcl2` | `emcl2` か `amcl` |
| `API` | `auto` | `auto` / `anthropic` / `worker` |
| `MAP` | 空 | 実機の地図の yaml の絶対パス（`real`・`real.dry` では必須） |
| `PARAMS` | 空 | 実機の nav2・emcl2 のパラメータの yaml |
| `CAMERA` | `false` | カメラ画像も VLM に送るか。実機では `true` のときだけ camera_server を起動する |
| `GUI` | `true` | sim で Gazebo の画面（gzclient）を開くか。要らなければ `GUI=false` |
| `VIDEO` | 空 | 実機のカメラのデバイス（by-id の名前。`CAMERA=true` のとき使う） |
| `ARGS` | 空 | その他の launch 引数（例：`ARGS="interval_sec:=2.0"`） |

他の PC でワークスペースの場所などが違うときは、`WS=… ROS_SETUP=…` を付けるか、Makefile の上のほうの変数を書き換えます。

---

## 0. はじめに 1 回だけやること

### 0-1〜0-3. パッケージを取ってくる・ビルドする・API の鍵を用意する

[setup.md](setup.md) の 1〜6 のとおりにします（ワークスペースは `~/vlm_ws`、ほかのパッケージは `vlm_kidnapping_detect.repos` で取ってくる、Gazebo のモデルを落とす、API の鍵は `~/.config/vlm_api.env`）。以下も、ワークスペースを `~/vlm_ws` として書きます。

Claude の API に直接ではなく、Claude Cloudflare Worker 経由で使う場合は、`~/.config/vlm_api.env` に代わりに次の 2 つを書きます。

```bash
export WORKER_URL=https://<your-worker>
export APP_ACCESS_TOKEN=<token>
```

両方書いてあると Worker が使われます（直接にしたいときは起動時に `api:=anthropic`）。

### 0-4. 実機でカメラ画像も送るときだけ：カメラのデバイス名を調べる

カメラ画像を送らない（`use_camera:=false`・`CAMERA=false`、既定）なら、この手順はいりません。カメラをつないだ機械で調べます。

```bash
ls /dev/v4l/by-id/          # ...-video-index0 が映像用
v4l2-ctl --list-devices     # カメラごとのデバイスの一覧
```

見つけた名前（例：`/dev/v4l/by-id/usb-XXXX-video-index0`）を、`config/camera_server.yaml` の `video_device` に書いておくか、起動のたびに `video_device:=` で渡します。番号（`/dev/video0`）は抜き差しで変わるので、by-id の名前を使ってください。

### 0-5. 実機だけ：地図とパラメータを用意する

- 地図：自分の場所の地図の yaml（`map:=` に絶対パスで渡す）
- パラメータ：`raspicat_navigation/config/param/emcl2_nav2.param.yaml` をコピーし、初期位置（`initial_pose_x` など）を自分の地図に合わせたもの（`params_file:=` で渡す）

---

## 1. sim で動かす

端末を 1 つ開きます。

```bash
cd ~/vlm_ws
source install/setup.bash
source ~/.config/vlm_api.env

# まずはリセットせずに、判定と確率だけ見る（Gazebo の画面も開く）
ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py dry_run:=true gui:=true
```

起動しただけでは API に送りません（端末に `[停止中] まだ API に送らない` と出ます）。rviz の「Kidnap detector」パネルの「開始」を押すと送り始めます。パネルでは、API を呼ぶ間隔・重ねる回数と間隔・モデル・しきい値・カメラ・リセットする／しないもその場で変えられます（[setup.md の「検知パネル」](setup.md#検知パネルkidnap-detectorでできること)）。起動したらすぐ送りたいときは `detect_on_start:=true`。

うまく動いているときの目印（「開始」を押した後）:

- 端末に `[準備] 送り先 anthropic（api=auto）`（Worker なら `worker`）が出る
- 5 秒おきに `[送信] #…` と `[受信] #… → 判定：正常` が出る
- `kidnap_recovery_node` が `[更新] … 誘拐の確率 …` を出す
- rviz の「Kidnap belief plot」に誘拐の確率のグラフが出て、1 秒ごとに動く（赤い横線＝しきい値、オレンジ＝「誘拐状態」の判定、紫の縦線「KIDNAPPED -> RESET」＝誘拐と判断してリセットを始めた時刻）
- 「誘拐状態」・`読めず` の `[受信]` と `[リセット]` は黄色（WARN）、`[失敗]` は赤（ERROR）で出る
- `sim_motor_keeper` が `[モーター] 入れた` を 1 回出す（その後も 1 分ごとに `/motor_power` を呼ぶが、状態が変わったときだけ出す）

emcl2 の ALPHA・RESET・「10 10」はターミナルに出しません（`~/.ros/log/emcl2_node_*.log` と `launch.log` に残ります）。emcl2 の WARN 以上の行だけ、`emcl2_log_relay` が出し直します。全部見たいときは `emcl2_quiet:=false`（Makefile なら `ARGS="emcl2_quiet:=false"`）を足します。

リセットまで動かすときは `dry_run:=true` を外します。amcl で試すときは `localizer:=amcl` を足します。

Makefile なら、上の 3 行（`source` 2 つと `ros2 launch`）の代わりに次のとおりです。

```bash
cd ~/vlm_ws/src/vlm_kidnapping_detect
make sim.dry                 # 判定と確率だけ（Gazebo の画面は make sim と同じく出る。要らなければ GUI=false）
make sim                     # リセットまで
make sim LOCALIZER=amcl      # amcl で
make sim.dry CAMERA=true      # カメラ画像も送る
```

別の端末で確かめるとき:

```bash
ros2 topic echo /vlm_judgment        # 判定
ros2 topic echo /kidnap_belief       # 誘拐の確率・段階
```

### 1-1. 自分で走らせ、誘拐を起こしてリセットを見る

rviz が開きます（sim・実機とも。開かないときは `ARGS="use_rviz:=false"` を付けていないか見る）。

- 初期位置：「2D Pose Estimate」で置く。自己位置が収束してから、検知パネルの「開始」を押す（収束する前の画像を判定に送らないため）
- ゴール：「Nav2 Goal」で置く
- チェックポイント：左の Navigation 2 パネルで Waypoint モードにし、「Nav2 Goal」で順に置いてから走らせる

誘拐の起こし方（リセットまで動くのは `make sim`。`make sim.dry` は確率が出るだけ）:

| 誘拐 | やり方 |
| --- | --- |
| initialpose（推定だけずれる） | 「2D Pose Estimate」で、わざとずれた位置に置く |
| teleport（体ごと運ばれる） | rviz の「Teleport」（ショートカット t）で、運ぶ先をクリックし、ドラッグで向きを決める（`sim_teleporter` が Gazebo のロボットを運ぶ。sim だけ）。Gazebo の画面でドラッグする、またはコマンド（下）でもよい |

```bash
# ロボットを Gazebo の座標 (2.0, -2.0) に運ぶ。Gazebo の座標は地図の座標から y が 2 m ずれている（地図 (x, y) = Gazebo (x, y−2)）
ros2 service call /gazebo/set_entity_state gazebo_msgs/srv/SetEntityState \
  "{state: {name: raspicat, reference_frame: world, pose: {position: {x: 2.0, y: -2.0}, orientation: {w: 1.0}}}}"
```

- 今の既定値では、「誘拐状態」が 2 回続けて返るとリセットします。判定は 5 秒おきで応答にも時間がかかるので、誘拐してから 10 秒以上かかります
- teleport では odom が動かないので、1 回目のリセット（odom の差を足した `/initialpose`）では戻せず、2 回目の全域リセットに頼ることになります
- 自分で「2D Pose Estimate」して正しい位置に直しても、検知のノードはそれを知りません。判定が「正常」に戻るまで、確率はしばらく高いままです。すぐ戻したいときは、検知パネルの「確率を初期値に戻す」を押します

実機では、ずれた位置に「2D Pose Estimate」するか、持ち上げて別の場所に置くと誘拐になります。

---

## 2. 実機で動かす

### 2-1. raspicat 側（端末 1）

PC から raspicat に ssh でつなぎ、ドライバと LiDAR を起動します（raspicat_ros の launch。普段使っているコマンドがあればそれで）。

```bash
ssh <user>@<raspicat のアドレス>
source <raspicat の上のワークスペース>/install/setup.bash   # raspicat_ros をビルドしたもの
ros2 launch raspicat raspicat.launch.py
```

PC 側から `/scan` と、TF の `odom→base_footprint` が見えることを確かめます。

```bash
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_footprint
```

### 2-2. PC 側（端末 2）

```bash
cd ~/vlm_ws
source install/setup.bash
source ~/.config/vlm_api.env

ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py robot:=real dry_run:=true \
  map:=/home/<user>/maps/my_map.yaml \
  params_file:=/home/<user>/maps/my_emcl2_nav2.param.yaml

# カメラ画像も送るとき（camera_server も起動する）は、use_camera:=true と video_device:= を足す
#   ... use_camera:=true video_device:=/dev/v4l/by-id/usb-XXXX-video-index0
```

Makefile なら次のとおりです。

```bash
cd ~/vlm_ws/src/vlm_kidnapping_detect
make real.dry MAP=/home/<user>/maps/my_map.yaml \
  PARAMS=/home/<user>/maps/my_emcl2_nav2.param.yaml

# カメラ画像も送るとき
make real.dry MAP=/home/<user>/maps/my_map.yaml \
  CAMERA=true VIDEO=/dev/v4l/by-id/usb-XXXX-video-index0
```

- rviz が開くので、ずれていれば「2D Pose Estimate」で初期位置を合わせる
- 実機ではモーターを自動では入れません。動かす前に、別の端末で 1 回呼びます（ドライバは cmd_vel が来ないとしばらくしてモーターを切るので、切れたらもう一度呼ぶ）

  ```bash
  ros2 service call /motor_power std_srvs/srv/SetBool '{data: true}'
  ```

- 起動直後（自己位置が収束する前）の画像も判定に送られます。落ち着くまでは `dry_run:=true` のまま見るのがおすすめです
- リセットまで動かすときは `dry_run:=true` を外します

---

## 3. 止める・記録を見る

- 止めるときは、各端末で Ctrl-C。止めると、この回の API の合計（トークン数と金額の目安 [USD]）と、確率のグラフを保存した `recovery/belief.png` のパスが出ます
- 記録は `~/.ros/vlm_detector/<起動した日時>/` に残ります
  - `judge/judgments.jsonl`：判定 1 回ごとの送り先・モデル・判定・トークン数
  - `judge/responses/`：送った画像と応答の全文
  - `recovery/belief.jsonl`：誘拐の確率とリセットの内容
  - `recovery/belief.png`：誘拐の確率のグラフ（止めたとき）
  - `judge/usage_total.json`：API の合計と金額の目安（止めたとき）
- 記録先を変えるときは `out_dir:=<ディレクトリ>`

---

## 4. うまくいかないとき

| 症状 | 見るところ |
| --- | --- |
| `API の環境変数がありません` で止まる | [setup.md](setup.md) の 6 の `~/.config/vlm_api.env` があるか（Makefile なら `[make] … が無いので` と出ていないか） |
| `make real` が `MAP=… を付けてください` で止まる | `make real MAP=<地図の yaml の絶対パス>` のように付ける |
| `anthropic のパッケージがありません` | `pip install anthropic` |
| `robot:=real では map:=… を渡してください` | 実機では `map:=` が必須 |
| `[送信]` が出ない | `/vlm_context_image` が出ているか（`ros2 topic hz /vlm_context_image`）。`/kidnap_belief` の `holding` が true の間は送らない |
| 判定が `読めず` ばかり | `judge/responses/` の応答の全文を見る（断られた・形式が違うなど） |
| 実機でナビが起動しきらない | `nav2_launch` と `localizer` が合っているか、`/scan`・`odom→base_footprint` が来ているか |
| カメラが `接続できません` | `video_device` が映像用（`...-video-index0`）か、カメラをつないだ機械で `camera_server` が動いているか。カメラ画像を送らないなら `CAMERA=false`（`use_camera:=false`）で camera_server は起動しない |
| sim で Nav2 Goal を置いても動かない | `sim_motor_keeper` が `[モーター] 入れた` を出しているか（`motor_keeper:=false` にしていないか） |
| emcl2 のログが全部ターミナルに出る／何も出ない | `emcl2_quiet` の値。ファイルは `~/.ros/log/emcl2_node_*.log`（`emcl2_log_relay` の `[開始] … を読む` に出る） |
| Ctrl+C で止めると、nav2 のノード（map_server・controller_server など）が `process has died ... exit code -6` と赤く出る | Humble の nav2 が止まるときに出すもので（`RCLError: ... context is not valid`）、このパッケージの不具合ではありません。気にしなくてかまいません |
| emcl2 なのに、RViz の Navigation 2 パネルの Localization が `inactive` のまま | Navigation 2 パネルの Localization は、`lifecycle_manager_localization` の状態を見ています。emcl2 の起動にはこれがない（map_server は `lifecycle_manager_navigation` が起動し、emcl2 は lifecycle の管理の外で動く）ので、正しく推定できていても `inactive` と出ます（amcl の起動にはあります）。推定できているかは、RViz のパーティクルと LiDAR の点が地図に合っているかで見ます |
| Ctrl+C の後、`[停止] 応答待ちの … 件が届くのを待ってから合計を出す` と出て、すぐに終わらない | 送った判定の応答を待っています（届いた分も料金がかかるので、合計に入れるため）。最大 25 秒で終わります |
| amcl なのにリセットが効かない | `localizer:=amcl` を付けたか（全域リセットの service 名が変わる） |
