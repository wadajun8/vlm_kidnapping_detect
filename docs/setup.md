# セットアップ（シミュレータで再現する）

Gazebo のシミュレータの中で、ロボットの誘拐（自己位置推定のずれ）を VLM（Claude）に見つけさせ、自己位置推定をリセットするところまでを、自分の PC で動かす手順です。上から順にコマンドを打てば動くように書いています。

- 実機で動かす手順は [launch_guide.md](launch_guide.md) の「2. 実機で動かす」を見てください（この文書は sim だけです）
- パッケージの中身（ノード・確率の計算・リセットの段階）は [README](../README.md) にあります

## 0. この手順でできること

| API の鍵 | できること |
| --- | --- |
| なし | Gazebo・Nav2・RViz を動かし、ロボットを走らせる。RViz の「Teleport」でロボットを別の場所に運ぶ（誘拐を起こす） |
| あり | 上に加えて、VLM が 5 秒ごとに「正常／誘拐状態」を判定し、誘拐の確率を出し、しきい値を超えたら自己位置推定をリセットする |

API の鍵がなくても、手順 5 までは試せます。

この文書に出てくる言葉：

| 言葉 | 意味 |
| --- | --- |
| 誘拐 | ロボットの本当の位置と、自己位置推定が出している位置がずれたまま、本人（ロボット）が気づかない状態 |
| 自己位置推定（MCL） | 地図と LiDAR から、ロボットが地図のどこにいるかを推定するもの。この手順では emcl2（既定）か amcl を使う |
| パーティクル | 自己位置推定が持っている「ロボットはここかもしれない」という候補の点。RViz に小さな矢印の群れで出る |
| オドメトリ | 車輪の回転から求めた移動量 |
| Nav2 | ROS 2 のナビゲーション一式（経路を計画してロボットを走らせる） |
| しきい値 | 誘拐の確率がこれを超えたら「誘拐された」と判断する値 |
| `sim.dry` の dry | 判定と確率だけ出し、リセットはしないお試し |

## 1. 用意するもの

- Ubuntu 22.04 の PC（画面のあるもの。Gazebo の画面を開かなくても RViz は開くので、ディスプレイは要ります）
- ROS 2 Humble（Desktop）。入れ方は ROS の公式の手順：<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>
- GPU は必須ではありません
- ネットにつながっていること（パッケージと Gazebo のモデルの取得、API を使うときの通信）

次のツールも入れておきます（`sudo` のパスワードを聞かれます）。

```bash
sudo apt update
sudo apt install -y python3-vcstool python3-rosdep python3-colcon-common-extensions python3-pip git make
sudo rosdep init   # 初めてのときだけ。「already initialized」と出たら飛ばしてよい
rosdep update
```

## 2. ワークスペースを作り、ソースを取ってくる

作業用のフォルダ（ワークスペース）を `~/vlm_ws` に作ります。名前は好きに変えてかまいません（以下は `~/vlm_ws` として書きます）。

```bash
mkdir -p ~/vlm_ws/src
cd ~/vlm_ws/src
git clone https://github.com/wadajun8/vlm_kidnapping_detect.git
cd ~/vlm_ws
vcs import src < src/vlm_kidnapping_detect/vlm_kidnapping_detect.repos
```

- `vcs import` は、[vlm_kidnapping_detect.repos](../vlm_kidnapping_detect.repos) に書いたほかのパッケージ（シミュレータ・ロボットのモデル・ナビの launch・emcl2）を `src/` に取ってきます。それぞれ決まったコミットに固定してあるので、いつ取っても同じものになります
- 途中に `You are in 'detached HEAD' state` と出ますが、コミットを固定して取ってきたためで、問題ありません
- 版のタグ（決まった版につけた名前）はまだありません。作ったら、ここに checkout の仕方を書きます

終わると `src/` は次のようになります。

```
~/vlm_ws/src/
├── vlm_kidnapping_detect      このパッケージ
├── raspicat_slam_navigation   ナビの launch とパラメータ（sim 用の launch を足したフォーク）
├── raspicat_sim               Gazebo のシミュレータ（raspicat_gazebo）
├── raspicat_ros               ロボットのノード
├── raspicat_description       ロボットのモデル（URDF）
├── raspimouse2                メッセージ（raspimouse_msgs）
└── emcl2_ros2                 自己位置推定 emcl2
```

## 3. 依存するパッケージを入れる

```bash
cd ~/vlm_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y --rosdistro humble
```

Nav2・amcl・Gazebo など、apt で入るものはここで入ります（`sudo` のパスワードを聞かれます。初めてだと数分〜十数分かかります）。最後に `#All required rosdeps installed successfully` と出れば成功です。

## 4. ビルドする

```bash
cd ~/vlm_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

- 最後に `Summary: 10 packages finished` と出れば成功です（作者の PC で 1 分ほど。PC によっては数分）。途中に出る `stderr output` の警告は気にしなくてかまいません
- `Failed <<< パッケージ名` と出たら、その少し上の `error:` の行を見ます。全体のログは `~/vlm_ws/log/latest_build/` にあります。手順 3 を飛ばしていないかも確かめてください
- 2 回目からは、このパッケージのフォルダで `make build` でもビルドできます（このパッケージとナビの launch だけ）

## 5. Gazebo のモデルを落とす（初めてのときだけ）

シミュレータの建物（iscas_museum）などのモデルを、Gazebo のモデルのサーバー（models.gazebosim.org）から `~/.gazebo/models/` に落とします。約 20 MB、数十秒です。

```bash
cd ~/vlm_ws
source install/setup.bash
ros2 run raspicat_gazebo download_gazebo_models.sh
```

最後に `~/.gazebo/models/` へのコピーの行が並べば成功です。`ls ~/.gazebo/models` で `iscas_museum`・`ground_plane`・`sun` があるか確かめられます。これを飛ばすと、建物のない世界になり、LiDAR が何にも当たらず自己位置推定が合いません。

## 6. API なしで動かす（ここまでは鍵が要りません）

```bash
cd ~/vlm_ws/src/vlm_kidnapping_detect
make sim.novlm
```

- `make` のコマンドは、中で ROS とワークスペースの環境を読み込んでから起動します。自分で `source install/setup.bash` をしなくてかまいません
- Gazebo の画面と RViz が開きます。Gazebo の画面が要らなければ `make sim.novlm GUI=false`（RViz は開きます）
- 初めての起動は、Gazebo が開くまで数十秒かかることがあります
- 止めるときは、起動した端末で Ctrl+C

うまく動いているときの様子（どれも同じ端末に出ます。行の頭にノードの名前が付きます）：

- `Managed nodes are active` と出る（ナビが使える状態になった）
- `[モーター] 入れた` で始まる行が出る
- RViz に地図・LiDAR の点・パーティクルが出る

### ロボットを走らせる

RViz の上のツールバーを使います。

| したいこと | 操作 |
| --- | --- |
| 1 か所に行かせる | 「Nav2 Goal」を選び、地図の上で行き先をクリックし、そのままドラッグして向きを決める。置いた瞬間に走り出す |
| 何か所かを順に回らせる | 左の Navigation 2 パネルの「Waypoint / Nav Through Poses Mode」を押す → 「Nav2 Goal」で点を順に置く（この間は走らない）→ パネルの「Start Waypoint Following」を押す |

「2D Goal Pose」は Waypoint のモードでもすぐ走り出すので、点を並べるときは使わないでください。

### 誘拐を起こす

| 誘拐の種類 | 操作 |
| --- | --- |
| teleport（ロボットが体ごと運ばれる） | ツールバーの「Teleport」（キーボードの t）を選び、運ぶ先をクリックしてドラッグで向きを決める。Gazebo のロボットがその場所に移り、推定位置は元の場所に残る |
| initialpose（推定位置だけがずれる） | 「2D Pose Estimate」で、わざと違う場所に推定位置を置く |

運べたときは、同じ端末に `[teleport] 地図 (…) = Gazebo (…) に運んだ` と出ます。

### 自己位置推定を amcl にする

```bash
make sim.novlm LOCALIZER=amcl
```

amcl は、最初の位置を教えるまで推定位置を出しません（端末に `Please set the initial pose...` と出続け、RViz にロボットが出ません）。起動したら、RViz の「2D Pose Estimate」で最初の位置を置きます。

- ロボットは地図の原点にいて、右（地図の +x）を向いています。RViz の格子（Grid）の中心が原点です
- 格子の中心をクリックし、そのまま右へドラッグして離します
- 端末の `Please set the initial pose...` が止まり、RViz にパーティクルとロボットが出れば成功です

emcl2（既定）ではこの操作は要りません。

### API の鍵がないまま、ほかのコマンドを打ったとき

- `make sim`・`make sim.dry`・`make detector` も起動はします。ただし、判定するノード（`vlm_judge_node`）だけが「API の環境変数がありません」と出して止まり、誘拐の確率は初期値のまま、リセットも起きません
- `make build`・`make test`・`make show.args` は鍵と関係なく動きます
- コマンドの一覧は `make help`

## 7. API の鍵を設定する（判定とリセットを試す人）

**API の料金がかかります。** 既定では 5 秒ごとに判定します。止めたとき（Ctrl+C）に、その回の合計のトークン数と金額の目安が出ます。

1 回の判定で使うトークン数（作者の試し、2026/12/02、`claude-opus-5-5`、Worker 経由、既定の 5 回分・1 秒ごと）：

| 送るもの | 入力 | 出力 | 1 回あたりの目安 |
| --- | --- | --- | --- |
| 重畳画像だけ（既定、`CAMERA=false`） | 2,184 | 約 440〜820 | 約 $0.02 |
| 重畳画像＋カメラ画像（`CAMERA=true`） | 5,276 | 約 1,060〜1,100 | 約 $0.04 |

- 出力は応答ごとに変わります（思考の分を含む）
- 金額は `config/vlm_detector.yaml` の料金（入力 $4・出力 $20／100 万トークン）で計算した値です

1. Anthropic の Console（<https://console.anthropic.com/>）で、Billing からクレジットを入れ、API の鍵を作る（クレジットがないと、鍵があっても API はエラーを返します）
2. Python のライブラリを入れる

   ```bash
   python3 -m pip install --user anthropic
   ```

3. 鍵をファイルに書く（`make` のコマンドが起動のたびに読み込みます。リポジトリの外に置くので、誤ってコミットされません）

   ```bash
   mkdir -p ~/.config
   echo 'export ANTHROPIC_API_KEY=<作った鍵>' > ~/.config/vlm_api.env
   chmod 600 ~/.config/vlm_api.env
   ```

鍵は GitHub・Issue・ログなどに載せないでください。送り先の切り替え（Claude の API に直接／Worker 経由）は README の「API の設定」にあります。

## 8. 判定とリセットを動かす

まず、判定と確率だけを見ます（リセットはしません）。

```bash
cd ~/vlm_ws/src/vlm_kidnapping_detect
make sim.dry
```

様子が分かったら Ctrl+C で止め、リセットまで動かします。

```bash
make sim
```

- 起動の最初に `[make] API の鍵を …/.config/vlm_api.env から読んだ` と出ます
- **起動しただけでは API に送りません**（`[停止中] まだ API に送らない` と出ます）。RViz の「Kidnap detector」パネルの「開始」を押すと送り始め、「停止」で止まります。Waypoint を置いている間などは止めておけば、料金はかかりません
- RViz の「Kidnap belief plot」のパネルに、誘拐の確率のグラフが 1 秒ごとに描き直されます
  - 点：VLM の判定（オレンジ＝誘拐状態、緑＝正常）。線：誘拐の確率。赤い横線：しきい値
  - 紫の縦線：誘拐と判断してリセットを始めた時刻
- 手順 6 の「誘拐を起こす」で誘拐させると、10 秒以上たってから確率が上がります（5 秒ごとの判定で「誘拐状態」が 2 回続くとしきい値を超えます。応答にも時間がかかります）
- `make sim` では、しきい値を超えると、まず「最後に正常だった位置＋そこからのオドメトリの差」に推定位置を戻し、だめならパーティクルを地図全体にばらまきます（全域リセット）。teleport ではオドメトリに移動が出ないので、たいてい全域リセットまで進みます
- amcl で試すときは `make sim LOCALIZER=amcl`（起動したら手順 6 のとおり最初の位置を置く）

### 検知パネル（Kidnap detector）でできること

| 項目 | 内容 |
| --- | --- |
| 開始／停止 | API に送るかどうか。起動したときは停止中 |
| 確率を初期値に戻す | 誘拐の確率を「正常」が続いたときの値に、段階を 0 に戻す（自分で「2D Pose Estimate」して位置を直したときなど）。グラフに灰色の縦線が出る |
| API を呼ぶ間隔 | 何秒ごとに判定するか（既定 5 秒） |
| 重ねる回数・重ねる間隔 | 重畳画像に、パーティクルを何回分・何秒ごとに重ねるか（既定 5 回分・1 秒ごと）。プロンプトの説明もこの値に合わせて変わる |
| モデル | Claude の Opus・Sonnet・Haiku（Haiku がいちばん安い） |
| しきい値 | 誘拐と判断する確率（既定 0.6） |
| カメラ画像も送る | 重畳画像に加えて、ロボットのカメラ画像も送る（プロンプトもカメラありのものになる） |
| しきい値を超えたらリセットする | 外すと、判定と確率だけ（`make sim.dry` と同じ） |

- パネルの上に、今の状態（停止中・検知中）、誘拐の確率、段階が出ます
- 同じことは端末からもできます（例：`ros2 param set /vlm_judge_node enabled true`、`ros2 service call /kidnap_recovery_node/reset_belief std_srvs/srv/Trigger`）
- 変えたことは記録（`judgments.jsonl`・`belief.jsonl`）に残ります
- RViz を使わずに、起動したらすぐ送り始めたいときは `make sim ARGS="detect_on_start:=true"`

### 止めたときに出るもの

Ctrl+C で止めると、端末に次が出ます。

- `vlm_judge_node`：この回の判定の回数・トークン数・金額の目安（途中でモデルを変えたときは、モデルごとの料金で足す）
- `kidnap_recovery_node`：誘拐の確率のグラフを保存したファイル（`belief.png`）の場所

記録は `~/.ros/vlm_detector/<起動した日時>/` に残ります（`judge/` に送った画像・応答の文章・判定、`recovery/` に確率の推移）。

## 9. うまくいかないとき

| 症状 | 見るところ |
| --- | --- |
| `make: *** ターゲット 'sim-dry' を make するルールがありません` | コマンドの名前は `.` でつなぎます（`make sim.dry`）。一覧は `make help` |
| `pip: command not found` | 手順 1 の apt で `python3-pip` を入れたか。`python3 -m pip …` の形で打つ |
| `executable '…' not found on the libexec directory` | `colcon build` をしたか。`src/` のファイルを自分で足したときは、実行の権限（`chmod +x`）があるか |
| Gazebo の世界に建物がない・自己位置推定が合わない | 手順 5 で Gazebo のモデルを落としたか（`ls ~/.gazebo/models`） |
| 2 回目の起動で Gazebo が出ない・すぐ落ちる | 前の Gazebo が残っていることがあります。`killall gzserver gzclient` してから起動し直す |
| `API の環境変数がありません` で `vlm_judge_node` が止まる | 手順 7 の `~/.config/vlm_api.env` があるか。起動の最初に `[make] … が無いので` と出ていないか |
| 判定のたびに API のエラーが出る | Console でクレジットが残っているか、鍵が正しいか |
| ナビがゴールに向かわない・止まったまま | `Managed nodes are active` が出ているか。amcl なら「2D Pose Estimate」で最初の位置を置いたか。emcl2 で直らないときは `LOCALIZER=amcl` も試す |
| RViz の「Teleport」で置いても運ばれない | RViz の Fixed Frame が `map` か（違うと `[無視] frame_id が …` と出る）。Gazebo が起動しているか |
| Gazebo の画面が重い | `GUI=false` で Gazebo の画面を開かずに動かす（シミュレータ自体は動く） |
| Ctrl+C で止めると、nav2 のノード（map_server・controller_server など）が `process has died ... exit code -6` と赤く出る | Humble の nav2 が止まるときに出すもので（`RCLError: ... context is not valid`）、このパッケージの不具合ではありません。気にしなくてかまいません |
| emcl2 なのに、RViz の Navigation 2 パネルの Localization が `inactive` のまま | Navigation 2 パネルの Localization は、`lifecycle_manager_localization` の状態を見ています。emcl2 の起動にはこれがない（map_server は `lifecycle_manager_navigation` が起動し、emcl2 は lifecycle の管理の外で動く）ので、正しく推定できていても `inactive` と出ます（amcl の起動にはあります）。推定できているかは、RViz のパーティクルと LiDAR の点が地図に合っているかで見ます |
| Ctrl+C の後、`[停止] 応答待ちの … 件が届くのを待ってから合計を出す` と出て、すぐに終わらない | 送った判定の応答を待っています（届いた分も料金がかかるので、合計に入れるため）。最大 25 秒で終わります |
| RViz が落ちる（exit code -11） | 作者の環境でも、ときどき起きています（原因は未確認）。起動し直してください |

## 10. 研究で使う人へ

### 何を固定しているか

再現するときに結果を左右するものと、その置き場所です。

| もの | 置き場所・値 |
| --- | --- |
| このパッケージの版 | clone したコミット（`git -C src/vlm_kidnapping_detect rev-parse HEAD`）。版のタグは今後つける |
| ほかのパッケージの版 | [vlm_kidnapping_detect.repos](../vlm_kidnapping_detect.repos)（コミットで固定） |
| apt の Nav2・amcl・Gazebo | rosdep で入る版（作者の確認時：`ros-humble-navigation2` 1.1.20、`ros-humble-gazebo-ros` 3.9.0、Gazebo 11.10.2、Ubuntu 22.04.5）。`dpkg -l 'ros-humble-nav2*' ros-humble-gazebo-ros` で確かめる |
| シミュレータの環境 | Gazebo の world は iscas_museum、地図は iscas_museum_map（raspicat_slam）、ロボットは原点（地図 (0, 0)、Gazebo (0, −2)）から始まる。オドメトリは車輪の回転から求める（Gazebo の真の位置を使わない。teleport でオドメトリが跳ばないようにするため） |
| 自己位置推定・Nav2 のパラメータ | raspicat_slam_navigation の `raspicat_navigation/config/param/`（emcl2 は `sim_nav2_emcl2.param.yaml`、amcl は `sim_nav2.param.yaml`） |
| VLM | モデル・思考の設定・判定の間隔・タイムアウト・再試行・料金の計算：`config/vlm_detector.yaml`（既定 `claude-opus-5-5`、5 秒ごと、タイムアウト 60 秒、再試行 2 回）。検知パネルで変えた値は記録に残る |
| プロンプト | `prompts/v3_overlay.md`（カメラ画像も送るときは `v3_overlay_camera.md`）。重ねる回数・間隔・色の並びの所が穴になっていて、superposition の今の値で埋めて送る。既定（5 回分・1 秒ごと）で埋めた文は、作者の実験で使った v2（`prompts/v2_overlay*.md`）と 1 文字も違わない（`make test` で確かめている）。v2 をそのまま使うときは `prompt_file` に指定する |
| 重畳画像の描き方 | `config/superposition.yaml`（重ねる世代数・色・半透明） |
| 誘拐の確率としきい値 | `config/vlm_detector.yaml` の `kidnap_recovery_node`（尤度・q・threshold・待つ長さ） |
| 1 回ごとの記録 | `~/.ros/vlm_detector/<日時>/`：送った画像・応答の文章（text の部分）・判定・モデル名・プロンプトの SHA-256 と埋めた値・判定の間隔・カメラの有無（`judge/judgments.jsonl`）、確率の推移（`recovery/belief.jsonl`）。検知パネルなどで設定を変えたことも `{"event": "param", ...}` として残る |

### 今の版で足りないもの

この手順で、同じ考え方の手法を自分の環境で動かすことはできます。ただし、作者の数値と同じ条件で比べるには、次のものがまだ足りません。

- **評価の手順**：指標（検知までの時間・誤検知・復帰できたか）、誘拐を起こす場所・タイミング・回数、走らせるルート、繰り返す回数が決まっていません。検知の実行では Gazebo の真の位置を記録せず、teleport の時刻と行き先も記録に残りません
- **尤度の根拠**：`p_kid_given_kid`（0.594）・`p_kid_given_normal`（0.086）は、作者の連続判定の実験（amcl のデータ）から決めた仮の値です。そのデータは公開していません。既定の自己位置推定は emcl2 なので、emcl2 で測り直す予定です
- **作者が使った emcl2**：作者の実験では、手を入れた版（map→odom の計算の変更など）を使っています。この手順は公開されている版を使うので、細かい所が違うことがあります
- **実行ごとの条件の記録**：途中で変えた値（判定の間隔・重ねる回数と間隔・モデル・カメラ・しきい値・リセットの有無）は残りますが、起動したときの尤度・q・待つ長さ、パッケージのコミット、重畳画像のほかのパラメータ、自己位置推定の種類はどの記録にも残りません（今は起動時の端末の出力と、この文書の版から判断する）
- **版の固定**：`anthropic`（Python のライブラリ）の版を固定していません。モデル名は日付のない名前（`claude-opus-5-5`）です。応答したモデルの名前は記録に残ります
- **時間の数え方**：判定の間隔・待つ長さはシミュレーションの時間で数えますが、API の応答は実際の時間でかかります。PC の速さ（Gazebo の real-time factor）によって、誘拐から検知までに使える判定の回数が変わります
- **非決定性**：VLM の応答は同じ画像でも毎回同じとは限りません。並列に送った応答の返る順番、自己位置推定と Gazebo の乱数でも結果が変わります。比べるときは、同じ条件で何回か流してください
- **文書に書いていない細かい動き**：応答のタイムアウトや失敗、読めなかった回は確率の更新に使いません（q は「使えた判定 1 回あたり」に掛かる）。`dry_run` でもしきい値を超えると確率を初期値に戻し、段階も進めます（待つことだけしない）。詳しくは `vlm_kidnapping_detect/detector/kidnap_recovery_node.py` の先頭の説明
