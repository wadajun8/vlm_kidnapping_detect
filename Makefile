# VLM で誘拐を検知・復帰させる一式を、sim／実機で起動するためのコマンド集
#
#   make help                 … ターゲットと変数の一覧
#   make sim                  … sim でリセットまで動かす（Gazebo の画面あり。要らなければ GUI=false）
#   make sim.dry              … sim で判定と確率だけ見る（リセットしない）
#   make sim.dry CAMERA=true  … カメラ画像も送る
#   make sim.novlm            … sim を API なしで動かす（検知のノードを起動しない。VLM=false と同じ）
#   make real.dry MAP=/abs/path/map.yaml PARAMS=/abs/path/params.yaml
#
# ターゲットの名前は「対象.やり方」（sim.dry・real.novlm など）。中身は launch/vlm_detector_bringup.launch.py を
# 呼ぶだけ（引数の説明は README の「まとめて起動する」、手順は docs/launch_guide.md）。
# ほかの引数は ARGS="interval_sec:=2.0" のように足す。
#
# 【他の PC で動かすとき】変えるのは下の変数だけ（コマンドで WS=... のように上書きしてもよい）

# ---- 環境 ----
# ワークスペース（install/ がある所）。既定はこの Makefile の 2 つ上（<ws>/src/vlm_kidnapping_detect）
WS ?= $(abspath $(CURDIR)/../..)
# ROS 2 の環境
ROS_SETUP ?= /opt/ros/humble/setup.bash
# API の鍵を書いたファイル（ANTHROPIC_API_KEY、または WORKER_URL・APP_ACCESS_TOKEN）。無ければ読まない
API_ENV ?= $(HOME)/.config/vlm_api.env

# ---- sim・実機に共通 ----
# emcl2 / amcl
LOCALIZER ?= emcl2
# auto / anthropic（Claude の API に直接）/ worker
API ?= auto
# カメラ画像も VLM に送るか（true / false）。実機では true のときだけ camera_server を起動する
CAMERA ?= false
# 検知のノード（VLM の判定・確率・リセット）を起動するか（true / false）。false なら API に送らない
VLM ?= true
# 追加の launch 引数
ARGS ?=

# ---- sim だけ ----
# Gazebo の画面（gzclient）を開くか（true / false）
GUI ?= true

# ---- 実機だけ ----
# 地図の yaml（必須）・nav2 と emcl2 のパラメータの yaml・カメラのデバイス（空なら各既定）
MAP ?=
PARAMS ?=
VIDEO ?=

SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c
.DEFAULT_GOAL := help

LAUNCH := ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py
DETECTOR_LAUNCH := ros2 launch vlm_kidnapping_detect vlm_detector.launch.py
COMMON := localizer:=$(LOCALIZER) api:=$(API) use_camera:=$(CAMERA) $(ARGS)
# bringup の launch だけが持つ引数（vlm_detector.launch.py には渡さない）
BRINGUP = use_vlm:=$(VLM)
SIM_ARGS = robot:=sim gui:=$(GUI)
REAL_ARGS = robot:=real map:=$(MAP) $(if $(PARAMS),params_file:=$(PARAMS)) $(if $(VIDEO),video_device:=$(VIDEO))

# ROS とワークスペースと API の鍵を読み込んでから、その後のコマンドを実行する
define with_env
	set +u; source $(ROS_SETUP); source $(WS)/install/setup.bash; set -u; \
	if [[ -f $(API_ENV) ]]; then source $(API_ENV); echo "[make] API の鍵を $(API_ENV) から読んだ"; \
	else echo "[make] $(API_ENV) が無いので、今の端末の環境変数を使う"; fi; \
	cd $(WS);
endef

.PHONY: help build test sim sim.dry sim.novlm real real.dry real.novlm detector detector.dry \
	show.args check.map

# help は「## 」の付いたターゲットを、「##@ 」の見出しごとに並べて出す
help: ## ターゲットと変数の一覧
	@echo "使い方: make <ターゲット> [変数=値 ...]"
	@grep -E '^([a-z.]+:.*## |##@ )' $(MAKEFILE_LIST) | \
	  awk -F':.*## ' '/^##@ /{printf "\n%s\n", substr($$0, 5); next} {printf "  %-13s %s\n", $$1, $$2}'
	@echo
	@echo "変数（今の値）:"
	@echo "  環境：WS=$(WS)  API_ENV=$(API_ENV)"
	@echo "  共通：LOCALIZER=$(LOCALIZER)  API=$(API)  CAMERA=$(CAMERA)  VLM=$(VLM)  ARGS=$(ARGS)"
	@echo "  sim：GUI=$(GUI)"
	@echo "  実機：MAP=$(MAP)  PARAMS=$(PARAMS)  VIDEO=$(VIDEO)"

##@ ビルド・テスト
build: ## このパッケージと raspicat_navigation をビルドする
	set +u; source $(ROS_SETUP); set -u; cd $(WS); \
	colcon build --symlink-install --packages-select vlm_kidnapping_detect raspicat_navigation

test: ## 単体テスト（API には送らない）
	python3 -m pytest -q test/test_belief.py test/test_belief_plot.py test/test_worker_client.py test/test_prompt_v3.py

##@ sim（Gazebo の画面は GUI=true が既定）
sim: ## リセットまで動かす
	$(with_env) $(LAUNCH) $(SIM_ARGS) $(BRINGUP) $(COMMON)

sim.dry: ## 判定と確率だけ（リセットしない）
	$(with_env) $(LAUNCH) $(SIM_ARGS) dry_run:=true $(BRINGUP) $(COMMON)

sim.novlm: ## API に送らない（検知のノードを起動しない。sim・nav2・superposition・rviz だけ）
	$(with_env) $(LAUNCH) $(SIM_ARGS) use_vlm:=false $(COMMON)

##@ 実機（MAP 必須。ドライバ・LiDAR は raspicat 側で起動しておく）
real: check.map ## リセットまで動かす
	$(with_env) $(LAUNCH) $(REAL_ARGS) $(BRINGUP) $(COMMON)

real.dry: check.map ## 判定と確率だけ（リセットしない）
	$(with_env) $(LAUNCH) $(REAL_ARGS) dry_run:=true $(BRINGUP) $(COMMON)

real.novlm: check.map ## API に送らない（検知のノードを起動しない）
	$(with_env) $(LAUNCH) $(REAL_ARGS) use_vlm:=false $(COMMON)

##@ 検知の 2 つのノードだけ（sim・実機は別に起動してある前提。実機なら ARGS="use_sim_time:=false"）
detector: ## リセットまで動かす
	$(with_env) $(DETECTOR_LAUNCH) $(COMMON)

detector.dry: ## 判定と確率だけ（リセットしない）
	$(with_env) $(DETECTOR_LAUNCH) dry_run:=true $(COMMON)

##@ その他
show.args: ## bringup の launch の引数の一覧
	set +u; source $(ROS_SETUP); source $(WS)/install/setup.bash; set -u; $(LAUNCH) --show-args

check.map:
	@if [[ -z "$(MAP)" ]]; then \
	  echo "MAP=<地図の yaml の絶対パス> を付けてください（例: make real.dry MAP=$$HOME/maps/my_map.yaml）"; \
	  exit 1; fi
