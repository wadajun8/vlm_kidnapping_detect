# VLM で誘拐を検知・復帰させる一式を、sim／実機で起動するためのコマンド集
#
#   make help                 … ターゲットと変数の一覧
#   make sim                  … sim でリセットまで動かす（Gazebo の画面あり。要らなければ GUI=false）
#   make sim-dry              … sim で判定と確率だけ見る（リセットしない）
#   make real-dry MAP=/abs/path/map.yaml PARAMS=/abs/path/params.yaml
#   make sim-dry CAMERA=true  … カメラ画像も送る
#
# 中身は launch/vlm_detector_bringup.launch.py を呼ぶだけ（引数の説明は README の「まとめて起動する」、
# 手順は docs/launch_guide.md）。ほかの引数は ARGS="interval_sec:=2.0" のように足す。
#
# 【他の PC で動かすとき】変えるのは下の変数だけ（コマンドで WS=... のように上書きしてもよい）

# ワークスペース（install/ がある所）。既定はこの Makefile の 2 つ上（<ws>/src/vlm_kidnapping_detect）
WS ?= $(abspath $(CURDIR)/../..)
# ROS 2 の環境
ROS_SETUP ?= /opt/ros/humble/setup.bash
# API の鍵を書いたファイル（ANTHROPIC_API_KEY、または WORKER_URL・APP_ACCESS_TOKEN）。無ければ読まない
API_ENV ?= $(HOME)/.config/vlm_api.env
# emcl2 / amcl
LOCALIZER ?= emcl2
# auto / anthropic（Claude の API に直接）/ worker
API ?= auto
# カメラ画像も VLM に送るか（true / false）。実機では true のときだけ camera_server を起動する
CAMERA ?= false
# 実機：地図の yaml（必須）・nav2 と emcl2 のパラメータの yaml・カメラのデバイス（空なら各既定）
MAP ?=
PARAMS ?=
VIDEO ?=
# sim で Gazebo の画面（gzclient）を開くか（true / false）
GUI ?= true
# 追加の launch 引数
ARGS ?=

SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c
.DEFAULT_GOAL := help

LAUNCH := ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py
COMMON := localizer:=$(LOCALIZER) api:=$(API) use_camera:=$(CAMERA) $(ARGS)
REAL_ARGS = robot:=real map:=$(MAP) $(if $(PARAMS),params_file:=$(PARAMS)) $(if $(VIDEO),video_device:=$(VIDEO))

# ROS とワークスペースと API の鍵を読み込んでから、その後のコマンドを実行する
define with_env
	set +u; source $(ROS_SETUP); source $(WS)/install/setup.bash; set -u; \
	if [[ -f $(API_ENV) ]]; then source $(API_ENV); echo "[make] API の鍵を $(API_ENV) から読んだ"; \
	else echo "[make] $(API_ENV) が無いので、今の端末の環境変数を使う"; fi; \
	cd $(WS);
endef

.PHONY: help build test sim sim-dry real real-dry detector detector-dry show-args check-map

help: ## ターゲットと変数の一覧
	@echo "使い方: make <ターゲット> [変数=値 ...]"
	@echo
	@grep -E '^[a-z-]+:.*## ' $(MAKEFILE_LIST) | awk -F':.*## ' '{printf "  %-13s %s\n", $$1, $$2}'
	@echo
	@echo "変数（今の値）:"
	@echo "  WS=$(WS)"
	@echo "  API_ENV=$(API_ENV)  LOCALIZER=$(LOCALIZER)  API=$(API)  CAMERA=$(CAMERA)  GUI=$(GUI)"
	@echo "  MAP=$(MAP)  PARAMS=$(PARAMS)  VIDEO=$(VIDEO)  ARGS=$(ARGS)"

build: ## このパッケージと raspicat_navigation をビルドする
	set +u; source $(ROS_SETUP); set -u; cd $(WS); \
	colcon build --symlink-install --packages-select vlm_kidnapping_detect raspicat_navigation

test: ## 単体テスト（API には送らない）
	python3 -m pytest -q test/test_belief.py test/test_belief_plot.py test/test_worker_client.py

sim: ## sim：リセットまで動かす（Gazebo の画面は GUI=true が既定）
	$(with_env) $(LAUNCH) robot:=sim gui:=$(GUI) $(COMMON)

sim-dry: ## sim：判定と確率だけ（リセットしない）
	$(with_env) $(LAUNCH) robot:=sim dry_run:=true gui:=$(GUI) $(COMMON)

real: check-map ## 実機：リセットまで動かす（MAP 必須。ドライバ・LiDAR は raspicat 側で起動しておく）
	$(with_env) $(LAUNCH) $(REAL_ARGS) $(COMMON)

real-dry: check-map ## 実機：判定と確率だけ（リセットしない。MAP 必須）
	$(with_env) $(LAUNCH) $(REAL_ARGS) dry_run:=true $(COMMON)

detector: ## 検知の 2 つのノードだけ（sim・実機は別に起動してある前提。実機なら ARGS="use_sim_time:=false"）
	$(with_env) ros2 launch vlm_kidnapping_detect vlm_detector.launch.py $(COMMON)

detector-dry: ## 検知の 2 つのノードだけ、リセットしない
	$(with_env) ros2 launch vlm_kidnapping_detect vlm_detector.launch.py dry_run:=true $(COMMON)

show-args: ## bringup の launch の引数の一覧
	set +u; source $(ROS_SETUP); source $(WS)/install/setup.bash; set -u; $(LAUNCH) --show-args

check-map:
	@if [[ -z "$(MAP)" ]]; then \
	  echo "MAP=<地図の yaml の絶対パス> を付けてください（例: make real-dry MAP=$$HOME/maps/my_map.yaml）"; \
	  exit 1; fi
