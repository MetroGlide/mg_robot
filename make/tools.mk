##@ ツール (rosbag の解析・可視化・評価。詳細: tools/README.md)
# 共通の引数:
#   BAG=<bag>        解析対象の rosbag (BAG_PATH でも可)。省略時は .env の ROSBAG_FILE
#   OPTS="..."       各スクリプトへの追加オプション
# 出力先の切り替え (既定は rosbag と同じディレクトリ):
#   TO_TOOLS=1       tools/data/ に出力する (OUT_DIR=tools でも可。Git 追跡対象外)
#   OUT_DIR=<dir>    指定ディレクトリに出力する
#   OUT=<file>       指定ファイルパスに出力する

.PHONY: bag-summary bag-plot-gnss bag-plot-gnss-map bag-plot-scans bag-eval-slam bag-gnss-map-offset gnss-map-offset-analyze bag-eval-localization log-events \
        bag-nav-replay bag-eval-nav-replay \
        calib-camera bag-calib-camera bag-eval-depth-ghost

define _resolve_bag_output_opts
$(strip \
  $(if $(OUT),-o "$(OUT)", \
    $(if $(filter 1 true,$(TO_TOOLS)),--output-dir /app/tools/data, \
      $(if $(filter tools,$(OUT_DIR)),--output-dir /app/tools/data, \
        $(if $(OUT_DIR),--output-dir "$(OUT_DIR)",--output-to-bag-dir) \
      ) \
    ) \
  ) \
)
endef

# develop コンテナで、対象 bag (BAG > BAG_PATH > ROSBAG_FILE) を解決してスクリプトを実行する。
# ROS 2 の環境は、コンテナの entrypoint (docker/ros_entrypoint.sh) が読み込む。
#   $(1): bag の解決後・スクリプト実行前に挟むシェルの断片 (空でよい。末尾は && で終える)
#   $(2): 実行するスクリプトと引数 (対象 bag はシェル変数 TARGET_BAG)
define _bag_run
$(COMPOSE) run --rm --no-deps $(if $(BAG),-e BAG="$(BAG)" )$(if $(BAG_PATH),-e BAG_PATH="$(BAG_PATH)" )develop bash -c \
  "TARGET_BAG=\"\$${BAG:-\$${BAG_PATH:-\$$ROSBAG_FILE}}\" && \
   if [ -z \"\$$TARGET_BAG\" ]; then \
     echo 'エラー: 解析対象の rosbag が指定されていません。.env に ROSBAG_FILE を設定するか、BAG=/path/to/bag を指定してください。' >&2; \
     exit 1; \
   fi && \
   $(1)$(2)"
endef

# rosbag の統計サマリー (通信の健全性・GNSS Fix 率と精度・オドメトリ積算距離) を summary.md に出力する。
#   BAG=<bag> / TO_TOOLS=1 / OPTS="--info-only"
bag-summary: ## rosbag の統計サマリーを出力 [BAG TO_TOOLS OPTS]
	$(call _bag_run,,python3 /app/tools/scripts/rosbag_summary.py \"\$$TARGET_BAG\" $(_resolve_bag_output_opts) --all $(OPTS))

# GNSS 軌跡・Fix 状態・精度の可視化。
#   CIRCLES=1        精度円を描く
#   SCALE=<倍率>     精度円の倍率
#   例: make bag-plot-gnss CIRCLES=1 SCALE=5 / make bag-plot-gnss BAG=/path OPTS="--circle-step 1"
bag-plot-gnss: ## GNSS 軌跡・Fix 状態・精度を画像化 [BAG CIRCLES SCALE TO_TOOLS OPTS]
	$(call _bag_run,,python3 /app/tools/scripts/plot_gnss_trajectory.py \"\$$TARGET_BAG\" $(_resolve_bag_output_opts) $(if $(filter 1 true,$(CIRCLES)),--accuracy-circles )$(if $(SCALE),--circle-scale $(SCALE) )$(OPTS))

# MAP_PATH/map_list.txt の地図群と ROSBAG_FILE の GNSS 位置・精度を、
# MAP_PATH/gnss_transform.yaml で map 座標に直して重ね描きする。
#   MAP_LIST=<file>        地図一覧 (既定: $MAP_PATH/map_list.txt)
#   GNSS_TRANSFORM=<file>  GNSS の変換 (既定: $MAP_PATH/gnss_transform.yaml)
#   CIRCLES=1 / SCALE=<倍率> / TO_TOOLS=1
bag-plot-gnss-map: ## 地図群に変換後の GNSS を重ね描き [MAP_LIST GNSS_TRANSFORM CIRCLES SCALE TO_TOOLS]
	$(call _bag_run,MAP_LIST_FILE=\"$(if $(MAP_LIST),$(MAP_LIST),\$$MAP_PATH/map_list.txt)\" && \
	   GNSS_TRANSFORM_FILE=\"$(if $(GNSS_TRANSFORM),$(GNSS_TRANSFORM),\$$MAP_PATH/gnss_transform.yaml)\" && \
	   ,python3 /app/tools/scripts/plot_gnss_trajectory.py \"\$$TARGET_BAG\" --mode map --map-list \"\$$MAP_LIST_FILE\" --gnss-transform \"\$$GNSS_TRANSFORM_FILE\" -o gnss_on_map.png $(_resolve_bag_output_opts) $(if $(filter 1 true,$(CIRCLES)),--accuracy-circles )$(if $(SCALE),--circle-scale $(SCALE) )$(OPTS))

# LiDAR スキャン点群の 2D 画像化。
#   NODES=<範囲>  対象ノード (例: NODES=1:20)
bag-plot-scans: ## LiDAR スキャン点群を 2D 画像化 [BAG NODES TO_TOOLS]
	$(call _bag_run,,python3 /app/tools/scripts/plot_lidar_scans.py \"\$$TARGET_BAG\" $(_resolve_bag_output_opts) $(if $(NODES),--nodes $(NODES) )$(OPTS))

# SLAM 出力 (pose_graph.json / gnss_transform.yaml / map.yaml) を NavPVT と比較して評価する。
#   SLAM_DIR=<dir>  必須。SLAM の出力ディレクトリ
#   例: make bag-eval-slam SLAM_DIR=<dir> TO_TOOLS=1 OPTS="--time-offset 0.2"
bag-eval-slam: ## SLAM 出力を RTK(GNSS) と比較評価 [SLAM_DIR=<dir> BAG TO_TOOLS OPTS]
	$(call _bag_run,if [ -z \"$(SLAM_DIR)\" ]; then \
	     echo 'エラー: SLAM_DIR=<pose_graph.json と gnss_transform.yaml を含むディレクトリ> を指定してください。' >&2; \
	     exit 1; \
	   fi && \
	   ,python3 /app/tools/scripts/eval_slam.py \"\$$TARGET_BAG\" --slam-dir \"$(SLAM_DIR)\" $(_resolve_bag_output_opts) $(OPTS))

# 地図と GNSS (gnss_transform.yaml で変換した座標) の場所ごとのずれを、走行のスキャンを地図に照合して測る。
#   MAPS="<map.yaml> ..."  必須。照合する地図 (区画ごとの測位用の地図)
#   GNSS_TRANSFORM=<yaml>  地図の gnss_transform.yaml (省略時は MAPS の先頭と同じディレクトリ)
#   SLAM_DIR=<dir>         基準の軌跡にする SLAM の出力。省略時は /odom を RTK に当てはめた軌跡 (短い走行向け)
#   例: make bag-gnss-map-offset BAG=<bag> MAPS="<dir>/Region1_jikoichi.yaml <dir>/Region2_jikoichi.yaml" SLAM_DIR=<dir> TO_TOOLS=1
bag-gnss-map-offset: ## 地図と GNSS の場所ごとのずれを測る [MAPS="<yaml> ..." GNSS_TRANSFORM SLAM_DIR BAG TO_TOOLS OPTS]
	$(call _bag_run,if [ -z \"$(MAPS)\" ]; then \
	     echo 'エラー: MAPS=\"<map.yaml> ...\" を指定してください。' >&2; \
	     exit 1; \
	   fi && \
	   ,python3 /app/tools/scripts/measure_gnss_map_offset.py measure \"\$$TARGET_BAG\" --maps $(MAPS) \
	     --gnss-transform \"$(or $(GNSS_TRANSFORM),$(dir $(firstword $(MAPS)))gnss_transform.yaml)\" \
	     $(if $(SLAM_DIR),--slam-dir \"$(SLAM_DIR)\",--odom-fit) $(_resolve_bag_output_opts) $(OPTS))

# bag-gnss-map-offset の出力をまとめ、全体とグループ (waypoint-tool) ごとの剛体に分けて当てはめる。
#   INPUTS="<json> ..."    必須。bag-gnss-map-offset の出力
#   WPTROJ=<file>          waypoint-tool のプロジェクト (グループと区画を読む)。省略可
#   OUT_DIR=<dir>          出力先 (省略時は tools/data/gnss_map)
gnss-map-offset-analyze: ## 地図と GNSS のずれを全体・グループごとに当てはめる [INPUTS="<json> ..." WPTROJ OUT_DIR OPTS]
	$(COMPOSE) run --rm --no-deps develop python3 /app/tools/scripts/measure_gnss_map_offset.py analyze $(INPUTS) \
	  $(if $(WPTROJ),--wptroj "$(WPTROJ)") $(if $(OUT_DIR),--output-dir "$(OUT_DIR)") $(OPTS)

# 自己位置推定 (EKF 融合) の評価。実機のナビ走行 bag、または run_localization_variant.sh の再生出力 bag が対象。
#   GT_DIR=<dir>      真値 (pose_graph.json と gnss_transform.yaml を含む SLAM 出力)。省略可
#   MAP_GT_DIR=<dir>  別走行を評価するとき、地図を作った走行の SLAM 出力
#   FAULTS=<file>     注入した故障の定義 (faults.yaml)
#   例: make bag-eval-localization BAG=<bag> GT_DIR=<slam_dir> MAP_GT_DIR=<map_slam_dir> FAULTS=<faults.yaml>
bag-eval-localization: ## 自己位置推定 (EKF 融合) を評価 [BAG GT_DIR MAP_GT_DIR FAULTS TO_TOOLS]
	$(call _bag_run,,python3 /app/tools/scripts/eval_localization.py \"\$$TARGET_BAG\" $(if $(GT_DIR),--gt-dir \"$(GT_DIR)\" )$(if $(MAP_GT_DIR),--map-gt-dir \"$(MAP_GT_DIR)\" )$(if $(FAULTS),--faults \"$(FAULTS)\" )$(_resolve_bag_output_opts) $(OPTS))

# 実機の rosbag の区間を再生し、ナビゲーションをオープンループで動かして記録する (tools/doc/nav_replay.md)。
#   BAG=<bag>              必須。実機の rosbag
#   START=<秒|ISO 8601>    必須。再生の始まり (bag の先頭からの経過秒か、タイムゾーンつきの時刻)
#   DURATION=<秒>          必須。再生する長さ
#   PLANNING_MAP=<yaml>    必須。その区間の計画用地図 (コンテナ内のパス)
#   WAYPOINT=<yaml>        必須。走行で使った waypoint.yaml
#   OUT=<dir>              必須。出力先 (コンテナ内のパス。存在しないこと)
#   NAV2_PARAMS=<yaml>     差し替える nav2_params.yaml / LASER_FILTER=<yaml> 差し替える LiDAR の前処理の設定
#   RATE=<倍率> / EVENTS=<csv>
bag-nav-replay: ## rosbag でナビゲーションを再生する [BAG START DURATION PLANNING_MAP WAYPOINT OUT NAV2_PARAMS LASER_FILTER RATE]
	@if [ -z "$(BAG)" ] || [ -z "$(START)" ] || [ -z "$(DURATION)" ] || [ -z "$(PLANNING_MAP)" ] || [ -z "$(WAYPOINT)" ] || [ -z "$(OUT)" ]; then \
	  echo 'エラー: BAG START DURATION PLANNING_MAP WAYPOINT OUT を指定してください (tools/doc/nav_replay.md)' >&2; exit 1; fi
	$(COMPOSE) run --rm --no-deps -e BAG="$(BAG)" -e START="$(START)" -e DURATION="$(DURATION)" \
	  -e PLANNING_MAP="$(PLANNING_MAP)" -e WAYPOINT_YAML="$(WAYPOINT)" -e OUT_DIR="$(OUT)" \
	  $(if $(NAV2_PARAMS),-e NAV2_PARAMS="$(NAV2_PARAMS)" )$(if $(LASER_FILTER),-e LASER_FILTER="$(LASER_FILTER)" )$(if $(RATE),-e RATE="$(RATE)" )$(if $(EVENTS),-e EVENTS_CSV="$(EVENTS)" )\
	  develop bash /app/tools/scripts/nav_replay.sh

# ナビの再生の結果を、実機の記録と比べる (tools/doc/nav_replay.md)。
#   BAG=<bag>                     必須。元の rosbag
#   REPLAYS="<名前>=<dir> ..."    必須。再生の出力 (コンテナ内のパス。並べると変種どうしも比べる)
#   OUT_DIR=<dir>                 出力先 (既定: 最初の再生の出力)
bag-eval-nav-replay: ## ナビの再生の結果を実機と比べる [BAG REPLAYS OUT_DIR OPTS]
	@if [ -z "$(BAG)" ] || [ -z "$(REPLAYS)" ]; then \
	  echo 'エラー: BAG と REPLAYS を指定してください (tools/doc/nav_replay.md)' >&2; exit 1; fi
	$(COMPOSE) run --rm --no-deps develop python3 /app/tools/scripts/eval_nav_replay.py "$(BAG)" $(REPLAYS) \
	  $(if $(OUT_DIR),--output-dir "$(OUT_DIR)" )$(OPTS)

# イベントログ (evt=...) を、時刻順の表にする (doc/monitoring.md)。
#   LOGS=<dir...>   ログのディレクトリ (develop コンテナ内のパス。make log-collector のログと make logs-export のログ)。
#                   LOGS も BAG も省略すると /root/ros2_data/logs (ホストの ~/ros2_data/logs)
#   BAG=<bag>       rosbag の /events と /rosout も読む (LOGS を省略すると、bag だけ)
#   SINCE / UNTIL   この時刻の範囲 (ISO 8601。タイムゾーンが無ければ UTC)
#   LEVEL=WARN      このレベル以上
#   DOMAIN="a b"    ドメイン (例: DOMAIN="driver watchdog")
#   SERVICE="a b"   ソース (サービス名、bag)
#   TZ=+09:00       表示のタイムゾーン (UTC、+09:00、Asia/Tokyo。既定: コンテナのローカル=UTC)
#   FORMAT=md|csv   出力形式 (既定: md)
#   OUT=<file>      出力先 (コンテナ内のパス。例: OUT=/app/tools/data/events.md)
log-events: ## イベントログを時刻順の表にする [LOGS BAG SINCE UNTIL LEVEL DOMAIN SERVICE TZ FORMAT OUT]
	$(COMPOSE) run --rm --no-deps develop python3 /app/tools/scripts/event_timeline.py \
	  $(if $(LOGS),--logs $(LOGS) )$(if $(BAG),--bag "$(BAG)" )$(if $(SINCE),--since "$(SINCE)" )$(if $(UNTIL),--until "$(UNTIL)" ) \
	  $(if $(LEVEL),--level $(LEVEL) )$(if $(DOMAIN),--domain $(DOMAIN) )$(if $(SERVICE),--service $(SERVICE) ) \
	  $(if $(TZ),--tz "$(TZ)" )$(if $(FORMAT),--format $(FORMAT) )$(if $(OUT),-o "$(OUT)" )

# 深度カメラで見た地面から、カメラの取り付け (URDF の関節の roll・pitch・z) を推定してコンソールに出す
# (mg_drivers/doc/realsense.md)。URDF は書き換えない。
# 実機で、平らな床に止め、カメラのドライバ (navigation など) が動いている状態で実行する。
# ナビゲーションと同じイメージの使い捨てコンテナ (ホストのネットワーク) で動かす。
#   DURATION=<秒>  集める秒数 (既定 10)
#   WATCH=<秒>     この間隔で推定を出し続ける (取り付けを直しながら見る。Ctrl+C で終了)
#   例: make calib-camera / make calib-camera WATCH=2 / make calib-camera OPTS="--x-range 0.6 1.8"
calib-camera: ## カメラの取り付け角度を現地で推定 [DURATION WATCH OPTS]
	$(COMPOSE) run --rm --no-deps navigation python3 /app/tools/scripts/calib_camera_ground.py \
	  $(if $(DURATION),--duration $(DURATION) )$(if $(WATCH),--watch $(WATCH) )$(OPTS)

# bag の停止区間の深度から、カメラの取り付けを推定する (calib-camera と同じ計算)。
#   例: make bag-calib-camera BAG=<bag> OPTS="--start 100 --end 400"
bag-calib-camera: ## bag からカメラの取り付け角度を推定 [BAG OPTS]
	$(call _bag_run,,python3 /app/tools/scripts/calib_camera_ground.py --bag \"\$$TARGET_BAG\" $(OPTS))

# 深度カメラの障害物検出から、誤対応らしい検出 (一過性の検出・浮いた塊) の傾向を数える
# (mg_drivers/doc/realsense.md)。カメラ設定を変えた記録どうしや、校正の前後を比べる。
# 集計 (depth_ghost.md) と、浮いた塊の切り抜き (depth_ghost_crops.png) を出す。
#   例: make bag-eval-depth-ghost BAG=<bag> TO_TOOLS=1 OPTS="--start 100 --end 400"
bag-eval-depth-ghost: ## 深度の誤対応らしい検出を数える [BAG TO_TOOLS OPTS]
	$(call _bag_run,,python3 /app/tools/scripts/eval_depth_ghost.py \"\$$TARGET_BAG\" $(_resolve_bag_output_opts) $(OPTS))
