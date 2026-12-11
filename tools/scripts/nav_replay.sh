#!/bin/bash
# 実機の走行の rosbag を再生して、ナビゲーション (コストマップ・計画・RPP・BT) をオープンループで動かす
# (make bag-nav-replay から呼ばれる。コンテナ内で実行する。tools/doc/nav_replay.md)。
# ロボットの姿勢は記録の /tf (map->odom、odom->base) のままで、再生側の指令では動かない。
# 記録と同じセンサ入力で、コストマップ・経路・RPP の衝突の予測・塞がりの判定を見るためのもの。
#
# 必須の環境変数:
#   BAG            実機の rosbag (/tf、/tf_static、/scan_top_lidar、深度の障害物点、/odom、/rosout・/events)
#   WAYPOINT_YAML  走行で使った waypoint.yaml (ゴールの向き)
#   PLANNING_MAP   計画用地図 (再生する区間で使われていたもの。地図の切り替えは再生しない)
#   START          再生の始まり。bag の先頭からの経過秒か、タイムゾーンつきの ISO 8601 の時刻
#   DURATION       再生する長さ [s] (記録の時間)
#   OUT_DIR        出力先 (存在しないこと)
# 任意の環境変数:
#   EVENTS_CSV     イベントログ (make log-events FORMAT=csv)。省略時は bag の /rosout・/events から作る
#   RATE           再生速度 (既定 0.5。開発 PC の負荷で周期が遅れないように遅くする)
#   NAV2_PARAMS    nav2_params.yaml (既定: mg_navigation の params。設定の変種を比べるときに差し替える)
#   LASER_FILTER   LiDAR の前処理の設定 (既定: mg_drivers の top_laser_filter.yaml。記録の当時の設定で比べるときに差し替える)
#   BUILD_PKGS     起動前に増分ビルドするパッケージ (空ならビルドしない)
set -eo pipefail

BUILD_PKGS="${BUILD_PKGS-mg_msgs mg_navigation mg_waypoint_navigation}"
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash

: "${BAG:?}" "${WAYPOINT_YAML:?}" "${PLANNING_MAP:?}" "${START:?}" "${DURATION:?}" "${OUT_DIR:?}"
RATE="${RATE:-0.5}"
NAV2_PARAMS="${NAV2_PARAMS:-/app/mg_navigation/params/nav2_params.yaml}"
LASER_FILTER="${LASER_FILTER:-/app/mg_drivers/params/top_laser_filter.yaml}"
READY_TIMEOUT_SEC=120

if [ -e "$OUT_DIR" ]; then
  echo "エラー: 出力先がすでにあります: $OUT_DIR" >&2
  exit 1
fi
mkdir -p "$OUT_DIR"

START_OFFSET=$(python3 - "$BAG" "$START" <<'EOF'
import sys
sys.path.insert(0, '/app')
from tools.common.bag import load_metadata
from tools.common.nav_replay import resolve_start_offset
meta = load_metadata(sys.argv[1])['rosbag2_bagfile_information']
print(resolve_start_offset(sys.argv[2], meta['starting_time']['nanoseconds_since_epoch'] / 1e9))
EOF
)

if [ -z "${EVENTS_CSV:-}" ]; then
  EVENTS_CSV="$OUT_DIR/events.csv"
  python3 /app/tools/scripts/event_timeline.py --bag "$BAG" --tz UTC --format csv -o "$EVENTS_CSV" \
    > "$OUT_DIR/events.log" 2>&1 || { echo "エラー: イベントログを作れませんでした ($OUT_DIR/events.log)" >&2; exit 1; }
fi

if [ -n "$BUILD_PKGS" ]; then
  echo "[nav_replay] パッケージを増分ビルドします: $BUILD_PKGS"
  (cd /root/ros2_ws && colcon build --symlink-install --packages-select $BUILD_PKGS \
    > "$OUT_DIR/build.log" 2>&1) || { echo "エラー: ビルドに失敗しました。$OUT_DIR/build.log" >&2; exit 1; }
  source /root/ros2_ws/install/setup.bash
fi

# 実機や他のコンテナの ROS 通信と混ざらないよう、ループバックだけで通信する。
# ループバックではマルチキャストが使えず、参加者の番号の上限 (既定 9) がナビのノードの数に足りないので上げる
export CYCLONEDDS_URI='<CycloneDDS><Domain id="any"><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex><Peers><Peer address="localhost"/></Peers></Discovery></Domain></CycloneDDS>'
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((60 + RANDOM % 40))}"

PIDS=()
stop_group() {
  local pid="$1"
  [ -z "$pid" ] && return 0
  kill -INT -- "-$pid" 2>/dev/null || return 0
  for _ in $(seq 1 40); do
    kill -0 -- "-$pid" 2>/dev/null || return 0
    sleep 0.5
  done
  kill -KILL -- "-$pid" 2>/dev/null || true
}
cleanup() {
  local i
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do stop_group "${PIDS[$i]}"; done
}
trap cleanup EXIT

# 使った設定を残す (変種を比べるとき、どの設定の結果かを後から確かめる)
cp "$NAV2_PARAMS" "$OUT_DIR/nav2_params.yaml"
cp "$LASER_FILTER" "$OUT_DIR/top_laser_filter.yaml"
cat > "$OUT_DIR/replay.yaml" <<EOF
bag: $BAG
start_offset_sec: $START_OFFSET
duration_sec: $DURATION
rate: $RATE
planning_map: $PLANNING_MAP
waypoint: $WAYPOINT_YAML
events_csv: $EVENTS_CSV
nav2_params: $NAV2_PARAMS
laser_filter: $LASER_FILTER
EOF

# /tf_static は bag の先頭に 1 回だけあるので、区間の再生とは別に出し続ける
setsid python3 /app/tools/scripts/nav_replay_tf_static.py "$BAG" > "$OUT_DIR/tf_static.log" 2>&1 &
PIDS+=($!)

# 設定ファイルの名前は mg_drivers の params からの相対で解かれるが、絶対パスならそのまま使われる
setsid ros2 launch mg_drivers laser_filters.launch.py simulation:=true top_laser_filter_yaml:="$LASER_FILTER" \
  > "$OUT_DIR/laser_filters.log" 2>&1 &
PIDS+=($!)

setsid ros2 launch mg_navigation navigation_launch.py use_sim_time:=true autostart:=true \
  params_file:="$NAV2_PARAMS" planning_map:="$PLANNING_MAP" global_planner:=smac_lattice \
  > "$OUT_DIR/launch.log" 2>&1 &
PIDS+=($!)

# コストマップの活性化は TF を待つので、再生を先に始める。起動までの分は、評価で除く前置きになる
echo "[nav_replay] 再生を開始します (offset=$START_OFFSET, duration=$DURATION, rate=$RATE)"
limit=$(python3 -c "print(int($DURATION / $RATE) + 5)")
setsid timeout -s INT -k 30 "$limit" ros2 bag play "$BAG" --clock --disable-keyboard-controls \
  --start-offset "$START_OFFSET" -r "$RATE" \
  --topics /tf /scan_top_lidar /obstacle_detection_3d_node/points_obstacle /odom \
  > "$OUT_DIR/play.log" 2>&1 &
PLAY_PID=$!
PIDS+=($PLAY_PID)

waited=0
until grep -q "\[lifecycle_manager_navigation\]: .*Managed nodes are active" "$OUT_DIR/launch.log" 2>/dev/null; do
  sleep 2
  waited=$((waited + 2))
  if [ "$waited" -ge "$READY_TIMEOUT_SEC" ]; then
    echo "エラー: ${READY_TIMEOUT_SEC}秒以内にナビゲーションが起動しませんでした ($OUT_DIR/launch.log)" >&2
    exit 1
  fi
done
echo "[nav_replay] ナビゲーションが起動しました"

setsid python3 /app/tools/scripts/loc_recorder.py -o "$OUT_DIR/output" \
  /rosout /plan /navigation/committed_path /cmd_vel_nav /collision_monitor_state \
  /local_costmap/costmap_raw /local_costmap/published_footprint \
  > "$OUT_DIR/record.log" 2>&1 &
PIDS+=($!)

setsid python3 /app/tools/scripts/nav_replay_goals.py "$EVENTS_CSV" "$WAYPOINT_YAML" \
  > "$OUT_DIR/goals.log" 2>&1 &
PIDS+=($!)

while kill -0 "$PLAY_PID" 2>/dev/null; do sleep 1; done

sleep 3
echo "[nav_replay] 終了しました: $OUT_DIR"
