# mg_slam

slam_toolbox による 2D SLAM の launch と設定、地図のプレビュー、rosbag の収録。

> **GNSS 拘束付きの SLAM は、[slam_gnss_2d](../slam_gnss_2d/README.md) (C++)。** このパッケージは slam_toolbox 版と、保存済みの SLAM の出力のプレビューを持つ。

## launch

| ファイル | 内容 | compose サービス |
| :--- | :--- | :--- |
| `bringup_slam_toolbox.launch.py` | slam_toolbox (オンラインの同期モード) と `map_saver`、軌跡の配信、RViz2、rosbag の収録 | `slam` (`mg_bringup` の `bringup_slam_toolbox.launch.py` 経由) |
| `map_preview.launch.py` | 保存済みの SLAM の出力 (地図・アンカー・ポーズグラフ) を配信して、見る (引数: `slam_map_dir`) | `map-preview` |
| `record_bag.launch.py` | rosbag の収録 (`mg_utils` の同名の launch とは別のファイル) | なし |

### bringup_slam_toolbox.launch.py

| 引数 | 内容 |
| :--- | :--- |
| `slam_toolbox_params_file` | slam_toolbox のパラメータ |
| `simulation` | `use_sim_time` |
| `log_level` | ログのレベル |
| `rviz` | RViz2 の起動 |
| `rviz_param` | RViz2 の設定ファイル (`rviz/` の名前) |
| `record_bag` | rosbag の収録 (`mg_utils` の `record_bag.launch.py`。`ROSBAG_PATH` が必須) |

起動するもの: slam_toolbox (`slam_toolbox` パッケージの launch を include)、`map_saver_server` (Nav2、ライフサイクルで管理)、`actual_path_publisher.py` (`actual_path`: TF から作った実際の軌跡)、RViz2 (任意)。
センサのドライバは、`mg_bringup` の `bringup_slam_toolbox.launch.py` が、先に起動する ([mg_bringup](../mg_bringup/README.md))。

## 使い方

### slam_toolbox で地図を作る

```bash
make slam                       # ドライバ + slam_toolbox。RViz2 は起動しない
make rviz2-slam                 # (別端末) RViz2
```

slam_toolbox の RViz2 プラグインで、地図の保存や、ループクロージャの操作ができる ([doc/slam_toolbox.md](./doc/slam_toolbox.md))。
`record_bag:=true` を付けると、`ROSBAG_PATH` の下に、`<YYYYMMDD>_bag/<接頭辞><番号>` の bag を収録する。

```bash
make slam OPTS="record_bag:=true"
```

収録するトピックは `params/record_topic_list.txt`。GNSS を使うときは、`/gps/fix` または `/navpvt` が必要。
手動の収録は、`tools/scripts/record.sh` ([tools の README](../tools/README.md))。

### 保存済みの地図のプレビュー

make ターゲットはない。compose のサービス `map-preview` を使う。

```bash
SLAM_MAP_DIR=/root/ros2_data/slam_maps/<地図名> docker compose up map-preview
```

`SLAM_MAP_DIR` に、`map.yaml`・`gnss_transform.yaml`・`pose_graph.json` がある SLAM の出力を指定すると、`map_server`、`anchor_publisher`、`pose_graph_preview` が起動し、RViz2 や Web UI で見られる。
`pose_graph_preview` は、`pose_graph.json` のポーズグラフを `mg_msgs` の `PoseGraphDiff` (トピック) と `GetPoseGraph` (サービス) で出す。`anchor_publisher` は、`gnss_transform.yaml` のアンカーを `NavSatFix` で出す。
Web UI の地図の管理 (`mg_system_manager` の `/maps`) が、このサービスを起動する。

## slam_toolbox の設定

`params/slam_toolbox.yaml` の要点。

| 項目 | 内容 (値は `params/slam_toolbox.yaml` が正) |
| :--- | :--- |
| ソルバ | Ceres (`SPARSE_NORMAL_CHOLESKY`、`SCHUR_JACOBI`、`LEVENBERG_MARQUARDT`) |
| モード | `mapping` (`enable_interactive_mode: true`) |
| フレーム | `odom` / `map` / `base_footprint`、スキャンは `/scan_top_lidar` |
| 地図 | 解像度、`max_laser_range`、`map_update_interval` |
| キーフレーム | `minimum_travel_distance`、`minimum_travel_heading` |
| ループクロージャ | `loop_search_maximum_distance`、`loop_match_minimum_chain_size` |

内部のアルゴリズムと、パラメータの意味は、[doc/slam_toolbox.md](./doc/slam_toolbox.md)。

## 構成

```
launch/    bringup_slam_toolbox / map_preview / record_bag
params/    slam_toolbox.yaml、record_topic_list.txt
rviz/      rviz.rviz (slam_toolbox 用)
scripts/   actual_path_publisher.py、anchor_publisher_node.py・pose_graph_preview_node.py (地図のプレビュー)
doc/       slam_toolbox.md
```

## 依存

`package.xml`: `mg_utils`、`mg_msgs`、`navigation2`、`nav2_bringup`、`slam_toolbox`、`rclpy`、`tf2` 系とメッセージのパッケージ。Python の依存は `requirements.txt`。

## ドキュメント

| ファイル | 内容 |
| :--- | :--- |
| [doc/slam_toolbox.md](./doc/slam_toolbox.md) | slam_toolbox の内部の処理 (Karto、スキャンマッチング、ポーズグラフ、ループクロージャ)、RViz プラグイン、運用のツール |
