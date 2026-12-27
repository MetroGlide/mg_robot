# mg_bringup

SLAM とナビゲーションを起動する、トップレベルの launch 群。ドライバ・URDF・自己位置推定・Nav2・SLAM の launch を束ねるだけで、ノードやパラメータは持たない。
compose のサービス (`make slam`、`make navigation` など) は、ここの launch を起動する ([doc/commands.md](../doc/commands.md))。

## launch

| ファイル | 起動するもの | compose サービス |
| :--- | :--- | :--- |
| `launch/common/bringup_common.launch.py` | `mg_drivers/bringup`、`mg_description/bringup`、`mg_diagnostics/monitoring` (センサ・前処理・URDF・状態監視) | - (下の launch が include) |
| `launch/navigation/bringup_navigation.launch.py` | 上の common、EKF (`ekf_global_node`)、`slam_gnss_nav_bridge`、`mg_navigation/bringup` (自己位置推定・Nav2・ウェイポイントシーケンサ) | `navigation` |
| `launch/slam/bringup_slam_toolbox.launch.py` | common、任意で EKF と `navsat_transform`、`mg_slam/bringup_slam_toolbox` | `slam` |
| `launch/slam/bringup_slam_gnss_2d.launch.py` | common と `slam_gnss_2d/bringup_slam_gnss_2d` | なし |
| `launch/slam/offline_slam_gnss_2d.launch.py` | `mg_description`、`mg_drivers/bringup_postprocess`、`slam_offline_node` (rosbag の再処理) | `offline-slam-gnss-2d` |

`slam-gnss-2d` のサービスは、この package ではなく `slam_gnss_2d` の launch を直接起動する (SLAM ノードのみ)。

階層は [doc/system_architecture.md](../doc/system_architecture.md#launch-の階層) を参照。

## 起動引数

引数の既定に環境変数 (`SIMULATION`、`USE_RVIZ`、`MAP_PATH`、`WAYPOINT_PATH`) を使うものがある ([doc/environment.md](../doc/environment.md))。
`OPTS` で渡す: `make navigation OPTS="use_ekf:=false global_planner:=smac_lattice"`。
引数の一覧と説明は `ros2 launch mg_bringup <ファイル> -s` でも確認できる。ここには名前と意味だけを書く (既定値は launch が正)。

### bringup_common

| 引数 | 内容 |
| :--- | :--- |
| `simulation` | `true` でセンサのドライバを起動しない |
| `drive` | モータドライバを起動するか ([注意](#注意)) |
| `use_odom` / `use_odom_tf` | ホイールオドメトリ / `odom→base_footprint` の TF |
| `use_lidar` / `use_gps` / `use_realsense` | 各センサ |
| `use_odom_corrector` | ホイールオドメトリの補正ノード |
| `odom_corrector_params_file` | `mg_drivers/params` のファイル名または絶対パス |
| `use_monitoring` | 状態監視 ([mg_diagnostics](../mg_diagnostics/README.md)) を起動するか |
| `analyzers`、`use_topic_monitor`、`topic_monitor_params` | 状態監視の launch に渡す、同じ名前の引数 |

### bringup_navigation

`bringup_common` の `simulation`・`use_odom`・`use_lidar`・`use_gps`・`use_realsense`・`use_odom_corrector`・`odom_corrector_params_file` に加えて、次の引数がある。

| 引数 | 内容 |
| :--- | :--- |
| `map_path` | 測位用の地図 |
| `planning_map_path` | 計画用の地図 |
| `waypoints_load_path` | ウェイポイントのファイル |
| `rviz` | RViz2 を起動するか |
| `record_bag` | rosbag を収録するか |
| `global_planner` | グローバルプランナ (`navfn` / `smac_lattice`) |
| `use_ekf` | EKF を起動するか |
| `ekf_params_file` | `mg_drivers/params` のファイル名または絶対パス |
| `ekf_odom_topic` | EKF の出力トピック |
| `use_navigation` | `false` で自己位置推定だけを起動する (rosbag の再生評価用) |
| `use_gnss_amcl_initializer` | GNSS から AMCL の初期姿勢を与えるノード |
| `localization_config` | 自己位置推定の構成 (`legacy` / `observe` / `supervised`。既定は環境変数 `LOCALIZATION_CONFIG`、なければ `supervised`)。監視・自己位置監視の並走・ AMCL 検証ゲート・プリセット・プロファイルの引数は、空なら構成の値 ([localization.md](../mg_navigation/doc/localization.md#自己位置推定の構成)) |
| `localization_monitor` | 自己位置の監視ノード (`none` / `watchdog` / `supervisor`) |
| `localization_supervisor` | `true` で、監視が `watchdog` のまま、自己位置監視ノードを並行して通知だけで動かす |
| `localization_gate` | 自己位置監視ノードの中で AMCL 検証ゲートを使うか (`true` / `false` / `observe`) |
| `localization_preset` | AMCL と EKF の params に重ねる自己位置推定のプリセット (`none` は重ねない) |
| `supervisor_config` | 自己位置監視の設定ファイル |
| `localization_profile` | 自己位置監視の設定に重ねるプロファイル (`none` は基本設定。監視が `watchdog` のときは `notify_only`) |
| `localization_test_profile` | `localization_profile` の後に重ねるプロファイル (シナリオ試験の故障の注入用。`localization_profile` は環境変数で比べる構成を選ぶのに残す) |
| `nav2_params_file` | Nav2 のパラメータ |
| `use_slam_gnss_bridge` | GNSS ブリッジ (`/odom/gps`) を起動するか |
| `use_mmi` | MMI (操作盤) の物理スイッチで走行を始める `mmi_switch_node` を起動するか (実機のみ。[mg_drivers](../mg_drivers/README.md#mmi-の物理スイッチ-mmi_switch_nodepy)) |
| `bridge_params_file` | GNSS ブリッジのパラメータ |
| `gnss_transform_file` | GNSS を地図の座標に変換するファイル |

`bringup_common` に渡す `drive` は `false` で固定。

### bringup_slam_toolbox

| 引数 | 内容 |
| :--- | :--- |
| `simulation`、`drive`、`use_odom`、`use_lidar`、`use_gps` | `bringup_common` と同じ |
| `rviz` | RViz2 を起動するか |
| `record_bag` | rosbag を収録するか |
| `use_ekf` | EKF と `navsat_transform` を起動するか。`true` のとき、ドライバのオドメトリの TF は出さない |
| `ekf_params_file` | `mg_drivers/params` のファイル名 |
| `navsat_params_file` | 同上 |
| `ekf_odom_topic` | EKF の出力トピック |

### bringup_slam_gnss_2d

| 引数 | 内容 |
| :--- | :--- |
| `simulation`、`drive`、`use_odom`、`use_lidar`、`use_gps` | `bringup_common` と同じ |
| `rviz` | RViz2 を起動するか |
| `rviz_param` | RViz2 の設定ファイル名 |

### offline_slam_gnss_2d

| 引数 | 内容 |
| :--- | :--- |
| `bag_path` | 処理する rosbag |
| `start_time` / `end_time` | 処理する区間 [秒]。bag の開始からの経過時間。`0.0` は先頭 / 末尾 |
| `skip_intermediate_rendering` | 途中の地図描画を止めて、終了時に描く |
| `rviz` | RViz2 を起動するか |
| `rviz_param` | RViz2 の設定ファイル名 |
| `params_file` | SLAM のパラメータ |

## 注意

- `drive` を `true` にしてもしなくても、実機 (`simulation:=false`) ではモータドライバが起動する。`mg_drivers/launch/bringup.launch.py` の条件式が、Python の `and` で書かれているため。
- `navigation` サービスの `map_path` と `planning_map_path` の既定の地図は、launch に固定されている。別の地図を使うときは引数で渡す ([doc/environment.md](../doc/environment.md#地図の指定))。

## 依存

`package.xml` の依存は `mg_utils`・`mg_diagnostics`・`mg_navigation`。launch が実際に include する次のパッケージは、`package.xml` に書かれていない: `mg_drivers`、`mg_description`、`mg_localization_supervisor`、`mg_slam`、`slam_gnss_2d`、`robot_localization`。
