# 状態監視とイベントログ

ノードの状態を「どこで判定し、どう出し、どう見るか」の規約。新しい監視やログを足すときは、ここに合わせる。
実装の場所は、状態の監視が [mg_diagnostics](../mg_diagnostics/README.md)、共通のライブラリが [mg_utils](../mg_utils/README.md)、表示が [mg_ui](../mg_ui/README.md)。

## 判定の原則

1. **安全のための停止は、データの経路の中で行う。** `collision_monitor` の `stop_on_timeout` や、モータドライバの E-Stop が担う。診断やイベントは関与しない。
2. **判定は、それを最もよく知るノードが 1 回だけ行う。** 各ノードは、自分が判定したことだけを診断として出す。他のノードの判定を出し直さない。
3. **機能の状態のデータは、型付きのトピックで出す。** `LocalizationStatus`、`SequencerStatus`、`GateState`、`connected`、`emergency_stop`、`navpvt` など。制御と解析ツールは、こちらを使う。走行の「いまの活動」(`NavigationActivity`) は表示用の要約で、シーケンサが 1 か所で判定し、UI は表示するだけにする。制御の入力にはしない。
4. **診断とイベントは観測のための出力で、ノード間の制御の入力にしない。** テストの合否判定、記録、表示に使うのはよい。回復の機能 (watchdog の一時停止と再起動、supervisor) は、診断を集約するノードが止まっても動き続ける。
5. **UI は判定しない。** 色は診断のレベルと system_manager が返す `level` で決め、数値は型付きのトピックから取る。UI が自分で判定してよいのは、通信路が新しいかどうかだけ。
6. **第三者のノードの診断は、判定し直さず、出し直さない。** Nav2、EKF、ublox などは、型付きの出力と診断を両方出している。判定の基準が合わないときは、まずそのノードのパラメータで調整する。調整できないときだけ、自作のノードが型付きの出力から判定し、元の診断は `Other` に回して、ここに記録する。

## 診断 (`/diagnostics`)

標準の `diagnostic_updater` で出し、`diagnostic_aggregator` で `/diagnostics_agg` にまとめる。自作のノードは `diagnostic_msgs/DiagnosticArray` を自前で組み立てない。

| 項目 | 規約 |
| :--- | :--- |
| 状態の名前 | `diagnostic_updater` の既定の形 `<ノード名>: <タスク名>`。名前空間はソースに書かない |
| `hardware_id` | 機器の識別子 (`top_lidar`、`motor_driver`、`gnss` など)。パラメータで与える。機器に対応しないものは `mg-robot`。ロボットのバージョン名 (`mg01` など) はソースに書かない |
| `OK` | 正常 |
| `WARN` | 機能は継続しているが、劣化している |
| `ERROR` | 機能が停止した、または対応が必要 |
| `STALE` | aggregator だけが付ける。発信元は出さない |
| `values` のキー | snake_case。単位は接尾辞で付ける (`hz`、`expected_hz`、`stale_sec`、`h_acc_m`) |
| しきい値 | 判定するノードのパラメータ YAML に置く |

第三者のノードの名前と `hardware_id` はそのまま受け入れ、aggregator の設定 (analyzer) の名前照合で吸収する。

### 集約のパス (UI との契約)

aggregator は、`/Robot` の下を次の区分にまとめる。

| 区分 | 内容 |
| :--- | :--- |
| `/Robot/Drivers` | センサ・モータなどの機器とドライバ |
| `/Robot/Localization` | 自己位置推定 (AMCL、EKF、監視ノード) |
| `/Robot/Navigation` | Nav2、waypoint_sequencer、collision_monitor |
| `/Robot/Mapping` | SLAM |
| `/Robot/System` | PC の資源 |
| `/Robot/Other` | どれにも当てはまらないもの (異常とはしない) |

- 実機のドライバ (`/Robot/Drivers`) は、実機だけで集約する (`simulation:=true` では集約しない)。実機では、必ず出ているはずの診断が欠けると、集約が `STALE` ("Missing") にする。
- 診断が一定時間 (`timeout`) 届かなくなったものも `STALE` になり、上位のグループは `ERROR` になる。
- 常に `WARN` / `ERROR` になる第三者の診断は、`DiscardAnalyzer` で捨てる (生の `/diagnostics` と rosbag には残る)。
- 自作のノードが見るトピックのうち、止まっているのが正常なもの (動いたときだけ出る `amcl_pose`、走行中だけ出る `cmd_vel` など) は、`topic_monitor` の `fault_level: ok` で観測のみにする。値と途絶の時間は診断に出るが、レベルは上げない。使うときは、理由を設定の YAML のコメントに書く。UI の側で除外する仕組みは持たない (UI は判定しない)。

UI が個別に参照する項目のパスは、次に固定する。変えるときは、UI の `diagnosticPaths.ts` と一緒に変える。

| パス | 内容 |
| :--- | :--- |
| `/Robot/Drivers/GNSS` | GNSS の受信状態 |
| `/Robot/Localization/Monitor` | 自己位置推定の監視 (watchdog か supervisor) |
| `/Robot/Navigation/Nav2` | Nav2 の lifecycle (`Nav2 Health`) |
| `/Robot/System/Resources` | CPU とメモリ |

### 第三者ノードの診断

実機の rosbag (`TC2025/20251129`、`/diagnostics` 約 4300 秒分) から確認した名前と挙動。aggregator の設定 (analyzer) は、この名前で照合する。

| 状態の名前 | `hardware_id` | 実際のレベル | 扱い |
| :--- | :--- | :--- | :--- |
| `lifecycle_manager_navigation: Nav2 Health` | `Nav2` | 基本は `OK`。起動中は `ERROR` ("Nav2 is inactive") | `/Navigation/Nav2` に取り込む。起動直後の `ERROR` は、起動の猶予で吸収する |
| `lifecycle_manager_localization: Nav2 Health` | `Nav2` | 同上 | `/Navigation/Nav2` に取り込む |
| `ekf_global_node: odometry/filtered topic status` | `none` | `OK` | `/Localization/EKF` に取り込む |
| `ekf_global_node: Filter diagnostic updater` | `none` | 常に `WARN` (`X_configuration`・`Y_configuration`: 「絶対位置の入力が 2 つ」) | GNSS (`odom0`) と AMCL (`pose0`) の両方で x/y の絶対位置を入れる設計による警告で、設定の問題ではない。aggregator で捨てる。EKF の生存は `odometry/filtered topic status` (周波数) で見る |
| `ublox_gps_node: fix` | `ublox` | 常に `OK` ("3D fix")。RTK の Fixed/Float を区別しない | 受信機の状態として取り込む。測位の品質は別のノードが `navpvt` から判定する |
| `ublox_gps_node: fix topic status` | `ublox` | `WARN` と `ERROR` ("Frequency too low") が常時出る | ublox のパラメータで期待周期を合わせる。合わなければ aggregator で捨てる |
| `ublox_gps_node: TMODE3` | `ublox` | 常に `WARN` ("Not configured") | 基準局モードを使わないので、aggregator で捨てる |

- 捨てる診断も `/diagnostics` (生データ) には残り、rosbag に記録される。
- `ublox_gps_node: fix` は、レベルが測位の品質を表さない。GNSS の測位品質 (RTK Fixed か、`h_acc` が足りているか) は、`navpvt` から判定する小さなノードを `mg_drivers` に置いて出す。

## イベントログ

状態の遷移、アクションの実行、接続の変化など、離散的に起きる出来事を **イベント** として、ノードのロガーに決まった書式で出す。周期的に出る値はイベントにしない。

### 書式 (logfmt)

メッセージの本文を、次の形にする。

```
evt=<domain>.<event> key=value key="空白を含む値" ...
```

```
[INFO] [1760154000.123] [waypoint_sequencer_node]: evt=sequencer.state_changed from=IDLE to=NAVIGATING index=3 total=10 run_id=20261011T103000
```

- 値に空白、`"`、`=` が入るときは、`"` で囲み、中の `"` と `\` を `\` でエスケープする。
- Humble では、子ロガー (`get_child`) の出力が `/rosout` に流れない。イベントかどうかは、ロガー名ではなく本文の先頭の `evt=` で見分ける。
- ログの時刻 (`{time}`) はエポック秒のまま使う。rosbag と docker の時刻と突き合わせるため。
- 1 回の実行に関係するイベントには、`run_id`、`goal_id`、`index` などの関連づけのキーを付ける。

### レベル

| レベル | 使う場面 |
| :--- | :--- |
| `INFO` | 正常なイベント |
| `WARN` | 異常だが、自動で対処している (再接続中、回復を始めた、自動で一時停止した) |
| `ERROR` | 失敗した、または対応が必要 (アクションの失敗、再起動の失敗、あきらめた) |

周期的なログを `INFO` で出さない。出すなら、変化したときだけにするか、`*_THROTTLE` を使う。例外は `ERROR` で出し、トレースバックを付ける。

### ドメインとイベント名

| ドメイン | イベント名 |
| :--- | :--- |
| `sequencer` | `state_changed`、`run_started`、`run_finished`、`paused`、`resumed`、`waypoint_reached`、`manual_goal_finished`、`trigger_accepted`、`trigger_rejected`、`navigation_mode_changed`、`speed_limit_changed`、`distance_reset`、`activity_changed` (「いまの活動」の code の変化と、リカバリーの段階の変化。Web UI の活動の履歴の源。[mg_waypoint_navigation/doc/architecture.md](../mg_waypoint_navigation/doc/architecture.md#いまの活動-activity)) |
| `mmi` | `switch_pressed`、`switch_ignored` (ポートを開いた直後なので捨てた)、`trigger_result`、`trigger_failed` (サービスに届かない)、`stop_result`、`stop_failed` (停止のサービスに届かない) |
| `action` | `started`、`succeeded`、`failed`、`reseed_without_gnss` (GNSS が届かないまま AMCL を撒き直した) |
| `nav` | `goal_sent`、`goal_result`、`through_plan_missing` (通過点の判定に使う経路が届かない)、`speed_limit_changed` (調停した速度の上限)、`detour_rejected`、`detour_accepted` (長すぎる経路の候補を棄却した・採用に戻った)、`path_switch_held`、`path_switch_resolved` (定期の再計画で、別のルートへの切り替えを保留した・保留が終わった。[mg_navigation/doc/bt_plugins.md](../mg_navigation/doc/bt_plugins.md#commitpath))、`keepout_escape` (計画用地図の障害物の縁に入った時点の判定と、縁の帯を下げ始めた・やめた。[mg_navigation/doc/costmap_and_collision.md](../mg_navigation/doc/costmap_and_collision.md#計画用地図の障害物の縁からの脱出-keepout_escape_layer)) |
| `driver` | `connected`、`disconnected`、`reconnect_attempt`、`estop_changed` |
| `watchdog` | `stale`、`recovered`、`restart_requested`、`restart_failed`、`pause_changed`、`pause_exempt_changed` (一時停止の対象から外すソースが変わった) |
| `localization` | `state_changed`、`check_changed`、`residual_changed`、`recovery_candidate`、`reinit_requested`、`reinit_skipped`、`reinit_result`、`external_reinit`、`map_changed`、`lethal`、`profile_changed`、`sensor_set_changed`、`observe_requested`、`gnss_released`、`estimator_suspended`、`estimator_resumed` (以上、自己位置監視)、`initial_pose_verified`、`initial_pose_external`、`initial_pose_external_checked` ([GNSS による初期化](../mg_localization_supervisor/README.md#gnss_amcl_initializer_node))。AMCL 検証ゲートのイベントは [motion_gate.md](../localization_supervisor/doc/motion_gate.md#診断とイベント) |
| `gnss` | `fix_changed` (測位の種類の変化)、`adoption_changed`、`motion_rejected`、`motion_resumed`、`primary_changed` (GNSS ブリッジ。[nav_bridge.md](../slam_gnss_2d/doc/nav_bridge.md)) |
| `gate` | `changed` |
| `health` | `level_changed` (診断のレベルの変化。中継ノードだけが出す) |
| `node` | `started` |

新しいイベントを足すときは、この表に追記する。

### 出し方

- Python は `mg_utils.event_log.EventLog`、C++ は `mg_utils/event_log.hpp` を使う。
- 汎用のパッケージ (`slam_gnss_2d`) は `mg_utils` に依存しないので、この書式を自分で守る。
- 診断のレベルの変化は、各ノードではなく中継ノードが `/diagnostics_agg` から一括でイベントにする。各ノードが出すのは「何が起きたか」の業務イベントだけにする。

## 記録と保存の役割

| 保存先 | 内容 | 使いどころ |
| :--- | :--- | :--- |
| docker ログ | 全コンテナの標準出力・標準エラー | `make logs`、Web UI のログ表示 |
| `~/ros2_data/logs/<サービス>/<日付>.log` | docker ログを常時ホストに書き出したもの | コンテナを削除したあとの調査 |
| `ROS_LOG_DIR` (`~/ros2_data/ros_log`) | ノードごとの ROS のファイルログ | ノード単位の調査 |
| rosbag | `/diagnostics`、`/diagnostics_agg`、`/rosout`、`/events`、型付きの状態トピック | 走行の記録と同期した解析 |
