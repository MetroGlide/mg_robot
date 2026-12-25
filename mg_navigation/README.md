# mg_navigation

Nav2 の起動と設定、自己位置推定の launch と、AMCL の監視 (watchdog)。
AMCL の初期化・入/切の調停・自己位置監視ノードは [mg_localization_supervisor](../mg_localization_supervisor/README.md) にあり、`localization_launch.py` から起動する。
`mg_bringup` の `bringup_navigation.launch.py` から `bringup.launch.py` が起動される ([mg_bringup](../mg_bringup/README.md))。

- Nav2 の構成 (ノード、速度指令の経路、コントローラ): [doc/architecture.md](./doc/architecture.md)
- コストマップ、プランナ、衝突の防止 (`collision_monitor`): [doc/costmap_and_collision.md](./doc/costmap_and_collision.md)
- 自己位置推定 (AMCL・GNSS・EKF の融合、監視と復旧): [doc/localization.md](./doc/localization.md)
- RPP (経路追従) のパラメータの意味と調整の考え方: [doc/rpp_tuning.md](./doc/rpp_tuning.md)

## ノード

### Python (`scripts/`、実装は `mg_navigation/`)

| 実行ファイル | 内容 |
| :--- | :--- |
| `amcl_watchdog_node.py` | AMCL の共分散を監視し、大きい状態が続いたら再初期化を要求する (従来の監視) |
| `speed_limit_arbiter_node.py` | 要求元ごとの速度の上限のうち最も小さい値を、controller_server に出す ([下記](#速度の上限の調停-speed_limit_arbiter)) |

### C++

| 実行ファイル | 内容 |
| :--- | :--- |
| `costmap_for_bag_play` | rosbag の再生で、コストマップだけを動かす (`bag_play.launch.py` から起動) |
| `waypoint_navigator_node` | 旧ウェイポイント追従。どの launch からも起動されない ([注意](#注意)) |

### BT プラグイン

`bt_navigator` が読み込む (`params/nav2_params.yaml` の `plugin_lib_names`)。`mg_waypoint_navigation` の BT で使う。使い方と BT 全体の動きは [mg_waypoint_navigation](../mg_waypoint_navigation/README.md#behavior-tree)。

| BT ノード | ライブラリ | 内容 |
| :--- | :--- | :--- |
| `IsPathClear` (Condition) | `mg_is_path_clear_condition_bt_node` | リカバリーの間に、RPP が衝突判定なしで走り出せる状態になったかを判定する。塞がっていた経路が空いたら SUCCESS |
| `IsPathBlocked` (Condition) | `mg_is_path_blocked_condition_bt_node` | 走行中に、経路の近くが塞がっているかを判定する。塞がっていると確定したときだけ SUCCESS。定期的な再計画を止めるゲートに使う |
| `CommitPath` (Action) | `mg_commit_path_action_bt_node` | 計画の結果 (`candidate`) が今のゴールへの経路なら `path` に反映する。計画が失敗しても、今のゴールへの経路があれば保つ。なければ `path` を空にして FAILURE。直線距離に対して長すぎる候補 (極端な逆走・大回り) は、計画の失敗と同じに扱って乗らない。今と別のルートの候補を、出続けるまで保留できる (`switch_hold_time`) |
| `FindFreeStart` (Action) | `mg_find_free_start_action_bt_node` | ロボットが計画用地図の障害物 (進入禁止の領域) にめり込んでいるとき、その領域の外の最も近い位置を `free_start` に出す。めり込んでいない、出られない、判定できないときは FAILURE |
| `VerifyLocalization` (Action) | `mg_verify_localization_action_bt_node` | 自己位置監視に検証要求を出し、今の自己位置を確かめられたら SUCCESS。計画用地図の障害物にめり込んだときの脱出の前に使う |
| `IsLocalizationHealthy` (Condition) | `mg_is_localization_healthy_condition_bt_node` | 自己位置監視の状態 (`/localization/status`) が `NORMAL` で新しければ SUCCESS。疑わしいときの走行側の対処を止めるために使う |

判定の仕様、ポート、ログは [doc/bt_plugins.md](./doc/bt_plugins.md)。

### コストマップのレイヤー

`global_costmap` が読み込む (`params/nav2_params.yaml` の `plugins`。ライブラリ `mg_costmap_plugins`、`costmap_plugins.xml`)。

| レイヤー | 内容 |
| :--- | :--- |
| `KeepoutEscapeLayer` (`keepout_escape_layer`) | 自己位置のずれでロボットの中心が計画用地図の障害物の縁に入ったとき、自己位置監視が跳んでいないと判定していれば、縁の帯を通れる最大のコストに下げ、止まらずに縁から出る経路を引けるようにする ([doc/costmap_and_collision.md](./doc/costmap_and_collision.md#計画用地図の障害物の縁からの脱出-keepout_escape_layer)) |

## 速度の上限の調停 (speed_limit_arbiter)

controller_server の速度の上限 (`speed_limit_topic`、`nav2_msgs/SpeedLimit`) に複数の要求元が直接出すと、互いに上書きする。そこで、要求元ごとのトピック (`<input_prefix>/<要求元>`) で受け、上限のある要求元のうち最も小さい値を出す (`params/speed_limit_arbiter.yaml`。controller_server と同じ `navigation_launch.py` が起動する)。

| 要求元 | 出すもの |
| :--- | :--- |
| `localization` | 自己位置監視の走行制約とセンサ構成の上限 (`mg_localization_supervisor` の出力部 `speed_limit`) |
| `waypoint` | ウェイポイントの `set_speed_limit` と、シーケンサの `~/set_speed_limit` ([mg_waypoint_navigation](../mg_waypoint_navigation/doc/waypoint_format.md)) |

- パラメータは、要求元の名前 `sources`、入力の接頭辞 `input_prefix`、出力 `output_topic` (`nav2_params.yaml` の `speed_limit_topic` と同じにする)、出し直す周期 `period_sec`。要求元を足すときは `sources` に名前を足す。
- 上限は絶対値 [m/s] だけを扱い、0 は上限なし。割合 (`percentage`) の要求は捨てる。
- 変わったときと、一定の周期で出す (controller_server が後から起動しても届くように)。要求元が止まっても、最後の値を保つ (遅い側に倒す)。
- 変わったらイベント `nav.speed_limit_changed` (`limit`、その値を決めた要求元 `holders`)。
- トピックのつながりは `test/test_speed_limit_arbiter.py` が検査する。
- 負荷は、小さなメッセージを受けて比べるだけ。戻し方: ウェイポイントの `set_speed_limit` を書かなければ、自己位置監視の上限だけが今までどおり効く。

## launch

| ファイル | 内容 |
| :--- | :--- |
| `bringup.launch.py` | 下の 3 つを束ねる。RViz2 と rosbag の収録も起動できる |
| `localization_launch.py` | `map_server`、`amcl`、`amcl_publish_controller_node`、`amcl_watchdog_node` (遅れて起動)。調停・初期化・自己位置監視ノードは `mg_localization_supervisor` の `supervisor.launch.py` を include して起動する |
| `navigation_launch.py` | Nav2 のノード ([doc/architecture.md](./doc/architecture.md)) |
| (他パッケージの launch) | `mg_waypoint_navigation/waypoint_sequencer.launch.py` (ウェイポイントシーケンサ) |
| `bag_play.launch.py` | rosbag の再生中に、コストマップを動かして確認する (`costmap_for_bag_play`。引数: `simulation`、`rviz`、`map`、`planning_map`) |
| `record_bag.launch.py` | rosbag の収録。`mg_utils` の同名の launch と別のファイル |
| `waypoint_editor_node.launch.py` | ウェイポイントの編集 (引数: `load_path`、`save_path`)。`mg_waypoint_navigation/waypoint_editor.launch.py` と重複 ([注意](#注意)) |

### bringup.launch.py の引数

`mg_bringup` の `bringup_navigation.launch.py` から伝わる。監視・ゲート・プリセット・プロファイルの既定は `mg_bringup` の構成 (`localization_config`) で決まり、この launch を直接起動したときの既定とは違う。

| 引数 | 内容 |
| :--- | :--- |
| `simulation` | `use_sim_time` |
| `localization_map` | 測位用の地図 (`mg_bringup` から渡される) |
| `planning_map` | 計画用の地図 (同上) |
| `params_file` | Nav2 (AMCL を含む) のパラメータ (`mg_bringup` では `nav2_params_file`) |
| `global_planner` | プランナの選択: `navfn` / `smac_lattice` |
| `use_navigation` | `false` で、`map_server` と AMCL などの自己位置推定だけを起動する (rosbag の再生評価用) |
| `use_waypoints_follower` | ウェイポイントシーケンサの起動 (`use_navigation` も `true` のとき) |
| `waypoints_load_path` | ウェイポイントのファイル |
| `use_gnss_amcl_initializer` | GNSS から AMCL の初期姿勢を与えるノード |
| `localization_monitor` | 自己位置の監視ノード: `none` / `watchdog` / `supervisor` (検知して自動で復旧する) |
| `localization_supervisor` | `true` で、監視が `watchdog` のまま、自己位置監視ノードを並行して通知だけで動かす |
| `localization_gate` | `true` で、自己位置監視ノードの中で AMCL 検証ゲートを使う (監視が `supervisor` のとき。姿勢補正・起動の直後の姿勢も自己位置監視ノードが決め、GNSS による初期化ノードは起動しない)。`observe` は判定と照合だけ (何もしない) |
| `supervisor_config` | 自己位置監視の設定ファイル (既定は `mg_localization_supervisor` の `config/supervision.yaml`) |
| `localization_profile` | 自己位置監視の設定に重ねるプロファイル (空は基本設定。監視が `watchdog` のときは `notify_only`) |
| `localization_preset` | AMCL の params に重ねるプリセット (`params/localization_presets/<名前>.yaml`。空は重ねない) |
| `rviz` | RViz2 の起動 |
| `record_bag` | rosbag の収録 |
| `namespace`、`use_namespace` | 名前空間 |
| `autostart` | ライフサイクルノードの自動起動 |
| `use_composition` | コンポーネントとして起動 (載せるコンテナは、下の launch の `container_name`) |
| `use_respawn` | 落ちたノードの再起動 |
| `log_level` | ログのレベル |

## パラメータ

`params/` のファイル。

| ファイル | 内容 |
| :--- | :--- |
| `nav2_params.yaml` | Nav2 全体と AMCL |
| `planner_smac_lattice.yaml`、`planner_navfn.yaml` | グローバルプランナ (`global_planner` で選ぶ) |
| `speed_limit_arbiter.yaml` | 速度の上限の調停 |
| `localization_presets/*.yaml` | AMCL と EKF の params に重ねる自己位置推定のプリセット ([doc/localization.md](./doc/localization.md#自己位置推定のプリセット)) |
| `costmap_bag_play.yaml` | `bag_play.launch.py` のコストマップ |
| `record_topic_list.txt` | `record_bag:=true` のときに収録するトピック |

## 使い方

```bash
make navigation                               # 自己位置推定 + Nav2 + ウェイポイントシーケンサ
make navigation OPTS="localization_config:=observe global_planner:=smac_lattice"
make rviz2-navigation                         # (別端末) RViz2
```

引数は `OPTS` で渡す。実機とシミュレーションの切り替えは `.env` の `SIMULATION` ([doc/environment.md](../doc/environment.md))。

## 評価

パラメータの変更や復旧の仕組みは、rosbag と SLAM の出力を使って、実機なしに再生で評価できる ([tools の README](../tools/README.md) の `run_localization_variant.sh` と `eval_localization.py`)。

## 注意

- ウェイポイントの機能は `mg_waypoint_navigation` に移っている。このパッケージに残っている `waypoint_navigator_node` (`src/waypoint_navigator.cpp`)、`mg_navigation/waypoint.py`、`launch/waypoint_editor_node.launch.py` は、旧実装の遺物。
- `amcl_watchdog` は、パッケージではなく、`mg_navigation/amcl_watchdog/` のモジュール。以前あった `scripts/amcl_watchdog/README.md` は、[doc/localization.md](./doc/localization.md#amcl_watchdog_node) に統合した。

## テスト

```bash
make test pkg=mg_navigation   # Nav2 のパラメータの整合、watchdog の状態の対応づけ
```

BT プラグインとコストマップのレイヤーの判定 (gtest) は、`make test-cpp` で実行する。

```bash
make test-cpp pkg=mg_navigation
```

## 依存

`mg_localization_supervisor`、`localization_supervisor`、`localization_supervisor_msgs`、`mg_utils`、`mg_waypoint_navigation`、`navigation2`、`nav2_bringup`。BT プラグインは `behaviortree_cpp_v3`、`nav2_behavior_tree`、`nav2_costmap_2d`、`nav2_util`。コストマップのレイヤーは `nav2_costmap_2d`、`pluginlib`、`localization_supervisor_msgs`。コストマップとコリジョンモニタは、リポジトリ内の修正版 ([nav2_pkg](../nav2_pkg/README.md))。

## ドキュメント

| ファイル | 内容 |
| :--- | :--- |
| [doc/localization.md](./doc/localization.md) | 自己位置推定の構成、watchdog による監視 |
| [doc/localization_robustness.md](./doc/localization_robustness.md) | 自己位置推定のロバスト化で、何を確かめ、なぜ今の進め方にしたか (検証の記録) |
| [doc/localization_failure_ledger.md](./doc/localization_failure_ledger.md) | 実機で起きた失敗と評価に使う事象の一覧、完了の基準 |
| [doc/localization_target.md](./doc/localization_target.md) | 自己位置推定の最終形 (一部未実装): ノードの役割、機能 × センサ、起動、BT との受け渡し、センサ構成、例外、構成と戻すルート |
| [doc/architecture.md](./doc/architecture.md) | Nav2 のノード、速度指令の経路、コントローラ、BT、アンカーの規則 |
| [doc/costmap_and_collision.md](./doc/costmap_and_collision.md) | コストマップ (計画用地図の障害物の縁からの脱出を含む)、グローバルプランナ、衝突の防止 (`collision_monitor`) |
| [doc/bt_plugins.md](./doc/bt_plugins.md) | `IsPathClear`・`IsPathBlocked`・`CommitPath`・`FindFreeStart`・`VerifyLocalization`・`IsLocalizationHealthy` の判定とポート |
| [doc/rpp_tuning.md](./doc/rpp_tuning.md) | RPP のパラメータの意味、値の関係、調整の進め方、症状と対処 |
