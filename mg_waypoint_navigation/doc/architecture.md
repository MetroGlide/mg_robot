# mg_waypoint_navigation アーキテクチャ

## 概要

`mg_waypoint_navigation` は MG-01 の自律走行における経路追従を担うパッケージ。
シーケンサの状態は有限状態機械 (FSM) で管理し、経路の計画と追従は Nav2 に任せる。

---

## パッケージ構成

```
mg_waypoint_navigation/
  mg_waypoint_navigation/          # Python ライブラリ
    waypoint.py                    # データモデル v2.0
    map_check.py                   # load_map の地図を map_server が読めるかの、走行前の確認
    waypoint_v1_compat.py          # v1→v2 変換ロジック
    waypoint_sequencer/
      states.py                    # SequencerState enum
      fsm.py                       # WaypointSequencerFSM
      navigator.py                 # WaypointNavigator (Nav2 ラッパー)
      action_executor.py           # ActionExecutor (別スレッド実行)
      progress_monitor.py          # 走行中に位置が進まない時間の計測
      health.py                    # シーケンサの診断の内容
      distance_meter.py            # オドメトリからの走行距離の積算
      speed_limit.py               # ウェイポイントの区間の速度の上限
      estimator_reseed.py          # AMCL の撒き直し (amcl_reseed) が使う、GNSS の届き具合と姿勢
      activity.py                  # 「いまの活動」の合成
      activity_sources.py          # 上の合成に使う入力の保持
      activity_lamps.py            # 活動ごとの状態ランプの意味の読み込みと検査
      bt_progress.py               # BT のログから、リカバリーの段階と経路の塞がりを読む
      costmap_mode.py              # navigation_mode に応じた global_costmap のセンサ障害物層の切り替え
      map_loader.py                # 測位用・計画用の地図の読み込みと、読み込み済みの地図の記録 (~/loaded_maps)
      actions/
        base.py                    # BaseAction
        generic.py                 # GenericServiceAction / GenericPublishAction
        builtins.py                # 組み込みアクション (load_map、amcl_reset、amcl_reseed、wait など)
  scripts/
    waypoint_sequencer_node.py     # メインノード
    waypoint_editor_node.py        # ウェイポイント編集ノード
    migrate_waypoints.py           # v1→v2 変換ツール
    validate_waypoints.py          # 走行前の検証 (make waypoint-validate)
  config/
    activity_lamps.yaml            # 活動ごとの状態ランプの意味
  launch/
    waypoint_sequencer.launch.py
    waypoint_editor.launch.py
  waypoint_tool/                   # waypoint-tool 用のスキーマ・エクスポートテンプレート
    mg_waypoint.schema.json
    mg_waypoint_v2.wpt_template
    mg_gnss_transform.wpt_template
  test/                            # pytest
  behavior_trees/
    mg_navigate_to_pose.xml             # 通常時。FollowPath失敗時にSpin/ClearCostmap/Wait/BackUpのリカバリーを1段階ずつ行い、空けばIsPathClearで中断する
    mg_navigate_to_pose_queue_wait.xml  # queue_waitモード。回避動作なしでWaitのみ（列に詰める動作用）
    mg_navigate_to_pose_keep_moving.xml # keep_movingモード。障害物の前で待たずに迂回し、後退しない（横断歩道など用）
  rviz/
    waypoint_editor.rviz
  doc/
    architecture.md
    waypoint_format.md
```

---

## コンポーネント図

```mermaid
graph TD
    subgraph Requesters["ポーズリクエスタ (複数)"]
        OR["Web UI 等の手動停止\n任意の requester_id"]
    end

    subgraph WSN["WaypointSequencerNode"]
        SVC["~/start (StartSequence)\n~/trigger (TriggerSequence)\n~/stop (Trigger)"]
        SUB["~/set_next_waypoint_index (Int16)\n~/pause_request (PauseRequest)"]
        FSM["WaypointSequencerFSM\nSequencerState\nNamed Pause Slots"]
        NAV["WaypointNavigator\n(Nav2 ActionClient)"]
        EXEC["ActionExecutor\n(別スレッド)"]
        PUB["~/status (SequencerStatus) \n~/waypoints (WaypointList) latched\n~/waypoints_markers (MarkerArray)"]
    end

    Nav2["Nav2 Stack\n(navigate_to_pose)"]

    OR -- "PauseRequest" --> SUB
    SVC --> FSM
    SUB --> FSM
    FSM --> NAV
    FSM --> EXEC
    FSM --> PUB
    NAV <--> Nav2
```

`PauseRequest`は Web UI の手動停止など明示的な一時停止要求のための汎用機構であり、衝突対応はこの経路を使わない（下記「衝突対応」参照）。

---

## 衝突対応

衝突検知から回避までの一連の振る舞いは、`WaypointSequencerFSM`やPauseRequestを経由せず、**Nav2標準機構の組み合わせで`navigate_to_pose`アクション内部に完結する**（旧`mg_navigation/scripts/collision_behavior_node.py`は廃止済み）。

- **急な動的障害物への即時停止**: `mg_navigation`の`collision_monitor`（`nav2_collision_monitor`）が`cmd_vel_nav`→`cmd_vel_collision`に介入し、`PolygonStop`（速度即ゼロ）、`PolygonSlowdown`（減速）、`PolygonApproach`（時間投影による連続減速）で低遅延に止まる・減速する。障害物を主に避けるのは、RPP（`FollowPath`）自身のコストマップベース衝突チェック（`use_collision_detection`）で、`collision_monitor`はその後ろ盾（[衝突の防止](../../mg_navigation/doc/costmap_and_collision.md#衝突の防止-collision_monitor)）。
- **一定時間待つ**: RPPが前方の障害物で止まると、`controller_server`の`failure_tolerance`の間は速度0で待ち、超えると`FollowPath`アクションを失敗させる。`progress_checker`（`movement_time_allowance`）は詰まりの検知で、待っている途中に障害物が去ったときに再開が間に合うよう、`failure_tolerance`より長くしてある（[mg_navigation](../../mg_navigation/doc/architecture.md)）。これらは`controller_server`単一インスタンスの共有設定のため、衝突対応専用ではなく下記`queue_wait`モードのFollowPathにも同じ値が効く点に注意。
- **計画の失敗では止めない**: 定期的な経路の計画が失敗しても、`CommitPath`（`mg_navigation`のBTプラグイン）が直前の経路を保つので、止まるかどうかはRPPの衝突判定で決まる。新しいゴールへの経路がないときだけ、経路を捨ててリカバリーに入る。
- **解消しなければ回避行動**: 上記の失敗をトリガーに、`mg_navigate_to_pose.xml`の`RecoveryNode`のリカバリーが発火する。1回のリカバリーの中で段階（自己位置が信頼できるときだけ、計画用地図の進入禁止の領域にめり込んでいれば領域の外から計画して脱出 → 引き直し → コストマップのクリアと引き直し → 実在の障害物で塞がっているときだけゆっくり短い後退と引き直し → ゆっくり首振りと引き直し → 待機）を`Fallback`で順に試し、引き直した経路が`IsPathBlocked`で塞がっていなければ、その時点で走行に戻る。試行回数は実質無制限で、詰まりは診断`waypoint_sequencer_node: progress`で知らせる。首振り・後退は`behavior_server`が担当し、`collision_monitor`を経由せず`cmd_vel`に直接publishするため、その間の安全性は`behavior_server`自身のローカルコストマップベースの衝突チェックに委ねられる。段階の順序の理由と既知の制約は[README](../README.md#障害物に出会ったときの動き-各-bt-共通の考え方)。
- **まず待つ**: 定期的な再計画の先頭で`IsPathBlocked`（`mg_navigation`のBTプラグイン）が経路の近くの塞がりを調べ、塞がっている間は再計画しない。急に現れた障害物の前では、迂回せずに`failure_tolerance`の間待つ。待ち時間を計画の周期で決めないので、ばらつかない。
- **空いたらすぐ走行へ戻る**: リカバリーの間は`IsPathClear`（`mg_navigation`のBTプラグイン）が、RPPが衝突判定なしで走り出せるかをRPPと同等以上の基準で調べ、塞がっていた経路が空いたら回避行動を中断して走行に戻る。詳細は[README](../README.md#障害物に出会ったときの動き-各-bt-共通の考え方)。
- **列に並ぶ区間（queue_wait）**: `set_navigation_mode`アクションで`navigation_mode`を`queue_wait`に切り替えると、`mg_navigate_to_pose_queue_wait.xml`が使われる。こちらはリトライ無制限・待機のみで回避動作を行わず、列に詰める動作を再現する（前が空けば`IsPathClear`で待機を中断する）。
  同時に、global_costmapのセンサ障害物層（`top_obstacle_layer`・`obstacle_stvl_layer`）を無効にするので、グローバル経路は動的障害物を避けずに引かれる（`static_layer`と`inflation_layer`は有効のまま。local_costmapは変えない）。障害物の手前での停止は`collision_monitor`とRPPの衝突チェックが担う。`normal`に切り替えると層を有効に戻す。自動では戻さないので、列の区間の終わりに`normal`を呼ぶ。
- **止まらずに迂回する区間（keep_moving）**: `set_navigation_mode`で`keep_moving`に切り替えると、`mg_navigate_to_pose_keep_moving.xml`が使われる。上記の「まず待つ」をせず、経路の近くが塞がっていても定期的な再計画を続けて迂回路へ乗る。リカバリーでは後退しない。global_costmapのセンサ障害物層は`normal`と同じく有効にする。横断歩道など、止まって待つことが危険な区間で使う。自動では戻さないので、区間の終わりに`normal`を呼ぶ。切り替えのWPでは到達時のアクションの実行のために一旦止まるので、止まってよい場所（区間の手前と後）に置く（[README](../README.md#障害物に出会ったときの動き-各-bt-共通の考え方)）。

パラメータの詳細は`mg_navigation/params/nav2_params.yaml`のコメントを参照。

---

## FSM 状態遷移図

```mermaid
stateDiagram-v2
    [*] --> IDLE

    IDLE --> ON_STARTING : start() / trigger()
    ON_STARTING --> NAVIGATING : elapsed
    ON_STARTING --> SUSPENDED : pause_request(active=true)
    ON_STARTING --> IDLE : stop()

    NAVIGATING --> NAVIGATING : nav success (次WPへ, actions なし)
    NAVIGATING --> ON_ARRIVING : nav success (actions あり)
    NAVIGATING --> GOAL_REACHED : nav success (最終WP, actions なし)
    NAVIGATING --> IDLE : stop()
    NAVIGATING --> ERROR : nav failure
    NAVIGATING --> SUSPENDED : pause_request(active=true)

    ON_ARRIVING --> NAVIGATING : done (次WPへ)
    ON_ARRIVING --> GOAL_REACHED : done (最終WP)
    ON_ARRIVING --> IDLE : done (wait_trigger) / stop() deferred
    ON_ARRIVING --> SUSPENDED : done (pause スロットあり, 次WPの手前で停止)

    GOAL_REACHED --> ON_STARTING : start() (index=0, pause スロットなし)
    GOAL_REACHED --> IDLE : stop()

    ERROR --> IDLE : stop()

    SUSPENDED --> ON_STARTING : 全スロット解除 (pre=ON_STARTING)
    SUSPENDED --> NAVIGATING : 全スロット解除 (pre=NAVIGATING)
    SUSPENDED --> IDLE : stop()

    note right of SUSPENDED
        pause は一時停止であり、全スロット解除で自動再開する:
        ON_STARTING → 残時間から再開
        NAVIGATING → _current_index のWPへ送信
        (ON_ARRIVING 中の pause は index を進めてから
         SUSPENDED に入るため、次WPへ進む)
    end note

    note right of IDLE
        _current_index が 0 でない場合は
        途中ウェイポイントのトリガー待ち。
        start() / trigger() で _current_index から再開。
        pause スロットが残っている間は start() / trigger() を拒否する。
    end note
```

---

## ROS インターフェース

### WaypointSequencerNode

| 種別    | トピック/サービス名         | 型                               | 説明                                         |
| ------- | --------------------------- | -------------------------------- | -------------------------------------------- |
| Service | `~/start`                   | `mg_msgs/StartSequence`          | IDLE/GOAL_REACHED → ON_STARTING (pause 中は拒否) |
| Service | `~/trigger`                 | `mg_msgs/TriggerSequence`        | 物理ボタンなどからの開始要求。IDLE → ON_STARTING (カウントダウンは `trigger_countdown_ms`)。`~/start` と違い GOAL_REACHED からは始めない。pause 中・手動ゴールの実行中・ウェイポイントなしは拒否。`trigger_accepts_unstarted_idle` が false なら wait_trigger 待ちの IDLE だけ受け付ける。断ったら理由を `message` に返す。受け付けられるかは `~/status` の `trigger_acceptable` に出す (判定は `trigger()` と同じ 1 つ) |
| Service | `~/stop`                    | `std_srvs/Trigger`               | 任意状態 → IDLE (pause スロットも全解除)     |
| Service | `~/reload_waypoints`        | `std_srvs/Trigger`               | IDLE/GOAL_REACHED/ERROR 時のみ有効           |
| Service | `~/navigate_to_pose`        | `mg_msgs/SendGoal`               | BT を指定してゴールを 1 つ送る手動ゴール。`navigation_mode` は `normal` / `queue_wait` (`set_navigation_mode` と同じ BT と、global_costmap のセンサ障害物層の切り替え) か `default` (BT も層も変えず、Nav2 の既定の BT)。IDLE/GOAL_REACHED/ERROR で pause 中でないときだけ受け付ける。実行中は `~/start` を拒否し、`~/stop` でキャンセルする。層の切り替えに失敗したときはゴールを送らない。ゴールの終了時に層は戻さない (戻すのは `normal` で送るか Nav2 の再起動)。`~/navigation_mode` (シーケンスのモード) は変えない |
| Service | `~/load_map`                | `mg_msgs/LoadMaps`               | 測位用・計画用の地図を map_server に読み込ませる (空文字の側は変更しない)。状態によらず実行でき、`load_map` アクションと同じ経路 |
| Service | `~/set_navigation_mode`     | `mg_msgs/SetNavigationMode`      | シーケンスの走行モードを変える (`set_navigation_mode` アクションと同じ BT と global_costmap の層の切り替え)。IDLE/GOAL_REACHED/ERROR/SUSPENDED で、Nav2 のゴールがなく手動ゴールの実行中でないときだけ受け付け、次のゴールから効く。層の切り替えに失敗したらモードは変えない。途中の WP から走り直すときの合わせ込み用 |
| Service | `~/set_speed_limit`         | `mg_msgs/SetSpeedLimit`          | 速度の上限を変える (`set_speed_limit` アクションと同じ経路)。いつでも受け付け、すぐ効く。負の値などは拒否する |
| Service | `~/amcl_reseed`             | `mg_msgs/AmclReseed`             | `amcl_reseed` アクションを、走行中のアクションとは別に今すぐ実行する (Web UI から)。不正な広さは拒否する |
| Service | `~/reset_distance`          | `std_srvs/Trigger`               | 走行距離 (`~/status` の `distance_traveled`) を 0 に戻す。いつでも受け付ける。走行の開始・停止では戻さない |
| Sub     | `~/set_next_waypoint_index` | `std_msgs/Int16`                 | IDLE/SUSPENDED 時のみ有効                    |
| Sub     | `~/pause_request`           | `mg_msgs/PauseRequest`           | Named Pause Slot 制御 (複数ノードから送信可) |
| Pub     | `~/status`                  | `mg_msgs/SequencerStatus`        | パラメータで無効化可                   |
| Pub     | `~/activity`                | `mg_msgs/NavigationActivity`     | 走行の「いまの活動」の要約 (transient_local)。`publish_activity` で無効化可。[いまの活動](#いまの活動-activity) |
| Pub     | `~/waypoints`               | `mg_msgs/WaypointList`           | transient_local latched                      |
| Pub     | `~/waypoints_markers`       | `visualization_msgs/MarkerArray` | RViz 表示                                    |
| Pub     | `~/loaded_maps`             | `mg_msgs/LoadedMaps`             | map_server に読み込ませた地図 (読み込みに成功したものだけを記録)。transient_local latched |
| Pub     | `~/navigation_mode`         | `std_msgs/String`                | 次のゴールで使うモードと BT の JSON (`{"mode": "normal", "behavior_tree": "<ファイル名>"}`)。変化したときだけ。transient_local latched |
| Pub     | `~/speed_limit`             | `std_msgs/Float64`               | ウェイポイントで指定した速度の上限 [m/s] (0 は上限なし)。変化したときだけ。transient_local latched (表示用) |
| Pub     | `speed_limit_topic` (パラメータ) | `nav2_msgs/SpeedLimit`      | ウェイポイントで指定した速度の上限。速度の上限の調停 (`mg_navigation` の `speed_limit_arbiter`) の要求元 `waypoint` へ、変えたときと `speed_limit_period_sec` ごとに出す |
| Pub     | `/diagnostics`              | `diagnostic_msgs/DiagnosticArray` | (`diagnostic_updater`)。`waypoint_sequencer_node: progress`: 走行中でなければ OK (`not navigating`)、走行中に位置が `stall_distance` 以上動かない時間が `stall_warn_sec` 以上なら WARN (`no progress for N s`)。values に `stalled_sec` と `number_of_recoveries` (NavigateToPose のフィードバック)。`waypoint_sequencer_node: waypoints`: ウェイポイントを読み込めない、または `load_map` の地図に不備があれば ERROR ([検証](./waypoint_format.md#検証)) |

### ノードパラメータ

| パラメータ | 型 | 説明 |
| :--- | :--- | :--- |
| `load_path` | string | ウェイポイント YAML パス |
| `publish_waypoint_status` | bool | ステータスパブリッシュ有効/無効 |
| `waypoint_status_freq_hz` | double | ステータスパブリッシュ周波数 |
| `publish_waypoints_list` | bool | ウェイポイントリストパブリッシュ |
| `bt_xml_normal` | string | 通常モードの BT |
| `bt_xml_queue_wait` | string | queue_wait モードの BT |
| `bt_xml_keep_moving` | string | keep_moving モードの BT |
| `plan_topic` | string | 通過点判定に使う経路のトピック。BT の `CommitPath` が採用した経路 (`/navigation/committed_path`) を使う。planner_server の `/plan` は棄却された候補も含むので使わない |
| `initial_localization_map` | string | 起動時に map_server が読み込んでいる測位用地図 (`~/loaded_maps` の初期値。`mg_navigation` の bringup が渡す) |
| `initial_planning_map` | string | 起動時に planning_map_server が読み込んでいる計画用地図 (同上) |
| `plan_goal_match_tolerance` | double | 経路の終点をゴールのものとみなす距離 [m]（NavFn の `tolerance` 以上にする） |
| `check_waypoint_maps` | bool | ウェイポイントを読み込むとき、`load_map` の地図を読めるかを調べるか |
| `stall_distance` | double | 詰まりの検知で、進んだとみなす移動距離 [m] |
| `stall_warn_sec` | double | 位置が進まない時間がこれ以上になったら `/diagnostics` に WARN を出す [s]。`~/activity` の `no_progress` の判定にも使う (判定は 1 つ) |
| `odom_topic` | string | 走行距離の積算に使うオドメトリ。`NAVIGATING` と `ON_ARRIVING` の間の移動だけを足す (一時停止中や手動ゴールの移動は含まない)。地図座標の位置は自己位置の補正で跳ぶので使わない。空にすると購読も積算もしない |
| `speed_limit_topic` | string | ウェイポイントの速度の上限の出し先 (速度の上限の調停の要求元 `waypoint` のトピック) |
| `speed_limit_period_sec` | double | 速度の上限を出し直す周期 [s] (調停が起動し直しても届くように) |
| `trigger_countdown_ms` | int | `~/trigger` で走行を始めるときのカウントダウン [ms]。ボタンを押した人がロボットから離れる時間 |
| `trigger_accepts_unstarted_idle` | bool | `~/trigger` を、wait_trigger 待ちでない IDLE (未開始と `~/stop` の後) でも受け付けるか。受け付けると、止めた位置の続きから走る |
| `publish_activity` | bool | `~/activity` の配信。`false` なら購読もしない |
| `activity_freq_hz` | double | `~/activity` の配信周波数 |
| `activity_collision_state_topic` | string | 障害物での停止・減速の入力。空にするとこの入力は使わない |
| `activity_bt_log_topic` | string | リカバリーの入力。空にするとこの入力は使わない |
| `activity_nav_status_topic` | string | シーケンサを通らないゴール (RViz の 2D Goal Pose など) の検出に使う入力。空にすると、その検出だけ止まる |
| `activity_path_check_topic` | string | 遠回りの棄却の入力 (`mg_msgs/PathCandidateCheck`)。空にするとこの入力は使わない |
| `activity_localization_status_topic` | string | 自己位置監視の状態の入力 (`localization_supervisor_msgs/LocalizationStatus`)。空にするとこの入力は使わない (自己位置の活動を出さない) |
| `activity_localization_timeout_sec` | double | 自己位置監視の状態がこれより古ければ「届いていない」とする [s]。発行側の周期より長くする |
| `activity_min_duration_sec` | double | 新しい活動がこの秒数続いたときだけ採る [s]。`0` なら判定せず全ての変化を出す (調べるとき用) |
| `activity_localization_requesters` | string[] | 一時停止の要求元のうち、自己位置監視のもの (`localization_hold` にする)。送る側の `requester_id` と合わせる |
| `activity_watchdog_requesters` | string[] | 一時停止の要求元のうち、センサの見張りのもの (`watchdog_pause` にする)。送る側の `requester_id` と合わせる |
| `activity_lamps_file` | string | 活動の code ごとの状態ランプの意味の表。空ならパッケージの `config/activity_lamps.yaml` |
| `activity_recovery_step_changes` | bool | リカバリーの段階が変わるたびに、code が同じでも活動の変化として扱う (履歴とイベントに 1 件ずつ残す)。`false` なら code の変化だけ (段階と結果は `detail` にだけ出る)。リカバリーが続いてイベントの中継の履歴を埋めるときに切る |

> 読み込み済みの地図の記録は、`load_map` アクションと `~/load_map` を通した読み込みだけが更新する。
> `/map_server/load_map` などを直接呼んだ場合は記録とずれる。

### いまの活動 (activity)

`~/activity` (`mg_msgs/NavigationActivity`) は、走行が「いま何をしているか」の要約。シーケンサ経由の走行に加えて、シーケンサを通らないゴール (RViz の 2D Goal Pose など) の走行も `external_goal` として出す。表示用で、制御の入力にはしない。判定はここ (`waypoint_sequencer/activity.py` の `compose_activity`、ROS に依存しない純関数) だけで行い、UI は表示するだけにする ([doc/monitoring.md](../../doc/monitoring.md))。

- **入力**: `SequencerStatus` と同じシーケンサの状態 (`current_action`、`waiting_trigger`、`trigger_acceptable`、一時停止の要求元、手動ゴールの有無を含む)、`activity_collision_state_topic` (`nav2_msgs/CollisionMonitorState`)、`activity_bt_log_topic` (`nav2_msgs/BehaviorTreeLog`)、`activity_nav_status_topic` (`action_msgs/GoalStatusArray`、Nav2 のアクションの状態)、`activity_path_check_topic` (`mg_msgs/PathCandidateCheck`、`CommitPath` の遠回りの判定)、`activity_localization_status_topic` (自己位置監視の状態)、位置が進まない時間 (`ProgressMonitor`)。
- **合成の 3 段**: (1) 事実 `derive_facts` が入力から判定に使う事実 (走行中か、一時停止の要求元の種類など) を 1 回だけ作る。(2) 規則 `RULES` が code ごとに当たる条件と活動の作り方を持つ。(3) 順位表 `PRIORITY` の上から、最初に当たった規則を採る。順位を変えるときは `PRIORITY` を並べ替えるだけにする。`PRIORITY` と `RULES` の code が食い違うと、読み込みのときに落ちる。
- **色は効果で決める**: 自己位置の活動は、自己位置監視の状態の名前ではなく、実際の効果 (一時停止の要求元、`speed_limit > 0`、センサ構成) から決める。構成 (`legacy` / `observe` / `supervised`) で状態の名前の意味が違うため。自己位置の活動は走行中だけ出し、止まり続ける活動にはしない。
- **遠回りの棄却**: 判定は `CommitPath` が行い、シーケンサは最新の判定を保持する (採用の判定が届く、または走行中でなくなると消える)。最新の判定が棄却で、かつリカバリー中のときだけ、リカバリーの表示に代えて `detour_rejected` を出す。棄却しても今の経路で走れているときは出さず、停止・進めないの表示も隠さない。棄却している間、定期の再計画は経路の近くが塞がっていると止まるので、判定が届くのはリカバリーの引き直しのときが中心。
- **外部のゴールの判定**: Nav2 のアクションに生きたゴール (ACCEPTED / EXECUTING) があり、シーケンサ自身が送ったゴールが結果の返るまでの間に無く (`WaypointNavigator.has_live_goal`)、その状態が `EXTERNAL_GOAL_HOLD_SEC` 続いたとき。この時間は、シーケンサのゴールの結果とアクションの状態の到着順の差を吸収するためのもの。アクションの状態は変化したときしか届かないので、発行側が居なくなったら最後の値を捨てる。
- **変化の判定**: 合成した活動が `activity_min_duration_sec` 続いたときだけ採る (`ActivityDebouncer`)。活動は code と `variant` (同じ code の中の区別。配信しない) の組で比べる。`variant` を持つのはリカバリーの回と段階だけ (`activity_recovery_step_changes`)。ただし止まっていることを示す活動 (一時停止の 3 つ、`departure_wait`、`action`、`error`、`trigger_wait`、`ready_to_start`。`IMMEDIATE_CODES`) は、短くてもすぐに採る。判定にかかるのは走行中の活動の揺れだけ。採るまでは前の活動を出し続けるので、ランプと履歴は同じ活動を指す。短い揺れ (遷移の途中の一瞬の状態など) は消え、その秒数だけ表示が遅れる。採った code の開始は、新しい code が出始めた時刻にさかのぼる。
- **配信**: `activity_freq_hz` のタイマーからだけ合成する (専用の callback group)。状態が変わってから、最大でタイマーの周期 (と変化の判定の秒数) だけ遅れる。`elapsed_sec` は同じ活動 (code と `variant`) が続いている秒数 (リカバリーでは今の段階の秒数)。
- **記録**: 採った活動が変わるたびに、イベント `sequencer.activity_changed` を出す (`from`・`to`・`text`・`detail`・`index`・`total`、ランプの意味 `lamp_response`・`lamp_motion`、前の活動が続いた秒数 `from_sec`、新しい活動がすでに続いている秒数 `since_sec`)。リカバリーの段階が変わったときは `from` と `to` がどちらも `recovery` になる。Web UI の活動の履歴は、このイベントから作る。`detail` や残り距離の変化だけでは出さない。`activity_min_duration_sec` を `0` にして活動が細かく揺れると、イベントの中継が保つ直近の履歴 (全種類で共有) を、このイベントが占める。リカバリーが長く続くときも、段階ごとに 1 件ずつ増える (`activity_recovery_step_changes` で止められる)。
- **走行モード**: シーケンサのゴール (ウェイポイント・手動) を走行している間は、`navigation_mode` に、そのゴールを送ったときのナビゲーションモード (normal / queue_wait / default) を入れる。それ以外 (シーケンサを通らないゴールを含む) では空。`~/navigation_mode` は次のゴールで使うモードで、手動ゴールのモードは反映しないので、走行中のモードはこちらを見る。活動の変化のイベントにも `navigation_mode` を付ける。
- **`text` は固定の短い説明**で、変わる数値は `index` / `total` / `remaining` で渡す (自己位置の活動の速度の上限などは `detail` に入れる)。健全性は `/diagnostics_agg`。
- **状態ランプの意味**: code ごとに、人がどうすればよいか (`lamp_response`: normal・watch・act・operator・start・none) と、動いているか (`lamp_motion`: moving・waiting・handling) を `config/activity_lamps.yaml` (`activity_lamps_file`) で決め、`~/activity` に入れる。Web UI の状態ランプと MMI の LED1 は、この 2 つから自分の見た目 (色・点灯 / 点滅) を決める。表が活動の code と食い違うと、起動で落ちる。表の全体は `~/activity_lamps` (`mg_msgs/ActivityLampTable`、transient_local) に 1 回出す (Web UI のランプの見方のページが使う)。

優先順位 (`PRIORITY`。上から。最初に当たったもの)。「走行中」は、`NAVIGATING`、手動ゴール中、外部のゴールの走行のこと。外部のゴールは、シーケンサが `SUSPENDED`・`ON_STARTING`・`ON_ARRIVING`・`ERROR` のときは走行に数えない (手動ゴールは `ERROR` でも走行に数える)。

| 条件 | `code` |
| :--- | :--- |
| 一時停止の要求で止まっている (`SUSPENDED`、または `IDLE` で走行中でなく要求が出ている) で、要求元に自己位置監視 (`activity_localization_requesters`) がある | `localization_hold` (`detail` は全部の要求元と、自己位置監視の状態が届いていれば、止めている理由: 状態・状況・異常の検査名・誤差の見込みと余裕・疑わしい情報源・直近の出来事 `last_event`) |
| 同上で、要求元にセンサの見張り (`activity_watchdog_requesters`) がある | `watchdog_pause` (同上) |
| 同上 | `paused` (同上) |
| `ON_STARTING` | `departure_wait` (`remaining` は残り秒数) |
| `ON_ARRIVING` | `action` (`detail` はアクションの type) |
| `ERROR` で走行中でない | `error` |
| 走行中: リカバリー中で、直近の経路の候補を遠回りが長すぎるとして棄却中 | `detour_rejected` (`detail` は経路の長さと上限) |
| 走行中: リカバリー中 | `recovery` (`detail` は回数・段階・これまでの段階の結果。[リカバリーの段階](#リカバリーの段階と結果)) |
| 走行中: collision_monitor が停止、`source_timeout:` | `sensor_timeout_stop` |
| 走行中: collision_monitor が停止 | `obstacle_stop` (`detail` はポリゴン名) |
| 走行中: 位置が `stall_warn_sec` 以上進まない (シーケンサのゴールだけ) | `no_progress` |
| 走行中: 定期の再計画の `IsPathBlocked` (`HoldReplanWhileBlocked`) の直近の結果が「塞がっている」(RPP が障害物の手前で待っている) | `path_blocked_wait` |
| 走行中: 自己位置監視の state が `ISOLATED`・`RECOVERING`・`DEGRADED` | `localization_recovering_drive` (`detail` は状態・状況・異常の検査名・速度の上限・誤差の見込みと余裕・疑わしい情報源) |
| 走行中: 自己位置監視の `speed_limit > 0` | `localization_slowdown` (同上) |
| 走行中: 自己位置監視の state が `SUSPECT` (速度の上限なし) | `localization_suspect_drive` (同上) |
| 走行中: 自己位置監視の `sensor_set` が `no_lidar` | `no_lidar_drive` (同上) |
| 走行中: 自己位置監視の状態が届かない・古い (入力を使う設定のとき) | `localization_unknown` |
| 走行中: collision_monitor が減速 (`slowdown` と `approach`) | `obstacle_slowdown` |
| 外部のゴールを走行中 | `external_goal` |
| 手動ゴールを走行中 | `manual_goal` |
| シーケンサのゴールを走行中 | `navigating` |
| `IDLE` で、走行中でなく、`wait_trigger` で止まっていて、`~/trigger` で走行を始められる (`trigger_acceptable`) | `trigger_wait` |
| `IDLE` で、走行中でなく、`~/trigger` で走行を始められる (`trigger_acceptable`) | `ready_to_start` |
| `GOAL_REACHED` で走行中でない | `goal_reached` |
| 上のどれでもない | `idle` |

開始待ち (`trigger_wait`・`ready_to_start`) は、MMI の LED1 の橙の点滅と同じ `trigger_acceptable` を条件にする。`wait_trigger` で待っていても始められないとき (一時停止の要求があるとき) は、一時停止の活動になる。

活動を足すときは、`activity.py` の code の定数・`RULES`・`PRIORITY`、`mg_msgs/msg/NavigationActivity.msg` の定数、ランプの意味の表 (`config/activity_lamps.yaml`)、Web UI の `ACTIVITY_CODE` (`types/ros.ts`)・文言の補足の表 (`activityText.ts` の `SHOW_DETAIL`・`SHOW_ELAPSED`)、この表を合わせて変える (ランプの意味の表の書き忘れは、起動とテストで落ちる)。

リカバリーは、BT のログで実行中の BT ノード名から決める。名前と文言の表は `activity.py` の `RECOVERY_TEXTS` で、自作の BT の名前 (`SpinLeftAndReplan` など) を先に、Nav2 既定の BT 用の汎用の名前 (`Spin`、`BackUp`、`Wait`) を後に置く。BT の XML を変えたら、この表も合わせる (`test_bt_recovery_names.py` が照合する)。`FollowPath` が動き出したとき、走行中でなくなったときは、リカバリーの記録を消す。

#### リカバリーの段階と結果

BT のログの状態変化を `waypoint_sequencer/bt_progress.py` (`BtProgressTracker`、ROS に依存しない) が順に読み、リカバリーの進み具合と経路の塞がりを保つ。

- **回**: `RecoveryFallback` が RUNNING になるたびに 1 回と数える。同じ走行の対象 (地点の番号・手動ゴール・外部のゴールの組) の間は数え続け、対象が変わったとき、走行中でなくなったときに数え直す。
- **段階**: `RECOVERY_TEXTS` にある名前のうち、ほかの段階が動いていないときに RUNNING になったもの。段階の中の `Spin`・`Wait` などは段階に数えない (段階の外の最後の `Wait` は数える)。
- **段階の結果**: 段階が SUCCESS なら「通れる経路を得た」、途中で止められたら (IDLE) 「中断」。FAILURE なら、その段階の間に FAILURE を返した直近の子ノードの名前を `CHILD_FAILURE_TEXTS` で文言にする (`ComputePathToPose` は計画失敗、`Inverter` は引き直した経路も塞がっている、など)。表にない名前は数えない (`ReactiveFallback` が毎周期評価する `GoalUpdated`・`IsPathClear` の FAILURE を拾わないため)。表にないときの結果は「失敗」。
- **経路の塞がり**: 定期の再計画の `IsPathBlocked` に名前を付け (normal は再計画を止める `HoldReplanWhileBlocked`、keep_moving は止めずに観測だけする `ObservePathBlocked`)、その直近の結果 (IDLE は除く) を保つ。リカバリーに入ったとき、走行中でなくなったときに消す。待ち行列の BT (`mg_navigate_to_pose_queue_wait.xml`) の再計画にはこの判定がないので、`path_blocked_wait` は出ない。
- Nav2 (Humble) のアクションの結果には失敗の種類がないので、結果は「どのノードが失敗したか」までの粒度。BT の XML の名前は、`test_bt_recovery_names.py` が表と照合する (段階の中の子ノード・`RecoveryFallback`・定期の再計画の `IsPathBlocked` の名前)。

**制約**

- シーケンサの再起動直後は、collision_monitor の状態が次に変わるまで「障害物なし」として扱う (変化したときしか配信されない)。
- シーケンサを通らないゴールは `navigate_to_pose` のものだけ (`navigate_through_poses` は対象外)。ゴールを送ってから表示に出るまで少し遅れる。外部のゴールでは、残り距離と `no_progress` は出さない (`ProgressMonitor` はシーケンサのゴール専用)。
- シーケンス走行中に RViz からゴールを送ると、Nav2 がシーケンサのゴールを置き換えるため、シーケンスが失敗しうる (この機能の前からの挙動で、表示は変えていない)。外部のゴールの判定は、シーケンサ自身のゴールが結果を返すまで有効にならない。
- 非常停止 (E-Stop) は入力にしない (Web UI の上部バーが常に表示する。モータードライバへの指令のトピックには、リポジトリの中に発行元がない)。
- 自己位置監視の状態は、構成 `legacy` では `amcl_watchdog_node` が出す (状況・速度の上限は空)。監視のノードが止まると、走行中は `localization_unknown` になる。
- collision_monitor の範囲の外で障害物の手前で待っている間 (コントローラーの待ち) は、`stall_warn_sec` に達するまで `navigating` と表示される。
- `SequencerStatus` にフィールドを足したので、古い rosbag を `ros2 bag play` で再生すると、新しい型の購読側が読めない。
- 合成を別のノードへ移すときは、`SequencerStatus` に `stalled_sec` と `manual_goal_active` を足す (今は出していない)。

### 到達判定

- **停止点** (`is_through_point: false`): Nav2 の goal_checker で判定する。到達半径は `nav2_params.yaml` の `general_goal_checker.xy_goal_tolerance` で全 WP 共通。`reach_tolerance` は使わない（`xy_goal_tolerance` を実行時に変更すると controller が停止する問題があるため）。
- **通過点** (`is_through_point: true`): 次の 3 条件をすべて満たした時点で通過 (`PASSED`) とする。
  1. ゴール送信後に受信した採用済みの経路（`plan_topic`。BT の `CommitPath` が publish）で、終点がゴールから `plan_goal_match_tolerance` 以内のものを採用済み。前のゴールへの経路は使わない。BT に `CommitPath` がないと配信されず、通過点の判定ができない（停止点と同じく Nav2 の到達で終わる）。採用済みの経路が届かないまま一定時間たつと、イベント `nav.through_plan_missing` を WARN で 1 回出す。
  2. 採用した経路に沿った残り距離が `through_tolerance` 以下。最近傍点は前回位置から経路に沿って 2m 先までだけ探す（経路が自分の近くを再び通る形でも、先の区間を誤って選ばない）。
  3. ゴールまでの直線距離が `through_tolerance` 以下。

  Nav2 フィードバックの `distance_remaining` は判定に使わない。BT blackboard の経路はゴールをまたいで残るので、新しいゴールの経路を計画し終えるまで、前の経路で計算した値が返るため。
  goal_checker の `xy_goal_tolerance` 以内に入って Nav2 が成功を返した場合も到達になる。

### 通過後のゴールの扱い（preemption）

- 通過した後も Nav2 のゴールは止めない。FSM がすぐ次の WP へ向かう場合は、同じ BT の次のゴールでそのまま**上書き**する（bt_navigator の preemption）。ロボットは減速・停止せずに走り続ける。上書きされた古いゴールは ABORTED で終わるが、無視する。
- 次のいずれかの場合は `cancel` して止まる: アクション実行（ON_ARRIVING）、最終 WP（GOAL_REACHED）、wait_trigger（IDLE）、pause（SUSPENDED）。
- BT が異なるゴール（navigation_mode の切り替え）は Nav2 が上書きを受け付けない。キャンセル中のゴールも同様。これらの場合は、走っているゴールの終了を待ってから次のゴールを送る。
- 上書き直後にすぐ経路を計画し直すため、両方の BT に `GoalUpdatedController` を入れている（RateController の周期を待つと、一定時間のあいだ古い経路を追従してしまうため）。`mg_navigation/params/nav2_params.yaml` の `plugin_lib_names` に `nav2_goal_updated_controller_bt_node` が必要。

### スレッドモデル

- ノードは `MultiThreadedExecutor` で spin する。Nav2 アクションクライアントとアクション用のサービスクライアントは `ReentrantCallbackGroup` に属する。
- on_reached_actions は `ActionExecutor` の別スレッドで実行する。サービス応答は spin せず `threading.Event` で待つ（ノードは既に executor で spin されているため）。
- `WaypointNavigator` は、FSM から見た論理ゴールと、Nav2 上で実際に走っているゴールを区別して管理する。論理ゴールには世代 ID を振り、キャンセル後や次ゴール送信後に届いた古い応答・結果を無視する。受理前にキャンセルされたゴールは、受理された直後にキャンセルする。

---

## Named Pause Slot 機構

複数のノードが独立して一時停止を要求できる仕組み。

- `pause_slots: Set[str]` — `requester_id` の集合
- スロットが1つでも存在すると SUSPENDED 状態を維持
- 全スロットが解放された時、`_pre_suspend_state` に応じて中断箇所から自動再開
- IDLE / GOAL_REACHED / ERROR 中の pause は状態を変えず、スロットだけ登録する（`start()` は拒否される）
- `stop()` は全スロットを解除する

---

## ON_ARRIVING 中の deferred 処理

アクション実行中に stop/pause が届いた場合:

- stop: `_stop_pending = True` → アクション完了後に IDLE へ
- pause: アクション完了時点で pause スロットが残っていれば、index を次へ進めてから SUSPENDED へ（途中で解除されていれば、そのまま次WPへ進む）。最終WPなら GOAL_REACHED、wait_trigger 付きなら IDLE を優先する
- stop が優先 (両方届いた場合は stop)
- 実行中のアクション自体は中断できない（`wait` やサービス待ちが終わるまで待つ）
