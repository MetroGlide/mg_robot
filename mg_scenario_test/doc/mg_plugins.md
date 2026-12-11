# MG 固有の拡張

`profiles/mg01.yaml` の `plugins: [mg_scenario_test.plugins]` で読み込まれ、次を登録します
(実装は `mg_scenario_test/plugins.py` と `mg_scenario_test/monitors.py`)。

## 走行ドライバ `mg_sequencer`

走行を `waypoint_sequencer_node` に委ね、`~/status` を監視して waypoint の通過を判定します。
`goal_started` / `goal_reached` / `goal_failed` の `index` は、waypoint リスト上の位置です (`waypoint_index` 属性に waypoint 自身の index も入ります)。

```yaml
run:
  mg_sequencer:
    namespace: waypoint_sequencer_node   # 既定
    waypoints_file: "{world.waypoints}"  # 省略時は sequencer が配信する ~/waypoints トピックから取得
    start_index: 0                       # ここから走行する
    auto_start: true                     # 下記
    countdown_ms: 0                      # ~/start のカウントダウン
    waypoint_timeout_sec: 300            # waypoint 1 つあたりの sim 秒の上限
    idle_stall_sec: 10                   # IDLE のまま進まない場合に ERROR にするまでの秒数
    hooks:                               # waypoint index ごとのフック
      1:
        before: [ ... ]                  # この waypoint へ向かわせる前に同期実行する action
        after:  [ ... ]                  # 通過後に同期実行する action
        countdown_ms: 3000               # この waypoint 向けの ~/start のカウントダウン
```

`auto_start: true` (既定) の動作:

1. 開始時に `~/stop` → `set_next_waypoint_index(start_index)` (反映を確認) → `~/start`。
2. waypoint を通過した後、sequencer が `wait_trigger` で IDLE になっていたら、`hooks.<n>.before` を実行してから `~/start` を呼ぶ。
3. `~/start` を呼ぶ前に停止要求 (`is_paused`。例: 自己位置監視の止める要求) が出ていれば、解けるまで待つ (シーケンサは要求の間 start を受け付けない)。`waypoint_timeout_sec` 解けなければ失敗。
4. sequencer が IDLE のまま `idle_stall_sec` 進まなければ ERROR (start 忘れの検出)。停止要求で IDLE に留まる間は数えない。

`auto_start: false` にすると、start / index 設定はシナリオ側 (`sequencer_start` など) で行います。

**通過の判定**: 今回の走行で一度でも稼働状態 (ON_STARTING / NAVIGATING / ON_ARRIVING / SUSPENDED) を観測してから、
`current_index` が waypoint の index を超えた時点で通過とします (前回の走行の古い status で誤判定しないため)。
sequencer が `ERROR` になったら FAILED です。

## action

| 型 | パラメータ | 内容 |
|---|---|---|
| `sequencer_start` | `countdown_ms`=0, `namespace` | `~/start` を呼ぶ |
| `sequencer_set_index` | `index`, `namespace` | 次に向かう waypoint index を設定 (IDLE / SUSPENDED 時のみ有効。反映を確認し、されなければ ERROR) |
| `sequencer_stop` | `namespace` | `~/stop` を呼ぶ |
| `sequencer_pause` | `active`, `requester_id`=scenario_test, `namespace` | 一時停止を要求 (`active: true`) / 解除 (`false`)。Named Pause Slot (`~/pause_request`) |

## trigger

| 型 | パラメータ | 成立条件 |
|---|---|---|
| `sequencer_state` | `state`, `index`=省略可, `namespace` | sequencer の状態が `state` (`IDLE` / `NAVIGATING` / `ON_ARRIVING` / `GOAL_REACHED` / `SUSPENDED` / `ERROR` 等) になった (`index` 指定時は current_index も一致) |
| `localization_ready` | `for_sec`=5.0, `checks`=[] (判定のインスタンスの名前), `topic`=/localization/status | 自己位置監視が `NORMAL` で猶予 (`in_grace`) の外である状態が `for_sec` 続き、`checks` の判定がどれも一度は `UNKNOWN` 以外になった。故障を注入する前に、自己位置監視の起動と GNSS による初期化が済むのを待つのに使う (GNSS は走り出すまで出ないので、`checks: [amcl_gnss]` は走行中に成立する) |

## monitor

| 型 | パラメータ | 判定 |
|---|---|---|
| `collision_monitor_action` | `action` (`STOP` / `SLOWDOWN` / `APPROACH`), `expect`=occurs (`occurs`/`never`), `topic`=/collision_monitor_state | `nav2_msgs/CollisionMonitorState` (`nav2_pkg/nav2_msgs` の型。新しい collision monitor と一緒に取り込んだもの) で、collision_monitor がその action を発動した回数から判定 |
| `localization_state` | `state` (`NORMAL` / `SUSPECT` / `ISOLATED` / `RECOVERING` / `DEGRADED`), `expect`=occurs (`occurs`/`never`), `ends_in`=省略可 (走行後の最後の状態), `blame`=省略可 (疑わしい情報源の名前), `topic`=/localization/status | 自己位置監視の状態 (`localization_supervisor_msgs/LocalizationStatus`) がその状態になった配信の回数から判定。`blame` を指定すると、疑わしい情報源がそれである配信だけを数える (正しい原因で復旧したか)。`ends_in` を指定すると、最後に受信した状態がそれであること (復旧して戻ったこと) も判定する。自己位置監視ノードを起動するシナリオ (`stack_args` の `localization_monitor: supervisor`) で使う |
| `navigation_activity` | `code` (`mg_msgs/NavigationActivity` の code。例 `paused` / `trigger_wait` / `action` / `recovery` / `obstacle_stop` / `detour_rejected`), `expect`=occurs (`occurs`/`never`), `topic`=/waypoint_sequencer_node/activity | シーケンサの「いまの活動」がその code になった回数から判定。シーケンサ経由の走行 (`mg_sequencer`) でだけ出る (`nav2_goals` は対象外)。走行中の活動は `activity_min_duration_sec` 続いたものだけが出るので、それより短いものは数えられない (止まっている活動はすぐに出る)。code と順位は [mg_waypoint_navigation/doc/architecture.md](../../mg_waypoint_navigation/doc/architecture.md#いまの活動-activity) |
| `localization_outcome` | `deviation_m`=1.0, `deviation_yaw`=0.35, `max_missed_distance_m`=省略, `max_missed_normal_speed_m`=省略, `max_false_hold_sec`=省略, `require_deviation`=false, `sample_sec`=0.2, `topic`=/odom, `status_topic`=/localization/status | 真のずれと自己位置監視の止める要求 (`hold_requested`) の組み合わせで走行を分ける。ずれているのに要求なしで走った距離 (見逃し)、ずれていて要求している時間 (復旧中)、ずれていないのに要求している時間 (誤停止) を出し、上限で判定する。見逃しのうち、減速 (状態の `speed_limit` が正) もなく走った距離と、減速していた時間 (そのうちずれていない時間) も出す。`require_deviation` なら、ずれが一度も起きない試行は ERROR |
| `localization_suspension` | `require_suspended`=true, `require_normal_while_suspended`=true, `require_resume_verified`=true, `topic`=/localization/status | ウェイポイントの `amcl_off`〜`amcl_on` のように推定器を外から止めた区間 (状態の `suspended_by` が空でない間) の扱いを判定する。止めたことがあるか、止めている間の状態が `NORMAL` のままか、やめた後の照合が `confirmed`・`relocated` で決着したか (やめた時点より新しい `verify_id` の結果) |
| `localization_hold` | `max_total_sec`=省略, `ends_released`=true, `topic`=/localization/status | 自己位置監視が走行を止める要求 (`hold_requested`) を出していた回数と時間の合計を出す。合計が `max_total_sec` を超えたら FAILED。`ends_released` が true なら、走行の終わりに要求が解けていない (止まったまま) ときも FAILED |

## waypoint 形式 `mg`

`mg_waypoint_navigation` の `waypoint.yaml` (version 2.0)。`WaypointsLoader` で読み込み・検証されます。
`nav2_goals` で `waypoints_format: mg` を指定すると、この形式のファイルの姿勢を順に走行します。

**注意**:

- WP の座標へ **直接** 走行すると、シミュレーション上の障害物や地図との差でプランナが経路を作れない場合があります
  (sequencer は通過点として途中で通過判定するため問題になりません)。直接走行するシナリオには
  到達を確認済みのゴール (組み込みの `poses` 形式) を使ってください。
- `reach_tolerance` は到達判定に使われません (`nav2_params.yaml` の `xy_goal_tolerance` が全 waypoint 共通で使われる。
  `mg_waypoint_navigation/doc/waypoint_format.md` 参照)。

## 実機のセンサ故障の注入

コアの `call_set_bool` で、公開制御ノード (例: `amcl_publish_controller_node`) の `~/change_publish_state` を呼べば、
配信の停止・復旧を再現できます。シミュレーションには LiDAR などセンサの公開制御ノードが無いので、センサ自体の故障は再現できません。
