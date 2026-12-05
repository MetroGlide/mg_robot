# ウェイポイント YAML フォーマット v2.0

## 概要

`mg_waypoint_navigation` で使用するウェイポイントファイルの仕様。
`version: "2.0"` キーで識別される。旧フォーマット(v1)は `load()` で直接は読み込めないため、v2.0 形式への migrate が必要。

---

## v2.0 フォーマット仕様

```yaml
version: "2.0"

# 全ウェイポイントに適用するデフォルト値 (省略可)
defaults:
  reach_tolerance: 0.5       # 現在は到達判定に使われない（下記参照）。停止点の到達半径は nav2_params.yaml の general_goal_checker.xy_goal_tolerance
  through_tolerance: 3.0     # 通過点で、Nav2 の完了を待たずに次へ進む半径 [m]
  is_through_point: true     # true=通過点, false=停止点

waypoints:
  - index: 0
    pose:
      position: {x: 1.0, y: 2.0, z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: 0.707, w: 0.707}
    navigation:               # このウェイポイント固有の設定 (省略=defaults適用)
      is_through_point: false
    on_reached_actions: []    # 到達時アクションリスト (省略可)
```

- `reach_tolerance` は読み込み・保存・配信されるが、到達判定には使われない。`controller_server` の `xy_goal_tolerance` を実行時に書き換えると、controller が速度 0 を出し続けてロボットが走り出さなくなるため（Nav2 Humble で再現）、ゴールごとの設定は廃止した。停止点の到達半径は `nav2_params.yaml` の値が全 WP 共通で適用される。
- `index` は 0 からの連番とする（重複・欠番があると読み込みエラー）。
- `defaults` を省略した場合は `is_through_point: true` / `through_tolerance: 3.0` になる。**最終ウェイポイントや on_reached_actions を持つウェイポイントも、指定しなければ通過点扱い**（3m 手前で到達とみなしてアクションを実行する）になる。その場で止まってほしい地点は `is_through_point: false` を明示すること。
- 次の設定は読み込みを拒否せず、警告ログを出す: 隣り合う WP の間隔が後ろの WP の `through_tolerance` より短い通過点（すぐ通過扱いになる）、on_reached_actions を持つ通過点、最終 WP の通過点。
- 読み込み時に内容を検証する（[検証](#検証)）。

### 検証

シーケンサの起動時と `~/reload_waypoints` で、次を調べる。`make waypoint-validate` は、同じ検証を走行の前に単体で行う。

| 対象 | 誤りの例 | 見つかったとき |
| :--- | :--- | :--- |
| 形式 | `index` の重複・欠番、`pose` の欠落、数値でない座標 | ファイルを拒否する |
| アクション | 未知の `type`、必須フィールドの欠落、import できない型、`request`・`data` のフィールドの名前や型の誤り | ファイルを拒否する |
| `load_map` の地図 | YAML や画像のファイルがない (拡張子 `.yaml` の書き忘れを含む)、必須のキーがない | 読み込む。ログと `/diagnostics` に ERROR を出す |

- 地図の不備があるまま走ると、到達時の `load_map` が失敗し、**前の地図のまま走り続ける**。走行の前に直す。
- 地図は書かれたパスのまま調べる。ロボット用のファイルを開発 PC で調べるときは、`MAP_DIR` に地図のディレクトリを渡す (同じ名前のファイルを調べる)。

```bash
make waypoint-validate
make waypoint-validate WAYPOINT=/root/ros2_data/<dir>/waypoint.yaml MAP_DIR=/root/ros2_data/<dir>
```

- サービスやトピックの相手が起動しているか、経路が通れるかは調べない。

---

## on_reached_actions 型一覧

### type: service — サービス呼び出し

```yaml
- type: service
  service: /amcl_gate_arbiter/waypoint/change_publish_state
  srv_module: std_srvs.srv
  srv_class: SetBool
  request:
    data: false
```

| フィールド   | 型     | 説明                                   |
| ------------ | ------ | -------------------------------------- |
| `service`    | string | サービスパス                           |
| `srv_module` | string | Python モジュール (例: `std_srvs.srv`) |
| `srv_class`  | string | サービス型クラス名 (例: `SetBool`)     |
| `request`    | dict   | リクエストフィールドと値               |

応答に `success` があって false のとき (サービスが拒否したとき) は、失敗として `action.failed` に残る。応答が無いときも失敗になる。どちらも走行は止まらず、次のアクションへ進む。`success` を持たないサービス (`Empty` など) は、呼べれば成功。

#### 例: 自己位置監視のプロファイルを切り替える

区間によって、自己位置監視の判定の組み合わせや自動復旧の有無を変えたいときは、自己位置監視のサービス `set_profile` を `service` で呼ぶ。`profile` が空なら基本設定に戻る (起動時に指定したプロファイルも外れる。起動時の組に戻すときは、その名前を書く)。

```yaml
- type: service
  service: /localization_supervisor_node/set_profile
  srv_module: localization_supervisor_msgs.srv
  srv_class: SetProfile
  request:
    profile: notify_only
```

- プロファイルの名前は、自己位置監視の設定 ([mg_localization_supervisor](../../mg_localization_supervisor/README.md)) で決まる。存在しない名前は拒否され、`action.failed` に残る。
- 切り替えると、自己位置監視は作り直される。状態は NORMAL に戻り、復旧の起点 (アンカー) とスキャンの一致率の基準は捨てられる。止まっているウェイポイントで切り替え、自己位置の復旧中は避ける。
- プロファイルは、走行が終わっても残る。区間の終わりで、空の `profile` に戻す。`amcl_on` と `amcl_off` のように、切り替えた側が戻す責任を持つ。
- 自己位置監視が起動していない (`localization_monitor:=watchdog` など) ときは、サービスがなく、失敗になる。
- AMCL を止める区間 (`amcl_off`〜`amcl_on`) のために切り替える必要はない (下記)。

#### 例: AMCL を止める区間

地図のない所や特徴の少ない所など、AMCL を使わない区間は、入口の WP で AMCL を切り、出口の WP で入れる。

```yaml
- type: service            # 入口 (amcl_off)
  service: /amcl_gate_arbiter/waypoint/change_publish_state
  srv_module: std_srvs.srv
  srv_class: SetBool
  request: {data: false}
```

- 区間の中は、ホイールオドメトリと GNSS で走る。自己位置監視は AMCL の休止として扱い、AMCL とスキャンの判定を外し、照合も補正も復旧もしない ([mg_localization_supervisor](../../mg_localization_supervisor/README.md#amcl-のゲートの調停-amcl_gate_arbiter))。
- 出口で `data: true` を送ると、自己位置監視が地図照合で確かめてから AMCL を戻す。出口の WP は、地図のある側の、スキャンが地図とよく合う (特徴の多い) 所に置く。照合で決まらない間は、ホイールオドメトリと GNSS のまま走りながら照合を続ける。
- 出口が照合では決めにくい所 (環境が日によって変わる、似た形が並ぶ) なら、`data: true` の代わりに [`amcl_reseed`](#type-amcl_reseed--amcl-の撒き直し-区間の出口) を使う (照合を待たずに、今の推定姿勢の周りに AMCL を撒き直して戻す)。
- 入口・出口の WP は、アクションのために一旦止まる。止まってよい所に置く。
- 途中の WP から走り直すとき (`~/set_next_waypoint_index`) は、入口のアクションを通らない。区間の中から走り直すときは、Web UI の「Actions」で AMCL を切ってから始める。

#### 例: 地図と合わない区間を GNSS を主に使って走る

環境が日によって変わり、スキャンが地図と合わない区間は、AMCL を止め、GNSS を主に使って走り、出口で AMCL を撒き直して戻す。出発地点から始まる区間なら、入口のアクションは出発地点の WP (`wait_trigger` の所) に書く。

```yaml
- index: 0                 # 入口 (出発地点)
  on_reached_actions:
    - type: service        # AMCL を止める
      service: /amcl_gate_arbiter/waypoint/change_publish_state
      srv_module: std_srvs.srv
      srv_class: SetBool
      request: {data: false}
    - type: service        # GNSS を主に使う
      service: /slam_gnss_nav_bridge/set_gnss_primary
      srv_module: std_srvs.srv
      srv_class: SetBool
      request: {data: true}
    - type: wait_trigger
...
- index: 3                 # 出口 (スキャンが地図と合い始める所)
  on_reached_actions:
    - type: amcl_reseed    # 撒き直して AMCL を戻し、GNSS を主に使う状態も戻す
      std_xy_m: 2.5
      std_yaw_rad: 0.3
```

- 区間の中は、単独測位も使う ([GNSS を主に使う状態](../../slam_gnss_2d/doc/nav_bridge.md#gnss-を主に使う状態))。通常の採否のままだと、単独測位しか得られない日に GNSS をすべて捨て、オドメトリだけで走って破綻する。
- 撒く広さ (`std_xy_m`・`std_yaw_rad`) は、出口での推定姿勢の誤差の目安 (GNSS を使えていれば、区間の長さによらず GNSS の測位の誤差の程度)。広くしすぎると、似た形の所で誤った候補に収束しやすい。
- 出口で止まったまま、AMCL を収束させたいときは `nomotion_updates` を足す。
- 出口のアクションを通らずに区間を出ても (途中で止めた、走り直した)、AMCL の休止が終わった時点で、自己位置監視が GNSS を主に使う状態を戻す。
- 区間の中の WP から走り直すときは、Web UI の「Actions」で AMCL と GNSS primary を切り替えてから始める (AMCL を OFF、GNSS primary を ON)。出口を手で通すときは、同じ所の「Reseed AMCL here」で `amcl_reseed` と同じ手順を行える (waypoint_sequencer の `~/amcl_reseed`)。
- 地図のない区間でも同じ書き方を使える。地図を切り替えるときは、`load_map` の後に `amcl_reseed` を置く (地図全体に撒く `amcl_reset` より、誤った所に収束しにくい)。

### type: publish — トピックパブリッシュ

```yaml
- type: publish
  topic: /example_topic
  msg_module: std_msgs.msg
  msg_class: String
  data:
    data: "example"
```

| フィールド   | 型     | 説明                                   |
| ------------ | ------ | -------------------------------------- |
| `topic`      | string | トピックパス                           |
| `msg_module` | string | Python モジュール (例: `std_msgs.msg`) |
| `msg_class`  | string | メッセージ型クラス名 (例: `String`)    |
| `data`       | dict   | メッセージフィールドと値               |

### type: load_map — マップロード

```yaml
- type: load_map
  localization: /root/ros2_data/map/area1/localization.yaml
  planning: /root/ros2_data/map/area1/planning.yaml
```

| フィールド     | 型     | 説明                          |
| -------------- | ------ | ----------------------------- |
| `localization` | string | 測位マップ YAML パス (省略可) |
| `planning`     | string | 計画マップ YAML パス (省略可) |

### type: amcl_reset — AMCL リセット

```yaml
- type: amcl_reset
```

`/reinitialize_global_localization` (std_srvs/Empty) を呼び出す (地図全体に粒子を撒く)。

### type: amcl_reseed — AMCL の撒き直し (区間の出口)

```yaml
- type: amcl_reseed
  std_xy_m: 2.5
  std_yaw_rad: 0.3
  nomotion_updates: 0
```

| フィールド         | 型    | 説明                                                                 |
| ------------------ | ----- | -------------------------------------------------------------------- |
| `std_xy_m`         | float | 撒く広さ (位置の標準偏差) [m]。正の値 (省略可)                       |
| `std_yaw_rad`      | float | 撒く向きの広さ (標準偏差) [rad]。正の値 (省略可)                     |
| `nomotion_updates` | int   | 撒き直した後、止まったままで AMCL を更新させる回数 (省略で 0)       |

AMCL を止めた区間の出口で、照合を待たずに、今の推定姿勢 (融合の結果) の周りに AMCL を撒き直して戻す。UI の位置指定と同じ立場で、与える姿勢の誤差を広さで表す。順に次を行う。

1. 自己位置監視の `/localization_supervisor_node/reseed_estimator` に撒き直しを求める (AMCL を止めている間なので予約になる。[motion_gate.md](../../localization_supervisor/doc/motion_gate.md#撒き直して戻す))。自己位置監視 (AMCL 検証ゲート) がない構成では、TF の map→base_footprint の姿勢を、広さを共分散にして `/initialpose` に送る
2. ゲートの調停のウェイポイントの窓口で AMCL を戻す (`amcl_on`)。自己位置監視は、照合の代わりに撒き直して、すぐに AMCL を EKF に戻す
3. GNSS ブリッジの `/slam_gnss_nav_bridge/set_gnss_primary` に `false` を送る (GNSS を主に使う状態を戻す)
4. `nomotion_updates` の回数だけ、AMCL の `/request_nomotion_update` を呼ぶ

- 直前 (例: 10 秒) に GNSS ブリッジの出力 (`/odom/gps`) が届いていなければ、イベント `action.reseed_without_gnss` を出す (オドメトリだけで走ってきたので、推定姿勢の誤差が広さより大きいおそれ)。広さは自動では変えない。
- 撒き直してから地図照合で確かめるまでは、自己位置監視の走行制約が疑義になり、余裕距離の短い所で減速する。

### type: wait — 待機

```yaml
- type: wait
  countdown_ms: 3000
```

| フィールド | 型 | デフォルト | 説明 |
| :--- | :--- | :--- | :--- |
| `countdown_ms` | int | 3000 | 待機時間 [ms] |

### type: wait_trigger — 外部トリガー待ち

```yaml
- type: wait_trigger
```

到達時アクションをすべて実行した後、FSM を IDLE 状態に移行させ外部からの `~/start` サービス呼び出しを待つ。
`~/start` リクエストの `countdown_ms` でカウントダウン後に次のウェイポイントへ進む。
MMI の物理スイッチ (`mmi_switch_node`、[mg_drivers](../../mg_drivers/README.md)) からも `~/trigger` で再開できる。
このときのカウントダウンはシーケンサのパラメータ `trigger_countdown_ms`。

フィールドなし。

### type: set_navigation_mode — ナビゲーションモード切替

```yaml
- type: set_navigation_mode
  mode: queue_wait
```

| フィールド | 型 | デフォルト | 説明 |
| :--- | :--- | :--- | :--- |
| `mode` | string | `normal` | `normal` / `queue_wait` / `keep_moving`。以降のゴールで使う BT と global_costmap の障害物レイヤーを切り替える |

- モードは次の `set_navigation_mode` まで保たれる。区間で使うときは、入口の WP で切り替え、出口の WP で `normal` に戻す (間の WP には書かない)
- アクションを持つ WP では、通過点でも到達時にゴールを取り消してアクションを実行するので、そこで一旦止まる。止まると危険な場所 (横断歩道の上など) には置かない
- 各モードの動きは [architecture](./architecture.md#衝突対応)
- 途中の WP から走り直すときは、入口のアクションを通らない。Web UI (または `~/set_navigation_mode`) で合わせてから始める

### type: set_speed_limit — 速度の上限

```yaml
- type: set_speed_limit
  speed_mps: 0.3
```

| フィールド | 型 | デフォルト | 説明 |
| :--- | :--- | :--- | :--- |
| `speed_mps` | float | (必須) | 経路追従 (RPP) の速度の上限 [m/s]。`0` は上限なし。負の値は読み込みで拒否する |

- 上限は次の `set_speed_limit` まで保たれ、走行の開始・停止でも戻らない (走行モードと同じ)。区間で使うときは、入口の WP で下げ、出口の WP で `0` に戻す
- 自己位置監視の速度の上限 (走行制約・センサ構成) とは、速度の上限の調停 (`mg_navigation` の `speed_limit_arbiter`) で小さい方が効く ([mg_navigation](../../mg_navigation/README.md))
- 効くのは Nav2 の経路追従だけ。リカバリーの後退・首振りと、手動操作は対象外
- 途中の WP から走り直すときは、Web UI (または `~/set_speed_limit`) で合わせてから始める

---

## 実際の設定例

```yaml
version: "2.0"
defaults:
  reach_tolerance: 0.8       # 参考値（到達判定には使われない）
  is_through_point: true

waypoints:
  - index: 0
    pose:
      position: {x: 0.0, y: 0.0, z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    navigation:
      is_through_point: true

  - index: 1
    pose:
      position: {x: 10.0, y: 0.0, z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    navigation:
      is_through_point: false
    on_reached_actions:
      - type: service
        service: /amcl_gate_arbiter/waypoint/change_publish_state
        srv_module: std_srvs.srv
        srv_class: SetBool
        request: {data: false}
      - type: load_map
        localization: /root/ros2_data/map/area2/localization.yaml
        planning: /root/ros2_data/map/area2/planning.yaml
      - type: wait
        countdown_ms: 3000
      - type: amcl_reset
      - type: service
        service: /amcl_gate_arbiter/waypoint/change_publish_state
        srv_module: std_srvs.srv
        srv_class: SetBool
        request: {data: true}

  - index: 2
    pose:
      position: {x: 20.0, y: 5.0, z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: 0.707, w: 0.707}
    on_reached_actions:
      - type: publish
        topic: /example_topic
        msg_module: std_msgs.msg
        msg_class: String
        data: {data: "example"}
```

---

## waypoint-tool での作成

[waypoint-tool](https://github.com/Chu-son/waypoint-tool) を使うと、上記の v2.0 形式を GUI で作成・編集できる。
定義ファイルは [`waypoint_tool/`](../waypoint_tool/) に置いている。

1. waypoint-tool の `Settings > Option Schema` の **Import** から
   [`mg_waypoint.schema.json`](../waypoint_tool/mg_waypoint.schema.json) を読み込む。
   `navigation`（`is_through_point` / `through_tolerance`）と `on_reached_actions`
   （本ドキュメントの8種類のアクション）が Inspector に入力フォームとして現れる。
2. `Settings > Export Templates` の **Import** から
   [`mg_waypoint_v2.wpt_template`](../waypoint_tool/mg_waypoint_v2.wpt_template) を読み込む。
   エクスポート時にこのテンプレートを選ぶと、本ドキュメントの v2.0 形式で YAML が出力される。
3. `index` は 0 からの連番である必要があるため、エクスポート設定の Index Start は `0` にする。
4. `Settings > General` の **Export Integers as Float** はオン（既定）のままにする。`z` などの float 型に整数 (`0`) を書くと mg 側が読み込めないため。

既存の `waypoint.yaml` を waypoint-tool に読み込み直す（インポートする）場合は、`File > Import Waypoints...`
で次のように対応付ける。

| フィールド | パス |
| --- | --- |
| Items Path | `waypoints` |
| X / Y / Z | `pose.position.x` / `pose.position.y` / `pose.position.z` |
| Qx / Qy / Qz / Qw | `pose.orientation.x` / `pose.orientation.y` / `pose.orientation.z` / `pose.orientation.w` |
| Options Path | (空のまま。ウェイポイントのルートを直接見せる) |

### GNSS 変換 (gnss_transform.yaml) の出力

背景地図で位置合わせしたプロジェクトからは、GNSS ブリッジ (`slam_gnss_2d` の `slam_gnss_nav_bridge_node`) が読む
`gnss_transform.yaml` も出力できる。[`mg_gnss_transform.wpt_template`](../waypoint_tool/mg_gnss_transform.wpt_template)
を `Settings > Export Templates` の **Import** から読み込み、エクスポートプロファイルの項目に追加する
（ウェイポイント用のテンプレートと並べて出力できる）。

- マップ原点の緯度経度・UTM を `anchor` / `anchor_utm` に、位置合わせの回転を `map_rotation_rad` に書く。
  `map_rotation_rad` は、ブリッジが GNSS を地図座標へ変換するときの回転（`map = R(map_rotation_rad) · (UTM − anchor_utm)`）。
  SLAM が出力する `rotation_rad`（初期方位の記録値）とは別のキーで、このテンプレートは `rotation_rad` を出力しない。
- テンプレートが使う `geo` 変数は、waypoint-tool の背景地図の位置合わせ設定から作られる。
  背景地図の表示を OFF にしていても出力されるため、位置合わせを済ませてから出力する。
  `geo` に対応した版の waypoint-tool が必要（未対応の版では描画エラーになる）。
- 出力先は、ナビゲーションが読む `${MAP_PATH}/gnss_transform.yaml`（`bringup_navigation.launch.py` の `gnss_transform_file` の既定）。
  SLAM の出力ディレクトリにある `gnss_transform.yaml` は再最適化 (reoptimize) が読むため、上書きしない。

## v1 フォーマットとの差分

| 項目                  | v1                                 | v2.0                                     |
| --------------------- | ---------------------------------- | ---------------------------------------- |
| ファイル構造          | リスト直接                         | `{version, defaults, waypoints}`         |
| アクション定義        | `on_reached_action: [string]` enum | `on_reached_actions: [{type, ...}]` dict |
| reach_tolerance       | トップレベルフィールド             | `navigation.reach_tolerance`             |
| is_through_point      | トップレベルフィールド             | `navigation.is_through_point`            |
| gnss_transform_label  | トップレベルフィールド             | 廃止 (対応するノードが無い)              |
| localization_map_yaml | トップレベルフィールド             | `load_map` アクションで代替              |

---

## v1 → v2 マイグレーション

```bash
ros2 run mg_waypoint_navigation migrate_waypoints.py input.yaml output_v2.yaml
```

出力ファイル名を省略した場合は `input_v2.yaml` として出力される。

### v1 アクション文字列と v2 の対応

| v1 文字列                     | v2 type       | 備考                                                                   |
| ----------------------------- | ------------- | ---------------------------------------------------------------------- |
| `amcl_on`                     | `service`     | `/amcl_gate_arbiter/waypoint/change_publish_state` data=true (AMCL の出力を EKF に入れる) |
| `amcl_off`                    | `service`     | `/amcl_gate_arbiter/waypoint/change_publish_state` data=false        |
| `gps_on`                      | `service`     | `/slam_gnss_nav_bridge/change_publish_state` data=true (`/odom/gps` の配信) |
| `gps_off`                     | `service`     | `/slam_gnss_nav_bridge/change_publish_state` data=false                |
| `reload_map`                  | `load_map`    | `localization_map_yaml` / `planning_map_yaml` を引き継ぎ               |
| `wait_trigger`                | `wait_trigger`| トリガー待ち専用アクション                                             |

v1 の `gnss_transform_label` (複数の GNSS 変換を切り替える機能) は、対応するノードが無くなったため変換しません。
