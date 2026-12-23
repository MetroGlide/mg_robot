# シナリオ

```
scenarios/
  regression/   動作保証用の回帰テスト (実装を変えたら実行する)
  examples/     書き方の見本 (入門用)
  data/         シナリオが参照する補助データ (waypoint ファイル)
```

`make scenario-test SCENARIO=<名前>` (regression/・examples/ 配下の名前、拡張子なし) で 1 本、
`make scenario-test-all` で回帰テストを一括実行します (詳細は [../README.md](../README.md))。
所要時間はヘッドレス・GPU 構成での目安で、スタックの起動時間を含みます。

## 回帰テスト (regression/)

**層 (tier)**: `smoke` タグ = 変更のたびに実行する短い確認 (`make scenario-test-all TIER=smoke`)。
それ以外 = full 層 (夜間・リリース前。`make scenario-test-all` は smoke も含めて全件を実行)。層のタグは `smoke` だけで、ほかのタグは分類に使う。

一括実行から既定で外すタグ:

- `known_issue`: 既知の問題で失敗する (いずれ直す)。`KNOWN=1` で含める。一覧と原因は[既知の問題](#既知の問題)
- `measurement`: 合否の回帰ではなく、構成を比べるための値 (真値との差・止まった時間など) を残す測定。合否は到達と時間だけで、
  見るのは記録と `make scenario-plot` の図。`MEASURE=1` か `TAGS` の指定で含める

### smoke 層

| シナリオ | 保証すること |
|---|---|
| `nav_basic_goal` | 障害物なしの単一ゴールに時間内に到達し、停止位置の誤差が 0.5m 以内、速度が 1.2m/s 以下 |
| `nav_unreachable_goal` | 地図の外のゴールへの走行が失敗として扱われる (異常系) |
| `static_avoid_cones` | 通れない隙間 (間隔 0.8m) のコーン列を避けて回り込み、到達する |
| `static_avoid_low_box` | 上 LiDAR の面より低い箱 (高さ 0.2m の低床障害物) を、深度カメラの 3D 障害物検出と STVL の層だけで避け、接触せずに到達する |
| `static_avoid_replan` | 走行中に進路の正面へ壁が出現しても、まず `failure_tolerance` の間待ち、リカバリーの最初の引き直しで迂回して (首振り・後退をせずに) 到達する |
| `dynamic_stop_and_resume` | 目の前に人が飛び出しても、迂回せずに人が立ち去る (3 秒) まで止まって待ち、リカバリー (Spin / BackUp) に入らず再開して到達する (`failure_tolerance` の回帰) |
| `through_point_continuity` | 通過点 3 つを減速・停止せず (停止 3 秒以内) 走り抜け、停止点で止まる (通過点判定・ゴール上書きの回帰) |

### full 層

| シナリオ | 保証すること |
|---|---|
| `waypoint_all_actions` | waypoint の到達時アクション 8 種 (`publish` / `service` / `wait` / `load_map` / `wait_trigger` / `set_navigation_mode` / `set_speed_limit` / `amcl_reset`) が実行され、シーケンスが最後まで進む。publish の受信と地図の再配信、`set_speed_limit` の区間の速度を確認 |
| `sequencer_pause_resume` | 走行中の一時停止要求で 4 秒以上止まり、解除で再開して最後まで到達する |
| `sequencer_stop_restart` | 走行中に停止して次の index を設定すると、止まったあと (auto_start が) 再開して最後まで到達する |
| `dynamic_persistent_recovery` | 走行中のロボットを壁で囲い込んで居座らせると、待機時間を超えてリカバリーに入り、引き直しが通らないので後退と首振りまで進む。後退をくり返しても囲いの壁に当たらず、除去後に到達する |
| `dynamic_recovery_resume` | 壁で囲い込んでリカバリーに入れ、待機の段階で壁を除くと、`IsPathClear` が待機を中断して 3 秒以内に走り出し、到達する |
| `full_lap_sequencer` | シミュレーション用 waypoint 9 個 (通過点と wait_trigger の停止点) を 1 周する |
| `localization_gnss_denied` | 走行中に GNSS の配信を止めても (ブリッジの `change_publish_state`)、AMCL とホイールオドメトリだけでゴールへ到達し、停止位置の誤差が 0.5m 以内 |
| `localization_drift_driving` | 棚の列に沿った通路をシーケンサで走っている間に、自己位置推定を横へ少しずつずらしても (`localization_drift`。真の位置は動かさない)、ずれたまま長く走らず (`pose_error` の `max_deviated_distance_m`・`max_deviated_sec`)、自己位置監視が AMCL を疑って戻し (`localization_state` の `blame`)、ゴールへ到達する。到達はシミュレータ上の真の位置で判定する。通路の前に開けた場所を走り、自己位置監視の準備 (GNSS による初期化と猶予。`localization_ready`) ができて通路に入ってから (`all_of`) 注入する。自己位置監視はプロファイル `fault_injection` (`localization_test_profile`)、自己位置推定はプリセット `robust`。`known_issue` (下記) |
| `localization_corner_drift` | warehouse を 1 周する経路の複数の角で、自己位置推定の向きを少しずつずらしても (`localization_drift`)、ずれたまま走り続けず (`localization_outcome`)、止まったままにならず (`max_stop_duration`、`map_overlap`)、最後まで走りきる。注入は状態遷移と復旧の回帰。`known_issue` (下記) |
| `localization_corner_odom` | warehouse 1 周で、旋回中だけオドメトリの回転を大きく出す (`sim_args` の `sensor_fault_file`)。AMCL が自分で角の回りすぎを起こす条件で走りきる。`known_issue` (下記) |
| `localization_corner_weak` | `localization_corner_odom` に、旋回中のスキャンの間引きと距離の制限を加える。`known_issue` (下記) |
| `localization_map_shift` | 測位用の地図だけ東側の棚と壁をずらし、推定の footprint が計画用地図の棚にかかる見かけの食い込みを起こす (`map_overlap`)。そこから戻って走りきる。`known_issue` (下記) |
| `localization_mapless_section` | 事前地図のない区間 (駐車場を想定) を、ウェイポイントの `amcl_off`〜`amcl_on` と `set_speed_limit` で、AMCL を止め速度を落として通り、地図のある側に戻る。測位用・計画用の地図は、warehouse の北側の広間 (y ≥ 3 m) を壁と棚ごと空きで塗ったもの (`data/mapless_section`)。区間には進路を塞ぐ駐車車両と横切る車を置き、センシングだけで避ける。止めている間に状態が `NORMAL` のまま (`localization_suspension`)、出口の照合の決着、区間の速度、`FindFreeStart` に入らないこと、車に接触しないことを確かめる |
| `localization_mapless_section_gnss_single` | `localization_mapless_section` を、単独測位程度の GNSS (ゆっくり変わる誤差と、広間で向きの違うずれ、粗い申告の精度。`data/faults/mapless_gnss_single.yaml`) で走る。出口の照合は GNSS の候補に頼れず、推測航法と EKF の周りで決める。区間の中で自己位置がずれても車に接触せず、出口の照合が決着して AMCL が戻り、最後まで走りきることを確かめる |
| `localization_amcl_off_mapped` | `localization_mapless_section` と同じ waypoint を、地図のある warehouse のまま走る (特徴の少ない所などで AMCL を止める区間)。止めている間に状態が `NORMAL` のままで、`amcl_on` の後の照合が決着することを確かめる |
| `localization_garden_lap` | 植栽に囲まれた garden の 1 周 (角 6 回) を注入なしで走る。LiDAR の点が植栽で不安定で、測位用の地図の植栽は点を散らした太い帯。AMCL が自分でずれる条件で走りきる。葉の揺れはスキャンの注入 (`scan_jitter`) で模す。`_thick` は帯をさらに太くした段階、`_true` は散らさず揺れもない対照 (ずれを必須にしない)。構成は環境変数 `LOCALIZATION_PRESET` で選ぶ。走行は bag に記録する (`record_topics`)。`known_issue` (下記) |
| `anomaly_baseline`、`anomaly_gnss_building`、`anomaly_gnss_building_weak`、`anomaly_gnss_field`、`anomaly_gnss_field_weak`、`anomaly_gnss_roof_exit`、`anomaly_odom_slip`、`anomaly_map_mismatch` | 想定する異常パターン ([localization_failure_ledger.md](../../mg_navigation/doc/localization_failure_ledger.md)) を、warehouse の 1 周に入力の故障として入れる。比べる構成を `LOCALIZATION_CONFIG` で選び、同じシナリオを回して比べる (`make scenario-test-all TAGS=anomaly LOCALIZATION_CONFIG=legacy`)。合否の上限は置かず、真値との差・止まった時間・見かけの食い込み・到達を値として残す。`anomaly_baseline` は基準の GNSS (雑音と申告の精度) だけの対照。`anomaly_gnss_field` は場所で向きと大きさが変わる GNSS のずれ (`gnss_bias_field`)。AMCL が弱る区間は、現実の弱り方で作る: 人混み (`scan_occlude`。横に人が並び、スキャンの多くが地図にない近い点になる。経路はふさがない) は `_building_weak`、横の壁しか見えない長い通路に人がいる (`scan_keep` と `scan_occlude`) は `_field_weak` と `_roof_exit`、届く距離の短縮 (`scan_range`。窓の汚れや雨) は `_transform_weak`。測位用の地図は、実機の地図に近い線幅に太らせたもの (`data/map_realistic`。`tools/scripts/degrade_localization_map.py --thicken` で作る) を使う。調整に使うシナリオの強さは、current が毎回失敗する最も弱い段にする。何も見えない状況は自己位置の復旧の対象にせず、`anomaly_lidar_blind` で別に扱う。場所で入れる故障は、真の位置 (`robot_near` の `pose_source: sim`) で故障注入ノードの trigger を入れ切りする。走行は bag に記録し (`record_topics`)、`make scenario-plot` で図にする。`measurement` |
| `anomaly_gnss_transform`、`anomaly_gnss_transform_weak`、`anomaly_gnss_building_west_weak` | タグ `anomaly_holdout`。上の `anomaly` と同じ異常パターンを、場所・向き・大きさ・ずれの形を変えて入れる。対策の調整には使わず、調整した結果がこれでも成り立つかを確かめる (`TAGS=anomaly,anomaly_holdout`)。`anomaly_gnss_transform` は全区間で一律の変換のずれ。`measurement` |
| `anomaly_start_away`、`anomaly_start_initialpose` | タグ `anomaly`。起動の 2 つの流れで、ずれた GNSS (変換の一律のずれ) のもとで初期姿勢が決まるかを見る。`_away` は既定の流れで、スタート地点から離れた所で向きも違えて起動し (`sim_args` の `spawn_*`)、初期姿勢を与えない。`_initialpose` はスタート地点の近くで起動し直す流れで、真の姿勢からずらした初期姿勢をオペレータが与える。`measurement` |
| `anomaly_gnss_stopped_jump` | タグ `anomaly`。長く止まっている間に GNSS の位置だけが大きく移る (実機で、止まったまま単独測位が十数 m 移った)。20 m 走った所でシーケンサを止め (`sequencer_pause`)、止まっている間に GNSS をずらし、走り出して少し進むまで続ける。止まっている間は AMCL が更新されないので、GNSS のブリッジが移った位置を出すと、止まったまま推定が引っぱられる。ブリッジがオドメトリの移動で間引き、移動量の食い違いを退ける ([nav_bridge.md](../../slam_gnss_2d/doc/nav_bridge.md#出す測位の間引き)) ことを、真値との差の上限 (`pose_error` の `max_error_m`) で確かめる |
| `anomaly_lidar_blind` | タグ `anomaly_sensor`。LiDAR が何も返さない故障 (窓の汚れ・濃い霧) を、西の通路で 20 s 入れる。障害物も見えないので、その間は走らずに止まり、診断に出すのが期待する動作。スキャンの中身が空であることを判定する仕組みがまだないので、記録だけにする (`TAGS=anomaly_sensor`)。`measurement` |
| `anomaly_lidar_lost` | タグ `anomaly_sensor`。LiDAR が止まり戻らない故障 (`scan_halt`。スキャンが届かない) を、西の通路から最後まで入れる。センサ構成を LiDAR なしにして、collision_monitor の scan の途絶による停止を外し、深度の障害物と構成の速度の上限で走りきるのが期待する動作 (`mg_localization_supervisor` の `sensor_sets` と対処 `sensor_set`)。シミュレーションにはセンサの途絶の見張りがないので、その一時停止の引き継ぎは試さない |
| `anomaly_lidar_lost_gnss_weak`、`anomaly_lidar_lost_gnss_biased` | タグ `anomaly_sensor`。`anomaly_lidar_lost` を GNSS が弱い区間で起こす組み合わせ。LiDAR なしの構成では自己位置がほぼオドメトリと GNSS だけになるので、ずれたまま走る距離を見る。`_weak` は屋根の下のように GNSS の申告の精度と雑音を最後まで悪くし、`_biased` は建物の近くのマルチパスのように、精度を過大に申告したまま西の通路の間だけずらす。シミュのオドメトリは誤差がないので、どちらも実機の補正の後に残る程度の旋回の誤差 (`odom_scale` の回転) を足す。LiDAR がないときは精度を追わないので、ずれの上限は置かず、走りを続けたかは、既定の `reached_all` が走行の終わりの推定と真の位置の差で見る。`_biased` は、EKF が GNSS のずれに引かれて棚に当たって止まり、推定だけが走りきる既知の問題、`_weak` は、EKF の向きが雑音の大きい GNSS の位置に引かれ、走り続けてもゴールに着けない回がある既知の問題 (どちらも `known_issue`) |
| `localization_spread_aisle` | `localization_drift_driving` と同じ通路を走る間に、自己位置推定の分布を通路に沿って 1 回だけ広げ (`localization_spread`)、AMCL に峰を選び直させる (GNSS が棄却される区間で尤度が割れ、誤った峰が勝つ状況)。正しい峰なら止めずに走り、誤った峰ならずれたまま長く走らず (`pose_error` の `max_deviated_distance_m`・`max_deviated_sec`)、自己位置監視が戻してゴールへ着く。到達はシミュレータ上の真の位置で判定する。自己位置監視・プリセットは `localization_drift_driving` と同じ |
| `localization_drift_stuck` | 棚の手前でシーケンサが止まっている間に、自己位置推定を棚の中へ少しずつずらしても、止まったままにならず、次のゴールへ到達する。止まっていると AMCL も GNSS も更新されず、推定の footprint が地図の棚にかかって経路を作れなくなる状況。自己位置監視の準備は走行中に待つ (`wait_for`)。自己位置監視・プリセットは `localization_drift_driving` と同じ。`known_issue` (下記) |
| `gate_drift_driving`、`gate_jump_driving` | 自己位置監視ノードの中の AMCL 検証ゲート (`localization_gate: "true"`、自己位置監視のプロファイル `notify_only`) の戻し方を、走りへの影響で確かめる。`localization_drift_driving` と同じ通路を走る間に、AMCL を少しずつずらす (`_drift`。AMCL 検証ゲートが閉じる前に EKF がずれを取り込み、戻すのは大きい補正になる) か、1 回だけ飛ばす (`_jump`。`localization_spread` の広がりを小さくしたもの。AMCL 検証ゲートがすぐ閉じ、戻すのは小さい補正になる)。合否は、ずれたまま止める要求なしで走った距離 (`localization_outcome`)・止まったままの時間・到達。戻し方 (その場で補正する / 止まってから補正する / 大きさで分ける) は、自己位置監視の設定の `gate.settings` (`small_correction_m`・`small_correction_rad`) を変えた設定ファイルを `supervisor_config` で渡して比べ、`make scenario-plot` で、姿勢補正の直後の速度の指令の回転の急な変化を見る |
| `keepout_escape` | 計画用地図にだけある進入禁止の領域 (`data/keepout/planning.yaml`。ウェアハウスの計画用地図の原点の周りの 2m 四方を進入禁止にしたもので、`tools/scripts/add_keepout_to_map.py` で作る。実際の世界には何もない) の中でスタートしても、自己位置が信頼できる (自己位置監視の状態が `NORMAL`) ので、BT のリカバリーの `EscapeKeepout` が領域の外の最も近い位置を始点に計画して領域から出て (`FindFreeStart` が SUCCESS)、ゴールへ到達する。自己位置監視が起動して状態を配信するまでは待つ。この段階が無いと、プランナが「始点が致死」で計画できず動けない |
| `keepout_edge_escape` | 計画用地図の障害物の縁 (NavFn が通れない膨張の内接の帯) に、自己位置が跳ばずに入ったまま次のゴールへ向かっても、リカバリーの `EscapeKeepout` を使わず (`FindFreeStart` が SUCCESS にならない)、止まらずに縁から出る。シーケンサの index 0 で、ロボットのすぐ脇を進入禁止にした計画用地図 (`data/keepout_edge`。x 2〜7 m・y -4〜-0.6 m、`add_keepout_to_map.py` で作る) に差し替えて縁に入れる。自己位置は跳んでいないので、自己位置監視の `pose_continuous` が真のままで、`global_costmap` の `keepout_escape_layer` が縁の帯を下げる。差し替えの後、レイヤーが判断するまで (自己位置監視の次の状態まで) 待ってから次のゴールへ向かう (`data/keepout_edge_waypoints.yaml`) |
| `keepout_edge_escape_queue_wait` | `keepout_edge_escape` と同じ状況を `queue_wait` モードで確かめる。`queue_wait` のリカバリーは待つだけなので、縁が下がらなければ到達しない |
| `keepout_edge_untrusted` | `data/keepout_edge` の縁の中へ respawn する。respawn の `/initialpose` は自己位置の跳びなので、`keepout_escape_layer` は縁を下げず、リカバリーの `EscapeKeepout` が縁から出る (`FindFreeStart` が SUCCESS) |
| `static_low_box_appears` | 走行中に正面へ低い箱 (高さ 0.2m) が出現しても、接触せずに止まるか避け、居座る箱を迂回して到達する |
| `narrow_corridor_blocked` | 通れない幅 (0.5m) の狭い回廊へ経路を引かず、壁の外側を迂回して到達する。壁に接触しない (`obstacle_clearance`) |
| `long_detour_rejected` | 計画用地図にだけある南北の長い壁 (`data/detour_wall/planning.yaml`。ウェアハウスの計画用地図の x=2〜3 を南端から北の棚の帯まで進入禁止にし、y=-1.25〜1.25 だけ通路として開けたもので、`tools/scripts/add_keepout_to_map.py` で作る) の通路を箱で塞ぐと、建物の反対側を回る約 50m の迂回路を `CommitPath` の遠回りの上限で棄却し、乗らずに待つ (「いまの活動」に `detour_rejected` が出る)。最初の引き直しで迂回路に乗らなかったあと、リカバリーを首振りまで何周かくり返すのを待ってから箱を除くと、通路を通って到達する。棄却した迂回路も planner_server が `/plan` に配信する (RViz の `Plan Candidate` で見える。Web UI と RViz の `Path` は採用した経路 `/navigation/committed_path` を出すので、迂回路は出ない)。計画用地図を `stack_args` で差し替えるので attach では使えない。物理的な壁だけではセンサで見えた範囲しか地図に載らず、経路が少しずつ延びるだけで棄却まで至らないため、壁は計画用地図に置く |
| `dynamic_avoid` | 横切る歩行者 (0.6m/s) に、ロボット自身の動きで接触せず (`obstacle_clearance`) 到達する |
| `keep_moving_obstacle_appears` | keep_moving モードの BT で走行中に、正面へ箱が出現して居座る (横は空いている)。リカバリーに入らず、後退せずに迂回して到達し、箱に接触しない |
| `path_switch_cone_ahead`、`path_switch_crossing_far` | 経路の切り替えの保留 (`CommitPath` の `switch_hold_time`) の確認用。正面のコーン 1 本 (左右の振れ) と、約 3 m 先を右から左へ横切る歩行者 (追いかけ) で、接触せずに到達する。経路の切り替えの回数と横へのずれは合否にせず、記録 (`record_topics` の `/navigation/committed_path`、イベント `evt=nav.path_switch_*`) から見る。効果は、BT の XML の `switch_hold_time` を `0` にしたコミットと、同じシナリオを `tools/scripts/measure_snapshot.sh` で流して比べる。`measurement` (`TAGS=path_switch` で流す) |

壁を 1 枚だけ置くと、コストマップにはセンサで見えた範囲しか載らないので、見えている端を回る経路が引けて迂回し、リカバリーに入らないことがある。リカバリーを確かめるシナリオでは、ロボットを囲い込んで計画を必ず失敗させる。

走行中の定期的な再計画を止めるゲート (`mg_navigate_to_pose.xml` の `ReplanPath` の `IsPathBlocked`) が外れたことは、`static_avoid_replan` の停止時間で検出する。`dynamic_stop_and_resume` の人は小さく、ゲートがなくても出ている間に迂回路へ乗らないので、このシナリオでは検出できない (止まって待ち、リカバリーに入らずに再開することの回帰として使う)。

## 見本 (examples/)

| シナリオ | 内容 |
|---|---|
| `example_inline_goals` | インラインで定義した 2 つのゴール。静的障害物の前置きと、走行中の飛び出し |
| `example_waypoints_file` | poses 形式のファイル (`data/warehouse_poses.yaml`) のゴールを順に走行し、waypoint index ごとに障害物を出し入れする |
| `example_waypoints_sequencer` | waypoint_sequencer に走行を委ね、通過を status で判定する |

## 既知の問題

`known_issue` タグ付きのシナリオ:

- **`localization_garden_lap`、`localization_garden_lap_thick`、`localization_corner_odom`、`localization_corner_weak`、`localization_map_shift`、`localization_corner_drift`、`localization_drift_driving`、`localization_drift_stuck`**: 自己位置推定のロバスト化 ([localization_robustness.md](../../mg_navigation/doc/localization_robustness.md)) で、今の自己位置監視では戻せない失敗を再現する。対策ができたら、タグを外す。
  - 走行中のずれ: AMCL と EKF がそろってずれ、正しい GNSS だけが食い違うので、自己位置監視は GNSS を疑って除外、推定はずれたまま走り続ける (例: 7 m)。
  - 止まっている間のずれ: AMCL も GNSS も新しい値を出さないので、自己位置監視は判定の材料がなく疑わない。経路を作れずにナビゲーションが失敗する。
- **`gate_drift_driving`**: 注入が現実の AMCL の弱り方と違う。毎秒の `/initialpose` で AMCL の分布を絞り直すので、AMCL は進む向きにも強い自信を申告したまま、オドメトリに逆らって流れる (現実の通路では、進む向きの分布が伸びる)。AMCL 検証ゲートのノードは、地図が進む向きに似た形の続く通路で 1 m 未満のずれを照合で見分けられず、推定器をそのまま採る (設計どおり)。その後のずれは GNSS との食い違いの遮断条件の閾値に届く前にゴールに着き、EKF は自信の強い AMCL と離れた GNSS を棄却して (`odom0_pose_rejection_threshold`)、ずれたまま走る。
- **`anomaly_lidar_lost_gnss_weak`、`anomaly_lidar_lost_gnss_biased`**: LiDAR なしの構成で、EKF が GNSS に引かれる (上の表の行に記載)。

このほか、シナリオにできなかった (または挙動が不安定で見送った) 項目:

- **コーンの隙間へ経路が引かれ、`static_avoid_cones` が約 3 割で失敗する**: 2026-10-17 の実験走行の調整 (`footprint_padding` を小さくし、前側の幅を狭めた) 以降、
  同じシナリオが成功と失敗に分かれる (9 回中 3 回が失敗)。成功する回は RPP の `detected collision ahead` が 0 回で、失敗する回は同じ警告が連続し、
  リカバリー (spin → wait → backup) を繰り返して時間切れになる。コーンは底面が約 0.5m 角で、間隔 0.8m の隙間は約 0.3m しかなく、ロボットは通れない。
  内接半径が半幅より小さくなったため、プランナが通れない隙間へ経路を引き、RPP が実フットプリントで衝突と判定して進めなくなると考えられる (原因の切り分けは未実施)。
  2026-12-03 に、ローカルコストマップ (RPP の衝突の確認) の余白は小さいまま、グローバルコストマップ (プランナ。NavFn) の余白を分けて、
  内接半径を半幅にした ([mg_navigation](../../mg_navigation/doc/costmap_and_collision.md))。その前後で 5 回ずつ流し、どちらも 5 回とも成功した
  (変更の前でも失敗は再現しなかった)。判定は緩めず、タグ `known_issue` も付けない。

- **通れる幅の狭い回廊の通行 (`narrow_corridor_pass`、回帰テストにしていない)**: グローバルプランナに Smac Lattice (`global_planner:=smac_lattice`) を選んだときの結果。
  幅 1.2m・長さ 4.4m の回廊 (出口以外に抜け道なし) の内側からスタートすると、Smac Lattice が `no valid path found` で計画に失敗する (2 回中 2 回)。差動二輪用のプリミティブ (最小旋回半径 0.5m) では、
  幅 1.2m の回廊の中で向きを合わせられないと考えられる。回廊が単に脇にあるだけの配置では、コストの低い迂回が選ばれて回廊を通らない。
  Smac Lattice を使うなら、回廊を広げる、プリミティブを替える (最小旋回半径の小さいもの) の検討が必要。NavFn では計測していない。
  通れない幅の回廊 (`narrow_corridor_blocked`) は、迂回して到達できる。
- **走行の途中・終了後に遠くへ再び respawn**: AMCL の watchdog / GNSS 初期化ノードが `/initialpose` を上書きして位置が狂う。
  原点以外への respawn も、開始時に収束しないことがある (地図の特徴が少ない)。GNSS 関連は範囲外。
- **飛び出した人の前で止まる余裕距離が小さい (`dynamic_stop_and_resume` がまれに失敗する)**: 人 (`obstacle_clearance` では半径の円) と止まった
  ロボットとの距離は数 cm〜十数 cm しかなく、まれに 0 になって失敗する。シミュレータの真の姿勢で測っても同じなので、自己位置の誤差ではない。
  人を出してから止まるまでに進む距離 (teleport の反映の遅れ、制動距離、scan と制御の遅れ) が巡航速度で決まり、反映の遅れが回ごとにばらつく。
  巡航速度 (`nav2_params.yaml` のアンカー `&v_max`) を下げれば余裕が増える。実機で止まる余裕を確かめてから決める
  ([costmap_and_collision.md](../../mg_navigation/doc/costmap_and_collision.md))。出す距離を延ばすことは、判定を緩めることになるのでしない。
- **カメラの層 (STVL) が効くと、`dynamic_recovery_resume` の `IsPathClear` が成功しないことがある**: 2026-11 にシミュレータでカメラの点群が
  検出ノードに届くようになってから (それまではトピック名の食い違いで届いていなかった)、壁を除いたあとの再開が、`IsPathClear` の中断ではなく、
  `ClearAndReplan` の待機 (2 秒) のあとの引き直しで起きることがある (2.2 秒程度で再開はする)。local の `voxel_decay` を 5・8・15 秒に
  変えても、成功と失敗に分かれる (各 2 回中 0・0・1 回成功)。カメラの跡は、見えている範囲を錐台で消すまでと「空いた」の確認に時間がかかり、
  LiDAR だけのときより遅いので、待機の 2 秒と競り合うと考えられる (切り分けは未実施)。判定は緩めず、タグ `known_issue` も付けない。
- **`dynamic_avoid` で、横切る歩行者に接触することがある (カメラの層の有無によらない)**: 2026-11 に記録つきで切り分けた。STVL の層の有効で 7 回中 3 回、
  無効で 3 回中 2 回接触した。どちらも、右から歩行者が来て右側のコストマップが塞がったあとも、RPP が 0.4〜0.5 m/s で左へ曲がりながら進み、
  止めるまでの間 (と、速度の平滑化の減速の間) に、右前の角が歩行者に当たる。`collision_monitor` はこの間に作動していない。
  「飛び出した人の前で止まる余裕が小さい」と同じ種類の問題で、原因 (RPP が止めるのが遅れる理由) の切り分けは未実施。判定は緩めず、タグ `known_issue` も付けない。

## 解決済みの問題 (参考)

- 横切る歩行者 (`dynamic_avoid`) との接触。`min_scan_range` は、`set_pose` で動く歩行者が停止中のロボットを通り抜けた場合も検出していた。
  `obstacle_clearance` (ロボット自身の動きで近づいた場合だけを判定) に替え、collision_monitor に `PolygonSlowdown`
  (両脇 0.8m・前方 1.4m・後方 0.3m の広い範囲で減速) を追加し、`PolygonApproach` をフットプリント基準にした。
  歩行者は、進路の手前で減速したロボットの側面・後部へ入ってくるため、前方の箱だけでは間に合わなかった。
  `PolygonStop` を前方 1.0m・左右 0.5m に広げると接触は減るが、壁際で止まり続けて `static_avoid_replan` が失敗した。

- 一時的な障害物で、出現から 1 秒足らずで FollowPath が中断されリカバリーに入っていた。
  原因は `controller_server.failure_tolerance: 0.5`。数秒待てる長さにした。
  **`-1` (無期限) は不可**: progress_checker の失敗まで無視され、詰まると永久に停止する。
- 人が数秒前に立って去っても、再開して進みきる前に progress_checker が失敗し、Spin に入っていた (`dynamic_stop_and_resume`)。
  `movement_time_allowance` が `failure_tolerance` と同じで、どちらも止まった時点から数えるため。
  `movement_time_allowance` を、再開して `required_movement_radius` 進む時間の分だけ長くした。
- コーン列 (間隔 0.8m) の隙間を、プランナが通れると誤認して詰まっていた。膨張レイヤーの内接半径がフットプリントの後端 (0.2m) で
  決まり半幅 (0.3m) より小さかったため。`nav2_params.yaml` の両コストマップに `footprint_padding: 0.1` を追加した。
- world に常設されていたコーン (`warehouse.sdf`) が、他のシナリオの走行を妨げていた。`static_avoid_cones` へ移した。
- waypoint の publish アクションが初回に取りこぼされていた (パブリッシャ作成直後の 1 回送信で購読側の発見が間に合わない)。
  パブリッシャを新規に作ったとき、購読側が見つかるまで最大 1 秒待つようにした。
- launch の終了後もシミュレータ (`ign gazebo -s`) が残り、スイートで実行を重ねるたびに干渉していた。
- 急に出した障害物が、ロボットに重なるか後ろに出て、RPP の前で待つ動きを確かめられていなかった (`dynamic_stop_and_resume`)。
  Fuel モデルの `spawn` は完了まで約 1 秒かかり、その間にロボットが進むため。障害物は待避位置に置いておき、`teleport` で出す。
  飛び出す距離は、巡航速度で RPP が止まりきれる距離にしている (近すぎると RPP の前に `collision_monitor` の範囲に入り、
  RPP の待ちを確かめられない)。速度を変えたら、出す距離を見直す。
- 速度を上げたあと、障害物に出会わないまま PASS していた (`dynamic_avoid`。歩行者が来る前に交差点を通り過ぎた)。
  障害物のシナリオには `obstacle_clearance` の `require_within` で「出会ったこと」を判定に入れた。
- attach で続けて実行すると、1 つおきに respawn の収束で失敗していた。respawn が AMCL だけに初期位置を送り、EKF が前の
  位置に残っていたため。プロファイルの `initialpose_topics` で EKF (`/set_pose`) にも送る。
