# コストマップ、プランナ、衝突の防止

Nav2 の他の部分は [architecture.md](./architecture.md)。値は `params/nav2_params.yaml` と `params/planner_*.yaml` が正で、この文書には意味と関係を書く。

## コストマップ

`local_costmap` と `global_costmap` は、フットプリントを共有する (アンカー `&robot_footprint`)。フットプリントの原点は車体の後端寄り。`footprint_padding` は分けていて、グローバルはローカル以上にする (下の `footprint_padding` と内接半径)。

| | local_costmap | global_costmap |
| :--- | :--- | :--- |
| 座標系 | `odom` (ローリングウィンドウ) | `map` |
| 更新 | 高め (障害物への追従) | 低め |
| 地図 | なし | `/planning_map` (`static_layer`) |
| レイヤー | `top_obstacle_layer`、`obstacle_stvl_layer`、`inflation_layer` | `static_layer`、`top_obstacle_layer`、`obstacle_stvl_layer`、`inflation_layer`、`keepout_escape_layer` |
| 膨張 | `inflation_radius` は global より小さい | `inflation_radius` は local より大きい |

- `top_obstacle_layer`: 上 LiDAR の障害物の記録と消去。入力は、前処理済みの `/scan_filtered/scan_top_lidar` (近距離のノイズと自車の点を落としたもの。[mg_drivers](../../mg_drivers/doc/laser_filters.md) の `laser_filters.launch.py`)。`obstacle_max_range` と `raytrace_max_range` は、local は短く、global は長くする。近距離の除去は前処理に一本化し、`*_min_range` は 0 にしている。
- `obstacle_stvl_layer` (`spatio_temporal_voxel_layer`): 3D 障害物検出の出力 (`/obstacle_detection_3d_node/points_obstacle`、[mg_drivers](../../mg_drivers/doc/obstacle_detection_3d.md)) を記録する。上 LiDAR の面より低い低床障害物は、この層だけが見る。
  - **消去の錐台**: カメラの視野を錐台 (先を切った角錐) として扱い、その中で検出されないボクセルを `decay_acceleration` で早く古くして消す。錐台は `sensor_frame` の座標系の +Z (光学座標系の前方) を向き、マーク範囲 (`obstacle_range`) もその原点から測るので、`sensor_frame` はカメラの光学座標系にする。未設定だと点群の座標系 (地面の座標系) の +Z、つまり真上を向き、前方の障害物が時間切れでしか消えない。`decay_acceleration` が 0 だと、錐台では消去しない。消えるまでの時間は `decay_acceleration` と `update_frequency` で決まる (更新ごとに積み重なるため)
  - **錐台の規則**: 錐台 (`horizontal_fov_angle`、`vertical_fov_angle`、`min_z`、`max_z`) は、実際の点群の視野より狭くし、検出ノードの ROI (`cropbox_*`) と `obstacle_range` の内側に収める。広いと、見えていない、またはマークし直せない障害物を消す。逆に、検出ノードの ROI の上限は錐台の上端以下にする (錐台より上の点は消去されず時間切れまで残る)。実機の点群は、RealSense のカラーの視野に制限される (`rs_launch.py` の `pointcloud.stream_filter` の既定)。シミュレータと、bag の深度画像から復元する再生の点群は、深度の全視野を持つので、この規則の確認には使えない。`test/test_nav2_params_consistency.py` が検査する
  - 実機での確認の順と、実行中に切り替えられるもの (層のオンオフ、錐台、検出の感度) は、[mg_drivers の 3D 障害物検出](../../mg_drivers/doc/obstacle_detection_3d.md#実機での確認と調整)
  - **`voxel_decay`**: 錐台の外 (車体の横・後ろ・バンパー直前の死角) の障害物を覚えている時間。見えている範囲は錐台で消えるので、長くしても前方に跡は残らない。local では、低い物の手前で止まって物が死角に入ったときに、RPP が待つ間 (`failure_tolerance`) に忘れて「空いた」と判定し、接触しないよう、それより長くする。リカバリーの `ClearAndReplan` はローカルコストマップを全消去するので、死角の物はそこで忘れる (時間切れを延ばしても防げない)。長いほど、横や後ろを通った人の跡が残り、後退 (`BackUp`) の中止や経路の塞がりが起きやすい (首振りで見直すと錐台で消え、`ClearAndReplan` で全消去される)。global は、通り過ぎた低い物を引き直しの経路が通らないよう覚えておく
- 深度カメラの `depth_voxel_layer`、`denoise_layer` は、定義だけが残り、`plugins` からは外れている。
- `speed_filter` (`filters`) は、定義だけがあり、`filters` はコメントアウトされている。
- **`footprint_padding` と内接半径**: 膨張レイヤーの内接半径は、フットプリントの原点から最も近い辺までの距離 (`footprint_padding` を含む) で決まる。このフットプリントは原点が後端寄りで、`footprint_padding` が小さいと内接半径は半幅より小さい。点ロボットとして計画するプランナ (NavFn) では、車体の幅より狭い隙間 (例: 間隔 0.8 m のコーン) が通れないセルにならず、通れると誤認して経路を引き、RPP が詰まって失敗する。そこで、グローバルの余白で内接半径を半幅 (広い後側) 以上にして、通れない隙間を塞ぐ (`test_nav2_params_consistency.py` が検査する)。ローカル (RPP の衝突の確かめ) は、狭い通路を通るために余白を小さくしたままにする。
  - グローバルの余白が大きいほど、ロボットの中心が計画用地図の占有から内接半径以内に入って計画できない場面 (自己位置のずれ) が増え、壁の近くに置いたウェイポイントへ経路が届かなくなる。余白を変えるときは、`tools/scripts/check_waypoint_clearance.py` で、占有から内接半径以内のウェイポイントを確かめる
  - `FindFreeStart` は `global_costmap` のフットプリント (グローバルの余白を含む) で出口を判定し、`IsPathClear`・`IsPathBlocked` は `local_costmap` のフットプリントで判定する
- 膨張の `cost_scaling_factor` は、RPP のコストによる減速と同じ値にする ([rpp_tuning.md](./rpp_tuning.md))。

### 計画用地図の障害物の縁からの脱出 (`keepout_escape_layer`)

自己位置のずれで、ロボットの中心が計画用地図の障害物の縁 (NavFn が通れない、膨張の内接の帯と致死) に入ると、グローバルプランナは始点から出られず計画に失敗する。同じゴールへの経路を持っていれば、その経路を RPP (ローカルコストマップだけを見る) で走り続けられるが、ゴールが変わる (通過点の切り替え) と経路がなくなり、止まってリカバリーに入る。`queue_wait` のリカバリーは待つだけなので、そのまま止まり続ける。

`keepout_escape_layer` (`mg_navigation::costmap_plugins::KeepoutEscapeLayer`) は、`global_costmap` の `inflation_layer` の後ろで、次のときだけ縁の帯を通れる最大のコスト (252) に下げる。BT によらず (`queue_wait` でも) 効く。

1. **入った時点**: このレイヤーの直前のコストマップで、ロボットの中心のセルが通れないセル (253 以上、未知を除く) になった周期。
2. **信じてよいか**: 入った後に作られた自己位置監視の状態 (`/localization/status`) が `NORMAL` で、`pose_continuous` (直近の窓で姿勢が跳んでいない。[mg_localization_supervisor](../../mg_localization_supervisor/README.md)) が真なら信じる。跳びの判定は自己位置監視が持ち、このレイヤーは計算しない (判定は発信元で 1 回だけ行う)。
   - 判定は、縁から出るまで保つ。跳んで入ったなら、窓が過ぎて跳びを忘れても信じない。入った後に照合が決着したら (`verify_result` が `confirmed`・`relocated`) 信じる
   - 信じる判定の間でも、状態が `NORMAL` でない・古い (`max_age`) ときは下げない
   - 自己位置監視がいない (状態が来ない) ときは下げない (今の動き)
3. **下げるセル**: 中心から続く通れないセルのうち、通れるセルからの道のり (下げられるセルの中だけを通る) が `max_escape_depth` 以内のもの。致死は計画用地図 (`static_layer`) の致死だけを下げ、センサの障害物の致死は壁として残す (膨張の 253 は下げる)。中心がそれより深いときは何も下げない。
4. **戻し方**: 下げた窓と、ロボットの周りの窓は、毎周期 下の層に書き直させる (更新の範囲に含める)。縁から出れば、次の周期に元の値に戻る。

今の仕組みとの関係:

- 信じて下げている間は、`FindFreeStart` (フットプリントの外周と致死で判定) が「めり込んでいない」と判断し、リカバリーの `EscapeKeepout` (照合してから脱出) は働かない。跳んで入ったとき、深く入ったときは、今までどおり `EscapeKeepout` が扱う
- NavFn は 252 のセルを、空きの約 5 倍の重みで通る。経路は帯の外へ最短で出る
- 自己位置監視の安全の信号 (`footprint_in_lethal`) は `/planning_map` から求めるので、このレイヤーの影響を受けない

負荷と戻し方: ふだんは周期ごとに中心のセルを 1 つ見るだけ。下げる間は、`max_escape_depth` の範囲の窓の探索だけ。`ros2 param set /global_costmap/global_costmap keepout_escape_layer.enabled false` で、実行中に今の動きに戻せる (`max_escape_depth` も実行中に変えられる)。

ログ (`global_costmap`): 入った時点の判定 (`evt=nav.keepout_escape state=trusted|untrusted reason=continuous|verified|jump|not_normal|stale depth=<中心から通れるセルまで [m]>`)、下げ始め・終わり (`state=on lowered=<セル数>`・`state=off`)、深くて下げられないとき (`state=too_deep`)。

実機での確かめと調整:

- `state=trusted` と `untrusted` の回数と `depth` を見る。照合で止まる場面が多すぎれば、自己位置監視の `continuity` のしきい値を上げる。跳んで入った自己位置を信じて縁から出た例があれば下げる ([mg_localization_supervisor](../../mg_localization_supervisor/README.md))
- `max_escape_depth` は、照合なしで禁止領域を横切ってよい深さ。経路が仮想障害物の中を長く通っていたら小さくする

## グローバルプランナ

`global_planner` 引数で、`params/planner_<名前>.yaml` を選ぶ (launch が既定を決める)。

| 名前 | ファイル | 特徴 |
| :--- | :--- | :--- |
| `navfn` | `planner_navfn.yaml` | 点ロボットとして、セルのコストで計画する。計算負荷が小さい |
| `smac_lattice` | `planner_smac_lattice.yaml` | フットプリント全体で衝突を判定し、差動二輪の動き (前進・その場旋回) の経路を作る。Gazebo での計測では、CPU は NavFn とほぼ同じ (計画が重くなるのは、経路がない・狭い場所のとき) |

**NavFn の判定**: コストマップの 253 (膨張の内接の帯) と 254 (致死) を通れないセルとして扱い、それ以下のセルはコストに比例した重みで通る。フットプリントは内接半径でしか考えないので、車体より狭い隙間を塞ぐには、余白で内接半径を半幅にする (上の `footprint_padding` と内接半径)。始点のセルは空きとして扱うが、周りが通れないセルなら出られない。つまり、ロボットの中心が致死から内接半径以内にあると、計画に失敗する (RPP・`FindFreeStart` の「フットプリントの外周が致死にかかるか」とは基準が違う)。

**Smac を選ぶとき**: フットプリント全体で判定するので、NavFn のための余白は要らず、通れる隙間を狭めるだけになる。`planner_smac_lattice.yaml` のコメントを確かめる。

## 衝突の防止 (`collision_monitor`)

**RPP の後ろ盾になる、最後の安全層。** 障害物を主に避けるのは RPP とコストマップ (経路に基づく衝突の確認、コストによる減速) で、`collision_monitor` は生の scan だけで判定する。コストマップの更新の遅れに依存しないが、通常の走行では発動しないように作る (障害物のない走行と、静止した障害物を避ける走行で、`STOP` が 0 回であることを、シナリオテストで確認している。ポリゴンを無効にしていても、データの途絶による停止は数える)。

入力は、前処理済みの上 LiDAR (`/scan_filtered/scan_top_lidar`。コストマップと同じ。近距離のノイズと、自車の箱 (footprint に余白を足したもの) の中の点を落としたもの。[mg_drivers](../../mg_drivers/doc/laser_filters.md))。次の 3 つを、この順に評価する (`stop` が決まったら、以降を飛ばす)。すべて `min_points` で孤立した点を無視する。

| ポリゴン | 動作 | 形の考え方 |
| :--- | :--- | :--- |
| `PolygonStop` | 停止 (速度 0) | 自車の箱の前端の外側に置く。奥行きは、巡航速度からの制動距離 (`max_decel` から求める) に、scan と制御の遅れぶんを足した以上にする |
| `PolygonSlowdown` | 減速 (`slowdown_ratio` 倍) | 前方と両脇に広く、後方に短く取る。側方から進路に入る対象 (横切る歩行者) に早く反応するため、両脇を広くしている |
| `PolygonApproach` | 接近 (`time_before_collision`) | 自車の箱と同じ大きさの形を、現在の速度 (旋回を含む) で前方にシミュレートし、その時間以内に接触するなら減速する。旋回中の側面の接触も対象 |

- `PolygonApproach` の時間は、RPP の衝突の確認 (`max_allowed_time_to_collision_up_to_carrot`) より短くする。RPP が先に減速・停止する。
- `PolygonApproach` は `footprint_topic` (`local_costmap/published_footprint`) を使わない。形が `footprint_padding` で変わり、自車の箱とずれる。箱より大きいと、箱の外の自車の点や、狭い隙間 (間隔 0.8 m のコーンなど) で止まる。
- 3 つの形は、自車の箱の外に置く (箱の中の点は前処理で消えている)。値の関係は `test/test_nav2_params_consistency.py` が検査する。
- 上流の `collision_detector` (指令には介入せず、状態だけを出す) は、使っていないので起動しない。
- 状態は `collision_monitor_state` に出る (観測用。`waypoint_sequencer_node` の `~/activity` の入力にもなる。`slowdown` と `approach` は `obstacle_slowdown`)。
- 各ポリゴンは、`enabled` を動的パラメータ (`ros2 param set /collision_monitor PolygonStop.enabled false` など) で切り替えられる。走行が不安定なときの切り分けに使える。
- ポリゴンをすべて無効にしている間は、障害物を避けるのは RPP とコストマップだけになり、`collision_monitor` が速度を変えるのは、次のデータの途絶のときだけになる。各ポリゴンの形と値の関係は、有効にしたときの前提として保ち、`test_nav2_params_consistency.py` が検査する (`enabled` の値は検査しない)。
- **データの途絶での停止 (`scan_top.stop_on_timeout: True`)**: scan のデータが `source_timeout` 以上途絶えた、またはまだ届いていないときに、ポリゴンの `enabled` によらず速度 0 にする。`source_timeout` は、LiDAR の周期と実測の最大の間隔より十分長くする。`collision_monitor_state` の `polygon_name` は `source_timeout:scan_top`。LiDAR や前処理 (`top_laser_filter`) が止まったまま走り続けるのを防ぐ。シーケンサの走行は、`driver_watchdog_node` が先に一時停止する ([mg_drivers](../../mg_drivers/doc/driver_watchdog.md))。`ros2 param set /collision_monitor scan_top.stop_on_timeout false` で切り替えられる。
- **保護の外**: Web UI のジョイスティックなどの手動操作は `/cmd_vel` に直接出すので、`collision_monitor` と `velocity_smoother` を通らない。`behavior_server` (後退・旋回) も通らない。後退・旋回の安全は、`behavior_server` がローカルコストマップとフットプリントで先読みする衝突の確かめ (致死・未知のセルで中止) だけに頼る。ごく近い物 (前処理で落とす自車の箱の中) と LiDAR の面より低い物は見えないので、実機では、上 LiDAR から後方が台車の陰なく見えていることを確かめる。
- **急に現れた障害物の前で止まる余裕**: 目の前に人が出たとき、止まるまでに進む距離は、検出と制御の遅れのあいだ巡航速度で進む距離と、`max_decel` からの制動距離の和で、巡航速度で決まる。シミュレーションでは、飛び出した人の前で止まる余裕が小さい ([mg_scenario_test の既知の問題](../../mg_scenario_test/scenarios/README.md#既知の問題))。実機で、走行中に前方へ人が出たときに止まる位置を測り、余裕が足りなければ巡航速度 (アンカー `&v_max`) を下げる。
- **水平な 2D LiDAR の限界**: 低い障害物 (LiDAR の面より低いもの) は見えない。前方の低い物は、深度カメラ (`obstacle_stvl_layer`) だけが見るので、`collision_monitor` の停止の対象にならない。上り坂の地面を、障害物として見ることがある。実機で、段差や坂の手前で意図せず減速・停止しないか確認する。
