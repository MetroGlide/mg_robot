# ナビの再生 (rosbag でナビゲーションを動かす)

実機の走行の rosbag を再生し、記録と同じセンサ入力で、実機と同じ設定・BT のナビゲーション (コストマップ・計画・RPP・BT) を動かします。止まった瞬間のコストマップ・経路・RPP の衝突の予測を、実機のコストマップを記録していない bag でも見られます。設定の変種 (`nav2_params.yaml`) を差し替えて、停止の回数を比べることもできます。一覧は [tools の README](../README.md)。

| スクリプト | 役割 |
| :--- | :--- |
| `nav_replay.sh` | コンテナ内の本体。ナビゲーションと LiDAR の前処理を起動し、bag の区間を再生して、ゴールを送り、結果を記録する (`make bag-nav-replay`) |
| `nav_replay_goals.py` | 実機と同じ時刻に同じゴールを送る。ゴールはイベントログの `nav.goal_sent`、向きは waypoint.yaml、BT はモードごとにシーケンサと同じ XML |
| `nav_replay_tf_static.py` | bag の `/tf_static` を出し続ける (`/tf_static` は bag の先頭に 1 回だけあるので、途中から再生すると届かない) |
| `eval_nav_replay.py` | 再生の結果を実機の記録と比べる。変種の再生を並べて比べる (`make bag-eval-nav-replay`) |

計算 (ゴールの読み込み、停止の連続、一致率、致死セルの分け方) は `tools/common/nav_replay.py` (ROS 不要)。

## 仕組みと限界

- **オープンループ**: ロボットの姿勢は記録の `/tf` (`map`→`odom`→`base_footprint`) のままで、再生側の速度指令では動かない。自己位置推定は動かさず、記録の推定を使う
- 入力は記録の `/scan_top_lidar` (前処理 `laser_filters` を再生側で通す)、深度の障害物点 (`/obstacle_detection_3d_node/points_obstacle`)、`/odom`、`/tf`。時刻はシミュレーション時刻 (`--clock`)
- 再現できるもの: コストマップ (深度の障害物層の記憶と消え方を含む)、その時点の計画、RPP の衝突の予測、塞がりの判定。実機の停止とどれだけ重なるかを、評価の一致率で確かめる
- 再現できないもの:
  - 再生の BT が、実機と別の状態になった後の動き。たとえば再生側がリカバリーで後退しても、ロボットは記録どおりに動く。再生だけの停止や、前進なしの失敗 (`Failed to make progress`) が出る
  - 実機の CPU に依存する事象 (ゴールの受理の時間切れなど)
  - 地図の切り替え。計画用地図は区間ごとに 1 枚を指定する。切り替え (`load_map`) をまたぐ区間は分けて再生する
- 開発 PC の負荷で周期が遅れないよう、既定では実時間より遅く再生する (`RATE`)
- 実機や他のコンテナと混ざらないよう、ループバックだけで通信する。ループバックではマルチキャストが使えず、Cyclone DDS の参加者の番号の上限 (既定) がナビのノードの数に足りないので、`nav_replay.sh` の中で上限を上げた設定を使う

## 使い方

```bash
# 14:48:50 (JST) から 550 s を、その区間の計画用地図で再生する (出力: tools/data/nav_replay/wp83_88)
make bag-nav-replay BAG=/root/ros2_data/rosbag/TC2026/20261129/record_all_20261129_050829 \
  START=2026-11-29T14:48:50+09:00 DURATION=550 \
  PLANNING_MAP=/root/ros2_data/map_for20261129/Region5_kinshi.yaml \
  WAYPOINT=/root/ros2_data/map_for20261129/waypoint.yaml \
  OUT=/app/tools/data/nav_replay/wp83_88

# 設定の変種で同じ区間を再生する
make bag-nav-replay ... NAV2_PARAMS=/app/tools/data/nav_variants/nav2_params_xxx.yaml OUT=/app/tools/data/nav_replay/wp83_88_xxx

# 実機と比べる (変種を並べると、変種どうしも比べる)
make bag-eval-nav-replay BAG=<bag> REPLAYS="base=/app/tools/data/nav_replay/wp83_88 xxx=/app/tools/data/nav_replay/wp83_88_xxx"
```

| 引数 | 内容 |
| :--- | :--- |
| `START` | 再生の始まり。bag の先頭からの経過秒か、タイムゾーンつきの ISO 8601 の時刻 |
| `DURATION` | 再生する長さ (記録の時間) [s] |
| `PLANNING_MAP` | その区間で使われていた計画用地図。切り替えの時刻と地図は `make log-events BAG=<bag>` の `action.started type=load_map` と、waypoint.yaml の `load_map` で分かる |
| `WAYPOINT` | 走行で使った waypoint.yaml (ゴールの向き) |
| `NAV2_PARAMS` | 差し替える `nav2_params.yaml` (省略時は `mg_navigation/params/nav2_params.yaml`) |
| `LASER_FILTER` | 差し替える LiDAR の前処理の設定 (省略時は `mg_drivers/params/top_laser_filter.yaml`) |
| `RATE` | 再生速度 |
| `EVENTS` | イベントログの CSV (省略時は bag の `/rosout`・`/events` から作る) |

再生は今の作業ツリーの設定を使う。記録の後に設定が変わっていると、実機の停止と合わなくなる。再生の仕組みが記録を再現しているかを確かめるときは、記録の当時の設定 (`git show <当時のコミット>:<パス>` で書き出したもの) を `NAV2_PARAMS`・`LASER_FILTER` に渡し、一致率を見る。そのうえで今の設定の再生と並べると、記録の後の変更の効果を比べられる。

再生のたびに、ナビのパッケージ (`mg_msgs`・`mg_navigation`・`mg_waypoint_navigation`) を作業ツリーのソースから増分ビルドする (`BUILD_PKGS` で変えられる)。

出力 (`OUT`): `output/` (再生の記録。`/rosout`、`/plan`、`/navigation/committed_path`、`/cmd_vel_nav`、`/collision_monitor_state`、`/local_costmap/costmap_raw`、`/local_costmap/published_footprint`)、`replay.yaml` (再生の条件)、`nav2_params.yaml` (使った設定)、各ノードのログ。

## 評価 (`eval_nav_replay.py`)

| 出力 | 内容 |
| :--- | :--- |
| `eval_nav_replay.md`・`.json` | 再生ごとの停止の回数 (1 s 未満の数)・時間、実機の停止との一致率と偶然の一致、待ちの時間切れ・前進なし・後退・首振りの回数、停止の原因のセルの内訳 |
| `timeline.png` | 実機と再生の停止の時間帯 |
| `scenes.png` | 実機とも重なる停止のうち長いものの、停止の始まりのローカルコストマップ (最初の再生) |

- **停止**: RPP の衝突の予測の警告 (`controller_server` の `detected collision ahead`) の連続。実機は元の bag の `/rosout`、再生は再生の記録の `/rosout`
- **一致率**: 実機の停止のうち、再生でも重なる停止があった割合。再生の時刻をずらしたときの一致率 (偶然の一致) と並べ、偶然より十分高いときだけ再生の結果を使う
- **停止の原因のセル**: 再生の停止の始まりのローカルコストマップの致死セルを、ロボット座標の前方・横の箱に分け、今のセンサの点 (LiDAR は前処理と同じ近距離の下限と自車の箱を除いたもの、深度の障害物点) が近くにあるか (`*_seen`) / ないか (`*_kept`) で数える。`*_kept` は、センサの今の視野の外で、前の検出から残っているセル (誤検出という意味ではない)
- 箱で数える近似で、RPP の予測の円弧に沿ったフットプリントの判定そのものではない。`none_in_regions` は、箱の外 (円弧・その場の回転の掃引) か、記録の周期の間だけのセルによる停止
- 起動の前置きは `--skip` で除く。変種を並べるときは、記録の時間が重なる範囲で比べる
