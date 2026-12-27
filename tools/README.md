# 開発・デバッグ・データ解析ツール群 (tools/)

本ディレクトリには、自律移動台車ロボット MG-01 の開発、センサデータの検証、rosbag 解析、SLAM・ナビゲーションのデバッグ用共通ライブラリおよび CLI ツール群が配置されています。

---

## ディレクトリ構成

```text
tools/
├── __init__.py
├── README.md               # 本ドキュメント
├── common/                 # 共通ライブラリパッケージ
│   ├── __init__.py
│   ├── bag.py             # rosbag 操作・デシリアライズ・メタデータ
│   ├── geo.py             # WGS84/UTM 座標変換・クォータニオン/Yaw変換・大圏距離
│   ├── map.py             # 地図 YAML/画像読込・Procrustes 剛体変換推定・座標変換
│   ├── cli.py             # CLI 出力パス解決 (--output, --output-to-bag-dir, --output-dir)
│   ├── pose_graph.py      # slam_gnss_2d 出力 (pose_graph.json / gnss_transform.yaml) の読込・補間・アンカー間の座標移動
│   ├── loc_metrics.py     # 自己位置推定の評価指標 (誤差・飛び・NEES・遅れ・復旧) ※numpy のみ
│   ├── scan_map.py        # スキャンと占有格子の地図の突き合わせ・光線追跡 ※numpy と scipy のみ
│   ├── map_align.py       # 点群の地図への照合、waypoint-tool のグループの読込・移動、剛体のずれの当てはめ ※numpy と scipy のみ
│   ├── waypoint_clearance.py # ウェイポイントと計画用地図の占有の距離 (地図の切り替えを追う) ※numpy と scipy のみ
│   ├── pose_continuity.py # map->odom の窓の中の変化 (自己位置監視の continuity と同じ量) ※numpy のみ
│   ├── odom_calib.py      # ホイールオドメトリ校正の計算 (窓ごとの相対移動の当てはめ) ※numpy のみ
│   ├── status_timeline.py # 診断のレベルの遷移とイベントの集計・整形 ※ROS 不要 (rosbag_summary.py が使う)
│   ├── event_timeline.py  # イベントログ (evt=...) の解析・結合・絞り込み・整形 ※ROS 不要。書式の読み取りは mg_utils.event_log
│   ├── nav_replay.py      # ナビの再生のゴールの読み込み、停止の連続、実機との一致率、致死セルの分け方 ※ROS 不要
│   ├── nav_timing.py      # 走行の時間的な健全性 (TF の打刻の差・Nav2 の警告・活動ごとの時間) の集計 ※ROS 不要 (rosbag_summary.py が使う)
│   ├── faults.py          # 故障注入定義 (YAML) の読込
│   ├── fault_apply.py     # 故障注入の計算 (numpy のみ。fault_injector.py が使う)
│   ├── offline_faults.py  # 故障注入定義を、自己位置監視のオフライン評価の定義に直す
│   ├── camera_ground.py   # 深度で見た地面の平面の当てはめと、カメラの取り付けの推定 ※numpy と scipy のみ
│   └── depth_ghost.py     # 深度の障害物検出の、浮いた塊と一過性の検出の計算 ※numpy と scipy のみ
├── datasets/localization/ # 自己位置推定の再生評価のデータセット定義 (地図・評価走行・真値の組)
├── doc/                   # ツールごとの詳細 (下の「ドキュメント」)
├── test/                  # tools のテスト (make test pkg=tools。[テスト](#テスト))
├── data/                  # 一時解析データ・可視化画像出力先 (Git追跡除外)
└── scripts/               # 実行可能 CLI スクリプト群
    ├── rosbag_summary.py            # rosbag 健全性・統計サマリー出力 (make bag-summary)
    ├── bag_summary.sh               # 上のラッパー (引数なしで使い方を表示)
    ├── plot_gnss_trajectory.py      # GNSS 軌跡・Fix状態・精度円・地図比較 (make bag-plot-gnss)
    ├── plot_lidar_scans.py          # LiDAR スキャン点群の 2D 画像化 (make bag-plot-scans)
    ├── generate_static_transforms.py # 対応点からの UTM -> map 剛体変換 (x,y,yaw) 算出
    ├── make_garden_world.py         # 植栽に囲まれた経路のワールドと地図を、配置の定義から作る (AMCL が弱い条件の再現用)
    ├── make_sim_gnss_transform.py   # シミュレータのワールド SDF から、GNSS ブリッジ用の gnss_transform.yaml を作る
    ├── measure_gnss_map_offset.py   # 地図と GNSS の場所ごとのずれを測る (make bag-gnss-map-offset / gnss-map-offset-analyze)
    ├── move_wptroj_groups.py        # waypoint-tool のプロジェクトのグループを剛体で動かし、別名で保存する
    ├── eval_gnss_heading.py         # GNSS のドップラー速度から求めた向きを、基準の向きと比べる
    ├── rosbag_modify_base.py        # rosbag 内特定トピック修正 (共分散付与等)
    ├── bag_to_json.py               # rosbag メッセージの JSON ダンプ
    ├── event_timeline.py            # イベントログをコンテナのログと rosbag から集めて時刻順の表にする (make log-events)
    ├── diff_bag_list.py             # 記録対象トピックと現在アクティブなトピックの比較
    ├── eval_slam.py                 # SLAM 出力の RTK(GNSS) 比較評価 (make bag-eval-slam)
    ├── eval_localization.py         # 自己位置推定 (EKF 融合) の評価 (make bag-eval-localization)
    ├── nav_replay.sh                # 実機の bag の区間でナビゲーションをオープンループで再生する (make bag-nav-replay。コンテナ内で実行)
    ├── nav_replay_goals.py          # 上で、実機と同じ時刻に同じゴールを送る
    ├── nav_replay_tf_static.py      # 上で、bag の /tf_static を出し続ける
    ├── eval_nav_replay.py           # ナビの再生の結果を実機の停止と比べる (make bag-eval-nav-replay)
    ├── run_localization_variant.sh  # 自己位置推定のパラメータ変種を rosbag 再生で評価 (ホスト側の入口)
    ├── measure_snapshot.sh          # 計測を、指定のコミットのコードの書き出しから make で実行 (計測中の編集を混ぜない)
    ├── localization_replay.sh       # 上記の本体 (コンテナ内で スタック起動・再生・記録・評価)
    ├── loc_init_pose.py             # 再生評価で AMCL と EKF の初期姿勢を真値から与える
    ├── loc_recorder.py              # 再生評価の出力をシミュレーション時刻で rosbag2 に記録する
    ├── fault_injector.py            # 再生評価で、センサ入力に故障を注入する (--faults。[doc](./doc/localization_evaluation.md#センサ故障の注入))
    ├── eval_localization_offline.py # 自己位置監視を、再生評価の記録でオフライン評価する ([doc](./doc/localization_evaluation.md#自己位置監視のオフライン評価))
    ├── eval_pose_continuity.py      # 走行の記録の map->odom の窓の中の変化の分布 (自己位置監視の continuity のしきい値を決める。使い方はスクリプトの冒頭)
    ├── eval_window_estimator.py     # 窓つきの推定器 (因子グラフ) の試作を、再生評価の記録の入力で回し、EKF と真値との誤差で比べる
    ├── lidar_odom_offline.sh        # 元の rosbag のスキャンから KISS-ICP で LiDAR オドメトリを作って記録する (上の 2 つの --lidar-odom 用。コンテナ内で実行)
    ├── loc_dataset.py               # データセット定義 (datasets/localization/) の読込
    ├── compare_localization.py      # 変種ごとの評価結果の比較表
    ├── run_localization_set.sh      # 評価セット (datasets/localization/sets/) の全条件で変種を再生評価する
    ├── run_localization_queue.py    # 複数の構成を、評価セットの全条件で試行単位の待ち行列にして再生評価する
    ├── compare_localization_set.py  # 評価セットの結果を、条件 × 名前の表にまとめる
    ├── analyze_particle_modes.py    # 再生評価の記録の AMCL の粒子を仮説に分け、仮説の数と正しい仮説の重みを時系列で出す
    ├── plot_scan_on_map.py          # スキャンを真値と推定の姿勢に置いて地図に重ねる (自己位置のずれの原因の調査)
    ├── analyze_scan_conditions.py   # スキャンが地図に対して位置を決めやすいか (一致率・帯の太さ・不安定さ・視界の重なり) を時系列で測る
    ├── plot_scenario.py             # シナリオテストの結果 (記録つき) の軌跡と時系列 (姿勢補正の直後の速度の指令の変化を含む)、構成どうしの比較を図にする (make scenario-plot)
    ├── rewrite_scans.py             # 記録のスキャンを、地図にない点を除く・地図への光線追跡に置き換える (ずれの原因の切り分け)
    ├── rewrite_gnss.py              # 記録の GNSS を真値のアンテナ位置に置き換え、記録の GNSS の誤差の大きさと相関時間を出す
    ├── calib_wheel_odom.py          # ホイールオドメトリのスケール・バイアス・遅れを走行ログから推定
    ├── calib_camera_ground.py       # 深度で見た地面から、カメラの取り付け角度を推定 (現地: make calib-camera、bag: make bag-calib-camera)
    ├── eval_depth_ghost.py          # 深度の障害物検出の、誤対応らしい検出 (一過性の検出・浮いた塊) を数える (make bag-eval-depth-ghost)
    ├── degrade_localization_map.py  # 測位用地図の加工 (線を太く、消す、局所的にずらす。AMCL が弱い状況の評価用)
    ├── add_keepout_to_map.py        # 地図に進入禁止の長方形を足す (計画用地図にだけ進入禁止がある状況のシナリオ用)
    ├── check_waypoint_clearance.py  # 計画用地図の占有に近すぎるウェイポイントを探す (余白・膨張を変えるときの確かめ。使い方はスクリプトの冒頭)
    ├── run_slam_variant.sh          # パラメータ変種のオフラインSLAM実行〜評価までを一括実行
    ├── patch_params.py              # コメント付きパラメータ YAML の値を書き換え
    ├── record.sh                    # rosbag 記録 (MCAP。状態監視のトピックも加える。-n で外す)
    ├── bag_play.sh                  # rosbag 再生
    └── record_topics_{slam,all,stereo,sim}.txt, record_topics.txt  # 記録するトピックの一覧 ([bag_tools.md](./doc/bag_tools.md))
```

## ドキュメント

使い方と実行例は `doc/` にツールの種類ごとに分けている。

| ファイル | ツール |
| :--- | :--- |
| [doc/bag_tools.md](./doc/bag_tools.md) | `rosbag_summary.py`、`plot_gnss_trajectory.py`、`plot_lidar_scans.py`、`rosbag_modify_base.py`、`bag_to_json.py`、`event_timeline.py`、`diff_bag_list.py`、`record.sh`、`bag_play.sh` |
| [doc/gnss_transform_tools.md](./doc/gnss_transform_tools.md) | `generate_static_transforms.py`、`measure_gnss_map_offset.py`、`move_wptroj_groups.py`、`make_sim_gnss_transform.py`、`eval_gnss_heading.py` |
| [doc/slam_evaluation.md](./doc/slam_evaluation.md) | `eval_slam.py`、`run_slam_variant.sh`、`patch_params.py` |
| [doc/nav_replay.md](./doc/nav_replay.md) | `nav_replay.sh`、`nav_replay_goals.py`、`nav_replay_tf_static.py`、`eval_nav_replay.py` |
| [doc/localization_evaluation.md](./doc/localization_evaluation.md) | `eval_localization.py`、`run_localization_variant.sh`、故障注入、`eval_localization_offline.py` |
| [doc/wheel_odom_calibration.md](./doc/wheel_odom_calibration.md) | `calib_wheel_odom.py` |
| [doc/camera_tools.md](./doc/camera_tools.md) | `calib_camera_ground.py`、`eval_depth_ghost.py` |
| [doc/common_library.md](./doc/common_library.md) | `tools/common/` の共通モジュール |

## 出力先ディレクトリと保存先切り替え

本ツール群および `make bag-*` コマンドは、出力成果物（Markdown、PNG画像等）の保存先を柔軟に制御できます。

- **デフォルト (未指定)**:
  - 対象 rosbag と同じディレクトリに保存されます（例: `summary.md`, `gnss_trajectory.png`, `lidar_scans_plot.png`）。
  - rosbag ディレクトリ内に結果を永続的に残しておきたい場合に最適です。
- **`tools/data/` への保存 (`TO_TOOLS=1`、`TOOLS=1`、または `OUT_DIR=tools`)**:
  - `tools/data/` 配下に保存されます。
  - `tools/data/` は `.gitignore` されているため、Git作業ツリーを汚さずに一時解析データや画像を保存・確認できます。
- **任意ディレクトリへの保存 (`OUT_DIR=<dir>`)**:
  - 指定したディレクトリに出力されます（ディレクトリが存在しない場合は自動作成）。
- **特定ファイルへの直接保存 (`OUT=<file>` / `-o <file>`)**:
  - ファイル名やパスを完全に指定して出力します。

## テスト

`tools/test/` に、共通モジュールと指標の単体テストがあります。

```bash
make test pkg=tools
```

| テスト | 対象 |
| :--- | :--- |
| `test_loc_metrics.py` | 自己位置推定の評価指標 (`common/loc_metrics.py`) |
| `test_odom_calib.py` | ホイールオドメトリの校正の計算 (`common/odom_calib.py`) |
| `test_event_timeline.py` | イベントログの解析・結合・絞り込み・整形 (`common/event_timeline.py`) |
| `test_nav_replay.py` | ナビの再生のゴールの読み込み、停止の連続、一致率、致死セルの分け方 (`common/nav_replay.py`) |
| `test_status_timeline.py` | 診断のレベルの遷移とイベントの集計・整形 (`common/status_timeline.py`) |
| `test_faults.py`、`test_fault_apply.py` | 故障注入の定義の読込と計算 |
| `test_offline_faults.py` | 故障注入の定義の、自己位置監視のオフライン評価への変換 |
| `test_pose_graph.py` | `pose_graph.json` の読込・補間 |
| `test_map_helpers.py` | 地図の読込と `map_list.txt` |
| `test_static_transform.py` | 静的な座標変換の合成 (`common/geo.py`) |
| `test_scan_map.py` | スキャンと地図の突き合わせ・光線追跡 (`common/scan_map.py`) |
| `test_compare_localization.py` | 変種の比較表 |
| `test_compare_localization_set.py` | 評価セットの読み込みと、条件をまたいだ集計 |
| `test_patch_params.py` | パラメータ YAML の書き換え |
| `test_sim_gnss_transform.py` | シミュレータの `gnss_transform.yaml` の生成 |
| `test_static_transform.py` | 静的な座標変換の合成 (`common/geo.py`) |
| `test_scan_map.py` | スキャンと地図の突き合わせ・光線追跡 (`common/scan_map.py`) |
| `test_map_align.py` | 点群の地図への照合・グループの読込と移動・剛体のずれの当てはめ (`common/map_align.py`) |
| `test_waypoint_clearance.py` | ウェイポイントと計画用地図の占有の距離、地図の切り替えの追跡 (`common/waypoint_clearance.py`) |
