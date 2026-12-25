# AIエージェント向け開発ガイドライン (AGENTS.md)

本ドキュメントは、AntigravityやGitHub CopilotをはじめとするすべてのAIエージェントが本プロジェクトで作業を行う際のガイドラインとコンテキストをまとめたものです。

---

## 共通基本ルール

すべてのAIエージェントは、以下のルールを厳守してください。

1. **日本語でのコミュニケーション**
   - チャットでの回答、コードへのコメント、ドキュメントの記述（Artifacts含む）はすべて**日本語**で行ってください。
   - 和語を使わず、熟語とカタカナ語で説明すること。
   - セッション内での用語定義は避け、一般的な専門用語を使用すること。定義した用語は毎回簡潔に説明すること。
2. **計画の事前合意**
   - ユーザーから「計画」や「方針」を求められた場合、勝手にコード編集などの実装フェーズへ進まないでください。まずは提案を行い、ユーザーの合意を得てから次のステップに進んでください。
3. **ファイル・Git操作の制限**
   - 明示的な指示がない限り、ファイルの削除や `git` 操作（コミット、プッシュなど）は行わないでください。
4. **差分記録コメントの禁止**
   - コメントはコード自体の意図やロジックのみを簡潔に記載してください。変更履歴や差分記録（例: `// Modified by AI`）をコメントとして残すことは禁止します。
5. **最小限の変更**
   - 指示された内容と無関係な箇所の変更や、不要なコード整形、指示のないリンターエラーの修正は行わないでください。
6. **後方互換性**
   - 特段の指示がない限り、後方互換性は考慮しません。
7. **PEP8 / Google C++ Style Guide**
   - PythonコードはPEP8、C++コードはGoogle C++ Style Guideに従ってください。
8. **環境不備の隠蔽禁止と厳格なImport（PEP8準拠）**
   - パッケージやメッセージの依存関係は事前に解決されていることを前提とします。
   - `ImportError` を `try-except` で握りつぶすような実装や、関数内での遅延importは**一切禁止**します。すべてのimportはファイル先頭で行い、エラーになる場合はそのままクラッシュさせてください。

---

## プロジェクト概要

チーム MetroGlide による自律移動台車ロボット MG-01 の開発プロジェクト。詳細は [README.md](./README.md) を参照。

## 実行環境

**ローカルにROS2環境はありません。全操作はDockerコンテナ内で行います。**

```bash
make develop          # developコンテナ起動（バックグラウンド）
make shell-develop    # developコンテナにbashアクセス
make shell svc=slam   # 実行中コンテナにアクセス
make build-robot      # 実機向け一括ビルド（Gazeboシミュレータ完全除外）
make build svc=slam   # イメージビルド（collect_deps.sh自動実行）
make test             # 全テスト実行
make test pkg=<pkg>   # 特定パッケージのテスト
make test-cpp         # C++ の gtest (pkg=<パッケージ名> で絞り込み)
make bag-summary      # .env指定のrosbagを解析し同ディレクトリにsummary.mdを出力
make bag-plot-gnss    # GNSS軌跡・Fix状態・精度を可視化（CIRCLES=1で精度円、SCALE=10で倍率指定、TO_TOOLS=1でtools/data/保存）
make bag-plot-gnss-map  # MAP_PATH/map_list.txtの地図群に、gnss_transform.yamlで変換したGNSSの位置・精度を重ねて描画（CIRCLES=1, SCALE=10, TO_TOOLS=1対応）
make bag-plot-scans   # LiDARスキャン点群を2D画像化（NODES=1:20等でノード指定）
make bag-eval-slam SLAM_DIR=<SLAM出力>  # SLAM出力をRTK(GNSS)と比較して評価
make bag-eval-localization BAG=<bag> [GT_DIR=<SLAM出力>]  # 自己位置推定(EKF融合)の評価。滑らかさ・真値との誤差・NEES・AMCL遅延
tools/scripts/run_localization_variant.sh <名前> [ekf.KEY=V amcl.KEY=V ...]  # 自己位置推定のパラメータ変種をrosbag再生で評価（実機不要。tools/README.md）
make bag-nav-replay BAG=<bag> START=<秒|時刻> DURATION=<秒> PLANNING_MAP=<yaml> WAYPOINT=<yaml> OUT=<dir>  # 実機のbagでナビをオープンループで再生（停止の原因のコストマップを見る。make bag-eval-nav-replay で実機と比べる。tools/doc/nav_replay.md）
make waypoint-validate  # ウェイポイントのファイルを走行前に検証（WAYPOINT=<yaml>、開発PCでロボット用の地図を調べるときは MAP_DIR=<dir>）
make scenario-validate  # シナリオYAMLの静的検証（シミュレータ不要）
make scenario-test SCENARIO=<名前|パス>  # Gazebo+Nav2を起動して1本実行（ヘッドレス、GUI=1で表示）。詳細は mg_scenario_test/README.md
make scenario-test-all TIER=smoke  # 回帰テストをスタック起動し直しで一括実行（TIER省略で全件。実装変更後はsmokeを実行）
make scenario-test SCENARIO=<名前> ROBOT=<実機PCのIP>  # シミュレータは開発PC、ナビゲーションスタックは実機PCで実行（scenario-test-allにも指定可。mg_scenario_test/README.md）
make scenario-plot RESULT=<結果のdir>  # 記録つきのシナリオの結果を図にする (COMPARE="<dir>=<名前> ..." で構成どうしを比較)
make scenario-env GUI=1  # attach用にシミュレータ+ナビゲーションを起動したままにする（make scenario-test-attach で起動し直さずに実行。Web UI の Scenario Test ページからも操作可）
```

`make help` でターゲット一覧を表示できる。`Makefile` はエントリポイントで、ターゲットは `make/*.mk` に分類して書く（引数は各ターゲット上のコメントに書き、行末の `## 説明` が help に載る）。

make ターゲットと compose サービスの全一覧は [doc/commands.md](./doc/commands.md)、`.env` の変数は [doc/environment.md](./doc/environment.md)、システム構成は [doc/system_architecture.md](./doc/system_architecture.md)。

コンテナ内でROS2コマンドを使う場合:

```bash
source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash
```

ホスト→コンテナのマウント: `/home/chuson/ros_workspace/mg_robot/` → `/app/`

## コーディングスタイル

- Python: PEP8 / C++: Google C++ Style Guide
- パッケージ: モノレポ構成（`/app/` 以下が各ROSパッケージ）

## パッケージ構成

パッケージの一覧と役割は [README.md](./README.md#リポジトリ構成)。作業で注意する点:

- `slam_gnss_2d` が**現役のSLAM** (GNSS 拘束付き)。`mg_slam` は slam_toolbox 版と地図のプレビュー。
- `nav2_pkg` は**カスタム修正済み**のNav2（アップストリームと差分あり）。`geometry2_pkg` は上流の `tf2` の取り込み（apt が追いついたら削除）。どちらも文書を含めて変更しない。
- 上流のファイルを変更したことを示す1行（`Modified by ...`）は、ライセンス上の表示なので、差分記録コメントの禁止の例外とする（[THIRD_PARTY_NOTICES.md](./THIRD_PARTY_NOTICES.md)）。
- `mg_simulator_client`（Unityシミュレータ用）は現在未使用。
- `mg_navigation` の自己位置推定の構成は [doc/localization.md](./mg_navigation/doc/localization.md)。
- `localization_supervisor` (と `localization_supervisor_msgs`) はロボットに依存しないフレームワークで、`mg_*` に依存させない (テストで確かめている)。MG 固有の設定・launch・部品は `mg_localization_supervisor` に置く。

## 重要なコード規約

### launch ファイル

launch引数は `LaunchArgumentCreator` 経由で定義する（[mg_utils/launch_argument.py](./mg_utils/mg_utils/launch_argument.py)）。使っていない既存のlaunchもあるが、新規・変更するlaunchでは使う（ロボット非依存の `sim_scenario_test` は意図的に使わない）:

```python
from mg_utils.launch_argument import LaunchArgumentCreator

def generate_launch_description():
    arg = LaunchArgumentCreator()
    simulation = arg.create("simulation", default="true")
    return LaunchDescription([
        *arg.get_created_declare_launch_args(),
        ...
    ])
```

`SIMULATION` 環境変数で実機/シミュを切り替え: `EnvironmentVariable("SIMULATION")`

### パラメータYAML

```yaml
node_name:
  ros__parameters:
    param_key: value
```

## カスタムメッセージ・サービス

定義ファイル: [mg_msgs/msg/](./mg_msgs/msg/)、[mg_msgs/srv/](./mg_msgs/srv/)

## mg_ui

構成・使い方は [mg_ui/README.md](./mg_ui/README.md)、フロントエンドの開発ガイド（層構成、依存の向き、ROS 通信と機能追加のルール）は [mg_ui/mg_web_ui/doc/frontend_development.md](./mg_ui/mg_web_ui/doc/frontend_development.md)、system_manager は [mg_ui/mg_system_manager/doc/system_manager.md](./mg_ui/mg_system_manager/doc/system_manager.md) を参照。

| サブパッケージ      | 技術                                            |
| ------------------- | ----------------------------------------------- |
| `mg_web_ui`         | React 18 + TypeScript + Vite + Tailwind CSS     |
| `mg_system_manager` | FastAPI + Docker SDK（`python3 -m mg_system_manager`） |

変更後は `make ui-lint` と `make ui-test` を実行する。

## ドキュメントの構成

- プロジェクト全体: [README.md](./README.md)（入口）と [doc/](./doc/)（システム構成・Docker・コマンド・環境変数・運用手順）
- 状態監視（diagnostics）とイベントログの規約: [doc/monitoring.md](./doc/monitoring.md)。診断は `diagnostic_updater` で出し、判定は発信元のノードが1回だけ行う。イベントは `evt=<domain>.<event> key=value` の書式で出す。ソースにロボットのバージョン名（`mg01` など）を書かない
- 書き方の規約 (文書の種類、値を書かない、1 つの事実は 1 か所): [doc/documentation_guide.md](./doc/documentation_guide.md)。設定値・既定値は文書に書かず、yaml・launch・`.env.example` を正とする
- 着手していない拡張のアイデア (構想): [doc/ideas/](./doc/ideas/README.md)。実装の前のアイデアや、見送った案はここに残し、パッケージの文書には混ぜない。着手したら設計を正式な文書に移して削除する
- パッケージごと: パッケージルートの `README.md`（役割・ノード・launch・使い方の入口）と、詳細を書く `doc/`（ディレクトリ名は `doc/` に統一）
- パッケージ固有の開発ルールは、そのパッケージの `README.md` または `doc/` に書き、パッケージ内に `AGENTS.md` を新設しない。本ファイルには要点とリンクだけを載せる
- コードを変更したときは、対応する README・doc（launch引数の名前、トピック名、パラメータの意味や関係など）も実装に合わせて更新する

## テスト

```bash
make test             # Dockerコンテナ内で全パッケージテスト
make test pkg=mg_waypoint_navigation
```

## rosbag データと統計サマリー (summary.md)

デバッグや走行ログ・センサデータの調査を行う際は、以下のルールとツールを活用してください。

1. **ディレクトリ内の既存統計情報 (`summary.md`) の確認**:
   - 各 rosbag ディレクトリ内には、事前に解析された統計サマリーファイル（`summary.md`）が配置されている場合があります。
   - **巨大な rosbag を都度全件走査・解析し直す前に、まず該当ディレクトリ内に `summary.md` が存在するか確認し、その内容を参照してください。**
   - `summary.md` には、トピック一覧、周波数、通信ドロップ警告、GNSSのRTK Fix率や精度統計（min/max/mean/median/95%）、精度ヒストグラム、オドメトリ積算距離などがまとめられています。

2. **統計サマリーの生成・更新**:
   - `.env` で指定された rosbag (`ROSBAG_FILE` または `BAG_PATH`) のサマリーを同じディレクトリに生成/更新する場合:
     ```bash
     make bag-summary
     ```
   - 任意の rosbag パスを指定して生成する場合:
     ```bash
     make bag-summary BAG=/root/ros2_data/rosbag/TC2026/20260913/record_all_20260913_055508
     ```
   - これにより、対象 rosbag と同じディレクトリに `summary.md` が保存され、コンソールにも要約が表示されます。

## 開発・デバッグ用ツール群 (`tools/`)

データ解析、GNSS軌跡可視化、LiDARスキャン確認などの各種デバッグ用ツールが `tools/scripts/` に整備されています。
**デバッグやデータ調査を行う際は、都度使い捨てスクリプトを作成せず、まず `tools/` 配下に用意されている既存ツール群を活用してください。**

詳細は [tools/README.md](./tools/README.md) を参照。

| スクリプト | 役割 |
| :--- | :--- |
| `tools/scripts/rosbag_summary.py`<br>(`make bag-summary`) | rosbagの通信健全性・GNSS Fix率・精度統計・ヒストグラム出力 |
| `tools/scripts/plot_gnss_trajectory.py`<br>(`make bag-plot-gnss`) | GNSS軌跡・Fix状態・精度の可視化、オドメトリ比較、地図画像オーバーレイ |
| `tools/scripts/plot_lidar_scans.py`<br>(`make bag-plot-scans`) | LiDARスキャン点群の2D画像化・SLAMノード調査 |
| `tools/scripts/generate_static_transforms.py` | 地図とGNSSの対応点から剛体変換 (x,y,yaw) を算出 |
| `tools/scripts/rosbag_modify_base.py` | rosbag内の特定トピック修正・書き換え |
| `tools/scripts/bag_to_json.py` | rosbagの指定トピック/全メッセージのJSONダンプ |
| `tools/scripts/eval_slam.py`<br>(`make bag-eval-slam`) | SLAM出力をRTK(GNSS)と比較して評価 |
| `tools/scripts/measure_gnss_map_offset.py`<br>(`make bag-gnss-map-offset`) | 走行のスキャンを地図に照合し、地図とGNSSの場所ごとのずれを測る・全体とグループごとの剛体に分けて当てはめる |
| `tools/scripts/move_wptroj_groups.py` | waypoint-toolのプロジェクトのグループを剛体で動かし、別名で保存する（ずれの計測の「直す動き」を当てる） |
| `tools/scripts/run_slam_variant.sh` | SLAMのパラメータ変種をオフライン実行して評価まで一括実行 |
| `tools/scripts/make_sim_gnss_transform.py` | シミュレータのワールドSDFからGNSSブリッジ用の`gnss_transform.yaml`を生成 |
| `tools/scripts/eval_localization.py`<br>(`make bag-eval-localization`) | 自己位置推定の評価（滑らかさ・真値との誤差・NEES・AMCL遅延・故障からの復旧） |
| `tools/scripts/run_localization_variant.sh` | 自己位置推定のパラメータ変種をrosbag再生で評価（センサ故障の注入にも対応）。データセットは`tools/datasets/localization/` |
| `tools/scripts/eval_localization_offline.py` | 自己位置監視の判定と総合を、再生評価の記録で実時間を待たずに評価（記録した標本への故障注入、プロファイルの比較） |
| `tools/scripts/nav_replay.sh`<br>(`make bag-nav-replay`)、`eval_nav_replay.py`<br>(`make bag-eval-nav-replay`) | 実機のbagの区間でナビ（コストマップ・計画・RPP・BT）をオープンループで再生し、実機の停止と比べる。停止の原因のコストマップの確認と、ナビの設定の変種の比較 |
| `tools/scripts/plot_scenario.py`<br>(`make scenario-plot`) | シナリオテストの結果 (記録つき) の軌跡・時系列と、構成どうしの比較を図にする |
| `tools/scripts/calib_wheel_odom.py` | 走行ログとSLAM出力からホイールオドメトリのスケール・バイアス・遅れを推定 |
| `tools/scripts/calib_camera_ground.py`<br>(`make calib-camera` / `make bag-calib-camera`) | 深度で見た地面から、カメラの取り付け角度 (URDF の roll・pitch・z) を推定 (現地では平らな床に止めて起動) |
| `tools/scripts/eval_depth_ghost.py`<br>(`make bag-eval-depth-ghost`) | 深度の障害物検出の、誤対応らしい検出 (一過性の検出・浮いた塊) を数える。カメラ設定の比較に使う |

### 解析結果・可視化画像の保存先切り替え

`make bag-*` コマンドおよび解析ツールは、出力先の切り替えに対応しています：
- **デフォルト**: rosbag と同じディレクトリに保存（例: `summary.md`, `gnss_trajectory.png`, `lidar_scans_plot.png`）
- **`TO_TOOLS=1` または `OUT_DIR=tools`**: `tools/data/` ディレクトリに保存（Git追跡除外されているため、一時調査・確認に推奨）
- **`OUT_DIR=<dir>`**: 任意ディレクトリに保存
- **`OUT=<file>`**: 指定ファイルパスに直接保存
