# AIエージェント向け開発ガイドライン (AGENTS.md)

本ドキュメントは、AntigravityやGitHub CopilotをはじめとするすべてのAIエージェントが本プロジェクトで作業を行う際のガイドラインとコンテキストをまとめたものです。

---

## 共通基本ルール

すべてのAIエージェントは、以下のルールを厳守してください。

1. **日本語でのコミュニケーション**
   - チャットでの回答、コードへのコメント、ドキュメントの記述（Artifacts含む）はすべて**日本語**で行ってください。
   - 専門用語や仕組みの名称は、英語を直訳した和語（例: 門、監督）にせず、熟語またはカタカナ語で書くこと。それ以外の文章は自然な日本語でよい。
   - セッション内での用語定義は避け、一般的な専門用語を使用すること。定義した用語は毎回簡潔に説明すること。
2. **計画の事前合意**
   - ユーザーから「計画」や「方針」を求められた場合、勝手にコード編集などの実装フェーズへ進まないでください。まずは提案を行い、ユーザーの合意を得てから次のステップに進んでください。
3. **ファイル・Git操作の制限**
   - 明示的な指示がない限り、ファイルの削除や、リポジトリの状態を変える `git` 操作（コミット、プッシュ、ブランチの切り替え、リセットなど）は行わないでください。`git status`・`git diff`・`git log` などの参照は、指示がなくても行ってかまいません。
   - 例外として、ユーザーが承認した計画の実行中は、作業ブランチで区切りごとにコミットしてかまいません。プッシュは、計画の実行中でも指示を待ってください。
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
make test             # 全テスト実行
make test pkg=<pkg>   # 特定パッケージのテスト
make test-cpp         # C++ の gtest (pkg=<パッケージ名> で絞り込み)
make scenario-validate  # シナリオYAMLの静的検証（シミュレータ不要）
make scenario-test-all TIER=smoke  # 回帰テストをスタック起動し直しで一括実行（TIER省略で全件。ただし known_issue と measurement のタグは除外し、KNOWN=1・MEASURE=1 で含める。実装変更後はsmokeの実行を提案し、ユーザーの指示を受けてから起動する）
```

`make help` でターゲット一覧を表示できる。`Makefile` はエントリポイントで、ターゲットは `make/*.mk` に分類して書く（引数は各ターゲット上のコメントに書き、行末の `## 説明` が help に載る）。

make ターゲットと compose サービスの全一覧は [doc/commands.md](./doc/commands.md)、`.env` の変数は [doc/environment.md](./doc/environment.md)、システム構成は [doc/system_architecture.md](./doc/system_architecture.md)。

コンテナ内でROS2コマンドを使う場合:

```bash
source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash
```

ホスト→コンテナのマウント: `/home/chuson/ros_workspace/mg_robot/` → `/app/`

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

## mg_ui

構成・使い方は [mg_ui/README.md](./mg_ui/README.md)、フロントエンドの開発ガイド（層構成、依存の向き、ROS 通信と機能追加のルール）は [mg_ui/mg_web_ui/doc/frontend_development.md](./mg_ui/mg_web_ui/doc/frontend_development.md)、system_manager は [mg_ui/mg_system_manager/doc/system_manager.md](./mg_ui/mg_system_manager/doc/system_manager.md) を参照。

変更後は `make ui-lint` と `make ui-test` を実行する。

## ドキュメントの構成

- プロジェクト全体: [README.md](./README.md)（入口）と [doc/](./doc/)（システム構成・Docker・コマンド・環境変数・運用手順）
- 状態監視（diagnostics）とイベントログの規約: [doc/monitoring.md](./doc/monitoring.md)。診断は `diagnostic_updater` で出し、判定は発信元のノードが1回だけ行う。イベントは `evt=<domain>.<event> key=value` の書式で出す。ソースにロボットのバージョン名（`mg01` など）を書かない
- 書き方の規約 (文書の種類、値を書かない、1 つの事実は 1 か所): [doc/documentation_guide.md](./doc/documentation_guide.md)。設定値・既定値は文書に書かず、yaml・launch・`.env.example` を正とする
- 着手していない拡張のアイデア (構想): [doc/ideas/](./doc/ideas/README.md)。実装の前のアイデアや、見送った案はここに残し、パッケージの文書には混ぜない。着手したら設計を正式な文書に移して削除する
- パッケージごと: パッケージルートの `README.md`（役割・ノード・launch・使い方の入口）と、詳細を書く `doc/`（ディレクトリ名は `doc/` に統一）
- パッケージ固有の開発ルールは、そのパッケージの `README.md` または `doc/` に書き、パッケージ内に `AGENTS.md` を新設しない。本ファイルには要点とリンクだけを載せる
- コードを変更したときは、対応する README・doc（launch引数の名前、トピック名、パラメータの意味や関係など）も実装に合わせて更新する

## rosbag データと統計サマリー (summary.md)

デバッグや走行ログ・センサデータの調査を行う際は、以下のルールとツールを活用してください。

1. **ディレクトリ内の既存統計情報 (`summary.md`) の確認**:
   - 各 rosbag ディレクトリ内には、事前に解析された統計サマリーファイル（`summary.md`）が配置されている場合があります。
   - **巨大な rosbag を都度全件走査・解析し直す前に、まず該当ディレクトリ内に `summary.md` が存在するか確認し、その内容を参照してください。**
   - `summary.md` には、トピック一覧、周波数、通信ドロップ警告、GNSSのRTK Fix率や精度統計（min/max/mean/median/95%）、精度ヒストグラム、オドメトリ積算距離などがまとめられています。

## 開発・デバッグ用ツール群 (`tools/`)

データ解析、GNSS軌跡可視化、LiDARスキャン確認などの各種デバッグ用ツールが `tools/scripts/` に整備されています。
**デバッグやデータ調査を行う際は、都度使い捨てスクリプトを作成せず、まず `tools/` 配下に用意されている既存ツール群を活用してください。**

詳細は [tools/README.md](./tools/README.md) を参照。
