# mg_ui

MG-01 の状態の表示と操作のための UI。ブラウザ (タブレットを含む) から、ロボットの状態の確認、ウェイポイントの走行、SLAM、シナリオテスト、サービスの起動・停止ができる。

## パッケージ構成

| パッケージ | 内容 |
| :--- | :--- |
| `mg_web_ui` | React のフロントエンドと、静的配信の HTTP ノード (`http_server_node.py`、`web_ui.launch.py`) |
| `mg_system_manager` | docker compose のサービスの操作、地図の保存、UI の設定、ログの配信を行う FastAPI のサーバ |

```
ブラウザ ── WebSocket :8765 ──► foxglove_bridge ──► ROS 2 (トピック・サービス)
   │
   ├── HTTP :8080 ──► http_server_node (フロントエンドの配信)
   └── HTTP/WebSocket :8001 ──► system_manager ──► docker compose (サービスの起動・停止、ログ)
```

正常性の診断 (`/diagnostics_agg`) とイベント (`/events`) は [mg_diagnostics](../mg_diagnostics/README.md) が配信する。新 UI (`/ops`) が表示し、色は診断のレベルで決める。

## 画面

### 新 UI (`/ops`)

地図を全面に置き、計器と操作を重ねる UI。ライト/ダークのテーマを端末ごとに切り替えられる。旧ページ (下の表) への移行の途中で、両方を残している
([移行の ToDo](./mg_web_ui/doc/ui_migration_todo.md))。上部バーのユースケース (Waypoint / SLAM / SLAM-GNSS-2D / Scenario Test)、センサ、システムで切り替える。

| パス | 内容 |
| :--- | :--- |
| `/ops/waypoint` | ウェイポイントの走行。CPU・自己位置・GNSS (NavPVT か NavSatFix。押すと緯度経度・UTM・精度・PDOP の詳細)・速度、走行の進捗 (開始・停止・一時停止) と状態ランプ・直近の状態の変化、センサ・トピック・ノードの状態、手動のゴールと初期姿勢の指定 (初期姿勢は、照合ありと照合なしを選べる。[自己位置推定](../mg_navigation/doc/localization.md#手動の初期姿勢))、Nav2 のゴール状態・ライフサイクルの確認、旧 Actions 相当の操作 (番号の指定、走行モードと速度の上限 (途中から走り直すときの区間の設定の合わせ込み)、AMCL・GNSS・GNSS primary (GNSS を主に使う状態) の入/切、AMCL の撒き直し (`amcl_reseed` と同じ)、地図の切り替え、任意のサービス・トピック、Navigation コンテナ、シミュレーション・Rosbag 再生 (設定で有効にしたとき))、ジョイスティックと GPS のミニ地図 |
| `/ops/slam` | slam_toolbox の SLAM の起動・停止、地図の保存、シミュレーション・Rosbag 再生 (設定で有効にしたとき) |
| `/ops/slam-gnss-2d` | SLAM-GNSS-2D のポーズグラフと最適化前後の経路、衛星画像への重ね表示、地図の保存・プレビュー・再最適化 |
| `/ops/scenario-test` | シナリオテストの選択・実行・進捗・結果・ログ・履歴 (地図を使わない作業ビュー) |
| `/ops/sensors` | RViz ライクなセンサビュー (全レイヤー、2D/3D、カメラ・深度画像) |
| `/ops/system` | サービスの起動・停止、診断の木、イベント一覧、ログ (作業ビュー) |
| `/ops/activity-log` | 走行の状態の履歴の全件 (保持の上限まで)。ランプの色と code で絞り込み、表示中の分をテキスト (TSV) で書き出す (作業ビュー。Waypoint 走行のカードの「すべて表示」から開く) |
| `/ops/status-lamps` | 状態ランプの見方 (色と点滅の組み合わせ、状態ごとのランプ、MMI の LED との関係)。活動ごとの意味はロボットの `~/activity_lamps`、見た目は `statusLamp.ts` から作る。Waypoint 走行のカードと全件の一覧から開く |

運用ビューは、走行中に操作しない運用を想定して、状態の表示を 1 画面に収める (診断は右下の `DiagnosticsBoard` に区分ごとに並べ、「全表示」と、OK を件数にまとめる「簡易」を切り替える。「詳細」で値まで見られる木を開く。操作のカードは節ごとに閉じられる)。追従・カードの開閉・タブの選択・入力値は、他の画面に移って戻っても保持する。

**状態ランプ**: Waypoint 走行のカードに、パトライトのような色のランプと、直近の状態の変化 (件数は `RecentActivity.tsx` の `RECENT_ACTIVITY_COUNT`、保持の上限は `ActivityHistoryContext.tsx` の `MAX_ACTIVITY_ENTRIES`) を出す。状態はシーケンサの「いまの活動」(`~/activity`) で、判定はロボット側だけが行う ([いまの活動](../mg_waypoint_navigation/doc/architecture.md#いまの活動-activity))。ランプは 2 つの軸で決まる。色は「人がどうすればよいか」(緑: 正常、黄: 見守る、赤: 人が対応する、青: 人が止めている、橙: ボタンで始められる、消灯: 走行していない)、点灯 / 点滅は「動いているか」(点灯: 走っている、遅い点滅: 止まって待っている、速い点滅: 異常で止まっている)。活動ごとの 2 つの意味はロボット側の表 (`mg_waypoint_navigation/config/activity_lamps.yaml`) で決まり、`~/activity` に入って届く。画面の見た目 (意味 → 色・点滅の周期) は `mg_web_ui/frontend/src/components/operate/statusLamp.ts` だけで決める。MMI の LED1 も同じ意味から色を決める ([mg_drivers](../mg_drivers/README.md))。活動が届かないとき (通信の途絶・シーケンサの停止) は、ロボットのエラーの赤と分けて灰にする。上部バーにも同じランプを小さく出し、押すと全件の一覧を開く。カードの下には地点の進み具合を出す。地点が多いときは全体を細いバーにし、いまの地点の前後だけを区切って、停止点と到着後アクションのある地点に印を付ける。向かっている地点の種類 (通過点なら通過の半径) と予定のアクション、その先で次にアクションがある地点も並べる (シーケンサの `~/waypoints` から。アクションは種類だけで、秒数などの中身は出ていない)。履歴はイベント `sequencer.activity_changed` から作り、画面の移動では消えず、再読み込みで消える。原因の補足 (障害物のポリゴン名、自己位置の異常の検査名・誤差の見込み、リカバリーの回数・段階・結果など。どの活動の補足を出すかは `activityText.ts` の `SHOW_DETAIL`) は、いまの活動の行と、直近の履歴の 2 行目に出す。シーケンサのゴールを走行している間は、いまの活動の行の右に、そのゴールのナビゲーションモード (normal / queue_wait など。`~/activity` の `navigation_mode`) を出す。

地図はタッチパッドで操作する (2 本指のスクロールで移動、ピンチでズーム)。マウスのホイールで拡大縮小したいときは、設定の「全般」で「マウスのホイールで地図を拡大縮小」をオンにする (端末ごとに保存)。受信が途切れた値は `--` と経過秒の表示になり、ロボットと切断中は画面の上に帯が出て、操作が無効になる。

### 旧ページ

| ページ | パス | 内容 |
| :--- | :--- | :--- |
| TOP | `/` | ロボットの状態、診断 |
| Waypoint Nav | `/waypoint` | ウェイポイントの走行、一時停止、手動のゴール (BT の選択)、地図の切り替え、走行モードと速度の上限、AMCL・GNSS・GNSS primary の入/切と AMCL の撒き直し (Actions) |
| SLAM Toolbox | `/slam` | slam_toolbox の SLAM |
| SLAM-GNSS-2D | `/slam-gnss-2d` | GNSS 拘束付き SLAM、ポーズグラフ、地図の保存・プレビュー・再最適化 ([表示の説明](./mg_web_ui/doc/slam_gnss_2d_visualization.md)) |
| Scenario Test | `/scenario-test` | シナリオテストの実行と結果 ([mg_scenario_test](../mg_scenario_test/README.md#web-ui-から実行する)) |
| System | `/system` | サービスの起動・停止、コンテナの状態、ログ |
| Setting | `/setting` | UI の設定 (可視化のレイヤーなど) |

## 使い方

### 本番

前提: `make slam` または `make navigation` が起動済みであること。操作系の機能を使うには、`make system-manager` も必要。状態の表示 (診断・イベント) は、`make slam` / `make navigation` のコンテナが出す ([doc/monitoring.md](../doc/monitoring.md))。

```bash
make build svc=web-ui    # 初回と、フロントエンドを変えたとき
make ui-all              # system-manager・web-ui・foxglove-bridge を起動
```

タブレットやブラウザから `http://<ロボットの IP>:8080` を開く。個別に起動するときは、`make web-ui`、`make foxglove-bridge`、`make system-manager`。

`web_ui.launch.py` の引数: `port`、`dist_dir` (空なら、インストールした `frontend/dist`)。

### 開発 (変更をすぐ反映する)

```bash
make ui-dev-all          # web-ui の代わりに Vite の開発サーバ (HMR、ポート 5173) を起動
make web-ui-dev          # 開発サーバだけ
```

`http://localhost:5173` (または `http://<ロボットの IP>:5173`) を開く。foxglove_bridge は、`make ui-dev-all`、`make ui-all`、`make foxglove-bridge` のどれかで起動しておく (`make web-ui` は foxglove_bridge を含まない)。

### 検査とテスト

```bash
make ui-lint                              # フロントエンドの型チェック (tsc) と ESLint
make ui-test                              # フロントエンド (vitest) と system_manager (pytest)
make test pkg=mg_ui/mg_system_manager     # system_manager のテストだけ
```

## ポート

| ポート | 内容 |
| :--- | :--- |
| 8765 | foxglove_bridge (WebSocket) |
| 8080 | フロントエンドの配信 |
| 5173 | Vite の開発サーバ |
| 8001 | system_manager |

## ROS との通信

- トピックの購読と publish、サービスの呼び出しは、foxglove_bridge (`ws://localhost:8765`) を通す。定義は `frontend/src/ros/` ([topics.ts](./mg_web_ui/frontend/src/ros/topics.ts)、[services.ts](./mg_web_ui/frontend/src/ros/services.ts)、[schemas.ts](./mg_web_ui/frontend/src/ros/schemas.ts))。
- 主なフック: `useFoxgloveClient`、`useTopicSubscriber`、`useServiceCaller`、`useNav2Status`、`useSystemManagerClient`。
- foxglove_bridge は、UI が使わない機能 (`connectionGraph`、`parameters`、`assets`、`sysinfo`) を止めて起動する ([doc/tuning.md](./doc/tuning.md))。

## 開発

- フロントエンド: [mg_web_ui/doc/frontend_development.md](./mg_web_ui/doc/frontend_development.md) (構成と依存の向き、ROS 通信のルール、機能・ページ・レイヤーの足し方)
- system_manager: [mg_system_manager/doc/system_manager.md](./mg_system_manager/doc/system_manager.md) (構成、エンドポイント、環境変数、機能の足し方)
- 負荷を下げる設定と、既知の制約: [doc/tuning.md](./doc/tuning.md)

## ドキュメント

| ファイル | 内容 |
| :--- | :--- |
| [mg_web_ui/doc/frontend_development.md](./mg_web_ui/doc/frontend_development.md) | フロントエンドの開発ガイド |
| [mg_web_ui/doc/slam_gnss_2d_visualization.md](./mg_web_ui/doc/slam_gnss_2d_visualization.md) | SLAM-GNSS-2D ページの表示の説明 |
| [mg_system_manager/doc/system_manager.md](./mg_system_manager/doc/system_manager.md) | system_manager の仕様 |
| [doc/tuning.md](./doc/tuning.md) | 負荷を下げる設定、既知の制約 |
