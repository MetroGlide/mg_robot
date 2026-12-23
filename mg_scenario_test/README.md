# mg_scenario_test

MG-01 用の [sim_scenario_test](../sim_scenario_test/README.md) アダプタです。
Gazebo 上で MG-01 のナビゲーションをシナリオ YAML で自動テストします。

| 内容 | 場所 |
|---|---|
| ロボットプロファイル (sim・スタックの起動、座標系、ワールドと地図) | `profiles/mg01.yaml` |
| MG 固有のプラグイン (waypoint_sequencer 用ドライバ・action・trigger、`collision_monitor` の monitor、MG の waypoint 形式) | `mg_scenario_test/` |
| シナリオ | `scenarios/` ([一覧](scenarios/README.md)) |
| ユニットテスト | `test/` |
| シミュレータを使う pytest 結合テストの例 | `sim_tests/` |

汎用の仕組み (シナリオの書式・型・CLI・結果) は `sim_scenario_test` 側のドキュメントを参照してください。

## クイックスタート

すべて Docker コンテナ内で動きます (ローカルに ROS 環境は不要)。GPU を使う場合は `.env` に `USE_GPU=nvidia` (または `amd`) を書きます。
**GPU なしだとセンサーの描画がソフトウェアレンダリングになり、メッシュの大きいモデルでシミュレーション速度が大きく落ちます。**

```bash
make build svc=scenario-test                        # 初回、およびファイル (launch・スクリプト・Python モジュール・データ) を追加したとき
make scenario-validate                              # シナリオ YAML の検証 (シミュレータ不要、数秒)
make scenario-test SCENARIO=nav_basic_goal          # 1 本を起動から判定まで実行 (ヘッドレス)
make scenario-test SCENARIO=nav_basic_goal GUI=1    # Gazebo の GUI を表示 (xhost が必要)
make scenario-test-all TIER=smoke                   # 変更のたびに実行する短い確認 (約 6 分)
make scenario-test-all                              # 回帰テスト全件 (約 20 分)
make scenario-test-all REPEAT=3 TIER=smoke          # 繰り返して安定性を見る
make scenario-test-all TAGS=anomaly REPEAT=3 SHARDS=3  # 3 本に分けて並列に実行する (結果は 1 つのディレクトリ)
make scenario-test-all TIER=smoke LOCALIZATION_PRESET=none  # 構成の一部 (ここではプリセット) を外したスタックで実行
make scenario-test-all TAGS=localization LOCALIZATION_PROFILE=hypotheses  # 自己位置監視のプロファイルを重ねて実行
make scenario-test-all TAGS=anomaly LOCALIZATION_CONFIG=legacy  # 比べる構成 (legacy / supervised) を選んで実行
```

| ターゲット | 内容 |
|---|---|
| `make scenario-test SCENARIO=<名前\|パス> [GUI=1] [PROFILE=]` | シミュレータ・ナビゲーションごと起動して 1 本実行。名前は `scenarios/regression/`・`examples/` 配下 (拡張子なし) |
| `make scenario-test-all [TIER=smoke] [TAGS=a,b] [REPEAT=N] [EXAMPLES=1] [KNOWN=1] [MEASURE=1] [GUI=1] [PROFILE=]` | 回帰テストを、1 本ごとにスタックを起動し直して実行。`TIER=smoke` で smoke タグのみ、`EXAMPLES=1` で見本も含める、`KNOWN=1` で既知の問題 (`known_issue` タグ) のシナリオも含める、`MEASURE=1` で測定用 (`measurement` タグ。`TAGS` を指定したときは常に含める) も含める、`GUI=1` でシミュレータの GUI を表示 |
| `make scenario-env [GUI=1] [PROFILE=mg01] [WORLD=warehouse]` / `make scenario-env-stop` | attach 用に、プロファイルのシミュレータとナビゲーションをバックグラウンドで起動したままにする / 止める |
| `make scenario-test-attach SCENARIO=...` | 起動済みのシミュレータ・スタック (`make scenario-env`) に接続して実行。シミュレータを起動し直さないので GUI を開いたまま続けて確認できる。スタックの状態を引き継ぐため確認・反復開発用 |
| `make scenario-validate` | シナリオ YAML の静的検証 |
| `make test pkg=mg_scenario_test` | ユニットテスト |

**実装を変えたときの運用**: 変更のたびに `make scenario-test-all TIER=smoke` (約 6 分)、リリース前・夜間に `make scenario-test-all` (全件)。
不安定さの確認には `REPEAT=3` 以上で繰り返します。シナリオの内容と保証することは [scenarios/README.md](scenarios/README.md) を参照。

実行中は Gazebo・Nav2 を専有するため、同時に別のスタック (`make gazebo-simulation` 等) を起動しないでください。

## プロファイル (`profiles/mg01.yaml`)

ロボットごとの違いを、1 つのファイルにまとめたものです。項目の詳細は [sim_scenario_test/doc/profile_reference.md](../sim_scenario_test/doc/profile_reference.md)。

| 項目 | MG-01 の値 |
|---|---|
| `sim` | `gazebo_fortress`。`mg_simulation` の `bringup.launch.py` を、`world` と `headless` を渡して起動する。ロボット名と生成する高さ `robot_spawn_z` は profile が決める |
| `stack` | `mg_bringup` の `bringup_navigation.launch.py`。ワールドごとの地図・ウェイポイント・`gnss_transform.yaml` を渡し、GNSS ブリッジは `mg_simulation/config/nav_bridge_sim.yaml`、RViz2 は起動しない |
| `frames` | `map`、`base_footprint`。Gazebo のワールドの原点と地図の原点は一致 |
| `robot.footprint` | `nav2_params.yaml` の footprint の実寸 (値は profile が正) |
| `readiness` | 制限時間内に `lifecycle_manager_localization` と `lifecycle_manager_navigation` が起動するのを待つ |
| `worlds` | `warehouse` (`mg_simulation` の SDF・地図・ウェイポイント・`gnss_transform.yaml`) |

`sim_tests/` の pytest 結合テストの書き方は [sim_scenario_test/doc/python_scenarios.md](../sim_scenario_test/doc/python_scenarios.md)。

## Web UI から実行する

mg_web_ui の **Scenario Test** ページから、シナリオの選択・実行・停止、進み具合とログ、結果 (checks・events・ログ) と過去の実行を確認できます。
シナリオの一覧には YAML の `description` を 2 行まで出し (▸ で全文。「説明を表示」のチェックで出し入れ)。「smoke を選択」「full を選択」のボタンで、`make scenario-test-all TIER=smoke` / `TIER=full` と同じシナリオ (回帰テストのうち、smoke は smoke タグのもの、full は全件。どちらも known_issue・measurement を除く) だけを選択できます、「実行状況」には、起動中は実行予定の一覧、実行が始まると履歴で選んでいた run から自動で最新に切り替わり (履歴の run を見ている間も、実行中の run は上に別パネルで出す)、実行中は「n/N 本目・シナリオ名・説明・経過時間」、終了後は結果の要約と失敗したシナリオの一覧を出します。進み具合はシナリオ 1 本ごとに色分けした区切りのバーで見られ (履歴にも小さく出る)、押すとそのシナリオの結果を開きます。経過時間は `progress.json` の `started_at` (タイムゾーン付き) から計算します。
操作は mg_system_manager の `/scenario/` の API が行います (中身は `make scenario-test*` と同じ `docker compose run scenario-test`)。

```bash
# シミュレータを動かす PC (開発PC) で
make build svc=scenario-test     # 初回
make system-manager DETACH=1
make web-ui-dev                  # または make web-ui
```

- UI の Settings で、system_manager の URL を**シミュレータを動かす PC** の `http://<IP>:8001` にしておく (実機PC側を指していると実行できない)。
- 実行方法:
  - **シナリオごとに起動し直す**: `make scenario-test-all` と同じ条件。GUI の表示も選べる
  - **起動済みの環境で実行する (attach)**: ページの「起動済み環境」を先に起動する (`make scenario-env` と同じ)。
    シミュレータを起動し直さないので、GUI を開いたまま続けて目で確認できる。自己位置などが前のシナリオから引き継がれるため、
    続けて実行すると失敗することがある (結果の判定には「起動し直す」を使う)。停止したシナリオの障害物が残ったら環境を再起動する
- **実機PCのアドレス**を入力すると、`ROBOT=` と同じくナビゲーションを実機PCで動かす (下の「開発PC + 実機PCでの実行」の準備が済んでいること)。attach とは併用できない。
- **ライブ表示**をオンにすると、接続中の foxglove_bridge から運用ビューと同じ地図・ロボット・経路と地図ツールバー (センサ表示の切り替えを含む) だけを表示する (シミュレータと同じ PC の bridge に接続しているとき。状態や診断は Waypoint などのタブで確認)。
- 同時に動くと干渉するため、実行中の二重起動、`gazebo-simulation`・`scenario-env`・`navigation`/`slam` の動作中の通常実行は拒否される。
- 結果は `make` と同じ `${ROS2_DATA_PATH}/scenario_results/<日時>/` に保存され、`progress.json` がある実行が履歴に表示される。分けて並列に実行した結果 (`progress_<I>of<N>.json`) は、分け札ごとの進み具合を 1 つの実行にまとめて表示する (全ての分け札が終わったら終わり)。

## 開発PC + 実機PCでの実行

開発PCでシミュレータを、実機PCでセンサ・モータドライバ以外 (EKF・Nav2・後処理など) を動かして、実機の構成でシナリオテストを行えます。
実機PCのスタックはシナリオごとに mg_system_manager から起動・停止され、`stack_args` の上書きや `run-all` もそのまま使えます
(仕組みは [sim_scenario_test/doc/remote_stack.md](../sim_scenario_test/doc/remote_stack.md))。
実機PCのスタックは、compose のサービス `scenario-remote-stack` として起動します (make ターゲットはなく、system_manager の `/scenario-stack/start` が起動します)。

準備 (両方のPCで同じコミットを使い、`make build-robot` / `make build-sim` 済みであること):

1. 両方のPCの `.env` に設定する ([.env.example](../.env.example) 参照)。
   - `SCENARIO_ROS_DOMAIN_ID`: テスト用の domain (両方で同じ値)。通常の `ROS_DOMAIN_ID` と分けることで、実機のドライバへ `/cmd_vel` が届くことを防ぐ
   - `MG_REMOTE_PEER`: 相手PCの IP (実機PCでは開発PCの IP)。DDS はマルチキャストを使わずユニキャストで探索するので、Wi-Fi でも動く
   - `MG_DDS_INTERFACE`: 使うインターフェース (任意)
2. ファイアウォールで、両PC間の UDP (DDS。7400 以降) と、実機PCの TCP 8001 (mg_system_manager) を通す。

実行:

```bash
# 実機PC: system_manager を起動しておく (実機の slam / navigation は止めておく。動作中は起動を拒否される)
make system-manager DETACH=1

# 開発PC
make scenario-test SCENARIO=nav_basic_goal ROBOT=<実機PCのIP>
make scenario-test-all TIER=smoke ROBOT=<実機PCのIP>
```

結果は通常と同じ場所に保存され、各シナリオの `stack.log` に実機PC側のスタックのログが残ります。

注意:
- シミュレータの深度点群・画像もネットワークを流れる。Wi-Fi では帯域が足りず失敗することがあるので、有線を推奨する。
- 起動に失敗したときは、実機PCの mg_system_manager のログと `stack.log` を確認する (起動失敗は `--infra-retries` で再実行される)。

## 結果

`${ROS2_DATA_PATH}/scenario_results/<日時>/` に保存されます。

```
<日時>/
  junit.xml                    # スイート全体の JUnit
  progress.json                # 実行中の進み具合 (Web UI が読む。SHARDS=N では progress_<I>of<N>.json を分け札ごとに書く)
  <シナリオ名>[_runN]/
    result.json                # チェックごとの結果、走行中のイベント (goal_reached など) と時刻
    launch.log                 # シミュレータ・Nav2・runner の全ログ
    stack.log                  # (実機PCでスタックを動かしたとき) 実機PC側のログ
```

- 基盤の起動に失敗して再実行したとき (`--infra-retries`) は、`_retryN` の付いた別のディレクトリになります。

- 終了コード: 0=PASSED、1=FAILED、2=ERROR。**make 経由では失敗時に make の仕様で常に非 0 (2) になる**ので、
  区別が必要なら実行末尾の `Summary` か `result.json` / `junit.xml` を見てください。
- `FAILED` はロボットが期待どおりに動かなかった場合、`ERROR` はテスト基盤・セットアップの失敗です
  (起動しない、障害物が生成されない、シミュレータが止まった等。詳細は `sim_scenario_test/doc/architecture.md`)。

## シミュレーション用のデータ

`mg_simulation` に、実機の `~/ros2_data` に依存しないシミュレーション用の地図と waypoint があります。

| ファイル | 内容 |
|---|---|
| `mg_simulation/worlds/warehouse.sdf` | ワールド |
| `mg_simulation/maps/warehouse/{localization,planning}.yaml`, `map.pgm` | 測位・計画用の地図 |
| `mg_simulation/maps/warehouse/gnss_transform.yaml` | Gazebo の navsat を地図座標に直す変換 (`tools/scripts/make_sim_gnss_transform.py` で生成)。GNSS ブリッジ (`config/nav_bridge_sim.yaml`) が使い、`/odom/gps` を EKF に入れる |
| `mg_simulation/maps/warehouse/waypoints.yaml` | sequencer 用の waypoint (通過点) |

## トラブルシュート

| 症状 | 原因・対処 |
|---|---|
| `ERROR ... no result was produced` | 起動に失敗している。`launch.log` の先頭側のエラーを見る。新しいファイルを追加したなら `make build svc=scenario-test` |
| `readiness timeout ... simulator world` | シナリオの `world` とシミュレータのワールドの不一致、または Gazebo が起動していない |
| `... does not exist after Ns (model download failure?)` | Fuel モデルの取得に失敗。初回は `~/.ignition/fuel` へダウンロードされる。オフラインなら `primitive` か `local` モデルを使う |
| シミュレーションが極端に遅い (RTF が 0.05 など) | GPU が使われていない (`USE_GPU`)。大きなメッシュのモデルを避ける |
| `simulation clock stalled` | シミュレータが停止・フリーズしている |
| 同じスタックで繰り返すと不安定になる | 仕様どおりシナリオごとに起動し直す (`make scenario-test` / `-all`)。`-attach` は反復開発用 |
| 障害物のシナリオが FAILED になる | `result.json` の `checks` と `launch.log` を確認。既知の問題は [scenarios/README.md](scenarios/README.md) |

## ドキュメント

| ファイル | 内容 |
|---|---|
| [doc/mg_plugins.md](doc/mg_plugins.md) | MG 固有の拡張 (driver / action / trigger / monitor / waypoint 形式) |
| [doc/writing_scenarios.md](doc/writing_scenarios.md) | MG-01 向けのシナリオの書き方・パターン・デバッグ |
| [scenarios/README.md](scenarios/README.md) | 同梱シナリオの一覧 |
