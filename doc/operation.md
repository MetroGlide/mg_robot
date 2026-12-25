# 運用の流れ

実機で、地図を作って走らせ、走行ログを解析するまでの流れ。各手順の詳細は、リンク先のパッケージのドキュメントを参照。
コマンドはすべて、リポジトリのルートで実行する。make ターゲットの全体は [commands.md](./commands.md)、`.env` は [environment.md](./environment.md)。

```
 1. 準備        ビルド・.env・デバイス
 2. 地図作成    走行しながら収録 → SLAM → 保存 (map / gnss_transform.yaml)
 3. 地図の配置  MAP_PATH に置く
 4. ウェイポイント  waypoint-tool で作成
 5. 自律走行    make navigation + Web UI
 6. 解析        rosbag の収録と、make bag-* での評価
```

## 1. 準備

```bash
cp .env.example .env            # 環境に合わせて編集する (environment.md)
make build-robot                # 実機向けにイメージをビルド
```

- Docker の導入とデータの置き場の作成は [setup.md](./setup.md)。

- センサは `/dev/ttyRobot-*` の名前で接続する (デバイスの一覧は [system_architecture.md](./system_architecture.md#センサとデバイス))。名前は、ホスト (ロボットの PC) に udev ルールを 1 回だけ入れて付ける。
- リポジトリの udev ルール (`mg_drivers/config/usb-serial-devices.rules`) は、MMI 以外の `idVendor`・`idProduct`・`serial` が空欄のひな形。機器を 1 台ずつつなぎ、次のコマンドで調べた値 (`ID_VENDOR_ID`・`ID_MODEL_ID`・`ID_SERIAL_SHORT`) を記入してから入れる。

  ```bash
  udevadm info -q property -n /dev/ttyUSB0 | grep -E "ID_VENDOR_ID=|ID_MODEL_ID=|ID_SERIAL_SHORT="
  ```

- 記入したら、ルールを入れる。すでにルールが入っている PC では、上書きする前に中身を比べる (`diff`)。入れた後、USB を挿し直すと `/dev/ttyRobot-*` ができる。

  ```bash
  diff mg_drivers/config/usb-serial-devices.rules /etc/udev/rules.d/usb-serial-devices.rules
  sudo cp mg_drivers/config/usb-serial-devices.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ls -l /dev/ttyRobot-*           # MMI なら /dev/ttyRobot-mmi
  ```
- 実機では `.env` の `SIMULATION=false` にする。
- GUI (RViz2) を使う PC では、先に `make xhost` を実行する。

## 2. 地図作成

GNSS 拘束付き 2D SLAM (`slam_gnss_2d`) で作る。詳細は [slam_gnss_2d の README](../slam_gnss_2d/README.md)。

```bash
make slam-gnss-2d               # SLAM ノードと RViz2 だけを起動する (センサのドライバは含まない)
```

センサのドライバと SLAM を一緒に起動するには、`mg_bringup` の launch を使う。compose にはこの launch を起動するサービスがないので、develop コンテナの中で実行する。

```bash
make shell-develop
ros2 launch mg_bringup bringup_slam_gnss_2d.launch.py
```

1. 地図にしたい範囲を走行する。必要なら、同時に rosbag を収録しておく ([走行ログの収録](#6-走行ログの収録と解析)。`-m slam` で軽量版)。
2. 走行が終わったら、地図を保存する。

   ```bash
   make shell-develop
   ros2 run slam_gnss_2d save_slam_map_cli -d /root/ros2_data/slam_maps/<地図名>
   ```

   `map.pgm`、`map.yaml`、`gnss_transform.yaml`、`pose_graph.json` が保存される。
3. 収録した bag があれば、あとからオフラインで再処理や再最適化ができる。

   ```bash
   make offline-slam-gnss-2d BAG=<bag のパス>
   make reoptimize INPUT_DIR=<SLAM の出力> SAVE_DIR=<結果の保存先> BAG_PATH=<bag のパス>
   ```

slam_toolbox による SLAM (`make slam`) もある。GNSS を使わない場合の方法で、[mg_slam の README](../mg_slam/README.md) を参照。

## 3. 地図の配置

走行に使う地図を、SLAM の出力 (`slam_maps/<地図名>/`) から `MAP_PATH` のディレクトリへ写す。

| ファイル | 内容 |
| :--- | :--- |
| 測位用の地図 (`*.yaml` + `*.pgm`) | AMCL が使う。SLAM の `map.yaml` / `map.pgm` |
| 計画用の地図 | Nav2 の経路計画が使う。測位用と同じファイルでもよい |
| `gnss_transform.yaml` | GNSS (UTM) を地図の座標に変換する。SLAM の出力に含まれる |
| `map_list.txt` | `waypoint-editor` と `make bag-plot-gnss-map` が読む地図の一覧 |

`make navigation` が読む地図ファイルは起動引数で決まる ([environment.md](./environment.md#地図の指定))。

## 4. ウェイポイントの作成

[waypoint-tool](https://github.com/Chu-son/waypoint-tool) で、地図の上にウェイポイントを置き、`waypoint.yaml` を出力する (`WAYPOINT_PATH` に置く)。
形式と手順は [mg_waypoint_navigation の doc/waypoint_format.md](../mg_waypoint_navigation/doc/waypoint_format.md)。
出力したら、走行の前に `make waypoint-validate` で検証する ([検証の内容](../mg_waypoint_navigation/doc/waypoint_format.md#検証))。
地図を位置合わせして回した場合は、同じツールで `gnss_transform.yaml` も出力できる。

### 事前地図のない区間 (駐車場など)

区間の中は AMCL を止め、ホイールオドメトリと GNSS で走る。障害物は事前に描かず、センシングで避ける。

- ウェイポイント: 区間の入口の WP で AMCL を切り (`amcl_off`) 速度の上限を下げ (`set_speed_limit`)、出口の WP で AMCL を入れて (`amcl_on`) 上限を外す ([waypoint_format.md の例](../mg_waypoint_navigation/doc/waypoint_format.md#例-amcl-を止める区間))。入口・出口では一旦止まる。出口は、地図のある側の、スキャンが地図とよく合う所に置く。区間の中の点は、通路の中央に、経路に沿って置く (見えない低い物 (車止め・縁石) を避け、遠回りの上限で経路を棄却しないため)。
- 区間の点は衛星写真で置く。ウェイポイントと `gnss_transform.yaml` は、同じ waypoint-tool のプロジェクトから同時に出力する (変換を直したら、ウェイポイントも出力し直す)。区間の中は GNSS で走るので、両方が同じ位置合わせから出ていれば、地図と GNSS のずれは効かない (効くのは区間の境目)。
- 計画用の地図: 区間を覆う範囲まで、地図を用意する側で広げておく (global_costmap は計画用の地図の範囲でしか経路を引けない)。区間の中は空きにし、障害物は描かない (自己位置がずれると、描いた障害物にロボットが入り込んで止まる)。
- 途中の WP から走り直すとき: 入口のアクションを通らないので、区間の中から走り直すときは、Web UI の操作のカードで AMCL を切り (自己位置の節。区間で GNSS を主に使うなら GNSS primary も入れる)、走行モードと速度の上限を合わせて (区間の設定の節) から始める。出口を手で通すときは、同じ節の「Reseed AMCL here」で出口のアクション `amcl_reseed` と同じ手順を行える。

## 5. 自律走行

### 出発の前

- ウェイポイントと地図を検証する: `make waypoint-validate`。
- `/dev/ttyRobot-*` が揃っている: `ls -l /dev/ttyRobot-*`。
- ディスクに空きがある: `df -h ~`。全センサの収録は容量が大きい ([bag_tools.md](../tools/doc/bag_tools.md))。
- 機体の非常停止の手段を、すぐに使える状態にする ([止め方](#止め方))。
- 起動したら、Web UI の診断が `OK` で、自己位置が実際の場所と合っていることを見てから走らせる。

### 起動

```bash
make navigation                 # 自己位置推定 + Nav2 + ウェイポイントシーケンサ
make ui-all                     # Web UI (foxglove-bridge・system-manager・web-ui)
```

- ブラウザで `http://<ロボットの IP>:8080` を開く。操作は [mg_ui の README](../mg_ui/README.md)。
- 起動時は、GNSS の測位が良くなるのを待って、AMCL と EKF の初期姿勢を決める。自己位置推定の仕組みと、ずれたときの動作は [mg_navigation の README](../mg_navigation/README.md)。
- ウェイポイントの走行、一時停止、地図の切り替えは Web UI から行う。
- MMI (操作盤) の LED1 が橙で点滅している間は、SW1 を押すと走行を始める (`wait_trigger` の待ちと、IDLE からの開始)。緑の点灯は、押しても始まらない状態。LED2 が赤なら、シーケンサか `mmi_switch_node` と通信できていない ([mg_drivers の README](../mg_drivers/README.md#mmi-の物理スイッチ-mmi_switch_nodepy))。

### 止め方

| 方法 | 動作 | 再開 |
| :--- | :--- | :--- |
| Web UI の一時停止 | ゴールを取り消して止まる | Web UI で解除すると、同じウェイポイントへ走り出す。ほかの要求元 (ドライバの監視など) も止めている間は、全部が解除されるまで止まったまま |
| Web UI の停止、MMI の SW3 | シーケンスを止める。到着後のアクションの実行中は、終わってから止まる | Web UI の開始か MMI の SW1 で、同じ地点から続ける |
| `emergency_stop` のトピック (下記) | モータドライバに速度 0 を送り、解除するまで速度指令を捨てる | `false` を送る |

```bash
make shell-develop
ros2 topic pub --once /motor_driver_node/emergency_stop std_msgs/msg/Bool "{data: true}"    # 止める
ros2 topic pub --once /motor_driver_node/emergency_stop std_msgs/msg/Bool "{data: false}"   # 解除する
```

- **どれもソフトウェアによる停止で、非常停止の代わりにはならない。** PC・通信・ノードのどれかが止まっていると効かない。危険なときは、機体の非常停止で止める。
- Web UI の停止と MMI の SW3 は、シーケンサを通らないゴール (RViz2 から送ったものなど) を止めない。
- `emergency_stop` の状態は `motor_driver_node` の中だけにある。ノードが起動し直すと解除された状態に戻る。
- センサやドライバが途絶えたときは、自動で一時停止し、戻ると自動で走り出す ([driver_watchdog.md](../mg_drivers/doc/driver_watchdog.md))。機体に近づく前に、Web UI か SW3 で止める。

### 終了

```bash
make logs-export                # コンテナのログを残す (log-collector が動いていれば、常時書き出している)
make down                       # 全サービスを止めて、コンテナを消す
```

rosbag を収録しているときは、先に収録を Ctrl+C で終える。

## 6. 走行ログの収録と解析

```bash
make shell-develop                     # 収録は develop コンテナの中で行う (ホストには ros2 がない)
/app/tools/scripts/record.sh -m all    # 全センサを収録 (-m slam なら軽量版)。Ctrl+C で終える
```

保存先は `ROSBAG_PATH`。解析はホストで実行する。

```bash
make bag-summary                       # ROSBAG_FILE の統計サマリー
make bag-plot-gnss CIRCLES=1           # GNSS の軌跡と精度
make bag-eval-localization BAG=<bag>   # 自己位置推定の評価
```

解析ツールの一覧と使い方は [tools の README](../tools/README.md)。bag の統計は、同じディレクトリの `summary.md` に保存される。

## うまく動かないとき

最初に、Web UI の診断 (`/ops/system`) と `make log-events` (イベントを時刻順の表にする) を見る。

| 症状 | 見るところ |
| :--- | :--- |
| `/dev/ttyRobot-*` がない | udev ルールの値が空欄か、機器と合っていない ([準備](#1-準備)) |
| `make navigation` がすぐ終わる、地図が出ない | `map_path`・`planning_map_path` の既定の地図が `MAP_PATH` にない。引数で渡す ([地図の指定](./environment.md#地図の指定)) |
| 起動しても自己位置が決まらない | GNSS の測位の状態と `gnss_transform.yaml` の場所。Web UI から初期姿勢を与えることもできる ([手動の初期姿勢](../mg_navigation/doc/localization.md#手動の初期姿勢)) |
| 走行中に自己位置がずれる | 自己位置監視の状態とイベント ([実機の記録を調べる](../mg_navigation/doc/localization.md#実機の記録を調べる)) |
| 開始を押しても走り出さない | Web UI の状態の表示。一時停止の要求が残っている、`wait_trigger` の待ち、ドライバの途絶が多い。ウェイポイントの誤りは `make waypoint-validate` |
| 障害物がないのに止まる | 止めているのが RPP・`collision_monitor`・一時停止のどれか。`make log-events` と、[RPP の症状と対処](../mg_navigation/doc/rpp_tuning.md)、[衝突の防止](../mg_navigation/doc/costmap_and_collision.md#衝突の防止-collision_monitor) |
| センサが途中で切れる | [ドライバの切断からの復旧](../mg_drivers/doc/driver_recovery.md) |
| Web UI に「切断中」の帯が出る | `foxglove-bridge` が動いているか (`make ps`、`make logs svc=foxglove-bridge`) |
| Web UI からサービスを操作できない | `system-manager` が動いているか |
| RViz2 や Gazebo の画面が出ない | `make xhost` を実行したか、`.env` の `USE_GPU` |
| 変更が反映されない | [変更を反映する方法](./setup.md#変更を反映する方法) |
| シナリオテストが失敗する | [mg_scenario_test のトラブルシュート](../mg_scenario_test/README.md#トラブルシュート) |

## シミュレーションとテスト

実機がなくても、Gazebo で同じナビゲーションスタックを動かせる。

```bash
make build-sim
make scenario-env GUI=1                # シミュレータとナビゲーションを起動する
make scenario-test-all TIER=smoke      # 実装を変えたあとの回帰テスト
```

- シミュレータと、ナビゲーションを別に起動する方法は [mg_simulation の README](../mg_simulation/README.md#使い方)。
- シナリオテストは [mg_scenario_test の README](../mg_scenario_test/README.md)。
