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

```bash
make navigation                 # 自己位置推定 + Nav2 + ウェイポイントシーケンサ
make ui-all                     # Web UI (foxglove-bridge・system-manager・web-ui)
```

- ブラウザで `http://<ロボットの IP>:8080` を開く。操作は [mg_ui の README](../mg_ui/README.md)。
- 起動時は、GNSS の測位が良くなるのを待って、AMCL と EKF の初期姿勢を決める。自己位置推定の仕組みと、ずれたときの動作は [mg_navigation の README](../mg_navigation/README.md)。
- ウェイポイントの走行、一時停止、地図の切り替えは Web UI から行う。
- MMI (操作盤) の LED1 が橙で点滅している間は、SW1 を押すと走行を始める (`wait_trigger` の待ちと、IDLE からの開始)。緑の点灯は、押しても始まらない状態。LED2 が赤なら、シーケンサか `mmi_switch_node` と通信できていない ([mg_drivers の README](../mg_drivers/README.md#mmi-の物理スイッチ-mmi_switch_nodepy))。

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

## シミュレーションとテスト

実機がなくても、Gazebo で同じナビゲーションスタックを動かせる。

```bash
make build-sim
make scenario-env GUI=1                # シミュレータとナビゲーションを起動する
make scenario-test-all TIER=smoke      # 実装を変えたあとの回帰テスト
```

- シミュレータと、ナビゲーションを別に起動する方法は [mg_simulation の README](../mg_simulation/README.md#使い方)。
- シナリオテストは [mg_scenario_test の README](../mg_scenario_test/README.md)。
