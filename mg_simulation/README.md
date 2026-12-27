# mg_simulation

Gazebo Fortress (Ignition) のシミュレータ。ワールド、ロボットの生成、ROS との橋渡し (ブリッジ) の設定、シミュレータ用の地図とウェイポイントを持つ。
実機のドライバの代わりに、LiDAR・GNSS・深度カメラ・車体の動きを、Gazebo が ROS のトピックとして配信する。

## 使い方

```bash
make build-sim                  # simulation イメージをビルド
make scenario-env GUI=1         # シミュレータとナビゲーションを一緒に起動する (GUI なしは GUI=1 を外す)
make scenario-env-stop          # 止める
```

`WORLD=garden` で別のワールドを選べる ([地図とウェイポイント](#地図とウェイポイント)があるものだけ)。

別々に起動するときは、`.env` を `SIMULATION=true` にして、ナビゲーションにシミュレータ用の地図を渡す。`make navigation` の既定の地図は実機用で、このリポジトリには含まれない。

```bash
make gazebo-simulation          # 端末 1 (ヘッドレスにするには OPTS="headless:=true")

# 端末 2
M=/app/mg_simulation/maps/warehouse
make navigation OPTS="map_path:=$M/localization.yaml planning_map_path:=$M/planning.yaml \
  waypoints_load_path:=$M/waypoints.yaml gnss_transform_file:=$M/gnss_transform.yaml \
  bridge_params_file:=/app/mg_simulation/config/nav_bridge_sim.yaml"
```

パスはコンテナ内のもの (`/app` は、リポジトリのマウント先)。

GPU の指定は `.env` の `USE_GPU`、または `make gazebo-simulation USE_GPU=nvidia` ([doc/docker.md](../doc/docker.md))。
自動テストは [mg_scenario_test](../mg_scenario_test/README.md)。シミュレータとナビゲーションを一緒に起動して、シナリオを実行する。

## launch

`launch/bringup.launch.py` (compose サービス `gazebo-simulation`)。

| 引数 | 内容 |
| :--- | :--- |
| `world` | ワールドの SDF (絶対パス) |
| `robot_name` | Gazebo 上のロボット名 |
| `spawn_x` / `spawn_y` / `spawn_z` / `spawn_yaw` | ロボットを置く位置 |
| `headless` | `true` で GUI なし (`gz sim -s`) |
| `sensor_fault_file` | センサの故障の定義 (シナリオテスト用。書式は [故障の注入](../tools/doc/localization_evaluation.md#センサ故障の注入))。空なら注入しない |
| `publish_gazebo_tf` | `true` で `robot_state_publisher` を起動して、Gazebo 側の TF を出す |

起動するもの: Gazebo (`ros_gz_sim` の `gz_sim.launch.py`)、ロボットの生成 (`ros_gz_sim create`)、`ros_gz_bridge` の `parameter_bridge`。
ロボットの URDF は、`mg_description` の xacro を `simulation:=true` で展開して作る ([mg_description](../mg_description/README.md))。

## ワールド

`worlds/` に 7 つある。

| ワールド | ファイル |
| :--- | :--- |
| warehouse (既定) | `warehouse.sdf` |
| garden | `garden.sdf` (`garden_layout.yaml` から生成) |
| construction | `construction.sdf` |
| office | `office.sdf` |
| orchard | `orchard.sdf` |
| pipeline | `pipeline.sdf` |
| solar_farm | `solar_farm.sdf` |

地図とウェイポイントがあるのは、warehouse と garden だけ ([下記](#地図とウェイポイント))。

### モデル

`models/` (ワールドが使う 3D モデル。`IGN_GAZEBO_RESOURCE_PATH` に設定される) は、Git に含まれない (`.gitignore` の対象)。`.gitkeep` だけがある。
`scripts/download_models.sh` は、clearpath_simulator のモデル (大きい) を取得するスクリプト。ただし、`models/` が `.gitkeep` のために常に存在するので、「ディレクトリが無ければ取得する」判定が成立せず、何もしない。モデルは各自の環境で `models/` に置く。

## ブリッジ (`config/bridge.yaml`)

Gazebo のトピックと ROS のトピックの対応。

| ROS のトピック | Gazebo のトピック | 向き |
| :--- | :--- | :--- |
| `/clock` | `/clock` | Gazebo → ROS |
| `/odom` | `/odom` | Gazebo → ROS |
| `/tf` | `/tf` | Gazebo → ROS |
| `/cmd_vel` | `/cmd_vel` | ROS → Gazebo |
| `/scan_top_lidar` | `/top_lidar_scan` | Gazebo → ROS |
| `/gps/fix` | `/navsat` | Gazebo → ROS |
| `/rs_d435i/depth/image_raw`、`/rs_d435i/color/image_raw` | `/rgbd_camera/depth_image`、`/rgbd_camera/image` | Gazebo → ROS |
| `/rs_d435i/depth/camera_info`、`/rs_d435i/color/camera_info` | `/rgbd_camera/camera_info` | Gazebo → ROS |
| `/camera/camera/depth/color/points` (実機の RealSense と同じ名前) | `/rgbd_camera/points` | Gazebo → ROS |

- 車体の動き (差動駆動と車輪のスリップ) は、URDF の Gazebo プラグインで定義している。

## シミュレータ用のナビゲーション設定 (`config/nav_bridge_sim.yaml`)

GNSS ブリッジ (`slam_gnss_nav_bridge`) のシミュレータ用パラメータ。Gazebo の GNSS は `NavSatFix` (`/gps/fix`) だけを出し、搬送波位相の解の種類がないので、単独測位として扱う。
`hAcc` の下限 (`single_floor_m: 0.05`) と、アンテナ位置の補正 (レバーアーム) を決める。

## 地図とウェイポイント

`maps/warehouse/` に、warehouse ワールド用のデータがある。

| ファイル | 内容 |
| :--- | :--- |
| `localization.yaml`、`map.pgm` | 測位用の地図 |
| `planning.yaml` | 計画用の地図 |
| `waypoints.yaml` | ウェイポイント (9 点) |
| `gnss_transform.yaml` | GNSS を地図の座標に変換する (`tools/scripts/make_sim_gnss_transform.py` で生成) |

これらは、シナリオテストのプロファイル (`mg_scenario_test/profiles/mg01.yaml` の `warehouse`) が `pkg://mg_simulation/maps/warehouse/...` として参照する。

### garden

植栽 (生垣・花壇) に囲まれた経路 (角が 6 回) のワールド。2D LiDAR が植栽を見て点が不安定になり、測位用の地図の植栽が太い帯になり、角を抜けると見える物が入れ替わる、という AMCL が弱い条件の再現に使う。
ワールドと `maps/garden/` は、配置の定義 `worlds/garden_layout.yaml` から `tools/scripts/make_garden_world.py` で生成する (手で編集しない。作り直す手順は定義の先頭に書いてある)。

| ファイル | 内容 |
| :--- | :--- |
| `localization.yaml` | 測位用の地図。LiDAR に映る植栽の要素の周りに点を散らす (SLAM で植栽を溜めた地図の再現)。地図を作った後に植栽が変わった状況として、一部の要素を描かず、ワールドにない要素を描く |
| `localization_thick.yaml`、`localization_true.yaml` | 散らす幅を大きくしたもの、散らさないもの (強さの段階と対照) |
| `planning.yaml` | 計画用の地図。植栽は帯を埋めたもの |
| `waypoints.yaml` | ウェイポイント (経路の角) |
| `gnss_transform.yaml` | GNSS を地図の座標に変換する (`tools/scripts/make_sim_gnss_transform.py` で生成) |

## 依存

`mg_description`、`robot_state_publisher`、`xacro`、`ros_gz_sim`、`ros_gz_bridge`、`ros_gz_image`。simulation イメージで、他のシミュレータ系パッケージと一緒にビルドされる ([doc/docker.md](../doc/docker.md))。テストはない。
