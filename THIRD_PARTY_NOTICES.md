# 第三者のソフトウェアの表示

このリポジトリに含まれる、第三者が作ったファイルと、それを元にしたファイルの一覧。
ここに載っていないファイルは、[Apache License 2.0](./LICENSE) (Copyright 2021-2026 MetroGlide contributors)。
各ファイルの先頭に著作権とライセンスの表記があるときは、その表記が優先する。

## リポジトリに含まれるもの

| 対象 | 由来 | ライセンス | 変更 |
| :--- | :--- | :--- | :--- |
| `nav2_pkg/nav2_collision_monitor`、`nav2_pkg/nav2_msgs` | [Navigation2](https://github.com/ros-navigation/navigation2) | [Apache-2.0](./LICENSE)。一部のファイルは BSD-3-Clause (ファイルの先頭の表記) | あり。[nav2_pkg/README.md](./nav2_pkg/README.md#取り込みと変更の履歴) |
| `nav2_pkg/nav2_costmap_2d` | 同上 | BSD-3-Clause と Apache-2.0 (ファイルの先頭の表記) | あり。同上 |
| `geometry2_pkg/tf2` | [geometry2](https://github.com/ros2/geometry2) | [BSD-3-Clause](./LICENSES/geometry2.txt)。`LinearMath` は Bullet のライセンス (ファイルの先頭の表記) | なし |
| `mg_navigation/launch/localization_launch.py`、`mg_navigation/launch/navigation_launch.py` | Navigation2 の `nav2_bringup` | [Apache-2.0](./LICENSE) | あり |
| `mg_navigation/params/nav2_params.yaml`、`mg_navigation/rviz/rviz.rviz` | 同上 | [Apache-2.0](./LICENSE) | あり |
| `mg_drivers/params/ekf_global.yaml` | [robot_localization](https://github.com/cra-ros-pkg/robot_localization) の設定例 | [BSD-3-Clause など](./LICENSES/robot_localization.txt) | あり |
| `mg_slam/params/slam_toolbox.yaml` | [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) の設定例 | [LGPL-2.1](./LICENSES/slam_toolbox.txt) | あり |
| `mg_simulation/worlds/` の `construction.sdf`、`office.sdf`、`orchard.sdf`、`pipeline.sdf`、`solar_farm.sdf`、`warehouse.sdf` | [clearpath_simulator](https://github.com/clearpathrobotics/clearpath_simulator) の `clearpath_gz` | [BSD-3-Clause](./LICENSES/clearpath_simulator.txt) | なし |

`LICENSES/` には、上流の `LICENSE` ファイルをそのまま置いている。

## リポジトリに含まれないもの

ビルドや実行のときに取得するものは、それぞれのライセンスに従う。

- ROS 2 のパッケージ、`*.rosinstall` で取り込む外部リポジトリ、Python と npm のパッケージ。
- `mg_simulation/models/` の 3D モデル (`download_models.sh` で clearpath_simulator から取得する) と、Gazebo Fuel から取得するモデル。
- Web UI の地図のタイル (OpenStreetMap、Esri World Imagery)。出典は画面に表示している。

コンテナのイメージには、LGPL のパッケージ (`slam_toolbox`、`nav2_amcl`、`spatio_temporal_voxel_layer`) も入る。イメージを第三者に配布するときは、中に入っているパッケージのライセンスの条件も確かめる。

## 追加・変更するとき

- 第三者のファイルを取り込む、または元にして作るときは、上の表に足し、ライセンスの全文が要るものは `LICENSES/` に置く。
- 上流のファイルを変更したときは、ライセンスの表記のすぐ下に、変更したことを示す 1 行を書く (Apache-2.0 の 4 条 (b))。
