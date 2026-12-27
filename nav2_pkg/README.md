# nav2_pkg

Nav2 (ROS 2 Humble) のパッケージのうち、**リポジトリに取り込んで、手を加えているもの**。apt の同名のパッケージの代わりに、ワークスペースでビルドして使う。
ルートの [AGENTS.md](../AGENTS.md) では「カスタム修正済み」としている。

| パッケージ | `package.xml` のバージョン | 使うもの |
| :--- | :--- | :--- |
| `nav2_collision_monitor` | 1.2.0 | 衝突の防止 (`collision_monitor`)。上流の `collision_detector` のソースも含むが、このプロジェクトでは起動しない。[mg_navigation](../mg_navigation/doc/costmap_and_collision.md#衝突の防止-collision_monitor) |
| `nav2_costmap_2d` | 1.1.20 | コストマップ (レイヤー、フィルタ) |
| `nav2_msgs` | 1.1.19 | Nav2 のメッセージ・サービス・アクション |

各パッケージの `README.md` と `CHANGELOG.rst` は、上流 (Nav2) のものがそのまま入っていて、このリポジトリでの変更は書かれていない。

## 取り込みと変更の履歴

上流 ([navigation2](https://github.com/ros-navigation/navigation2)) との差は次のとおり (2026-12-25 に、上流のソースと比べて確かめた)。

| パッケージ | 比べた上流 | このリポジトリでの差 |
| :--- | :--- | :--- |
| `nav2_collision_monitor` | タグ `1.2.0` より新しい、2023-10 時点の開発版 (タグはない) | `stop_on_timeout` の追加 (`source`・`scan`・`pointcloud`・`range`・`collision_monitor_node` とテスト) |
| `nav2_costmap_2d` | タグ `1.1.20` | `plugins/costmap_filters/speed_filter.cpp` だけ (ログのレベルを 1 か所下げた。ほかは整形) |
| `nav2_msgs` | タグ `1.1.19` | `msg/CollisionDetectorState.msg` の追加と、`CMakeLists.txt` への登録 |

変更したファイルには、ライセンスの表記の下に、変更したことを示す 1 行がある。ライセンスは [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)。

取り込みと変更の経緯 (`git log -- nav2_pkg`):

| コミット | 日付 | 内容 |
| :--- | :--- | :--- |
| `fc65fa9` | 2023-10-26 | 新しい Nav2 の `nav2_collision_monitor` と、それが使う `nav2_msgs` を取り込む (`CollisionMonitorState`、`CollisionDetectorState`、`state_topic` を含む) |
| `959982b` | 2023-10-29 | `nav2_msgs` の action と msg の一部を、削除・変更する (`BackUp`、`Spin`、`FollowPath`、`NavigateToPose` など) |
| `7f53f6d` | 2025-10-17 | `nav2_msgs` に、`Route`、`RouteNode`、`RouteEdge`、`EdgeCost` の msg、`DynamicEdges`、`SetInitialPose`、`SetRouteGraph` の srv、`ComputeRoute`、`ComputeAndTrackRoute` の action を足す。バージョンを 1.1.12 から 1.1.19 に上げる |
| (`feature/driver-recovery`) | 2026-10-10 | `nav2_collision_monitor` に、ソースごとの `stop_on_timeout` (既定 `false`) を足す。`true` のソースのデータが `source_timeout` 以上途絶えた (届いていない場合を含む) とき、ポリゴンによらず停止する。`Source::isDataStale()` を足した |
| `9f4ad5b` | 2025-11-24 | `nav2_costmap_2d` (1.1.20) 全体をコピーして取り込む (コミットメッセージ: 「SpeedFilter をローカルにコピーしてワーニングを抑制」) |

## このリポジトリが依存しているもの

| 使う側 | 使うもの |
| :--- | :--- |
| `mg_navigation` | `collision_monitor` (`navigation_launch.py`、`nav2_params.yaml`)、`nav2_costmap_2d` のレイヤーとフィルタ、`nav2_msgs` |
| `mg_scenario_test` | `nav2_msgs/CollisionMonitorState` (`collision_monitor_action` の monitor。[mg_plugins.md](../mg_scenario_test/doc/mg_plugins.md)) |
| `mg_waypoint_navigation`、`sim_scenario_test` | `nav2_msgs` |

## ビルド

`nav2_pkg/` の 3 つのパッケージは、他のパッケージと同じように、`colcon build` でビルドされる (Docker の `runtime` ステージ。[doc/docker.md](../doc/docker.md))。`package.xml` だけが、`docker/collect_deps.sh` で依存の解決に使われる。
ワークスペースの overlay にあるので、`source /root/ros2_ws/install/setup.bash` したあとは、apt の同名のパッケージより優先される。

## 変更・更新するとき

- 上流を更新するときは、まず上流との差分を取り、このリポジトリでの変更 (上の履歴) を確認する。
- `nav2_msgs` の型を変えると、`mg_navigation`、`mg_diagnostics`、`mg_scenario_test`、`mg_waypoint_navigation` に影響する。変えたあとは、`make test` と `make scenario-test-all TIER=smoke` で確認する。
- 変更したときは、この README の「取り込みと変更の履歴」に足し、変更したファイルに、変更したことを示す 1 行を書く。
