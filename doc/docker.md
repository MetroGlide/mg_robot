# Docker 環境

ローカルに ROS 2 環境は不要。ビルド・実行・テストはすべて Docker コンテナ内で行う。
新しい PC の準備と、変更を反映する方法は [setup.md](./setup.md)。
コンテナにはリポジトリを `/app/` にマウントし、ROS ワークスペースは `/root/ros2_ws` (`src/mg` が `/app` へのシンボリックリンク) に置く。

## 前提条件

- Docker Engine 24.0 以上
- Docker Compose v2.20 以上
- BuildKit 有効 (Docker 23.0 以上は既定で有効)
- GPU を使う場合 (Gazebo のシミュレーションとシナリオテストが対象)
  - **Nvidia**: [Nvidia Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) が必要
  - **AMD**: ROCm 対応の `/dev/kfd`、`/dev/dri` が使えること

## イメージ構成

`docker/Dockerfile.base` のマルチステージ構成。

```
runtime-base      apt / pip / 依存解決 (vcs import、rosdep) をキャッシュ層に分離
├─ runtime        全ソースを colcon build。実機用 (Gazebo を含まない)
│   └─ web-ui     runtime + foxglove-bridge + ビルド済みの React フロントエンド
└─ develop-pkgs   develop 系の apt (RViz2、foxglove-bridge、rqt、Docker CLI、Qt など)
    ├─ develop    develop-pkgs + runtime のビルド成果物
    └─ simulation-pkgs   ros-gz (sim / bridge / image / interfaces)
        └─ simulation    develop の成果物 + シミュレータ系パッケージの追加ビルド
frontend-builder  node:20-slim。Web UI をビルドして dist/ だけを web-ui へ渡す
```

| ステージ | 使うサービス (compose) | イメージ名 |
| :--- | :--- | :--- |
| `runtime` | slam / slam-gnss-2d / offline-slam-gnss-2d / reoptimize-slam / navigation / rosbag-replay / map-preview / foxglove-bridge / scenario-remote-stack | `mg_runtime` |
| `develop` | develop / rviz2 系 / obstacle-detection-replay / waypoint-editor / system-manager | `mg_develop` |
| `simulation` | gazebo-simulation / scenario-test / scenario-env | `mg_simulation` |
| `web-ui` | web-ui | `mg_web_ui` |

- `simulation` ステージは、`mg_simulator_client` の依存を `vcs_import.py` で取り込み、`mg_simulation` / `sim_scenario_test` / `mg_scenario_test` / `mg_simulator_client` / `ros_tcp_endpoint` だけを追加でビルドする。
- 実機向けの `runtime` と `develop` には Gazebo を含まない。
- `simulation-pkgs` に、`kisak-mesa` の PPA を追加する手順がコメントアウトされている (現在は無効)。
- apt を実行する層は、install の前に `apt-get upgrade` を実行する (`slam_gnss_2d/Dockerfile` も同じ)。ROS の deb パッケージは依存の版を指定しないため、ベースイメージや前段のキャッシュ層に入っている古いパッケージは install だけでは更新されない。その結果、新しく入れたパッケージと版が混ざる (例: `ros2bag` だけが新しく `rosbag2_py` が古いままで、`ros2 bag record` が動かない)。upgrade を先に実行し、層の時点で版を揃える。

## ビルド

```bash
make build-robot                 # 実機向け: slam(runtime)・develop・web-ui を一括ビルドし、log-collector のイメージを取得
make build-sim                   # シミュレータ込み: 上記のイメージ + gazebo-simulation (log-collector は取得しない)
make build svc=slam              # 特定サービスのイメージだけビルド
make build-no-cache svc=slam     # キャッシュ無効でビルド
```

`make` の全ターゲットは [commands.md](./commands.md) を参照。

`make build` は、先に `docker/collect_deps.sh` を実行する。`make` を使わずに Docker を直接使うときは、同じスクリプトを自分で先に実行する。

```bash
bash docker/collect_deps.sh
docker compose -f compose.yaml build slam
docker compose -f compose.yaml -f compose.gpu.nvidia.yaml build gazebo-simulation
```

## 依存ファイルの収集 (`docker/collect_deps.sh`)

`package.xml`・`*.rosinstall`・`*.repos`・`requirements.txt` だけを `docker/deps/` に集める。`runtime-base` はこのファイルだけをコピーして依存を解決するため、ソースを変更しても rosdep などのキャッシュ層が無効にならない。

- 次のディレクトリは収集の対象外: `.git`、`build`、`install`、`log`、`node_modules`、`docker`、`mg_simulation`、`mg_scenario_test`、`sim_scenario_test`、`mg_simulator_client`。
  これらの依存は `simulation` ステージで解決する。
- 自動では集まらないファイルは、`docker/deps_extra.txt` にリポジトリルートからの相対パスで書く。現在は `docker/vcs_import.py`・`docker/pip_requirements.py` を指定している。
- `docker/vcs_import.py` は `*.rosinstall` / `*.repos` から外部リポジトリを取り込む (nmea_navsat_driver、rplidar_ros、kiss-icp の fork など。`mg_drivers/mg_drivers.rosinstall`)。
- `docker/pip_requirements.py` は、各パッケージの `requirements.txt` を pip でインストールする。

## GPU override

| ファイル | 内容 |
| :--- | :--- |
| `compose.gpu.nvidia.yaml` | `deploy.resources.reservations.devices` で Nvidia GPU を割り当てる |
| `compose.gpu.amd.yaml` | `/dev/kfd`、`/dev/dri` をマウントする |

`.env` の `USE_GPU` (`none` / `nvidia` / `amd`) に応じて、Makefile が `-f` で自動的に適用する。コマンドラインで `make gazebo-simulation USE_GPU=nvidia` のように上書きもできる。
対象サービスは `gazebo-simulation`・`scenario-test`・`scenario-env`。

## ログ

### 仕組み

- コンテナの標準出力・標準エラーは、Docker の**ログドライバ**が保存する。既定の `json-file` は `/var/lib/docker/containers/<id>/<id>-json.log` に書き、**既定ではローテーションしない** (無制限に増える)。
- ログの寿命は**コンテナと同じ**。`docker compose down` や `run --rm` でコンテナを削除するとログも消える。残すには、`log-collector` で常時ホストに書き出す (下記)。使っていないときは、削除の前に `make logs-export` で書き出す。
- `docker logs`、`docker compose logs`、`make logs` はこのログを読む。Web UI のログ表示 (`mg_system_manager`) も `docker logs -f` を使うため、同じ設定が効く。

### 本プロジェクトの設定

`compose.yaml` の `x-logging` を全サービスに適用している (リポジトリで管理するため、開発 PC と実機 PC で同じ設定になる)。

| オプション | 値 | 意味 |
| :--- | :--- | :--- |
| `driver` | `json-file` | |
| `max-size` | `${LOG_MAX_SIZE}` (未設定時の値は compose が正) | 1 ファイルの上限。超えると新しいファイルに切り替える |
| `max-file` | `${LOG_MAX_FILE}` (同上) | 残す世代数。超えた古い世代は削除される |
| `compress` | 有効 | 古い世代を gzip で圧縮する |
| `labels` | `com.docker.compose.service` | ログにサービス名を付ける |

1 コンテナあたりの最大は `max-size` x `max-file` (圧縮後はさらに小さい)。値は `.env` の `LOG_MAX_SIZE`・`LOG_MAX_FILE` で変える ([environment.md](./environment.md))。

- **変更はコンテナの再作成で反映される**。`compose.yaml` や `.env` を変えても、起動中のコンテナのログ設定は変わらない (`make down` してから起動し直す)。
- 確認: `docker inspect <コンテナ名> --format '{{.HostConfig.LogConfig}}'`

### ホストへの常時書き出し (`log-collector`)

`log-collector` サービス ([Vector](https://vector.dev)) が、**このプロジェクトの全コンテナ**のログを、ホストの `${HOME}/ros2_data/logs/<サービス名>/<日付>.log` に書き出す (1 行 = `<ローカル時刻> <ログの本文>`)。

- アプリにも各サービスの起動処理にも手を入れない。Docker のログ (`json-file`) はそのまま残るので、`make logs` と Web UI のログ表示は変わらない。
- コンテナを削除 (`make down`、`run --rm`) してもファイルは残る。調べるときは、`make log-events` で `evt=` の行を時刻順の表にできる ([doc/monitoring.md](./monitoring.md))。
- `make log-collector` で起動する (イメージが無ければ取得する。取得にはネットワークが要る。`make build-robot` でも取得する)。`restart: unless-stopped` なので、ホストの再起動後も残る。`make slam` / `navigation` / `slam-gnss-2d` は、イメージがあれば起動する (無ければ案内を表示して続ける)。`make down` で止まる。
- 対象は `COMPOSE_PROJECT_NAME` (未設定ならディレクトリ名 `mg_robot`) のコンテナだけ。ディレクトリ名を変えたときは、`.env` に `COMPOSE_PROJECT_NAME` を書く。
- コンテナを起動する**前**から動かしておく (起動したあとのログから書き出す)。
- 設定は `docker/log-collector/vector.toml`。止めたいときは、サービスを起動しない (`make down` か `docker compose stop log-collector`)。ロボットの動作には影響しない。
- 古いファイルは `make logs-clean [DAYS=14]` で削除する。

### 操作

| コマンド | 内容 |
| :--- | :--- |
| `make logs svc=<名前> [TAIL=200] [SINCE=10m]` | サービスのログを追う |
| `make logs-all [TAIL=100]` | 全サービスのログをまとめて追う |
| `make log-collector` | 全サービスのログを、ホストに常時書き出す `log-collector` を起動する |
| `make logs-export [svc=<名前>]` | ログを `${HOME}/ros2_data/logs/<日時>/<サービス>.log` に書き出す (手動) |
| `make logs-clean [DAYS=14]` | 古いログ (ROS のファイルログと、書き出したログ) を削除する |
| `make log-events [LOGS= BAG= SINCE= LEVEL= DOMAIN= ...]` | イベントログ (`evt=`) を時刻順の表にする |

### ベストプラクティス

- アプリは標準出力に出し、ログのファイル管理は Docker に任せる。ROS 2 は標準出力のほかに `ROS_LOG_DIR` へファイルも書くため、ホストにマウントして残し、`make logs-clean` で古いものを消す ([共通のコンテナ設定](#共通のコンテナ設定))。
- ローテーションは必ず設定する。無制限のままだと、実機 PC で長時間起動したときにディスクを圧迫する。
- 設定は compose で管理し、ホスト全体の既定 (`/etc/docker/daemon.json`) は保険として使う。
- ドライバ `local` は Docker 推奨で、圧縮と既定のローテーションを持つ。ただしログファイルを直接読むツールとは相性が悪いため、本プロジェクトは `json-file` にしている。

### ホスト全体の既定 (任意。実機 PC の初期設定)

compose の設定がないコンテナ (手で `docker run` したものなど) にも上限をかけるときは、`/etc/docker/daemon.json` に追記して Docker を再起動する (`sudo systemctl restart docker`。起動中のコンテナが止まるため、停止してから行う)。**既存の設定 (例: `runtimes.nvidia`) を消さずに、`log-driver` と `log-opts` を足す** (値は例)。

```json
{
  "log-driver": "json-file",
  "log-opts": { "max-size": "10m", "max-file": "5", "compress": "true" },
  "runtimes": { "nvidia": { "args": [], "path": "nvidia-container-runtime" } }
}
```

これは新しく作るコンテナにだけ効く。

## 共通のコンテナ設定

`compose.yaml` の先頭にある YAML アンカー (`x-*`) に共通の設定をまとめ、各サービスが `<<:` で取り込む。

- ネットワークは `host`。
- **権限**: センサのデバイスを使うサービス (`slam`・`navigation`・`slam-gnss-2d`・`develop`・Gazebo 系など) は、`privileged: true` と `/dev` のマウントを使う (センサのシリアルポートのため)。デバイスを使わないサービス (`foxglove-bridge`・`system-manager`・RViz2 系・`waypoint-editor`・`web-ui`) は、`privileged` も `/dev` も使わない。RViz2 系と `waypoint-editor` は、GPU 描画のために `/dev/dri` だけを渡す。新しいサービスを足すときは、デバイスが要らなければ `x-runtime-core` / `x-develop-core` を使う。
- GUI (RViz2、Gazebo) を使うときは、先にホストで `make xhost` を実行する。
- データの置き場として、ホストの `${HOME}/ros2_data` を `/root/ros2_data` にマウントする ([environment.md](./environment.md))。
- DDS は `rmw_cyclonedds_cpp`。開発 PC と実機 PC をまたぐシナリオテストでは、`docker/cyclonedds/remote.xml` で通信相手とインターフェースを指定する ([mg_scenario_test の README](../mg_scenario_test/README.md))。
- **起動と終了**
  - `entrypoint` は `docker/ros_entrypoint.sh`。ROS 2 とワークスペースの `setup.bash` を読み込んでから、`command` に `exec` で置き換わる。`command` に `source` を書く必要はない (`web-ui` だけは、イメージに `/app` を焼き込んでいて再ビルドが要るため、`command` で `source` している)。
  - `command` は `ros2 launch ...` のようにそのまま書く。`$$VAR` などシェルの展開が要るときだけ `bash -c "exec ..."` とする (`exec` しないとシグナルが届かない)。
  - `init: true` で PID 1 に tini を置き、`stop_signal: SIGINT` と、ROS 2 が終了を終えるだけの `stop_grace_period` を設定している。`docker stop` (system_manager の停止も同じ) が SIGINT で ROS 2 の launch を正常終了させるため、rosbag の mcap や Nav2 を安全に閉じられる。猶予内に終わらなければ SIGKILL になる。
  - `tty` は付けない。ログに色コードが混ざるのを避けるため。対話で使うときは `run -it` や `exec` が tty を確保する。
- **環境変数**: `x-common-env` が全サービス共通 (`PYTHONUNBUFFERED`、`ROS_LOG_DIR`、`RCUTILS_CONSOLE_OUTPUT_FORMAT`)。GUI を使うサービスは `x-gui-env` (`DISPLAY` を追加)。サービスごとの `environment` は、これを `<<:` で取り込んで追加する。
- **ROS のファイルログ**: `ROS_LOG_DIR` により、ホストの `${HOME}/ros2_data/ros_log` に保存される (launch のログと、ノードごとのログ)。コンテナを削除しても残る。古いものは `make logs-clean [DAYS=14]` で削除する。コンソールの出力は、上の「ログ」の Docker のログに入る。
- `develop` コンテナの起動コマンドは `sleep infinity`。
