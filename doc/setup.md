# 環境の準備

新しい PC で、リポジトリを取得してからコンテナを起動できるまでの手順と、ファイルを変えたときに何をすれば反映されるか。
イメージの構成とログの設定は [docker.md](./docker.md)、`.env` の変数は [environment.md](./environment.md)、走らせる手順は [operation.md](./operation.md)。

## PC の種類

| PC | 用途 | ビルド | `.env` の `SIMULATION` |
| :--- | :--- | :--- | :--- |
| 開発 PC | シミュレーション、テスト、rosbag の解析 | `make build-sim` | `true` |
| 実機 PC (ロボットに載せる PC) | センサとモータをつないだ走行、地図作成 | `make build-robot` | `false` |

## 1. Docker

1. [Docker Engine](https://docs.docker.com/engine/install/) と Compose プラグインを入れる。必要な版は [docker.md の前提条件](./docker.md#前提条件)。
2. `sudo` なしで使えるように、ユーザーを `docker` グループに入れ、ログインし直す。`docker` グループのユーザーは、ホストの root と同じ権限を持つ。

   ```bash
   sudo usermod -aG docker "$USER"
   docker compose version          # ログインし直してから確かめる
   ```
3. Gazebo を GPU で動かす PC では、[GPU の前提条件](./docker.md#前提条件)も満たす。

イメージは 1 つで 10 GB 前後あり、ビルドのキャッシュも残る。ディスクに余裕がある PC で行う。

## 2. リポジトリとデータの置き場

```bash
git clone git@github.com:MetroGlide/mg_robot.git
cd mg_robot
mkdir -p ~/ros2_data/map ~/ros2_data/rosbag ~/.ignition
touch ~/.Xauthority
cp .env.example .env
```

- `~/ros2_data` は、地図・rosbag・ログの置き場としてコンテナにマウントされる。`~/.ignition` は Gazebo のモデルのキャッシュ、`~/.Xauthority` は GUI の認証に使う。先に作っておかないと、Docker が root の所有のディレクトリとして作る。
- `.env` は Git の対象外で、PC ごとに編集する。最初に見るのは `SIMULATION`、`USE_GPU`、地図と rosbag のパス。
- 地図・ウェイポイント・rosbag はリポジトリに含まれない (シミュレータ用のものを除く)。構成は [データディレクトリ](./environment.md#データディレクトリの構成)。

## 3. ビルド

```bash
make build-sim      # 開発 PC
make build-robot    # 実機 PC
```

初回は、ROS のパッケージの取得と全パッケージのビルドで時間がかかる。ネットワークが要る。

## 4. 動作の確認

| PC | 確認 |
| :--- | :--- |
| 共通 | `make test` が通る |
| 開発 PC | `make xhost` のあと `make scenario-env GUI=1` で、シミュレータの中のロボットが表示される。`make scenario-env-stop` で止める |
| 実機 PC | udev ルールを入れる ([operation.md](./operation.md#1-準備))。`ls -l /dev/ttyRobot-*` に、つないだ機器が並ぶ |

warehouse のワールドは、初回の起動で 3D モデルを Gazebo Fuel から取得する (ネットワークが要る。2 回目からは `~/.ignition` を使う)。ほかのワールドに要るモデルは [mg_simulation の README](../mg_simulation/README.md#モデル)。

## VS Code の Dev Container

`.devcontainer/` に設定がある。「Reopen in Container」で、`develop` サービスのコンテナの `/app` が開く。先に `.env` の作成と `develop` のイメージのビルドを済ませておく。

## 変更を反映する方法

リポジトリは、コンテナの `/app` にマウントされる。イメージの中のインストール先は、`/app` のファイルへのシンボリックリンク (`colcon build --symlink-install`) なので、既存のファイルの編集はビルドなしで反映される。
イメージを作り直したら、`make navigation` などで起動し直す (`make restart` は、前のイメージのコンテナのまま再起動する)。

| 変えたもの | すること |
| :--- | :--- |
| 既存の Python、launch、パラメータの yaml、BT の xml、URDF | ノードを起動し直す |
| 上の種類のファイルの追加・改名 (`CMakeLists.txt` への登録を含む) | イメージを作り直す (リンクはビルドのときに作られる) |
| C++ のソース | イメージを作り直す。試すだけなら、下のようにコンテナの中でビルドする |
| `mg_msgs` などのメッセージ・サービス | 使うサービスのイメージをすべて作り直す (`make build-sim` か `make build-robot`)。Web UI で使う型は `schemas.ts` も合わせる |
| `package.xml`、`requirements.txt`、`*.rosinstall` | イメージを作り直す (依存のパッケージが入る) |
| Web UI のフロントエンド | `make build svc=web-ui` のあと `make ui-all`。開発中は `make ui-dev-all` ですぐ反映される |
| `mg_system_manager` の Python | `make restart svc=system-manager` |
| `.env`、`compose.yaml` | コンテナを作り直す (`make navigation` など、起動のターゲットを実行し直す。`make restart` では反映されない) |

特定のイメージだけを作り直すには、`make build svc=<サービス名>` を使う。サービスとイメージの対応は [docker.md](./docker.md#イメージ構成)。

### コンテナの中で C++ をビルドする

```bash
make shell-develop
cd /root/ros2_ws
colcon build --symlink-install --packages-select mg_navigation --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

結果は、その `develop` コンテナの中だけに残り、コンテナを作り直すと消える。`navigation` など、ほかのサービスには反映されない。確かめ終わったら、イメージを作り直す。
