# 自己位置推定の評価

自己位置推定 (ホイールオドメトリ + AMCL + GNSS の EKF 融合) を、rosbag から評価する `eval_localization.py` と、
パラメータの変種を rosbag の再生で比べる `run_localization_variant.sh`。実機は使わない。
概要は [tools の README](../README.md)、自己位置推定の構成は [mg_navigation](../../mg_navigation/doc/localization.md)。

## `eval_localization.py` (自己位置推定の評価)

オドメトリ + AMCL + GNSS を EKF で融合した自己位置推定の出力を rosbag から評価します。
実機のナビ走行の bag と、再生評価の出力 bag のどちらにも使えます。

```bash
# 真値なし (滑らかさ・EKF と AMCL の挙動)
make bag-eval-localization BAG=/root/ros2_data/rosbag/<bag> TO_TOOLS=1
# 真値あり (評価 bag の SLAM 出力)
make bag-eval-localization BAG=<bag> GT_DIR=<評価 bag の SLAM 出力>
# 別走行の評価: 地図を作った走行の SLAM 出力も渡し、真値をその座標系へ移す
make bag-eval-localization BAG=<bag> GT_DIR=<評価 bag の SLAM 出力> MAP_GT_DIR=<地図の SLAM 出力>
```

推定姿勢は `/tf` の `map→odom` と `odom→base_footprint` を合成して求めます (Nav2 が使う姿勢と同じ)。

| 指標 | 内容 |
| :--- | :--- |
| 滑らかさ | `map→odom` の更新でロボットの姿勢が飛ぶ大きさ (AMCL / GNSS の補正が Nav2 に与える影響) |
| 精度 | 真値 (`pose_graph.json`) との位置・yaw の誤差。全体と時間窓ごと |
| NEES | EKF の共分散が誤差に見合うか (自由度 3 の一貫した推定なら平均 3、95% が 7.8 以下) |
| NEES の残差 | 地図と真値の局所的な偏り (誤差の移動中央値、窓幅は `--nees-offset-window`) を除いた NEES。読み方は [台帳](../../mg_navigation/doc/localization_failure_ledger.md#nees-の読み方) |
| EKF と odom | EKF の速度とホイールオドメトリ速度の差・遅れ、EKF の σ |
| AMCL | σ、遅延 (bag の記録時刻と header が同じ時計のときのみ)、届いた時点の推定姿勢との差 |
| ずれた事象 | 推定が真値から大きくずれた区間。1 s ごとの誤差の中央値が、位置か yaw の閾値を超えた区間で、近い区間はつなぐ。時刻に沿って数えるので、角の外や、真値が途中で欠けた後の事象も数える。事象ごとに、最後までずれたままか、始まる前の GNSS の σ を出し、閾値を変えたときの件数 (感度) も出す |
| 角 | 真値の軌跡から角 (短い時間で向きが大きく変わる区間) を見つけ、角ごとに**ずれた** (角の始まりから抜けた後までに事象が重なった。自己位置監視が後で戻したものも含む) か、**取り違えたまま** (その事象が抜けた後も続いた) かを出す |
| GNSS が弱い時間 | `/odom/gps` の σ が大きいか、届いていない時間と、それ以外の時間に分けた位置誤差 |
| 故障注入 (`FAULTS=`) | 故障ごとの最大誤差・復旧までの時間・検知までの時間、故障のない区間での誤検知の回数 |
| 止める要求 | 自己位置監視が走行を止めてほしいと要求した回数と時間 (実機ではこの間、走行が止まる) |

- `--start` / `--end`: 評価する区間 (先頭からの経過秒)
- `--ok-threshold` / `--hold-sec`: 復旧とみなす位置誤差と、その誤差以下でいる時間
- `--turn-min-deg` / `--turn-window`: 角とみなす向きの変化と、それを探す時間の幅
- `--deviation-position` / `--deviation-yaw-deg` / `--deviation-merge-sec`: ずれた事象とみなす誤差と、1 つの事象にまとめる間隔。真値と地図の座標が局所的にずれるデータセット (下記) では、位置の閾値をそのずれより大きくし、主に向きで判定する
- `--turn-after`: 角を抜けた後、事象が続いているかを見る時間
- `--gnss-weak-sigma` / `--gnss-stale-sec`: GNSS が弱いとみなす σ と、届いていないとみなす間隔
- `--map-frame` / `--odom-frame` / `--base-frame` / `--*-topic`: フレーム名とトピック名の変更

## `run_localization_variant.sh` (自己位置推定の再生評価)

自己位置推定のスタック (`map_server` / AMCL / GNSS ブリッジ / EKF) だけを起動し、rosbag のセンサデータ
(`/odom` `/scan_top_lidar` `/navpvt` `/gps/fix`) を再生して、推定結果を `eval_localization.py` で評価します。
パラメータを変えた「変種」を同じ条件で試して比べるためのものです。実機は使いません。

```bash
# 現状のパラメータでベースラインを測る (短縮版データセット)
tools/scripts/run_localization_variant.sh baseline
# パラメータを書き換えた変種 (プレフィックス: ekf. / amcl. / bridge.)
tools/scripts/run_localization_variant.sh lag_on ekf.smooth_lagged_data=true ekf.history_length=1.0
tools/scripts/run_localization_variant.sh light_amcl amcl.max_particles=2000 amcl.max_beams=240 --cpus 4
# 本番のデータセット (10 分)
tools/scripts/run_localization_variant.sh baseline --dataset map043837_eval051635
# 変種同士を比べる
docker run --rm -v $PWD:/app -v ~/ros2_data:/root/ros2_data mg_develop:latest \
  python3 /app/tools/scripts/compare_localization.py <出力ディレクトリ1> <出力ディレクトリ2>
```

| オプション | 内容 (既定値は `--help` と各スクリプトが正) |
| :--- | :--- |
| `--dataset <名前\|パス>` | `tools/datasets/localization/` の定義 |
| `--runs N` | 繰り返す回数。AMCL は乱数を使うため、分布で比べる |
| `--init gt\|gnss` | 初期姿勢。`gt` は真値を与える、`gnss` は GNSS による初期化に任せて初期化も評価する |
| `--initializer true\|false` | GNSS から AMCL の初期姿勢を与えるノード。`--init` に応じて切り替わる (`gt` では使わず、`gnss` では使う) |
| `--monitor none\|watchdog\|supervisor` | 自己位置の監視ノード (AMCL 検証ゲートは `--gate true`)。`--init` に応じて切り替わる (`gt` では `none`、`gnss` では `watchdog`) |
| `--profile <名前>` | 自己位置監視の設定に重ねるプロファイル (`--monitor supervisor` のとき) |
| `--gate true\|false` | 自己位置監視ノードの中で AMCL 検証ゲートを使う (`--monitor supervisor` のとき。AMCL 検証ゲートの設定は `sup.gate.<key>` で書き換える) |
| `--faults <yaml>` | センサ入力に故障を注入して、復旧を評価する (`tools/datasets/localization/faults/`) |
| `--no-particles` | AMCL の粒子 (`/particle_cloud`) を記録しない (記録の容量を抑える) |
| `--start S` / `--duration D` | 評価する区間 (データセットの値を上書き) |
| `--rate R` | 再生速度。処理が間に合わなくなるため実時間が基本 |
| `--cpus N` | コンテナが使える CPU 数。開発 PC は実機より速いため、実機相当に絞って AMCL の遅延を見る |
| `--ekf-file` `--nav2-file` `--bridge-file` `--odom-file` `--supervisor-file` | パラメータファイルを、リポジトリのファイルではなく指定したファイルから複製する (複数行のリストなど、1 行の書き換えでは変えられない変更に使う) |

書き換えるパラメータは `プレフィックス.キー=値` で指定します (キーはドット区切り)。

| プレフィックス | ファイル | ノード |
| :--- | :--- | :--- |
| `ekf.` | `mg_drivers/params/ekf_global.yaml` | `ekf_global_node` |
| `amcl.` | `mg_navigation/params/nav2_params.yaml` | `amcl` |
| `bridge.` | `slam_gnss_2d/slam_gnss_2d/params/nav_bridge.yaml` | `slam_gnss_nav_bridge` |
| `odom.` | `mg_drivers/params/wheel_odom_corrector.yaml` | `wheel_odom_corrector_node` |
| `sup.` | `mg_localization_supervisor/config/supervision.yaml` | (自己位置監視の設定。ROS2 パラメータではないので、トップレベルからのパスで書く。例: `sup.detectors.amcl_gnss.params.threshold=8.0`) |

- 出力: `<評価 bag>/eval_loc/<データセット>/<名前>/{params/, run_N/, summary.md}`。`run_N/eval_localization.md` に試行ごとの評価、`summary.md` に試行をまとめた表が入ります。
- 起動前に、関連パッケージ (`localization_replay.sh` の `BUILD_PKGS`) をコンテナ内で増分ビルドします。ソースの変更はイメージの再ビルドなしで反映されます。
- 書き換えられるのは既存のキーの値です。複数行にまたがるリスト (`odom0_config` など) も、`ekf.odom0_config="[true, true, ...]"` のように新しい値を 1 行で渡すとまとめて置き換えられます。キーが元のファイルに無い場合はエラーになります。
- 再生にはシーケンサがないので、AMCL 検証ゲート (`--gate true`) の「止まってから補正する」は止まらないまま上限の時間を待つことになる。照合の判定を見るときは、補正の大きさの上限を広げて、その場で補正する (`sup.gate.settings.small_correction_m`・`sup.gate.settings.small_correction_rad`)。止まってからの姿勢補正は、シナリオ試験で確かめる。
- `sup.` は、自己位置監視の設定を YAML として読み直して書き出す (`patch_params.py --plain`) ので、フロー形式 (`{threshold: 6.0}`) の中の値も書き換えられます。複製した設定にはコメントが残りません。プロファイルのファイルも変種のディレクトリに複製します。
- 実機と同じく、ホイールオドメトリは補正ノードを通して `/odom/raw` → `/odom` になります。
- ROS の通信は `ROS_LOCALHOST_ONLY=1` とランダムな `ROS_DOMAIN_ID` で隔離しており、実機や他のコンテナと混ざりません。複数の変種を並列に実行できます (各コンテナが起動時にビルドするので、同時に起動すると、スタックの起動が 180 s を超えて試行が無効になることがあります。多く並べるときは、1 回だけビルドする `run_localization_queue.py` を使います)。
- 真値の初期姿勢を送れなかった試行と、初期姿勢が AMCL に届かなかった試行は、無効として 1 回だけやり直します。
- 同じ変種名で再実行すると、その変種の `run_N` は上書きされます。

### 評価の進め方

1. **ベースラインを測る**: 変更前の状態で `run_localization_variant.sh baseline` を実行する。試行間のばらつきが分かる。
2. **1 つずつ変える**: 変種を 1 つのパラメータ (または 1 組の関連するパラメータ) だけ変えて実行する。複数を同時に変えると効果を分離できない。
3. **複数の試行で比べる**: AMCL は乱数を使い、条件によっては試行の約半数が破綻する (`movingstart`)。誤差の代表値だけでなく、**ずれた試行の割合**と
   **ずれたまま終わった試行の割合**を見る。効果の小さい差は、試行数 (`--runs`) を増やさないと判断できない。
4. **比較表を作る**: `compare_localization.py <変種のディレクトリ...>` (先頭が基準)。各セルは試行の中央値 (最小–最大) で、試行の 1 つが崩れても代表値が動かない。
5. **実機で確認する**: 採用する変更は、実機の走行でも同じコースを走り、記録した bag を `make bag-eval-localization` で評価して、再生の結果と食い違わないか確かめる。

注意すること:
- 再生を始める時点は、ロボットが**止まっている**ところを選ぶ (実運用は止まった状態で初期化する)。
- 並列に実行できるが、負荷が高いと AMCL の遅延が変わる。AMCL の遅延や CPU に関わる評価は、`--cpus` を指定して 1 つずつ実行する。
- 評価データの記録に不具合がないか確認する。051635 では、ホイールオドメトリの速度が 0 のまま姿勢だけ更新される期間があった (上記)。

### AMCL の粒子の仮説

再生の記録には AMCL の粒子 (`/particle_cloud`) が入ります (`--no-particles` で外せます。記録の容量の大半を占めます)。`analyze_particle_modes.py` で、粒子を仮説 (峰) に分け、仮説が割れた時間と、真値に近い仮説 (正しい仮説) が負けた・消えた時間を出せます。角で誤った向きに収束するとき、正しい仮説がいつまで残っていたかを調べるのに使います。

```bash
# コンテナ内で
python3 tools/scripts/analyze_particle_modes.py <変種>/run_1/output --gt-dir <評価 bag の SLAM 出力>
```

粒子は、位置と向きの格子の連結成分に分けたうえで、連結成分の中の向きの分布に深い谷があれば、さらに分けます (`--valley-ratio`)。角では粒子が向きに扇形に広がり、格子ではつながったまま 2 つの山になることがあるためです。仮説ごとの行 (重み・平均・標準偏差・真値からの誤差) は `<CSV 名>_modes.csv` に出ます。

nav2 の AMCL はリサンプリングの後に粒子を出すので、仮説の重みは粒子の数の割合で、尤度の比ではありません。

`--correct-position` は、真値と地図の座標のずれ (下記) より大きくします。

### スキャンを地図に重ねる

`plot_scan_on_map.py` で、指定した時刻の LiDAR のスキャンを、真値の姿勢と推定の姿勢 (再生の記録の `/amcl_pose`) に置いて、地図に重ねて描けます。推定がずれた時刻に、スキャンが真値の姿勢で地図と合うか、推定の姿勢で地図の何に引き寄せられたかを見るのに使います。`--map` を複数渡すと、地図ごとに 1 行で並べます (自己位置推定用の地図と、その走行の SLAM 地図の比較など)。

```bash
# コンテナ内で
python3 tools/scripts/plot_scan_on_map.py <評価 bag> --map <自己位置推定用の地図の yaml> --map <SLAM 出力>/map.yaml \
    --gt-dir <評価 bag の SLAM 出力> --estimate <変種>/run_1/output --times <時刻をカンマ区切り>
```

時刻は、評価 bag の最初のスキャンからの経過秒です。再生の記録から出す時刻 (評価レポート、`analyze_particle_modes.py`) は、再生の記録の先頭からの経過秒なので、少しずれます。

### センサ故障の注入

`--faults` で、再生中のセンサ入力に故障を注入して、検知と復旧を評価できます (`fault_injector.py`)。
故障の定義は YAML で、時刻は再生開始からの経過秒です。
kidnap と `amcl_drift` は `/initialpose` を使うので、自己位置監視が人による再初期化として受け入れないよう、`--faults` を指定すると自己位置監視の `external_reinit.topics` を空にします (`sup.external_reinit.topics=...` を渡せば、そちらが優先)。

| 種類 | 内容 |
| :--- | :--- |
| `kidnap` | その時刻の推定姿勢をずらした姿勢を `/initialpose` に送り、AMCL だけをずらす。`std` で撒く広さを指定できる (`kidnap`・`manual_pose` 共通) |
| `manual_pose` | その時刻の推定姿勢をずらした姿勢を、手動の初期姿勢の専用トピック (`/localization/manual_initial_pose`) に送る。故障ではなく、人が Web UI でおおよその姿勢を与える経路を確かめるためのもの |
| `set_pose` | 故障ではなく走行の手順の再現。地図座標の姿勢を、`via` で選んだ先 (`initialpose`: AMCL と EKF、`manual`: 手動の初期姿勢、`manual_as_given`: 照合しない手動の初期姿勢) に送る。真値のない実機の記録で、出発時にオペレータが与えた姿勢を与える |
| `gnss_bias` | `/navpvt` の位置にバイアスを乗せる (`carr_soln` で解の種類も変えられる) |
| `gnss_drop` | `/navpvt` を止める |
| `gnss_noise` | GNSS の位置に雑音を足す。`tau` を与えると偏りが `tau` 秒程度続く形 (単独測位の誤差)、省略すると毎回独立。同じ測位の `/navpvt` と `/gps/fix` には同じ雑音を足す。雑音のない GNSS は `rewrite_gnss.py` で記録の GNSS を真値に置き換えて作る |
| `gnss_bias_field` | 場所で向きと大きさが変わる GNSS のずれ (地図の歪みや、地図と GNSS の手合わせの誤差)。地図座標の点に置いたずれを、ガウスの重みでなめらかに補間する (定義は `tools/common/faults.py`) |
| `odom_scale` | 生のオドメトリの並進・旋回を拡大する (ホイールのスリップ。生じたずれはその後も残る) |
| `scan_drop` | LiDAR のスキャンの一部の角度を欠測にする |
| `amcl_drift` | 区間の中で `interval` 秒ごとに、AMCL の推定を `rate`×`interval` だけずらした姿勢を `/initialpose` に送り、AMCL を少しずつずらす (送るたびに粒子は送った姿勢の周りに撒き直される) |
| `amcl_off` | 故障ではなく走行の手順の再現。区間の間、ウェイポイントの `amcl_off`〜`amcl_on` と同じ要求元で AMCL のゲートを閉じる。`scan_halt` と組むと、事前地図のない区間を AMCL を止めて通り、戻すときに照合する流れを作れる (`mapless_section_300s.yaml`)。オフライン評価には注入できない |
| `gnss_primary` | 故障ではなく走行の手順の再現。区間の間、GNSS ブリッジを「GNSS を主に使う」状態にする (ウェイポイントの入口の `set_gnss_primary`)。オフライン評価には注入できない |
| `amcl_reseed` | 故障ではなく走行の手順の再現。その時刻に自己位置監視へ撒き直しを求める (ウェイポイントの `amcl_reseed`)。`amcl_off` の終わりの少し前に置く。`amcl_off`・`gnss_primary` と組んで、地図と合わない区間を GNSS を主に使って通り、出口で撒き直して戻す流れを作れる (`tc20261205_R*_gnss_section.yaml`)。オフライン評価には注入できない |

評価レポートには、故障ごとの最大誤差・復旧までの時間・自己位置監視ノードの検知までの時間と、
**故障のない区間で状態が NORMAL 以外になった回数 (誤検知)** が出ます。

### データセット

`tools/datasets/localization/*.yaml` に、地図 (`localization_yaml` / `gnss_transform` / `slam_dir`)、評価する走行 (`bag` / `slam_dir`)、区間 (`start_offset` / `duration`) を定義します。

真値 (`slam_dir`) は省けます。SLAM の出力がない実機の走行の記録などは、`--init gnss` で再生し、真値なしの指標 (滑らかさ・EKF と AMCL の挙動・自己位置監視の停止と減速) だけを評価します (`--init gt` では失敗します)。

| データセット | 内容 |
| :--- | :--- |
| `same_run_043837` | 地図を作った走行をそのまま評価。手早いチェック用。地図がその走行に合わせ込まれているため楽観的な結果になる |
| `map043837_eval051635` | 別走行 (地図は 043837、評価は 051635 の 760〜1400 s)。本番用 |
| `map043837_eval051635_short` | 上の 760〜960 s だけ。動作確認と粗い比較用 |
| `map043837_eval051635_movingstart` | 051635 の 800〜980 s。**動いている最中から**始める厳しい条件で、AMCL が試行の約半数で進行方向にずれて固まる。復旧の仕組みの効果を、破綻した試行の割合で比べる用 |
| `map043837_eval051635_twist_glitch` | 051635 の 540〜720 s。ホイールオドメトリの速度が 0 のまま姿勢だけ更新される不具合区間 (下記) |
| `map20261017r1_eval051635_corner` | 今の自己位置推定用の地図 (`map_for20261017` の Region1) で、051635 の先頭から角を抜けるまで。区間の終わり近くの角で、AMCL の粒子が割れて誤った向きに収束する (粒子の数や動きのノイズの設定による)。角でずれた試行の割合で比べる用。地図を作った走行の SLAM 出力が無いため、真値は評価する走行の SLAM 出力をそのまま使う (地図の `gnss_transform.yaml` とアンカーが同じで回転も 0)。切り貼りの地図なので、場所によって真値と地図の座標が 1 m 以上ずれる |

| `tc20261128_region3_stop` | 実機の走行の記録 (2026-11-28) の Region3。長い停止の間に単独測位が大きく移った区間と、スキャンと地図の一致が低く推定が崩れた区間を含む。真値なし |
| `tc20261205_R{1,4,5,6}` | 実機の走行の記録 (2026-12-05) の Region1、出発の 5 s 前から。出発〜WP3 は環境が地図と合わない区間。初期姿勢と区間の手順は `faults/tc20261205_R*_gnss_section.yaml` で与える (`--init gnss --initializer false`)。真値なし |
| `map20261017r{N}_eval{走行}` | 評価セットの区間。今の地図の Region{N} に入っている範囲で、止まっている時点から始める。地図のディレクトリには `pose_graph.json` が無いので、`map.slam_dir` には地図とアンカーが同じ 051635 の SLAM 出力を書く |

別走行では、評価する走行の SLAM 出力 (`pose_graph.json`) を、UTM 経由で地図の座標系へ移して真値にします。次の点に注意してください。
- 真値と地図の位置合わせの精度は、2 つの SLAM を作ったときの GNSS の精度で決まります。RTK Fix が少ない bag (051635 は Fixed 0%) では約 1 m ずれるため、絶対値ではなく**変種同士の相対比較**に使ってください。評価レポートには、走行全体を SE(2) 整合した後の誤差 (地図に対する整合性) を併記します。
- 評価する走行が、地図の範囲外を通る区間では AMCL が使えず破綻します。区間は地図がカバーする範囲に絞ってください (051635 は地図 043837 に対して 0〜138 s / 462〜1586 s / 1636〜1856 s が範囲内。範囲に入った直後の 462〜540 s も特徴が乏しく誤差が大きい)。
- **ホイールオドメトリの速度 (twist) が 0 になる不具合**: 051635 の 370〜730 s では、ドライバの速度が 0 のまま姿勢だけが更新されています (043837 は全区間で正常)。EKF は速度を観測として使うので、この区間では速度の共分散を小さくするほど破綻します。補正ノードの `twist_source: pose_diff` (姿勢の差分から速度を求める) で影響を受けなくなります。`odom.twist_source=pose_diff` で試せます。区間を選ぶときは `mg_drivers` の速度と姿勢の差分が一致しているか確認してください。
- 再生を始める位置は、評価する走行でロボットが**止まっている**時点を選んでください。動いている最中から始めると、初期化直後の収束前に走り出すことになり、実運用より厳しい条件で AMCL が破綻しやすくなります (051635 は 722〜810 s が停止中)。
- `--init gt` では、初期姿勢を与えた直後の一定時間 (`EVAL_SKIP`) を評価から除きます。

### 評価セット

1 つの場所や条件だけで変種を選ぶと、ほかの場所で悪くなるのを見落とします。評価セット (`tools/datasets/localization/sets/<名前>.txt`) は、複数の条件 (データセットと追加の引数) を 1 行ずつ並べたものです。`run_localization_set.sh` で全条件を並列に再生し、`compare_localization_set.py` で、条件ごとと全条件をまとめた値を名前どうしで比べます。

```bash
# 全条件を回す (残りの引数は各条件の run_localization_variant.sh に渡す)
tools/scripts/run_localization_set.sh base --jobs 8 --runs 3 --monitor supervisor
tools/scripts/run_localization_set.sh a2low --jobs 8 --runs 3 --monitor supervisor amcl.alpha2=0.05
# 比べる (ホストでもコンテナ内でも実行できる)
python3 tools/scripts/compare_localization_set.py base a2low -o set_summary.md
# 基準と比べて、許容差を超えて悪くなった条件に印を付ける
python3 tools/scripts/compare_localization_set.py --baseline base base a2low -o set_summary.md
```

- 変種の出力は、条件ごとに `<評価 bag>/eval_loc/<データセット>/<名前>_<ラベル>/` に入ります。ログは `tools/data/variants/set_<名前>/` です。

複数の構成をまとめて回すときは、`run_localization_queue.py` を使います。構成 × 条件 × 試行を 1 つの待ち行列にし、空いた枠から 1 試行ずつ回すので、最も長い条件で全体が頭打ちになりません。

```bash
tools/scripts/run_localization_queue.py --set focus --runs 5 --jobs 8 \
    --config "base_sup=--monitor supervisor --no-particles" \
    --config "a2_sup=--monitor supervisor --no-particles amcl.alpha2=0.1"
# 反復: 短い区間の評価セットで、まず 3 回回し、結果が割れた条件だけ 5 回まで足す
tools/scripts/run_localization_queue.py --set focus_short --runs 5 --min-runs 3 --config "..."
```

- パッケージは最初に 1 回だけビルドしてイメージ (`--replay-image`) にし、各試行はそれを使います。Python のノードとスクリプトはリポジトリを参照するので、変えたら次の実行に反映されます (C++ は次の実行の最初のビルドで反映されます)。
- 空きメモリが `--min-free-gb` を下回る間は、次の試行を起動しません。PC 全体のメモリが尽きると、試行のノードが落ちて記録が途中で切れます。
- 試行ごとに上限時間 (再生の長さに余裕を足したもの) を置き、超えたらコンテナを止めて失敗にします。失敗した試行は `--retries` 回までやり直します。
- `--min-runs` で始めの回数を減らすと、ずれた事象の有無か、ずれたまま終わったかが試行で割れた条件だけ、`--runs` 回まで足します。割れなかった条件は始めの回数のままなので、割合の細かい差は見えません。
- 同じ名前で回し直すと、その変種の前の試行 (`run_N`) は消えます。
- `map20261128` は、GNSS と整合させた地図 (`map_for20261128`。原点・GNSS の変換は `map_for20261017` と同じで、画像を直したもの) の領域ごとの区間です。区間は `robustness` の地図の区間と同じです。構成どうし (`legacy` と `supervised`) の比較と、実データでの誤った停止・減速・悪化がないことの確認に使います。
- `robustness` は、今の地図の領域ごとの区間と、補助の条件 (故障の注入、オドメトリの速度が 0 になる不具合) からなります。補助の条件は、古い地図 (043837) の区間です。`focus` は、その中で元の設定で AMCL がずれる事象が出た区間と故障の注入だけに絞ったもので、試行を増やして設定どうしの差を確かめるのに使います。`focus_short` は、`focus` の事象の区間を事象の前後だけに縮めた反復用の評価セットです。区間の途中から始めるので、事象の起きやすさが元の区間と変わりえます。設定を反復して絞るのに使い、関門の判定は `focus` (全区間・`--min-runs` なし) で行います。
- 全条件をまとめた割合は、条件をまたいで試行を合わせた割合です。条件ごとに試行の数が違うと、試行の多い条件の重みが大きくなります。
- `--baseline` の許容差 (「悪くならない」の範囲) は、`compare_localization_set.py` の `TOLERANCES` にあります。指標ごとに、絶対量と基準に対する割合の大きい方まで許します。比べる前に決めておき、試行の間のばらつきより大きくしてください。ずれた試行の割合と止める要求の回数は、基準より増えたら悪くなったとします。
- 閾値を変えたときの、ずれた試行の割合の表も出ます。閾値の選び方で結論が変わらないかを確かめてください。

## 自己位置監視のオフライン評価

`eval_localization_offline.py` は、自己位置監視のフレームワーク ([localization_supervisor](../../localization_supervisor/doc/design.md#オフライン評価)) の判定と総合を、再生評価の記録 (`run_N/output`) で実時間を待たずに回します。1 本あたり数秒で終わるので、判定のしきい値・重み・プロファイルを大量の事例で比べられます。

- 入力: 記録した推定器の出力 (AMCL・EKF・GNSS・オドメトリと、記録していれば AMCL の粒子 `/particle_cloud`) と、データセットの評価 bag のスキャン、データセットの地図。設定は `mg_localization_supervisor/config/supervision.yaml` ([mg_localization_supervisor](../../mg_localization_supervisor/README.md#自己位置監視の構成-supervisionyaml))
- `--faults`: 再生評価と同じ書式の故障を、**記録した標本に**注入します (`common/offline_faults.py` で変換)。kidnap と `amcl_drift` は AMCL の標本を、`gnss_bias` は GNSS の標本をずらし、`gnss_drop`・`scan_drop` は標本を欠かします。`odom_scale` は注入できません (記録した推定器の出力がオドメトリをすでに使っているため)。AMCL をずらすときは、AMCL の粒子 (設定の仮説の集合の情報源) も同じだけずらします (ずらさないと、粒子の仮説の判定と候補が、真の姿勢を知っていることになる)
- `--followers ekf=<割合>`: AMCL のずれに、EKF もその割合だけ引きずられた状態にします (実際の推定器は AMCL に引きずられるため)
- `--labels`: 記録したときに再生評価で注入されていた故障を、正解としてだけ使います (例: `kidnap_none` の変種の記録)
- `--profile` を並べると、同じ入力でプロファイルを比べます (`''` は既定の設定。`consecutive` は今の自己位置監視ノードと同じ判定と回数。`notify_only` は自動復旧しない。`gnss_fallback` は以前の動作)
- 自動復旧のプロファイルでは、自己位置監視が指示した再初期化を評価します。`--apply-reset`(既定 `amcl,ekf`)の姿勢の情報源は、指示の後の標本を、選んだ姿勢に合わせて、復旧して `NORMAL` に戻るまでを真似ます(空なら、指示を記録するだけ)。候補の誤差は、故障を注入する前の記録を真の姿勢として測り(`--truth`。既定は設定の `anchors.pose`)、`--ok-threshold` を超えたものを誤った復旧とします

```bash
# 採用している設定の記録 (run_1..N) に kidnap を注入し、既定の設定と今の自己位置監視ノード相当を比べる
tools/scripts/eval_localization_offline.py <評価 bag>/eval_loc/map043837_eval051635_short/adopted \
    --faults tools/datasets/localization/faults/kidnap.yaml --profile '' --profile consecutive

# 故障を注入せず、正常な記録での誤検知だけを見る (データセットを合わせる)
tools/scripts/eval_localization_offline.py <評価 bag>/eval_loc/map043837_eval051635_movingstart/adopted \
    --dataset map043837_eval051635_movingstart
```

develop コンテナで実行します (rosbag2_py を使うため)。出力は `<run>/offline/<故障の定義の名前>/<プロファイル>/` の `timeline.jsonl` (周期ごとの状態・総合・判定の値)、`events.jsonl`、`report.md` と、標準出力のプロファイルごとの比較表 (確認した故障の数、疑義・確認までの時間、`blame` の正解、誤検知、再初期化の回数・誤り・故障の区間の外・見送り、復旧までの時間) です。

- 検知の対象は姿勢をずらす故障だけです。標本が欠けるだけの故障の区間は、異常がない区間として誤検知を数えます。
- 誤検知は「故障の区間の外で確認に移った回数」で、記録そのものが崩れていた試行 (`movingstart` の一部) では正しい検知も含みます。真値 (`eval_localization.json` の誤差) と突き合わせてください。
- 記録済みの推定器の出力を使うので、自己位置監視が再初期化した後の挙動は `--apply-reset` の真似です。実際の推定器の収束は再生評価 (`run_localization_variant.sh`) で見ます。
- 記録に故障が含まれていた試行 (`--labels`) では、故障を注入する前の記録がないので、候補の誤差は真の姿勢と比べられません。`--gt` で、データセットの真値 (SLAM 出力) と比べます。故障を注入しない記録で実際にずれた事象 (角での誤収束) の、復旧の候補を確かめるのにも使います (再初期化ごとの差は `reinit_truth.json`、標準出力にプロファイルごとの表)。
- 判定の `allowance` は、正常な記録の `timeline.jsonl` の判定ごとの `score` の分布より上にします。
