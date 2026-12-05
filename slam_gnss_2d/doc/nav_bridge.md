# ナビゲーションとの連携 (slam_gnss_nav_bridge_node)

自律走行のとき、`slam_gnss_nav_bridge_node` が、保存された `gnss_transform.yaml` を読む。走行中に受信する生の GNSS (`/navpvt` または `/gps/fix`) を、地図の座標に直して、`/odom/gps` に配信する。
`mg_bringup` の `bringup_navigation.launch.py` が、ノード名 `slam_gnss_nav_bridge` で起動する (引数 `use_slam_gnss_bridge`、`bridge_params_file`、`gnss_transform_file`)。

```
[生の GNSS]  /navpvt (ublox_msgs/NavPVT) または /gps/fix (sensor_msgs/NavSatFix)
      │
      ▼
[slam_gnss_nav_bridge_node]
  1. GeographicLib で UTM に投影
  2. アンカーからの相対 → 地図の座標 ([gnss_transform.md](./gnss_transform.md))
  3. 変位ベクトルからヘディングを推定 (Circular EMA フィルタ)
  4. 解の種類 (Fix / Float / 単独) と水平精度 (hAcc) から、位置の分散を決める
  5. 車体が動いたときだけ、GNSS の移動がオドメトリと合う測位を出す (出す測位の間引き)
  6. アンテナの位置を、車体の中心 (base_footprint) の位置に直す (向きは EKF の map→base の TF)
      │
      ▼
[/odom/gps] (nav_msgs/Odometry) ──► ekf_global_node (位置)、gnss_amcl_initializer_node (初期化)
```

自己位置推定の全体 (AMCL・初期化・監視) は [mg_navigation](../../mg_navigation/doc/localization.md)。

## 出力

| トピック / サービス | 型 | 内容 |
| :--- | :--- | :--- |
| `/odom/gps` | `nav_msgs/Odometry` | 地図の座標の GNSS の位置 |
| `/slam_gnss_2d/anchor` | `sensor_msgs/NavSatFix` (transient_local) | アンカーの緯度経度。外部のノードと Web UI が、地図の絶対位置を知るため |
| `~/change_publish_state` | `std_srvs/SetBool` | `/odom/gps` の配信を止める・再開する (ウェイポイントの `gps_on` / `gps_off` が使う)。ノード名 `slam_gnss_nav_bridge` なら `/slam_gnss_nav_bridge/change_publish_state` |
| `~/publish_state` | `std_msgs/Bool` (transient_local) | 配信の状態。起動時と、切り替えたときだけ配信する |
| `~/set_gnss_primary` | `std_srvs/SetBool` | GNSS を主に使う状態の入り切り ([GNSS を主に使う状態](#gnss-を主に使う状態))。ウェイポイントの区間の入口と出口、自己位置監視の戻し忘れの防止、Web UI が使う |
| `~/gnss_primary_state` | `std_msgs/Bool` (transient_local) | GNSS を主に使う状態か。起動時と、切り替えたときだけ配信する (Web UI が表示する) |

### 診断とイベント

GNSS を地図に使えているか (採用しているか) を、診断 `slam_gnss_nav_bridge: adoption` (`diagnostic_updater`、集約で `/Robot/Localization/GnssBridge`) に出す。ublox の受信そのものの品質は `gnss_diagnostics_node` が出す。

| 状態 | レベル | メッセージ |
| :--- | :--- | :--- |
| 変換ファイルを読めなかった | `ERROR` | `GNSS transform not loaded` |
| `~/change_publish_state` で配信を止めている | `OK` | `publishing disabled` (意図した状態) |
| `adoption_timeout_sec` 以内に、使える測位があった | `OK` | `adopting GNSS` |
| 使える測位が無い | `WARN` (`not_adopting_level: ok` なら `OK`) | `not adopting GNSS: <理由>` |

理由 (`last_reject_reason`): `no fix` (Fix なし)、`low quality (not RTK or accuracy too low)` (解の種類・精度が条件を満たさない)、`GNSS motion disagrees with odometry` (GNSS の移動がオドメトリと食い違う。[出す測位の間引き](#出す測位の間引き))、`heading unavailable` (ヘディングを求められない)、`no GNSS data yet` (まだ受信していない)。動いていないために出さなかった測位は、使えているので採用とする。

採用の有無が変わったときだけ、イベント `gnss.adoption_changed` (`adopting`、`reason`) を出す ([doc/monitoring.md](../../doc/monitoring.md)。このパッケージは `mg_*` に依存しないので、書式を自分で守っている)。
GNSS の移動がオドメトリと食い違って出すのを止めたとき `gnss.motion_rejected` (`x`、`y`)、再開したとき `gnss.motion_resumed` を出す。
GNSS を主に使う状態を切り替えたとき `gnss.primary_changed` (`enabled`) を出す。診断の値 `gnss_primary` に今の状態を出し、`gnss_primary.warn_after_sec` を超えて続いたら `WARN` (`GNSS primary for a long time (not restored?)`) にする。

## 出す測位の間引き

単独測位は、止まっている間も位置がふらつく (建物の近くでは、止まったまま十数 m 移ることがある)。GNSS の移動で間引くと、ふらついた位置が止まっている間に EKF に入り、AMCL 検証ゲートが閉じているときは推定が引っぱられる (位置だけの測位でも、EKF の中で向きも回る)。そこで、次のように出す測位を決める。

1. 前に判定した測位から、車体のオドメトリ (`odom_frame_id`→`base_frame_id` の TF) で `min_publish_distance` 以上動くまで、出さない。止まっている間は判定しないので、止まる前の測位が基準として残る。
2. 動いたら、基準からの GNSS の移動量と、オドメトリの移動量を比べる。差が `motion_tolerance_m + motion_tolerance_ratio × 移動量` を超えたら、その測位を出さない (止まっている間に移った位置を、動き出した直後に入れない)。
3. 食い違った後は、続けて合う測位が `motion_resume_consecutive` 個揃ったら、出すのを再開する (GNSS が正しい位置へ戻った場合も、ずれたまま安定した場合も、再開した後の食い違いは自己位置監視が判定する)。

- 移動量は大きさだけを比べる (オドメトリと地図の座標の向きの違いに依らない)。ゆっくり変わる単独測位の偏りは、移動量では見分けられないので、[分散](#分散の決め方)で扱う。
- オドメトリの TF が無い、または `odom_max_age_sec` より古いときは、GNSS の移動で測り、移動量は比べない。
- `publish_distance_source: gnss` で、GNSS の移動で間引く従来の動作に戻る (移動量も比べない)。`motion_tolerance_m` を負にすると、移動量だけを比べない。
- 負荷は、測位ごとの TF の参照 1 回だけ。

## `/odom/gps` の仕様

`robot_localization` が、そのまま融合できるように作る。

- `header.frame_id`: `map`
- `header.stamp`: 受信した時刻 (`now()`) から `time_offset_sec` を引いた時刻
- `child_frame_id`: アンテナの位置の補正ができたときは `base_footprint`、できなかったときは `gps_link`
- `pose.pose.position`: 地図の位置 (z は 0)。**アンテナの位置の補正が有効なとき (`lever_arm_compensation`) は、車体の中心の位置**
- `pose.pose.orientation`: 推定したヘディングのクォータニオン (EKF は使わない。AMCL の初期化に使う)
- **共分散** (`pose.covariance`、36 要素):
  - `cov[0]` (x)、`cov[7]` (y): `max(hAcc, 下限)² × 係数`。アンテナの位置を補正できなかったときは、レバーアームの長さの二乗 (レバーアームの長さの二乗) を足す
  - `cov[35]` (yaw): ヘディングの分散 
  - `cov[14]` (z)、`cov[21]` (roll)、`cov[28]` (pitch): 未観測として 99999.0 (EKF に無視させる)

### 分散の決め方

解の種類ごとに、`max(hAcc, 下限)² × 係数` とする。

| 解の種類 | 下限 | 係数 |
| :--- | :--- | :--- |
| RTK Fix | `fix_floor_m` | `fix_scale` |
| RTK Float | `float_floor_m` | `float_scale` |
| 単独測位 | `single_floor_m` | `single_scale` |

- コードの既定の係数は 1 (従来と同じ `hAcc²`)。
- **`params/nav_bridge.yaml` の係数は、SLAM の `gnss.navpvt_hacc_scale` (標準偏差を hAcc の何倍にするか) の二乗に合わせる**。ただし単独測位は、実際の誤差が申告より大きいので、係数を大きくして EKF が引かれる強さを弱めている (`max_covariance_threshold` と合わせて、申告の悪い単独測位は使わない)。
- **RTK の下限 (`fix_floor_m`・`float_floor_m`) は、地図と GNSS のずれの大きさに合わせる**。RTK Fix と、申告の精度の良い RTK Float の hAcc は、地図とのずれよりずっと小さく、そのまま渡すと EKF がほぼ GNSS だけに従い、走行に使う姿勢が地図からずれの分だけ離れる。大きくすると AMCL に寄り、AMCL がずれたときに GNSS で引き戻す力と、ずれの検知は弱くなる。標準偏差 (下限 × √係数) は、自己位置監視の `gate_amcl_gnss` の `b_max_std_m` より小さくする (超えると、その判定が働かない)。
- NavSatFix の入力 (`gnss_input: navsatfix`) では、搬送波位相の解の種類が分からないので、RTK (`STATUS_GBAS_FIX` 以上) だけを Fix、それ以外を単独測位とし、`position_covariance[0]` の平方根を hAcc とする。
- `accept_single: false` にすると、単独測位は使わない。
- 位置の分散の 2 倍が `max_covariance_threshold` を超える測位は、使わない。

### 外からの分散の倍率

`variance_scale_topic` を設定すると、`std_msgs/Float64` の倍率を購読し、上の分散にかける (倍率は 1 以上 `variance_scale_max` 以下に収める。1 未満は 1 として扱う)。
GNSS と他の情報源の残差から、GNSS の自己申告より実際の誤差が大きいと分かったとき (地図と GNSS のずれは場所ごとに違うので、一定の補正はせずに信頼度だけを下げる)、自己位置監視が倍率を出す ([localization_supervisor](../../localization_supervisor/doc/plugins.md#出力部-actuator) の `variance_scale`)。

- 最後に受け取ってから `variance_scale_timeout_sec` を過ぎたら、倍率を 1 に戻す (自己位置監視が止まったときに、GNSS を弱いままにしない)
- 診断 `adoption` の値 `variance_scale` に、今の倍率を出す
- トピックが空なら購読しない。止めるときは、自己位置監視の対処 `variance_scale` も無効にする。自己位置監視は、自分が配信した倍率がかかったものとして GNSS の分散を割り戻すので、ここだけを空にすると GNSS の誤差を小さく見積もる
- `variance_scale_max` は、自己位置監視の `residuals` の `max_scale` 以上にする (小さいと、かかる倍率が配信した倍率より小さくなり、同じ食い違いが起きる)
- 将来の拡張: 地図の歪みによる場所ごとのずれを、前もって分散に足す案が [doc/ideas](../../doc/ideas/gnss_map_distortion.md) にある
- [GNSS を主に使う状態](#gnss-を主に使う状態) の間は、倍率をかけない

### GNSS を主に使う状態

地図と合わない区間・地図のない区間を、AMCL を止めてホイールオドメトリと GNSS で走る間は、ほかに絶対位置の拠り所が無い。通常の採否 (申告の悪い単独測位を使わない) のままだと、単独測位しか得られない日には GNSS をすべて捨て、オドメトリだけで走って破綻する。`~/set_gnss_primary` (`true`) の間は、次のようにする。

- 単独測位を使い (`accept_single` によらない)、係数を `gnss_primary.single_scale`、採否の上限を `gnss_primary.max_covariance_threshold` に置き換える。RTK Fix・Float の下限と係数は変えない。
- [外からの分散の倍率](#外からの分散の倍率) をかけない。区間では EKF 自体が GNSS に従うので、GNSS と EKF の残差は GNSS の誤差を表さず、倍率で GNSS を弱めるとオドメトリだけで走ることになるため。自己位置監視は、倍率がかかったものとして GNSS の分散を割り戻し続けるが、AMCL を止めている間 (休止) の判定は通知だけで、除外も復旧もしないので、走行には影響しない。

区間の入口のウェイポイントで `true`、出口で `false` にする ([waypoint_format.md](../../mg_waypoint_navigation/doc/waypoint_format.md))。出口を通らずに区間を出たとき (途中で走行を止めた、走り直した) の戻し忘れは、自己位置監視の出力部 `gnss_primary_release` が、AMCL の休止が終わったときに `false` を送って防ぐ ([mg_localization_supervisor](../../mg_localization_supervisor/README.md))。

### アンテナの位置の補正

`robot_localization` は、Odometry の姿勢について `child_frame_id` を使わない。アンテナの位置のまま渡すと、アンテナのずれ (レバーアーム) が車体の位置として扱われ、車体の向きによって、レバーアームの長さまでの誤差になる。
そこで、EKF が出す `map→base_footprint` の TF から車体の向き ψ を取り、`車体の中心 = アンテナの位置 − R(ψ)·(lx, ly)` にして出す。
TF が無い、または `yaw_max_age_sec` より古いときは、アンテナの位置のまま、レバーアームの分だけ分散を増やして出す。

- 負荷は、測位ごとの座標変換だけで、ごくわずか。
- `lever_arm_compensation: false` で、従来どおりアンテナの位置を出す。

## パラメータ

`params/nav_bridge.yaml` (ノード名 `slam_gnss_nav_bridge`)。シミュレータ用は `mg_simulation/config/nav_bridge_sim.yaml` ([mg_simulation](../../mg_simulation/README.md))。値はこれらの yaml が正 (yaml に無い項目は、コードの既定を使う)。

| パラメータ | 内容 |
| :--- | :--- |
| `gnss_transform_file` | 読み込む `gnss_transform.yaml` (必須) |
| `gnss_input` | 入力: `navpvt` / `navsatfix` |
| `gnss_topic` | 受信するトピック |
| `map_frame_id` | 地図のフレーム |
| `base_frame_id` | 車体のフレーム (アンテナの位置の補正で、向きを取る TF の子) |
| `gps_frame_id` | アンテナのフレーム |
| `heading_source` | ヘディングの算出元: `computed` (変位ベクトル) / `navpvt` (内蔵の方位) |
| `heading_min_distance` | 変位からヘディングを求める最小の移動量 [m] |
| `heading_smoothing_alpha` | Circular EMA の平滑化係数 |
| `min_publish_distance` | 前に判定した測位から、この距離以上動くまで次の測位を出さない [m] |
| `publish_distance_source` | 動いた量を測るもの: `odom` (車体のオドメトリ) / `gnss` (GNSS の移動。従来の動作) |
| `odom_frame_id` | 動いた量に使う TF の親 (子は `base_frame_id`) |
| `odom_max_age_sec` | 動いた量に使う TF の古さの上限 [s] |
| `motion_tolerance_m` / `motion_tolerance_ratio` | GNSS の移動量とオドメトリの移動量の差の許容 (`m + ratio × 移動量`)。`m` が負なら比べない |
| `motion_resume_consecutive` | 食い違った後、続けて合う測位がこの数揃ったら、出すのを再開する |
| `max_covariance_threshold` | 配信を許す最大の共分散 (2σ²) [m²] |
| `gnss_primary.single_scale` / `gnss_primary.max_covariance_threshold` | GNSS を主に使う間の、単独測位の係数と採否の上限 (既定は通常の値と同じ) |
| `gnss_primary.warn_after_sec` | GNSS を主に使う状態がこの時間を超えて続いたら、診断を `WARN` にする [s] (0 以下なら見ない) |
| `adoption_timeout_sec` | 使える測位がこの時間なければ、診断を `not_adopting_level` にする [s] |
| `not_adopting_level` | 使える測位が無いときの診断のレベル (`warn` / `ok`)。停止中は方位を求められないなど、無いのが正常な環境で `ok` にする |
| `lever_arm_compensation` | アンテナの位置を、車体の中心の位置に直す |
| `lever_arm_x` / `lever_arm_y` | アンテナの車体座標での位置 [m] (URDF の `base_footprint`→`gps_link` と合わせる) |
| `yaw_max_age_sec` | 向きに使う TF の古さの上限 [s] |
| `time_offset_sec` | `/odom/gps` のスタンプを、`now()` からこの秒数だけ過去にする (測位が届くまでの遅れの補正) |
| `fix_floor_m` / `float_floor_m` / `single_floor_m` | 解の種類ごとの hAcc の下限 [m] |
| `fix_scale` / `float_scale` / `single_scale` | 解の種類ごとの、分散にかける係数 |
| `accept_single` | `false` で単独測位を使わない |
| `variance_scale_topic` | 位置の分散にかける倍率 (`std_msgs/Float64`) を購読するトピック。空なら購読しない |
| `variance_scale_timeout_sec` | 倍率を最後に受け取ってから、これを過ぎたら 1 に戻す [s] |
| `variance_scale_max` | 倍率の上限 |
