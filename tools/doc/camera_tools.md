# 深度カメラの評価・取り付けの推定

深度カメラ (RealSense D435i) の設定と取り付けを確かめるツール。設定・校正・誤対応の考え方は [mg_drivers の realsense.md](../../mg_drivers/doc/realsense.md)。

## `calib_camera_ground.py` (取り付け角度の推定)

深度で見た地面に平面を当てはめ、地面が `base_footprint` の z = 0 で水平になるように、URDF の関節 (既定: `top_frame_link` → `camera_link_base`) の roll・pitch・z を解く。yaw と x・y は地面からは決まらないので、今の値のまま。URDF は書き換えない。

```bash
# 現地 (実機)。平らな床に止め、カメラのドライバ (navigation など) が動いている状態で
make calib-camera                 # 決めた秒数 (DURATION) 集めて 1 回出す
make calib-camera WATCH=2         # 2 秒ごとに出し続ける (取り付けを直しながら見る。Ctrl+C で終了)
make calib-camera OPTS="--x-range 0.6 1.8 --y-max 0.5"   # 地面を取る範囲を狭める

# bag から (停止区間の深度を使う)
make bag-calib-camera BAG=<bag> OPTS="--start 100 --end 400"
```

- 現地では、ナビゲーションと同じイメージの使い捨てコンテナ (ホストのネットワーク) で動く。開始時に、深度画像と `camera_info`・TF・`/odom` が来ているかを確かめ、足りなければ理由を出して終わる。`/odom` がないときは、止まっていることを確かめて `--ignore-odom` を付ける。
- 止まっている間のフレームだけを使う。地面は、今の取り付けで `base_footprint` に移した点のうち、前方 (`--x-range`)・左右 (`--y-max`)・高さ (`--z-tol`) の範囲に入る点から、外れ値に強い当てはめ (RANSAC) で求める。
- bag から推定するときは、停止区間ごとの地面の傾きの表も出す。場所 (床の傾き) によるばらつきを見る。

出力:

| 項目 | 内容 |
| :--- | :--- |
| 今の取り付けで見た地面 | roll (正 = 左が高い)、pitch (正 = 前が高い)、原点の真下の地面の高さ |
| 今の値・推定・差 | 関節の roll・pitch [度] と z [m] |
| xacro に書く値の例 | `realsense_d435i` の `xyz`・`rpy` |
| 使ったフレーム・ばらつき・平面に乗る点の割合 | 推定を信頼してよいかの目安。外れると警告を出す (フレームが少ない、地面の向きがばらつく、平面に乗る点が少ない) |
| 参考: IMU の重力との差 | カメラ内蔵 IMU の重力の向きと、推定した取り付けの差。床が水平なら 0 に近い。IMU は未校正なので目安 |

計算は `tools/common/camera_ground.py` (ROS に依存しない)。

## `eval_depth_ghost.py` (誤対応らしい検出の集計)

障害物検出 (`/obstacle_detection_3d_node/points_obstacle`) と深度画像から、誤対応らしい検出の傾向を数える。カメラの設定を変えた記録どうしや、校正の前後を比べるのに使う。

```bash
make bag-eval-depth-ghost BAG=<bag> TO_TOOLS=1
make bag-eval-depth-ghost BAG=<bag> OPTS="--start 4600 --end 4750 --crops 24"
```

| 数えるもの | 内容 |
| :--- | :--- |
| 一過性の検出 | 検出が出てから 2 メッセージ以内で消えたもの。左右 (`base_footprint` の y の符号) ごとの 1 時間あたりの回数 |
| 浮いた塊 | 障害物の点の塊を深度画像に投影し、塊のすぐ下が奥 (床) か無効のもの。誤対応はこれになる。張り出した物・手なども入るので、誤対応かどうかは切り抜きを見て判断する |
| 区分 | 全体・停止中・移動中・左右、深度画像の列ごと |

出力は集計の markdown (`depth_ghost.md`) と、浮いた塊の切り抜き (`depth_ghost_crops.png`。カラー、深度と塊の輪郭、`-m d` で記録した bag なら左の赤外画像)。計算は `tools/common/depth_ghost.py`。
