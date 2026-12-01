# RealSense D435i (深度カメラ) の設定・校正・誤対応

深度カメラは、障害物検出 ([obstacle_detection_3d.md](./obstacle_detection_3d.md)) の入力になる点群 (`/camera/camera/depth/color/points`) を出す。
起動は `launch/bringup_sensors.launch.py` が、ドライバ (`realsense2_camera`) の `rs_launch.py` を呼ぶ。設定の値は、launch と `params/rs_d435i_depth.yaml` が正。

## 設定箇所

| 箇所 | 書くもの | 反映 |
| :--- | :--- | :--- |
| `bringup_sensors.launch.py` の引数 (`rs_color_profile`、`rs_config_file`、`rs_json_file`、`rs_enable_infra`) | カラーの解像度、深度モジュールの設定ファイル、詳細設定の JSON、左右の赤外画像を出すか | 起動し直し |
| `params/rs_d435i_depth.yaml` (`rs_config_file` の既定) | 深度・赤外の解像度、プリセット、投光 | 起動し直し |
| 詳細設定の JSON (`rs_json_file`) | ステレオの対応づけのしきい値など (advanced mode) | 起動し直し |
| 実行中の `ros2 param set /camera/camera <名前> <値>` | プリセット・投光・露出など、多くの項目 | すぐ (実機で比べるとき) |

- `rs_launch.py` は決まった引数しか渡さないので、プリセット・投光などは yaml (`config_file`) で渡す。yaml は `ros__parameters` を書かない平らな形で、launch の引数より後に読まれて上書きする。`rs_launch.py` の一覧にない名前は「not supported」の警告が出るが、ノードには渡る。
- yaml に書かない項目は、カメラのその時の値のまま。
- 詳細設定の JSON は、realsense-viewer で調整して保存したものを使う。JSON を読むと、プリセットは Custom になる。

## 選べる項目と効き方

| 項目 | 名前 | 効き方 |
| :--- | :--- | :--- |
| プリセット | `depth_module.visual_preset` (0 Custom、1 Default、2 Hand、3 High Accuracy、4 High Density、5 Medium Density) | High Accuracy は紛らわしい対応を捨てて、誤対応 (下の節) が減る代わりに、欠ける画素が増える。High Density はその逆 |
| 赤外の投光 | `depth_module.emitter_enabled`、`depth_module.laser_power` | 模様のない面にも模様を投げて対応づけを助ける。日なたでは日光に負けて効きが落ちる。強めると近距離で効く |
| 詳細設定 (JSON) | `param-secondpeakdelta` (1 番目と 2 番目の候補の差のしきい値)、`param-texturecountthresh`・`param-texturedifferencethresh` (模様の少ない所を捨てる)、`param-leftrightthreshold` (左右から見た対応の一致)、`param-medianthreshold`、`param-neighborthresh` など | 値を上げるほど、紛らわしい対応を捨てて欠けが増える。プリセットより細かく調整できる |
| 露出 | `depth_module.enable_auto_exposure`、`depth_module.exposure`、`depth_module.gain`、`depth_module.hdr_enabled` と `hdr_merge.enable` | 日なたと日陰が混ざる所での白飛び・黒つぶれ |
| 後処理のフィルタ | `spatial_filter`・`temporal_filter`・`decimation_filter`・`hole_filling_filter`・`disparity_filter` の `.enable` | 平滑化と穴埋め。毎フレーム同じ値で出る誤対応は消えない (時間方向のフィルタはむしろ残す) |
| 解像度 | `depth_module.depth_profile`、`depth_module.infra_profile` | 赤外の解像度は深度と揃える (揃えないと、赤外を出したときに別の既定になる) |

## ステレオの誤対応

深度は、左右の赤外カメラの画像の対応から求める。対応を取り違えると (誤対応)、遠くの路面の画素が手前の距離として出る。点は視線に沿って浮き上がり、路面から浮いた障害物として検出される。

- 出やすい所: 点字ブロック・れんが・インターロッキングなど、平らで繰り返しの模様がある路面。日なた (投光の模様が日光に負けて、路面の模様に頼る)。この機体の記録では、深度画像の右寄りに多い
- 止まっている間は同じ所に出続ける (時間方向のフィルタでは消えない)。動くと見え方が変わって消えやすい
- 誤対応の点は縦に積み上がり、鉛直な面と同じ形になる。張り出した物 (車のバンパーなど)・差し出した手・脚も「浮いた塊」になるので、検出側で浮いた塊を消すと実在物を見逃す。検出側では消さず、カメラの設定と校正で減らす

## 実機で設定を比べる

1. 誤対応が出る場所に止める。
2. 左右の赤外画像を出す (`rs_enable_infra:=true` で起動する)。
3. 設定を `ros2 param set /camera/camera ...` で切り替えながら、`tools/scripts/record.sh -m d` (ステレオ評価) で数分ずつ記録する。比べる組の例: 今の設定 / High Accuracy / 投光を強める / その両方 / 詳細設定の JSON。
4. 同じ場所で、低い障害物 (検出の対象の高さ) と人の脚が、検出の範囲の距離で見えなくならないことを確かめる。
5. 記録を `make bag-eval-depth-ghost BAG=<bag>` で比べる ([camera_tools.md](../../tools/doc/camera_tools.md))。採用する値を `params/rs_d435i_depth.yaml` (と JSON) に書く。

## 校正

### 左右の赤外カメラの校正 (On-Chip Calibration・Tare)

左右の赤外カメラの位置関係 (校正) がずれると、誤対応が増え、地面が傾いて見える。realsense-viewer の On-Chip Calibration で健全度を見て、悪ければ校正する。距離の偏りは Tare Calibration で確かめる。校正はカメラに書き込むので、行う前に今の校正値を保存しておく。

### 取り付け角度 (URDF)

URDF のカメラの取り付け (`mg_description/urdf/mg_description.urdf.xacro` の `realsense_d435i` の `xyz`・`rpy`) が実物と違うと、点群の地面が `base_footprint` の高さ 0 に乗らず、遠くや片側の地面が検出の範囲 (ROI) の下限に近づく。

`make calib-camera` (現地) で、深度で見た地面から、取り付けの roll・pitch・高さを推定する。yaw と前後・左右の位置は、地面からは決まらない。

1. 前方 2〜3 m に物のない平らな床に止め、ナビゲーション (カメラのドライバ) を動かしておく。
2. `make calib-camera` を実行する。床の傾きの影響を見るため、向きを変えて (例: 0°・90°・180°) 何回か測る。向きによって推定が変わるなら、床が傾いている。
3. 出力の推定値と警告を見て、反映するかを判断する。反映するなら xacro を書き換え、`make test pkg=mg_navigation` を実行する (コストマップの STVL の錐台と検出の範囲の関係を、URDF のカメラの角度で検査している)。ナビゲーションを起動し直してから、もう一度測って差が 0 に近いことを確かめる。

z の推定には、`base_link` の高さの誤差や深度の距離の偏りも入る。距離の偏りは、先に Tare Calibration で確かめる。

左右のカメラの校正がずれていると、地面の傾きの一部は校正のずれから来る。校正を先に確かめる。使い方と出力の詳細は [camera_tools.md](../../tools/doc/camera_tools.md)。
