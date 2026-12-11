"""自己位置推定の評価で注入する故障の定義 (YAML) を読み込む共通モジュール。

評価ツール (eval_localization.py) と故障注入ノード (fault_injector.py) の両方が使う。
時刻はすべて再生開始からの経過秒で表す。

例:
  faults:
    - {type: kidnap,    at: 120.0, offset: {x: 3.0, y: 0.0, yaw: 0.5}}
    - {type: manual_pose, at: 150.0, offset: {x: 0.3, y: 0.0, yaw: 0.05}}
    - {type: gnss_bias, start: 200.0, end: 230.0, bias: {x: 2.0, y: 0.0}}
    - {type: gnss_drop, start: 300.0, end: 360.0}
    - {type: scan_halt, start: 400.0, end: 100000.0}   # LiDAR が止まる (スキャンを出さない)
    - {type: odom_scale, start: 400.0, end: 420.0, v: 1.0, w: 1.3}
    - {type: scan_drop, start: 500.0, end: 520.0, sector_deg: [-90.0, 90.0]}
    - {type: amcl_drift, start: 600.0, end: 660.0, rate: {x: 0.05, y: 0.0, yaw: 0.0}}
    - {type: scan_thin, start: 0.0, end: 100.0, keep_every: 4}
    - {type: scan_range, start: 0.0, end: 100.0, max_range: 8.0}
    - {type: gnss_noise, start: 0.0, end: 100.0, sigma: 1.0, tau: 30.0}
    - {type: scan_jitter, start: 0.0, end: 100.0, ratio: 0.3, depth_m: 0.8}

manual_pose は、その時刻の推定姿勢 (EKF) をずらした姿勢を、手動の初期姿勢の専用トピックに送る (人が Web UI で
おおよその姿勢を与える状況)。故障ではなく、手動の経路を確かめるためのもの。
kidnap と manual_pose は、std ({xy [m], yaw [rad]}) で送る姿勢の標準偏差を指定できる (AMCL が粒子を撒く広さ)。
ずれを 0 にして std を広げると、推定姿勢 (EKF) の周りに AMCL を撒き直す手順を再現できる。

set_pose は、地図座標の姿勢 pose を送る (真値のない実機の記録で、出発時にオペレータが与えた姿勢を与える)。
via で送り先を選ぶ: initialpose (既定。AMCL の /initialpose と EKF の /set_pose)、manual (手動の初期姿勢の
専用トピック)、manual_as_given (照合しない手動の初期姿勢の専用トピック)。std は kidnap と同じ。
    - {type: set_pose, at: 2.0, pose: {x: -37.5, y: -2.2, yaw: 3.1}, via: initialpose, std: {xy: 0.3, yaw: 0.1}}
scan_jitter は、毎回のスキャンで ratio の割合のビームを選び、半分は欠測に、残りは距離を 0〜depth_m 伸ばす
(植栽の葉が揺れて、手前と奥の当たりが入れ替わる状況)。
scan_keep は、角度が sectors_deg ([low, high] の並び、度、センサ座標系) のどれかに入るビームだけを残す
(長い通路で、前後が遠すぎて横の壁しか見えない状況)。
    - {type: scan_keep, start: 0.0, end: 100.0, sectors_deg: [[45.0, 135.0], [-135.0, -45.0]]}

scan_occlude は、ロボットの周りに幅 width_m [m] の遮蔽物 (人) を count 個置き、その方向のビームを遮蔽物までの
距離にする (人混みで、スキャンの多くが地図にない近い点になる状況)。方向は sectors_deg (省略で全周) から、距離は
range_m ([近, 遠] [m]) から選び、hold_sec [s] (省略で 2) ごとに選び直す。注入したスキャンは測位にも障害物の検出にも
入るので、経路をふさがないよう方向を横に限って使う。
    - {type: scan_occlude, start: 0.0, end: 100.0, count: 6, width_m: 0.5, range_m: [1.0, 1.8],
       sectors_deg: [[30.0, 150.0], [-150.0, -30.0]], hold_sec: 2.0}

gnss_noise は、東・北に標準偏差 sigma [m] の雑音を足す。tau [s] (省略で 0) を与えると、偏りが tau 程度続く
1 次のガウス・マルコフ過程にする (単独測位の誤差の形)。0 なら毎回独立。
    - {type: odom_scale, start: 0.0, end: 100000.0, v: 1.0, w: 1.15, min_abs_w: 0.15}

区間で作用する故障は、min_abs_w [rad/s] を指定すると、ロボットの旋回の速さがそれ以上の間だけ作用する
(時刻を決めずに角へ注入できる。再生と Gazebo で同じ定義を使える)。

amcl_drift は AMCL を少しずつずらす (rate は 1 秒あたりの地図座標でのずれ)。再生評価では interval 秒
(既定 1.0) ごとに、AMCL の推定を rate * interval だけずらした姿勢を /initialpose に送る。
オフライン評価 (eval_localization_offline.py) では、AMCL の標本を直接ずらす。

gnss_accuracy は、GNSS が申告する水平の精度を std_m [m] に書き換える (NavSatFix の position_covariance と
NavPVT の h_acc)。位置は変えないので、gnss_bias や gnss_noise と組み合わせて「良い精度を申告したまま誤る」
「誤差と申告がともに悪くなる」を作る。
    - {type: gnss_accuracy, start: 0.0, end: 100.0, std_m: 0.5}

gnss_bias_field は、場所で変わる GNSS のずれ (地図の歪みや、地図と GNSS の手合わせの誤差) を作る。points の
地図座標 [x, y] に置いたずれ [bx, by] (東, 北) [m] を、距離 length_m [m] (省略で 10) のガウスの重みで
なめらかに補間する。場所は、ずらす前の GNSS の位置を anchor (地図の原点の緯度経度) からの東・北の距離に直して決める
(地図の座標が東・北に揃っているとみなす)。
    - {type: gnss_bias_field, start: 0.0, end: 100000.0, anchor: {latitude: 35.0, longitude: 139.0},
       length_m: 8.0, points: [[0.0, 0.0, 1.5, -1.0], [10.0, -20.0, -2.5, 0.5]]}

同じ種類の故障が同時に作用するときは、定義の順で最初のものだけを使う (gnss_bias と gnss_bias_field は別の種類
なので足し合わせる)。trigger の故障で常時の故障を一時的に置き換えるときは、trigger の故障を先に書く。

amcl_off は故障ではなく走行の手順の再現で、区間の間、ウェイポイントの amcl_off と同じ要求元で AMCL のゲートを閉じる
(事前地図のない区間を AMCL を止めて通るときの、自己位置監視の休止と、戻すときの照合を確かめる)。
scan_halt と組み合わせると、地図と合わない区間を、スキャンが届かないことで代わりに作れる。
    - {type: amcl_off, start: 60.0, end: 360.0}
gnss_primary も走行の手順の再現で、区間の間、GNSS ブリッジを「GNSS を主に使う」状態にする (単独測位も使う。
ウェイポイントの入口の set_gnss_primary と同じ)。区間が終われば戻す。
amcl_reseed は、その時刻に自己位置監視へ撒き直しを求める (ウェイポイントの amcl_reseed の最初の手順)。std
({xy [m], yaw [rad]}) で広さを与える。amcl_off の区間の終わりより前 (予約の有効時間の中) に置くと、AMCL を
戻すときに照合の代わりに撒き直す。
    - {type: amcl_off, start: 5.0, end: 120.0}
    - {type: gnss_primary, start: 5.0, end: 120.0}
    - {type: amcl_reseed, at: 119.0, std: {xy: 2.5, yaw: 0.3}}

区間の故障は、start と end の代わりに trigger: <名前> を与えると、時刻ではなく外からの指示で入れ切りする
(Gazebo のシナリオで、ロボットが指定の場所に来たときに入れる)。trigger は allow_triggers を指定して
読み込んだときだけ使える。再生評価は時刻でしか入れられないので、trigger があれば読み込みで失敗させる。
    - {type: gnss_bias, trigger: building_east, bias: {x: 3.0, y: 0.0}}
"""

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

import yaml

# 種類ごとの必須パラメータ。kidnap は瞬間的、それ以外は区間 [start, end] で作用する
REQUIRED_PARAMS: Dict[str, List[str]] = {
    "kidnap": ["offset"],
    "manual_pose": ["offset"],
    "gnss_bias": ["bias"],
    "gnss_drop": [],
    "odom_scale": ["v", "w"],
    "scan_drop": ["sector_deg"],
    "scan_halt": [],
    "amcl_drift": ["rate"],
    "scan_thin": ["keep_every"],
    "scan_range": ["max_range"],
    "gnss_noise": ["sigma"],
    "scan_jitter": ["ratio", "depth_m"],
    "scan_keep": ["sectors_deg"],
    "scan_occlude": ["count", "width_m", "range_m"],
    "gnss_accuracy": ["std_m"],
    "gnss_bias_field": ["anchor", "points"],
    "amcl_off": [],
    "set_pose": ["pose"],
    "gnss_primary": [],
    "amcl_reseed": ["std"],
}
INSTANT_TYPES = {"kidnap", "manual_pose", "set_pose", "amcl_reseed"}


@dataclass
class Fault:
    type: str
    start: float
    end: float
    params: Dict[str, Any] = field(default_factory=dict)
    # 外からの指示で入れ切りする故障の名前 (時刻で入れる故障は None)
    trigger: Optional[str] = None

    @property
    def is_instant(self) -> bool:
        return self.type in INSTANT_TYPES


def parse_faults(data: Dict[str, Any], allow_triggers: bool = False) -> List[Fault]:
    """辞書 ({"faults": [...]}) から Fault のリスト (開始時刻順) を作る。"""
    faults: List[Fault] = []
    for i, raw in enumerate(data.get("faults", [])):
        ftype = raw.get("type")
        if ftype not in REQUIRED_PARAMS:
            raise ValueError(f"faults[{i}]: 未知の type です: {ftype}")
        params = {k: v for k, v in raw.items() if k not in ("type", "at", "start", "end", "trigger")}
        for key in REQUIRED_PARAMS[ftype]:
            if key not in params:
                raise ValueError(f"faults[{i}] ({ftype}): 必須パラメータ '{key}' がありません")
        if "trigger" in raw:
            if not allow_triggers:
                raise ValueError(f"faults[{i}] ({ftype}): trigger はこの用途では使えません (時刻で指定してください)")
            if ftype in INSTANT_TYPES or "start" in raw or "end" in raw:
                raise ValueError(f"faults[{i}] ({ftype}): trigger は区間の故障に、start・end の代わりに与えます")
            faults.append(Fault(type=ftype, start=0.0, end=math.inf, params=params, trigger=str(raw["trigger"])))
            continue
        if ftype in INSTANT_TYPES:
            if "at" not in raw:
                raise ValueError(f"faults[{i}] ({ftype}): 'at' が必要です")
            start = end = float(raw["at"])
        else:
            if "start" not in raw or "end" not in raw:
                raise ValueError(f"faults[{i}] ({ftype}): 'start' と 'end' が必要です")
            start, end = float(raw["start"]), float(raw["end"])
            if end <= start:
                raise ValueError(f"faults[{i}] ({ftype}): end は start より後にしてください")
        faults.append(Fault(type=ftype, start=start, end=end, params=params))
    faults.sort(key=lambda f: f.start)
    return faults


def load_faults(path: str, allow_triggers: bool = False) -> List[Fault]:
    with open(path, "r", encoding="utf-8") as f:
        return parse_faults(yaml.safe_load(f) or {}, allow_triggers)
