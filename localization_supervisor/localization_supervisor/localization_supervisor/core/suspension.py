"""推定器を外から止めている間 (ROS に依存しない)。

走行の手順 (例: ウェイポイントのアクション) が、推定器の出力を融合に入れるゲートを意図して閉じている間は、
推定器がずれても異常ではない。この間、AMCL 検証ゲートは照合も補正もせず、推定器やスキャンに関わる判定を外し、
自動復旧もしない。止めるのをやめたら、地図照合で確かめてから推定器を戻す。

止めているかは、ゲートの調停ノードの状態 (閉じている要求元の一覧) から決める。どの要求元を「外から止めている」と
みなすかは、設定 requesters で決める (自己位置監視自身の要求元は入れない)。
"""
from dataclasses import dataclass, field
from typing import Iterable, List


@dataclass
class SuspensionConfig:
    # ゲートの調停ノードの状態のトピック (localization_supervisor_msgs/GateState)
    topic: str = ''
    # このどれかがゲートを閉じている間を、推定器を外から止めている間とする
    requesters: List[str] = field(default_factory=list)
    # 止めている間に外す (判定しない) 判定のインスタンス
    disabled_detectors: List[str] = field(default_factory=list)


def suspended_by(holders: Iterable[str], config: SuspensionConfig) -> List[str]:
    """ゲートを閉じている要求元のうち、推定器を外から止めているとみなす要求元。"""
    return [name for name in holders if name in config.requesters]
