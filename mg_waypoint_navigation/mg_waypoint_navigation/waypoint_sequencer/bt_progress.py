"""BT のログ (nav2_msgs/BehaviorTreeLog の状態変化) から、リカバリーの進み具合と、経路の塞がりを読む。

ROS に依存しない。名前の表は mg_waypoint_navigation/behavior_trees の XML と合わせる
(test_bt_recovery_names.py が照合する)。

BT のログは状態が変わったノードだけを、変わった順に並べて届く。子の結果は親の結果より先に届く。
親の RUNNING が子より先に届くかはノードの種類による (ReactiveFallback は tick を終えてから RUNNING になる
ことがあり、同じ tick ですぐ失敗した Sequence は RUNNING を経ずに結果だけが届くことがある)。
そのため、回は段階の事象が届いた時点でも始め、段階は結果だけが届いても 1 段と数える。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, FrozenSet, Hashable, List, Optional, Tuple

# リカバリーの全体 (ReactiveFallback)。RUNNING になるたびに 1 回と数える
RECOVERY_ROOT_NODE = 'RecoveryFallback'
# 定期の再計画の前で、経路が塞がっているかを見る IsPathBlocked の名前。
# 通常の BT は塞がっている間は再計画を止め (Hold...)、keep_moving の BT は止めずに観測だけする (Observe...)
PATH_BLOCKED_NODES = frozenset({'HoldReplanWhileBlocked', 'ObservePathBlocked'})

_RUNNING = 'RUNNING'
_SUCCESS = 'SUCCESS'
_FAILURE = 'FAILURE'
_IDLE = 'IDLE'

# 段階の中で FAILURE を返した子ノードの名前と、段階の結果の文言。表にない名前は数えない
CHILD_FAILURE_TEXTS: Dict[str, str] = {
    'ComputePathToPose': '計画失敗',
    'CommitPath': '経路を採用せず',
    'Inverter': '引き直した経路も塞がっている',
    'IsPathBlocked': '対象外 (近くに障害物なし)',
    'FindFreeStart': '対象外 (進入禁止の領域の外)',
    'VerifyLocalization': '自己位置を確かめられず',
    'BackUp': '後退を中止',
    'Spin': '回転を中止',
    'ClearLocalCostmap': '記録の消去に失敗',
    'ClearGlobalCostmap': '記録の消去に失敗',
}
STAGE_SUCCESS_TEXT = '通れる経路を得た'
STAGE_FAILURE_TEXT = '失敗'
# 経路が空いた・ゴールが変わったなどで、段階の途中で止められた
STAGE_HALTED_TEXT = '中断'


@dataclass(frozen=True)
class StageResult:
    stage: str
    result: str


@dataclass(frozen=True)
class RecoveryProgress:
    """リカバリーの進み具合。round は同じゴールでの回数 (1 始まり)、step はこの回で始めた段階の数。"""
    round: int
    step: int
    stage: str
    # この回で終わった段階と結果 (古い順)
    finished: Tuple[StageResult, ...]


class BtProgressTracker:
    """BT のログの状態変化を順に受け取り、リカバリーの回数・段階・結果と、経路の塞がりを保つ。

    段階は stage_names にあるノードのうち、ほかの段階が動いていないときに RUNNING になったもの
    (段階の中の Spin・Wait などは段階として数えない)。
    """

    def __init__(self, stage_names: FrozenSet[str]) -> None:
        self._stage_names = stage_names
        self._goal_key: Optional[Hashable] = None
        self._round = 0
        self._in_round = False
        self._step = 0
        self._stage: Optional[str] = None
        self._failed_child: Optional[str] = None
        self._finished: List[StageResult] = []
        self._path_blocked = False

    def on_event(self, node_name: str, status: str) -> None:
        if node_name in PATH_BLOCKED_NODES:
            if status in (_SUCCESS, _FAILURE):
                self._path_blocked = status == _SUCCESS
            return
        if node_name == RECOVERY_ROOT_NODE:
            self._on_root(status)
            return
        if status == _FAILURE and node_name in CHILD_FAILURE_TEXTS:
            # 段階の RUNNING より先に届いた子の結果も使えるよう、段階の外でも直近を保つ
            self._failed_child = node_name
            return
        if self._stage is not None:
            if node_name == self._stage and status != _RUNNING:
                self._finish_stage(status)
            return
        if node_name not in self._stage_names or status == _IDLE:
            return
        self._open_round()
        self._stage = node_name
        self._step += 1
        if status != _RUNNING:
            # RUNNING を経ずに結果だけが届いた段階 (同じ tick ですぐ終わった)
            self._finish_stage(status)
        else:
            self._failed_child = None

    def _open_round(self) -> None:
        if self._in_round:
            return
        self._in_round = True
        self._round += 1
        self._step = 0
        self._stage = None
        self._finished = []
        # リカバリーに入ったら、走行中の塞がりの判定は古い
        self._path_blocked = False

    def _on_root(self, status: str) -> None:
        if status == _RUNNING:
            self._open_round()
            return
        if self._stage is not None:
            self._finish_stage(_IDLE)
        self._in_round = False
        self._failed_child = None

    def _finish_stage(self, status: str) -> None:
        if status == _SUCCESS:
            result = STAGE_SUCCESS_TEXT
        elif status == _FAILURE:
            result = CHILD_FAILURE_TEXTS.get(self._failed_child, STAGE_FAILURE_TEXT)
        else:
            result = STAGE_HALTED_TEXT
        self._finished.append(StageResult(self._stage, result))
        self._stage = None
        self._failed_child = None

    def set_goal(self, goal_key: Hashable) -> None:
        """走行の対象 (地点の番号など) を伝える。変わったら回数を数え直す。"""
        if goal_key == self._goal_key:
            return
        self._goal_key = goal_key
        self._round = 1 if self._in_round else 0

    def clear(self) -> None:
        """走行中でなくなったときに、回数・段階・塞がりを消す。"""
        self._round = 0
        self._in_round = False
        self._step = 0
        self._stage = None
        self._failed_child = None
        self._finished = []
        self._path_blocked = False

    @property
    def progress(self) -> Optional[RecoveryProgress]:
        """リカバリーの回の途中なら、その進み具合。回の外では None。"""
        if not self._in_round:
            return None
        return RecoveryProgress(
            self._round, self._step, self._stage or '', tuple(self._finished))

    @property
    def path_blocked(self) -> bool:
        return self._path_blocked
