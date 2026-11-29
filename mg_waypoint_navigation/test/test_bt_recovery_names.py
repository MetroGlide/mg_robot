"""BT の XML のリカバリー部分と経路の塞がりの判定に使う名前が、「いまの活動」の表に載っていることを確かめる。

XML を変えたときに、リカバリーが表示されなくなるのを防ぐためのテスト。
"""
import glob
import os
import xml.etree.ElementTree as ET

import pytest

from mg_waypoint_navigation.waypoint_sequencer.activity import RECOVERY_NODE_NAMES
from mg_waypoint_navigation.waypoint_sequencer.bt_progress import (
    CHILD_FAILURE_TEXTS,
    PATH_BLOCKED_NODES,
    RECOVERY_ROOT_NODE,
)

_BT_DIR = os.path.join(os.path.dirname(__file__), '..', 'behavior_trees')
_BT_FILES = sorted(glob.glob(os.path.join(_BT_DIR, 'mg_navigate_to_pose*.xml')))

# 回避行動そのものを行う BT ノード (タグ名が表の汎用の名前になる)
_ACTION_TAGS = {'Spin', 'BackUp', 'Wait'}


def _recovery_leaf_names(path):
    """RecoveryFallback の中の、名前付きの Sequence と、回避行動のノードの名前。"""
    root = ET.parse(path).getroot()
    fallback = next(
        e for e in root.iter() if e.attrib.get('name') == 'RecoveryFallback')
    names = set()
    for element in fallback.iter():
        if element.tag == 'Sequence' and 'name' in element.attrib:
            names.add(element.attrib['name'])
        elif element.tag in _ACTION_TAGS:
            names.add(element.tag)
    return names


def test_bt_files_found():
    assert _BT_FILES


@pytest.mark.parametrize('path', _BT_FILES, ids=os.path.basename)
def test_recovery_actions_have_text(path):
    unknown = _recovery_leaf_names(path) - RECOVERY_NODE_NAMES
    assert not unknown, f'文言の表 (RECOVERY_TEXTS) にない BT ノード: {sorted(unknown)}'


def _stage_children(path):
    """リカバリーの段階 (名前付きの Sequence) の中の子ノードの名前 (name があればそれ、なければタグ名)。"""
    root = ET.parse(path).getroot()
    fallback = next(
        e for e in root.iter() if e.attrib.get('name') == 'RecoveryFallback')
    names = set()
    for stage in fallback.iter('Sequence'):
        if 'name' not in stage.attrib:
            continue
        for element in stage.iter():
            if element is stage:
                continue
            names.add(element.attrib.get('name', element.tag))
    return names


@pytest.mark.parametrize('path', _BT_FILES, ids=os.path.basename)
def test_recovery_root_name_matches(path):
    root = ET.parse(path).getroot()
    assert any(e.attrib.get('name') == RECOVERY_ROOT_NODE for e in root.iter())


@pytest.mark.parametrize('path', _BT_FILES, ids=os.path.basename)
def test_stage_children_have_failure_text(path):
    # 失敗を返しうる子は、段階の結果の文言の表にあるか、失敗しない (Wait) ものだけ
    unknown = _stage_children(path) - set(CHILD_FAILURE_TEXTS) - {'Wait'}
    assert not unknown, f'段階の結果の表 (CHILD_FAILURE_TEXTS) にない BT ノード: {sorted(unknown)}'


def _replan_path_blocked(name):
    """定期の再計画 (ReplanPath) の中の IsPathBlocked と、それを直接含む要素の組。"""
    root = ET.parse(os.path.join(_BT_DIR, name)).getroot()
    replan = next(e for e in root.iter() if e.attrib.get('name') == 'ReplanPath')
    return [(child, parent) for parent in replan.iter() for child in parent
            if child.tag == 'IsPathBlocked']


@pytest.mark.parametrize('name,gated', [
    ('mg_navigate_to_pose.xml', True),
    ('mg_navigate_to_pose_keep_moving.xml', False),
])
def test_path_blocked_node_in_periodic_replanning(name, gated):
    # 通常の BT は塞がっている間は再計画を止め (Inverter)、keep_moving の BT は止めない (ForceSuccess)
    found = _replan_path_blocked(name)
    assert len(found) == 1
    node, parent = found[0]
    assert node.attrib.get('name') in PATH_BLOCKED_NODES
    assert parent.tag == ('Inverter' if gated else 'ForceSuccess')


def test_keep_moving_does_not_back_up():
    # 横断歩道などで、後ろから来る人や車の側へ下がらない
    root = ET.parse(os.path.join(_BT_DIR, 'mg_navigate_to_pose_keep_moving.xml')).getroot()
    assert not any(e.tag == 'BackUp' for e in root.iter())
