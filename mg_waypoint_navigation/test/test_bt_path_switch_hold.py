"""BT の XML で、CommitPath の切り替えの保留が定期の再計画にだけ付いていることを確かめる。

ゴールの更新やリカバリーの CommitPath に付けると、新しいゴールへの経路や、塞がりを避ける
引き直しの経路に乗らず、塞がった経路を保ってしまう。
"""
import glob
import os
import xml.etree.ElementTree as ET

import pytest

_BT_DIR = os.path.join(os.path.dirname(__file__), '..', 'behavior_trees')
_BT_FILES = sorted(glob.glob(os.path.join(_BT_DIR, 'mg_navigate_to_pose*.xml')))

# 切り替えの保留を付けてよい、定期の再計画の Sequence の名前
_PERIODIC_REPLAN = 'ReplanPath'


def _commit_paths_with_parent(root):
    """CommitPath と、それを直接含む要素の組。"""
    for parent in root.iter():
        for child in parent:
            if child.tag == 'CommitPath':
                yield child, parent


def _hold_time(commit_path):
    return float(commit_path.attrib.get('switch_hold_time', '0'))


def test_bt_files_found():
    assert _BT_FILES


@pytest.mark.parametrize('path', _BT_FILES, ids=os.path.basename)
def test_switch_hold_only_in_periodic_replanning(path):
    root = ET.parse(path).getroot()
    misplaced = [
        parent.attrib.get('name', parent.tag)
        for commit_path, parent in _commit_paths_with_parent(root)
        if _hold_time(commit_path) > 0.0
        and parent.attrib.get('name') != _PERIODIC_REPLAN
    ]
    assert not misplaced


def test_normal_bt_holds_switching_in_periodic_replanning():
    root = ET.parse(os.path.join(_BT_DIR, 'mg_navigate_to_pose.xml')).getroot()
    holds = [
        _hold_time(commit_path)
        for commit_path, parent in _commit_paths_with_parent(root)
        if parent.attrib.get('name') == _PERIODIC_REPLAN
    ]
    assert holds and all(h > 0.0 for h in holds)
