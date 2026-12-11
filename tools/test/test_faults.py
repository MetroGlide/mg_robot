import glob
import math
import os

import pytest

from tools.common.faults import load_faults, parse_faults

FAULT_DEFINITION_DIR = os.path.join(
    os.path.dirname(__file__), "..", "datasets", "localization", "faults")


def test_bundled_fault_definitions_are_valid():
    paths = sorted(glob.glob(os.path.join(FAULT_DEFINITION_DIR, "*.yaml")))
    assert paths
    for path in paths:
        assert load_faults(path), path


def test_parse_sorts_and_normalizes():
    faults = parse_faults({"faults": [
        {"type": "gnss_drop", "start": 300, "end": 360},
        {"type": "kidnap", "at": 120, "offset": {"x": 3.0, "y": 0.0, "yaw": 0.5}},
    ]})
    assert [f.type for f in faults] == ["kidnap", "gnss_drop"]
    assert faults[0].is_instant and faults[0].start == faults[0].end == 120.0
    assert faults[0].params["offset"]["x"] == 3.0
    assert not faults[1].is_instant


def test_parse_empty():
    assert parse_faults({}) == []


def test_set_pose_is_instant_and_keeps_pose_and_std():
    faults = parse_faults({"faults": [
        {"type": "set_pose", "at": 2.0, "pose": {"x": -37.5, "y": -2.2, "yaw": 3.1},
         "via": "manual_as_given", "std": {"xy": 0.3, "yaw": 0.1}},
    ]})
    assert faults[0].is_instant and faults[0].start == 2.0
    assert faults[0].params["pose"]["x"] == -37.5
    assert faults[0].params["via"] == "manual_as_given"
    assert faults[0].params["std"]["xy"] == 0.3


def test_gnss_primary_is_an_interval_and_amcl_reseed_is_instant():
    faults = parse_faults({"faults": [
        {"type": "gnss_primary", "start": 5.0, "end": 120.0},
        {"type": "amcl_reseed", "at": 119.0, "std": {"xy": 2.5, "yaw": 0.3}},
    ]})
    assert not faults[0].is_instant and (faults[0].start, faults[0].end) == (5.0, 120.0)
    assert faults[1].is_instant and faults[1].params["std"]["xy"] == 2.5


def test_amcl_reseed_needs_std():
    with pytest.raises(ValueError):
        parse_faults({"faults": [{"type": "amcl_reseed", "at": 1.0}]})


def test_set_pose_needs_pose():
    with pytest.raises(ValueError):
        parse_faults({"faults": [{"type": "set_pose", "at": 2.0}]})


@pytest.mark.parametrize("raw", [
    {"type": "unknown", "start": 0, "end": 1},
    {"type": "kidnap", "at": 1},
    {"type": "kidnap", "offset": {}},
    {"type": "gnss_drop", "start": 5},
    {"type": "gnss_drop", "start": 5, "end": 5},
    {"type": "odom_scale", "start": 1, "end": 2, "v": 1.0},
])
def test_parse_rejects_invalid(raw):
    with pytest.raises(ValueError):
        parse_faults({"faults": [raw]})


def test_trigger_needs_allow_and_replaces_window():
    raw = {"type": "gnss_bias", "trigger": "building", "bias": {"x": 3.0}}
    # 再生評価 (既定) では時刻でしか入れられないので、読み込みで失敗させる
    with pytest.raises(ValueError):
        parse_faults({"faults": [raw]})
    fault = parse_faults({"faults": [raw]}, allow_triggers=True)[0]
    assert fault.trigger == "building" and "trigger" not in fault.params
    assert fault.start == 0.0 and math.isinf(fault.end)


@pytest.mark.parametrize("raw", [
    {"type": "gnss_bias", "trigger": "a", "start": 0, "end": 1, "bias": {"x": 1.0}},
    {"type": "kidnap", "trigger": "a", "offset": {"x": 1.0}},
])
def test_trigger_rejects_mixed(raw):
    with pytest.raises(ValueError):
        parse_faults({"faults": [raw]}, allow_triggers=True)
