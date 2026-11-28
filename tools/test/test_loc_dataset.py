import pytest
import yaml

from tools.scripts import loc_dataset


def _write(tmp_path, data):
    path = tmp_path / "d.yaml"
    path.write_text(yaml.safe_dump(data))
    return str(path)


def test_dataset_with_truth_gives_the_truth_dirs(tmp_path):
    path = _write(tmp_path, {
        "name": "a", "map": {"localization_yaml": "m.yaml", "gnss_transform": "g.yaml", "slam_dir": "map_slam"},
        "eval": {"bag": "b", "slam_dir": "eval_slam", "start_offset": 10.0, "duration": 20.0}})
    variables = loc_dataset.load_dataset(path)
    assert variables["GT_DIR"] == "eval_slam" and variables["MAP_GT_DIR"] == "map_slam"
    assert variables["START_OFFSET"] == "10.0" and variables["DURATION"] == "20.0"


def test_dataset_without_truth_leaves_the_truth_dirs_empty(tmp_path):
    """実機の走行の記録など、SLAM の出力がない記録も再生できる (GNSS による初期化で、真値なしの指標だけ)。"""
    path = _write(tmp_path, {"name": "a", "map": {"localization_yaml": "m.yaml", "gnss_transform": "g.yaml"},
                             "eval": {"bag": "b"}})
    variables = loc_dataset.load_dataset(path)
    assert variables["GT_DIR"] == "" and variables["MAP_GT_DIR"] == ""


def test_dataset_with_only_the_map_truth_is_rejected(tmp_path):
    path = _write(tmp_path, {"name": "a", "map": {"localization_yaml": "m.yaml", "gnss_transform": "g.yaml",
                                                  "slam_dir": "map_slam"}, "eval": {"bag": "b"}})
    with pytest.raises(SystemExit):
        loc_dataset.load_dataset(path)


def test_dataset_without_the_bag_is_rejected(tmp_path):
    path = _write(tmp_path, {"name": "a", "map": {"localization_yaml": "m.yaml", "gnss_transform": "g.yaml"},
                             "eval": {}})
    with pytest.raises(SystemExit):
        loc_dataset.load_dataset(path)
