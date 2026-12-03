import numpy as np
import yaml
from PIL import Image

from tools.common import waypoint_clearance as wc


def _write_map(directory, name, pixels, origin=(0.0, 0.0)):
    Image.fromarray(pixels).save(directory / f'{name}.pgm')
    meta = {'image': f'{name}.pgm', 'resolution': 1.0, 'origin': [origin[0], origin[1], 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}
    (directory / f'{name}.yaml').write_text(yaml.safe_dump(meta), encoding='utf-8')
    return str(directory / f'{name}.yaml')


def test_occupied_mask_follows_trinary_threshold():
    pixels = np.array([[0, 254, 205]], dtype=np.uint8)
    assert wc.occupied_mask(pixels, 0.65, negate=False).tolist() == [[True, False, False]]


def test_distance_is_measured_in_map_coordinates(tmp_path):
    # 10x10 セル、解像度 1 m。左端の列 (x=0..1) が占有。行 0 が上 (y 最大)
    pixels = np.full((10, 10), 254, dtype=np.uint8)
    pixels[:, 0] = 0
    distance = wc.load_occupancy_distance(_write_map(tmp_path, 'plan', pixels))
    assert distance.at(5.5, 2.5) == 5.0
    assert distance.at(0.5, 9.5) == 0.0
    assert distance.at(-1.0, 0.0) is None


def test_load_map_switches_the_planning_map_after_the_waypoint(tmp_path):
    free = np.full((10, 10), 254, dtype=np.uint8)
    blocked = free.copy()
    blocked[:, 0:5] = 0
    first = _write_map(tmp_path, 'first', free)
    _write_map(tmp_path, 'second', blocked)
    waypoints = {'version': '2.0', 'waypoints': [
        {'index': 0, 'pose': {'position': {'x': 2.5, 'y': 2.5}},
         'on_reached_actions': [{'type': 'load_map', 'planning': '/root/ros2_data/map/second'}]},
        {'index': 1, 'pose': {'position': {'x': 2.5, 'y': 2.5}}},
    ]}
    path = tmp_path / 'waypoint.yaml'
    path.write_text(yaml.safe_dump(waypoints), encoding='utf-8')

    results = wc.waypoint_clearances(wc.load_waypoints(str(path)), first, str(tmp_path))
    assert results[0].planning_map == first and results[0].distance_m > 2.0
    assert results[1].planning_map.endswith('second.yaml') and results[1].distance_m == 0.0


def test_waypoint_outside_the_current_map_uses_a_fallback_map(tmp_path):
    pixels = np.full((10, 10), 254, dtype=np.uint8)
    first = _write_map(tmp_path, 'first', pixels)
    other = _write_map(tmp_path, 'other', pixels, origin=(100.0, 0.0))
    waypoints = [(0, 105.5, 5.5, []), (1, 500.0, 0.0, [])]

    results = wc.waypoint_clearances(waypoints, first, str(tmp_path), [other])
    assert results[0].planning_map == other and results[0].distance_m is not None
    assert results[1].planning_map == first and results[1].distance_m is None
