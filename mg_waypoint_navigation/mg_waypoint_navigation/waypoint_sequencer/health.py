"""シーケンサの診断の内容。ROS に依存しない。"""
from typing import Dict, List, Optional, Tuple

from mg_waypoint_navigation.waypoint_sequencer.progress_monitor import ProgressStatus


def progress_health(
    progress: Optional[ProgressStatus], stall_warn_sec: float,
) -> Tuple[str, str, Dict[str, str]]:
    """(レベル 'ok' / 'warn'、メッセージ、values)。

    BT はリカバリーを無制限にくり返すので、詰まっても Nav2 は失敗を返さない。
    位置が進まない時間が stall_warn_sec 以上になったら warn にして、詰まりを知らせる。
    """
    if progress is None:
        return 'ok', 'not navigating', {}
    values = {
        'stalled_sec': f'{progress.stalled_sec:.1f}',
        'number_of_recoveries': str(progress.number_of_recoveries),
    }
    if progress.stalled_sec >= stall_warn_sec:
        return 'warn', f'no progress for {progress.stalled_sec:.0f} s', values
    return 'ok', 'navigating', values


def waypoints_health(
    load_error: str, map_errors: List[str],
) -> Tuple[str, str, Dict[str, str]]:
    """(レベル 'ok' / 'error'、メッセージ、values)。

    地図の不備は走行を止めないので (到達時の load_map が失敗し、前の地図のまま進む)、走行前にここで知らせる。
    """
    if load_error:
        return 'error', 'failed to load waypoints', {'error': load_error}
    if map_errors:
        return 'error', f'{len(map_errors)} invalid maps in load_map', {
            f'map_error_{i}': error for i, error in enumerate(map_errors)}
    return 'ok', 'valid', {}
