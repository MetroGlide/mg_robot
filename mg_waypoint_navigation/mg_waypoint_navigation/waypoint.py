from __future__ import annotations

import importlib
import math
from contextlib import contextmanager
from dataclasses import dataclass, field
from math import hypot
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple

import yaml
from geometry_msgs.msg import PoseStamped, Point, Quaternion


ACTION_TYPES = (
    "service",
    "publish",
    "load_map",
    "amcl_reset",
    "amcl_reseed",
    "wait",
    "wait_trigger",
    "set_navigation_mode",
    "set_speed_limit",
)
NAVIGATION_MODES = ("normal", "queue_wait", "keep_moving")


def build_message(message_class: Any, fields: Dict[str, Any]) -> Any:
    """フィールドの値を入れた ROS メッセージを作る。名前や型の誤りは AttributeError / AssertionError になる。"""
    message = message_class()
    for key, value in fields.items():
        setattr(message, key, value)
    return message


@dataclass
class NavigationConfig:
    reach_tolerance: float = 0.5
    through_tolerance: float = 3.0
    is_through_point: bool = True


@dataclass
class ActionConfig:
    type: str  # ACTION_TYPES のいずれか

    # service
    service: str = ""
    srv_module: str = ""
    srv_class: str = ""
    request: Dict[str, Any] = field(default_factory=dict)

    # publish
    topic: str = ""
    msg_module: str = ""
    msg_class: str = ""
    data: Dict[str, Any] = field(default_factory=dict)

    # load_map
    localization: str = ""
    planning: str = ""

    # wait
    countdown_ms: int = 3000

    # set_navigation_mode
    mode: str = "normal"

    # set_speed_limit (速度の上限 [m/s]。0 は上限なし)
    speed_mps: float = 0.0

    # amcl_reseed (撒き直す広さ [m]・[rad] と、止まったままで AMCL を更新させる回数)
    std_xy_m: float = 2.5
    std_yaw_rad: float = 0.3
    nomotion_updates: int = 0

    def to_dict(self) -> dict:
        d: Dict[str, Any] = {"type": self.type}
        if self.type == "service":
            d["service"] = self.service
            d["srv_module"] = self.srv_module
            d["srv_class"] = self.srv_class
            if self.request:
                d["request"] = self.request
        elif self.type == "publish":
            d["topic"] = self.topic
            d["msg_module"] = self.msg_module
            d["msg_class"] = self.msg_class
            if self.data:
                d["data"] = self.data
        elif self.type == "load_map":
            d["localization"] = self.localization
            d["planning"] = self.planning
        elif self.type == "wait":
            d["countdown_ms"] = self.countdown_ms
        elif self.type == "wait_trigger":
            pass
        elif self.type == "set_navigation_mode":
            d["mode"] = self.mode
        elif self.type == "set_speed_limit":
            d["speed_mps"] = self.speed_mps
        elif self.type == "amcl_reseed":
            d["std_xy_m"] = self.std_xy_m
            d["std_yaw_rad"] = self.std_yaw_rad
            if self.nomotion_updates:
                d["nomotion_updates"] = self.nomotion_updates
        return d

    @classmethod
    def from_dict(cls, d: dict) -> "ActionConfig":
        action_type = d["type"]
        if action_type == "service":
            return cls(
                type=action_type,
                service=d.get("service", ""),
                srv_module=d.get("srv_module", ""),
                srv_class=d.get("srv_class", ""),
                request=d.get("request") or {},
            )
        elif action_type == "publish":
            return cls(
                type=action_type,
                topic=d.get("topic", ""),
                msg_module=d.get("msg_module", ""),
                msg_class=d.get("msg_class", ""),
                data=d.get("data") or {},
            )
        elif action_type == "load_map":
            return cls(
                type=action_type,
                localization=d.get("localization", ""),
                planning=d.get("planning", ""),
            )
        elif action_type == "amcl_reset":
            return cls(type=action_type)
        elif action_type == "amcl_reseed":
            return cls(
                type=action_type,
                std_xy_m=d.get("std_xy_m", cls.std_xy_m),
                std_yaw_rad=d.get("std_yaw_rad", cls.std_yaw_rad),
                nomotion_updates=d.get("nomotion_updates", 0),
            )
        elif action_type == "wait":
            return cls(type=action_type, countdown_ms=d.get("countdown_ms", 3000))
        elif action_type == "wait_trigger":
            return cls(type=action_type)
        elif action_type == "set_navigation_mode":
            return cls(type=action_type, mode=d.get("mode", "normal"))
        elif action_type == "set_speed_limit":
            return cls(type=action_type, speed_mps=d.get("speed_mps"))
        else:
            return cls(type=action_type)

    def validate(self) -> None:
        """実行時に失敗する定義を読み込み時に検出する。不正なら ValueError。"""
        if self.type not in ACTION_TYPES:
            raise ValueError(f"unknown action type {self.type!r}")
        if self.type == "service":
            self._require("service", "srv_module", "srv_class")
            srv_type = self._import_class(self.srv_module, self.srv_class)
            self._require_buildable(
                "request", lambda: build_message(srv_type.Request, self.request))
        elif self.type == "publish":
            self._require("topic", "msg_module", "msg_class")
            msg_type = self._import_class(self.msg_module, self.msg_class)
            self._require_buildable(
                "data", lambda: build_message(msg_type, self.data))
        elif self.type == "load_map":
            if not (self.localization or self.planning):
                raise ValueError(
                    "load_map requires 'localization' or 'planning'")
            for path in (self.localization, self.planning):
                if path and not isinstance(path, str):
                    raise ValueError(f"load_map path must be a string: {path!r}")
        elif self.type == "wait":
            if not isinstance(self.countdown_ms, int) or self.countdown_ms < 0:
                raise ValueError(
                    f"wait.countdown_ms must be a non-negative int: "
                    f"{self.countdown_ms!r}")
        elif self.type == "set_navigation_mode":
            if self.mode not in NAVIGATION_MODES:
                raise ValueError(
                    f"set_navigation_mode.mode must be one of "
                    f"{NAVIGATION_MODES}: {self.mode!r}")
        elif self.type == "set_speed_limit":
            speed = self.speed_mps
            if (isinstance(speed, bool) or not isinstance(speed, (int, float))
                    or not math.isfinite(speed) or speed < 0):
                raise ValueError(
                    f"set_speed_limit.speed_mps must be zero (no limit) or "
                    f"a positive number: {speed!r}")
        elif self.type == "amcl_reseed":
            for name in ("std_xy_m", "std_yaw_rad"):
                value = getattr(self, name)
                if (isinstance(value, bool) or not isinstance(value, (int, float))
                        or not math.isfinite(value) or value <= 0):
                    raise ValueError(f"amcl_reseed.{name} must be a positive number: {value!r}")
            if (isinstance(self.nomotion_updates, bool) or not isinstance(self.nomotion_updates, int)
                    or self.nomotion_updates < 0):
                raise ValueError(
                    f"amcl_reseed.nomotion_updates must be a non-negative int: {self.nomotion_updates!r}")

    def _require(self, *names: str) -> None:
        for name in names:
            if not getattr(self, name):
                raise ValueError(f"{self.type} requires '{name}'")

    def _import_class(self, module_name: str, class_name: str) -> Any:
        try:
            module = importlib.import_module(module_name)
        except ModuleNotFoundError as e:
            raise ValueError(
                f"{self.type}: cannot import module {module_name!r}") from e
        if not hasattr(module, class_name):
            raise ValueError(
                f"{self.type}: {class_name!r} not found in {module_name!r}")
        return getattr(module, class_name)

    def _require_buildable(self, name: str, build: Callable[[], Any]) -> None:
        try:
            build()
        except (AttributeError, AssertionError) as e:
            raise ValueError(f"{self.type}: invalid {name!r}: {e}") from e


@dataclass
class Waypoint:
    index: int
    pose: PoseStamped
    navigation: NavigationConfig = field(default_factory=NavigationConfig)
    on_reached_actions: List[ActionConfig] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {
            "index": self.index,
            "pose": {
                "position": {
                    "x": self.pose.pose.position.x,
                    "y": self.pose.pose.position.y,
                    "z": self.pose.pose.position.z,
                },
                "orientation": {
                    "x": self.pose.pose.orientation.x,
                    "y": self.pose.pose.orientation.y,
                    "z": self.pose.pose.orientation.z,
                    "w": self.pose.pose.orientation.w,
                },
            },
            "navigation": {
                "reach_tolerance": self.navigation.reach_tolerance,
                "through_tolerance": self.navigation.through_tolerance,
                "is_through_point": self.navigation.is_through_point,
            },
            "on_reached_actions": [a.to_dict() for a in self.on_reached_actions],
        }


class WaypointList:
    def __init__(self):
        self.waypoints: List[Waypoint] = []
        # 読み込み時に検出した、動作はするが意図と異なる可能性がある設定
        self.warnings: List[str] = []

    def add(self, waypoint: Waypoint) -> None:
        self.waypoints.append(waypoint)

    def remove(self, index: int) -> None:
        self.waypoints.pop(index)

    def update_pose(self, index: int, pose: PoseStamped) -> None:
        self.waypoints[index].pose = pose

    def get(self, index: int) -> Waypoint:
        return self.waypoints[index]

    def get_all(self) -> List[Waypoint]:
        return self.waypoints

    def get_size(self) -> int:
        return len(self.waypoints)

    def clear(self) -> None:
        self.waypoints = []

    def get_next_index(self) -> int:
        return self.get_size()

    def sort_by_index(self) -> None:
        self.waypoints.sort(key=lambda w: w.index)


def get_index_from_waypoint_name(waypoint_name: str) -> int:
    return int(waypoint_name.split("_")[1])


class WaypointFileError(ValueError):
    """ウェイポイントのファイルの誤り。見つかった全件を errors に持つ。"""

    def __init__(self, errors: List[str], waypoints: WaypointList):
        super().__init__("; ".join(errors))
        self.errors = errors
        # 読めた範囲の内容。誤りのあるファイルでも地図を調べるためのもので、走行には使わない
        self.waypoints = waypoints


@contextmanager
def _collect_error(errors: List[str], label: str) -> Iterator[None]:
    """ValueError を errors に加えて、続きの検証へ進む。"""
    try:
        yield
    except ValueError as e:
        errors.append(f"{label}: {e}")


def _to_float(value: Any, name: str) -> float:
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)):
        raise ValueError(f"{name} must be a finite number: {value!r}")
    return float(value)


class WaypointsLoader:
    def __init__(self, file_path: str):
        self.file_path = file_path

    def load(self) -> WaypointList:
        with open(self.file_path, "r") as f:
            raw = yaml.safe_load(f)

        if not (isinstance(raw, dict) and raw.get("version") == "2.0"):
            raise ValueError(
                f"Unsupported waypoint file format in '{self.file_path}'. "
                "Only version 2.0 is supported. "
                "Run 'migrate_waypoints.py <input.yaml> <output.yaml>' to convert."
            )

        return self._load_v2(raw)

    def _load_v2(self, raw: dict) -> WaypointList:
        errors: List[str] = []
        default_nav = NavigationConfig()
        with _collect_error(errors, "defaults"):
            default_nav = self._parse_navigation(
                raw.get("defaults", {}), default_nav)

        waypoints_raw = raw.get("waypoints", [])
        if not isinstance(waypoints_raw, list):
            errors.append("'waypoints' must be a list")
            waypoints_raw = []

        waypoints = WaypointList()
        positions: Dict[int, Tuple[float, float]] = {}
        indices_readable = True
        for i, wp_raw in enumerate(waypoints_raw):
            index = wp_raw.get("index") if isinstance(wp_raw, dict) else None
            if isinstance(index, bool) or not isinstance(index, int):
                errors.append(f"waypoints[{i}]: 'index' must be an integer")
                indices_readable = False
                continue
            label = f"waypoint index {index}"
            waypoint = Waypoint(index=index, pose=PoseStamped())
            with _collect_error(errors, label):
                waypoint.navigation = self._parse_navigation(
                    wp_raw.get("navigation", {}), default_nav)
            with _collect_error(errors, label):
                waypoint.pose, positions[index] = self._parse_pose(
                    wp_raw.get("pose"))
            waypoint.on_reached_actions = self._parse_actions(
                wp_raw.get("on_reached_actions", []), label, errors)
            waypoints.add(waypoint)
        waypoints.sort_by_index()

        if indices_readable:
            with _collect_error(errors, "waypoints"):
                self._validate_indices(waypoints)
        if errors:
            raise WaypointFileError(errors, waypoints)
        waypoints.warnings = self._collect_warnings(waypoints, positions)
        return waypoints

    @staticmethod
    def _parse_navigation(raw: Any, default: NavigationConfig) -> NavigationConfig:
        if not isinstance(raw, dict):
            raise ValueError("navigation settings must be a mapping")
        is_through_point = raw.get("is_through_point", default.is_through_point)
        if not isinstance(is_through_point, bool):
            raise ValueError(
                f"is_through_point must be true or false: {is_through_point!r}")
        return NavigationConfig(
            reach_tolerance=_to_float(
                raw.get("reach_tolerance", default.reach_tolerance),
                "reach_tolerance"),
            through_tolerance=_to_float(
                raw.get("through_tolerance", default.through_tolerance),
                "through_tolerance"),
            is_through_point=is_through_point,
        )

    @staticmethod
    def _parse_actions(
        raw: Any, label: str, errors: List[str]
    ) -> List[ActionConfig]:
        if not isinstance(raw, list):
            errors.append(f"{label}: on_reached_actions must be a list")
            return []
        actions = []
        for action_raw in raw:
            if not isinstance(action_raw, dict) or "type" not in action_raw:
                errors.append(f"{label}: action requires 'type': {action_raw!r}")
                continue
            with _collect_error(errors, label):
                action = ActionConfig.from_dict(action_raw)
                action.validate()
                actions.append(action)
        return actions

    @staticmethod
    def _collect_warnings(
        waypoints: WaypointList, positions: Dict[int, tuple]
    ) -> List[str]:
        """通過点の設定のうち、意図と異なる可能性があるものを列挙する。"""
        warnings = []
        all_waypoints = waypoints.get_all()
        for i, wp in enumerate(all_waypoints):
            nav = wp.navigation
            if not nav.is_through_point:
                continue
            if i > 0:
                prev_x, prev_y = positions[all_waypoints[i - 1].index]
                x, y = positions[wp.index]
                distance = hypot(x - prev_x, y - prev_y)
                if distance < nav.through_tolerance:
                    warnings.append(
                        f"waypoint {wp.index} is {distance:.2f} m from waypoint "
                        f"{all_waypoints[i - 1].index}, shorter than its "
                        f"through_tolerance {nav.through_tolerance} m; "
                        "it may be passed immediately")
            if wp.on_reached_actions:
                warnings.append(
                    f"waypoint {wp.index} has on_reached_actions but is a "
                    f"through point; actions run up to "
                    f"{nav.through_tolerance} m before it")
            if i == len(all_waypoints) - 1:
                warnings.append(
                    f"last waypoint {wp.index} is a through point; the goal is "
                    f"reached up to {nav.through_tolerance} m before it")
        return warnings

    @staticmethod
    def _validate_indices(waypoints: WaypointList) -> None:
        """index が 0 から連番であることを確認する（リスト位置と index を一致させる）。"""
        indices = [w.index for w in waypoints.get_all()]
        if indices != list(range(len(indices))):
            raise ValueError(
                f"waypoint indices must be 0..{len(indices) - 1} without "
                f"duplicates or gaps: {indices}")

    @staticmethod
    def _parse_pose(raw: Any) -> Tuple[PoseStamped, Tuple[float, float]]:
        """姿勢と、その位置 (x, y) を返す。"""
        def floats(name: str, keys: str, required: str) -> Dict[str, float]:
            values = raw.get(name) if isinstance(raw, dict) else None
            if (not isinstance(values, dict)
                    or not set(required) <= set(values) <= set(keys)):
                raise ValueError(f"invalid pose.{name}: {values!r}")
            return {k: _to_float(v, f"pose.{name}.{k}") for k, v in values.items()}

        position = floats("position", "xyz", required="xy")
        orientation = floats("orientation", "xyzw", required="")
        if "w" in orientation and not any(orientation.values()):
            raise ValueError("pose.orientation must not be all zero")
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position = Point(**position)
        pose.pose.position.z = 1.0
        pose.pose.orientation = Quaternion(**orientation)
        return pose, (position["x"], position["y"])


class WaypointsSaver:
    def __init__(self, file_path: str):
        self.file_path = file_path

    def save(self, waypoints: WaypointList) -> None:
        output = {
            "version": "2.0",
            "waypoints": [w.to_dict() for w in waypoints.get_all()],
        }
        with open(self.file_path, "w") as f:
            yaml.safe_dump(
                output,
                f,
                allow_unicode=True,
                default_flow_style=False,
                sort_keys=False,
            )
