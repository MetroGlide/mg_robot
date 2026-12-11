from __future__ import annotations

from typing import Optional, TYPE_CHECKING

import rclpy.node

from mg_waypoint_navigation.waypoint import ActionConfig
from mg_waypoint_navigation.waypoint_sequencer.actions.base import (
    BaseAction,
    EndpointCache,
)
from mg_waypoint_navigation.waypoint_sequencer.actions.builtins import (
    AmclReseedAction,
    AmclResetAction,
    LoadMapAction,
    WaitAction,
    WaitTriggerAction,
    SetNavigationModeAction,
    SetSpeedLimitAction,
)
from mg_waypoint_navigation.waypoint_sequencer.actions.generic import (
    GenericPublishAction,
    GenericServiceAction,
)

if TYPE_CHECKING:
    from mg_waypoint_navigation.waypoint_sequencer.costmap_mode import (
        CostmapModeSwitcher,
    )
    from mg_waypoint_navigation.waypoint_sequencer.estimator_reseed import ReseedSupport
    from mg_waypoint_navigation.waypoint_sequencer.map_loader import MapLoader
    from mg_waypoint_navigation.waypoint_sequencer.speed_limit import (
        SpeedLimitRequester,
    )

_ACTION_REGISTRY = {
    "service": GenericServiceAction,
    "publish": GenericPublishAction,
    "load_map": LoadMapAction,
    "amcl_reset": AmclResetAction,
    "amcl_reseed": AmclReseedAction,
    "wait": WaitAction,
    "wait_trigger": WaitTriggerAction,
    "set_navigation_mode": SetNavigationModeAction,
    "set_speed_limit": SetSpeedLimitAction,
}


def build_action(
    config: ActionConfig,
    node: rclpy.node.Node,
    endpoints: EndpointCache,
    map_loader: MapLoader,
    costmap_switcher: CostmapModeSwitcher,
    speed_limiter: SpeedLimitRequester,
    reseed_support: Optional[ReseedSupport] = None,
) -> BaseAction:
    cls = _ACTION_REGISTRY.get(config.type)
    if cls is None:
        raise ValueError(f"Unknown action type: {config.type!r}")
    if cls is LoadMapAction:
        return cls(config, node, endpoints, map_loader=map_loader)
    if cls is SetNavigationModeAction:
        return cls(config, node, endpoints, costmap_switcher=costmap_switcher)
    if cls is SetSpeedLimitAction:
        return cls(config, node, endpoints, speed_limiter=speed_limiter)
    if cls is AmclReseedAction:
        return cls(config, node, endpoints, reseed_support=reseed_support)
    return cls(config, node, endpoints)


__all__ = [
    "BaseAction",
    "EndpointCache",
    "build_action",
    "GenericServiceAction",
    "GenericPublishAction",
    "LoadMapAction",
    "AmclResetAction",
    "AmclReseedAction",
    "WaitAction",
    "WaitTriggerAction",
    "SetNavigationModeAction",
    "SetSpeedLimitAction",
]
