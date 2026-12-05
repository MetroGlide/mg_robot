import { NODE_NS, nodeNs } from './namespaces'

export const SERVICES = {
  WAYPOINT_START: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/start'),
  WAYPOINT_STOP: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/stop'),
  WAYPOINT_RELOAD: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/reload_waypoints'),
  WAYPOINT_RESET_DISTANCE: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/reset_distance'),
  WAYPOINT_NAVIGATE_TO_POSE: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/navigate_to_pose'),
  WAYPOINT_LOAD_MAP: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/load_map'),
  WAYPOINT_SET_NAVIGATION_MODE: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/set_navigation_mode'),
  WAYPOINT_SET_SPEED_LIMIT: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/set_speed_limit'),
  // ウェイポイントの amcl_reseed と同じ手順 (撒き直して AMCL を戻し、GNSS を主に使う状態を戻す)
  WAYPOINT_AMCL_RESEED: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/amcl_reseed'),
  // ウェイポイントの amcl_on / amcl_off と同じ要求元として、AMCL のゲートを切り替える
  AMCL_GATE_WAYPOINT: '/amcl_gate_arbiter/waypoint/change_publish_state',
  GNSS_CHANGE_PUBLISH_STATE: '/slam_gnss_nav_bridge/change_publish_state',
  // GNSS を主に使う状態 (単独測位も使う) の入り切り。地図と合わない区間の入口と同じ
  GNSS_SET_PRIMARY: '/slam_gnss_nav_bridge/set_gnss_primary',
  AMCL_REINITIALIZE_GLOBAL: '/reinitialize_global_localization',
  GNSS_AMCL_REINIT: '/gnss_amcl_initializer_node/request_reinit',
  // AMCL 検証ゲートに地図照合を 1 回求める (gate=true の構成。GNSS による初期化ノードは起動しない)
  LOCALIZATION_REQUEST_VERIFY: '/localization_supervisor_node/request_verify',
  LIFECYCLE_NAV_IS_ACTIVE: '/lifecycle_manager_navigation/is_active',
  LIFECYCLE_LOC_IS_ACTIVE: '/lifecycle_manager_localization/is_active',
  ROSBAG_PAUSE: '/rosbag2_player/pause',
  ROSBAG_RESUME: '/rosbag2_player/resume',
  ROSBAG_SET_RATE: '/rosbag2_player/set_rate',
  SLAM_GNSS2D_GET_POSE_GRAPH: '/slam_gnss_2d/get_pose_graph',
} as const
