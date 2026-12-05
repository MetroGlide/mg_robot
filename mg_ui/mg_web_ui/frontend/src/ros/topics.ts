import { NODE_NS, nodeNs } from './namespaces'

export const TOPICS = {
  WAYPOINT_STATUS: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/status'),
  WAYPOINT_ACTIVITY: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/activity'),
  // 活動の code ごとの状態ランプの意味の全体 (transient_local。起動時に 1 回届く)
  WAYPOINT_ACTIVITY_LAMPS: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/activity_lamps'),
  // 読み込んだウェイポイントの一覧 (transient_local。読み込み・reload のときだけ届く)
  WAYPOINT_LIST: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/waypoints'),
  WAYPOINT_PAUSE_REQUEST: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/pause_request'),
  WAYPOINT_SET_NEXT_INDEX: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/set_next_waypoint_index'),
  WAYPOINT_LOADED_MAPS: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/loaded_maps'),
  WAYPOINT_NAVIGATION_MODE: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/navigation_mode'),
  // ウェイポイントで指定した速度の上限 [m/s] (0 は上限なし。transient_local)
  WAYPOINT_SPEED_LIMIT: nodeNs(NODE_NS.WAYPOINT_SEQUENCER, '/speed_limit'),
  AMCL_GATE_STATE: '/amcl_gate_arbiter/state',
  LOCALIZATION_STATUS: '/localization/status',
  GNSS_PUBLISH_STATE: '/slam_gnss_nav_bridge/publish_state',
  // GNSS ブリッジが GNSS を主に使う状態か (transient_local)
  GNSS_PRIMARY_STATE: '/slam_gnss_nav_bridge/gnss_primary_state',
  DIAGNOSTICS: nodeNs(NODE_NS.DIAGNOSTICS, '/diagnostics'),
  DIAGNOSTICS_AGG: '/diagnostics_agg',
  EVENTS: '/events',
  // 手動の初期姿勢の専用トピック。AMCL 検証ゲートのノードが確かめてから補正する (ないときは中継がそのまま /initialpose へ送る)
  MANUAL_INITIAL_POSE: nodeNs(NODE_NS.LOCALIZATION, '/localization/manual_initial_pose'),
  // 照合せずに、与えた姿勢のまま補正する手動の初期姿勢
  MANUAL_INITIAL_POSE_AS_GIVEN: nodeNs(NODE_NS.LOCALIZATION, '/localization/manual_initial_pose_as_given'),
  GOAL_POSE: '/goal_pose',
  NAV_ACTION_STATUS: '/navigate_to_pose/_action/status',
  AMCL_POSE: '/amcl_pose',
  MAP: '/map',
  TF: '/tf',
  TF_STATIC: '/tf_static',
  SCAN_TOP: '/scan_top_lidar',
  // BT の CommitPath が採用した経路 (ロボットが追従している経路)。/plan は棄却した候補も含む
  NAV_PLAN: '/navigation/committed_path',
  ACTUAL_PATH: '/actual_path',
  GLOBAL_COSTMAP: '/global_costmap/costmap',
  LOCAL_COSTMAP: '/local_costmap/costmap',
  WAYPOINT_MARKERS: '/waypoint_sequencer_node/waypoints_markers',
  DEPTH_POINTS: '/rs_d435i/depth/color/points',
  DEPTH_IMAGE: '/rs_d435i/depth/image_raw',
  CAMERA_IMAGE: '/rs_d435i/color/image_raw',
  PARTICLE_CLOUD: '/particle_cloud',
  CMD_VEL: '/cmd_vel',
  ODOM: '/odom',
  EMERGENCY_STOP: '/motor_driver_node/emergency_stop',
  CPU_USAGE: '/cpu_usage',
  MEMORY_USAGE: '/memory_usage',
  GPS_FIX: '/gps/fix',
  NAVPVT: '/navpvt',
  SLAM_GNSS2D_MAP: '/map',
  SLAM_GNSS2D_PATH: 'slam_gnss_2d/path',
  SLAM_GNSS2D_POSE_GRAPH: 'slam_gnss_2d/pose_graph',
  SLAM_GNSS2D_GNSS_RAW: 'slam_gnss_2d/gnss_raw_markers',
  SLAM_GNSS2D_GNSS_PRIOR: 'slam_gnss_2d/gnss_prior_markers',
  SLAM_GNSS2D_POSE_GRAPH_DIFF: 'slam_gnss_2d/pose_graph_diff',
  SLAM_GNSS2D_PATH_BEFORE: 'slam_gnss_2d/path_before_optimize',
} as const
