export interface Header {
  stamp: { sec: number; nanosec: number }
  frame_id: string
}

export interface Point {
  x: number
  y: number
  z: number
}

export interface Quaternion {
  x: number
  y: number
  z: number
  w: number
}

export interface Pose {
  position: Point
  orientation: Quaternion
}

export interface PoseStamped {
  header: Header
  pose: Pose
}

export interface PoseWithCovarianceStamped {
  header: Header
  pose: {
    pose: Pose
    covariance: number[]
  }
}

export interface OccupancyGrid {
  header: Header
  info: {
    map_load_time: { sec: number; nanosec: number }
    resolution: number
    width: number
    height: number
    origin: Pose
  }
  data: number[] | Int8Array
}

export interface LaserScan {
  header: Header
  angle_min: number
  angle_max: number
  angle_increment: number
  time_increment: number
  scan_time: number
  range_min: number
  range_max: number
  ranges: number[] | Float32Array
  intensities: number[] | Float32Array
}

export interface TransformStamped {
  header: Header
  child_frame_id: string
  transform: {
    translation: Point
    rotation: Quaternion
  }
}

export interface TFMessage {
  transforms: TransformStamped[]
}

export interface Path {
  header: Header
  poses: PoseStamped[]
}

export interface Vector3 {
  x: number
  y: number
  z: number
}

export interface ColorRGBA {
  r: number
  g: number
  b: number
  a: number
}

export const MARKER_TYPE = {
  ARROW: 0,
  CUBE: 1,
  SPHERE: 2,
  CYLINDER: 3,
  LINE_STRIP: 4,
  LINE_LIST: 5,
  CUBE_LIST: 6,
  SPHERE_LIST: 7,
  POINTS: 8,
  TEXT_VIEW_FACING: 9,
} as const

export interface Marker {
  header: Header
  ns: string
  id: number
  type: number
  action: number
  pose: Pose
  scale: Vector3
  color: ColorRGBA
  lifetime: { sec: number; nanosec: number }
  frame_locked: boolean
  points: Point[]
  colors: ColorRGBA[]
  text: string
}

export interface MarkerArray {
  markers: Marker[]
}

export interface Polygon {
  points: Point[]
}

export interface PolygonStamped {
  header: Header
  polygon: Polygon
}

export interface PoseArray {
  header: Header
  poses: Pose[]
}

export interface Particle {
  pose: Pose
  weight: number
}

export interface ParticleCloud {
  header: Header
  particles: Particle[]
}

export interface PointField {
  name: string
  offset: number
  datatype: number
  count: number
}

export interface RosImage {
  header: Header
  height: number
  width: number
  encoding: string
  is_bigendian: boolean
  step: number
  data: Uint8Array | number[]
}

export interface PointCloud2 {
  header: Header
  height: number
  width: number
  fields: PointField[]
  is_bigendian: boolean
  point_step: number
  row_step: number
  data: number[] | Uint8Array
  is_dense: boolean
}

export interface CompressedImage {
  header: Header
  format: string
  data: number[] | Uint8Array
}

/** ウェイポイント 1 点 (mg_msgs/WaypointInfo) */
export interface WaypointInfo {
  index: number
  /** 到達判定には使われていない (停止点の到達半径は Nav2 の共通設定) */
  reach_tolerance: number
  is_through_point: boolean
  /** 通過点で、Nav2 の完了を待たずに次へ進む半径 [m] */
  through_tolerance: number
  /** 到着後アクションの type の並び */
  on_reached_action_types: string[]
}

/** 読み込んだウェイポイントの一覧 (mg_msgs/WaypointList)。位置は使わないので型に書かない */
export interface WaypointListMsg {
  loaded_time: { sec: number; nanosec: number }
  waypoints: WaypointInfo[]
}

export interface SequencerStatus {
  stamp: { sec: number; nanosec: number }
  state: string
  current_index: number
  total_waypoints: number
  countdown_ms_remaining: number
  is_paused: boolean
  pause_requesters: string[]
  distance_remaining: number
  /** シーケンスの走行距離 [m]。リセットするまでの積算 */
  distance_traveled: number
  /** ON_ARRIVING 中に実行しているアクションの type。実行していなければ空 */
  current_action: string
  /** wait_trigger で IDLE に止まっているか */
  waiting_trigger: boolean
  /** いま ~/trigger (MMI のボタンなど) で走行を始められるか */
  trigger_acceptable: boolean
}

/** Waypoint 走行の「いまの活動」の要約 (mg_msgs/NavigationActivity)。判定はロボット側で行う */
export interface NavigationActivity {
  stamp: { sec: number; nanosec: number }
  code: string
  /** 固定の短い説明。変わる数値は下のフィールドで渡される */
  text: string
  detail: string
  elapsed_sec: number
  /** 該当しなければ -1 */
  index: number
  total: number
  /** 走行中は残り距離 [m]、出発待ちは残り秒数。該当しなければ -1 */
  remaining: number
  /** 走行中のゴールのナビゲーションモード (normal / queue_wait / keep_moving / default)。シーケンサのゴールを走行していなければ空 */
  navigation_mode: string
  /** 状態ランプの意味: 人がどうすればよいか・動いているか (ロボット側の activity_lamps.yaml で決まる) */
  lamp_response: string
  lamp_motion: string
}

/** 活動の code 1 つの状態ランプの意味 (mg_msgs/ActivityLamp) */
export interface ActivityLamp {
  code: string
  response: string
  motion: string
  description: string
}

/** 活動の code ごとの状態ランプの意味の全体 (mg_msgs/ActivityLampTable。~/activity_lamps) */
export interface ActivityLampTable {
  lamps: ActivityLamp[]
}

/** NavigationActivity.code。値は mg_msgs/msg/NavigationActivity.msg に合わせる */
export const ACTIVITY_CODE = {
  IDLE: 'idle',
  DEPARTURE_WAIT: 'departure_wait',
  NAVIGATING: 'navigating',
  MANUAL_GOAL: 'manual_goal',
  EXTERNAL_GOAL: 'external_goal',
  OBSTACLE_SLOWDOWN: 'obstacle_slowdown',
  OBSTACLE_STOP: 'obstacle_stop',
  SENSOR_TIMEOUT_STOP: 'sensor_timeout_stop',
  RECOVERY: 'recovery',
  PATH_BLOCKED_WAIT: 'path_blocked_wait',
  DETOUR_REJECTED: 'detour_rejected',
  NO_PROGRESS: 'no_progress',
  ACTION: 'action',
  TRIGGER_WAIT: 'trigger_wait',
  READY_TO_START: 'ready_to_start',
  PAUSED: 'paused',
  LOCALIZATION_HOLD: 'localization_hold',
  WATCHDOG_PAUSE: 'watchdog_pause',
  LOCALIZATION_RECOVERING_DRIVE: 'localization_recovering_drive',
  LOCALIZATION_SLOWDOWN: 'localization_slowdown',
  LOCALIZATION_SUSPECT_DRIVE: 'localization_suspect_drive',
  NO_LIDAR_DRIVE: 'no_lidar_drive',
  LOCALIZATION_UNKNOWN: 'localization_unknown',
  GOAL_REACHED: 'goal_reached',
  ERROR: 'error',
} as const

/** amcl_gate_arbiter の状態 (localization_supervisor_msgs/GateState) */
export interface GateState {
  desired: boolean
  applied: boolean
  holders: string[]
}

/** 判定のインスタンスの 1 周期分の結果 (localization_supervisor_msgs/LocalizationCheck) */
export interface LocalizationCheck {
  name: string
  detector: string
  sources: string[]
  /** LOCALIZATION_CHECK_STATUS の値 */
  status: number
  score: number
  accumulated: number
  values: DiagnosticKeyValue[]
}

/** LocalizationCheck.status の値。localization_supervisor_msgs/msg/LocalizationCheck.msg に合わせる */
export const LOCALIZATION_CHECK_STATUS = {
  NORMAL: 0,
  ANOMALY: 1,
  UNKNOWN: 2,
} as const

/** localization_supervisor が配信する自己位置推定の状態 (localization_supervisor_msgs/LocalizationStatus) */
export interface LocalizationStatus {
  state: number
  blame: string
  contaminated: string[]
  isolated_sources: string[]
  hold_requested: boolean
  fusion_level: number
  trusted: boolean
  in_grace: boolean
  footprint_in_lethal: boolean
  lethal_depth_m: number
  /** 自己位置状況 (AMCL 検証ゲートと走行制約の設定があるとき。なければ空) */
  situation: string
  /** 危険度: 0 使わない (正常)、1 軽い、2 中、3 重い */
  degree: number
  /** 誤差見込み [m] と余裕距離 [m]。分からなければ -1 */
  possible_error_m: number
  clearance_m: number
  /** 速度の上限 [m/s]。0 は上限なし */
  speed_limit: number
  /** センサ構成 (空は全部。例: no_lidar) */
  sensor_set: string
  /** 推定器 (AMCL) を外から止めている要求元 (例: waypoint)。空なら止めていない */
  suspended_by: string[]
  verify_id: number
  verify_result: string
  profile: string
  last_event: string
  checks: LocalizationCheck[]
}

/** LocalizationStatus.state の名前。値は localization_supervisor_msgs/msg/LocalizationStatus.msg に合わせる */
export const LOCALIZATION_STATE_NAME: Record<number, string> = {
  0: 'NORMAL',
  1: 'SUSPECT',
  2: 'ISOLATED',
  3: 'RECOVERING',
  4: 'DEGRADED',
}

/** waypoint_sequencer が map_server に読み込ませた地図 (mg_msgs/LoadedMaps) */
export interface LoadedMaps {
  localization: string
  planning: string
}

export interface DiagnosticKeyValue {
  key: string
  value: string
}

export interface DiagnosticStatus {
  level: number
  name: string
  message: string
  hardware_id: string
  values: DiagnosticKeyValue[]
}

export interface DiagnosticArray {
  header: { stamp: { sec: number; nanosec: number }; frame_id: string }
  status: DiagnosticStatus[]
}

export const DIAG_LEVEL: Record<number, string> = {
  0: 'OK',
  1: 'WARN',
  2: 'ERROR',
  3: 'STALE',
}

export const DIAG_COLOR: Record<number, string> = {
  0: 'text-ok',
  1: 'text-warn',
  2: 'text-error',
  3: 'text-muted',
}

export interface GoalStatus {
  goal_info: {
    goal_id: { uuid: number[] }
    stamp: { sec: number; nanosec: number }
  }
  status: number
}

export interface GoalStatusArray {
  status_list: GoalStatus[]
}

export const GOAL_STATUS: Record<number, string> = {
  0: 'UNKNOWN',
  1: 'ACCEPTED',
  2: 'EXECUTING',
  3: 'CANCELING',
  4: 'SUCCEEDED',
  5: 'CANCELED',
  6: 'ABORTED',
}

export const GOAL_STATUS_COLOR: Record<number, string> = {
  0: 'text-gray-400',
  1: 'text-yellow-400',
  2: 'text-blue-400',
  3: 'text-yellow-500',
  4: 'text-green-400',
  5: 'text-gray-400',
  6: 'text-red-400',
}

export interface Float32Msg {
  data: number
}

export interface Float64Msg {
  data: number
}

export interface BoolMsg {
  data: boolean
}

export interface StringMsg {
  data: string
}

export interface OdomMsg {
  twist: {
    twist: {
      linear: { x: number; y: number; z: number }
      angular: { x: number; y: number; z: number }
    }
  }
}

export interface TwistMsg {
  linear: { x: number; y: number; z: number }
  angular: { x: number; y: number; z: number }
}

export interface NavSatStatus {
  status: number
  service: number
}

/** ublox_msgs/NavPVT。単位は u-blox の定義のまま(lat・lon は 1e-7 deg、距離は mm、p_dop は 0.01) */
export interface NavPvt {
  fix_type: number
  flags: number
  num_sv: number
  lon: number
  lat: number
  height: number
  h_msl: number
  h_acc: number
  v_acc: number
  p_dop: number
}

export interface NavSatFix {
  header: Header
  status: NavSatStatus
  latitude: number
  longitude: number
  altitude: number
  position_covariance: number[]
  position_covariance_type: number
}

/** rcl_interfaces/msg/Log(/rosout と /events) */
export interface RosLog {
  stamp: { sec: number; nanosec: number }
  /** 10 DEBUG / 20 INFO / 30 WARN / 40 ERROR / 50 FATAL */
  level: number
  name: string
  msg: string
}
