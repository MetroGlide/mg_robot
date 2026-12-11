
"""GNSS -> AMCL initializer.

Subscribe to `/odom/gps` (nav_msgs/Odometry) containing GNSS-derived
pose in the map frame. When a sequence of odometry messages meets the
configured accuracy thresholds, publish a PoseWithCovarianceStamped to
initialize AMCL. A node-private service is provided to reset and retry
the initialization logic.
"""

import dataclasses
import math
import threading
from typing import Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time

from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from localization_supervisor.core.grid import scan_points_in_map
from localization_supervisor.ros.adapters.standard import occupancy_from_msg, yaw_from_quaternion
from localization_supervisor.core.geometry import Pose2, wrap_angle
from mg_localization_supervisor.initializer.attempts import InitAttempts, propagate
from localization_supervisor.core.initial_search import InitialSearchConfig, covariance_6x6, search_initial_pose
from mg_utils.event_log import EventLog

import tf_transformations
import tf2_ros
from tf2_ros import TransformException


def quaternion_from_yaw(yaw: float) -> Quaternion:
    q = tf_transformations.quaternion_from_euler(0.0, 0.0, yaw)
    quat = Quaternion()
    quat.x = q[0]
    quat.y = q[1]
    quat.z = q[2]
    quat.w = q[3]
    return quat


class GNSSQualityManager:
    """Track consecutive-good / consecutive-bad counts and finished state.

    Responsibilities:
    - maintain consecutive_good / consecutive_bad counters
    - decide when to mark finished (publish reached) or give up
    - provide simple query methods for callers (is_publish_ready/is_gave_up)

    The owning node keeps the latest Odometry message; this class only
    tracks numeric state and optional logging.
    """

    def __init__(self, required_consecutive_good: int, max_consecutive_bad: int, logger=None):
        self.required_consecutive_good = int(required_consecutive_good)
        self.max_consecutive_bad = int(max_consecutive_bad)
        self.consecutive_good = 0
        self.consecutive_bad = 0
        self.finished = False
        self._logger = logger

    def reset(self) -> None:
        """Reset counters and allow processing to continue."""
        self.consecutive_good = 0
        self.consecutive_bad = 0
        self.finished = False

    def add_bad(self) -> None:
        """Record a bad sample and mark give-up if threshold exceeded."""
        self.consecutive_good = 0
        self.consecutive_bad += 1
        if self.consecutive_bad >= self.max_consecutive_bad:
            self.finished = True
            if self._logger:
                self._logger.warn(
                    'Too many consecutive bad odom samples; giving up')

    def add_good(self) -> None:
        """Record a good sample (increments counter and clears bad counter)."""
        self.consecutive_bad = 0
        self.consecutive_good += 1
        if self.consecutive_good >= self.required_consecutive_good:
            self.finished = True
            if self._logger:
                self._logger.info(
                    'Required consecutive good odom samples reached')

    def is_publish_ready(self) -> bool:
        """Return True when enough consecutive good samples have been seen."""
        return self.consecutive_good >= self.required_consecutive_good

    def is_gave_up(self) -> bool:
        """Return True if the state has given up due to too many bad samples."""
        return self.finished and (self.consecutive_bad >= self.max_consecutive_bad)

    def mark_published(self) -> None:
        """Mark that a publish has occurred (keeps finished True but resets
        the consecutive_good counter to allow reinit-based reprocessing).
        """
        self.finished = True
        self.consecutive_good = 0


class GNSSAMCLInitializer(Node):
    def __init__(self):
        super().__init__('gnss_amcl_initializer')
        # Initialize parameters and node configuration
        self._init_parameters()

        # Internal state is managed by GNSSQualityManager to keep good/bad logic
        # together and simplify reasoning about finished/reset behavior.
        self.state = GNSSQualityManager(self.required_consecutive_good,
                                        self.max_consecutive_bad,
                                        logger=self.get_logger())
        # The node retains ownership of the latest valid odometry sample.
        self.latest_valid_odom: Optional[Odometry] = None

        # Initialize TF, publishers/subscribers and services
        self._init_communications()

        self.get_logger().info(
            f"GNSS AMCL Initializer started, listening to '{self.odom_gps_topic}'")

    # ---------------- callbacks ----------------

    def odom_callback(self, msg: Odometry) -> None:
        # 照合で確かめるときは、決まるまであきらめない (測位の悪い区間を抜けたら照合し直す)
        if self.verify_by_scan:
            self._moved_since_start()
            if self.attempts.decided:
                return
        elif self.state.finished:
            return

        # Age check (can be disabled via ignore_odom_age)
        try:
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        except Exception:
            # malformed header; treat as invalid
            self.state.add_bad()
            return

        if not self.ignore_odom_age and age > self.odom_age_timeout_sec:
            # aged message -> treat as bad
            self.state.add_bad()
            return

        # Evaluate odometry quality (covariance thresholds)
        if not self._evaluate_odometry_quality(msg):
            # _evaluate_odometry_quality logs reason
            self.state.add_bad()
            return

        # Passed quality checks: transform to map frame if needed and log
        try:
            px = msg.pose.pose.position.x
            py = msg.pose.pose.position.y
            pz = msg.pose.pose.position.z
            q = msg.pose.pose.orientation
            self.get_logger().info(
                f"Received odom: frame={msg.header.frame_id}, pos=({px:.3f},{py:.3f},{pz:.3f}), quat=({q.x:.3f},{q.y:.3f},{q.z:.3f},{q.w:.3f})")
        except Exception:
            self.get_logger().debug('Received odom: unable to extract full summary')

        # Transform pose into map frame if required
        odom_in_map = msg
        if msg.header.frame_id != self.map_frame:
            try:
                trans = self.tf_buffer.lookup_transform(
                    self.map_frame, msg.header.frame_id, Time())
                odom_in_map = self._transform_odometry_pose(msg, trans)
                self.get_logger().debug('TF transform to map succeeded')
            except TransformException:
                # fall back to original odom if TF fails
                pass

        # Good sample: store latest odom, update state, and publish when ready.
        self.latest_valid_odom = odom_in_map
        self.state.add_good()
        self.get_logger().info(
            f'Good odom #{self.state.consecutive_good}/{self.required_consecutive_good} (pos=({odom_in_map.pose.pose.position.x:.3f},{odom_in_map.pose.pose.position.y:.3f}))')

        if self.state.is_publish_ready() and self.verify_by_scan:
            self._maybe_attempt(self.latest_valid_odom)
            return
        if self.state.is_publish_ready():
            self.get_logger().info('Publishing initialpose based on GNSS odometry')
            self.publish_initialpose_from_odom(self.latest_valid_odom)
            # mark published/gone-to-finished and reset per-policy
            self.state.mark_published()

    # ---------------- core utilities ----------------
    def _evaluate_odometry_quality(self, odom: Odometry) -> bool:
        # Expect 6x6 covariance list
        cov = odom.pose.covariance
        if cov is None or len(cov) != 36:
            self.get_logger().info('Odometry covariance missing or malformed')
            return False

        var_x = float(cov[0]) * float(self.covariance_scale)
        var_y = float(cov[7]) * float(self.covariance_scale)
        var_z = float(cov[14]) * float(self.covariance_scale)

        std_x = math.sqrt(max(var_x, 0.0))
        std_y = math.sqrt(max(var_y, 0.0))
        std_z = math.sqrt(max(var_z, 0.0))

        ok_xy = (std_x <= self.max_position_std_m) and (
            std_y <= self.max_position_std_m)
        ok_z = self.ignore_z_std or (std_z <= self.max_vertical_std_m)

        self.get_logger().info(
            f'Odom std (x,y,z)=({std_x:.3f},{std_y:.3f},{std_z:.3f}), thresholds (xy,z)=({self.max_position_std_m},{self.max_vertical_std_m})')
        if ok_xy and ok_z:
            self.get_logger().info('Odometry judged GOOD')
        else:
            self.get_logger().info('Odometry judged BAD')
        return ok_xy and ok_z

    # ---------------- init helpers ----------------
    def _init_parameters(self) -> None:
        """Declare and read parameters used by the node."""
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_link_frame', 'base_link')
        self.declare_parameter('required_consecutive_good', 5)
        self.declare_parameter('max_position_std_m', 5.0)
        self.declare_parameter('max_vertical_std_m', 10.0)
        self.declare_parameter('use_fixed_heading', True)
        self.declare_parameter('fixed_heading', 1.57)
        self.declare_parameter('covariance_scale', 1.0)
        # orientation_covariance: [roll_var, pitch_var, yaw_var]
        self.declare_parameter('orientation_covariance',
                               [9999.0, 9999.0, 9999.0])
        # allow overriding the full 6x6 pose covariance via parameter
        self.declare_parameter('override_pose_covariance', False)
        # expected length 36 (row-major 6x6). Default: zeros
        self.declare_parameter('pose_covariance', [0.0] * 36)
        self.declare_parameter('odom_age_timeout_sec', 2.0)
        self.declare_parameter('ignore_odom_age', False)
        self.declare_parameter('max_consecutive_bad', 20)
        self.declare_parameter('ignore_z_std', True)
        # EKF (robot_localization) の /set_pose にも初期姿勢を送るか
        self.declare_parameter('publish_set_pose', True)

        # Read other tunable parameters
        self.map_frame = self.get_parameter(
            'map_frame').get_parameter_value().string_value
        self.base_link_frame = self.get_parameter(
            'base_link_frame').get_parameter_value().string_value
        self.required_consecutive_good = self.get_parameter(
            'required_consecutive_good').get_parameter_value().integer_value
        self.max_position_std_m = self.get_parameter(
            'max_position_std_m').get_parameter_value().double_value
        self.max_vertical_std_m = self.get_parameter(
            'max_vertical_std_m').get_parameter_value().double_value
        self.use_fixed_heading = self.get_parameter(
            'use_fixed_heading').get_parameter_value().bool_value
        self.fixed_heading = self.get_parameter(
            'fixed_heading').get_parameter_value().double_value
        self.covariance_scale = self.get_parameter(
            'covariance_scale').get_parameter_value().double_value
        self.orientation_covariance = self.get_parameter(
            'orientation_covariance').get_parameter_value().double_array_value
        self.override_pose_covariance = self.get_parameter(
            'override_pose_covariance').get_parameter_value().bool_value
        self.pose_covariance = self.get_parameter(
            'pose_covariance').get_parameter_value().double_array_value
        self.odom_age_timeout_sec = self.get_parameter(
            'odom_age_timeout_sec').get_parameter_value().double_value
        self.ignore_odom_age = self.get_parameter(
            'ignore_odom_age').get_parameter_value().bool_value
        self.max_consecutive_bad = self.get_parameter(
            'max_consecutive_bad').get_parameter_value().integer_value
        self.ignore_z_std = self.get_parameter(
            'ignore_z_std').get_parameter_value().bool_value
        self.publish_set_pose = self.get_parameter(
            'publish_set_pose').get_parameter_value().bool_value

        # GNSS の位置の周りで、スキャンを地図に照合して初期姿勢を確かめるか (verify.py)
        self.declare_parameter('verify_by_scan', False)
        self.declare_parameter('verify_map_topic', '/map')
        self.declare_parameter('verify_scan_topic', '/scan_top_lidar')
        self.declare_parameter('verify_base_frame', 'base_footprint')
        self.declare_parameter('verify_max_points', 360)
        self.declare_parameter('verify_odom_frame', 'odom')
        # 合うまで、GNSS の位置がこれだけ動くごとに照合し直す [m]
        self.declare_parameter('verify_retry_distance_m', 2.0)
        # 外から初期姿勢を与えられてから、その姿勢の周りを照合するまでの時間 [s] と、照合の範囲
        self.declare_parameter('external_check_delay_sec', 1.0)
        self.declare_parameter('external_search_range_m', 1.5)
        self.declare_parameter('external_search_yaw_rad', 0.5)
        # 外から与えられた初期姿勢に従うのは、起動してからこれだけ動くまで [m] (スタート地点で与える想定)
        self.declare_parameter('external_accept_distance_m', 1.0)
        # 照合しない手動の初期姿勢のトピック (中継が同じメッセージを /initialpose へ送る)
        self.declare_parameter('manual_pose_as_given_topic', '/localization/manual_initial_pose_as_given')
        self.verify_by_scan = self.get_parameter('verify_by_scan').value
        self.verify_config = InitialSearchConfig()
        for key, default in vars(InitialSearchConfig()).items():
            self.declare_parameter(f'verify.{key}', default)
            setattr(self.verify_config, key, type(default)(self.get_parameter(f'verify.{key}').value))

        self.get_logger().info(
            f"Parameters: map_frame={self.map_frame}, required_consecutive_good={self.required_consecutive_good}")
        self.get_logger().info(
            f"Thresholds: max_position_std_m={self.max_position_std_m}, max_vertical_std_m={self.max_vertical_std_m}, covariance_scale={self.covariance_scale}")
        self.get_logger().info(
            f"Heading: use_fixed_heading={self.use_fixed_heading}, fixed_heading={self.fixed_heading}")
        self.get_logger().info(
            f"Pose covariance override: override_pose_covariance={self.override_pose_covariance}")
        try:
            use_sim = self.get_parameter(
                'use_sim_time').get_parameter_value().bool_value
            self.get_logger().info(f'use_sim_time={use_sim}')
        except Exception:
            pass
        if self.ignore_odom_age:
            self.get_logger().info('Odom age check is DISABLED (ignore_odom_age=True)')
        self.get_logger().info(
            f'max_consecutive_bad={self.max_consecutive_bad}')

    def _init_communications(self) -> None:
        """Initialize TF, publishers, subscribers and services."""
        # TF buffer/listener for optional frame transforms
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer, self, spin_thread=False)

        self.odom_gps_topic = '/odom/gps'
        self.initialpose_topic = '/initialpose'
        self.set_pose_topic = '/set_pose'
        # node-private service name for reinit requests; remap/namespace can
        # be applied from the outside launch file. Use a descriptive name.
        self.reinit_service_name = '~/request_reinit'

        # Log parameter summary for debugging
        self.get_logger().info(
            f"Topics/Services: odom_gps_topic={self.odom_gps_topic}, initialpose_topic={self.initialpose_topic}, reinit_service={self.reinit_service_name}")

        # Publisher and subscribers
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, self.initialpose_topic, 10)
        self.set_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, self.set_pose_topic, 10)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_gps_topic, self.odom_callback, 20)

        self._events = EventLog(self.get_logger())
        self._occupancy = None
        self._scan: Optional[LaserScan] = None
        self.attempts = InitAttempts(self.get_parameter('verify_retry_distance_m').value)
        self._lock = threading.Lock()
        self._busy = False
        # 照合しない /initialpose の時刻 (自分が送ったものと、照合しない手動の初期姿勢)
        self._unchecked_stamps = set()
        self._external_timer = None
        self._odom_at_start: Optional[Pose2] = None
        if self.verify_by_scan:
            # 外から与えられた /initialpose に従い、確かめる
            self.create_subscription(
                PoseWithCovarianceStamped, self.initialpose_topic, self._on_initialpose, 10)
            self.create_subscription(
                PoseWithCovarianceStamped, self.get_parameter('manual_pose_as_given_topic').value,
                self._on_manual_as_given, 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(
                OccupancyGrid, self.get_parameter('verify_map_topic').value, self._on_map, latched)
            self.create_subscription(
                LaserScan, self.get_parameter('verify_scan_topic').value, self._on_scan, qos_profile_sensor_data)

        # Service to force reinit (resets internal state so processing can resume)
        self.srv = self.create_service(
            Trigger, self.reinit_service_name, self.handle_reinit)

    def _transform_odometry_pose(self, odom: Odometry, trans) -> Odometry:
        # Create a shallow copy of odom with transformed pose into map_frame
        new = Odometry()
        new.header = odom.header
        new.header.frame_id = self.map_frame
        new.child_frame_id = odom.child_frame_id
        # apply transform: map_pose = transform * odom.pose.pose
        # transform has translation (x,y,z) and rotation quaternion
        # We'll convert both to matrices and compose
        px = odom.pose.pose.position.x
        py = odom.pose.pose.position.y
        pz = odom.pose.pose.position.z

        tx = trans.transform.translation.x
        ty = trans.transform.translation.y
        tz = trans.transform.translation.z
        tq = trans.transform.rotation
        rot = tf_transformations.quaternion_matrix([tq.x, tq.y, tq.z, tq.w])
        pt = [px, py, pz, 1.0]
        mapped = rot.dot(pt)
        new.pose.pose.position.x = mapped[0] + tx
        new.pose.pose.position.y = mapped[1] + ty
        new.pose.pose.position.z = mapped[2] + tz

        # rotate orientation
        q_in = odom.pose.pose.orientation
        q_in_list = [q_in.x, q_in.y, q_in.z, q_in.w]
        q_map = tf_transformations.quaternion_multiply(
            [tq.x, tq.y, tq.z, tq.w], q_in_list)
        new.pose.pose.orientation.x = q_map[0]
        new.pose.pose.orientation.y = q_map[1]
        new.pose.pose.orientation.z = q_map[2]
        new.pose.pose.orientation.w = q_map[3]

        # copy covariance (no change in this simple transform approximation)
        new.pose.covariance = list(odom.pose.covariance)
        return new

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._occupancy = occupancy_from_msg(msg)

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan = msg

    def _scan_points_base(self, scan: Optional[LaserScan]) -> Optional[np.ndarray]:
        """スキャンの点 (base 座標)。スキャンか、base -> センサの TF がなければ None。"""
        if scan is None:
            return None
        try:
            t = self.tf_buffer.lookup_transform(
                self.get_parameter('verify_base_frame').value, scan.header.frame_id, Time()).transform
        except TransformException:
            return None
        sensor = (t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation))
        return scan_points_in_map(
            np.asarray(scan.ranges, dtype=float), scan.angle_min, scan.angle_increment, scan.range_min,
            scan.range_max, (0.0, 0.0, 0.0), sensor, self.get_parameter('verify_max_points').value)

    def _maybe_attempt(self, odom: Odometry) -> None:
        """GNSS の位置の周りの照合を、別のスレッドで始める (照合の間もスキャンと TF を受け続ける)。"""
        xy = (odom.pose.pose.position.x, odom.pose.pose.position.y)
        with self._lock:
            if self._busy or not self.attempts.should_attempt(xy):
                return
            self._busy = True
        msg, yaw = self._initialpose_msg_from_odom(odom)
        threading.Thread(target=self._attempt, args=(msg, yaw, self._scan), daemon=True).start()

    def _attempt(self, msg: PoseWithCovarianceStamped, yaw: float, scan: Optional[LaserScan]) -> None:
        try:
            gnss = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
            result = search_initial_pose(self._occupancy, self._scan_points_base(scan), gnss, self.verify_config)
            matched = result.reason == 'matched'
            with self._lock:
                if self.attempts.decided:
                    return
                publish_fallback = self.attempts.record(gnss[:2], matched)
                attempt = self.attempts.attempts
                if matched:
                    pose, stamp = self._propagated(result.pose, scan)
                    self._publish_initial_pose(self._pose_msg(pose, stamp, result.std_m, result.std_yaw_rad))
                elif publish_fallback:
                    msg.pose.covariance = covariance_6x6(result.std_m, result.std_yaw_rad)
                    self._publish_initial_pose(msg)
            log = self._events.info if matched else self._events.warn
            log('localization.initial_pose_verified', reason=result.reason, attempt=attempt,
                published=matched or publish_fallback,
                gnss_x=round(gnss[0], 3), gnss_y=round(gnss[1], 3), gnss_yaw=round(gnss[2], 3),
                x=round(result.pose[0], 3), y=round(result.pose[1], 3), yaw=round(result.pose[2], 3),
                ratio=round(result.ratio, 3), margin=round(result.margin, 3), std_m=result.std_m)
        finally:
            with self._lock:
                self._busy = False

    def _on_initialpose(self, msg: PoseWithCovarianceStamped) -> None:
        """外から与えられた初期姿勢に従い、GNSS による初期化をやめる。少し後に、その姿勢の周りを照合する。

        起動してから external_accept_distance_m 動いた後に来る初期姿勢 (走行中の自己位置監視の復旧など) には関わらない。
        """
        if (msg.header.stamp.sec, msg.header.stamp.nanosec) in self._unchecked_stamps:
            return
        moved = self._moved_since_start()
        if moved > self.get_parameter('external_accept_distance_m').value:
            return
        with self._lock:
            self.attempts.take_external()
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self._events.info('localization.initial_pose_external', x=round(msg.pose.pose.position.x, 3),
                          y=round(msg.pose.pose.position.y, 3), yaw=round(yaw, 3))
        self._cancel_external_check()
        self._external_timer = self.create_timer(
            self.get_parameter('external_check_delay_sec').value, self._on_external_timer)

    def _on_manual_as_given(self, msg: PoseWithCovarianceStamped) -> None:
        """照合しない手動の初期姿勢。GNSS による初期化と照合をやめ、与えられた姿勢のままにする。

        中継が送る /initialpose とどちらが先に届いても、照合しない。
        """
        self._unchecked_stamps.add((msg.header.stamp.sec, msg.header.stamp.nanosec))
        with self._lock:
            self.attempts.take_external()
            self._cancel_external_check()

    def _cancel_external_check(self) -> None:
        if self._external_timer is not None:
            self._external_timer.cancel()
            self.destroy_timer(self._external_timer)
            self._external_timer = None

    def _moved_since_start(self) -> float:
        """起動してから (最初にオドメトリを読めてから) 動いた距離。読めなければ 0。"""
        now = self._lookup_pose(self.get_parameter('verify_odom_frame').value, Time())
        if now is None:
            return 0.0
        if self._odom_at_start is None:
            self._odom_at_start = now[0]
        return math.hypot(now[0][0] - self._odom_at_start[0], now[0][1] - self._odom_at_start[1])

    def _on_external_timer(self) -> None:
        self._external_timer.cancel()
        threading.Thread(
            target=self._check_external, args=(self._scan, self._external_timer), daemon=True).start()

    def _check_external(self, scan: Optional[LaserScan], timer) -> None:
        """外から与えられた姿勢 (今の map -> base) の周りを狭く照合し、はっきり違えば合った姿勢へ直す。

        合わない・判定保留ときは、与えられた姿勢のままにする (GNSS で上書きしない)。
        照合の間に別の姿勢が与えられたら (timer が今のものでなければ)、直さない。
        """
        center = self._map_pose(scan)
        if center is None:
            self._events.warn('localization.initial_pose_external_checked', reason='no_tf')
            return
        cfg = dataclasses.replace(
            self.verify_config, search_range_m=self.get_parameter('external_search_range_m').value,
            search_yaw_rad=self.get_parameter('external_search_yaw_rad').value)
        result = search_initial_pose(self._occupancy, self._scan_points_base(scan), center, cfg)
        shift = math.hypot(result.pose[0] - center[0], result.pose[1] - center[1])
        turn = abs(wrap_angle(result.pose[2] - center[2]))
        corrected = result.reason == 'matched' and (
            shift > cfg.matched_std_m or turn > cfg.matched_std_yaw_rad)
        if corrected:
            pose, stamp = self._propagated(result.pose, scan)
            with self._lock:
                corrected = self._external_timer is timer
                if corrected:
                    self._publish_initial_pose(self._pose_msg(pose, stamp, result.std_m, result.std_yaw_rad))
        fields = {}
        gnss = self.latest_valid_odom
        if gnss is not None:
            fields['gnss_diff_m'] = round(math.hypot(
                gnss.pose.pose.position.x - result.pose[0], gnss.pose.pose.position.y - result.pose[1]), 3)
        log = self._events.info if result.reason == 'matched' else self._events.warn
        log('localization.initial_pose_external_checked', reason=result.reason, corrected=corrected,
            x=round(center[0], 3), y=round(center[1], 3), yaw=round(center[2], 3),
            shift_m=round(shift, 3), turn_rad=round(turn, 3), ratio=round(result.ratio, 3),
            margin=round(result.margin, 3), **fields)

    def _lookup_pose(self, parent: str, stamp) -> Optional[Tuple[Pose2, object]]:
        try:
            t = self.tf_buffer.lookup_transform(
                parent, self.get_parameter('verify_base_frame').value, stamp)
        except TransformException:
            return None
        pose = (t.transform.translation.x, t.transform.translation.y, yaw_from_quaternion(t.transform.rotation))
        return pose, t.header.stamp

    def _map_pose(self, scan: Optional[LaserScan]) -> Optional[Pose2]:
        """スキャンの時刻 (なければ最新) の map -> base。"""
        found = self._lookup_pose(self.map_frame, Time.from_msg(scan.header.stamp)) if scan else None
        found = found or self._lookup_pose(self.map_frame, Time())
        return found[0] if found else None

    def _propagated(self, pose: Pose2, scan: Optional[LaserScan]):
        """スキャンの時刻の姿勢を、オドメトリで最新の時刻へ進める。(姿勢, 時刻)。TF がなければそのまま。"""
        if scan is None:
            return pose, self.get_clock().now().to_msg()
        odom = self.get_parameter('verify_odom_frame').value
        at_scan = self._lookup_pose(odom, Time.from_msg(scan.header.stamp))
        now = self._lookup_pose(odom, Time())
        if at_scan is None or now is None:
            return pose, scan.header.stamp
        return propagate(pose, at_scan[0], now[0]), now[1]

    def _pose_msg(self, pose: Pose2, stamp, std_m: float, std_yaw_rad: float) -> PoseWithCovarianceStamped:
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = float(pose[0])
        msg.pose.pose.position.y = float(pose[1])
        msg.pose.pose.orientation = quaternion_from_yaw(float(pose[2]))
        msg.pose.covariance = covariance_6x6(std_m, std_yaw_rad)
        return msg

    def _publish_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """AMCL (/initialpose) と EKF (/set_pose) に同じ初期姿勢を送る。

        EKF の初期共分散は大きいため、EKF にも送らないと AMCL の初期値 (原点) に引かれる。
        """
        self._unchecked_stamps.add((msg.header.stamp.sec, msg.header.stamp.nanosec))
        self.initialpose_pub.publish(msg)
        if self.publish_set_pose:
            self.set_pose_pub.publish(msg)

    def _initialpose_msg_from_odom(self, odom: Odometry):
        """GNSS の位置と向き (なければ固定の向き) の初期姿勢。(メッセージ, 向き)。共分散は呼び出し側で入れる。"""
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame

        # position
        msg.pose.pose.position.x = odom.pose.pose.position.x
        msg.pose.pose.position.y = odom.pose.pose.position.y
        msg.pose.pose.position.z = odom.pose.pose.position.z

        # orientation: prefer heading contained in Odometry; if not available use fixed parameter when enabled
        q = odom.pose.pose.orientation
        yaw = None
        has_orientation = not (
            abs(q.x) < 1e-6 and abs(q.y) < 1e-6 and abs(q.z) < 1e-6 and abs(q.w - 1.0) < 1e-6
        )
        if has_orientation:
            try:
                yaw = tf_transformations.euler_from_quaternion([
                    q.x, q.y, q.z, q.w
                ])[2]
            except Exception:
                yaw = None
        if yaw is None and self.use_fixed_heading:
            yaw = float(self.fixed_heading)
        if yaw is None:
            yaw = 0.0

        msg.pose.pose.orientation = quaternion_from_yaw(
            yaw)
        return msg, yaw

    def publish_initialpose_from_odom(self, odom: Optional[Odometry]) -> None:
        if odom is None:
            self.get_logger().warn('No valid odometry available for initialpose')
            return
        msg, yaw = self._initialpose_msg_from_odom(odom)

        # If operator requested overriding the full pose covariance via parameter,
        # use that 6x6 (36-element row-major) array directly.
        if getattr(self, 'override_pose_covariance', False):
            try:
                if self.pose_covariance and len(self.pose_covariance) == 36:
                    msg.pose.covariance = [float(v)
                                           for v in self.pose_covariance]
                    self._publish_initial_pose(msg)
                    self.get_logger().info(
                        'Published initialpose using parameter override for pose_covariance')
                    self.get_logger().info(
                        f'Initialpose covariance: {msg.pose.covariance}')
                    return
                else:
                    self.get_logger().warn(
                        'override_pose_covariance is True but pose_covariance param length != 36; ignoring override')
            except Exception:
                self.get_logger().warn(
                    'Error applying pose_covariance override; ignoring and falling back to odom covariance')

        # covariance mapping: odom.pose.covariance (6x6 row-major) -> pose.covariance (6x6)
        cov = list(odom.pose.covariance) if odom.pose.covariance is not None and len(
            odom.pose.covariance) == 36 else [0.0]*36
        # scale position variances (diagonal elements only)
        cov[0] = cov[0] * self.covariance_scale      # x variance
        cov[7] = cov[7] * self.covariance_scale      # y variance
        cov[14] = cov[14] * self.covariance_scale    # z variance

        # orientation covariance override from parameter: roll_var, pitch_var, yaw_var
        roll_var, pitch_var, yaw_var = (float(v) for v in (
            self.orientation_covariance or [9999.0, 9999.0, 9999.0]))

        # Compose final 6x6 covariance
        final_cov = [0.0] * 36
        # position block
        final_cov[0] = cov[0]
        final_cov[1] = cov[1]
        final_cov[2] = cov[2]
        final_cov[6] = cov[6]
        final_cov[7] = cov[7]
        final_cov[8] = cov[8]
        final_cov[12] = cov[12] if len(cov) > 12 else 0.0
        final_cov[13] = cov[13] if len(cov) > 13 else 0.0
        final_cov[14] = cov[14] if len(cov) > 14 else 0.0

        # orientation block (rows/cols 3..5)
        final_cov[21] = roll_var
        final_cov[28] = pitch_var
        final_cov[35] = yaw_var

        msg.pose.covariance = final_cov

        self._publish_initial_pose(msg)
        self.get_logger().info(
            f'Published initialpose at ({msg.pose.pose.position.x:.3f}, {msg.pose.pose.position.y:.3f}), yaw={yaw:.3f}')
        self.get_logger().info(
            f'Initialpose covariance: {msg.pose.covariance}')

    # ---------------- service handlers ----------------
    def handle_reinit(self, request, response):
        # Service to request re-initialization: reset internal state so the
        # node can re-process incoming odometry samples. Per request,
        # this service only resets state and always returns success=True.
        self.get_logger().info('Reinitialize request received; resetting internal state')

        # Reset processing state; do not attempt an immediate publish here.
        self.state.reset()
        with self._lock:
            self.attempts.reset()
        # Clear stored latest odom so re-processing starts fresh
        self.latest_valid_odom = None

        response.success = True
        response.message = 'Reinitialization requested'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = GNSSAMCLInitializer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
