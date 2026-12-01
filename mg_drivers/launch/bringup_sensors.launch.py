#!/usr/bin/env python3

import os
import launch

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from mg_utils.launch_argument import LaunchArgumentCreator


def generate_launch_description():
    launch_argument_creator = LaunchArgumentCreator()

    # Launch arguments
    # true のとき、ドライバのプロセスが終了したら起動し直す (機器が繋がるまで繰り返す)
    respawn_drivers_arg = launch_argument_creator.create(
        "respawn_drivers", default="true")

    use_odom_arg = launch_argument_creator.create(
        "use_odom", default="true")
    odom_port_arg = launch_argument_creator.create(
        "odom_port", default="/dev/ttyRobot-odom")
    # true のとき、生のオドメトリを /odom/raw に出し、wheel_odom_corrector_node が補正して /odom に出す
    use_odom_corrector_arg = launch_argument_creator.create(
        "use_odom_corrector", default="false")

    use_lidar_arg = launch_argument_creator.create(
        "use_lidar", default="true")
    top_rplidar_port_arg = launch_argument_creator.create(
        "top_rplidar_port", default="/dev/ttyRobot-toplidar"
    )

    use_gps_arg = launch_argument_creator.create(
        "use_gps", default="true")
    gps_port_arg = launch_argument_creator.create(
        "gps_port", default="/dev/ttyRobot-gps")
    use_ubx_protocol_arg = launch_argument_creator.create(
        "use_ubx_protocol", default="true")

    use_rs_d435i_arg = launch_argument_creator.create(
        "use_rs_d435i", default="true")
    use_rs_d435_arg = launch_argument_creator.create(
        "use_rs_d435", default="false")
    use_rs_imu_arg = launch_argument_creator.create(
        "use_rs_imu", default="true")
    # 深度をカラーへ位置合わせした画像 (aligned_depth_to_color)。使うノードがないため既定では無効
    use_rs_align_depth_arg = launch_argument_creator.create(
        "use_rs_align_depth", default="false")
    # カラー画像の <幅>x<高さ>x<fps>。カラーは目視の確認用で処理に使わないため、低い解像度にする
    rs_color_profile_arg = launch_argument_creator.create(
        "rs_color_profile", default="640x360x6")
    # 深度モジュールの設定 (解像度・プリセット・投光など)。rs_launch.py の config_file に渡す。
    # 書き方と選べる項目は doc/realsense.md
    rs_config_file_arg = launch_argument_creator.create(
        "rs_config_file",
        default=os.path.join(
            get_package_share_directory("mg_drivers"), "params", "rs_d435i_depth.yaml"))
    # 深度の対応づけの詳細設定 (advanced mode) の JSON。'' で使わない
    rs_json_file_arg = launch_argument_creator.create(
        "rs_json_file", default="''")
    # 左右の赤外画像を出す (ステレオの評価の記録用。tools/scripts/record.sh -m d)
    rs_enable_infra_arg = launch_argument_creator.create(
        "rs_enable_infra", default="false")

    pkg_name = "mg_drivers"
    pkg_share = get_package_share_directory(pkg_name)

    # Launch action group with ifconditions
    sensors_group = launch.actions.GroupAction(
        [
            # Wheel odometry
            Node(
                package=pkg_name,
                executable="wheel_odometry_node",
                name="wheel_odometry_node",
                output="screen",
                respawn=respawn_drivers_arg.launch_config,
                respawn_delay=2.0,
                parameters=[{
                    "odometry.device_name": odom_port_arg.launch_config,

                    "odometry.frame_id": "odom",
                    "odometry.child_frame_id": "base_footprint",
                    "odometry.publish_rate": 20,
                    "odometry.publish_tf": False,

                    "odometry.inv_x": True,
                    "odometry.inv_y": True,
                    "odometry.inv_th": False,

                    "odometry.covariance_x": 10.0,
                    "odometry.covariance_y": 10.0,
                    "odometry.covariance_yaw": 0.4,

                    "odometry.covariance_vx": 0.5,
                    "odometry.covariance_vyaw": 0.78,

                    "odometry.always_publish": False,
                    "odometry.error_recovery_count": 4,
                }],
                remappings=[
                    ("odom", IfElseSubstitution(
                        use_odom_corrector_arg.launch_config, "odom/raw", "odom")),
                ],
                condition=launch.conditions.IfCondition(
                    use_odom_arg.launch_config),
            ),

            # RPLidar top
            Node(
                package="rplidar_ros",
                executable="rplidar_node",
                name="top_rplidar_node",
                output="screen",
                respawn=respawn_drivers_arg.launch_config,
                respawn_delay=2.0,
                parameters=[{
                    "serial_port": top_rplidar_port_arg.launch_config,
                    "serial_baudrate": 1000000,
                    # "frame_id": "top_lidar_link",
                    "frame_id": "top_lrf_link",
                    "inverted": False,
                    "angle_compensate": True,
                }],
                remappings=[("scan", "scan_top_lidar")],
                condition=launch.conditions.IfCondition(
                    use_lidar_arg.launch_config),
            ),

            # GNSS
            # if use nmea protocol
            Node(
                package="nmea_navsat_driver",
                executable="nmea_topic_serial_reader",
                name="gps_driver",
                output="screen",
                respawn=respawn_drivers_arg.launch_config,
                respawn_delay=2.0,
                parameters=[{
                    "port": gps_port_arg.launch_config,
                    "baud": 38400,
                    "frame_id": "gps_link",
                }],
                condition=launch.conditions.IfCondition(
                    launch.substitutions.AndSubstitution(
                        use_gps_arg.launch_config,
                        launch.substitutions.NotSubstitution(
                            use_ubx_protocol_arg.launch_config),
                    )
                ),
            ),
            # if use ubx protocol
            Node(
                package="ublox_gps",
                executable="ublox_gps_node",
                name="ublox_gps_node",
                output="screen",
                respawn=respawn_drivers_arg.launch_config,
                respawn_delay=2.0,
                parameters=[{
                    "device": gps_port_arg.launch_config,
                    "frame_id": "gps_link",
                },
                    os.path.join(pkg_share, "params", "ublox_ubx_gps.yaml"),
                ],
                remappings=[("/fix", "/gps/fix")],
                condition=launch.conditions.IfCondition(
                    launch.substitutions.AndSubstitution(
                        use_gps_arg.launch_config,
                        use_ubx_protocol_arg.launch_config,
                    )
                ),
            ),
            # 測位の品質 (RTK が Fixed か) の診断。navpvt は UBX プロトコルのときだけ出る
            Node(
                package="mg_drivers",
                executable="gnss_diagnostics_node.py",
                name="gnss_diagnostics_node",
                output="screen",
                condition=launch.conditions.IfCondition(
                    launch.substitutions.AndSubstitution(
                        use_gps_arg.launch_config,
                        use_ubx_protocol_arg.launch_config,
                    )
                ),
            ),

            # RealSense D435i
            launch.actions.IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    get_package_share_directory(
                        "realsense2_camera") + "/launch/rs_launch.py"
                ),
                launch_arguments={
                    "serial_no": "",
                    "align_depth.enable": use_rs_align_depth_arg.launch_config,
                    "pointcloud.enable": "true",

                    "enable_gyro": use_rs_imu_arg.launch_config,
                    "enable_accel": use_rs_imu_arg.launch_config,
                    "unite_imu_method": "1",

                    "rgb_camera.color_profile": rs_color_profile_arg.launch_config,
                    "publish_tf": "false",

                    "config_file": rs_config_file_arg.launch_config,
                    "json_file_path": rs_json_file_arg.launch_config,
                    "enable_infra1": rs_enable_infra_arg.launch_config,
                    "enable_infra2": rs_enable_infra_arg.launch_config,

                }.items(),
                condition=launch.conditions.IfCondition(
                    use_rs_d435i_arg.launch_config),
            ),
        ],
    )

    return LaunchDescription(
        [
            *launch_argument_creator.get_created_declare_launch_args(),
            sensors_group,
        ]
    )
