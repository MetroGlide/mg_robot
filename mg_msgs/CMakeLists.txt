cmake_minimum_required(VERSION 3.5)
project(mg_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PauseRequest.msg"
  "msg/WaypointInfo.msg"
  "msg/SequencerStatus.msg"
  "msg/NavigationActivity.msg"
  "msg/ActivityLamp.msg"
  "msg/ActivityLampTable.msg"
  "msg/PathCandidateCheck.msg"
  "msg/WaypointList.msg"
  "msg/PoseGraphDiff.msg"
  "msg/LoadedMaps.msg"
  "srv/ResetSimRobotPose.srv"
  "srv/StartSequence.srv"
  "srv/TriggerSequence.srv"
  "srv/LoadMaps.srv"
  "srv/SendGoal.srv"
  "srv/GetPoseGraph.srv"
  "srv/SetNavigationMode.srv"
  "srv/SetSpeedLimit.srv"
  "srv/AmclReseed.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
