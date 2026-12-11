cmake_minimum_required(VERSION 3.5)
project(mg_waypoint_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch behavior_trees rviz config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/waypoint_sequencer_node.py
  scripts/waypoint_editor_node.py
  scripts/migrate_waypoints.py
  scripts/validate_waypoints.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_fsm_transitions test/test_fsm_transitions.py)
  ament_add_pytest_test(test_navigator test/test_navigator.py)
  ament_add_pytest_test(test_distance_meter test/test_distance_meter.py)
  ament_add_pytest_test(test_waypoints_loader test/test_waypoints_loader.py)
  ament_add_pytest_test(test_map_check test/test_map_check.py)
  ament_add_pytest_test(test_activity test/test_activity.py)
  ament_add_pytest_test(test_activity_sources test/test_activity_sources.py)
  ament_add_pytest_test(test_bt_recovery_names test/test_bt_recovery_names.py)
endif()

ament_package()
