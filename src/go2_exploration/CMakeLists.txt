cmake_minimum_required(VERSION 3.8)
project(go2_exploration)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/frontier_explorer.py scripts/indoor_sim.py scripts/run_sim.py
  scripts/guarded_velocity_bridge.py scripts/dual_agent.py scripts/dual_hub.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES scripts/frontiers.py scripts/dual_core.py scripts/dual_permit.py DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(dual_field test/test_dual_field.py)
  ament_add_pytest_test(dual_ros_smoke test/test_dual_ros_smoke.py TIMEOUT 90)
  ament_add_pytest_test(frontiers test/test_frontiers.py)
  # Both bridge tests reserve DDS domain 84. Serialize across colcon/CTest.
  ament_add_pytest_test(dual_probe_ros test/test_dual_probe_ros.py TIMEOUT 60)
  ament_add_pytest_test(velocity_bridge test/test_velocity_bridge.py)
  set_tests_properties(velocity_bridge dual_probe_ros PROPERTIES RESOURCE_LOCK go2_loopback_84)
endif()
ament_package()
