cmake_minimum_required(VERSION 3.8)
project(rover_description)

find_package(ament_cmake REQUIRED)

# install resource directories
install(DIRECTORY
  urdf
  launch
  rviz
  config
  worlds
  DESTINATION share/${PROJECT_NAME}
)

# install executable python scripts
install(PROGRAMS
  scripts/arm_pose_preview.py
  scripts/sim_drive_bridge.py
  scripts/sim_sensor_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_camera_urdf test/test_camera_urdf.py)
endif()

ament_package()
