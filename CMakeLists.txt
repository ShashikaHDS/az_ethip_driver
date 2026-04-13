cmake_minimum_required(VERSION 3.8)
project(az_ethip_driver)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/MoveAbsolute.srv"
  "srv/MoveIncremental.srv"
  "srv/MoveVelocity.srv"
  "srv/GetStatus.srv"
)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  az_ethip_driver/azd_kep_node.py
  scripts/test_ethip_connection.py
  scripts/keyboard_control.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY az_ethip_driver/ DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}"
  PATTERN "*.pyc" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)
ament_package()
