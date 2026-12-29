cmake_minimum_required(VERSION 3.5)
project(dcdc_usb_interfaces)

#############################################
# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

#############################################
# Interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DcdcUsbStatus.msg"
  "msg/ShutdownStatus.msg"
  "srv/SetOutputVoltage.srv"
  DEPENDENCIES std_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
