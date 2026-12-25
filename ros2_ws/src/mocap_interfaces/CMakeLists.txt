cmake_minimum_required(VERSION 3.8)
project(mocap_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArenaMetrics.msg"
  "msg/Blob.msg"
  "msg/BlobArray.msg"
  "srv/CalibrationFile.srv"
  "srv/CollectCalibration.srv"
  "srv/ExportMetrics.srv"
  "srv/RunBundleAdjustment.srv"
  "srv/RunExtrinsicCalibration.srv"
  "srv/UpdateReference.srv"
  DEPENDENCIES geometry_msgs std_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
