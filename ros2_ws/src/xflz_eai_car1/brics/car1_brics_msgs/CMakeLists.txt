cmake_minimum_required(VERSION 3.8)
project(car1_brics_msgs)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/OcrLine.msg"
  "msg/OcrResult.msg"
  "msg/WarehouseMap.msg"
  "msg/MissionState.msg"
  "msg/CubeDetection.msg"
  "msg/ObbDetection.msg"
  "srv/VlmInfer.srv"
  "srv/OcrInfer.srv"
  "srv/CubeDetect.srv"
  "srv/ItemObbInfer.srv"
  DEPENDENCIES std_msgs sensor_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
