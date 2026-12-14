cmake_minimum_required(VERSION 3.15)
project(car1_rknn_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(car1_brics_msgs REQUIRED)

# --- vendored SDKs ---
set(RKNNRT_DIR  ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/rknnrt)
set(RKLLMRT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/rkllmrt)

set(LIBRKNNRT  ${RKNNRT_DIR}/lib/librknnrt.so)
set(LIBRKLLMRT ${RKLLMRT_DIR}/lib/librkllmrt.so)

# --- VLM classifier node ---
add_executable(vlm_node
  src/vlm_main.cpp
  src/vlm_node.cpp
  src/image_enc.cc
)

target_include_directories(vlm_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/car1_rknn_perception
  ${RKNNRT_DIR}/include
  ${RKLLMRT_DIR}/include
)

ament_target_dependencies(vlm_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  car1_brics_msgs
)

target_link_libraries(vlm_node
  ${OpenCV_LIBS}
  ${LIBRKNNRT}
  ${LIBRKLLMRT}
)

# RKLLM 内部符号可能与其它库冲突,version script 会隐藏所有本地符号。
# ROS 节点的 main 是 C++ 入口,由动态链接器直接调用,不受影响。
set_target_properties(vlm_node PROPERTIES
  LINK_FLAGS "-Wl,--no-undefined,--version-script,${CMAKE_SOURCE_DIR}/c_export.map"
  BUILD_RPATH   "$ORIGIN/../lib/${PROJECT_NAME}"
  INSTALL_RPATH "$ORIGIN/../lib/${PROJECT_NAME}"
)

# --- OCR node (PPOCR-System: det + rec) ---
set(PPOCR_SRCS
  src/ppocr/ppocr_ocr.cpp
  src/ppocr/postprocess.cc
  src/ppocr/clipper.cc
)

add_executable(ocr_node
  src/ocr_main.cpp
  src/ocr_node.cpp
  ${PPOCR_SRCS}
)

target_include_directories(ocr_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/car1_rknn_perception
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/src/ppocr
  ${RKNNRT_DIR}/include
)

ament_target_dependencies(ocr_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  car1_brics_msgs
)

target_link_libraries(ocr_node
  ${OpenCV_LIBS}
  ${LIBRKNNRT}
)

set_target_properties(ocr_node PROPERTIES
  BUILD_RPATH   "$ORIGIN/../lib/${PROJECT_NAME}"
  INSTALL_RPATH "$ORIGIN/../lib/${PROJECT_NAME}"
)

# --- imgenc standalone (可选,方便单独测编码器) ---
add_executable(imgenc_test
  src/image_enc.cc
  src/img_encoder.cpp
)
target_include_directories(imgenc_test PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include/car1_rknn_perception
  ${RKNNRT_DIR}/include
)
target_link_libraries(imgenc_test
  ${OpenCV_LIBS}
  ${LIBRKNNRT}
)

# --- install ---
install(TARGETS vlm_node imgenc_test ocr_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  ${LIBRKNNRT}
  ${LIBRKLLMRT}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
