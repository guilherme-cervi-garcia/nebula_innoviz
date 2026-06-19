cmake_minimum_required(VERSION 3.14)
project(nebula_innoviz)

find_package(ament_cmake REQUIRED)
find_package(nebula_innoviz_common REQUIRED)
find_package(nebula_core_common REQUIRED)
find_package(nebula_core_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)

# ── InnovizAPI ────────────────────────────────────────────────────────────────
set(INNOVIZ_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/innoviz_api/lib/linux_x86)
set(INNOVIZ_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/innoviz_api/include)

add_library(innoviz_api SHARED IMPORTED)
set_target_properties(innoviz_api PROPERTIES
  IMPORTED_LOCATION ${INNOVIZ_LIB_DIR}/libinnovizApi.so
  INTERFACE_INCLUDE_DIRECTORIES ${INNOVIZ_INCLUDE_DIR}
)

add_library(pcap SHARED IMPORTED)
set_target_properties(pcap PROPERTIES
  IMPORTED_LOCATION ${INNOVIZ_LIB_DIR}/libpcap.so.1
)

# ── Composable node library ───────────────────────────────────────────────────
add_library(${PROJECT_NAME} SHARED
  src/innoviz_ros_wrapper.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${INNOVIZ_INCLUDE_DIR}
)

target_link_libraries(${PROJECT_NAME}
  innoviz_api
  pcap
)

ament_target_dependencies(${PROJECT_NAME}
  nebula_innoviz_common
  nebula_core_common
  nebula_core_ros
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  diagnostic_updater
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "nebula::ros::InnovizRosWrapper"
  EXECUTABLE innoviz_ros_wrapper
)

# ── Install ───────────────────────────────────────────────────────────────────
install(TARGETS ${PROJECT_NAME} innoviz_ros_wrapper
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

ament_package()
