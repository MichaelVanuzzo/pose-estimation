cmake_minimum_required(VERSION 3.8)
project(xsens_mvn_driver)

# Compile as C++14
#add_compile_options(-std=c++14)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set (CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH};${CMAKE_CURRENT_SOURCE_DIR}/cmake")


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(Xsens REQUIRED)


set(msg_files
  "msg/AngularSegment.msg"
  "msg/AngularSegmentKinematics.msg"
  "msg/CenterOfMass.msg"
  "msg/CharacterMetadata.msg"
  "msg/JointAngle.msg"
  "msg/JointAngles.msg"
  "msg/LinearSegment.msg"
  "msg/LinearSegmentKinematics.msg"
  "msg/Tracker.msg"
  "msg/TrackerKinematics.msg"
  "msg/VirtualMarker.msg"
  "msg/VirtualMarkerSet.msg"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs geometry_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)

add_executable(${PROJECT_NAME}_node
  src/main.cpp
  src/Driver.cpp
  src/AngularSegmentKinematicsDatagram.cpp
  src/CenterOfMassDatagram.cpp
  src/Datagram.cpp
#  src/EulerDatagram.cpp #removed because it is not used and with poorly written APIs (EULER_COMMENT)
  src/JointAnglesDatagram.cpp
  src/LinearSegmentKinematicsDatagram.cpp
  src/MetaDatagram.cpp
  src/ParserManager.cpp
  src/PositionDatagram.cpp
  src/QuaternionDatagram.cpp
  src/ScaleDatagram.cpp
  src/Streamer.cpp
  src/TimeCodeDatagram.cpp
  src/TrackerKinematicsDatagram.cpp
  src/UdpServer.cpp
)

# Rename C++ executable without prefix The above recommended prefix causes long
# target names, the following renames the target back to the shorter version for
# ease of user use e.g. "rosrun someones_pkg node" instead of "rosrun
# someones_pkg someones_pkg_node"
set_target_properties(${PROJECT_NAME}_node
                      PROPERTIES OUTPUT_NAME
                      ${PROJECT_NAME}
                      PREFIX
                      "")

target_include_directories(${PROJECT_NAME}_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${Xsens_INCLUDE_DIRS})

target_link_libraries(${PROJECT_NAME}_node
  ${Xsens_LIBRARIES})


ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${PROJECT_NAME}_node "${cpp_typesupport_target}")

install(TARGETS
  ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
