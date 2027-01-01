cmake_minimum_required(VERSION 3.10)
project(sensor-bridge)

set(CMAKE_CXX_STANDARD 17)

# Gazebo
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

# ROS2
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Threads REQUIRED)
# OpenCV
find_package(OpenCV REQUIRED COMPONENTS
    core
    imgproc
    highgui
    video
    tracking
)
set(MAVLINK_DIR "" CACHE PATH "MAVLink c_library_v2 root containing ardupilotmega/mavlink.h")

if(NOT MAVLINK_DIR)
  include(FetchContent)
  FetchContent_Declare(mavlink_headers GIT_REPOSITORY https://github.com/mavlink/c_library_v2.git GIT_TAG master GIT_SHALLOW TRUE)
  # Header-only repository: do not try to build it as a CMake project.
  FetchContent_GetProperties(mavlink_headers)
  if(NOT mavlink_headers_POPULATED)
    FetchContent_Populate(mavlink_headers)
  endif()
  set(MAVLINK_DIR "${mavlink_headers_SOURCE_DIR}")
endif()
if(NOT EXISTS "${MAVLINK_DIR}/ardupilotmega/mavlink.h")
  message(FATAL_ERROR "MAVLINK_DIR must contain ardupilotmega/mavlink.h")
endif()

#==============================
# Sensor bridge
#==============================

add_executable(sensors src/gz_ros_cam.cpp)
ament_target_dependencies(sensors
    rclcpp
    sensor_msgs
    cv_bridge
)

target_include_directories(sensors PUBLIC
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(sensors
    gz-transport13::core
    gz-msgs10::core
)

# ----------------------
# Target Tracker
# ----------------------

add_executable(target_tracker
    src/target_tracker.cpp
)

ament_target_dependencies(target_tracker
    rclcpp
    sensor_msgs
    geometry_msgs
    std_msgs
    cv_bridge
)

target_include_directories(target_tracker PRIVATE
    include
    ${OpenCV_INCLUDE_DIRS}
)

target_include_directories(target_tracker SYSTEM PRIVATE
    ${MAVLINK_DIR}
)

target_link_libraries(target_tracker
    ${OpenCV_LIBS}
    Threads::Threads
)

target_compile_options(target_tracker PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

install(TARGETS target_tracker
    DESTINATION lib/${PROJECT_NAME}
)

#-----------------------
install(TARGETS
    sensors 
    target_tracker
    DESTINATION lib/${PROJECT_NAME}
)
ament_package()
