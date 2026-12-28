cmake_minimum_required(VERSION 3.25)
project(srf_ros2_bridge VERSION 0.0.1 LANGUAGES CXX)

# SRF와 ROS 2를 잇는 브리지. srf 최상위 빌드에는 들어가지 않는다 (ROS가 있는 환경에서만 이 패키지를 빌드한다).
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs QUIET)  # 있으면 FollowJointTrajectory 액션을 잇는다
find_package(nav2_msgs QUIET)  # 있으면 NavigateToPose 액션을 잇는다

# srf repos: from the parent project, a checkout next to this repo, or — when neither is there — GitHub,
# fetched once on the first configure (SRF_GIT_TAG). srf_add_repo(<repo> <checkout dir variable> <binary dir>)
set(SRF_GIT_TAG "main" CACHE STRING "branch or tag of the srf repos to fetch when there is no checkout")
include(FetchContent)
function(srf_add_repo repo dir_var binary_dir)
  if(EXISTS "${${dir_var}}/CMakeLists.txt")
    add_subdirectory(${${dir_var}} ${binary_dir})
  else()
    string(REPLACE "-" "_" name "${repo}")
    FetchContent_Declare(${name} GIT_REPOSITORY https://github.com/dooboostore-robotics/${repo}.git GIT_TAG ${SRF_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(${name})
  endif()
endfunction()

set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  srf_add_repo(srf-engine SRF_ENGINE_DIR srf_engine)
endif()
get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)

set(SRF_ROS2_MSG_TARGETS
  rclcpp::rclcpp
  ${builtin_interfaces_TARGETS}
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
  ${std_srvs_TARGETS}
  rclcpp_action::rclcpp_action)

# 헤더(ros2_bridge.hpp)는 rclcpp를 포함하지 않는다. ROS는 링크할 때만 붙는다.
add_library(srf_ros2_bridge STATIC src/ros2_bridge.cpp)
add_library(ros2_bridge_srf::ros2_bridge_srf ALIAS srf_ros2_bridge)
target_include_directories(srf_ros2_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(srf_ros2_bridge PUBLIC srf_engine::srf_engine ${SRF_ROS2_MSG_TARGETS})
target_compile_options(srf_ros2_bridge PRIVATE -Wall -Wextra)
if(control_msgs_FOUND)
  target_link_libraries(srf_ros2_bridge PUBLIC ${control_msgs_TARGETS})
  target_compile_definitions(srf_ros2_bridge PUBLIC SRF_ROS2_HAS_CONTROL=1)
else()
  message(STATUS "srf_ros2_bridge: control_msgs 없음 — FollowJointTrajectory 없이 빌드")
endif()
if(nav2_msgs_FOUND)
  # The srf side of NavigateToPose (srf_nav/msgs.hpp and its wire codec) is in srf-nav.
  if(NOT TARGET srf_nav::srf_nav)
    set(SRF_NAV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-nav" CACHE PATH "srf-nav checkout (fetched from GitHub when missing)")
    srf_add_repo(srf-nav SRF_NAV_DIR srf_nav)
  endif()
  target_link_libraries(srf_ros2_bridge PUBLIC srf_nav::srf_nav ${nav2_msgs_TARGETS})
  target_compile_definitions(srf_ros2_bridge PUBLIC SRF_ROS2_HAS_NAV2=1)
  message(STATUS "srf_ros2_bridge: nav2_msgs 있음 — NavigateToPose 액션을 잇는다")
else()
  message(STATUS "srf_ros2_bridge: nav2_msgs 없음 — 액션 잇기 없이 빌드")
endif()

# 독립 프로세스 모드: SRF 로봇에 피어로 붙고 ROS 2와 잇는다.
add_executable(srf_ros2_bridge_node src/bridge_node.cpp)
target_link_libraries(srf_ros2_bridge_node PRIVATE srf_ros2_bridge)

# srf bag(MCAP, SRF 인코딩) → ROS 2 bag(CDR) 변환기. rosbag2_cpp 가 있을 때만.
find_package(rosbag2_cpp QUIET)
if(rosbag2_cpp_FOUND)
  # srf::bag lives in the srf repo (default: next to this repo)
  set(SRF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf" CACHE PATH "srf checkout for srf::bag (fetched from GitHub when missing)")
  if(NOT TARGET srf::bag)
    set(SRF_BUILD_TOOLS OFF)
    srf_add_repo(srf SRF_DIR srf_bag)
  endif()
  add_executable(srf_bag_to_ros2 src/bag_to_ros2.cpp)
  target_include_directories(srf_bag_to_ros2 PRIVATE src)
  target_link_libraries(srf_bag_to_ros2 PRIVATE srf_ros2_bridge srf::bag rosbag2_cpp::rosbag2_cpp)
  install(TARGETS srf_bag_to_ros2 DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "srf_ros2_bridge: rosbag2_cpp 없음 — srf_bag_to_ros2 없이 빌드")
endif()

install(TARGETS srf_ros2_bridge_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # srf 테스트 프레임워크(test_framework.hpp + test_main.cpp)를 그대로 쓴다.
  add_executable(srf_ros2_bridge_test test/test_ros2_bridge.cpp ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_ros2_bridge_test PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(srf_ros2_bridge_test PRIVATE srf_ros2_bridge)
  add_test(NAME srf_ros2_bridge_test COMMAND srf_ros2_bridge_test)
  # 이 컴퓨터에 떠 있는 ROS 2 에 시험 메시지를 내지 않게: 따로 쓰는 도메인, 이 컴퓨터 안에서만
  set_tests_properties(srf_ros2_bridge_test PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=77;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_package()
