#pragma once

// SRF 메시지 ↔ ROS 2 메시지 필드 변환. 양방향 모두 convert(from, to) 한 이름으로 둔다.
// 템플릿(vector)이 원소 변환을 찾을 수 있도록 원소 변환을 먼저 선언하고 템플릿을 그 뒤에 둔다.

#include <cmath>
#include <cstdint>
#include <type_traits>
#include <vector>

#include <builtin_interfaces/msg/duration.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#ifdef SRF_ROS2_HAS_CONTROL
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include "srf_engine/msgs/control_msgs.hpp"
#endif
#ifdef SRF_ROS2_HAS_NAV2
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include "srf_nav/codecs.hpp"
#include "srf_nav/msgs.hpp"
#endif
#include <tf2_msgs/msg/tf_message.hpp>

#include "srf_engine/msgs.hpp"

namespace ros2_bridge_srf::detail {

namespace rm = ::geometry_msgs::msg;

// ---- 시간: SRF는 double 초, ROS 2는 {sec, nanosec} ----
inline builtin_interfaces::msg::Time to_ros_time(double seconds) {
  builtin_interfaces::msg::Time time;
  const double whole = std::floor(seconds);
  auto nanosec = static_cast<std::int64_t>(std::llround((seconds - whole) * 1e9));
  auto sec = static_cast<std::int64_t>(whole);
  if (nanosec >= 1000000000) {
    nanosec -= 1000000000;
    ++sec;
  }
  time.sec = static_cast<std::int32_t>(sec);
  time.nanosec = static_cast<std::uint32_t>(nanosec);
  return time;
}

inline double from_ros_time(const builtin_interfaces::msg::Time& time) {
  return static_cast<double>(time.sec) + static_cast<double>(time.nanosec) * 1e-9;
}

inline builtin_interfaces::msg::Duration to_ros_duration(double seconds) {
  const auto time = to_ros_time(seconds);
  builtin_interfaces::msg::Duration duration;
  duration.sec = time.sec;
  duration.nanosec = time.nanosec;
  return duration;
}
inline double from_ros_duration(const builtin_interfaces::msg::Duration& d) {
  return static_cast<double>(d.sec) + static_cast<double>(d.nanosec) * 1e-9;
}

// ---- 원소 변환 선언 (정의는 아래) ----
void convert(const srf_engine::msgs::Header& in, std_msgs::msg::Header& out);
void convert(const std_msgs::msg::Header& in, srf_engine::msgs::Header& out);
void convert(const srf_engine::msgs::Vector3& in, rm::Vector3& out);
void convert(const rm::Vector3& in, srf_engine::msgs::Vector3& out);
void convert(const srf_engine::msgs::Point& in, rm::Point& out);
void convert(const rm::Point& in, srf_engine::msgs::Point& out);
void convert(const srf_engine::msgs::Quaternion& in, rm::Quaternion& out);
void convert(const rm::Quaternion& in, srf_engine::msgs::Quaternion& out);
void convert(const srf_engine::msgs::Pose& in, rm::Pose& out);
void convert(const rm::Pose& in, srf_engine::msgs::Pose& out);
void convert(const srf_engine::msgs::Twist& in, rm::Twist& out);
void convert(const rm::Twist& in, srf_engine::msgs::Twist& out);
void convert(const srf_engine::msgs::TransformStamped& in, rm::TransformStamped& out);
void convert(const rm::TransformStamped& in, srf_engine::msgs::TransformStamped& out);
void convert(const srf_engine::msgs::PoseStamped& in, rm::PoseStamped& out);
void convert(const rm::PoseStamped& in, srf_engine::msgs::PoseStamped& out);

// 같은 타입(숫자, 문자열, 고정 배열)은 그대로 복사한다.
template <class T>
void convert(const T& in, T& out) {
  out = in;
}

// 원소 타입이 다른 vector는 원소마다 변환한다 (같은 타입은 위 복사가 맡는다).
template <class A, class B>
  requires(!std::is_same_v<A, B>)
void convert(const std::vector<A>& in, std::vector<B>& out) {
  out.resize(in.size());
  for (std::size_t i = 0; i < in.size(); ++i) {
    convert(in[i], out[i]);
  }
}

// ---- 정의 ----
inline void convert(const srf_engine::msgs::Header& in, std_msgs::msg::Header& out) {
  out.stamp = to_ros_time(in.stamp);
  out.frame_id = in.frame_id;
}
inline void convert(const std_msgs::msg::Header& in, srf_engine::msgs::Header& out) {
  out.stamp = from_ros_time(in.stamp);
  out.frame_id = in.frame_id;
}
inline void convert(const srf_engine::msgs::Vector3& in, rm::Vector3& out) {
  out.x = in.x;
  out.y = in.y;
  out.z = in.z;
}
inline void convert(const rm::Vector3& in, srf_engine::msgs::Vector3& out) { out = {in.x, in.y, in.z}; }
inline void convert(const srf_engine::msgs::Point& in, rm::Point& out) {
  out.x = in.x;
  out.y = in.y;
  out.z = in.z;
}
inline void convert(const rm::Point& in, srf_engine::msgs::Point& out) { out = {in.x, in.y, in.z}; }
inline void convert(const srf_engine::msgs::Quaternion& in, rm::Quaternion& out) {
  out.x = in.x;
  out.y = in.y;
  out.z = in.z;
  out.w = in.w;
}
inline void convert(const rm::Quaternion& in, srf_engine::msgs::Quaternion& out) { out = {in.x, in.y, in.z, in.w}; }
inline void convert(const srf_engine::msgs::Pose& in, rm::Pose& out) {
  convert(in.position, out.position);
  convert(in.orientation, out.orientation);
}
inline void convert(const rm::Pose& in, srf_engine::msgs::Pose& out) {
  convert(in.position, out.position);
  convert(in.orientation, out.orientation);
}
inline void convert(const srf_engine::msgs::Twist& in, rm::Twist& out) {
  convert(in.linear, out.linear);
  convert(in.angular, out.angular);
}
inline void convert(const rm::Twist& in, srf_engine::msgs::Twist& out) {
  convert(in.linear, out.linear);
  convert(in.angular, out.angular);
}
inline void convert(const srf_engine::msgs::TransformStamped& in, rm::TransformStamped& out) {
  convert(in.header, out.header);
  out.child_frame_id = in.child_frame_id;
  convert(in.transform.translation, out.transform.translation);
  convert(in.transform.rotation, out.transform.rotation);
}
inline void convert(const rm::TransformStamped& in, srf_engine::msgs::TransformStamped& out) {
  convert(in.header, out.header);
  out.child_frame_id = in.child_frame_id;
  convert(in.transform.translation, out.transform.translation);
  convert(in.transform.rotation, out.transform.rotation);
}
inline void convert(const srf_engine::msgs::PoseStamped& in, rm::PoseStamped& out) {
  convert(in.header, out.header);
  convert(in.pose, out.pose);
}
inline void convert(const rm::PoseStamped& in, srf_engine::msgs::PoseStamped& out) {
  convert(in.header, out.header);
  convert(in.pose, out.pose);
}

// ---- 토픽 메시지 ----
inline void convert(const srf_engine::msgs::TFMessage& in, tf2_msgs::msg::TFMessage& out) { convert(in.transforms, out.transforms); }
inline void convert(const tf2_msgs::msg::TFMessage& in, srf_engine::msgs::TFMessage& out) { convert(in.transforms, out.transforms); }

inline void convert(const srf_engine::msgs::LaserScan& in, sensor_msgs::msg::LaserScan& out) {
  convert(in.header, out.header);
  out.angle_min = static_cast<float>(in.angle_min);
  out.angle_max = static_cast<float>(in.angle_max);
  out.angle_increment = static_cast<float>(in.angle_increment);
  out.range_min = static_cast<float>(in.range_min);
  out.range_max = static_cast<float>(in.range_max);
  out.ranges = in.ranges;
  out.intensities = in.intensities;
}
inline void convert(const sensor_msgs::msg::LaserScan& in, srf_engine::msgs::LaserScan& out) {
  convert(in.header, out.header);
  out.angle_min = in.angle_min;
  out.angle_max = in.angle_max;
  out.angle_increment = in.angle_increment;
  out.range_min = in.range_min;
  out.range_max = in.range_max;
  out.ranges = in.ranges;
  out.intensities = in.intensities;
}

inline void convert(const srf_engine::msgs::Odometry& in, nav_msgs::msg::Odometry& out) {
  convert(in.header, out.header);
  out.child_frame_id = in.child_frame_id;
  convert(in.pose.pose, out.pose.pose);
  out.pose.covariance = in.pose.covariance;
  convert(in.twist.twist, out.twist.twist);
  out.twist.covariance = in.twist.covariance;
}
inline void convert(const nav_msgs::msg::Odometry& in, srf_engine::msgs::Odometry& out) {
  convert(in.header, out.header);
  out.child_frame_id = in.child_frame_id;
  convert(in.pose.pose, out.pose.pose);
  out.pose.covariance = in.pose.covariance;
  convert(in.twist.twist, out.twist.twist);
  out.twist.covariance = in.twist.covariance;
}

inline void convert(const srf_engine::msgs::Imu& in, sensor_msgs::msg::Imu& out) {
  convert(in.header, out.header);
  convert(in.orientation, out.orientation);
  out.orientation_covariance = in.orientation_covariance;
  convert(in.angular_velocity, out.angular_velocity);
  out.angular_velocity_covariance = in.angular_velocity_covariance;
  convert(in.linear_acceleration, out.linear_acceleration);
  out.linear_acceleration_covariance = in.linear_acceleration_covariance;
}
inline void convert(const sensor_msgs::msg::Imu& in, srf_engine::msgs::Imu& out) {
  convert(in.header, out.header);
  convert(in.orientation, out.orientation);
  out.orientation_covariance = in.orientation_covariance;
  convert(in.angular_velocity, out.angular_velocity);
  out.angular_velocity_covariance = in.angular_velocity_covariance;
  convert(in.linear_acceleration, out.linear_acceleration);
  out.linear_acceleration_covariance = in.linear_acceleration_covariance;
}

inline void convert(const srf_engine::msgs::JointState& in, sensor_msgs::msg::JointState& out) {
  convert(in.header, out.header);
  out.name = in.name;
  out.position = in.position;
  out.velocity = in.velocity;
  out.effort = in.effort;
}
inline void convert(const sensor_msgs::msg::JointState& in, srf_engine::msgs::JointState& out) {
  convert(in.header, out.header);
  out.name = in.name;
  out.position = in.position;
  out.velocity = in.velocity;
  out.effort = in.effort;
}

inline void convert(const srf_engine::msgs::OccupancyGrid& in, nav_msgs::msg::OccupancyGrid& out) {
  convert(in.header, out.header);
  out.info.map_load_time = to_ros_time(in.info.map_load_time);
  out.info.resolution = static_cast<float>(in.info.resolution);
  out.info.width = in.info.width;
  out.info.height = in.info.height;
  convert(in.info.origin, out.info.origin);
  out.data = in.data;
}
inline void convert(const nav_msgs::msg::OccupancyGrid& in, srf_engine::msgs::OccupancyGrid& out) {
  convert(in.header, out.header);
  out.info.map_load_time = from_ros_time(in.info.map_load_time);
  out.info.resolution = in.info.resolution;
  out.info.width = in.info.width;
  out.info.height = in.info.height;
  convert(in.info.origin, out.info.origin);
  out.data = in.data;
}

inline void convert(const srf_engine::msgs::Path& in, nav_msgs::msg::Path& out) {
  convert(in.header, out.header);
  convert(in.poses, out.poses);
}
inline void convert(const nav_msgs::msg::Path& in, srf_engine::msgs::Path& out) {
  convert(in.header, out.header);
  convert(in.poses, out.poses);
}

inline void convert(const srf_engine::msgs::PoseWithCovarianceStamped& in, rm::PoseWithCovarianceStamped& out) {
  convert(in.header, out.header);
  convert(in.pose.pose, out.pose.pose);
  out.pose.covariance = in.pose.covariance;
}
inline void convert(const rm::PoseWithCovarianceStamped& in, srf_engine::msgs::PoseWithCovarianceStamped& out) {
  convert(in.header, out.header);
  convert(in.pose.pose, out.pose.pose);
  out.pose.covariance = in.pose.covariance;
}

inline void convert(const srf_engine::msgs::String& in, std_msgs::msg::String& out) { out.data = in.data; }
inline void convert(const std_msgs::msg::String& in, srf_engine::msgs::String& out) { out.data = in.data; }
inline void convert(const srf_engine::msgs::Bool& in, std_msgs::msg::Bool& out) { out.data = in.data; }
inline void convert(const std_msgs::msg::Bool& in, srf_engine::msgs::Bool& out) { out.data = in.data; }

// ---- 서비스 ----
inline void convert(const std_srvs::srv::SetBool::Request& in, srf_engine::msgs::SetBoolRequest& out) { out.data = in.data; }
inline void convert(const srf_engine::msgs::SetBoolRequest& in, std_srvs::srv::SetBool::Request& out) { out.data = in.data; }
inline void convert(const srf_engine::msgs::SetBoolResponse& in, std_srvs::srv::SetBool::Response& out) {
  out.success = in.success;
  out.message = in.message;
}
inline void convert(const std_srvs::srv::SetBool::Response& in, srf_engine::msgs::SetBoolResponse& out) {
  out.success = in.success;
  out.message = in.message;
}
inline void convert(const std_srvs::srv::Trigger::Request&, srf_engine::msgs::TriggerRequest&) {}
inline void convert(const srf_engine::msgs::TriggerRequest&, std_srvs::srv::Trigger::Request&) {}
inline void convert(const srf_engine::msgs::TriggerResponse& in, std_srvs::srv::Trigger::Response& out) {
  out.success = in.success;
  out.message = in.message;
}
inline void convert(const std_srvs::srv::Trigger::Response& in, srf_engine::msgs::TriggerResponse& out) {
  out.success = in.success;
  out.message = in.message;
}

#ifdef SRF_ROS2_HAS_CONTROL
// ---- control_msgs/FollowJointTrajectory ----
// ROS 에만 있는 것 (multi_dof_* · component_*_tolerance · 피드백의 index) 은 옮기지 않는다
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
namespace control = srf_engine::msgs::control;

template <class In, class Out>
void copy_point(const In& in, Out& out) {
  out.positions = in.positions;
  out.velocities = in.velocities;
  out.accelerations = in.accelerations;
  out.effort = in.effort;
}
inline void convert(const control::JointTrajectoryPoint& in, trajectory_msgs::msg::JointTrajectoryPoint& out) {
  copy_point(in, out);
  out.time_from_start = to_ros_duration(in.time_from_start);
}
inline void convert(const trajectory_msgs::msg::JointTrajectoryPoint& in, control::JointTrajectoryPoint& out) {
  copy_point(in, out);
  out.time_from_start = from_ros_duration(in.time_from_start);
}
template <class In, class Out>
void copy_goal(const In& in, Out& out) {
  convert(in.trajectory.header, out.trajectory.header);
  out.trajectory.joint_names = in.trajectory.joint_names;
  out.trajectory.points.resize(in.trajectory.points.size());
  for (std::size_t i = 0; i < in.trajectory.points.size(); ++i) convert(in.trajectory.points[i], out.trajectory.points[i]);
  const auto tolerances = [](const auto& from, auto& to) {
    to.resize(from.size());
    for (std::size_t i = 0; i < from.size(); ++i) {
      to[i].name = from[i].name;
      to[i].position = from[i].position;
      to[i].velocity = from[i].velocity;
      to[i].acceleration = from[i].acceleration;
    }
  };
  tolerances(in.path_tolerance, out.path_tolerance);
  tolerances(in.goal_tolerance, out.goal_tolerance);
}
inline void convert(const control::FollowJointTrajectoryGoal& in, FollowJointTrajectory::Goal& out) {
  copy_goal(in, out);
  out.goal_time_tolerance = to_ros_duration(in.goal_time_tolerance);
}
inline void convert(const FollowJointTrajectory::Goal& in, control::FollowJointTrajectoryGoal& out) {
  copy_goal(in, out);
  out.goal_time_tolerance = from_ros_duration(in.goal_time_tolerance);
}
template <class In, class Out>
void copy_feedback(const In& in, Out& out) {
  convert(in.header, out.header);
  out.joint_names = in.joint_names;
  convert(in.desired, out.desired);
  convert(in.actual, out.actual);
  convert(in.error, out.error);
}
inline void convert(const control::FollowJointTrajectoryFeedback& in, FollowJointTrajectory::Feedback& out) { copy_feedback(in, out); }
inline void convert(const FollowJointTrajectory::Feedback& in, control::FollowJointTrajectoryFeedback& out) { copy_feedback(in, out); }
inline void convert(const control::FollowJointTrajectoryResult& in, FollowJointTrajectory::Result& out) {
  out.error_code = in.error_code;
  out.error_string = in.error_string;
}
inline void convert(const FollowJointTrajectory::Result& in, control::FollowJointTrajectoryResult& out) {
  out.error_code = in.error_code;
  out.error_string = in.error_string;
}
// 까닭이 비어 있을 때만 채운다 (ROS 서버가 말한 것이 먼저다)
inline void set_error(control::FollowJointTrajectoryResult& result, const std::string& why) {
  if (result.error_code == control::FollowJointTrajectoryResult::SUCCESSFUL) result.error_code = control::FollowJointTrajectoryResult::INVALID_GOAL;
  if (result.error_string.empty()) result.error_string = why;
}
#endif

#ifdef SRF_ROS2_HAS_NAV2
// ---- nav2_msgs/NavigateToPose ----
using NavigateToPose = nav2_msgs::action::NavigateToPose;

inline void convert(const NavigateToPose::Goal& in, srf_nav::NavigateToPoseGoal& out) {
  convert(in.pose, out.pose);
  out.behavior_tree = in.behavior_tree;
}
inline void convert(const srf_nav::NavigateToPoseGoal& in, NavigateToPose::Goal& out) {
  convert(in.pose, out.pose);
  out.behavior_tree = in.behavior_tree;
}
inline void convert(const srf_nav::NavigateToPoseFeedback& in, NavigateToPose::Feedback& out) {
  convert(in.current_pose, out.current_pose);
  out.navigation_time = to_ros_duration(in.navigation_time);
  out.number_of_recoveries = static_cast<decltype(out.number_of_recoveries)>(in.number_of_recoveries);
  out.distance_remaining = static_cast<float>(in.distance_remaining);
}
inline void convert(const NavigateToPose::Feedback& in, srf_nav::NavigateToPoseFeedback& out) {
  convert(in.current_pose, out.current_pose);
  out.navigation_time = from_ros_duration(in.navigation_time);
  out.number_of_recoveries = in.number_of_recoveries;
  out.distance_remaining = in.distance_remaining;
}
inline void convert(const srf_nav::NavigateToPoseResult& in, NavigateToPose::Result& out) {
  out.error_code = static_cast<decltype(out.error_code)>(in.error_code);
  out.error_msg = in.error_msg;
}
inline void convert(const NavigateToPose::Result& in, srf_nav::NavigateToPoseResult& out) {
  out.error_code = in.error_code;
  out.error_msg = in.error_msg;
}
inline void set_error(srf_nav::NavigateToPoseResult& result, const std::string& why) {
  if (result.error_msg.empty()) result.error_msg = why;
}
#endif

}  // namespace ros2_bridge_srf::detail
