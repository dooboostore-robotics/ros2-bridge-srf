#pragma once

#include <any>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/extension.hpp"
#include "srf_engine/qos.hpp"

// 이 헤더는 rclcpp를 포함하지 않는다. ROS 2 라이브러리는 ros2_bridge_srf::ros2_bridge_srf를 링크할 때만 붙는다.
namespace ros2_bridge_srf {

enum class Direction {
  SrfToRos,  // SRF 발행 → ROS 2 토픽
  RosToSrf,  // ROS 2 발행 → SRF 토픽
  Both,      // 양방향. 브리지가 넘긴 메시지는 되돌려 보내지 않는다
};

// ROS 2 쪽 신뢰성. SRF에는 이 구분이 없다 (프로세스 안은 큐, 프로세스 사이는 TCP).
enum class Reliability { Reliable, BestEffort };

struct TopicRoute {
  std::string topic;  // SRF 토픽 이름 (예: "scan")
  std::string type;   // SRF 메시지 이름 (예: "sensor_msgs/LaserScan")
  Direction direction = Direction::SrfToRos;
  srf_engine::QoS qos = srf_engine::QOS_DEFAULT;  // 양쪽에 같은 기록 깊이(KEEP_LAST/KEEP_ALL)와 durability를 쓴다
  Reliability reliability = Reliability::Reliable;
  std::string ros_topic;  // 비우면 ros_namespace + "/" + topic
};

// 1단계 고정 목록: tf, tf_static(양방향), scan, odom, imu, joint_states, map(SRF→ROS), cmd_vel(ROS→SRF).
[[nodiscard]] std::vector<TopicRoute> default_topics();

// 서비스 잇기. direction:
//   RosToSrf — ROS 클라이언트가 부르면 SRF 서비스(로컬 또는 PeerNetwork 너머)로 넘긴다
//   SrfToRos — SRF 코드가 부르면 ROS 서비스로 넘긴다
// type: "std_srvs/SetBool", "std_srvs/Trigger" (Ros2Bridge::supported_services())
struct ServiceRoute {
  std::string name;  // SRF 서비스 이름
  std::string type;
  Direction direction = Direction::RosToSrf;
  std::string ros_name;  // 비우면 ros_namespace + "/" + name
};

// 액션 잇기 (방향은 서비스와 같다). type: "control_msgs/FollowJointTrajectory" · "nav2_msgs/NavigateToPose" — 그 패키지가 있는 환경에서 빌드했을 때.
//   RosToSrf: rviz2의 2D Goal Pose 같은 ROS 액션 클라이언트 → SRF 내비게이션
//   SrfToRos: SRF가 보내는 goal → ROS nav2 · 궤적 제어기. 앱이 꺼지면 브리지가 보낸 goal 만 취소한다
struct ActionRoute {
  std::string name;  // SRF 액션 이름 (예: "navigate_to_pose")
  std::string type;
  Direction direction = Direction::RosToSrf;
  std::string ros_name;
  // SrfToRos: ROS 로 보내기 바로 전에 본다 (받는 값은 SRF 의 goal). 빈 글이면 보내고, 아니면 보내지 않고 그 까닭으로 실패한다
  std::function<std::string(const std::any& goal)> check;
  // SrfToRos: goal 을 보낸 App 과 끊기면 그 goal 을 취소한다. 팔처럼 세울 사람이 없으면 안 되는 것에 켠다 (ROS 2 · nav2 는 취소하지 않는다)
  bool cancel_when_gone = false;
};

struct Ros2BridgeOptions {
  std::string node_name = "srf_bridge";
  std::string ros_namespace;  // 예: "/pak" → "/pak/scan"
  std::vector<TopicRoute> topics = default_topics();
  std::vector<ServiceRoute> services;  // 기본은 없음 (필요한 것만 연다)
  std::vector<ActionRoute> actions;
  double call_timeout = 5.0;  // 서비스 호출 · 액션 응답 대기 (초)
  // ROS 2 의 어디에 붙나. 안 적으면 환경 변수 (ROS_DOMAIN_ID · ROS_AUTOMATIC_DISCOVERY_RANGE) 대로, 적으면 환경보다 먼저다.
  // 브리지가 rclcpp 를 초기화할 때만 정할 수 있다: 이미 초기화되어 있으면 start 가 std::invalid_argument
  std::optional<std::size_t> domain_id;
  std::string discovery_range;  // "LOCALHOST" (이 컴퓨터 안) · "SUBNET" · "OFF" · "SYSTEM_DEFAULT"
};

// SRF ↔ ROS 2 토픽 브리지.
//   - SRF 앱 안에서: srf_engine::App app(create, options, srf_engine::extensions(std::make_unique<Ros2Bridge>()));
//   - 독립 프로세스: srf_ros2_bridge_node --server <host>:<port>
// rclcpp가 아직 초기화되지 않았으면 직접 초기화하고(시그널 핸들러는 설치하지 않는다), 끝낼 때 정리한다.
class Ros2Bridge final : public srf_engine::Extension {
 public:
  explicit Ros2Bridge(Ros2BridgeOptions options = {});
  ~Ros2Bridge() override;

  Ros2Bridge(const Ros2Bridge&) = delete;
  Ros2Bridge& operator=(const Ros2Bridge&) = delete;

  void start(srf_engine::Context& context) override;
  void shutdown() override;

  // 변환할 수 있는 SRF 메시지 이름 (TopicRoute::type에 쓸 수 있는 값).
  [[nodiscard]] static std::vector<std::string> supported_types();
  [[nodiscard]] static std::vector<std::string> supported_services();
  [[nodiscard]] static std::vector<std::string> supported_actions();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ros2_bridge_srf
