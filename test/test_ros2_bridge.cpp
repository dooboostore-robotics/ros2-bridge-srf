// 같은 프로세스 안에서 SRF 앱 + Ros2Bridge + 별도 ROS 2 노드로 양방향 전달을 확인한다.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "srf_engine/app.hpp"
#include "ros2_bridge_srf/ros2_bridge.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;

namespace {

// 셸의 ROS_DOMAIN_ID 가 진짜 로봇의 것이어도 시험은 여기서만 돈다. 직접 실행해도 (ctest 없이)
[[maybe_unused]] const bool own_domain = setenv("ROS_DOMAIN_ID", "77", 1) == 0 && setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1) == 0 && unsetenv("ROS_STATIC_PEERS") == 0;

// 테스트용 ROS 2 노드. 자기 실행기 스레드에서 돈다. App(브리지)보다 먼저 소멸해야 한다.
struct RosPeer {
  RosPeer() : node(std::make_shared<rclcpp::Node>("srf_bridge_test_peer")) {
    executor.add_node(node);
    thread = std::thread([this] { executor.spin(); });
  }
  ~RosPeer() {
    executor.cancel();
    thread.join();
  }
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread thread;
};

bool wait_until(const std::function<bool()>& done, std::chrono::milliseconds timeout,
                const std::function<void()>& tick = {}) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (tick) {
      tick();
    }
    if (done()) {
      return true;
    }
    std::this_thread::sleep_for(50ms);
  }
  return done();
}

struct MapNode : srf_engine::Node {
  explicit MapNode(srf_engine::Context& context) : Node(context, "map_node") {
    srf_engine::msgs::OccupancyGrid map;
    map.header = {12.25, "map"};
    map.info.resolution = 0.05;
    map.info.width = 2;
    map.info.height = 1;
    map.data = {0, 100};
    publish("map", map, srf_engine::QOS_LATCHED);  // 브리지가 먼저 시작하므로 이것도 ROS로 간다
  }
};

srf_engine::App make_app() {
  return srf_engine::App(
      [](srf_engine::Context& context) {
        std::vector<std::unique_ptr<srf_engine::Node>> nodes;
        nodes.push_back(std::make_unique<MapNode>(context));
        return nodes;
      },
      {}, srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>()));
}

}  // namespace

SRF_TEST(ros2_bridge_srf_to_ros_scan_and_latched_map) {
  srf_engine::App app = make_app();
  std::atomic<int> scans{0};
  std::atomic<bool> map_ok{false};
  std::atomic<bool> stamp_ok{false};
  {
    RosPeer peer;
    auto scan_sub = peer.node->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(), [&](const sensor_msgs::msg::LaserScan& scan) {
          if (scan.ranges.size() == 3 && scan.header.frame_id == "base_scan") {
            stamp_ok = scan.header.stamp.sec == 3 && scan.header.stamp.nanosec == 500000000u;
            ++scans;
          }
        });
    auto map_sub = peer.node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", rclcpp::QoS(1).reliable().transient_local(), [&](const nav_msgs::msg::OccupancyGrid& map) {
          map_ok = map.info.width == 2 && map.data.size() == 2 && map.data[1] == 100 &&
                   map.header.stamp.sec == 12 && map.header.stamp.nanosec == 250000000u;
        });
    srf_engine::msgs::LaserScan scan;
    scan.header = {3.5, "base_scan"};
    scan.ranges = {1.0F, 2.0F, 3.0F};
    CHECK(wait_until([&] { return scans.load() > 0; }, 5s,
                     [&] { app.context().topics().publish("scan", scan, srf_engine::QOS_SENSOR_DATA); }));
    CHECK(stamp_ok.load());
    CHECK(wait_until([&] { return map_ok.load(); }, 5s));
  }
}

SRF_TEST(ros2_bridge_ros_to_srf_cmd_vel) {
  srf_engine::App app = make_app();
  std::atomic<bool> got{false};
  std::atomic<double> linear{0.0};
  auto subscription = app.context().topics().subscribe<srf_engine::msgs::Twist>(
      "cmd_vel",
      [&](const srf_engine::msgs::Twist& twist) {
        linear = twist.linear.x;
        got = true;
      },
      srf_engine::QOS_COMMAND);
  {
    RosPeer peer;
    auto publisher = peer.node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    geometry_msgs::msg::Twist twist;
    twist.linear.x = 0.21;
    CHECK(wait_until([&] { return got.load(); }, 5s, [&] { publisher->publish(twist); }));
    CHECK_NEAR(0.21, linear.load(), 1e-12);
  }
  subscription.cancel();
}

SRF_TEST(ros2_bridge_tf_both_directions_without_echo) {
  srf_engine::App app = make_app();
  std::mutex mutex;
  std::vector<std::string> srf_children;
  std::vector<std::string> ros_children;
  auto srf_sub = app.context().topics().subscribe<srf_engine::msgs::TFMessage>(
      "tf",
      [&](const srf_engine::msgs::TFMessage& message) {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& transform : message.transforms) {
          srf_children.push_back(transform.child_frame_id);
        }
      },
      srf_engine::QOS_TF);
  const auto count = [&](const std::vector<std::string>& items, const std::string& name) {
    std::lock_guard<std::mutex> lock(mutex);
    return static_cast<int>(std::count(items.begin(), items.end(), name));
  };
  {
    RosPeer peer;
    auto ros_sub = peer.node->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::QoS(100), [&](const tf2_msgs::msg::TFMessage& message) {
          std::lock_guard<std::mutex> lock(mutex);
          for (const auto& transform : message.transforms) {
            ros_children.push_back(transform.child_frame_id);
          }
        });
    auto ros_pub = peer.node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100));

    // 디스커버리가 끝날 때까지 SRF → ROS로 한 번씩 보내 본다 (연결 확인용 프레임).
    srf_engine::msgs::TFMessage probe{{srf_engine::msgs::TransformStamped{{1.0, "odom"}, "probe", {}}}};
    CHECK(wait_until([&] { return count(ros_children, "probe") > 0; }, 5s,
                     [&] { app.context().topics().publish("tf", probe, srf_engine::QOS_TF); }));
    std::this_thread::sleep_for(300ms);  // ROS 구독/발행 매칭도 끝나게

    // SRF → ROS: 한 번 보내면 ROS에 한 번 가고, SRF로 되돌아오지 않는다 (SRF 쪽은 자기 발행 1번만).
    srf_engine::msgs::TFMessage from_srf{{srf_engine::msgs::TransformStamped{{2.0, "odom"}, "srf_child", {}}}};
    app.context().topics().publish("tf", from_srf, srf_engine::QOS_TF);
    CHECK(wait_until([&] { return count(ros_children, "srf_child") == 1; }, 3s));

    // ROS → SRF: 한 번 보내면 SRF에 한 번 가고, ROS로 되돌아오지 않는다 (ROS 쪽은 자기 발행 1번만).
    tf2_msgs::msg::TFMessage from_ros;
    from_ros.transforms.resize(1);
    from_ros.transforms[0].header.frame_id = "map";
    from_ros.transforms[0].child_frame_id = "ros_child";
    from_ros.transforms[0].transform.rotation.w = 1.0;
    ros_pub->publish(from_ros);
    CHECK(wait_until([&] { return count(srf_children, "ros_child") == 1; }, 3s));

    std::this_thread::sleep_for(500ms);  // 메아리가 있다면 이 사이에 도착한다
    CHECK_EQ(1, count(srf_children, "srf_child"));
    CHECK_EQ(1, count(ros_children, "srf_child"));
    CHECK_EQ(1, count(srf_children, "ros_child"));
    CHECK_EQ(1, count(ros_children, "ros_child"));
  }
  srf_sub.cancel();
}

// ---------------------------------------------------------------------------
// 서비스 · 액션
// ---------------------------------------------------------------------------

#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"

namespace {

srf_engine::App make_app_with(ros2_bridge_srf::Ros2BridgeOptions options, srf_engine::App::NodeCreate create) {
  options.topics.clear();
  return srf_engine::App(std::move(create), {}, srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>(std::move(options))));
}

}  // namespace

SRF_TEST(ros2_bridge_services_both_directions) {
  ros2_bridge_srf::Ros2BridgeOptions options;
  options.services = {
      {"enable", "std_srvs/SetBool", ros2_bridge_srf::Direction::RosToSrf, {}},
      {"ros_trigger", "std_srvs/Trigger", ros2_bridge_srf::Direction::SrfToRos, {}},
  };
  srf_engine::App app = make_app_with(options, [](srf_engine::Context& context) {
    std::vector<std::unique_ptr<srf_engine::Node>> nodes;
    auto node = std::make_unique<srf_engine::Node>(context, "srf_services");
    node->create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
        "enable", [](const srf_engine::msgs::SetBoolRequest& request) {
          return srf_engine::msgs::SetBoolResponse{request.data, "handled by srf"};
        });
    nodes.push_back(std::move(node));
    return nodes;
  });
  RosPeer peer;
  // ROS → SRF
  auto client = peer.node->create_client<std_srvs::srv::SetBool>("/enable");
  CHECK(client->wait_for_service(5s));
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;
  auto future = client->async_send_request(request);
  CHECK(future.wait_for(5s) == std::future_status::ready);
  const auto response = future.get();
  CHECK(response->success);
  CHECK_EQ(std::string("handled by srf"), response->message);
  // SRF → ROS
  auto service = peer.node->create_service<std_srvs::srv::Trigger>(
      "/ros_trigger", [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        res->success = true;
        res->message = "handled by ros";
      });
  const auto srf_response =
      app.context().services().call<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("ros_trigger", {});
  CHECK(srf_response.success);
  CHECK_EQ(std::string("handled by ros"), srf_response.message);
}

#ifdef SRF_ROS2_HAS_NAV2
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "srf_nav/msgs.hpp"

using Nav = nav2_msgs::action::NavigateToPose;
using SrfNav = srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback,
                                 srf_nav::NavigateToPoseResult>;

SRF_TEST(ros2_bridge_navigate_action_ros_to_srf) {
  // rviz2의 2D Goal Pose처럼 ROS 액션 클라이언트가 goal을 보내면 SRF 내비게이션이 처리한다.
  ros2_bridge_srf::Ros2BridgeOptions options;
  options.actions = {{"navigate_to_pose", "nav2_msgs/NavigateToPose", ros2_bridge_srf::Direction::RosToSrf, {}}};
  std::atomic<double> goal_x{0.0};
  srf_engine::App app = make_app_with(options, [](srf_engine::Context&) { return std::vector<std::unique_ptr<srf_engine::Node>>{}; });
  SrfNav navigator(app.context(), "navigate_to_pose",
                   [&](srf_engine::ServerGoalHandle<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback>& h) {
                     goal_x = h.goal().pose.pose.position.x;
                     std::this_thread::sleep_for(200ms);  // 받았다는 답보다 먼저 닿은 피드백은 rclcpp 가 버린다
                     srf_nav::NavigateToPoseFeedback feedback;
                     feedback.distance_remaining = 0.5;
                     h.publish_feedback(feedback);
                     std::this_thread::sleep_for(200ms);
                     srf_nav::NavigateToPoseResult result;
                     result.error_msg = "arrived";
                     return result;
                   });
  RosPeer peer;
  auto client = rclcpp_action::create_client<Nav>(peer.node, "/navigate_to_pose");
  CHECK(client->wait_for_action_server(5s));
  std::atomic<float> feedback_remaining{-1.0F};
  rclcpp_action::Client<Nav>::SendGoalOptions send;
  send.feedback_callback = [&](auto, const std::shared_ptr<const Nav::Feedback> fb) { feedback_remaining = fb->distance_remaining; };
  Nav::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position.x = 1.25;
  auto goal_future = client->async_send_goal(goal, send);
  CHECK(goal_future.wait_for(5s) == std::future_status::ready);
  auto goal_handle = goal_future.get();
  CHECK(goal_handle != nullptr);
  auto result_future = client->async_get_result(goal_handle);
  CHECK(result_future.wait_for(5s) == std::future_status::ready);
  const auto wrapped = result_future.get();
  CHECK(wrapped.code == rclcpp_action::ResultCode::SUCCEEDED);
  CHECK_EQ(std::string("arrived"), wrapped.result->error_msg);
  CHECK_NEAR(1.25, goal_x.load(), 1e-9);
  CHECK_NEAR(0.5, feedback_remaining.load(), 1e-6);
}

SRF_TEST(ros2_bridge_navigate_action_srf_to_ros) {
  // SRF가 보낸 goal을 ROS nav2(여기서는 테스트용 액션 서버)가 처리한다.
  ros2_bridge_srf::Ros2BridgeOptions options;
  options.actions = {{"ros_navigate", "nav2_msgs/NavigateToPose", ros2_bridge_srf::Direction::SrfToRos, {}}};
  srf_engine::App app = make_app_with(options, [](srf_engine::Context&) { return std::vector<std::unique_ptr<srf_engine::Node>>{}; });
  RosPeer peer;
  using Handle = rclcpp_action::ServerGoalHandle<Nav>;
  std::vector<std::thread> workers;
  std::mutex workers_mutex;
  auto server = rclcpp_action::create_server<Nav>(
      peer.node, "/ros_navigate",
      [](const rclcpp_action::GoalUUID&, std::shared_ptr<const Nav::Goal>) { return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; },
      [](std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [&](std::shared_ptr<Handle> handle) {
        std::lock_guard<std::mutex> lock(workers_mutex);
        workers.emplace_back([handle] {
          std::this_thread::sleep_for(200ms);  // 받았다는 답보다 먼저 닿은 피드백은 rclcpp 가 버린다
          auto feedback = std::make_shared<Nav::Feedback>();
          feedback->distance_remaining = 2.0F;
          handle->publish_feedback(feedback);
          std::this_thread::sleep_for(200ms);
          auto result = std::make_shared<Nav::Result>();
          result->error_msg = "ros done x=" + std::to_string(handle->get_goal()->pose.pose.position.x);
          handle->succeed(result);
        });
      });
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback,
                    srf_nav::NavigateToPoseResult>
      client(app.context(), "ros_navigate");
  std::atomic<double> remaining{-1.0};
  srf_nav::NavigateToPoseGoal goal;
  goal.pose.pose.position.x = 3.0;
  auto handle = client.send_goal(goal, [&](const srf_nav::NavigateToPoseFeedback& fb) { remaining = fb.distance_remaining; });
  CHECK(handle->accepted());
  const auto outcome = handle->result(10.0);
  CHECK(outcome.status == srf_engine::GoalStatus::Succeeded);
  const auto* result = std::any_cast<srf_nav::NavigateToPoseResult>(&outcome.result);
  CHECK(result != nullptr && result->error_msg.find("ros done x=3") == 0);
  CHECK_NEAR(2.0, remaining.load(), 1e-6);
  client.shutdown();
  for (auto& worker : workers) {
    worker.join();
  }
}
#endif

// 노드는 적은 길만 연다: 받기만 하게 했으면 ROS 에 내는 것도, 서비스도 없다
SRF_TEST(ros2_bridge_opens_only_its_routes) {
  ros2_bridge_srf::Ros2BridgeOptions options;
  options.node_name = "quiet_bridge";
  options.topics = {{"text", "std_msgs/String", ros2_bridge_srf::Direction::RosToSrf, srf_engine::QOS_DEFAULT, ros2_bridge_srf::Reliability::Reliable, {}}};
  srf_engine::App app([](srf_engine::Context&) { return std::vector<std::unique_ptr<srf_engine::Node>>{}; }, {}, srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>(options)));
  RosPeer peer;
  const auto graph = peer.node->get_node_graph_interface();
  const auto subscribed = [&] {
    const auto names = graph->get_node_names();
    return std::find(names.begin(), names.end(), "/quiet_bridge") != names.end() && graph->get_subscriber_names_and_types_by_node("quiet_bridge", "/").count("/text") == 1;
  };
  CHECK(wait_until(subscribed, 5s));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(std::size_t{0}, graph->get_publisher_names_and_types_by_node("quiet_bridge", "/").size());
  CHECK_EQ(std::size_t{0}, graph->get_service_names_and_types_by_node("quiet_bridge", "/").size());
}

// 설정에 적은 도메인이 환경 변수보다 먼저다: 77 에서 도는 시험이 78 을 적으면 78 의 노드와만 말한다
SRF_TEST(ros2_bridge_domain_of_the_options_wins) {
  ros2_bridge_srf::Ros2BridgeOptions options;
  options.topics = {{"text", "std_msgs/String", ros2_bridge_srf::Direction::RosToSrf, srf_engine::QOS_DEFAULT, ros2_bridge_srf::Reliability::Reliable, {}}};
  options.domain_id = 78;
  options.discovery_range = "LOCALHOST";
  srf_engine::Context context;
  ros2_bridge_srf::Ros2Bridge bridge(options);
  bridge.start(context);
  CHECK_EQ(std::size_t{78}, rclcpp::contexts::get_global_default_context()->get_domain_id());
  std::mutex mutex;
  std::string heard;
  auto subscription = context.topics().subscribe<srf_engine::msgs::String>("text", [&](const srf_engine::msgs::String& text) {
    std::lock_guard<std::mutex> lock(mutex);
    heard += text.data;
  });
  {
    std::vector<std::shared_ptr<rclcpp::Context>> contexts;
    std::vector<rclcpp::Node::SharedPtr> nodes;
    std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> publishers;
    for (const std::size_t domain : {77, 78}) {
      contexts.push_back(std::make_shared<rclcpp::Context>());
      rclcpp::InitOptions init;
      init.set_domain_id(domain);
      contexts.back()->init(0, nullptr, init);
      nodes.push_back(std::make_shared<rclcpp::Node>("speaker", rclcpp::NodeOptions().context(contexts.back())));
      publishers.push_back(nodes.back()->create_publisher<std_msgs::msg::String>("/text", 10));
    }
    const auto speak = [&] {
      for (std::size_t i = 0; i < publishers.size(); ++i) publishers[i]->publish(std_msgs::msg::String().set__data(i == 0 ? "x" : "o"));
    };
    CHECK(wait_until([&] { std::lock_guard<std::mutex> lock(mutex); return heard.size() > 5; }, 5s, speak));
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(heard.find('x') == std::string::npos);
  }
  subscription.cancel();
  ros2_bridge_srf::Ros2BridgeOptions wrong;
  wrong.discovery_range = "NEARBY";
  bridge.shutdown();
  bool refused = false;
  try {
    ros2_bridge_srf::Ros2Bridge other(wrong);
    other.start(context);
  } catch (const std::invalid_argument&) {
    refused = true;
  }
  CHECK(refused);
}

#ifdef SRF_ROS2_HAS_CONTROL
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "srf_engine/msgs/control_msgs.hpp"

namespace {

using Follow = control_msgs::action::FollowJointTrajectory;
using FollowHandle = std::shared_ptr<rclcpp_action::ServerGoalHandle<Follow>>;
using srf_engine::msgs::control::FollowJointTrajectoryFeedback;
using srf_engine::msgs::control::FollowJointTrajectoryGoal;
using srf_engine::msgs::control::FollowJointTrajectoryResult;
using FollowClient = srf_engine::ActionClient<FollowJointTrajectoryGoal, FollowJointTrajectoryFeedback, FollowJointTrajectoryResult>;

// ROS 의 궤적 제어기 흉내: 받은 goal 마다 run 을 자기 스레드에서 돌린다
struct FakeController {
  explicit FakeController(std::function<void(FollowHandle)> run_value, std::chrono::milliseconds think = 0ms) : run(std::move(run_value)) {
    server = rclcpp_action::create_server<Follow>(
        peer.node, "/arm/follow_joint_trajectory",
        [think](const rclcpp_action::GoalUUID&, std::shared_ptr<const Follow::Goal> goal) {
          std::this_thread::sleep_for(think);
          return goal->trajectory.joint_names.empty() ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](FollowHandle) { ++cancels; return rclcpp_action::CancelResponse::ACCEPT; },
        [this](FollowHandle handle) { ++goals; workers.emplace_back([this, handle] { run(handle); }); });
  }
  ~FakeController() {
    for (auto& worker : workers) worker.join();
  }
  std::function<void(FollowHandle)> run;
  std::atomic<int> goals{0}, cancels{0};
  std::vector<std::thread> workers;  // 이 노드의 실행기 스레드만 넣는다
  RosPeer peer;
  rclcpp_action::Server<Follow>::SharedPtr server;
};

std::shared_ptr<Follow::Result> follow_result(int code, const std::string& text) {
  auto result = std::make_shared<Follow::Result>();
  result->error_code = code;
  result->error_string = text;
  return result;
}

// 취소를 부탁받을 때까지 피드백을 낸다 (JTC 처럼). 10 초면 포기한다
void run_until_cancel(const FollowHandle& handle) {
  for (int i = 0; i < 1000; ++i) {
    if (handle->is_canceling()) return handle->canceled(follow_result(0, "stopped"));
    handle->publish_feedback(std::make_shared<Follow::Feedback>());
    std::this_thread::sleep_for(10ms);
  }
  handle->abort(follow_result(-5, "nobody stopped it"));
}

struct FollowApp {
  explicit FollowApp(double timeout, bool cancel_when_gone = false, srf_engine::Context::Options app = {}) : context(std::move(app)) {
    ros2_bridge_srf::Ros2BridgeOptions options;
    options.topics.clear();
    options.call_timeout = timeout;
    options.actions = {{"arm/follow_joint_trajectory", "control_msgs/FollowJointTrajectory", ros2_bridge_srf::Direction::SrfToRos, {}}};
    options.actions[0].cancel_when_gone = cancel_when_gone;
    bridge = std::make_unique<ros2_bridge_srf::Ros2Bridge>(options);
    bridge->start(context);
    client = std::make_unique<FollowClient>(context, "arm/follow_joint_trajectory");
    goal.trajectory.joint_names = {"joint1"};
    goal.trajectory.points = {{{0.25}, {0.0}, {}, {}, 1.5}};
  }
  ~FollowApp() {
    client->shutdown();
    bridge->shutdown();
  }
  srf_engine::Context context;
  std::unique_ptr<ros2_bridge_srf::Ros2Bridge> bridge;
  std::unique_ptr<FollowClient> client;
  FollowJointTrajectoryGoal goal;
};

std::string told(const srf_engine::ActionResult& outcome) {
  const auto* result = std::any_cast<FollowJointTrajectoryResult>(&outcome.result);
  return std::to_string(static_cast<int>(outcome.status)) + " " + (result == nullptr ? "no result" : std::to_string(result->error_code) + " " + result->error_string);
}
std::string told(srf_engine::GoalStatus status, int code, const std::string& text) { return std::to_string(static_cast<int>(status)) + " " + std::to_string(code) + " " + text; }

}  // namespace

SRF_TEST(ros2_bridge_trajectory_arrives_and_brings_its_result) {
  FollowApp app(5.0);
  std::mutex mutex;
  Follow::Goal seen;
  FakeController arm([&](FollowHandle handle) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      seen = *handle->get_goal();
    }
    std::this_thread::sleep_for(200ms);  // 받았다는 답보다 먼저 닿은 피드백은 rclcpp 가 버린다
    auto feedback = std::make_shared<Follow::Feedback>();
    feedback->actual.positions = {0.125};
    handle->publish_feedback(feedback);
    std::this_thread::sleep_for(200ms);
    handle->succeed(follow_result(0, "reached"));
  });
  std::atomic<double> actual{0.0};
  app.goal.goal_tolerance = {{"joint1", 0.01, 0.0, 0.0}};
  const auto outcome = app.client->send_goal(app.goal, [&](const FollowJointTrajectoryFeedback& feedback) { actual = feedback.actual.positions.at(0); })->result(10.0);
  CHECK_EQ(told(srf_engine::GoalStatus::Succeeded, 0, "reached"), told(outcome));
  CHECK_NEAR(0.125, actual.load(), 1e-12);
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(seen.trajectory.joint_names == std::vector<std::string>{"joint1"} && seen.trajectory.points.size() == 1);
  CHECK(seen.trajectory.points.at(0).time_from_start.sec == 1 && seen.trajectory.points.at(0).time_from_start.nanosec == 500000000u);
  CHECK(seen.goal_tolerance.size() == 1 && seen.goal_tolerance.at(0).position == 0.01);
}

SRF_TEST(ros2_bridge_failed_goal_brings_the_reason) {
  FollowApp app(5.0);
  FakeController arm([](FollowHandle handle) { handle->abort(follow_result(-5, "joint1 is off by 0.1")); });
  CHECK_EQ(told(srf_engine::GoalStatus::Aborted, -5, "joint1 is off by 0.1"), told(app.client->send_goal(app.goal)->result(10.0)));
  app.goal.trajectory.joint_names.clear();  // 받지 않는 goal 도 까닭이 온다
  const auto refused = app.client->send_goal(app.goal)->result(10.0);
  CHECK(refused.status == srf_engine::GoalStatus::Aborted && refused.result.has_value());
}

SRF_TEST(ros2_bridge_cancel_brings_the_result) {
  FollowApp app(5.0);
  FakeController arm(run_until_cancel);
  const auto handle = app.client->send_goal(app.goal);
  CHECK(wait_until([&] { return arm.goals == 1; }, 5s));
  CHECK(handle->cancel());
  CHECK_EQ(told(srf_engine::GoalStatus::Canceled, 0, "stopped"), told(handle->result(10.0)));
  CHECK_EQ(1, arm.cancels.load());
}

// 보내기 전의 문지기: 막으면 ROS 는 아무것도 못 듣고, 까닭이 돌아온다
SRF_TEST(ros2_bridge_check_stops_a_goal_before_ros) {
  srf_engine::Context context;
  ros2_bridge_srf::Ros2BridgeOptions options;
  options.topics.clear();
  options.actions = {{"arm/follow_joint_trajectory", "control_msgs/FollowJointTrajectory", ros2_bridge_srf::Direction::SrfToRos, {}, [](const std::any& goal) {
                        return std::any_cast<const FollowJointTrajectoryGoal&>(goal).trajectory.points.at(0).positions.at(0) > 1.0 ? std::string("too far") : std::string();
                      }}};
  ros2_bridge_srf::Ros2Bridge bridge(options);
  bridge.start(context);
  {
    FakeController arm([](FollowHandle handle) { handle->succeed(follow_result(0, "reached")); });
    FollowClient client(context, "arm/follow_joint_trajectory");
    FollowJointTrajectoryGoal goal;
    goal.trajectory.joint_names = {"joint1"};
    goal.trajectory.points = {{{2.0}, {}, {}, {}, 1.0}};
    CHECK_EQ(told(srf_engine::GoalStatus::Aborted, FollowJointTrajectoryResult::INVALID_GOAL, "too far"), told(client.send_goal(goal)->result(10.0)));
    CHECK_EQ(0, arm.goals.load());
    goal.trajectory.points[0].positions[0] = 0.5;
    CHECK_EQ(told(srf_engine::GoalStatus::Succeeded, 0, "reached"), told(client.send_goal(goal)->result(10.0)));
  }
  bridge.shutdown();
}

// 새 goal 은 도는 것을 기다리지 않고 바로 간다: 도는 것을 대신하는 것은 ROS 의 제어기가 정한다
SRF_TEST(ros2_bridge_new_goal_does_not_wait_for_the_running_one) {
  FollowApp app(5.0);
  FakeController arm(run_until_cancel);
  const auto first = app.client->send_goal(app.goal);
  CHECK(wait_until([&] { return arm.goals == 1; }, 5s));
  const auto second = app.client->send_goal(app.goal);
  CHECK(wait_until([&] { return arm.goals == 2; }, 3s));
  app.client->cancel_all_goals();
  first->result(10.0), second->result(10.0);
}

// 제어기가 움직이던 중에 죽는다 (결과가 영영 안 온다): 끝난 것으로 알리고, 다시 뜬 제어기에는 새 goal 이 간다
SRF_TEST(ros2_bridge_dead_controller_ends_the_goal) {
  FollowApp app(0.5);
  for (const bool silent : {true, false}) {  // 말이 없어진다 · 서버가 사라진다
    std::atomic<bool> release{false};
    FakeController arm([&](FollowHandle handle) {
      for (int i = 0; i < 10; ++i) {
        handle->publish_feedback(std::make_shared<Follow::Feedback>());
        std::this_thread::sleep_for(20ms);
      }
      while (!release) std::this_thread::sleep_for(10ms);
      if (handle->is_active()) handle->abort(follow_result(-5, "late"));
    });
    const auto handle = app.client->send_goal(app.goal);
    CHECK(wait_until([&] { return arm.goals == 1; }, 5s));
    if (!silent) arm.server.reset();
    const auto outcome = handle->result(4.0);
    CHECK(outcome.status == srf_engine::GoalStatus::Aborted);
    CHECK(outcome.result.has_value());
    release = true;
    if (outcome.status != srf_engine::GoalStatus::Aborted) handle->cancel(), handle->result(5.0);
  }
  std::this_thread::sleep_for(300ms);
  FakeController again([](FollowHandle handle) { handle->succeed(follow_result(0, "reached")); });
  CHECK_EQ(told(srf_engine::GoalStatus::Succeeded, 0, "reached"), told(app.client->send_goal(app.goal)->result(5.0)));
}

// 답이 늦어 포기한 goal 을 제어기가 뒤늦게 받는다: 주인 없이 움직이지 않게 취소한다
SRF_TEST(ros2_bridge_goal_accepted_too_late_is_canceled) {
  FollowApp app(0.4);
  FakeController arm(run_until_cancel, 1200ms);
  CHECK(app.client->send_goal(app.goal)->result(5.0).status == srf_engine::GoalStatus::Aborted);
  CHECK(wait_until([&] { return arm.cancels == 1; }, 4s));
}

// 앱이 꺼진다: 우리가 보낸 goal 만 취소한다. 다른 사람 (RViz) 이 보낸 것은 그대로 둔다
SRF_TEST(ros2_bridge_shutdown_cancels_only_our_goals) {
  std::mutex mutex;
  std::string canceled;
  std::atomic<bool> release{false};
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);  // 다리가 켜면 다리가 끌 때 제어기의 ROS 까지 꺼진다. 진짜로는 다른 프로세스다
  auto app = std::make_unique<FollowApp>(5.0);
  FakeController arm([&](FollowHandle handle) {
    while (!release && !handle->is_canceling()) {
      handle->publish_feedback(std::make_shared<Follow::Feedback>());
      std::this_thread::sleep_for(10ms);
    }
    if (handle->is_canceling()) {
      std::lock_guard<std::mutex> lock(mutex);
      canceled += handle->get_goal()->trajectory.joint_names.at(0) + " ";
      handle->canceled(follow_result(0, "stopped"));
    } else {
      handle->succeed(follow_result(0, "reached"));
    }
  });
  auto other = rclcpp_action::create_client<Follow>(arm.peer.node, "/arm/follow_joint_trajectory");
  CHECK(other->wait_for_action_server(5s));
  Follow::Goal theirs;
  theirs.trajectory.joint_names = {"theirs"};
  other->async_send_goal(theirs);
  app->goal.trajectory.joint_names = {"ours"};
  const auto handle = app->client->send_goal(app->goal);
  CHECK(wait_until([&] { return arm.goals == 2; }, 5s));
  app->bridge->shutdown();
  std::this_thread::sleep_for(200ms);
  {
    std::lock_guard<std::mutex> lock(mutex);
    CHECK_EQ(std::string("ours "), canceled);
  }
  release = true;
  std::this_thread::sleep_for(100ms);
}

// goal 을 보낸 App 이 사라진다 (죽었다 · 선이 끊겼다): 팔처럼 그렇게 정한 액션만 멈춘다. 내비게이션은 화면을 닫아도 간다
SRF_TEST(ros2_bridge_goal_of_a_gone_app_is_canceled_when_asked) {
  for (const bool stop : {true, false}) {
    srf_engine::Context::Options options;
    options.name = options.network.name = "bridge";
    options.network.host = "127.0.0.1", options.network.port = 9871, options.network.announce = false;
    FollowApp app(5.0, stop, options);
    FakeController arm([](FollowHandle handle) {
      for (int i = 0; i < 150 && !handle->is_canceling(); ++i) std::this_thread::sleep_for(10ms);
      handle->is_canceling() ? handle->canceled(follow_result(0, "stopped")) : handle->succeed(follow_result(0, "reached"));
    });
    {
      srf_engine::Context::Options viewer;
      viewer.name = viewer.network.name = "viewer";
      viewer.network.servers.emplace_back("127.0.0.1:9871");
      srf_engine::Context other(viewer);
      FollowClient client(other, "arm/follow_joint_trajectory");
      std::shared_ptr<srf_engine::ClientGoalHandle<FollowJointTrajectoryGoal, FollowJointTrajectoryFeedback, FollowJointTrajectoryResult>> handle;
      CHECK(wait_until([&] {  // 붙을 때까지
        try {
          handle = client.send_goal(app.goal);
        } catch (const srf_engine::ServiceNotFoundError&) {
        }
        return handle != nullptr;
      }, 5s));
      CHECK(wait_until([&] { return arm.goals == 1; }, 5s));
      other.shutdown();
    }
    wait_until([&] { return arm.cancels == 1; }, 1s);
    CHECK_EQ(stop ? 1 : 0, arm.cancels.load());
  }
}

// 결과와 피드백이 겹쳐 온다: 끝난 goal 의 피드백이 사라진 핸들을 만지지 않는다 (AddressSanitizer 로 볼 것)
SRF_TEST(ros2_bridge_feedback_racing_the_result_is_dropped) {
  FollowApp app(5.0);
  FakeController arm([](FollowHandle handle) {
    for (int i = 0; i < 40; ++i) handle->publish_feedback(std::make_shared<Follow::Feedback>());
    handle->succeed(follow_result(0, "reached"));
  });
  for (int i = 0; i < 100; ++i) {
    CHECK(app.client->send_goal(app.goal, [](const FollowJointTrajectoryFeedback&) {})->result(10.0).status == srf_engine::GoalStatus::Succeeded);
  }
}
#endif
