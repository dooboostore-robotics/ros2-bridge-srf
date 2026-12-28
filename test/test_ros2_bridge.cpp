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

#include "srf_engine/action.hpp"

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

