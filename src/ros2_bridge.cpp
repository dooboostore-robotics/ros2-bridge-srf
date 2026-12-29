#include "ros2_bridge_srf/ros2_bridge.hpp"

#include <algorithm>
#include <any>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rmw/types.h>

#include "convert.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"

namespace ros2_bridge_srf {

namespace {

// 브리지가 ROS에서 받아 SRF에 넣은 메시지. SRF 콜백에서 같은 객체가 오면 ROS로 되돌리지 않는다.
// 콜백이 도는 동안 메시지는 살아 있으므로, 같은 주소에 살아 있는 weak_ptr가 있으면 바로 그 객체다.
class OwnMessages {
 public:
  void remember(const std::shared_ptr<const void>& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (items_.size() > 256) {
      std::erase_if(items_, [](const auto& item) { return item.second.expired(); });
    }
    items_[message.get()] = message;
  }

  bool contains(const void* message) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto found = items_.find(message);
    return found != items_.end() && !found->second.expired();
  }

 private:
  std::mutex mutex_;
  std::unordered_map<const void*, std::weak_ptr<const void>> items_;
};

rclcpp::QoS to_ros_qos(const TopicRoute& route) {
  rclcpp::QoS qos = route.qos.depth ? rclcpp::QoS(rclcpp::KeepLast(*route.qos.depth)) : rclcpp::QoS(rclcpp::KeepAll());
  if (route.qos.latched()) {
    qos.transient_local();
  } else {
    qos.durability_volatile();
  }
  if (route.reliability == Reliability::BestEffort) {
    qos.best_effort();
  } else {
    qos.reliable();
  }
  return qos;
}

rclcpp::InitOptions init_options(const Ros2BridgeOptions& options) {
  static const std::unordered_map<std::string, rmw_automatic_discovery_range_t> ranges{
      {"LOCALHOST", RMW_AUTOMATIC_DISCOVERY_RANGE_LOCALHOST},
      {"SUBNET", RMW_AUTOMATIC_DISCOVERY_RANGE_SUBNET},
      {"OFF", RMW_AUTOMATIC_DISCOVERY_RANGE_OFF},
      {"SYSTEM_DEFAULT", RMW_AUTOMATIC_DISCOVERY_RANGE_SYSTEM_DEFAULT}};
  rcl_init_options_t raw = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&raw, rcl_get_default_allocator()) != RCL_RET_OK) {
    throw std::runtime_error("srf ros2 bridge: rcl_init_options_init failed");
  }
  if (!options.discovery_range.empty()) {
    const auto range = ranges.find(options.discovery_range);
    if (range == ranges.end()) {
      (void)rcl_init_options_fini(&raw);
      throw std::invalid_argument("srf ros2 bridge: discovery_range '" + options.discovery_range + "' is not LOCALHOST, SUBNET, OFF or SYSTEM_DEFAULT");
    }
    rcl_init_options_get_rmw_init_options(&raw)->discovery_options.automatic_discovery_range = range->second;
  }
  rclcpp::InitOptions made(raw);  // 복사한다
  (void)rcl_init_options_fini(&raw);
  if (options.domain_id) {
    made.set_domain_id(*options.domain_id);
  }
  return made;
}

bool same_gid(const rmw_gid_t& a, const rmw_gid_t& b) {
  return std::equal(std::begin(a.data), std::end(a.data), std::begin(b.data));
}

}  // namespace

struct Ros2Bridge::Impl {
  // 경로 하나. 방향에 따라 SRF 구독 + ROS 발행, ROS 구독 + SRF 발행을 든다.
  struct Link {
    std::shared_ptr<srf_engine::detail::SubscriptionBase> srf_subscription;
    std::shared_ptr<rclcpp::PublisherBase> ros_publisher;
    std::shared_ptr<rclcpp::SubscriptionBase> ros_subscription;
  };

  using MakeLink = std::function<Link(Impl&, const TopicRoute&, const std::string& ros_topic)>;

  struct ServiceLink {
    srf_engine::ServiceServer srf_service;
    rclcpp::ServiceBase::SharedPtr ros_service;
    rclcpp::ClientBase::SharedPtr ros_client;
  };
  using MakeService = std::function<ServiceLink(Impl&, const ServiceRoute&, const std::string& ros_name)>;
  using MakeAction = std::function<std::shared_ptr<void>(Impl&, const ActionRoute&, const std::string& ros_name)>;

  std::chrono::duration<double> timeout() const { return std::chrono::duration<double>(options.call_timeout); }

  // SRF 서비스(요청 SReq, 응답 SRes) ↔ ROS 서비스 Srv. 응답에 success/message가 있다고 본다 (std_srvs).
  template <class SReq, class SRes, class Srv>
  static std::pair<std::string, MakeService> service_entry(std::string type) {
    return {std::move(type), [](Impl& self, const ServiceRoute& route, const std::string& ros_name) {
              ServiceLink link;
              srf_engine::Context& context = *self.context;
              const auto wait = self.timeout();
              if (route.direction == Direction::RosToSrf) {
                link.ros_service = self.node->create_service<Srv>(
                    ros_name,
                    [&context, name = route.name](const std::shared_ptr<typename Srv::Request> request,
                                                 std::shared_ptr<typename Srv::Response> response) {
                      SReq srf_request;
                      detail::convert(*request, srf_request);
                      try {
                        const SRes srf_response = context.services().call<SReq, SRes>(name, srf_request);
                        detail::convert(srf_response, *response);
                      } catch (const std::exception& error) {
                        response->success = false;
                        response->message = std::string("srf: ") + error.what();
                      }
                    },
                    rclcpp::ServicesQoS(), self.group);
              } else {
                auto client = self.node->create_client<Srv>(ros_name, rclcpp::ServicesQoS(), self.group);
                link.ros_client = client;
                link.srf_service = context.services().create_service<SReq, SRes>(
                    route.name, [client, wait, ros_name](const SReq& srf_request) {
                      if (!client->wait_for_service(std::chrono::duration_cast<std::chrono::nanoseconds>(wait))) {
                        throw std::runtime_error("ROS 서비스 '" + ros_name + "'가 없다");
                      }
                      auto request = std::make_shared<typename Srv::Request>();
                      detail::convert(srf_request, *request);
                      auto future = client->async_send_request(request);
                      if (future.wait_for(wait) != std::future_status::ready) {
                        throw std::runtime_error("ROS 서비스 '" + ros_name + "' 응답 timeout");
                      }
                      SRes srf_response;
                      detail::convert(*future.get(), srf_response);
                      return srf_response;
                    });
              }
              return link;
            }};
  }

  static const std::unordered_map<std::string, MakeService>& service_table() {
    static const std::unordered_map<std::string, MakeService> types{
        service_entry<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse, std_srvs::srv::SetBool>("std_srvs/SetBool"),
        service_entry<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse, std_srvs::srv::Trigger>("std_srvs/Trigger"),
    };
    return types;
  }

  // SRF 액션(Goal/Feedback/Result) ↔ ROS 액션 A. Result의 status를 ROS 결과 상태로 옮긴다.
  template <class SGoal, class SFeedback, class SResult, class A>
  static std::pair<std::string, MakeAction> action_entry(std::string type) {
    return {std::move(type), [](Impl& self, const ActionRoute& route, const std::string& ros_name) -> std::shared_ptr<void> {
              srf_engine::Context& context = *self.context;
              const auto wait = self.timeout();
              if (route.direction == Direction::RosToSrf) {
                using Handle = rclcpp_action::ServerGoalHandle<A>;
                auto srf_client = std::make_shared<srf_engine::ActionClient<SGoal, SFeedback, SResult>>(context, route.name);
                auto server = rclcpp_action::create_server<A>(
                    self.node, ros_name,
                    [](const rclcpp_action::GoalUUID&, std::shared_ptr<const typename A::Goal>) {
                      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
                    },
                    [](std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::ACCEPT; },
                    [&self, srf_client](std::shared_ptr<Handle> handle) {
                      // 실행은 별도 스레드에서 (ROS 실행기를 막지 않는다). shutdown이 기다린다.
                      std::lock_guard<std::mutex> lock(self.workers_mutex);
                      self.workers.emplace_back([&self, srf_client, handle] {
                        auto result = std::make_shared<typename A::Result>();
                        SGoal goal;
                        detail::convert(*handle->get_goal(), goal);
                        std::shared_ptr<srf_engine::ClientGoalHandle<SGoal, SFeedback, SResult>> srf_handle;
                        try {
                          srf_handle = srf_client->send_goal(goal, [handle](const SFeedback& feedback) {
                            auto ros_feedback = std::make_shared<typename A::Feedback>();
                            detail::convert(feedback, *ros_feedback);
                            handle->publish_feedback(ros_feedback);
                          });
                        } catch (const std::exception&) {
                          handle->abort(result);
                          return;
                        }
                        if (!srf_handle->accepted()) {
                          handle->abort(result);
                          return;
                        }
                        bool cancel_sent = false;
                        srf_engine::ActionResult outcome{srf_engine::GoalStatus::Accepted, std::any{}};
                        while (!self.stopping.load()) {
                          outcome = srf_handle->result(0.05);
                          if (outcome.status != srf_engine::GoalStatus::Accepted) {
                            break;
                          }
                          if (handle->is_canceling() && !cancel_sent) {
                            cancel_sent = srf_handle->cancel();
                          }
                        }
                        if (outcome.result.has_value()) {
                          if (const auto* value = std::any_cast<SResult>(&outcome.result)) {
                            detail::convert(*value, *result);
                          }
                        }
                        if (outcome.status == srf_engine::GoalStatus::Succeeded) {
                          handle->succeed(result);
                        } else if (outcome.status == srf_engine::GoalStatus::Canceled && handle->is_canceling()) {
                          handle->canceled(result);
                        } else {
                          handle->abort(result);
                        }
                      });
                    },
                    rcl_action_server_get_default_options(), self.group);
                return std::make_shared<std::pair<decltype(server), decltype(srf_client)>>(server, srf_client);
              }
              auto client = rclcpp_action::create_client<A>(self.node, ros_name, self.group);
              auto srf_server = std::make_shared<srf_engine::ActionServer<SGoal, SFeedback, SResult>>(
                  context, route.name,
                  [&self, client, ros_name, route](srf_engine::ServerGoalHandle<SGoal, SFeedback>& srf_handle) {
                    return send_to_ros<SGoal, SFeedback, SResult, A>(self, *client, ros_name, route, srf_handle);
                  },
                  nullptr, kGoalsAtOnce);
              return std::make_shared<std::pair<decltype(client), decltype(srf_server)>>(client, srf_server);
            }};
  }

  // 새 goal 은 도는 goal 을 기다리지 않고 바로 간다: 도는 것을 대신할지는 ROS 서버가 정한다 (JTC · nav2 는 대신한다)
  static constexpr std::size_t kGoalsAtOnce = 4;

  // SRF goal 하나를 ROS 액션 서버에 맡기고 끝을 기다린다. 어떻게 끝나든 결과와 까닭을 돌려준다.
  // ROS 의 콜백은 이 함수가 끝난 뒤에도 올 수 있어 shared 만 만진다.
  template <class SGoal, class SFeedback, class SResult, class A>
  static SResult send_to_ros(Impl& self, rclcpp_action::Client<A>& client, const std::string& ros_name, const ActionRoute& route,
                             srf_engine::ServerGoalHandle<SGoal, SFeedback>& srf_handle) {
    using Clock = std::chrono::steady_clock;
    using RosHandle = typename rclcpp_action::ClientGoalHandle<A>::SharedPtr;
    struct Shared {
      std::mutex mutex;
      srf_engine::ServerGoalHandle<SGoal, SFeedback>* srf_handle = nullptr;  // 끝나면 비운다
      bool answered = false, given_up = false;
      RosHandle ros_handle;
      int feedbacks = 0;
      Clock::time_point heard;
    };
    const auto shared = std::make_shared<Shared>();
    shared->srf_handle = &srf_handle;
    struct Leave {
      Shared& shared;
      ~Leave() {
        std::lock_guard<std::mutex> lock(shared.mutex);
        shared.srf_handle = nullptr;
      }
    } leave{*shared};

    std::shared_ptr<const srf_engine::detail::OriginGone> gone;  // shortcut: goal 이 온 뒤 여기까지의 짧은 틈에 끊긴 것은 모른다. 엔진이 연결된 App 을 물어볼 길을 내면 여기서 한 번 묻는다
    if (route.cancel_when_gone && srf_handle.origin() != 0) {
      gone = self.context->topics().on_origin_gone([shared, origin = srf_handle.origin()](std::uint64_t app) {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (app == origin && shared->srf_handle != nullptr) shared->srf_handle->request_cancel();
      });
    }

    SResult result;
    const auto failed = [&](const std::string& why) {
      detail::set_error(result, why);
      srf_handle.abort();
      return result;
    };
    const auto canceled = [&] {
      if (self.stopping.load()) srf_handle.request_cancel();  // 닫을 때 서버들을 차례로 기다리지 않고 모두 한꺼번에 취소한다
      return srf_handle.is_cancel_requested();
    };
    const auto pause = std::chrono::milliseconds(20);
    const auto wait = std::chrono::duration_cast<Clock::duration>(self.timeout());

    for (const auto until = Clock::now() + wait; !client.action_server_is_ready(); std::this_thread::sleep_for(pause)) {
      if (canceled()) return result;
      if (Clock::now() > until) return failed("the ROS action server '" + ros_name + "' is not there");
    }
    if (route.check) {
      if (const std::string why = route.check(std::any(srf_handle.goal())); !why.empty()) return failed(why);
    }
    if (canceled()) return result;

    typename A::Goal goal;
    detail::convert(srf_handle.goal(), goal);
    typename rclcpp_action::Client<A>::SendGoalOptions send_options;
    send_options.goal_response_callback = [shared, &client](const RosHandle& ros_handle) {
      bool late = false;
      {
        std::lock_guard<std::mutex> lock(shared->mutex);
        shared->answered = true;
        shared->ros_handle = ros_handle;
        late = shared->given_up;
      }
      if (late && ros_handle) client.async_cancel_goal(ros_handle);  // 늦게 받았다: 주인이 없다. 잠금을 풀고 부른다 (피드백 콜백은 rclcpp 의 잠금을 먼저 쥔다)
    };
    send_options.feedback_callback = [shared](const RosHandle&, const std::shared_ptr<const typename A::Feedback>& feedback) {
      SFeedback srf_feedback;
      detail::convert(*feedback, srf_feedback);
      std::lock_guard<std::mutex> lock(shared->mutex);
      ++shared->feedbacks;
      shared->heard = Clock::now();
      if (shared->srf_handle != nullptr) shared->srf_handle->publish_feedback(srf_feedback);
    };
    client.async_send_goal(goal, send_options);
    RosHandle ros_handle;
    for (const auto until = Clock::now() + wait;; std::this_thread::sleep_for(pause)) {  // 앱이 꺼지는 중에도 기다린다: 받았으면 취소해야 한다
      std::lock_guard<std::mutex> lock(shared->mutex);
      if (shared->answered) {
        ros_handle = shared->ros_handle;
        break;
      }
      if (Clock::now() > until) {
        shared->given_up = true;
        return failed("the ROS action server '" + ros_name + "' did not answer");
      }
    }
    if (!ros_handle) return failed("the ROS action server '" + ros_name + "' did not accept the goal");

    auto result_future = client.async_get_result(ros_handle);
    std::optional<Clock::time_point> cancel_sent;
    auto server_seen = Clock::now();
    while (result_future.wait_for(pause) != std::future_status::ready) {
      const auto now = Clock::now();
      if (canceled() && !cancel_sent) {
        client.async_cancel_goal(ros_handle);
        cancel_sent = now;
      }
      if (self.stopping.load() && cancel_sent && now - *cancel_sent > wait) return failed("the bridge is closing, and the cancel was not answered");
      if (client.action_server_is_ready()) server_seen = now;
      bool silent = false;
      {
        std::lock_guard<std::mutex> lock(shared->mutex);
        silent = shared->feedbacks > 2 && now - shared->heard > wait;  // 이어서 오던 피드백이 끊겼다. 피드백을 안 내는 서버는 이것으로 못 본다
      }
      if (silent || now - server_seen > wait) {
        client.async_cancel_goal(ros_handle);  // 살아 있다면 멈추게
        return failed("the ROS action server '" + ros_name + "' went silent");
      }
    }
    const auto wrapped = result_future.get();
    if (wrapped.result) detail::convert(*wrapped.result, result);
    switch (wrapped.code) {
      case rclcpp_action::ResultCode::SUCCEEDED: break;
      case rclcpp_action::ResultCode::CANCELED: srf_handle.request_cancel(); break;  // 다른 사람이 취소했어도 Canceled 다
      default: return failed("the ROS action server '" + ros_name + "' aborted the goal");
    }
    return result;
  }

  static const std::unordered_map<std::string, MakeAction>& action_table() {
#ifdef SRF_ROS2_HAS_NAV2
    srf_nav::register_codecs();  // the srf side of the action may be another peer (idempotent)
#endif
    static const std::unordered_map<std::string, MakeAction> types{
#ifdef SRF_ROS2_HAS_CONTROL
        action_entry<detail::control::FollowJointTrajectoryGoal, detail::control::FollowJointTrajectoryFeedback, detail::control::FollowJointTrajectoryResult,
                     control_msgs::action::FollowJointTrajectory>("control_msgs/FollowJointTrajectory"),
#endif
#ifdef SRF_ROS2_HAS_NAV2
        action_entry<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult,
                     nav2_msgs::action::NavigateToPose>("nav2_msgs/NavigateToPose"),
#endif
    };
    return types;
  }

  template <class Route>
  std::string ros_name_for(const Route& route) const {
    if (!route.ros_name.empty()) {
      return route.ros_name;
    }
    std::string prefix = options.ros_namespace;
    while (!prefix.empty() && prefix.back() == '/') {
      prefix.pop_back();
    }
    if (!prefix.empty() && prefix.front() != '/') {
      prefix.insert(prefix.begin(), '/');
    }
    return prefix + "/" + route.name;
  }

  explicit Impl(Ros2BridgeOptions options_value) : options(std::move(options_value)) {}

  // SRF 메시지 S ↔ ROS 메시지 R 한 쌍 = 표 한 줄.
  template <class S, class R>
  static std::pair<std::string, MakeLink> entry() {
    return {std::string(srf_engine::msgs::message_type_name<S>()), [](Impl& self, const TopicRoute& route, const std::string& ros_topic) {
              Link link;
              const rclcpp::QoS qos = to_ros_qos(route);
              srf_engine::Context& context = *self.context;
              if (route.direction != Direction::RosToSrf) {
                auto publisher = self.node->create_publisher<R>(ros_topic, qos);
                link.ros_publisher = publisher;
                link.srf_subscription =
                    context.topics()
                        .subscribe<S>(
                            route.topic,
                            [&self, publisher](const S& message) {
                              if (self.own.contains(&message)) {
                                return;  // ROS에서 받아 넣은 메시지: 되돌려 보내지 않는다
                              }
                              R out;
                              detail::convert(message, out);
                              publisher->publish(out);
                            },
                            route.qos)
                        .base();
              }
              if (route.direction != Direction::SrfToRos) {
                std::shared_ptr<rclcpp::PublisherBase> own_publisher = link.ros_publisher;
                const std::string srf_topic = route.topic;
                const srf_engine::QoS srf_qos = route.qos;
                link.ros_subscription = self.node->create_subscription<R>(
                    ros_topic, qos,
                    [&self, &context, own_publisher, srf_topic, srf_qos](const R& message,
                                                                        const rclcpp::MessageInfo& info) {
                      if (own_publisher && same_gid(info.get_rmw_message_info().publisher_gid, own_publisher->get_gid())) {
                        return;  // 브리지가 SRF에서 받아 낸 메시지: 되돌려 보내지 않는다
                      }
                      auto converted = std::make_shared<S>();
                      detail::convert(message, *converted);
                      std::shared_ptr<const S> shared = std::move(converted);
                      self.own.remember(shared);
                      context.topics().publish<S>(srf_topic, shared, srf_qos);
                    });
              }
              return link;
            }};
  }

  static const std::unordered_map<std::string, MakeLink>& table() {
    static const std::unordered_map<std::string, MakeLink> types{
        entry<srf_engine::msgs::TFMessage, tf2_msgs::msg::TFMessage>(),
        entry<srf_engine::msgs::LaserScan, sensor_msgs::msg::LaserScan>(),
        entry<srf_engine::msgs::Odometry, nav_msgs::msg::Odometry>(),
        entry<srf_engine::msgs::Imu, sensor_msgs::msg::Imu>(),
        entry<srf_engine::msgs::JointState, sensor_msgs::msg::JointState>(),
        entry<srf_engine::msgs::OccupancyGrid, nav_msgs::msg::OccupancyGrid>(),
        entry<srf_engine::msgs::Twist, geometry_msgs::msg::Twist>(),
        entry<srf_engine::msgs::Path, nav_msgs::msg::Path>(),
        entry<srf_engine::msgs::PoseStamped, geometry_msgs::msg::PoseStamped>(),
        entry<srf_engine::msgs::PoseWithCovarianceStamped, geometry_msgs::msg::PoseWithCovarianceStamped>(),
        entry<srf_engine::msgs::String, std_msgs::msg::String>(),
        entry<srf_engine::msgs::Bool, std_msgs::msg::Bool>(),
    };
    return types;
  }

  std::string ros_topic_for(const TopicRoute& route) const {
    if (!route.ros_topic.empty()) {
      return route.ros_topic;
    }
    std::string prefix = options.ros_namespace;
    while (!prefix.empty() && prefix.back() == '/') {
      prefix.pop_back();
    }
    if (!prefix.empty() && prefix.front() != '/') {
      prefix.insert(prefix.begin(), '/');
    }
    return prefix + "/" + route.topic;
  }

  void start(srf_engine::Context& context_value) {
    context = &context_value;
    // 경로를 먼저 검사해 ROS를 건드리기 전에 설정 오류를 알린다.
    for (const auto& route : options.topics) {
      if (table().find(route.type) == table().end()) {
        throw std::invalid_argument("srf ros2 bridge: '" + route.topic + "'의 타입 '" + route.type +
                                    "'은 변환표에 없다");
      }
    }
    for (const auto& route : options.services) {
      if (service_table().find(route.type) == service_table().end() || route.direction == Direction::Both) {
        throw std::invalid_argument("srf ros2 bridge: 서비스 '" + route.name + "'의 타입 '" + route.type +
                                    "' 또는 방향(RosToSrf/SrfToRos)이 맞지 않다");
      }
    }
    for (const auto& route : options.actions) {
      if (action_table().find(route.type) == action_table().end() || route.direction == Direction::Both) {
        throw std::invalid_argument("srf ros2 bridge: 액션 '" + route.name + "'의 타입 '" + route.type +
                                    "' 또는 방향이 맞지 않다 (nav2_msgs 없이 빌드했나?)");
      }
    }
    if (!rclcpp::ok()) {
      // 종료는 App이 맡는다: rclcpp가 SIGINT 핸들러를 설치하지 않게 한다.
      rclcpp::init(0, nullptr, init_options(options), rclcpp::SignalHandlerOptions::None);
      owns_rclcpp = true;
    } else if (options.domain_id || !options.discovery_range.empty()) {
      throw std::invalid_argument("srf ros2 bridge: rclcpp is already initialized, domain_id and discovery_range cannot be set");
    }
    // 적은 길만 연다: 노드가 스스로 내는 /rosout · /parameter_events 와 파라미터 · 타입 서비스는 끈다 (이 노드에는 파라미터가 없다)
    node = std::make_shared<rclcpp::Node>(options.node_name, rclcpp::NodeOptions().enable_rosout(false).start_parameter_event_publisher(false).start_parameter_services(false).append_parameter_override("start_type_description_service", false));
    group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    for (const auto& route : options.topics) {
      links.push_back(table().at(route.type)(*this, route, ros_topic_for(route)));
    }
    for (const auto& route : options.services) {
      services.push_back(service_table().at(route.type)(*this, route, ros_name_for(route)));
    }
    for (const auto& route : options.actions) {
      (route.direction == Direction::SrfToRos ? to_ros_actions : actions).push_back(action_table().at(route.type)(*this, route, ros_name_for(route)));
    }
    // 서비스·액션 콜백은 다른 쪽 응답을 기다리며 막힐 수 있다: 스레드 여러 개로 돌린다.
    executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
    executor->add_node(node);
    spin_thread = std::thread([this] { executor->spin(); });
  }

  void shutdown() {
    if (context == nullptr) {
      return;
    }
    // SRF 쪽을 먼저 끊어 더 이상 ROS로 내보내지 않게 한 뒤 ROS 실행기를 멈춘다.
    stopping = true;
    for (auto& link : links) {
      if (link.srf_subscription) {
        link.srf_subscription->cancel();
      }
    }
    for (auto& service : services) {
      service.srf_service.destroy();
    }
    to_ros_actions.clear();  // 우리가 보낸 goal 을 취소하고 답을 기다린다 (실행기가 도는 동안에)
    {
      std::vector<std::thread> running;
      {
        std::lock_guard<std::mutex> lock(workers_mutex);
        running.swap(workers);
      }
      for (auto& worker : running) {
        worker.join();
      }
    }
    if (executor) {
      executor->cancel();
    }
    if (spin_thread.joinable()) {
      spin_thread.join();
    }
    links.clear();
    actions.clear();
    services.clear();
    executor.reset();
    node.reset();
    if (owns_rclcpp) {
      rclcpp::shutdown();
      owns_rclcpp = false;
    }
    context = nullptr;
  }

  Ros2BridgeOptions options;
  srf_engine::Context* context = nullptr;
  OwnMessages own;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<rclcpp::Executor> executor;
  rclcpp::CallbackGroup::SharedPtr group;
  std::vector<ServiceLink> services;
  std::vector<std::shared_ptr<void>> actions, to_ros_actions;
  std::mutex workers_mutex;
  std::vector<std::thread> workers;  // ROS→SRF 액션 실행 스레드
  std::atomic<bool> stopping{false};
  std::thread spin_thread;
  std::vector<Link> links;
  bool owns_rclcpp = false;
};

std::vector<TopicRoute> default_topics() {
  return {
      {"tf", "tf2_msgs/TFMessage", Direction::Both, srf_engine::QOS_TF, Reliability::Reliable, {}},
      {"tf_static", "tf2_msgs/TFMessage", Direction::Both, srf_engine::QOS_TF_STATIC, Reliability::Reliable, {}},
      {"scan", "sensor_msgs/LaserScan", Direction::SrfToRos, srf_engine::QOS_SENSOR_DATA, Reliability::BestEffort, {}},
      {"odom", "nav_msgs/Odometry", Direction::SrfToRos, srf_engine::QOS_DEFAULT, Reliability::Reliable, {}},
      {"imu", "sensor_msgs/Imu", Direction::SrfToRos, srf_engine::QOS_SENSOR_DATA, Reliability::BestEffort, {}},
      {"joint_states", "sensor_msgs/JointState", Direction::SrfToRos, srf_engine::QOS_DEFAULT, Reliability::Reliable, {}},
      {"map", "nav_msgs/OccupancyGrid", Direction::SrfToRos, srf_engine::QOS_LATCHED, Reliability::Reliable, {}},
      // BEST_EFFORT 구독은 RELIABLE/BEST_EFFORT 발행자 모두와 맞는다 (teleop 도구마다 다르다).
      {"cmd_vel", "geometry_msgs/Twist", Direction::RosToSrf, srf_engine::QOS_COMMAND, Reliability::BestEffort, {}},
  };
}

std::vector<std::string> Ros2Bridge::supported_services() {
  std::vector<std::string> names;
  for (const auto& [name, make] : Impl::service_table()) {
    (void)make;
    names.push_back(name);
  }
  return names;
}

std::vector<std::string> Ros2Bridge::supported_actions() {
  std::vector<std::string> names;
  for (const auto& [name, make] : Impl::action_table()) {
    (void)make;
    names.push_back(name);
  }
  return names;
}

std::vector<std::string> Ros2Bridge::supported_types() {
  std::vector<std::string> names;
  for (const auto& [name, make] : Impl::table()) {
    (void)make;
    names.push_back(name);
  }
  return names;
}

Ros2Bridge::Ros2Bridge(Ros2BridgeOptions options) : impl_(std::make_unique<Impl>(std::move(options))) {}

Ros2Bridge::~Ros2Bridge() { shutdown(); }

void Ros2Bridge::start(srf_engine::Context& context) { impl_->start(context); }

void Ros2Bridge::shutdown() { impl_->shutdown(); }

}  // namespace ros2_bridge_srf
