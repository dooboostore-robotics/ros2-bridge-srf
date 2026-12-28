// 독립 프로세스 모드: SRF 앱(PeerNetwork)에 피어로 붙어 기본 토픽을 ROS 2와 잇는다.
//   srf_ros2_bridge_node --server 192.168.0.10:9000 [--namespace /pak] [--name srf_bridge]
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/util/args.hpp"
#include "ros2_bridge_srf/ros2_bridge.hpp"

namespace {

std::atomic<bool> running{true};

void usage(const std::string& program) {
  std::fprintf(stderr,
               "usage: %s --server HOST:PORT [--namespace NS] [--name NODE] [--config APP_YAML] [--secret-key-file FILE] [--server-public-key KEY]\n"
               "  --server      the SRF app (its PeerNetwork address, e.g. 192.168.0.10:9000)\n"
               "  --namespace   prefix of the topics on the ROS 2 side (e.g. /pak -> /pak/scan)\n"
               "  --name        name of the ROS 2 node (default srf_bridge)\n"
               "  --config      app.yaml whose network section has the keys, when the security of the app is on\n"
               "  --secret-key-file  secret key of this bridge     --server-public-key  public key of the app\n",
               program.c_str());
}

int run(const srf_engine::Args& args) {
  const auto server = args.value("--server");
  ros2_bridge_srf::Ros2BridgeOptions bridge_options;
  bridge_options.ros_namespace = args.get("--namespace");
  bridge_options.node_name = args.get("--name", bridge_options.node_name);
  srf_engine::Context::Options options;
  options.name = options.network.name = bridge_options.node_name;
  auto& network = options.network;
  network.secret_key = srf_engine::net::secret_key_argument(args);
  const auto server_public_key = args.value("--server-public-key");
  const auto config_file = args.value("--config");
  const auto config = config_file ? srf_engine::AppConfig::load(*config_file) : srf_engine::AppConfig();
  config.add_tool_network(network, false, server_public_key ? std::optional<bool>(true) : std::nullopt);
  srf_engine::net::PeerServer app_server(server.value_or(""), server_public_key.value_or(""));
  for (const auto& known : std::exchange(network.servers, {})) {  // 파일의 서버들은 열쇠를 찾는 데만 쓴다
    if (!server_public_key && known.address == app_server.address) app_server.public_key = known.public_key;
  }
  network.servers = {app_server};
  network.clients.clear(), network.fallback.reset(), network.relay = {};  // 그 파일의 App 의 것이지 이 브리지의 것이 아니다
  network.trust_known_apps = true;  // cmd_vel 을 그 앱에 낸다
  if (args.help() || !server || !args.unknown().empty()) {
    for (const auto& unknown : args.unknown()) std::fprintf(stderr, "unknown argument: %s\n", unknown.c_str());
    usage(args.program());
    return args.help() ? 0 : 2;
  }

  std::signal(SIGINT, [](int) { running = false; });
  std::signal(SIGTERM, [](int) { running = false; });
  srf_engine::App app(nullptr, std::move(options), srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>(bridge_options)));
  std::printf("[srf_ros2_bridge] server=%s namespace='%s'\n", server->c_str(), bridge_options.ros_namespace.c_str());
  while (running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  std::printf("[srf_ros2_bridge] stopped\n");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(srf_engine::Args(argc, argv));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[srf_ros2_bridge] %s\n", error.what());
    return 1;
  }
}
