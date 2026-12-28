English · [한국어](README_KO.md)

# ros2-bridge-srf — SRF ↔ ROS 2

> **In one line**: a bridge that connects SRF topics, services and actions to ROS 2. The SRF engine knows nothing about ROS; the ROS 2 libraries only end up in programs that link this package.

The [srf engine](https://github.com/dooboostore-robotics/srf-engine) **knows nothing** about other middleware. To connect to another world you attach a *bridge* that links that world's libraries — only when you use it, so its dependencies stay out of every other build. This repo is the ROS 2 bridge (ROS package `srf_ros2_bridge`): use it in-app as an `srf_engine::Extension`, or run it as a standalone process next to a ROS-free robot. Part of the [srf family](https://github.com/dooboostore-robotics/srf#readme).

## When to use it

- To view an SRF robot with ROS 2 tools such as **rviz2 · rosbag2 · `ros2 topic`**
- To drive SRF navigation with rviz2's **2D Goal Pose** (action bridge)
- To mix ROS 2 nodes (nav2 etc.) with SRF nodes

Things that don't need ROS 2 (viewing, recording, control) are covered by SRF's own tools: [viz](https://github.com/dooboostore-robotics/srf-viz/blob/main/README.md), [srf command](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md).

## Diagram

```mermaid
flowchart LR
  subgraph A["① Inside the app (one process)"]
    direction LR
    N1["SRF nodes"] -- "topics (one copy)" --> X1["Ros2Bridge<br/>(srf_engine::Extension)"]
  end
  subgraph B["② Standalone process (PC)"]
    direction LR
    X2["srf_ros2_bridge_node<br/>= App + Ros2Bridge"]
  end
  ROBOT["Robot SRF app<br/>(no ROS, --port 9000)"] -- "PeerNetwork (TCP)" --> X2
  X1 -- "rclcpp / DDS" --> ROS["ROS 2<br/>rviz2 · nav2 · ros2 CLI"]
  X2 -- "rclcpp / DDS" --> ROS
```

| Mode | When | Cost |
|---|---|---|
| **Inside the app** `srf_engine::App(..., srf_engine::extensions(std::make_unique<Ros2Bridge>()))` | When one process is enough | No serialization or TCP; one copy for message conversion |
| **Standalone process** `srf_ros2_bridge_node --server HOST:PORT` | When you want the robot ROS-free and connect only on the PC | One extra PeerNetwork hop (loopback ~0.1 ms) |

## Getting started

Copy the blocks in order. They were run as written on Ubuntu 26.04 with ROS 2 Lyrical (the `ros:lyrical` image) and, for the Docker path, on macOS with Docker Desktop.

### 1. Prerequisites

A ROS 2 installation — this repo is built and tested with **ROS 2 Lyrical on Ubuntu 26.04** (what CI uses); other distributions are not tested. Install it with the [official ROS 2 instructions](https://docs.ros.org/), then:

**Ubuntu 26.04 with ROS 2 Lyrical**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
sudo apt install -y ros-lyrical-nav2-msgs      # optional: the NavigateToPose action bridge
sudo apt install -y ros-lyrical-control-msgs   # optional: the FollowJointTrajectory action bridge
source /opt/ros/lyrical/setup.bash
```

Run `source /opt/ros/lyrical/setup.bash` in every new terminal (or add it to `~/.bashrc`).

**macOS (or any machine with Docker)** — ROS 2 is not supported natively on macOS; use the official `ros:lyrical` image. This one command does steps 2–5 inside it:

```bash
docker run --rm ros:lyrical bash -c '
  apt-get update && apt-get install -y libzstd-dev libsodium-dev ros-lyrical-nav2-msgs &&
  source /opt/ros/lyrical/setup.bash &&
  git clone https://github.com/dooboostore-robotics/ros2-bridge-srf.git && cd ros2-bridge-srf &&
  cmake -S . -B build -DBUILD_TESTING=ON && cmake --build build -j 4 && ctest --test-dir build --output-on-failure'
```

For an interactive shell instead, `docker run --rm -it ros:lyrical bash` and follow the Ubuntu blocks inside it.

### 2. Get the source

```bash
git clone https://github.com/dooboostore-robotics/ros2-bridge-srf.git && cd ros2-bridge-srf
```

### 3. Configure

```bash
cmake -S . -B build -DBUILD_TESTING=ON
```

The srf repos it needs — [srf-engine](https://github.com/dooboostore-robotics/srf-engine), plus [srf-nav](https://github.com/dooboostore-robotics/srf-nav) when `nav2_msgs` is installed and [srf](https://github.com/dooboostore-robotics/srf) (for `srf::bag`) when `rosbag2_cpp` is — are taken from a checkout next to this repo (`../srf-engine`, `-DSRF_ENGINE_DIR=…`, likewise `SRF_NAV_DIR`, `SRF_DIR`) or, when there is none, downloaded from GitHub on the first configure (`-DSRF_GIT_TAG=main`), so it needs network access. It reports `srf_ros2_bridge: nav2_msgs 있음 — NavigateToPose 액션을 잇는다` (found) or `… 없음 — 액션 잇기 없이 빌드` (built without the action bridge). It is not part of srf's workspace build, because it needs `ament_cmake`; it also builds in a colcon workspace ([`package.xml`](package.xml), package `srf_ros2_bridge`).

### 4. Build

```bash
cmake --build build -j 4
```

ROS 2 headers are heavy — a compile job can take 1–2 GB of memory — so the number of parallel jobs is capped at 4; raise it if you have the memory.

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`srf_ros2_bridge_test`: SRF ↔ ROS 2 round trips in one process).

### 6. Try it

```bash
./build/srf_ros2_bridge_node --server 127.0.0.1:9000 &
sleep 2 && ros2 node list && ros2 topic list
kill %1
```

The standalone bridge comes up as the ROS 2 node `/srf_bridge` and offers the [default topics](#default-topics) on the ROS side — `ros2 topic list` shows `/scan`, `/odom`, `/imu`, `/joint_states`, `/map`, `/tf`, `/tf_static`, `/cmd_vel`. Nothing flows until an SRF robot listens at `--server` (for example the [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator#getting-started) demo with `--server 9000`); then `ros2 topic echo /scan --qos-reliability best_effort` prints its scans and rviz2 can show them.

### 7. Use it in your project

Inside an SRF app (mode ① below), add this repo next to srf-engine and link `ros2_bridge_srf::ros2_bridge_srf` — in a CMake project that already has ROS 2 sourced:

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(srf_ros2_bridge GIT_REPOSITORY https://github.com/dooboostore-robotics/ros2-bridge-srf.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_ros2_bridge)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE ros2_bridge_srf::ros2_bridge_srf)
```

Or as git submodules under `libs/` (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does with `-D<APP>_WITH_ROS2=ON`), engine first:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/ros2-bridge-srf.git libs/ros2-bridge-srf
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/ros2-bridge-srf)
target_link_libraries(my_robot PRIVATE ros2_bridge_srf::ros2_bridge_srf)
```

`GIT_TAG main` follows the latest commit; pin a commit hash for reproducible builds.

### 8. Troubleshooting

- **`Could not find a package configuration file provided by "ament_cmake"`** — ROS 2 is not sourced in this terminal: `source /opt/ros/lyrical/setup.bash`, then configure again (delete `build/` if the first configure ran without it).
- **`ros2: command not found`** — same: source the ROS 2 setup file.
- **`ros2 topic echo /scan` prints nothing** — the bridge is not connected to a robot (check its log for the connection), or the QoS does not match: sensor topics are best effort (`--qos-reliability best_effort`).
- **Nodes on two machines don't see each other** — ROS 2 discovery: both need the same `ROS_DOMAIN_ID` and a network that passes multicast. Inside Docker add `--network host`.
- **The first configure fails while cloning** — srf-engine (and srf-nav) come from GitHub; check the network/proxy or put checkouts next to this repo.
- **`c++: fatal error: Killed signal terminated program cc1plus`** — the build ran out of memory (in Docker Desktop: the VM's memory limit). Build with fewer jobs (`-j 2`) or give Docker more memory. Never use `-j` without a number here: with the default Makefile generator it starts every compile job at once.

## Usage

### ① Inside the app

```cpp
#include "srf_engine/app.hpp"
#include "ros2_bridge_srf/ros2_bridge.hpp"

ros2_bridge_srf::Ros2BridgeOptions bridge;
bridge.ros_namespace = "/pak";          // ROS-side names: /pak/scan, /pak/odom ...

srf_engine::App app(create_nodes, options, srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>(bridge)));
```

```cmake
target_link_libraries(my_app PRIVATE ros2_bridge_srf::ros2_bridge_srf)   # add_subdirectory(../ros2-bridge-srf ros2_bridge_build) or colcon
```

- The bridge starts before the nodes, so latched topics that nodes publish during construction (`map`, `tf_static`) also reach ROS.
- Which ROS 2 it joins: `bridge.domain_id = 99` and `bridge.discovery_range = "LOCALHOST"` (`SUBNET` · `LOCALHOST` · `OFF` · `SYSTEM_DEFAULT`). They go before `ROS_DOMAIN_ID` and `ROS_AUTOMATIC_DISCOVERY_RANGE`, so that a value left in a shell does not join another robot; not set, the environment decides. `rclcpp` must not be initialized yet, or `start()` throws.
- The ROS node opens only the routes you give it. It has no `/rosout`, no `/parameter_events` and no parameter services: with `RosToSrf` topics alone, it only receives.
- If `rclcpp` is not initialized, the bridge initializes it (without installing signal handlers) and cleans it up on exit. `App` handles shutdown.

### ② Standalone process

```bash
srf_ros2_bridge_node --server 192.168.0.10:9000 --namespace /pak
ros2 topic echo /pak/scan --qos-reliability best_effort
```

| Option | Meaning |
|---|---|
| `--server HOST:PORT` | **Required.** PeerNetwork address of the SRF app |
| `--namespace NS` | Topic prefix on the ROS 2 side (`/pak` → `/pak/scan`) |
| `--name NODE` | ROS 2 node name (default `srf_bridge`) |
| `--config APP_YAML` | `app.yaml` whose `network` section has the keys, when the security of the app is on ([peer network](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network.md)) |
| `--secret-key-file FILE` · `--server-public-key KEY` | The same without a file: the secret key of this bridge · the public key of the app |
| `-h`, `--help` | Usage |

- The standalone process bridges only the **default topic list** (table below). There are no options for adding services, actions or topics; use mode ① (code) for that.
- Unlike the `srf` command, this executable does not read the `SRF_SERVER` environment variable.

### Default topics

| SRF topic | Type | Direction | QoS (ROS side) |
|---|---|---|---|
| `tf` | `tf2_msgs/TFMessage` | both | KEEP_LAST 100, reliable |
| `tf_static` | `tf2_msgs/TFMessage` | both | KEEP_LAST 100, reliable, transient local |
| `scan` | `sensor_msgs/LaserScan` | SRF → ROS | KEEP_LAST 5, best effort |
| `odom` | `nav_msgs/Odometry` | SRF → ROS | KEEP_LAST 10, reliable |
| `imu` | `sensor_msgs/Imu` | SRF → ROS | KEEP_LAST 5, best effort |
| `joint_states` | `sensor_msgs/JointState` | SRF → ROS | KEEP_LAST 10, reliable |
| `map` | `nav_msgs/OccupancyGrid` | SRF → ROS | KEEP_LAST 1, reliable, transient local |
| `cmd_vel` | `geometry_msgs/Twist` | ROS → SRF | KEEP_LAST 1, best effort (matches any publisher) |

Change the list with `Ros2BridgeOptions::topics`. Convertible types are listed by `Ros2Bridge::supported_types()` (the types above + `nav_msgs/Path`, `geometry_msgs/PoseStamped`, `geometry_msgs/PoseWithCovarianceStamped`, `std_msgs/String`, `std_msgs/Bool`). An unsupported type throws immediately in `start()`.

```cpp
bridge.topics.push_back({"goal_pose", "geometry_msgs/PoseStamped", ros2_bridge_srf::Direction::RosToSrf, srf_engine::QOS_DEFAULT});
```

`TopicRoute` fields: `topic` (SRF name) · `type` · `direction` (`SrfToRos` / `RosToSrf` / `Both`) · `qos` · `reliability` (`Reliable` / `BestEffort`) · `ros_topic` (empty = `ros_namespace + "/" + topic`).

### Services and actions

```cpp
ros2_bridge_srf::Ros2BridgeOptions bridge;
bridge.services = {
    {"enable", "std_srvs/SetBool", ros2_bridge_srf::Direction::RosToSrf},   // ROS calls → SRF service
    {"reset_map", "std_srvs/Trigger", ros2_bridge_srf::Direction::SrfToRos}, // SRF calls → ROS service
};
bridge.actions = {
    {"navigate_to_pose", "nav2_msgs/NavigateToPose", ros2_bridge_srf::Direction::RosToSrf},  // rviz2 2D Goal Pose → SRF navigation
};
```

- Services: `std_srvs/SetBool`, `std_srvs/Trigger` (`Ros2Bridge::supported_services()`). If the SRF service lives on another device, the call continues over PeerNetwork RPC.
- Actions (`supported_actions()`): `nav2_msgs/NavigateToPose` in both directions when built with nav2_msgs, and `control_msgs/FollowJointTrajectory` (the trajectory controllers of ros2_control) from SRF to ROS when built with control_msgs (the other direction is there but not tested). Feedback, results and cancellation are relayed.
- An SRF goal that goes to ROS always ends: with the result of the ROS server and its reason, or `Aborted` with a reason when the server is not there, does not answer, or goes silent. A goal that the server accepts after the bridge gave up is canceled. Closing the bridge cancels the goals it sent, and only those. A bridge that is killed cannot cancel anything.
- For goals to ROS an `ActionRoute` also has `check` (look at the goal right before it is sent; a text refuses it with that reason) and `cancel_when_gone` (cancel when the App that sent the goal disconnects; for an arm, off by default).
- Service and action callbacks wait on the other side's response, so the bridge's ROS executor runs with 4 threads (MultiThreadedExecutor). The response timeout is `call_timeout` (default 5 s).

```mermaid
sequenceDiagram
  participant RV as rviz2 (2D Goal Pose)
  participant BR as Ros2Bridge
  participant NAV as SRF navigate_to_pose
  RV->>BR: goal (nav2_msgs/NavigateToPose)
  BR->>NAV: SRF action goal
  NAV-->>BR: feedback …
  BR-->>RV: feedback …
  RV->>BR: cancel (optional)
  BR->>NAV: cancel
  NAV-->>BR: result
  BR-->>RV: result
```

## Architecture and how it works

- **QoS**: SRF's history depth (KEEP_LAST N / KEEP_ALL) and durability (TransientLocal) are applied as-is on the ROS side. Reliability (reliable/best effort) has no SRF equivalent, so it is set per route.
- **Echo prevention (bidirectional topics)**: messages received from ROS and injected into SRF are not sent back to ROS from the SRF side (checked by object identity), and messages received from SRF and published to ROS are filtered by publisher GID so they don't loop back into SRF. Messages from other ROS nodes in the same process pass through normally.
- **Time**: SRF `double` seconds ↔ ROS `builtin_interfaces/Time`.
- **Names**: SRF `scan` → ROS `<namespace>/scan`. Each route can override this with `ros_topic` / `ros_name`.
- **Header isolation**: `ros2_bridge.hpp` does not include rclcpp. App code compiles without ROS headers; ROS libraries are only pulled in at link time.

## Extending

- New message type: one line `entry<SrfType, RosType>()` in `table()` in `src/ros2_bridge.cpp` + a conversion function in `src/convert.hpp`.
- New service or action type: `service_table()` / `action_table()` in the same file.

## Caveats and limits

- Topic QoS is not read from ROS publishers (set it per route).
- Routes are always connected, even with no subscribers.
- Only `SetBool` / `Trigger` services and the `NavigateToPose` and `FollowJointTrajectory` actions are available.
- Candidates for next steps: automatic QoS, connecting only when there are subscribers, map save/load and FollowJointTrajectory types, a discovery mode that watches both graphs and connects automatically.

## Related documents

- [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family) — the other repos
- [Peer network](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network.md) — how standalone process mode connects to the robot
- [Engine concepts](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README.md) — Extension, QoS

## Source locations

- [`CMakeLists.txt`](CMakeLists.txt) · [`package.xml`](package.xml) — targets `ros2_bridge_srf::ros2_bridge_srf`, `srf_ros2_bridge_node`, `srf_bag_to_ros2`, `srf_ros2_bridge_test`
- [`include/ros2_bridge_srf/ros2_bridge.hpp`](include/ros2_bridge_srf/ros2_bridge.hpp) — option and route definitions (no rclcpp)
- [`src/ros2_bridge.cpp`](src/ros2_bridge.cpp) — conversion table, topic/service/action wiring
- [`src/convert.hpp`](src/convert.hpp) — SRF ↔ ROS message conversion
- [`src/bridge_node.cpp`](src/bridge_node.cpp) — `srf_ros2_bridge_node`
- [`test/test_ros2_bridge.cpp`](test/test_ros2_bridge.cpp) — round-trip test

## License

[MIT](LICENSE)
