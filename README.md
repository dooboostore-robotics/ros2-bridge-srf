# ros2-bridge-srf — SRF ↔ ROS 2

> **In one line**: a bridge that connects SRF topics, services and actions to ROS 2. The SRF engine knows nothing about ROS; the ROS 2 libraries only end up in programs that link this package.

The [srf engine](https://github.com/dooboostore-robotics/srf-engine) **knows nothing** about other middleware. To connect to another world you attach a *bridge* that links that world's libraries — only when you use it, so its dependencies stay out of every other build. This repo is the ROS 2 bridge (ROS package `srf_ros2_bridge`): use it in-app as an `srf::Extension`, or run it as a standalone process next to a ROS-free robot. Part of the [srf family](https://github.com/dooboostore-robotics/srf#readme).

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
    N1["SRF nodes"] -- "topics (one copy)" --> X1["Ros2Bridge<br/>(srf::Extension)"]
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
| **Inside the app** `srf::App(..., srf::extensions(std::make_unique<Ros2Bridge>()))` | When one process is enough | No serialization or TCP; one copy for message conversion |
| **Standalone process** `srf_ros2_bridge_node --robot HOST:PORT` | When you want the robot ROS-free and connect only on the PC | One extra PeerNetwork hop (loopback ~0.1 ms) |

## Build

Build it on its own in an environment with ROS 2 (tested on Lyrical). It is not part of srf's workspace build, because it needs `ament_cmake`.

```bash
source /opt/ros/<distro>/setup.bash
git clone https://github.com/dooboostore-robotics/ros2-bridge-srf.git && cd ros2-bridge-srf
cmake -S . -B build -DBUILD_TESTING=ON && cmake --build build -j && ./build/srf_ros2_bridge_test   # SRF↔ROS round trip in one process
```

The srf repos it needs — srf-engine, plus srf-nav when `nav2_msgs` is installed and srf (for `srf::bag`) when `rosbag2_cpp` is — are taken from a checkout next to this repo (`../srf-engine`, `-DSRF_ENGINE_DIR=…`, likewise `SRF_NAV_DIR`, `SRF_DIR`) or, when there is none, fetched from GitHub on the first configure (`-DSRF_GIT_TAG=main`).

- You can also put it in a colcon workspace ([`package.xml`](package.xml), package name `srf_ros2_bridge`).
- If `nav2_msgs` is available, the `NavigateToPose` action bridge is built too (`apt install ros-<distro>-nav2-msgs`). Its srf side (`srf/nav/msgs.hpp`, the wire codec) comes from [srf-nav](https://github.com/dooboostore-robotics/srf-nav) (next to this repo, `-DSRF_NAV_DIR`, or fetched). Otherwise it builds without actions, and CMake says so.

## Usage

### ① Inside the app

```cpp
#include "srf/app.hpp"
#include "srf/bridges/ros2/ros2_bridge.hpp"

srf::ros2::Ros2BridgeOptions bridge;
bridge.ros_namespace = "/pak";          // ROS-side names: /pak/scan, /pak/odom ...

srf::App app(create_nodes, options, srf::extensions(std::make_unique<srf::ros2::Ros2Bridge>(bridge)));
```

```cmake
target_link_libraries(my_app PRIVATE srf::ros2_bridge)   # add_subdirectory(../ros2-bridge-srf ros2_bridge_build) or colcon
```

- The bridge starts before the nodes, so latched topics that nodes publish during construction (`map`, `tf_static`) also reach ROS.
- If `rclcpp` is not initialized, the bridge initializes it (without installing signal handlers) and cleans it up on exit. `App` handles shutdown.

### ② Standalone process

```bash
srf_ros2_bridge_node --robot 192.168.0.10:9000 --namespace /pak
ros2 topic echo /pak/scan --qos-reliability best_effort
```

| Option | Meaning |
|---|---|
| `--robot HOST:PORT` | **Required.** PeerNetwork address of the SRF app |
| `--namespace NS` | Topic prefix on the ROS 2 side (`/pak` → `/pak/scan`) |
| `--name NODE` | ROS 2 node name (default `srf_bridge`) |
| `--token TOKEN` | When the robot requires token authentication |
| `-h`, `--help` | Usage |

- The standalone process bridges only the **default topic list** (table below). There are no options for adding services, actions or topics; use mode ① (code) for that.
- Unlike the `srf` command, this executable does not read the `SRF_ROBOT` / `SRF_TOKEN` environment variables.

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
bridge.topics.push_back({"goal_pose", "geometry_msgs/PoseStamped", srf::ros2::Direction::RosToSrf, srf::QOS_DEFAULT});
```

`TopicRoute` fields: `topic` (SRF name) · `type` · `direction` (`SrfToRos` / `RosToSrf` / `Both`) · `qos` · `reliability` (`Reliable` / `BestEffort`) · `ros_topic` (empty = `ros_namespace + "/" + topic`).

### Services and actions

```cpp
srf::ros2::Ros2BridgeOptions bridge;
bridge.services = {
    {"enable", "std_srvs/SetBool", srf::ros2::Direction::RosToSrf},   // ROS calls → SRF service
    {"reset_map", "std_srvs/Trigger", srf::ros2::Direction::SrfToRos}, // SRF calls → ROS service
};
bridge.actions = {
    {"navigate_to_pose", "nav2_msgs/NavigateToPose", srf::ros2::Direction::RosToSrf},  // rviz2 2D Goal Pose → SRF navigation
};
```

- Services: `std_srvs/SetBool`, `std_srvs/Trigger` (`Ros2Bridge::supported_services()`). If the SRF service lives on another device, the call continues over PeerNetwork RPC.
- Actions: `nav2_msgs/NavigateToPose` (`supported_actions()`) — only when built with nav2_msgs available. Feedback, results and cancellation are relayed in both directions.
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
- Only `SetBool` / `Trigger` services and the `NavigateToPose` action are available.
- Candidates for next steps: automatic QoS, connecting only when there are subscribers, map save/load and FollowJointTrajectory types, a discovery mode that watches both graphs and connects automatically.

## Related documents

- [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family) — the other repos
- [Peer network](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network.md) — how standalone process mode connects to the robot
- [Engine concepts](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README.md) — Extension, QoS

## Source locations

- [`CMakeLists.txt`](CMakeLists.txt) · [`package.xml`](package.xml) — targets `srf::ros2_bridge`, `srf_ros2_bridge_node`, `srf_bag_to_ros2`, `srf_ros2_bridge_test`
- [`include/srf/bridges/ros2/ros2_bridge.hpp`](include/srf/bridges/ros2/ros2_bridge.hpp) — option and route definitions (no rclcpp)
- [`src/ros2_bridge.cpp`](src/ros2_bridge.cpp) — conversion table, topic/service/action wiring
- [`src/convert.hpp`](src/convert.hpp) — SRF ↔ ROS message conversion
- [`src/bridge_node.cpp`](src/bridge_node.cpp) — `srf_ros2_bridge_node`
- [`test/test_ros2_bridge.cpp`](test/test_ros2_bridge.cpp) — round-trip test

## License

[MIT](LICENSE)
