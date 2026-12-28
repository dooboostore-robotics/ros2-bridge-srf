[English](README.md) · 한국어

# ros2-bridge-srf — SRF ↔ ROS 2

> **한 줄로**: SRF 의 토픽 · 서비스 · 액션을 ROS 2 와 잇는 다리. SRF 엔진은 ROS 를 모른다. ROS 2 라이브러리는 이 패키지를 링크한 프로그램에만 들어간다.

[srf 엔진](https://github.com/dooboostore-robotics/srf-engine/blob/main/README_KO.md) 은 다른 미들웨어를 **전혀 모른다**. 다른 세계와 이으려면 그쪽 라이브러리를 링크하는 *다리* 를 붙인다. 쓸 때만 붙이므로 그 의존성이 다른 빌드에 들어가지 않는다. 이 저장소가 ROS 2 다리다 (ROS 패키지 이름 `srf_ros2_bridge`). 앱 안에서 `srf_engine::Extension` 으로 쓰거나, ROS 가 없는 로봇 옆에 따로 도는 프로세스로 띄운다. [srf 가족](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md) 의 하나다.

## 언제 쓰나

- SRF 로봇을 **rviz2 · rosbag2 · `ros2 topic`** 같은 ROS 2 도구로 볼 때
- rviz2 의 **2D Goal Pose** 로 SRF 내비게이션을 부릴 때 (액션 잇기)
- ROS 2 노드 (nav2 등) 와 SRF 노드를 섞어 쓸 때

ROS 2 가 필요 없는 일 (보기 · 녹화 · 조종) 은 SRF 의 도구로 한다: [viz](https://github.com/dooboostore-robotics/srf-viz/blob/main/README_KO.md), [srf 명령](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli_KO.md).

## 그림

```mermaid
flowchart LR
  subgraph A["① 앱 안에서 (프로세스 하나)"]
    direction LR
    N1["SRF 노드"] -- "토픽 (복사 한 번)" --> X1["Ros2Bridge<br/>(srf_engine::Extension)"]
  end
  subgraph B["② 따로 도는 프로세스 (PC)"]
    direction LR
    X2["srf_ros2_bridge_node<br/>= App + Ros2Bridge"]
  end
  ROBOT["로봇의 SRF 앱<br/>(ROS 없음, --port 9000)"] -- "PeerNetwork (TCP)" --> X2
  X1 -- "rclcpp / DDS" --> ROS["ROS 2<br/>rviz2 · nav2 · ros2 CLI"]
  X2 -- "rclcpp / DDS" --> ROS
```

| 방식 | 언제 | 드는 것 |
|---|---|---|
| **앱 안에서** `srf_engine::App(..., srf_engine::extensions(std::make_unique<Ros2Bridge>()))` | 프로세스 하나로 충분할 때 | 직렬화도 TCP 도 없다. 메시지를 바꾸며 한 번 복사 |
| **따로 도는 프로세스** `srf_ros2_bridge_node --server HOST:PORT` | 로봇에는 ROS 를 두지 않고 PC 에서만 이을 때 | PeerNetwork 를 한 번 더 거친다 (같은 PC 안에서 약 0.1 ms) |

## 시작하기

차례대로 복사해 넣는다. Ubuntu 26.04 와 ROS 2 Lyrical (`ros:lyrical` 이미지) 에서, Docker 길은 macOS 의 Docker Desktop 에서 적힌 그대로 돌려 봤다.

### 1. 준비

ROS 2 가 깔려 있어야 한다. **Ubuntu 26.04 의 ROS 2 Lyrical** 로 빌드하고 시험한다 (CI 도 이것이다). 다른 배포판은 시험하지 않았다. [ROS 2 공식 안내](https://docs.ros.org/) 대로 깔고:

**Ubuntu 26.04 와 ROS 2 Lyrical**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
sudo apt install -y ros-lyrical-nav2-msgs      # 없어도 된다: NavigateToPose 액션 잇기
source /opt/ros/lyrical/setup.bash
```

`source /opt/ros/lyrical/setup.bash` 는 새 터미널마다 한다 (또는 `~/.bashrc` 에 넣는다).

**macOS (또는 Docker 가 있는 아무 컴퓨터)** — ROS 2 는 macOS 를 바로 지원하지 않는다. 공식 `ros:lyrical` 이미지를 쓴다. 이 명령 하나가 그 안에서 2–5 단계를 한다:

```bash
docker run --rm ros:lyrical bash -c '
  apt-get update && apt-get install -y libzstd-dev libsodium-dev ros-lyrical-nav2-msgs &&
  source /opt/ros/lyrical/setup.bash &&
  git clone https://github.com/dooboostore-robotics/ros2-bridge-srf.git && cd ros2-bridge-srf &&
  cmake -S . -B build -DBUILD_TESTING=ON && cmake --build build -j 4 && ctest --test-dir build --output-on-failure'
```

셸로 들어가려면 `docker run --rm -it ros:lyrical bash` 로 띄우고 그 안에서 Ubuntu 의 명령을 따라 한다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/ros2-bridge-srf.git && cd ros2-bridge-srf
```

### 3. 설정

```bash
cmake -S . -B build -DBUILD_TESTING=ON
```

필요한 srf 저장소는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine), `nav2_msgs` 가 있으면 [srf-nav](https://github.com/dooboostore-robotics/srf-nav), `rosbag2_cpp` 가 있으면 [srf](https://github.com/dooboostore-robotics/srf) (`srf::bag`) 다. 이 저장소 옆에 받아 둔 것을 쓰고 (`../srf-engine`, `-DSRF_ENGINE_DIR=…`, 같은 꼴로 `SRF_NAV_DIR` · `SRF_DIR`), 없으면 첫 설정 때 GitHub 에서 받으므로 (`-DSRF_GIT_TAG=main`) 네트워크가 있어야 한다. `srf_ros2_bridge: nav2_msgs 있음 — NavigateToPose 액션을 잇는다` 또는 `… 없음 — 액션 잇기 없이 빌드` 라고 알린다. `ament_cmake` 가 필요해서 srf 의 작업공간 빌드에는 들어 있지 않다. colcon 작업공간에서도 빌드된다 ([`package.xml`](package.xml), 패키지 `srf_ros2_bridge`).

### 4. 빌드

```bash
cmake --build build -j 4
```

ROS 2 헤더는 무겁다. 컴파일 하나가 메모리 1–2 GB 를 쓰기도 해서 나란히 도는 수를 4 로 묶었다. 메모리가 넉넉하면 올린다.

### 5. 시험

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1` 이 나오면 된다 (`srf_ros2_bridge_test`: 한 프로세스 안에서 SRF ↔ ROS 2 를 오간다).

### 6. 돌려 보기

```bash
./build/srf_ros2_bridge_node --server 127.0.0.1:9000 &
sleep 2 && ros2 node list && ros2 topic list
kill %1
```

따로 도는 다리는 ROS 2 노드 `/srf_bridge` 로 뜨고 ROS 쪽에 [기본 토픽](#기본-토픽) 을 연다. `ros2 topic list` 에 `/scan` · `/odom` · `/imu` · `/joint_states` · `/map` · `/tf` · `/tf_static` · `/cmd_vel` 이 보인다. `--server` 에 SRF 로봇이 없으면 아무것도 흐르지 않는다. [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator/blob/main/README_KO.md) 데모를 `--server 9000` 으로 띄우면 `ros2 topic echo /scan --qos-reliability best_effort` 가 스캔을 찍고 rviz2 로도 볼 수 있다.

### 7. 내 프로젝트에서 쓰기

SRF 앱 안에서 쓰려면 (아래 ①) srf-engine 옆에 이 저장소를 더하고 `ros2_bridge_srf::ros2_bridge_srf` 를 링크한다. ROS 2 를 source 한 셸의 CMake 프로젝트에서:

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

또는 `libs/` 아래 git 서브모듈로 둔다 ([srf-examples](https://github.com/dooboostore-robotics/srf-examples) 가 `-D<APP>_WITH_ROS2=ON` 으로 하는 꼴). 엔진이 먼저다:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/ros2-bridge-srf.git libs/ros2-bridge-srf
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/ros2-bridge-srf)
target_link_libraries(my_robot PRIVATE ros2_bridge_srf::ros2_bridge_srf)
```

`GIT_TAG main` 은 마지막 커밋을 따라간다. 언제나 같은 빌드가 필요하면 커밋 해시를 적는다.

### 8. 안 될 때

- **`Could not find a package configuration file provided by "ament_cmake"`** — 이 터미널에서 ROS 2 를 source 하지 않았다. `source /opt/ros/lyrical/setup.bash` 뒤에 다시 설정한다 (처음에 그것 없이 설정했으면 `build/` 를 지운다).
- **`ros2: command not found`** — 같은 까닭이다. ROS 2 의 setup 파일을 source 한다.
- **`ros2 topic echo /scan` 이 아무것도 안 찍는다** — 다리가 로봇에 붙지 않았거나 (로그에서 연결을 본다) QoS 가 맞지 않는다. 센서 토픽은 best effort 다 (`--qos-reliability best_effort`).
- **두 컴퓨터의 노드가 서로 안 보인다** — ROS 2 의 찾기 문제다. 둘의 `ROS_DOMAIN_ID` 가 같고 네트워크가 멀티캐스트를 넘겨야 한다. Docker 안에서는 `--network host` 를 붙인다.
- **첫 설정이 받다가 실패한다** — srf-engine (과 srf-nav) 은 GitHub 에서 온다. 네트워크 · 프록시를 보거나 이 저장소 옆에 받아 둔다.
- **`c++: fatal error: Killed signal terminated program cc1plus`** — 메모리가 모자랐다 (Docker Desktop 이면 그 VM 의 한도). 수를 줄이거나 (`-j 2`) Docker 에 메모리를 더 준다. 여기서는 `-j` 를 숫자 없이 쓰지 않는다. 기본 Makefile 생성기는 모든 컴파일을 한꺼번에 시작한다.

## 쓰는 법

### ① 앱 안에서

```cpp
#include "srf_engine/app.hpp"
#include "ros2_bridge_srf/ros2_bridge.hpp"

ros2_bridge_srf::Ros2BridgeOptions bridge;
bridge.ros_namespace = "/pak";          // ROS 쪽 이름: /pak/scan, /pak/odom ...

srf_engine::App app(create_nodes, options, srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>(bridge)));
```

```cmake
target_link_libraries(my_app PRIVATE ros2_bridge_srf::ros2_bridge_srf)   # add_subdirectory(../ros2-bridge-srf ros2_bridge_build) 또는 colcon
```

- 다리가 노드보다 먼저 뜨므로, 노드가 만들어지며 내는 latched 토픽 (`map` · `tf_static`) 도 ROS 로 간다.
- 어느 ROS 2 에 붙나: `bridge.domain_id = 99` 와 `bridge.discovery_range = "LOCALHOST"` (`SUBNET` · `LOCALHOST` · `OFF` · `SYSTEM_DEFAULT`). `ROS_DOMAIN_ID` · `ROS_AUTOMATIC_DISCOVERY_RANGE` 보다 먼저라, 셸에 남은 값 때문에 다른 로봇에 붙지 않는다. 안 적으면 환경 변수가 정한다. `rclcpp` 가 이미 켜져 있으면 못 정하므로 `start()` 가 예외를 던진다.
- ROS 노드는 적은 길만 연다. `/rosout` 도 `/parameter_events` 도 파라미터 서비스도 없다. `RosToSrf` 토픽만 적으면 받기만 한다.
- `rclcpp` 가 켜져 있지 않으면 다리가 켜고 (시그널 처리기는 달지 않는다) 끝날 때 정리한다. 끄는 일은 `App` 이 맡는다.

### ② 따로 도는 프로세스

```bash
srf_ros2_bridge_node --server 192.168.0.10:9000 --namespace /pak
ros2 topic echo /pak/scan --qos-reliability best_effort
```

| 옵션 | 뜻 |
|---|---|
| `--server HOST:PORT` | **꼭 적는다.** SRF 앱의 PeerNetwork 주소 |
| `--namespace NS` | ROS 2 쪽 토픽 앞에 붙일 이름 (`/pak` → `/pak/scan`) |
| `--name NODE` | ROS 2 노드 이름 (기본 `srf_bridge`) |
| `--config APP_YAML` | 앱의 보안을 켰을 때, `network` 에 열쇠가 있는 `app.yaml` ([피어 네트워크](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network_KO.md)) |
| `--secret-key-file FILE` · `--server-public-key KEY` | 파일 없이 같은 것: 이 다리의 비밀 열쇠 · 앱의 공개 열쇠 |
| `-h`, `--help` | 쓰는 법 |

- 따로 도는 프로세스는 **기본 토픽 목록** (아래 표) 만 잇는다. 서비스 · 액션 · 토픽을 더하는 옵션은 없다. 그것은 ① 로 (코드에서) 한다.
- `srf` 명령과 달리 환경 변수 `SRF_SERVER` 를 읽지 않는다.

### 기본 토픽

| SRF 토픽 | 타입 | 방향 | QoS (ROS 쪽) |
|---|---|---|---|
| `tf` | `tf2_msgs/TFMessage` | 양쪽 | KEEP_LAST 100, reliable |
| `tf_static` | `tf2_msgs/TFMessage` | 양쪽 | KEEP_LAST 100, reliable, transient local |
| `scan` | `sensor_msgs/LaserScan` | SRF → ROS | KEEP_LAST 5, best effort |
| `odom` | `nav_msgs/Odometry` | SRF → ROS | KEEP_LAST 10, reliable |
| `imu` | `sensor_msgs/Imu` | SRF → ROS | KEEP_LAST 5, best effort |
| `joint_states` | `sensor_msgs/JointState` | SRF → ROS | KEEP_LAST 10, reliable |
| `map` | `nav_msgs/OccupancyGrid` | SRF → ROS | KEEP_LAST 1, reliable, transient local |
| `cmd_vel` | `geometry_msgs/Twist` | ROS → SRF | KEEP_LAST 1, best effort (어떤 발행자와도 맞는다) |

목록은 `Ros2BridgeOptions::topics` 로 바꾼다. 바꿀 수 있는 타입은 `Ros2Bridge::supported_types()` 가 알려 준다 (위의 타입과 `nav_msgs/Path`, `geometry_msgs/PoseStamped`, `geometry_msgs/PoseWithCovarianceStamped`, `std_msgs/String`, `std_msgs/Bool`). 모르는 타입이면 `start()` 가 바로 예외를 던진다.

```cpp
bridge.topics.push_back({"goal_pose", "geometry_msgs/PoseStamped", ros2_bridge_srf::Direction::RosToSrf, srf_engine::QOS_DEFAULT});
```

`TopicRoute` 의 칸: `topic` (SRF 이름) · `type` · `direction` (`SrfToRos` / `RosToSrf` / `Both`) · `qos` · `reliability` (`Reliable` / `BestEffort`) · `ros_topic` (비우면 `ros_namespace + "/" + topic`).

### 서비스와 액션

```cpp
ros2_bridge_srf::Ros2BridgeOptions bridge;
bridge.services = {
    {"enable", "std_srvs/SetBool", ros2_bridge_srf::Direction::RosToSrf},   // ROS 가 부르면 → SRF 서비스
    {"reset_map", "std_srvs/Trigger", ros2_bridge_srf::Direction::SrfToRos}, // SRF 가 부르면 → ROS 서비스
};
bridge.actions = {
    {"navigate_to_pose", "nav2_msgs/NavigateToPose", ros2_bridge_srf::Direction::RosToSrf},  // rviz2 2D Goal Pose → SRF 내비게이션
};
```

- 서비스: `std_srvs/SetBool`, `std_srvs/Trigger` (`Ros2Bridge::supported_services()`). SRF 서비스가 다른 기계에 있으면 PeerNetwork 로 이어서 부른다.
- 액션: `nav2_msgs/NavigateToPose` (`supported_actions()`). nav2_msgs 가 있는 곳에서 빌드했을 때만. 피드백 · 결과 · 취소를 양쪽으로 넘긴다.
- 서비스 · 액션 콜백은 다른 쪽의 답을 기다리므로 다리의 ROS 실행기는 스레드 4 개로 돈다 (MultiThreadedExecutor). 답을 기다리는 시간은 `call_timeout` (기본 5 초).

```mermaid
sequenceDiagram
  participant RV as rviz2 (2D Goal Pose)
  participant BR as Ros2Bridge
  participant NAV as SRF navigate_to_pose
  RV->>BR: goal (nav2_msgs/NavigateToPose)
  BR->>NAV: SRF 액션 goal
  NAV-->>BR: feedback …
  BR-->>RV: feedback …
  RV->>BR: 취소 (할 때만)
  BR->>NAV: cancel
  NAV-->>BR: result
  BR-->>RV: result
```

## 짜임과 도는 법

- **QoS**: SRF 의 이력 깊이 (KEEP_LAST N / KEEP_ALL) 와 durability (TransientLocal) 를 ROS 쪽에 그대로 쓴다. reliability (reliable / best effort) 는 SRF 에 없는 것이라 경로마다 정한다.
- **되울림 막기 (양방향 토픽)**: ROS 에서 받아 SRF 에 넣은 메시지는 SRF 쪽에서 ROS 로 되돌려 보내지 않고 (같은 객체인지 본다), SRF 에서 받아 ROS 로 낸 메시지는 발행자 GID 로 걸러 SRF 로 되돌아오지 않는다. 같은 프로세스의 다른 ROS 노드가 낸 것은 그대로 지나간다.
- **시간**: SRF 의 `double` 초 ↔ ROS 의 `builtin_interfaces/Time`.
- **이름**: SRF 의 `scan` → ROS 의 `<namespace>/scan`. 경로마다 `ros_topic` / `ros_name` 으로 바꾼다.
- **헤더 나누기**: `ros2_bridge.hpp` 는 rclcpp 를 넣지 않는다. 앱의 코드는 ROS 헤더 없이 컴파일되고 ROS 라이브러리는 링크할 때만 들어온다.

## 더하기

- 새 메시지 타입: `src/ros2_bridge.cpp` 의 `table()` 에 `entry<SrfType, RosType>()` 한 줄 + `src/convert.hpp` 에 변환 함수.
- 새 서비스 · 액션 타입: 같은 파일의 `service_table()` / `action_table()`.

## 조심할 것과 한계

- 토픽의 QoS 를 ROS 발행자에게서 읽지 않는다 (경로마다 정한다).
- 구독자가 없어도 경로는 언제나 이어져 있다.
- 서비스는 `SetBool` / `Trigger`, 액션은 `NavigateToPose` 뿐이다.
- 다음에 할 만한 것: QoS 저절로 맞추기, 구독자가 있을 때만 잇기, 지도 저장 · 불러오기와 FollowJointTrajectory 타입, 양쪽 그래프를 보고 저절로 잇는 방식.

## 관련 문서

- [srf 가족](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md) — 다른 저장소들
- [피어 네트워크](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network_KO.md) — 따로 도는 프로세스가 로봇에 붙는 길
- [엔진의 개념](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README_KO.md) — Extension, QoS

## 소스의 자리

- [`CMakeLists.txt`](CMakeLists.txt) · [`package.xml`](package.xml) — 타깃 `ros2_bridge_srf::ros2_bridge_srf`, `srf_ros2_bridge_node`, `srf_bag_to_ros2`, `srf_ros2_bridge_test`
- [`include/ros2_bridge_srf/ros2_bridge.hpp`](include/ros2_bridge_srf/ros2_bridge.hpp) — 옵션과 경로 (rclcpp 없음)
- [`src/ros2_bridge.cpp`](src/ros2_bridge.cpp) — 변환 표, 토픽 · 서비스 · 액션 잇기
- [`src/convert.hpp`](src/convert.hpp) — SRF ↔ ROS 메시지 변환
- [`src/bridge_node.cpp`](src/bridge_node.cpp) — `srf_ros2_bridge_node`
- [`test/test_ros2_bridge.cpp`](test/test_ros2_bridge.cpp) — 오가는 시험

## 라이선스

[MIT](LICENSE)
