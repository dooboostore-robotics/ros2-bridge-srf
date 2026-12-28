# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- `Ros2BridgeOptions::domain_id` and `discovery_range`: the ROS domain and how far to look for nodes, set by the App. They go before the environment variables.
- Korean README.
- `control_msgs/FollowJointTrajectory` action when `control_msgs` is available: srf moves the arms of a ros2_control robot.
- `ActionRoute::check`: the App looks at a goal right before it goes to ROS and can refuse it. `ActionRoute::cancel_when_gone`: a goal is canceled when the App that sent it disconnects.

### Fixed

- A goal sent to ROS: a failed or canceled goal brings the result and the reason of the server; a server that dies or goes silent ends the goal instead of leaving it waiting; a goal accepted after the timeout is canceled; closing the bridge cancels the goals it sent; feedback that comes with the result no longer touches freed memory; a new goal does not wait for the running one.

### Removed

- The `/rosout` and `/parameter_events` publishers and the parameter and type description services of the bridge's ROS node: it opens only the routes it was given.

### Changed

- Follows the current srf-engine (peer protocol 19): `srf_ros2_bridge_node` takes `--server` (was `--robot`) and keys (`--config`, `--secret-key-file`, `--server-public-key`) instead of `--token`, and refuses arguments it does not know.
- The tests run in ROS domain 77 on this computer only, so that they never publish into a ROS 2 system that is running.
- Header, namespace and CMake target renamed to `ros2_bridge_srf`: `ros2_bridge_srf/ros2_bridge.hpp`, `ros2_bridge_srf::` and `ros2_bridge_srf::ros2_bridge_srf` (were `srf/bridges/ros2/`, `srf::ros2`, `srf::ros2_bridge`); the ROS package and executables keep their names. Engine types are `srf_engine::` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.
- One-step build: srf-engine, srf-nav and srf are fetched from GitHub when they are not next to the repo (`SRF_GIT_TAG`).

### Added

- ROS 2 bridge library (`srf::ros2_bridge`): an `srf::Extension` that connects srf topics, services and actions to ROS 2; the header does not include rclcpp.
- Standalone bridge (`srf_ros2_bridge_node`) that joins an srf robot as a peer and relays to ROS 2.
- NavigateToPose action bridge when `nav2_msgs` is available.
- `srf_bag_to_ros2`: converts srf bags (MCAP, srf encoding) to ROS 2 bags when `rosbag2_cpp` is available.
- Tests (`srf_ros2_bridge_test`).

### Changed

- The NavigateToPose bridge takes its srf types from [srf-nav](https://github.com/dooboostore-robotics/srf-nav) (`srf/nav/msgs.hpp`, namespace `srf::nav`; they used to be `srf/msgs/nav2_msgs.hpp` in srf-engine) and registers srf-nav's wire codecs, so the srf side of the action can be on another peer. With `nav2_msgs` found, CMake adds srf-nav (`SRF_NAV_DIR`, default `../srf-nav`).
