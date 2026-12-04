# Agentic Toolkit (Skills & MCP Servers)

Recommended AI-agent **skills** and **Model Context Protocol (MCP) servers** for developing, debugging, and evaluating the **Optimus** ROS 2 Humble & Gazebo Fortress stack.

> **Easiest way to install:** Copy the links below, paste them into your favorite coding agent (Claude Code, Antigravity, Codex, etc.), and ask it to install and configure them for you.

---

## 1. Agent Skills

| Skill Pack | Source | How It Helps in Optimus |
|---|---|---|
| **ROS 2 Engineering Skills** | [`dbwls99706/ros2-engineering-skills`](https://github.com/dbwls99706/ros2-engineering-skills.git) | Guides `rclcpp`/`rclpy` node design, `colcon`/`ament` builds, QoS/DDS matching, `tf2`/URDF conventions, sensor pipelines, and hardware safety checks across `optimus_control`, `optimus_perception`, and `optimus_planning`. |
| **Robotics Agent Skills** | [`arpitg1304/robotics-agent-skills`](https://github.com/arpitg1304/robotics-agent-skills) | Reusable robotics workflows for bringup, simulation, navigation/control patterns, and hardware/safety checklists. |
| **Robium** | [`robium-ai/robium`](https://github.com/robium-ai/robium/tree/main) | Structured ROS 2, Gazebo, visualization (RViz2/Foxglove/PlotJuggler), L0–L6 testing, and Milestone 2 sim-to-real workflows aligned with Optimus's verification ladder. |
| **Agentic Robotics** | [`jewel-nath/agentic-robotics`](https://github.com/jewel-nath/agentic-robotics) | Agentic robotics patterns and tooling for autonomous system development, simulation, and multi-step debugging. |
| **Superpowers** | [`obra/superpowers`](https://github.com/obra/superpowers) | Disciplined engineering workflows—brainstorming, implementation planning, test-driven development (L1 tests), systematic debugging, and verification-before-completion before opening PRs. |

---

## 2. MCP Servers

| MCP Server | Source | How It Helps in Optimus |
|---|---|---|
| **rosbag-mcp** | [`rosbag-mcp` (PyPI)](https://pypi.org/project/rosbag-mcp/) | Offline analysis of MCAP rosbags recorded with `scripts/record_bag.sh`: inspect topic schemas/stats, TF trees, IMU drift, trajectory plots, logs, and camera frames during `perception_bag` and post-run debugging. |
| **amazing-ros2-mcp** | [`proxi666/amazing-ros2-mcp`](https://github.com/proxi666/amazing-ros2-mcp.git) | Live ROS 2 graph inspection during `sim_bringup.launch.py`: list nodes/topics/services/actions, echo `/environment/state`, `/mission/status`, or `/odometry/filtered`, call `/mission/start\|stop\|reset`, and grab camera frames. |
| **ros-mcp-server** | [`robotmcp/ros-mcp-server`](https://github.com/robotmcp/ros-mcp-server) | Live robot/ROS 2 connectivity for topic pub/sub, service/action calls, parameter inspection/tuning (`ekf.yaml`, `control_params.yaml`), and saved image viewing in sim and Milestone 2 hardware. |
| **gazebo-mcp** | [`kvgork/gazebo-mcp`](https://github.com/kvgork/gazebo-mcp) | Direct Gazebo simulation control during L3 `dev_mode` testing: pause/unpause/reset/step the world, inspect or set robot/obstacle poses in `task1_world.sdf` and `task2_world.sdf`, and snapshot sensor streams. |
| **Context7** | [`upstash/context7`](https://github.com/upstash/context7) | Up-to-date documentation and API reference lookup for ROS 2 Humble, `rclcpp`/`rclpy`, `robot_localization`, OpenCV, PyQt5, and Eigen without relying on stale training-cutoff APIs. |
