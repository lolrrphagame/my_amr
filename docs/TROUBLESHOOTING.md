# Phase 6F.1 troubleshooting

Each launch prints its component log directory under `~/.ros/amr-bringup/pi` or `~/.ros/amr-bringup/laptop` and the ROS launch log directory. Use the directory printed for the session you are investigating.

| Symptom | Where to look and what to check |
| --- | --- |
| Pi cannot open UART | Read `1-passive-bridge.log`. Check `ls -l /dev/serial0`, account access, the Pi serial console and previous UART owners. The ESP32 and LiDAR each need a different device. A V3.3 link must complete safe startup and report verified STOP. |
| Scan unavailable, wrong scan mode or an unexpected gap | Read `rplidar_composition-*.log` in the ROS launch logs and check the startup mode. Confirm the correct serial port and baud rate. Read the laptop feedback preflight JSONL for header-to-write age, interval and delivery. |
| LiDAR works but odometry or TF is missing | Inspect `wheel_odometry-*.log`, `joint_telemetry_*.log` and `robot_state_publisher_*.log`. Require one publisher each for `/joint_states`, `/odom` and `/scan`. Check for an old bridge, state publisher or SLAM instance. |
| AMCL or Nav2 remains pending | Check the public readiness line for inactive lifecycle nodes and missing transforms. Inspect the `amcl_*.log`, `bt_navigator_*.log`, `controller_server_*.log` and map server logs. Verify the map YAML and image, initialize AMCL with **2D Pose Estimate**, and compare the live scan to the map. |
| Preflight returns 1 or 2 | Read `activation-*-feedback-preflight.log` and its matching `.jsonl`. Exit 1 reports a missing, invalid or stale sensor. Exit 2 reports insufficient margin for downstream Pi clock lead and skew. Keep motor power isolated and address the named sensor or delay source. |
| SSH, clock or owner check fails | Read `activation-*-laptop-clock.log`, `activation-*-pi-clock.log`, `*-adapter.log` and `activation-*-source.log`. Verify the trusted LAN, address pair, SSH host key, clock tracking and selected domains. The Nav2 source requires one local `/controller_server` writer on `/amr/nav2_cmd_vel`. Pi UDP port 46011 and laptop UDP port 46010 belong to this source/adapter pair. |
| Goal reaches RViz but motion is inhibited | Check the adapter and source logs and the Pi authorization/STOP line. Wait for motion authorization, cancel unresolved actions and send a new single **Nav2 Goal**. The Pi checks the executing goal's acceptance time against the new owner cutoff. RViz **2D Pose Estimate** changes localization and sends no goal. |
| Critical process or activation exits | Check the component just before the shutdown line and wait for final verified STOP in Terminal 1. Use the physical cutoff if unverified. Cancel any remaining goal in the RViz panel. Correct the fault before starting a new Pi and activation session. |

Public diagnostics from an additional laptop terminal when needed

```bash
source /opt/ros/humble/setup.bash
source ~/dev_ws/install/setup.bash
ros2 launch my_amr diagnostics.launch.py
```

Private status on the Pi when needed

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ros2 topic echo --once --qos-reliability best_effort /amr_bridge/status
```

Keep private status and session identifiers on the Pi. To inspect public ownership on the laptop use `ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 ros2 topic info -v /amr/nav2_cmd_vel`. For cancellation when RViz is unavailable, use the public domain and `ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'`. Wait for a terminal action status before starting another motion session.

## Legacy teleop transport

The prior distributed mouse teleop path intermittently faulted with **bridge status stream lost**. The legacy path pairs the laptop's hold-to-drive publisher with a Pi adapter and Bridge on the network-visible domain. Nav2's private Pi authority and dedicated timing link do not carry teleop. The current consolidation preserves the teleop publisher's release, focus-loss, STOP and time limits. Use the legacy opt-in only for a focused motor-isolated transport trial.

Start the Pi as in [Quick Start](../QUICK_START.md), adding `mode:=mapping legacy_teleop:=true` or `mode:=teleop legacy_teleop:=true`. Run the matching laptop launch and the same activation command. The first 120 s ownership check uses a STOP-only window. After successful explicit activation, hold a direction in the new window and release to stop. The existing Bridge and Adapter keep their independent watchdogs. A status gap stops the session, even when launch startup looked healthy.

Compare `status_publish_ms` in the Bridge summary with the Adapter's accepted status intervals, DDS receive/write ages, and timer execution. Record laptop and Pi clock tracking and LAN conditions. A follow-up should isolate the observed delivery gap and validate the selected publisher's original GID and write timestamp under fault injection before extending physical teleop.

Humble `teleop_twist_keyboard` produces Twist from key events and does not supply this GUI's release/focus STOP or bridge status and session checks. `teleop_twist_joy` can require an enable button but would still need the same guarded source integration and validation. Humble `twist_mux` republishes the selected Twist through its own DDS writer, which changes the observed GID and write time. The phase leaves the original publisher directly connected to the existing verification logic. [Keyboard source](https://github.com/ros2/teleop_twist_keyboard/blob/humble/teleop_twist_keyboard.py) · [Joystick enable handling](https://github.com/ros2/teleop_twist_joy/blob/humble/src/teleop_twist_joy.cpp) · [Humble twist_mux publisher](https://github.com/ros-teleop/twist_mux/blob/humble/src/twist_mux.cpp)
