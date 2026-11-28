# AMR bringup troubleshooting

Each launch prints its component log directory under `~/.ros/amr-bringup/pi` or `~/.ros/amr-bringup/laptop` and the ROS launch log directory. Use the directory printed for the session you are investigating.

| Symptom | Where to look and what to check |
| --- | --- |
| Pi cannot open UART | Read `1-passive-bridge.log`. Check `ls -l /dev/serial0`, account access, the Pi serial console and previous UART owners. The ESP32 and LiDAR each need a different device. A V3.3 link must complete safe startup and report verified STOP. |
| Scan unavailable, wrong scan mode or an unexpected gap | Read `rplidar_composition-*.log` in the ROS launch logs and check the startup mode. Confirm the correct serial port and baud rate. Read the laptop feedback preflight JSONL for header-to-write age, interval and delivery. |
| LiDAR works but odometry or TF is missing | Inspect `wheel_odometry-*.log`, `joint_telemetry_*.log` and `robot_state_publisher_*.log`. Require one publisher each for `/joint_states`, `/odom` and `/scan`. Check for an old bridge, state publisher or SLAM instance. |
| AMCL or Nav2 remains pending | Check the public readiness line for inactive lifecycle nodes and missing transforms. Inspect the `amcl_*.log`, `bt_navigator_*.log`, `controller_server_*.log` and map server logs. Verify the map YAML and image, initialize AMCL with **2D Pose Estimate**, and compare the live scan to the map. |
| Preflight returns 1 or 2 | Read `activation-*-feedback-preflight.log` and its matching `.jsonl`. Exit 1 reports a missing, invalid or stale sensor. Exit 2 reports insufficient margin for downstream Pi clock lead and skew. Keep motor power isolated and address the named sensor or delay source. |
| Adapter has no first status | Check `*-adapter.log` for relative startup milestones. The five-second startup deadline covers imports, ROS and DDS initialization, the UDP bind and the first observer timer tick. The activation error includes the worker PID, elapsed time and last stage. An empty log with no Python entry usually points to interpreter startup, an import before the entry point or an early process exit. |
| Worker status becomes stale after initialization | The one-second observer deadline applies after the first valid report. Check Bridge/Adapter logs for a fault, process exit or scheduling stall. Verify final STOP before starting a fresh session. |
| LiDAR enumerates but cannot start scanning | A visible CP2102 on `/dev/ttyUSB0` confirms the USB serial interface. For `SL_RESULT_OPERATION_TIMEOUT` or `Can not start scan`, check LiDAR power and connections with drive-motor power isolated. Retry the same profile once after restoring the sensor connection and look for **Sensitivity** in the driver log. |
| Pi logs undervoltage or reports historical throttling | Read `vcgencmd get_throttled` and `journalctl -k -b --no-pager` on the Pi. `0x50000` records prior undervoltage and throttling. Check the Pi's supply and cable while keeping drive-motor power isolated. [Raspberry Pi diagnostic flags](https://www.raspberrypi.com/documentation/computers/os.html#vcgencmd) |
| Activation connection closes | Read `activation-*-ssh.log` and `activation-*-error.log` alongside the Pi launch log. The Pi's two-second heartbeat deadline applies independently of the SSH transport. Wait for verified STOP before restarting the Pi launch. |
| RViz exits with a Snap GLIBC symbol error | Start the laptop launch from a regular Ubuntu terminal environment. If launching from a Snap IDE terminal, run `unset GTK_PATH GDK_PIXBUF_MODULE_FILE` and `export XDG_DATA_DIRS=/usr/local/share:/usr/share` before sourcing ROS and retrying. |
| AMCL no-motion service acknowledges without a newer pose | Check the AMCL log and `activation-*-amcl-refinement.log`, then verify the initial pose and live scan alignment in RViz. The optional request does not replace the alignment check. |
| Activation reports `Operator confirmation declined` | `VERIFY_STATIONARY` is the first prompt. With `--refine-amcl`, type `VERIFY_ALIGNMENT` at the second prompt after checking RViz. A declined confirmation after the stationary worker is staged shuts down the Pi stack, including the scan publisher. Check final STOP and restore the Pi launch before a new activation. |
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

## LiDAR startup recovery

With drive-motor power isolated and activation closed, check for a serial owner and sample `vcgencmd get_throttled` on the Pi. `0x50000` has historical flags only. `0x50005` adds current undervoltage and current throttling. Use a short series of samples and check the kernel log for new events during the attempt. [Raspberry Pi throttling flags](https://www.raspberrypi.com/documentation/computers/os.html#vcgencmd)

Run this read-only check on the Pi. The kernel log can show a new power event between the last sample and the log query.

```bash
power_check_started=$(date '+%Y-%m-%d %H:%M:%S')
fuser -v /dev/ttyUSB0 /dev/serial0 2>/dev/null || true
for sample in {1..40}; do
    reading=$(vcgencmd get_throttled) || break
    printf '%s %s current_mask=0x%x\n' "$(date +%T.%3N)" "$reading" "$(( ${reading#*=} & 7 ))"
    sleep .5
done
journalctl -k --since "$power_check_started" --no-pager -o short-iso |
    grep -Ei 'voltage|cp210x|disconnect' || true
```

1. Confirm the previous LiDAR driver has exited and `fuser -v /dev/ttyUSB0` shows no owner. Keep the serial cable connected for driver retries.
2. With current power flags clear, run the driver by itself with the configured serial port, baud, frame and scan mode. Allow up to three startup attempts, with 2 s before the second and 4 s before the third. Allow up to 12 s per attempt to observe several valid scans with advancing, recent timestamps. Check process exit and port release before each retry. End the probe if active undervoltage or throttling persists, and record new kernel power events.
3. After a successful standalone probe, stop it and verify port release before one consolidated launch. Check both the Pi's verified STOP and fresh public scan delivery before setting the initial pose in RViz. Start Terminal 3 only after `Public feedback verified`. Monitor power flags and new kernel events through stationary preflight, ownership and final STOP.

The consolidated launcher currently treats any LiDAR process exit as critical. A future integrated startup retry should finish before the Bridge can stage an activation session, and end as soon as the first healthy scan window is observed. Keep runtime LiDAR failure on the existing verified STOP path.

## Legacy teleop transport

The prior distributed mouse teleop path intermittently faulted with **bridge status stream lost**. The legacy path pairs the laptop's hold-to-drive publisher with a Pi adapter and Bridge on the network-visible domain. Nav2's private Pi authority and dedicated timing link do not carry teleop. The current consolidation preserves the teleop publisher's release, focus-loss, STOP and time limits. Use the legacy opt-in only for a focused motor-isolated transport trial.

Start the Pi as in [Quick Start](../QUICK_START.md), adding `mode:=mapping legacy_teleop:=true` or `mode:=teleop legacy_teleop:=true`. Run the matching laptop launch and the same activation command. The first 120 s ownership check uses a STOP-only window. After successful explicit activation, hold a direction in the new window and release to stop. The existing Bridge and Adapter keep their independent watchdogs. A status gap stops the session, even when launch startup looked healthy.

Compare `status_publish_ms` in the Bridge summary with the Adapter's accepted status intervals, DDS receive/write ages, and timer execution. Record laptop and Pi clock tracking and LAN conditions. A follow-up should isolate the observed delivery gap and validate the selected publisher's original GID and write timestamp under fault injection before extending physical teleop.

Humble `teleop_twist_keyboard` produces Twist from key events and does not supply this GUI's release/focus STOP or bridge status and session checks. `teleop_twist_joy` can require an enable button but would still need the same guarded source integration and validation. Humble `twist_mux` republishes the selected Twist through its own DDS writer, which changes the observed GID and write time. The phase leaves the original publisher directly connected to the existing verification logic. [Keyboard source](https://github.com/ros2/teleop_twist_keyboard/blob/humble/teleop_twist_keyboard.py) · [Joystick enable handling](https://github.com/ros2/teleop_twist_joy/blob/humble/src/teleop_twist_joy.cpp) · [Humble twist_mux publisher](https://github.com/ros-teleop/twist_mux/blob/humble/src/twist_mux.cpp)
