# Phase 6F.2 physical startup reliability

## Root cause

The deployed Bridge, Adapter and supervisor sources matched the laptop at the reported baselines `b3d58ef` and `693f36e`. The old supervisor set the Adapter's last-status time immediately after spawning the process. With no first report, it stopped the worker at the one-second runtime deadline. The Bridge already gave its first report a separate startup window.

The original Pi launch log shows an Adapter stall report and then verified final stationary STOP. The Adapter log contains zero bytes. The Bridge published 2,050 status frames. Its maximum timer interval was 63.97 ms, its maximum publication time was 3.25 ms, and its median UART query was 30.77 ms. The laptop feedback preflight passed with maximum scan, odometry and localization ages of 344.11, 122.85 and 344.11 ms respectively. The local logs are under `~/amr_debug/phase6f2`. The original Pi launch log is `~/.ros/log/2026-11-28-16-38-21-804144-robot1-2440/launch.log`.

SSH timing on robot1 reproduced the failure condition in eight of eight trials of the deployed 6F.1 Adapter. The test used the actual worker and observer in an isolated Fast DDS domain, a loopback UDP peer, and the stationary Adapter with no Bridge or UART. Each first report exceeded one second. The original empty log leaves the exact last callback in the failed field run unknown.

| Measurement from worker spawn | Time |
| --- | --- |
| 6F.1 Adapter first report, eight Pi trials | 1.225–1.231 s, median 1.226 s |
| Instrumented Adapter first report, five Pi trials | 1.214–1.294 s, median 1.223 s |
| Instrumented Adapter, one representative Pi trial | Worker entry 0.160 s, control imports complete 0.264 s, ROS imports complete 0.924 s, rclpy initialized 0.925 s, DDS endpoints 1.170 s, peer socket 1.171 s, observer ready 1.173 s, first report 1.214 s |
| Patched Bridge with physical ESP32 and UART | First reports 2.344 s and 2.393 s during early passive attempts. With the LiDAR streaming and the laptop stack online, the passively supervised Bridge took 4.520 s and the staged stationary Bridge took 4.529 s. |

## Changes

| Files | Behavior |
| --- | --- |
| `my_amr/amr_bringup/{pi,processes,worker}.py` | Adapter has five seconds to emit its first valid status. The Bridge retains its existing 30-second first-status/readiness budget. The 30-second Adapter ownership check remains separate. Both workers switch to the existing strict one-second supervision as soon as the first current status arrives. The supervisor rejects stale timestamps, gaps between reports, faults, unexpected sessions and changed Adapter activation IDs. Failures include PID or exit code, elapsed time, last startup stage and component log path. |
| `my_amr/amr_bringup/activate.py`, `package.xml` | The stationary-only option runs feedback preflight and the stationary ownership check, then waits for verified STOP. The optional AMCL check uses `std_srvs/srv/Empty` and looks for a newer, fresh and valid `/amcl_pose` sample. |
| `ESP32_AMR/amr_ros2_bridge_v3_2.py`, `tools/amr_cmd_vel_adapter.py` | Startup milestones cover imports, ROS initialization, DDS endpoints, UART or UDP setup, observer installation and first report. Managed motion forwarding stays inhibited during startup and proof acquisition. The supervised release uses the existing private worker channel. |
| `my_amr/tests/test_supervision.py`, `tests/bringup_mock.py` | Covers slow startup, missing and stale status, a crash before status, a queued status hiding a runtime gap, worker faults, session mismatch, early release and shutdown order. The combined stationary-only mock path tests the AMCL option and final STOP. |

The normal workflow still requires the operator to type `ACTIVATE_MOTION`. Before forwarding, the laptop must have fresh public feedback and no unresolved Nav2 goal. The Pi requires current matching Bridge/Adapter ownership, verified local and remote clock proof and verified stationary STOP. The Adapter checks those conditions again and advances its existing cutoff when the supervisor releases forwarding. The 230 ms movement command deadline, firmware's 300 ms watchdog, hardware cutoff and other safety settings retain their existing values.

### Optional AMCL update

In navigation mode, use `ros2 run my_amr activate --refine-amcl`. Combine it with `--stationary-only` for a no-motion run. The service is requested once with motor power isolated, after a stationary STOP report and before starting the Adapter or preflight. The option checks for a recent valid AMCL pose publication following the request and then asks the operator to recheck the initial pose and scan alignment in RViz. Humble's service asks the filter to process a scan without waiting for a movement threshold. An acknowledgment or pose publication cannot establish pose accuracy. [Humble AMCL service and update callback](https://github.com/ros-navigation/navigation2/blob/humble/nav2_amcl/src/amcl_node.cpp)

## Incremental deployment

Historical note: the Phase 6F.2 deployment used the `phase6f1-bringup` branch name at that time. Close the live stack and verify STOP before copying files. The Pi backup created for the first update is `~/amr-phase6f2-predeploy.IKqpbV`. The following commands back up the current deployment on each subsequent update.

```bash
set -e
amr_pi=ubuntu@192.168.50.11
amr_control="$HOME/amr_phase_v3_work/ESP32_AMR"
cd ~/dev_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select my_amr

amr_backup=$(ssh -o BatchMode=yes -o StrictHostKeyChecking=yes "$amr_pi" '
    set -e
    backup=$(mktemp -d "$HOME/amr-phase6f2-predeploy.XXXXXX")
    cp -a "$HOME/robot_ws/src_phase6f1/my_amr/amr_bringup" "$backup/my_amr-bringup"
    cp -a "$HOME/robot_ws/src_phase6f1/my_amr/package.xml" "$backup/my_amr-package.xml"
    mkdir "$backup/control"
    cd "$HOME/amr_uart_v33_phase6f1"
    cp -a --parents amr_ros2_bridge_v3_2.py tools/amr_cmd_vel_adapter.py "$backup/control"
    printf "%s\n" "$backup"
')
printf 'Pi backup %s\n' "$amr_backup"

rsync -a -e 'ssh -o BatchMode=yes -o StrictHostKeyChecking=yes' \
    src/my_amr/amr_bringup/{activate,pi,processes,worker}.py \
    "$amr_pi:robot_ws/src_phase6f1/my_amr/amr_bringup/"
rsync -a -e 'ssh -o BatchMode=yes -o StrictHostKeyChecking=yes' \
    src/my_amr/package.xml "$amr_pi:robot_ws/src_phase6f1/my_amr/"
cd "$amr_control"
rsync -aR -e 'ssh -o BatchMode=yes -o StrictHostKeyChecking=yes' \
    ./amr_ros2_bridge_v3_2.py ./tools/amr_cmd_vel_adapter.py "$amr_pi:amr_uart_v33_phase6f1/"

ssh -o BatchMode=yes -o StrictHostKeyChecking=yes "$amr_pi" 'bash -s' <<'PI'
set -e
source /opt/ros/humble/setup.bash
source ~/robot_ws/install/setup.bash
cd ~/robot_ws
colcon --log-base log-phase6f1 build --base-paths src_phase6f1 \
    --build-base build-phase6f1 --install-base install-phase6f1 --symlink-install \
    --packages-select my_amr
source install-phase6f1/setup.bash
ros2 pkg prefix my_amr
ros2 pkg executables rplidar_ros
PI
```

Keep the existing operator profile and DDS reader. Start from closed terminals using [Quick Start](../QUICK_START.md).

## Verification

- The laptop and Pi overlays built successfully. The 121 control Python regressions, two native C suites and 19 bringup unit tests passed. The changed bringup Python files passed Flake8 and PEP 257. Package-wide `colcon test` still reports the baseline copyright and launch docstring failures.
- The existing isolated mock-UART `idle` trial passed 120.000 s of ownership, including injected scheduling and telemetry-write delays. The combined stationary-only mock also passed its AMCL update, 120 s preflight, 120 s ownership window and final verified STOP. Both recorded zero ARM or velocity frames.
- With the operator's motor isolation confirmation, the patched Pi opened the physical UART and verified stationary STOP. The LiDAR intermittently failed with `SL_RESULT_OPERATION_TIMEOUT` or `Can not start scan: 80008002`. A USB reconnect restored **Sensitivity** scans on one attempt. The operator set the initial pose, public feedback passed, and the optional request observed a fresh `/amcl_pose`. The operator later confirmed that they entered `VERIFY_STATIONARY` at the `VERIFY_ALIGNMENT` prompt, so activation exited with `Operator confirmation declined` before feedback preflight. The Pi shut down the stack and verified STOP. No ARM, navigation goal or movement command was issued.
- Robot1 logged recurring undervoltage during the original run, several retests and while idle after shutdown. `vcgencmd get_throttled` returned `0x50000` and later `0x50005`, showing active undervoltage and throttling at the latter observation. The full physical 120 s stationary check remains pending on a stable supply and a working LiDAR. The cause of the LiDAR failures remains unconfirmed. [Raspberry Pi throttling flags](https://www.raspberrypi.com/documentation/computers/os.html#vcgencmd) · [Power supply warnings](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#power-supply-warnings)
- The Pi's two-second activation lease remains unchanged. The short SSH clock query now runs on its own bounded path, and the relay records transport stderr separately. The Pi distinguishes connection closure from heartbeat expiry. Laptop copies of the physical trial logs are under `~/amr_debug/phase6f2/verification`.

### Motor-isolated retry on 29 November 2026

After the operator checked LiDAR power and reconnected USB, the Pi still enumerated the Silicon Labs CP2102 at `/dev/ttyUSB0`. The consolidated launch and a driver-only probe on localhost domain 218 both exited with `SL_RESULT_OPERATION_TIMEOUT` before publishing scans. The matching upstream error comes from the device-information request, before scan mode selection. The consolidated launch reported verified final stationary STOP. The driver-only probe reproduced the timeout with the Bridge and Adapter absent. [Upstream RPLIDAR device initialization](https://github.com/Slamtec/rplidar_ros/blob/ros2/src/rplidar_node.cpp)

Robot1 reported `0x50005` before the driver-only probe and `0x50000` afterward. Its kernel logged further transitions into and out of undervoltage. The physical feedback preflight and 120-second stationary ownership check could not start without live scans. Drive-motor power remained isolated, and the Pi stack exited. The retry logs are in `~/amr_debug/phase6f2/verification/pi/20261128-171320-6554/`. [Raspberry Pi throttling flags](https://www.raspberrypi.com/documentation/computers/os.html#vcgencmd)

On the follow-up check, the laptop navigation launch and the Pi launch were both closed. The Pi had no owner on the two serial devices. One clean Pi restart again hit `SL_RESULT_OPERATION_TIMEOUT` and ended with verified final STOP. An eight-second laptop probe on ROS domain 42 observed zero `/scan` and `/joint_states` messages and zero publishers for both topics by the end. The restart did not recover live feedback. The launch and component logs are in `~/amr_debug/phase6f2/verification/pi/20261128-171610-7208/`.

### Driver-only recovery probe

The Pi was powered by an XL4015 buck converter. The probe initially sampled `0x50000`, which records prior undervoltage and throttling. The driver ran on localhost domain 218 with the consolidated LiDAR parameters. Three consecutive samples had clear current power flags before it started. During the first attempt the flags changed to `0x50005` and remained active across two samples 526 ms apart. The kernel logged a new undervoltage event at 00:18:56 Vietnam time on 29 November. This happened without a USB reconnect during the probe. The driver timed out and yielded zero valid scans. The probe stopped the retries and confirmed that `/dev/ttyUSB0` was free. The idle follow-up read `0x50005` again at 00:20:04 after the driver exited. The physical stationary check remains pending. Logs are in `~/amr_debug/phase6f2/verification/pi/lidar-recovery-2dq5cibu/`. [Raspberry Pi throttling flags](https://www.raspberrypi.com/documentation/computers/os.html#vcgencmd)

On the next request, the Pi again reported `0x50005` at 00:21:06 Vietnam time with the driver and consolidated stack stopped. All 40 readings in the subsequent 20-second idle sample showed `0x50000`. The kernel then recorded a new undervoltage at 00:21:39 and voltage recovery at 00:21:43, with no driver start or detected USB reconnect during that window. This renewed event stopped physical verification before another driver attempt. The trace is `~/amr_debug/phase6f2/verification/pi/current-power-recheck.hDWYy5.log`.

To reproduce the combined mock on the laptop, close AMR launches first. The fixture uses loopback, a PTY instead of the physical UART, and a synthetic scan. It needs the built DDS reader and `python3-serial`.

```bash
source /opt/ros/humble/setup.bash
source ~/dev_ws/install/setup.bash
cd ~/dev_ws/src/my_amr
/usr/bin/python3 -B -m unittest discover -s tests
/usr/bin/python3 -B tests/bringup_mock.py ~/amr_phase_v3_work/ESP32_AMR --stationary-only
```
