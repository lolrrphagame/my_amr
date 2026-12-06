# Phase 6F.1 bringup audit and deployment

## Audit

| Component | Laptop audit and baseline |
| --- | --- |
| Repositories | `~/dev_ws/src/my_amr` began clean at `ee48a42` on `main`. `~/amr_phase_v3_work/ESP32_AMR` began clean at `1dbf01f` on `phase6d-nav2-stable`. At the time of this Phase 6F.1 record, both working trees had a local `phase6f1-bringup` branch. |
| Active laptop profiles | The deployed `~/dev_ws/config` and `~/dev_ws/maps` sit outside both repositories. AMCL uses `base_link`, `/scan`, a 0.5 s transform tolerance and explicit initial pose. `nav2_amr_real.yaml` differs from `nav2_amr.yaml` by the absolute path to `navigate_amr_safe.xml`. The real profile and the tree are packaged copies, with the same planner, controller, inflation, collision check and recovery behavior. Launch resolves the tree to an absolute path. The original profiles and four map/image pairs remain in place. |
| SLAM | The workspace, control checkout and its parent all contain the same `slam_amr.yaml`. The package uses this baseline. `slam_school_fast.yaml` has a 1 s map update interval and 0.2 s minimum scan interval instead of 2 s and 0.5 s. It remains available through `slam_params:=`. |
| Description and LiDAR | The real Xacro loads the chassis, `laser_frame` and camera, with simulation plugins off. Physical odometry still uses 0.0435 m wheel radius, 0.300 m separation and the existing encoder conversion. The legacy standalone LiDAR launch forces `Standard`. The working procedure omitted the parameter and checked for the driver's `Sensitivity` selection. The new Pi launch leaves it unset by default. |
| ROS command path | The workspace Nav2 launch wires `/controller_server` directly to `/amr/nav2_cmd_vel`. The laptop source uses the native `rcl_take` shim to read the original Fast DDS writer and timestamps. The private Pi Adapter and Bridge retain their original ownership checks, clock proof and UDP packet format. Joint telemetry is a separate public DDS process using the original encoder stamp. Laptop odometry owns `odom → base_link`. AMCL or SLAM supplies `map → odom`. |
| RViz | The workspace profile used `rviz_default_plugins/SetGoal` on `/goal_pose`. Humble's navigator can turn that topic message into an action goal using its self-client. The packaged profile uses the Navigation 2 panel and its `Nav2 Goal` tool, which sends `NavigateToPose` directly and displays execution status. Goal freshness still comes from the action server's executing-goal acceptance stamp and the existing Pi activation cutoff. [Humble goal topic handling](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bt_navigator/src/navigators/navigate_to_pose.cpp) · [Goal tool](https://github.com/ros-navigation/navigation2/blob/humble/nav2_rviz_plugins/src/goal_tool.cpp) · [Navigation panel](https://github.com/ros-navigation/navigation2/blob/humble/nav2_rviz_plugins/src/nav2_panel.cpp) |
| Deployed Pi | On 28 November 2026 the laptop had `192.168.50.10/24` on Wi-Fi, and SSH to `192.168.50.11` returned `No route to host` for both `ubuntu` and `tanloc`. The Pi runtime files, LiDAR driver revision and hardware state are unverified. Older documents provide the Pi paths and deployed command lines. Use the inventory below to compare the actual Pi files before deployment. |

The launch organization follows the Articulated Robotics separation of description, hardware, operator input, SLAM and navigation. It retains the deployed UART authority and uses the installed Humble lifecycle launch interfaces. [Description and simulation](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/ros2_control-concepts/) · [Controller configuration](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/ros2_control-extra/) · [Physical bringup](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/ros2_control-real/) · [Teleoperation](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/teleop/) · [SLAM](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/slam/) · [Nav2](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/nav2/) · [Reference repository](https://github.com/joshnewans/articubot_one)

## Architecture

```mermaid
flowchart LR
    subgraph PI["Terminal 1 · Raspberry Pi"]
        Driver["RPLIDAR · domain 42"]
        Joint["Joint telemetry · domain 42"]
        Supervisor["Pi supervisor · explicit session lifecycle"]
        Adapter["Adapter · domain 43 localhost"]
        Bridge["V3.3 Bridge · domain 43 localhost"]
        ESP["ESP32 · 300 ms watchdog + physical cutoff"]
        Supervisor -. starts and stops .-> Adapter
        Supervisor -. supervises .-> Bridge
        Adapter -->|verified commands and clock| Bridge
        Bridge -->|exclusive UART| ESP
        Bridge -->|original encoder sample| Joint
    end
    subgraph LAP["Terminal 2 · Laptop · domain 42"]
        Odom["Wheel odometry + robot state publisher"]
        Nav["AMCL and Nav2, or SLAM Toolbox"]
        RViz["RViz · Nav2 Goal and 2D Pose Estimate"]
        Health["Readiness and feedback checks"]
        RViz -->|NavigateToPose action| Nav
        Odom --> Nav
        Odom --> Health
        Nav --> Health
    end
    subgraph ACT["Activation terminal · laptop"]
        Operator["Interactive verification + activation"]
        Source["Nav2 Source and independent clock responder"]
        Operator -. authenticated SSH lease .-> Supervisor
        Operator -. starts .-> Source
    end
    Driver -->|scan| Nav
    Driver --> Health
    Joint -->|joint_states| Odom
    Nav -->|original controller Twist and goal status| Source
    Source -->|existing authenticated UDP and clock proof| Adapter
```

The Pi starts a read-only Bridge and opens the UART exclusively. The activation program establishes a single SSH-backed lease and sends its local operator confirmations to a same-user Unix socket. The stationary adapter discards all commands. The 120 s check requires matching Bridge/Adapter ownership, fresh independent clock proof and verified disarmed, stationary feedback with zero PWM. On pass, the supervisor verifies STOP, closes the old UART owner and stages a fresh Bridge. The laptop source checks the feedback window again before explicit motion activation. The new Adapter owns the matching session, and only a new executing `NavigateToPose` goal can admit motion. The procedure retains the 230 ms movement deadline, 300 ms firmware watchdog and the existing feedback lifetimes.

A critical launch process exit stops its launch group. Loss of the laptop launch, activation lease or command source ends the active session. The Pi stops the Adapter and asks the Bridge to run its existing verified STOP and stationary shutdown. A Bridge crash or inaccessible UART can prevent final verification. In that case use the physical cutoff. There is no respawn or restart after a failure.

## Inventory the Pi

Start this on the laptop with the robot stopped. The hash reports compare the actual installed files with the immutable control baseline. Empty or missing entries are useful when the Pi has an incremental deployment.

```bash
amr_pi=ubuntu@192.168.50.11
amr_control="$HOME/amr_phase_v3_work/ESP32_AMR"
amr_inventory=$(mktemp -d "$HOME/amr-pi-inventory.XXXXXX")
ssh -o BatchMode=yes -o ConnectTimeout=5 "$amr_pi" 'bash -s' <<'PI' | tee "$amr_inventory/pi.txt"
hostname
ip -brief address
chronyc tracking
ls -l /dev/serial0 /dev/ttyUSB0
ls -ld ~/robot_ws ~/amr_uart_v33
find ~/robot_ws/src ~/robot_ws/config ~/robot_ws/maps ~/amr_uart_v33 -maxdepth 3 -type f -print 2>/dev/null | sort
git -C ~/robot_ws/src/my_amr status --short --branch
git -C ~/robot_ws/src/my_amr rev-parse HEAD
git -C ~/amr_uart_v33 status --short --branch
git -C ~/amr_uart_v33 rev-parse HEAD
source /opt/ros/humble/setup.bash
for setup in ~/dev_ws/install/setup.bash ~/robot_ws/install/setup.bash; do
    if [ -f "$setup" ]; then source "$setup"; fi
done
ros2 pkg prefix rplidar_ros
ros2 pkg xml rplidar_ros | grep '<version>'
ps -eo pid,args | grep -E 'rplidar|amr_ros2_bridge|amr_cmd_vel_adapter|amr_nav2_source|ros2 launch'
PI
amr_files=(amr_ground_protocol.py amr_joint_telemetry.py amr_link_metrics.py amr_nav2_peer.py
           amr_ros2_bridge_v3.py amr_ros2_bridge_v3_1.py amr_ros2_bridge_v3_2.py amr_ros2_bridge_v3_3.py
           tools/amr_cmd_vel_adapter.py)
for file in "${amr_files[@]}"; do
    printf '%s  %s\n' "$(git -C "$amr_control" show "1dbf01f:$file" | sha256sum | cut -d' ' -f1)" "$file"
done > "$amr_inventory/baseline.sha256"
ssh -o BatchMode=yes "$amr_pi" "cd \"\$HOME/amr_uart_v33\" && sha256sum ${amr_files[*]}" \
    > "$amr_inventory/pi.sha256"
diff -u "$amr_inventory/baseline.sha256" "$amr_inventory/pi.sha256"
rsync -a --exclude=.git --exclude=__pycache__ \
    "$amr_pi:robot_ws/src/my_amr/" "$amr_inventory/pi-my_amr/"
mkdir "$amr_inventory/laptop-baseline"
git -C "$HOME/dev_ws/src/my_amr" archive ee48a42 | tar -x -C "$amr_inventory/laptop-baseline"
diff -ru "$amr_inventory/laptop-baseline" "$amr_inventory/pi-my_amr"
```

## Deploy both repositories

The phase uses a separate source and install location on the Pi and a separate set of Pi control files. Its operator profile points to those locations. The existing Pi files and laptop `config` and `maps` remain available. Run from the laptop with the robot stopped and motor power isolated. Use an authenticated SSH key, verify the Pi's host key and pin it in `known_hosts` before using the activation command.

```bash
set -e
amr_pi=ubuntu@192.168.50.11
amr_ws="$HOME/dev_ws"
amr_control="$HOME/amr_phase_v3_work/ESP32_AMR"
git -C "$amr_ws/src/my_amr" switch --detach 533e427d8ccb7392685c7e9abada650f44fce160
git -C "$amr_control" switch --detach 671bcf40eb0459d20bd5084ca0584da1fdd8df3c

source /opt/ros/humble/setup.bash
cd "$amr_ws"
colcon build --symlink-install --packages-select my_amr

# Build the existing Humble DDS reader for the laptop.
cd "$amr_control"
mkdir -p build
amr_includes=(/opt/ros/humble/include/*/)
cc -std=c11 -O2 -Wall -Wextra -Werror -fPIC -shared "${amr_includes[@]/#/-I}" \
    tools/nav2_take.c -L/opt/ros/humble/lib -lrcl -o build/nav2_take.so

# Use a distinct deployment on the Pi. The original locations are the rollback.
ssh -o BatchMode=yes "$amr_pi" 'mkdir -p ~/robot_ws/src_phase6f1/my_amr ~/amr_uart_v33_phase6f1 ~/.config/my_amr'
rsync -a --exclude=.git --exclude=__pycache__ --exclude=build --exclude=install --exclude=log \
    "$amr_ws/src/my_amr/" "$amr_pi:robot_ws/src_phase6f1/my_amr/"
rsync -aR ./amr_ground_protocol.py ./amr_joint_telemetry.py ./amr_link_metrics.py ./amr_nav2_peer.py \
    ./amr_ros2_bridge_v3.py ./amr_ros2_bridge_v3_1.py ./amr_ros2_bridge_v3_2.py \
    ./amr_ros2_bridge_v3_3.py ./tools/amr_cmd_vel_adapter.py "$amr_pi:amr_uart_v33_phase6f1/"

mkdir -p "$HOME/.config/my_amr"
amr_profile="$HOME/.config/my_amr/phase6f1.yaml"
if [ ! -e "$amr_profile" ]; then
    cat > "$amr_profile" <<'PROFILE'
pi_setup: ~/robot_ws/install-phase6f1/setup.bash
pi_control: ~/amr_uart_v33_phase6f1
PROFILE
fi
cat "$amr_profile"
rsync -a --backup --suffix=".bak.$(date +%Y%m%d-%H%M%S)" \
    "$amr_profile" "$amr_pi:.config/my_amr/phase6f1.yaml"

ssh -o BatchMode=yes "$amr_pi" 'bash -s' <<'PI'
set -e
source /opt/ros/humble/setup.bash
for setup in ~/dev_ws/install/setup.bash ~/robot_ws/install/setup.bash; do
    if [ -f "$setup" ]; then source "$setup"; fi
done
ros2 pkg executables rplidar_ros | grep -w rplidar_composition
/usr/bin/python3 -c 'import serial, yaml, rclpy'
cd ~/robot_ws
colcon --log-base log-phase6f1 build --base-paths src_phase6f1 \
    --build-base build-phase6f1 --install-base install-phase6f1 --symlink-install --packages-select my_amr
source install-phase6f1/setup.bash
ros2 pkg prefix my_amr
ros2 launch my_amr robot_bringup.launch.py --show-args
PI
```

Ubuntu prerequisites include `python3-serial` on the Pi, `python3-yaml` on both hosts, the original Pi `rplidar_ros` installation and `chronyc` on both hosts. The laptop needs the Humble Nav2, RViz and SLAM Toolbox packages plus `python3-tk` for the legacy test window. Launch automatically reads `~/.config/my_amr/phase6f1.yaml` when present and fills missing keys from [bringup.yaml](../config/bringup.yaml). Use `config:=/absolute/path.yaml` for another profile. For a remote driver installed outside the two inventoried overlays, source its actual setup before building so the resulting phase setup includes that underlay.

Follow [Quick Start](../QUICK_START.md) from a closed-terminal state once these checks pass.

## Rollback

End activation, check final STOP in Terminal 1, isolate motor power, and close the phase launches. The previous Pi paths `~/robot_ws/install` and `~/amr_uart_v33` remain intact. Use a new Pi shell when returning to the original setup.

On the laptop, create clean worktrees and a rollback overlay so that the phase branches and local work remain available.

```bash
source /opt/ros/humble/setup.bash
git -C ~/amr_phase_v3_work/ESP32_AMR worktree add --detach ~/amr_phase_v3_work/ESP32_AMR-6d 1dbf01f
git -C ~/dev_ws/src/my_amr worktree add --detach ~/dev_ws/src-my-amr-6d ee48a42
cd ~/dev_ws
colcon --log-base log-6d build --base-paths src-my-amr-6d --build-base build-6d \
    --install-base install-6d --symlink-install --packages-select my_amr
source ~/dev_ws/install-6d/setup.bash
cd ~/amr_phase_v3_work/ESP32_AMR-6d
mkdir -p build
amr_includes=(/opt/ros/humble/include/*/)
cc -std=c11 -O2 -Wall -Wextra -Werror -fPIC -shared "${amr_includes[@]/#/-I}" \
    tools/nav2_take.c -L/opt/ros/humble/lib -lrcl -o build/nav2_take.so
```

Use [the baseline runbook](https://github.com/lolrrphagame/ESP32_AMR/blob/1dbf01f/docs/pi-local-nav2.md#start-with-all-terminals-closed), with `~/amr_phase_v3_work/ESP32_AMR-6d` as the laptop control checkout and `~/dev_ws/install-6d/setup.bash` as the laptop overlay. The baseline manual Nav2 configuration still uses `~/dev_ws/config` and `~/dev_ws/maps`.

## Implementation and verification

- Launch files in `my_amr/launch` provide the five operator entry points and the protected Humble navigation server wiring.
- `my_amr/amr_bringup` installs the launch configuration, measured readiness checker, Pi lifecycle supervisor and interactive activation command. `my_amr/config` contains the phase profile and copies of audited laptop profiles.
- ESP32_AMR adds optional Bridge and Adapter readiness observers, tracks independent clock reply freshness, releases the exclusive kernel TTY claim after shutdown, handles Humble odometry shutdown and adds a stationary-only hold-to-drive UI option. The existing CLI entry points and the flashed firmware are retained.
- [Troubleshooting](TROUBLESHOOTING.md) covers logs, passive mapping and the distributed teleop limitation.

### Local automated results

| Check | Result |
| --- | --- |
| Humble build and launch validation | Built `my_amr`. Rejected invalid mode, equal domains, missing UART, unreadable config, invalid map path and noninteractive activation. Mapping and teleop launch their public components independently of motor activation. |
| ESP32_AMR regressions | 121 Python tests and both native C suites passed. The baseline Humble mock-UART trials `goal`, `loss`, `scan-loss` and `idle` passed. The goal succeeded and verified STOP. The two loss cases verified STOP, and the idle run measured 120.000 s without ARM or velocity. |
| Bringup gate unit checks | Four tests passed covering wrong or replayed session rejection, stationary-pass gating, measured disarmed startup and private authority environment. |
| Consolidated launch and RViz mock trial | Real Humble launches, AMCL, Nav2 and RViz ran with a synthetic LiDAR, PTY UART and loopback SSH relay. Both feedback windows and the 120 s stationary check passed with zero ARM/velocity frames. A post-activation mouse goal went through the Navigation 2 panel and reached mock UART motion. Killing the mock LiDAR triggered verified STOP and no respawn or rearm. |
| Topic separation and process ownership | Domain 195 contained `/scan`, `/joint_states`, `/odom` and `/amr/nav2_cmd_vel`. Domain 196 localhost contained `/amr_bridge/status` and ground control. Duplicate Pi and laptop launches and a second UART opener were denied. The independent startup-only trial verified STOP on Ctrl+C. |
| Remaining local checks | The new Python files pass Flake8 and PEP 257. Package-wide `colcon test` still reports the baseline missing copyright files/headers and four existing launch docstring violations. The ESP-IDF template test could not collect because `pytest_embedded_idf` is absent. One headless trial saw a DDS lifecycle response timeout and stayed unready. A fresh trial on dedicated domains reached readiness. |

Run the motor-free consolidated test from the laptop after building both the package and DDS reader. Install `python3-serial` for the PTY fixture and use a separate X11 display for the RViz trial. Run the old and new mock suites sequentially because they reuse the same loopback UDP ports.

```bash
source /opt/ros/humble/setup.bash
source ~/dev_ws/install/setup.bash
cd ~/dev_ws/src/my_amr
/usr/bin/python3 -B -m unittest discover -s tests
/usr/bin/python3 -B tests/bringup_mock.py ~/amr_phase_v3_work/ESP32_AMR --startup-only
xvfb-run -a -s '-screen 0 2560x1600x24' \
    /usr/bin/python3 -B tests/bringup_mock.py ~/amr_phase_v3_work/ESP32_AMR --rviz
```

The RViz trial also needs `xvfb` and `xdotool`. It runs two 120 s feedback windows and the 120 s stationary check. Its recorded logs for this change are in `/tmp/amr-bringup-mock-nar4djnt`. Two-host latency, installed LiDAR behavior and physical STOP still require a motor-isolated Pi trial. No physical movement was performed.
