# Phase 6F.3 sequential Nav2 Goals

## Field run on 30 November 2026

Times below use Vietnam time (UTC+7). Pi logs are from
`/home/ubuntu/.ros/amr-bringup/pi/20261130-121114-1951/` and ROS launch
`/home/ubuntu/.ros/log/2026-11-30-12-11-14-813760-robot1-1951/launch.log`.
Laptop logs are from `~/.ros/amr-bringup/laptop/20261130-191139-11577/`
and ROS launch `~/.ros/log/2026-11-30-19-11-39-266751-tanloc-Legion-R9000P-ADR10-11577/launch.log`.

| Time | Evidence |
| --- | --- |
| 19:15–19:20 | Both laptop feedback preflight summaries say PASS. The Pi completed its first 120 s stationary ownership check, verified final STOP, then staged Bridge PID 2180 at about 19:18:02.70 for the motion preflight. |
| 19:20:17.933 | The Pi's periodic report shows authorization READY, both clocks verified, Adapter owned and STOP verified. |
| 19:20:34.305 | Nav2 began Goal A at target `(-0.81, 2.42)`. The controller started computing commands at 19:20:34.325. |
| About 19:20:34.48 | The first ARM budget started around this time, inferred from the expiry status and the configured 0.40 s STOP margin. The first recorded RUNNING sample is 19:20:37.982. These logs do not record the exact UART `ARM_CONT` send or ACK time. |
| 19:20:47.994 | The Pi sampled READY with verified STOP. Nav2 continued to pass new paths to the controller. |
| 19:21:04.077–04.095 | The Adapter received the Bridge's fault status and the Pi supervisor reported **commissioning session budget expired**. The Bridge metrics still show a recent local clock proof (85 ms at the fault) and no active command age. |
| 19:21:04.705 | RViz sent Goal B. Nav2 logged preemption and began navigating toward `(-0.91, 2.36)`. B was submitted about 0.61 s after the Pi reported the authority fault. |
| 19:21:05.073 | The Pi supervisor logged final verified STOP. The Pi launch shut down, including LiDAR. |
| 19:21:05.226–08.255 | The controller reported stale map-to-odom transforms, then failed progress. The Nav2 action aborted at 19:21:08.255. |

**Goal A did not succeed in Nav2.** The operator observed physical travel
and the Pi subsequently verified STOP. Nav2 logged preemption of an active
Goal A when B arrived. Humble aborts the active handle when it accepts the
pending replacement. No per-UUID result recording survives in the field logs.
The overlap and preemption are visible in `bt_navigator`; the exact reason
A had not met the goal checker remains unconfirmed. [Humble NavigateToPose preemption](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bt_navigator/src/navigators/navigate_to_pose.cpp#L167-L188) · [Humble action-server replacement](https://github.com/ros-navigation/navigation2/blob/humble/nav2_util/include/nav2_util/simple_action_server.hpp)

**Goal B arrived after movement authority had already expired.** The Pi
Bridge owned a single 30 s commissioning budget starting on the first ARM
attempt. Verified STOP after early movement left that deadline in force.
The Bridge latched the fault at the budget boundary minus the 0.40 s
existing STOP margin. The **181.40 s** in the supervisor error is the worker
age from spawn, including preflight and waiting before first ARM. The Source
log contains its startup line only. The Bridge's status and Adapter's
matching fault record establish the cutoff without requiring a Source-side
failure.

## Navigation grant

Terminal 3 runs the RViz action server during an authorized session. It
forwards one valid map pose with the configured Nav2 behavior tree, checks
Nav2's action result, closes admission on the Pi and waits for fresh
stationary STOP evidence for that Goal from the Bridge and Adapter before
returning success to RViz. A request while
another Goal is pending, executing or stopping is rejected. Each grant opens
a fresh Bridge command cutoff, and the Source forwards movement only for the
active Goal UUID. Existing DDS writer ownership, arrival deadlines, clock
proofs, velocity limits, collision checks and firmware watchdog remain in use.

The Pi starts the 180 s authorization clock when it receives the operator's
confirmation. Idle time consumes the same authorization clock with no Goal
execution timer running. At Pi admission, a Goal gets at most 30 s and
always fits within the remaining authorization. The retained STOP margin
begins stopping motion before either deadline. The Pi sends STOP and
verifies stationary feedback on completion, cancel, fault, or expiry.
The default covers the demo's 60 s idle check, three 30 s Goal budgets and
30 s for operator interaction.
Successful Goals retain the grant. Expiry, failed or canceled Goals and
lost feedback revoke the grant and cancel the active Nav2 action. After
verified STOP the Pi returns to read-only telemetry with the LiDAR launch
running. A critical process exit or unverified STOP can still end bringup.
A new grant needs a fresh Terminal 3 activation and operator confirmation.

The two former feedback preflights used the same thresholds and live AMCL
tolerance. The new navigation procedure uses one 120 s public feedback
window and overlaps it with the separate 120 s Pi stationary ownership and
clock window. Navigation reuses these workers across the operator prompt
and checks their current state at release. Legacy hold-to-drive keeps its
existing sequence. Navigation uses the Phase 6F.2 firmware, PI gains and
geometry, including the 300 ms firmware watchdog and 230 ms movement deadman.

## Deployment

The robot has one master switch that powers or disconnects the motors,
Raspberry Pi 4 and ESP32-S3 together; it has no separate motor-power
isolator or independent physical E-stop. Close prior bringup and confirm
final STOP before replacing deployed files. If Pi access requires the master
switch on, a supervisor must remain at the switch, keep motion activation
closed, and stop if the robot does not remain stationary. Obtain the
site/operator approval required for this powered staging procedure before
deployment. Keep the existing profiles in `~/.config/my_amr/phase6f1.yaml`. In
particular, the laptop uses `pi_setup: ~/robot_ws/install-phase6f1/setup.bash`
and the Pi uses `pi_control: ~/amr_uart_v33_phase6f1`. The new authorization
default comes from the package YAML. `session_seconds` supplies the per-Goal
limit in navigation and the legacy commissioning limit in teleop.

Run from the laptop with both Phase 6F.3 commits checked out.

```bash
set -e
amr_pi=ubuntu@192.168.50.11
amr_ssh='ssh -o BatchMode=yes -o StrictHostKeyChecking=yes'
amr_control="$HOME/amr_phase_v3_work/ESP32_AMR"
cd ~/dev_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select my_amr

amr_backup=$($amr_ssh -n "$amr_pi" '
    set -e
    backup=$(mktemp -d "$HOME/amr-phase6f3-predeploy.XXXXXX")
    cp -a "$HOME/robot_ws/src_phase6f1/my_amr/amr_bringup" "$backup/"
    cp -a "$HOME/robot_ws/src_phase6f1/my_amr/config/bringup.yaml" "$backup/"
    cp -a "$HOME/robot_ws/src_phase6f1/my_amr/launch/navigation_servers.launch.py" "$backup/"
    cp -a "$HOME/amr_uart_v33_phase6f1"/amr_ros2_bridge_v3_{2,3}.py "$backup/"
    if [ -f "$HOME/amr_uart_v33_phase6f1/amr_diagnostics.py" ]; then
        cp -a "$HOME/amr_uart_v33_phase6f1/amr_diagnostics.py" "$backup/"
    fi
    cp -a "$HOME/amr_uart_v33_phase6f1/tools/amr_cmd_vel_adapter.py" "$backup/"
    printf "%s\n" "$backup"
')
printf 'Pi backup %s\n' "$amr_backup"

cd ~/dev_ws/src/my_amr
rsync -aR -e "$amr_ssh" ./amr_bringup/*.py ./config/bringup.yaml \
    ./launch/navigation_servers.launch.py "$amr_pi:robot_ws/src_phase6f1/my_amr/"
rsync -a -e "$amr_ssh" "$amr_control"/amr_ros2_bridge_v3_{2,3}.py \
    "$amr_pi:amr_uart_v33_phase6f1/"
rsync -a -e "$amr_ssh" "$amr_control/amr_diagnostics.py" \
    "$amr_pi:amr_uart_v33_phase6f1/"
rsync -a -e "$amr_ssh" "$amr_control/tools/amr_cmd_vel_adapter.py" \
    "$amr_pi:amr_uart_v33_phase6f1/tools/"

$amr_ssh "$amr_pi" 'bash -s' <<'PI'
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

With the master switch on, the motors, Pi and ESP32 are all powered. Start the
three terminals in the [Quick Start](../QUICK_START.md) and run Terminal 3
with `--stationary-only`. A supervisor must remain at the master switch.
Confirm the 120 s checks, final STOP, and passive LiDAR/telemetry. Do not
grant motion during this verification. A powered motion test needs a separate
reviewed procedure and operator approval; the master switch is the only
physical way described here to remove power from the robot.

### Rollback

With bringup closed and the supervisor at the master switch, set `amr_backup`
in the same laptop shell to the Pi backup path printed above. The master
switch controls motors, Pi and ESP32 together; rollback over SSH therefore
requires powered staging under the same stationary supervision. Restore the
saved files.

```bash
test -n "$amr_backup"
$amr_ssh "$amr_pi" "bash -s -- '$amr_backup'" <<'PI'
set -e
backup=$1
[[ "$backup" == "$HOME"/amr-phase6f3-predeploy.* && -d "$backup/amr_bringup" ]]
cd ~/robot_ws/src_phase6f1/my_amr
rsync -a --delete "$backup/amr_bringup/" amr_bringup/
cp -a "$backup/bringup.yaml" config/
cp -a "$backup/navigation_servers.launch.py" launch/
cp -a "$backup"/amr_ros2_bridge_v3_{2,3}.py ~/amr_uart_v33_phase6f1/
cp -a "$backup/amr_cmd_vel_adapter.py" ~/amr_uart_v33_phase6f1/tools/
PI
```

Repeat the Pi build above.
For a laptop rollback on clean checkouts, use app baseline `0b37315` and
control baseline `3168e44`, then rebuild the laptop overlay. Refer to the
[Phase 6F.2 workflow](PHASE_6F2.md) for the restored sequence.

## Software verification

The laptop fixture runs Humble Nav2, AMCL, odometry, the Pi supervisor,
Bridge, Adapter and Source with a synthetic scan, Linux PTY and mock ESP32.
It exercises the same activation protocol over loopback. The regular
multi-Goal scenario uses both 120 s windows, a real 60 s idle interval, and
checks each action result and verified STOP. The fault scenarios use a
6 s preflight fixture override and keep the production motion deadlines.

```bash
source /opt/ros/humble/setup.bash
source ~/dev_ws/install/setup.bash
cd ~/dev_ws/src/my_amr
control="$HOME/amr_phase_v3_work/ESP32_AMR"
/usr/bin/python3 -B -m unittest discover -s tests
/usr/bin/python3 -B tests/bringup_mock.py "$control"
/usr/bin/python3 -B tests/bringup_mock.py "$control" --stationary-only
for case in source-loss lidar-loss idle-lidar-loss expiry; do
    /usr/bin/python3 -B tests/bringup_mock.py "$control" --short-preflight --scenario "$case"
done
```

The fixture requires the built `nav2_take.so` reader and `python3-serial`.
It prints a directory with launch and operator logs. `--rviz` uses the
Nav2 Goal tool for Goal A and needs an isolated X11 display and `xdotool`.
The fixture assumes the packaged RViz layout at 2560×1600. Pass `--x` and
`--y` for a different display layout.

Package-wide `colcon test` still reports the baseline copyright and
docstring failures documented in Phase 6F.2. The changed bringup Python
files pass Flake8 and PEP 257.

The standalone regressions pass 21 Bringup tests, 123 control Python tests
and both native firmware test suites. The stationary-only full-stack mock
passed the optional AMCL request, both 120 s checks and final STOP with no
ARM or velocity frames. The fault mocks verified STOP and Nav2 cancellation
after command or LiDAR loss during motion. A scan outage while idle revoked
the grant and the feedback recovered with the original launches still up.
The expiry mock locked motion while idle and completed a safe shutdown.
An earlier compound turn-and-translate test returned Nav2's
`Failed to make progress` and verified STOP. The direction-change scenario
uses an in-place heading change, verified by the opposite wheel commands.

The full-duration RViz mock passed both 120 s checks, Goal A selected
with the RViz tool, 60 s idle without ARM or velocity commands, Goal B,
Goal C and final shutdown. Goal A was already within the Nav2 pose
tolerance in that RViz run. B and C produced drive and turn commands
respectively. Logs are in `/tmp/amr-bringup-mock-4ba1g5ax/` on the laptop.
An action-client trial separately verified drive commands on the first
Goal. A separate mock stopped safely on a PTY `Q` timeout before any Goal.

## Motor-isolated deployment on 30 November 2026

The operator confirmed physical motor-power isolation. The Pi overlay and
control files were installed using the procedure above. The overlay resolved
to `/home/ubuntu/robot_ws/install-phase6f1/my_amr`. Compared laptop and Pi
deployment checksums matched. The rollback backup is
`/home/ubuntu/amr-phase6f3-predeploy.VaA6Nz`.

The first laptop launch inherited Snap GUI library settings and RViz exited
with a `GLIBC_PRIVATE` symbol lookup failure. A process-scoped launch with
the system X11/Qt environment opened RViz, and the operator set the initial
pose. The Pi remained passive with verified STOP during the laptop retry.
The LiDAR driver reported health OK and Sensitivity mode.

At 22:17:21 Vietnam time, `activate --stationary-only` exited with code 0.
The public feedback window and Pi stationary ownership/clock window both
passed 120 s. Maximum measured ages were 271.08 ms for scans, 110.34 ms
for odometry and 264.12 ms for localization. The Pi verified final STOP and
returned to READ_ONLY while the LiDAR and laptop navigation stack remained
up. The trial remained stationary and without a movement grant. The
historical note “motor power isolated” does not establish an independent
motor-only isolator; the master switch powers or disconnects motors, Pi and
ESP32 together.

On deliberate shutdown, the Pi again verified final STOP. The LiDAR and
supervisor exited cleanly, and both serial devices were free. The laptop
launch exited after Ctrl+C. Its RViz child reported exit code `-11` during
shutdown. The RViz exit cause remains unconfirmed.

Physical logs are in `~/amr_debug/phase6f3/motor-isolated.3GENIS/`.
The Pi component logs are in
`/home/ubuntu/.ros/amr-bringup/pi/20261130-151330-2025/`. Results for
powered sequential Goals come from the software fixture.

## Changed files

| Repository | Paths |
| --- | --- |
| `my_amr` | `amr_bringup/activate.py`, `health.py`, `launching.py`, `navigation.py`, `pi.py`, `processes.py`, `settings.py`, `worker.py` |
| `my_amr` | `config/bringup.yaml`, `launch/navigation_servers.launch.py` |
| `my_amr` | `tests/bringup_mock.py`, `tests/test_activation.py`, `tests/test_supervision.py` |
| `my_amr` | `README.md`, `QUICK_START.md`, `docs/PHASE_6F3.md` |
| `ESP32_AMR` | `amr_ros2_bridge_v3_2.py`, `amr_ros2_bridge_v3_3.py`, `tools/amr_cmd_vel_adapter.py`, `tools/amr_nav2_source.py`, `tests/test_amr_uart_startup.py` |
