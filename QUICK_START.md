# PBL4 AMR quick start

Start with the previous launches closed. Keep the physical E-stop accessible.
Use an Ubuntu desktop terminal for RViz and keep the existing authenticated
SSH key, host key and synchronized clocks for the Pi.

## Terminal 1 · Raspberry Pi 4

```bash
source /opt/ros/humble/setup.bash && source ~/robot_ws/install-phase6f1/setup.bash && ros2 launch my_amr robot_bringup.launch.py pi:=192.168.1.5 laptop:=192.168.1.7
```

Wait for the Pi to report a linked UART, verified STOP and LiDAR scan mode.

## Terminal 2 · Laptop

```bash
source /opt/ros/humble/setup.bash && source ~/dev_ws/install/setup.bash && ros2 launch my_amr navigation.launch.py pi:=192.168.1.5 laptop:=192.168.1.7
```

1. Use **2D Pose Estimate** once to give AMCL an approximate position and heading. Check the scan overlay and particle cloud.
2. Wait for **Navigation ready**. Select a new **Nav2 Goal** or use **Waypoint Mode**. Before the next manual Goal, wait for the action result and verified STOP on the Pi.
3. If feedback pauses Navigation, wait for **Previous Goal retired** and **Navigation ready**, then send a new Goal. After a safety lock, check the STOP message, repair the reported fault and restart both launches.
4. To shut down, press Ctrl+C in Terminal 2 and wait for verified STOP. Close Terminal 1 with Ctrl+C and verify the final STOP on the Pi.

For an isolated hardware check, append `stationary_only:=true` to Terminal 2.
Keep drive power isolated throughout. Use `map:=/absolute/path/map.yaml`
for a different saved map. The default map is
`~/dev_ws/maps/amr_home_trial_01.yaml`.

AMCL can perform a native standstill update if needed. See the
[AMCL measurements](docs/PHASE_6F4.md#amcl-convergence).
[Phase 6F.6](docs/PHASE_6F6.md) records the architecture, verification and rollback.

## Optional Dashboard · Laptop

```bash
cd ~/Projects/PBL4_Dashboard && ./start-dashboard-ros.sh
```

Open **https://192.168.1.7:8443** on the Laptop or phone and sign in with
the existing LAN account. Use RViz for pose and navigation commands.
See the [master acceptance report](docs/MASTER_ACCEPTANCE.md) for
current limits and rollback.

### Web control release after physical acceptance

The standard commands retain RViz control and Dashboard monitoring.
After verifying physical motion with an accessible E-stop, restart both
bringups and append `web_control:=true rviz:=false` to the Laptop command
to select exclusive Web control. Sign in as Operator, click a free map cell,
set the heading and submit **Set initial pose**. Wait for **READY** and
**STOP verified** before sending a Goal or a saved route. **Request STOP**
revokes the current Web task. Physical E-stop remains independent.

For acceptance, use an open, supervised test area. First run a short
straight Goal and heading change, then a curved route and three waypoints.
Repeat the short Goal with the Dashboard closed during execution. Verify
STOP on the Pi, then confirm a new explicit task is required. Keep the
Bridge/firmware 5 RPM floor for these tests.
