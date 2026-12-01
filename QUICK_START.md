# AMR Phase 6F.5 quick start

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
3. After a safety lock, verify STOP and resolve the reported fault. Restart both bringups and submit a new Goal after readiness. To close the stack, press Ctrl+C in Terminal 2, then Terminal 1, and check for final verified STOP.

For an isolated hardware check, append `stationary_only:=true` to Terminal 2.
Keep drive power isolated throughout. Use `map:=/absolute/path/map.yaml`
for a different saved map. The default map is
`~/dev_ws/maps/amr_home_trial_01.yaml`.

AMCL can perform a native standstill update if needed. See the
[AMCL measurements](docs/PHASE_6F4.md#amcl-convergence).
[Phase 6F.5](docs/PHASE_6F5.md) records the deployment and safety checks.
