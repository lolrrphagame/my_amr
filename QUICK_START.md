# PBL4 AMR quick start

Use an Ubuntu desktop terminal for RViz. Close previous bringups and keep the
physical E-stop accessible. Open the three main terminals on the Laptop in
`~/Projects/PBL4_Dashboard`. The launcher uses `~/.config/pbl4/lan.env` for
the Pi, Laptop, DDS profile and HTTPS origin. Run `./amr-network.sh check`
before enabling motion. See [offline LAN and Tenda quick start](https://github.com/lolrrphagame/RobotAMR_WebDashboard/blob/main/QUICK_START.md)
for address setup, LAN Chrony, browser backup and Dashboard trust.

## Terminal 1 · Raspberry Pi 4

From the Laptop, start the Pi over SSH.

```bash
cd ~/Projects/PBL4_Dashboard
./amr-network.sh pi navigation
```

Wait for UART startup and the LiDAR scan mode. This command makes motor
control available when Navigation is ready. For a stationary check, isolate
motor power and append `stationary_only:=true`. The Bridge then opens UART
for feedback and STOP verification only.

## Terminal 2 · Laptop

From a second Laptop terminal.

```bash
cd ~/Projects/PBL4_Dashboard
./amr-network.sh laptop navigation
```

1. Set an approximate **2D Pose Estimate** in RViz. Check the scan overlay and
   AMCL pose on the existing map.
2. Wait for **RVIZ CONTROL READY** in **AMR Drive**. The **Navigation 2**
   panel shows the lifecycle status of the Nav2 servers. Send a **Nav2 Goal**
   or select **Waypoint Mode**.
3. During a feedback interruption, **AMR Drive** shows **NAVIGATION PAUSED**.
   With the current Pi wiring, wait for **Resume navigation** in that panel
   to become available, then click it once. The task retains the target or
   starts from the first unfinished waypoint. **Request STOP** or Nav2
   **Cancel** discards the task. Closing RViz also ends its control lease.
4. For shutdown, press Ctrl+C on the Laptop and then on the Pi. Check the Pi
   for **Final STOP and stationary feedback verified**.

Append `stationary_only:=true rviz:=false` on the Laptop for a headless
stationary check. Choose a different saved map with
`map:=/absolute/path/map.yaml`. The default is
`~/dev_ws/maps/amr_home_trial_01.yaml`. Set a different shared DDS domain with
`ROS_DOMAIN_ID` in the LAN file. The default is 42.

## Terminal 3 · Dashboard on the Laptop

```bash
cd ~/Projects/PBL4_Dashboard && ./start-dashboard-ros.sh
```

Open the HTTPS URL printed by Terminal 3 and sign in with the existing LAN account.
The Dashboard monitors the RViz launch by default. For exclusive Web
control, stop and relaunch Terminal 2 with `web_control:=true rviz:=false`.
An Operator can then set the initial pose, wait for **READY** and submit a
Goal, route or Home. Keep the authenticated Operator session during
recovery. **Resume mission** queues confirmation when the task requires
it. **Request STOP** and loss of Web ownership keep the task paused.
**Cancel mission** ends it. The Pi bringup can stay running when switching
interfaces.

Brief LiDAR, odometry, TF and localization interruptions can recover
automatically only after an independent motor cutoff, restart interlock
and feedback contact have been physically verified. The current Pi wiring
uses operator Resume. Once qualified, use both
`estop_gpio:=/dev/gpiochipN:offset` and `auto_resume:=true` on Terminal 1.
The monitored input uses the Ubuntu Humble `python3-libgpiod` 1.x binding,
an active-high healthy 3.3 V signal and a pull-down. The bridge latches any
edge or read failure. A safety event invalidates a queued Resume. A short
loss of commands or status on the same verified DDS connection can recover
when the contact is monitored. RViz and Dashboard path overlays clear on
completion and stay visible during a pause.

NavFn checks the active global path once per second. It computes a new path
for a changed goal or a blocked path. The local controller continues to check
collision and the bridge keeps its existing motor protections.

## Manual and SLAM Mapping

Stop the previous mode with verified STOP before starting a different mode.
Manual motor commands are disabled by default on the current robot pending
isolated hardware acceptance. The commands below check LiDAR and SLAM with
motor power isolated.

Terminal 1 for Mapping.

```bash
cd ~/Projects/PBL4_Dashboard
./amr-network.sh pi mapping stationary_only:=true
```

Terminal 2 for Mapping with RViz.

```bash
cd ~/Projects/PBL4_Dashboard
./amr-network.sh laptop mapping stationary_only:=true
```

For standalone Manual, use the same Laptop terminals.

```bash
# Terminal 1
./amr-network.sh pi teleop stationary_only:=true
# Terminal 2
./amr-network.sh laptop teleop stationary_only:=true
```

Motion commissioning with a PTY or qualified hardware uses
`manual_motion:=true` instead of `stationary_only:=true` on both hosts.
Choose one Manual input:

- Keyboard fallback uses the Laptop launch above. In another Laptop
  terminal run the following and keep the window focused for W/A/S/D.

  ```bash
  ./amr-network.sh ros -- python3 ~/amr_phase_v3_work/ESP32_AMR/tools/amr_manual_keyboard.py --speed 0.045
  ```

- Dashboard input uses `web_control:=true` on the Laptop Mapping or
  Manual launch, then Terminal 3. Open Navigation during Mapping to see
  the live map alongside the hold-to-drive controls. Hardware motion
  qualification applies to both Web Manual and Keyboard Teleop.

When the wheels have stopped and SLAM Toolbox owns `/map`, save the map
from an authorized Laptop terminal. Choose a name that has not been used.

```bash
./amr-network.sh ros -- ros2 run my_amr amr_save_map amr_classroom_defense
```

### Demonstration sequence

1. After Manual motion qualification, start the Mapping pair in the new
   room. Scan using the Dashboard or the RViz and keyboard fallback.
   Mapping starts with an empty SLAM session and publishes live occupancy.
2. Release input, verify STOP and save the map. Stop Laptop Mapping,
   then stop the Pi and confirm **Final STOP and stationary feedback verified**.
3. Start Pi Navigation using Terminal 1. On the Laptop load the saved map:

   ```bash
   ./amr-network.sh laptop navigation map:="$HOME/dev_ws/maps/amr_classroom_defense.yaml"
   ```

4. Set Initial Pose, wait for READY and try a Goal, then a waypoint route.
   For Dashboard control, add `web_control:=true rviz:=false` to step 3 and
   start Terminal 3. Saved Home and waypoints are specific to the active map.
5. To shut down, release Manual input or request STOP and verify stationary
   feedback. Close any keyboard controller, then stop Laptop and Pi
   bringups in that order and verify the Pi's final STOP message.

## Pi rollback

Stop both bringups and verify motor STOP first. Restore the prior deployed
overlay and control directory together. The staged recovery release remains
available for redeployment.

```bash
ln -s "$HOME/robot_ws/install-navigation-resume" "$HOME/robot_ws/install-navigation.rollback"
mv -Tf "$HOME/robot_ws/install-navigation.rollback" "$HOME/robot_ws/install-navigation"
ln -s "$HOME/amr_uart_navigation-resume" "$HOME/amr_uart_navigation.rollback"
mv -Tf "$HOME/amr_uart_navigation.rollback" "$HOME/amr_uart_navigation"
```

For a full rollback, stop the Dashboard and use these commands on the
Laptop after saving any uncommitted changes. Then use the launch commands
above from fresh shells.

```bash
git -C "$HOME/dev_ws/src/my_amr" switch --detach 374aea8
git -C "$HOME/amr_phase_v3_work/ESP32_AMR" switch --detach a757ec9
git -C "$HOME/Projects/PBL4_Dashboard" switch --detach f1ea8f0
source /opt/ros/humble/setup.bash
(cd "$HOME/dev_ws" && colcon build --packages-select my_amr --symlink-install)
npm --prefix "$HOME/Projects/PBL4_Dashboard/frontend" run build
```

See [acceptance and rollback](docs/MASTER_ACCEPTANCE.md) for the regression
results and the limits of the stationary hardware check.
