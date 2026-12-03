# PBL4 AMR quick start

Use an Ubuntu desktop terminal for RViz. Close previous bringups and keep the
physical E-stop accessible. Both hosts use synchronized wall clocks, ROS 2
Humble and ROS domain 42 on the trusted robot LAN.

## Terminal 1 · Raspberry Pi 4

On `robot1` at `192.168.1.11`:

```bash
source /opt/ros/humble/setup.bash && source ~/robot_ws/install-navigation/setup.bash && ros2 launch my_amr robot_bringup.launch.py pi:=192.168.1.11 laptop:=192.168.1.9 control_dir:="$HOME/amr_uart_navigation"
```

Wait for UART startup and the LiDAR scan mode. This command makes motor
control available when Navigation is ready. For a stationary check, isolate
motor power and append `stationary_only:=true`. The Bridge then opens UART
for feedback and STOP verification only.

## Terminal 2 · Laptop

On the Laptop at `192.168.1.9`:

```bash
source /opt/ros/humble/setup.bash && source ~/dev_ws/install/setup.bash && ros2 launch my_amr navigation.launch.py pi:=192.168.1.11 laptop:=192.168.1.9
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
`~/dev_ws/maps/amr_home_trial_01.yaml`. Override the shared DDS domain with
`public_domain:=N` on both hosts and `ROS_DOMAIN_ID=N` on the Dashboard.

## Terminal 3 · Dashboard on the Laptop

```bash
cd ~/Projects/PBL4_Dashboard && ./start-dashboard-ros.sh
```

Open **https://192.168.1.9:8443** and sign in with the existing LAN account.
The Dashboard monitors the RViz launch by default. For exclusive Web
control, stop and relaunch Terminal 2 with `web_control:=true rviz:=false`.
An Operator can then set the initial pose, wait for **READY** and submit a
Goal, route or Home. If feedback pauses a task, keep the same authenticated
operator connection and use **Resume mission** after feedback and verified
STOP recover. **Cancel mission**, **Request STOP**, or lost Web control ends
the task. The Pi bringup can stay running when switching interfaces.

Automatic continuation of a brief LiDAR gap requires a monitored E-stop. If a
verified auxiliary contact is wired to the Pi, supply
`estop_gpio:=/dev/gpiochipN:offset` on Terminal 1 and use the Ubuntu
Humble host's `python3-libgpiod` 1.x binding. The Bridge expects an
active-high healthy 3.3 V signal with pull-down, and latches any
contact transition or read failure. Verify the auxiliary contact and
independent power cutoff with motor power isolated before enabling
this option. Longer gaps and invalid sensor samples require operator Resume.
A latched hardware fault or lost control authority revokes the retained task.
The paused task exists for the current bringup and control connection.

NavFn checks the active global path once per second. It computes a new path
for a changed goal or a blocked path. The local controller continues to check
collision and the bridge keeps its existing motor protections.

## Pi rollback

Stop both bringups and verify motor STOP first. On the Pi, restore the previous
overlay and control directory as a pair. The released folders remain available
for redeployment.

```bash
mv -T "$HOME/robot_ws/install-navigation" "$HOME/robot_ws/install-navigation-resume-link"
mv -T "$HOME/robot_ws/install-navigation-before-resume" "$HOME/robot_ws/install-navigation"
mv -T "$HOME/amr_uart_navigation" "$HOME/amr_uart_navigation-resume-link"
mv -T "$HOME/amr_uart_navigation-before-resume" "$HOME/amr_uart_navigation"
```

For a full rollback, stop the Dashboard and use these commands on the
Laptop after saving any uncommitted changes. Then use the launch commands
above from fresh shells.

```bash
git -C "$HOME/dev_ws/src/my_amr" switch --detach 334fd34
git -C "$HOME/amr_phase_v3_work/ESP32_AMR" switch --detach b206f55
git -C "$HOME/Projects/PBL4_Dashboard" switch --detach a9d8993
source /opt/ros/humble/setup.bash
(cd "$HOME/dev_ws" && colcon build --packages-select my_amr --symlink-install)
npm --prefix "$HOME/Projects/PBL4_Dashboard/frontend" run build
```

See [acceptance and rollback](docs/MASTER_ACCEPTANCE.md) for the regression
results and the limits of the stationary hardware check.
