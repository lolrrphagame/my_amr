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
3. During a LiDAR hold, **AMR Drive** shows Drive unavailable. If the
   Pi has a verified E-stop input and the hold recovers safely, Nav2
   continues its current task. Cancel or STOP ends it. For other
   interruptions, wait for Drive ready and explicitly send a new Goal.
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
Goal, route or Home. Close the Web task with **Cancel** or **Request STOP**.
The Pi bringup can stay running when switching interfaces.

The brief hold can resume motion only with a monitored E-stop. If a
verified auxiliary contact is wired to the Pi, supply
`estop_gpio:=/dev/gpiochipN:offset` on Terminal 1 and use the Ubuntu
Humble host's `python3-libgpiod` 1.x binding. The Bridge expects an
active-high healthy 3.3 V signal with pull-down, and latches any
contact transition or read failure. Verify the auxiliary contact and
independent power cutoff with motor power isolated before enabling
this option. Without the input, stale LiDAR continues to cancel the task.

See [acceptance and rollback](docs/MASTER_ACCEPTANCE.md) for the regression
results and the limits of the stationary hardware check.
