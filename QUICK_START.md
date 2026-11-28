# AMR Phase 6F.2 quick start

Use the [incremental deployment instructions](docs/PHASE_6F2.md) on an existing Phase 6F.1 installation. Start with motor power isolated and the previous AMR processes closed. Keep the physical cutoff accessible throughout.

## Terminal 1 on the Raspberry Pi

```bash
source /opt/ros/humble/setup.bash
source ~/robot_ws/install-phase6f1/setup.bash
ros2 launch my_amr robot_bringup.launch.py
```

Look for `UART/ESP32=linked`, `Bridge=READ_ONLY`, `STOP=verified` and `authorization=DISABLED`. Confirm the LiDAR driver's startup log reports **Sensitivity**.

## Terminal 2 on the laptop

```bash
source /opt/ros/humble/setup.bash
source ~/dev_ws/install/setup.bash
ros2 launch my_amr navigation.launch.py
```

The default map is `~/dev_ws/maps/amr_home_trial_01.yaml`. Set `map:=/absolute/path/map.yaml` for a different site. In RViz use **2D Pose Estimate** at the robot's actual position and heading. Check that the live scan aligns with the map. Wait for **Public feedback verified**.

## Terminal 3 on the laptop

Open one additional terminal and keep it open for the session.

```bash
source /opt/ros/humble/setup.bash
source ~/dev_ws/install/setup.bash
ros2 run my_amr activate
```

For a motor-isolated verification, run `ros2 run my_amr activate --stationary-only` in place of the last command. It performs a 120 s feedback preflight and a 120 s stationary ownership check, then stops and reports verified STOP. Keep motor power isolated for the entire run. Optional `--refine-amcl` requests one no-motion AMCL update and asks you to type `VERIFY_ALIGNMENT` after rechecking the pose and scan in RViz. The update alone does not establish localization accuracy.

1. With motor power isolated, check the physical cutoff, clear area, trusted LAN and clock tracking. Type `VERIFY_STATIONARY` when prompted. The command runs the feedback preflight and stationary ownership check.
2. In normal activation, the command stages a fresh session and repeats the feedback preflight. Once the Adapter has verified ownership and clocks, verify clearance and the cutoff and type `ACTIVATE_MOTION` when prompted. Wait for **Motion authorized with verified stationary STOP**.
3. When a motion trial has been separately approved, select **Nav2 Goal** in RViz, then click and drag on the map to set position and heading. Use a single goal. Wait for RViz to report the result and for the Pi to report verified stationary STOP.
4. To stop the session, cancel any active goal in the Navigation 2 panel and press Ctrl+C in the activation terminal. Check Terminal 1 for **Final STOP and stationary feedback verified**. Use the physical cutoff if STOP is unverified. Keep the laptop launch open to preserve localization if you need a new Pi and activation session.

The [troubleshooting guide](docs/TROUBLESHOOTING.md) explains the component logs, fault recovery and the remaining teleop transport issue.

## Mapping or teleop

Start Terminal 1 with `mode:=mapping` or `mode:=teleop`. In Terminal 2 replace `navigation.launch.py` with `mapping.launch.py` or `teleop.launch.py`. These are passive by default. Mapping launches SLAM Toolbox and a map view. Teleop launches wheel odometry, the model and readiness checks. See [legacy hold-to-drive testing](docs/TROUBLESHOOTING.md#legacy-teleop-transport) for the motor-isolated workflow.
