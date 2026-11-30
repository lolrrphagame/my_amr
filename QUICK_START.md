# AMR Phase 6F.3 quick start

Start with drive-motor power isolated and the previous AMR terminals closed. Keep the physical cutoff accessible throughout. For the existing Pi overlay and control checkout, use the [Phase 6F.3 deployment and rollback instructions](docs/PHASE_6F3.md).

## Terminal 1 on the Raspberry Pi

From a laptop terminal, connect with `ssh ubuntu@192.168.50.11` first.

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

1. With motor power isolated, check the physical cutoff, clear area, trusted LAN and clocks. Type `VERIFY_STATIONARY`. The laptop samples public feedback for 120 s while the Pi simultaneously checks stationary STOP, ownership and both clock proofs for 120 s.
2. For a motion trial approved by the operator, check the path and cutoff before restoring motor power and typing `ACTIVATE_MOTION` at the prompt. Wait for **Motion authorized with verified stationary STOP**. The default grant lasts **180 s from confirmation** and includes waiting for a Goal. Each Goal has **up to 30 s** within the time remaining on the grant. Terminal 1 shows the current phase and time remaining.
3. Select **Nav2 Goal** in RViz. Click and drag to set the position and heading. Wait for **SUCCEEDED and verified STOP** in Terminal 3, then select the next Goal. Nav2, AMCL, LiDAR and RViz keep running between Goals.
4. To end the grant, press Ctrl+C in Terminal 3. Canceling a running Goal in RViz also locks movement. For either case, look for **Final STOP and stationary feedback verified** in Terminal 1. Use the physical cutoff if STOP is unverified.
5. After a fault or expiry, check the reported reason and verify STOP. When the feedback is healthy and the operator is ready, rerun `ros2 run my_amr activate` in Terminal 3 for a new grant. After closing the activation, stop Terminal 1 for a full robot shutdown, verify final STOP there, then close Terminal 2.

For a motor-isolated check, use `ros2 run my_amr activate --stationary-only`. It runs the same parallel checks and returns to passive operation after verified STOP. Keep drive-motor power isolated throughout. Add `--refine-amcl` to request one no-motion AMCL update, inspect scan alignment in RViz and type `VERIFY_ALIGNMENT` before the preflight starts.

The [troubleshooting guide](docs/TROUBLESHOOTING.md) explains the component logs, fault recovery and the remaining teleop transport issue.

## Mapping or teleop

Start Terminal 1 with `mode:=mapping` or `mode:=teleop`. In Terminal 2 replace `navigation.launch.py` with `mapping.launch.py` or `teleop.launch.py`. These are passive by default. Mapping launches SLAM Toolbox and a map view. Teleop launches wheel odometry, the model and readiness checks. See [legacy hold-to-drive testing](docs/TROUBLESHOOTING.md#legacy-teleop-transport) for the motor-isolated workflow.
