# AMR Phase 6F.4 quick start

Start with the previous terminals closed and drive-motor power isolated.
Keep the physical E-stop within reach. Both machines use ROS 2 Humble.

## Terminal 1 · Raspberry Pi 4

From the laptop, connect to the Pi with `ssh ubuntu@192.168.50.11`.

```bash
source /opt/ros/humble/setup.bash
source ~/robot_ws/install-phase6f1/setup.bash
ros2 launch my_amr robot_bringup.launch.py
```

Wait for `READ_ONLY`, `STOP=verified` and the LiDAR scan mode.

## Terminal 2 · Laptop

Use an Ubuntu desktop terminal for RViz.

```bash
source /opt/ros/humble/setup.bash
source ~/dev_ws/install/setup.bash
ros2 run my_amr amr_navigation
```

1. In RViz, use **2D Pose Estimate** once to give AMCL an approximate position and heading. Watch **AMCL Particle Cloud** and check that the live scan lines up with the saved walls before authorizing motion. Repeating the pose estimate resets the particle filter. Press **Enter** in Terminal 2 and type `VERIFY_STATIONARY` when prompted.
2. When the stationary checks pass, verify that the path and E-stop are clear. For an approved motion trial, restore drive power and type `ACTIVATE_MOTION`. Wait for **Motion authorized with verified stationary STOP**.
3. Select **Nav2 Goal** and drag to set the arrival heading. Before a new manual Goal, wait for the current result and `STOP=verified` in Terminal 1. Use **Waypoint Mode** in the Navigation 2 panel for a sequence of poses. Nav2 runs the route and stops the route on a failed waypoint.
4. After a safety lock, verify STOP and resolve the reported fault. A fresh **Enter** and operator confirmation are required before motion can resume. Press Ctrl+C in Terminal 2 to end operation, then Ctrl+C in Terminal 1 and verify **Final STOP and stationary feedback verified**.

The default map is `~/dev_ws/maps/amr_home_trial_01.yaml`. Pass
`map:=/absolute/path/map.yaml` after `amr_navigation` for a different map.
For a motor-isolated check, use `ros2 run my_amr amr_navigation --stationary-only`
and keep drive power isolated for the entire check.

At a standstill AMCL performs an initial scan update. If further refinement
is needed before motion, use its built-in `/request_nomotion_update` service
and recheck the scan overlay. See the [AMCL measurements](docs/PHASE_6F4.md#amcl-convergence).

Mapping and legacy teleop still use their respective launch files. See the
[troubleshooting guide](docs/TROUBLESHOOTING.md) for the legacy transport and
[Phase 6F.4](docs/PHASE_6F4.md) for deployment, rollback and collision evidence.
