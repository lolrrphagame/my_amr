# Phase 6F.4 · Native Humble navigation

The workflow uses a saved SLAM map, AMCL, Nav2 and the RViz Navigation 2
panel, following the [Articulated Robotics walkthrough](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/nav2/)
and [demo](https://www.youtube.com/watch?v=jkoGkAd0GYk). The
[articubot_one repository](https://github.com/joshnewans/articubot_one) is
a reference for robot package layout. The laptop overlay continues using Humble.

The RViz panel now uses the native `NavigateToPose`, `NavigateThroughPoses`
and `FollowWaypoints` endpoints. Activate owns one explicit operator grant
over the existing SSH heartbeat. It observes three distinct, fresh stamps
per feedback stream after ownership is established and again at release.
The timeout while waiting for readiness bounds that check. Nav2's existing
progress checker requires 0.05 m in 25 s during path following. There is no
navigation session or per-Goal wall-time budget.

The controller remains the protected Twist writer. The Source observes
standard Nav2 status and forwards movement only for one executing Goal.
The existing clock-checked relay carries the Nav2 goal timestamp to the
Bridge. The Bridge requires verified STOP when a newer Goal supersedes
movement and rejects older Goals. A controller zero still invokes the
existing STOP and stationary verification. Ordinary action failure leaves
healthy authorization available. Loss of ownership, clocks, feedback,
command freshness, or the activation lease locks movement. The laptop
requests cancellation through the standard action services and a new
operator grant is required. The ESP32 firmware continues to enforce the
300 ms watchdog. The Bridge retains the 230 ms movement deadman, velocity
limits and UART STOP verification.

The replan-only trees use standard BT nodes and a 1 Hz planner update.
They avoid behaviors that rotate, reverse or clear live obstacles behind
the guarded controller. Waypoint Follower stops its route at a failed
waypoint. NavFn and RPP stay in place.

## Field log · 22:31 run on 30 November 2026

The laptop logs are `~/.ros/log/2026-11-30-22-31-23-158924-tanloc-Legion-R9000P-ADR10-26096/`
and `~/.ros/amr-bringup/laptop/20261130-223123-26096/`. The matching
Pi component logs are `~/.ros/amr-bringup/pi/20261130-153113-2602/`.

- Nav2 began at `(-0.26, 2.37)` toward `(-0.25, 2.75)` at 22:35:11.327.
  The controller first reported collision at 22:35:20.898. NavFn rejected
  the replan at 22:35:21.628 and Nav2 aborted. The Pi verified final STOP
  after Phase 6F.3 revoked authority on action status 6.
- Both coordinates map to free pixels in the saved 0.05 m SLAM map.
  The nearest occupied static pixel center is about 0.66 m from the
  start and 0.68 m from the target. The runtime planner also uses live
  obstacle marking. The logs lack the failure-time scan and costmap,
  so they cannot identify which obstacle or pose produced the collision.
- Both costmaps use radius 0.28 m and inflation radius 0.40 m. The modeled
  chassis is 0.25 m square and offset forward by 0.085 m. Its furthest
  corner is about 0.244 m from the axle frame. The wheel envelope is
  narrower and the modeled scan plane is about 0.278 m above the ground,
  above the chassis and camera. This comparison uses the URDF. Physical
  accessories and actual self-returns require a measured scan.
- Global costmap uses the saved static map and live obstacles. The rolling
  local costmap uses live obstacles in `odom`. The preflight passed
  freshness checks. The recorded TF extrapolations precede the collision
  and do not establish a transform failure at the abort. A stationary
  check can validate current alignment, but cannot recreate the historical
  dynamic costmap.

## Deploy and rollback

The local pre-edit bundles are under `~/amr_debug/phase6f4-backup.ADrHSy/`.
Keep motor power physically isolated during deployment and standing tests.
Use the Pi's existing overlay paths and the build commands in
[Phase 6F.3](PHASE_6F3.md#deployment).

Sync `my_amr/amr_bringup/` as a directory, removing the retired action proxy
from the synced directory. Also sync `CMakeLists.txt`, `scripts/amr_navigation`,
`config/bringup.yaml`, `config/nav2_amr_real.yaml`,
`config/navigate_through_amr_safe.xml`, and `launch/navigation_servers.launch.py`
into `~/robot_ws/src_phase6f1/my_amr/`. On the Pi, sync the control files
`amr_ground_protocol.py`, `amr_nav2_peer.py`, `amr_ros2_bridge_v3_2.py`,
`amr_ros2_bridge_v3_3.py`, and `tools/amr_cmd_vel_adapter.py` into
`~/amr_uart_v33_phase6f1/`. `tools/amr_nav2_source.py` runs from the laptop
control checkout. Rebuild both overlays before running the Quick Start.

To roll back, stop bringup and verify STOP. On the Pi restore `amr_bringup`,
`config`, `launch`, `scripts` and `CMakeLists.txt` from the recorded backup
to `~/robot_ws/src_phase6f1/my_amr/`, then restore its `control/` directory
contents to `~/amr_uart_v33_phase6f1/`. Sync the backed-up app directories with
deletion enabled so new Phase 6F.4 files are removed from those directories.
Rebuild the Pi overlay. For clean laptop checkouts use app commit `8181ad0`
and control commit `9cd45d2`, then rebuild the laptop overlay.

## Verification

The headless full-stack mock used real Humble processes, synthetic LiDAR,
a mock UART, and the native action clients. Goals A/B/C and FollowWaypoints
succeeded with verified STOP. The synthetic map wall caused a normal
NavFn abort. The next Goal succeeded under the same grant. Source-loss
and scan-loss mocks locked motion, stopped, canceled Nav2 and stayed
disarmed after feedback returned. The stationary mock verified the
optional AMCL request. Regression results were 19 Bringup tests, 123
control Python tests and two native firmware C suites. Changes pass
Flake8 and PEP 257.

A second mock selected Goal A with the RViz tool, drove to it, then passed
B, C and FollowWaypoints through native actions. Its logs are in
`/tmp/amr-bringup-mock-zlusbjt2/`. The two-terminal launcher was checked
for process cleanup after closing during startup.

The deployment backup on Pi is
`/home/ubuntu/amr-phase6f4-predeploy.yvfaWP`. Both overlays built. With
drive power isolated, the first physical stationary attempt hit the
existing SSH lease deadline. The Pi verified STOP and preserved passive
bringup. A manual retry passed live readiness, Adapter ownership, both
clock proofs and final STOP. The final deliberate shutdown verified
STOP again and freed the UART and LiDAR serial devices.

A separate planner-only request on the actual stationary robot returned
`SUCCEEDED` and 21 poses for the old target. The current global target cost
was 0 and the closest lethal cell center was 0.675 m away. The sampled
local map had 160 lethal cells. Across 20 current scans the lowest valid
range was 0.505 m and there were zero returns below 0.20 m. These are
current observations after the operator reset the initial pose. The
historical collision source is unresolved. Physical verification was
stationary, with no drive-power trial.

Physical logs and probe output are in
`~/amr_debug/phase6f4/stationary.VD34j0/`. Pi logs are in
`~/.ros/amr-bringup/pi/20261130-155218-4350/`.

## AMCL convergence

The standard Humble localization launch loads the saved SLAM map and
uses AMCL to estimate the correction between `map` and `odom`.
**2D Pose Estimate** supplies an approximate position, heading and
covariance. The RViz prior uses diagonal X/Y/yaw variances of
`0.25 m²`, `0.25 m²` and `0.06854 rad²`, corresponding to standard
deviations of 0.50 m and 15°. RViz shows `/particle_cloud`,
`/amcl_pose` with covariance, and the live scan over the map.

AMCL uses the differential model, likelihood field, 60 beams and
500–2,000 particles. After the first update, Humble normally updates when
either odom coordinate changes by more than `update_min_d = 0.05 m`,
or yaw changes by more than `update_min_a = 0.10 rad` (5.7°), since
the last update. Fresh `map → odom` messages can republish the same
estimate while stationary. For a fresh scan update at a standstill, use
the native service with drive power isolated and recheck the overlay.

```bash
ROS_DOMAIN_ID=42 ros2 service call /request_nomotion_update std_srvs/srv/Empty '{}'
```

[Humble AMCL update and TF implementation](https://raw.githubusercontent.com/ros-navigation/navigation2/humble/nav2_amcl/src/amcl_node.cpp)

### Measurements on 30 November 2026

- **Robot in read-only mode.** The operator gave one rough estimate.
  Over the first three seconds, AMCL published one pose and particle
  cloud. After eight native no-motion requests it had published nine.
  `map → odom` shifted approximately 12 cm relative to the initial
  estimate, while `odom → base_link` remained zero in the recorded
  samples. The AMCL covariance diagonals decreased from
  `[0.17240, 0.21589, 0.06330]` after the first update to
  `[0.01267, 0.04445, 0.01320]` and the cloud went from 1,957 to 501
  particles. Scan endpoint distance to the nearest occupied map-cell
  center was p50/p90 **9.5/19.0 cm** when projected from the initial
  estimate, **6.4/15.4 cm** after the first AMCL update, and
  **2.8/10.1 cm** after the forced updates. The heading in this run
  changed little. These are overlay measurements without surveyed
  ground truth. Successive scans taken in place are correlated, so a
  smaller cloud or covariance alone cannot establish accuracy.
- **Synthetic scans from the saved map.** Three approximate seeds were
  offset by 25–36 cm and 12–18°. During fixed odometry each produced
  one pose update. With 0.48 m of simulated motion and a 0.48 rad turn,
  the native filter reduced pose error to approximately 6–14 cm and
  4–8° without forced updates. In separate stationary trials, eight
  native no-motion requests reduced the error to roughly 1–6 cm and
  2–5°. These are controlled results against synthetic ground truth.

The AMCL parameters used for the checks are in
`config/amcl_amr.yaml`. The eight service requests were part of the
measurement procedure. Logs are in `~/amr_debug/amcl-humble/`.
