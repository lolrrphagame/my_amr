# Phase 6F.5 · Two-terminal navigation

The operator starts Pi Bringup and laptop Navigation, initializes AMCL in
RViz and submits a fresh native Nav2 Goal after background readiness.
Nav2 owns NavigateToPose and the waypoint actions, following the
[Articulated Robotics workflow](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/nav2/)
and [video](https://www.youtube.com/watch?v=jkoGkAd0GYk) on ROS 2 Humble.
The [reference repository](https://github.com/joshnewans/articubot_one)
illustrates the robot package layout.

The Pi starts one motion-inhibited Bridge and keeps it through normal
readiness and navigation. The laptop launch runs the existing readiness
and authority checks in the background. The existing authenticated SSH
link exchanges the private Bridge session and STOP/fault reports.
Navigation uses no application heartbeat or session timer on that link.
An SSH disconnect revokes permission when detected. The protected
command path independently checks owner identity, current DDS command,
clock proof and feedback freshness. It retains the 230 ms movement deadman
and the ESP32 300 ms watchdog. The Bridge admits only Goal timestamps
newer than its own release. A serious fault verifies STOP and leaves the
Pi passive. Both launches must be restarted before a fresh Goal can move
the robot. Mapping and legacy hold-to-drive retain their existing entry
points.

The existing AMCL, map, URDF, motor parameters, planner, controller and
collision configuration are used with the same freshness limits.

## Deployment

Both overlays use the existing Phase 6F.1 paths on the Pi. With motor power
isolated, sync the updated app source into `~/robot_ws/src_phase6f1/my_amr/`,
and `amr_ros2_bridge_v3_3.py` into `~/amr_uart_v33_phase6f1/`. Rebuild
both app overlays using the [existing build commands](PHASE_6F4.md#deploy-and-rollback).
Keep the existing laptop and Pi profile paths. The default VNPT peer addresses
are 192.168.1.5 and 192.168.1.7. Both launches accept `pi:=` and `laptop:=`.

The Pi deployment backup is `/home/ubuntu/amr-phase6f5-predeploy.ttnDNK`.
Stop both launches and verify STOP before restoring its app files and
Bridge file to their original directories. Rebuild the Pi overlay. The
pre-change laptop commits are `27eefb9` in my_amr and `cb5c994` in
ESP32_AMR.

## Verification

The automatic-launch mock checked disarmed startup before AMCL pose,
duplicate launches and exclusive UART ownership. After AMCL initialized,
A/B/C and the standard FollowWaypoints action all passed through the
same Bridge. A blocked Goal aborted normally and the next Goal succeeded.
Source loss, SSH relay disconnect and temporarily missing LiDAR caused
verified STOP and latched inhibition. Recovery produced no additional
ARM or velocity frames. The stationary-only mock and the 19 app and 124
control Python regressions passed, along with both native C suites.

### VNPT measurements on 1 December 2026

Both peers used Wi-Fi on 5660 MHz. Laptop-to-Pi ICMP RTT averaged 7.95 ms
with a 90.80 ms maximum over 70 packets before ROS, and 4.07 ms with a
9.92 ms maximum over 100 packets during the passive ROS launch. Both
samples had zero loss. A passive capture of 75 scans measured p95 scan
acquisition of 134.48 ms and header-to-DDS-write time of 135.00 ms.
DDS delivery p95/max were 16.01/53.07 ms. Callback scan age p95/max
were 149.10/187.93 ms. The acquisition accounted for most scan age in
this capture. Ping spikes appeared without ROS. These short samples do
not isolate the cause of the occasional larger spikes. The application
freshness limits remain in place. Logs are under `~/amr_debug/phase6f5/`.

### Motor-isolated Pi run

The updated Pi and laptop overlays built, and deployed code checksums
matched. With `stationary_only:=true`, the Pi linked to ESP32, started
LiDAR in Sensitivity mode, and reported verified STOP while the laptop
waited for an initial pose. AMCL did not receive a pose during this run,
so the physical check covered startup and passive feedback, and left the full
post-pose readiness check for the follow-up below. Laptop shutdown returned the
Pi to read-only mode and reported verified STOP. Pi shutdown verified
STOP again and freed both serial devices. All Goal tests for this phase
used the full-stack mock.


### Automated stationary follow-up

Both real launches started from closed terminals with
`stationary_only:=true` on the laptop. A diagnostic seed from the prior
session passed the startup interlocks but fit the live scan poorly
(p50/p90 36.5/199.3 cm). AMCL’s native global localization and
20 no-motion updates produced a candidate near
`(-0.62 m, -0.24 m, -0.162 rad)`. Scan endpoint distances to occupied
map-cell centers were p50/p90 9.4/26.8 cm at that candidate.

On a second clean start, the diagnostic used that candidate as an
approximate initial pose. Live feedback, Adapter ownership and stationary
STOP all passed. After completion, the live scan/map residual was
p50/p90 7.0/27.3 cm. The diagnostic measured alignment against the
saved map without independent ground truth. Drive authorization stayed
disabled. Shutdown verified final STOP and released both serial
devices. The diagnostic poses were temporary and the operator workflow
still uses 2D Pose Estimate. No AMCL settings changed.

Logs are in `~/amr_debug/phase6f5/auto-stationary.731l7k/`.
