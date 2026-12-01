# Phase 6F.6 · Native Humble navigation and feedback recovery

## Field failure

The 1 December 2026 laptop launch under
`~/.ros/log/2026-12-01-19-45-36-413372-tanloc-Legion-R9000P-ADR10-13032/`
records the first Goal at 19:46:05.119 and the localization interlock at
19:46:31.370 local time. The 26.25 s interval ended in a cancellation. The
guard saw a valid localization measurement aged 508.5 ms with a 500 ms
limit. The last reported callback interval was 121.2 ms. Immediately before
the interlock, RViz reported a transform extrapolation of about 19 ms.
The Pi log under `~/.ros/amr-bringup/pi/20261201-124525-2933/` records the
verified STOP and the switch to the read-only Bridge. Nav2 accepted later
Goals with the drive still disabled, then reported lack of progress 25 s
after each attempt. Those 25 s came from the Nav2 Progress Checker.

The logs confirm the point of failure in the guard and the resulting loss
of drive admission. They contain no matched LiDAR publisher, subscriber
and AMCL callback timestamps at the failing instant. The relative
contributions of AMCL scheduling, TF filtering and Wi-Fi delivery at that
instant remain undetermined. The startup clock offsets on both hosts
were below 1 ms.

Humble AMCL adds `transform_tolerance` to the originating scan stamp
when publishing `map → odom`, including on scans where the pose estimate
is reused. The guard subtracts this offset before checking measurement
age. The nominal 500 ms localization limit, 500 ms scan limit and
280 ms odometry limit are retained. No pose publication is required on
every scan. The current AMCL motion thresholds are 0.05 m and 0.10 rad.
The wheel odometry and its TF retain the encoder acquisition stamp.

## Navigation and drive safety

| Decision | Phase 6F.6 implementation |
| --- | --- |
| Keep | Two launches, native Nav2 Actions, AMCL, costmaps and lifecycle managers. The 1 Hz Behavior Trees replan with NavFn and follow with RPP. Both costmaps preserve the 0.28 m robot radius and 0.40 m inflation radius. Moving recovery remains outside the shipped trees. |
| Keep | The Laptop verifies the controller writer and command metadata. The Pi private ROS domain restricts the motor Bridge to the local adapter. SSH bootstraps the authenticated session and reports STOP. The session token binds transport to its owner and has no navigation time limit. Independent clock proof and owner liveness remain enforced. |
| Keep | ESP32 watchdog 300 ms, command deadman 230 ms, UART STOP with encoder verification, velocity limits, source cutoffs and physical E-stop. Native action status provides the Goal acceptance timestamp used to reject output from an old Goal. |
| Simplify | Query the two native lifecycle managers for readiness and runtime health. The native managers monitor individual node bonds. The guard checks runtime measurement freshness. The Pi independently enforces the freshness deadline on admitted commands. An ordinary action failure leaves drive readiness available after STOP. |
| Remove | Remove the unused Nav2 velocity smoother process and YAML. The protected writer is the controller. Keep fixed-duration commissioning and its lease confined to legacy modes. |
| Recover | On a temporary feedback gap the Pi inhibits forwarding and verifies STOP. The Laptop cancels active actions and pauses the navigation lifecycle group. AMCL, LiDAR and RViz stay up. After feedback is healthy for 0.6 s within the 3 s recovery window, and ownership and STOP are verified, the Bridge sets a new cutoff and Nav2 resumes. A new Goal is required. |
| Lock | Writer loss, connection loss, clock or ownership failure, UART fault, or feedback that fails to recover require repair and restart of both launches. A successful native Nav2 pause causes new action requests to be rejected during the lock. If the native transition itself fails, the Laptop launch shuts down Nav2. |

RViz uses best-effort for both `/scan` and `/particle_cloud`, matching
Humble AMCL's sensor QoS for the particle cloud. Startup may drop scan
visualizations before the initial pose establishes `map → odom`. The
operator can compare the projected scan with the map after setting an
approximate pose.

References
[Articulated Robotics navigation](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/nav2/),
[Articubot source](https://github.com/joshnewans/articubot_one),
[demonstration](https://www.youtube.com/watch?v=jkoGkAd0GYk),
[Humble AMCL](https://github.com/ros-navigation/navigation2/blob/humble/nav2_amcl/src/amcl_node.cpp),
[Humble lifecycle manager](https://github.com/ros-navigation/navigation2/tree/humble/nav2_lifecycle_manager).

## Verification

- Software regression passed 19 app and 125 control tests, plus both
  host-compiled firmware regression binaries.
- Full-stack ROS 2 Humble mocks use native Actions, costmaps and AMCL
  with synthetic LiDAR, simulated encoders and a UART PTY. They verified
  automatic start after a pose, 10 successful Goals with verified STOP,
  a 134.7 s Goal, a new Goal after an ordinary abort, FollowWaypoints,
  and successful replanning around an obstacle introduced during motion.
- The unit test reproduces the exact 508.5 ms localization age. A separate
  AMCL process suspension tests the real action cancellation, verified
  STOP, native lifecycle pause and resume, and motion only on a new Goal.
  Sustained LiDAR loss, a frozen controller ingress worker, and transport
  loss verify STOP and reject new Goals during the safety lock.
- A tighter obstacle setup produced a valid detour plan but hit the
  Progress Checker in the mock. The released configuration keeps the
  existing velocity limits, footprint and collision detection. Physical
  clearance and movement around obstacles remain to be tested.
- Laptop and Pi built successfully. The isolated Pi check passed live
  ownership, clock proof and STOP with no Goal issued. AMCL corrected
  the approximate seed `(0.782, -0.566, -0.093)` to
  `(0.744, -0.566, -0.096)` using 1,862 particles. Scan-to-map nearest
  occupied cell p50/p90 improved from 0.108/0.318 m to 0.102/0.283 m
  while odometry stayed at zero. This check covers stationary behavior only.
- In a stationary timing sample, LiDAR acquisition took about 134 ms.
  DDS delivery was 0.68 ms median and 1.59 ms maximum on the Pi, versus
  11.13 ms median, 73.69 ms p95 and 163.44 ms maximum on the Laptop.
  The Laptop callback delay stayed below 1 ms in that scan sample.
  Another run saw a 1.12 s ping spike and a startup SSH clock query
  timeout. Navigation never gained motor authority on that launch.
  Logs are available under `~/amr_debug/phase6f6/`.

## Deployment and rollback

Existing Pi source paths are `~/robot_ws/src_phase6f1/my_amr` and
`~/amr_uart_v33_phase6f1`. Use the [existing overlay build commands](PHASE_6F3.md#deployment).
Deploy the app bringup, configuration and launch changes together with the
Pi-side Python changes from the control repository. The Laptop reads the
source worker from its local ESP32_AMR checkout.

Stop both launches and verify STOP before rollback. The Pi backup
`~/amr-backups/phase6f5-before-6f6.tar.gz` contains the two deployed
source trees. Extract it in `/home/ubuntu` and rebuild the Pi overlay.
The Laptop baselines are app `5e2fb93` and control `9fffabc`. The
pre-edit Git bundles are `~/my_amr-phase6f5.bundle` and
`~/ESP32_AMR-phase6f5.bundle`. Use those revisions in clean checkouts,
then rebuild the Laptop overlay. Both components should run the same
phase.
