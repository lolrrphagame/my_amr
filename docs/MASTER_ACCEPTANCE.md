# PBL4 master acceptance

## Deployed navigation

Laptop RViz sends native Humble Nav2 actions. The controller is the sole
protected Twist writer. The Pi adapter and private-domain Bridge check
owner identity, original stamps and feedback deadlines before UART
motion. ESP32 retains closed-loop PI, watchdog, stall protection and
verified UART STOP. Wheel odometry runs on the Laptop from the Pi's
encoder telemetry and retains the measurement stamp. The public ROS
graph carries LiDAR, odometry, TF, map and actions.

The automatic Navigation guard uses the command link's bounded clock
proof at readiness. Legacy activation retains its chrony checks. Runtime
lifecycle polling distinguishes an explicit inactive result from a delayed
or missing reply. Native lifecycle management, feedback cutoffs and
deadman continue to govern actual admission. An active snapshot must be
recent for initial readiness. Recovery can use the last confirmed
localization lifecycle state alongside live scan, odometry and TF.

A temporary feedback lapse cancels the current action and verifies STOP.
When feedback recovers, the authority cutoff requires a new action.
Confirmed localization deactivation, source loss and sustained feedback
loss lock the drive. Session identities, clock proof and separated ROS
domains remain because those mechanisms prevent stale or unauthenticated
command admission on the drive path. Nav2's stock lifecycle manager and
action services handle tasks. There is no task-duration or idle cap.

The field-tested tuning is retained for both costmaps. Radius is 0.28 m,
inflation 0.35 m, inflation scaling 5.0, and resolution 0.05 m. NavFn and
RPP remain. RPP uses 0.05 m/s desired speed, 0.03 m/s minimum approach
speed and 0.25 rad/s heading rotation. Bridge ceilings remain 0.06 m/s
linear, 0.35 rad/s angular and 15 RPM per wheel, with the 5 RPM nonzero
floor. Mixed under-floor requests stop instead of silently changing
curvature. The Bridge now logs requested and limited body/wheel targets
and measured RPM on entering that inhibit condition.

[Articulated Robotics design](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/nav2/),
[Articubot source](https://github.com/joshnewans/articubot_one),
[demonstration](https://www.youtube.com/watch?v=jkoGkAd0GYk),
[Humble lifecycle manager](https://github.com/ros-navigation/navigation2/tree/humble/nav2_lifecycle_manager),
[Humble waypoint follower](https://github.com/ros-navigation/navigation2/tree/humble/nav2_waypoint_follower).

## Evidence

- The logs for Laptop runs `20261201-203127-25146` and
  `20261201-203148-25380` show the extra SSH clock query timing out.
  The latest lifecycle lock was recorded as inactive **or** unavailable.
  That old message provides no evidence of a negative native reply.
- The 21:21 navigation log shows three Pi feedback deadlines and a
  scan timeout at 508.4 ms. Pi run `20261201-144254-8479` separately
  confirms a command deadman expiry and successful STOP. Archived
  aggregate logs lack matching speed and RPM samples for the physical
  Progress Checker failures.
- In the isolated master run, a scan acquisition lasted 797.5 ms,
  measured independently from transport on the Pi. The same run showed
  a scan age up to 805.8 ms on the Laptop. Laptop DDS delivery had a
  4.76 ms median and 361.92 ms maximum. It is possible to exceed the
  500 ms gate before DDS delivery. These measurements do not establish
  the root cause of the long acquisition at the LiDAR/driver itself.
  Logs are in `~/amr_debug/master-stationary/`.
- Humble full-stack mocks passed startup with an unavailable standalone
  chrony command, a 134.9 s Goal, 305 s idle between Goals, ten
  successful Goals, an ordinary abort followed by success, three
  FollowWaypoints entries, aligned NavigateThroughPoses, turning at
  the destination and verified shutdown. The standard mixed-RPM
  regression confirmed STOP and controlled reentry. A curved approach
  after a large heading change and the obstacle route with the current
  costmap hit the Progress Checker. The latter still replanned a 0.47 m
  lateral detour. An earlier RPP heading rotation threshold was tested
  in a temporary configuration and still aborted. That run logged a
  mixed request of 0.030 m/s and 0.087 rad/s, producing about 3.72 and
  9.46 RPM. The 5 RPM floor therefore inhibited a real command in the
  mock; it does not by itself establish every cause of the physical
  failures. The field-tuned config and stall limits are retained.
- The isolated Pi4 check verified UART, LiDAR, odometry, TF, AMCL,
  ownership, clocks and final STOP. ROS monitor received the 122 × 252
  occupancy grid, a projected scan and AMCL map pose. A diagnostic
  approximate pose refined the scan agreement from 0.123/0.483 m
  p50/p90 to 0.098/0.405 m. The robot remained stationary. Both serial
  devices were released on normal shutdown.

## Dashboard and acceptance boundary

The existing Caddy and FastAPI LAN deployment can run the Dashboard in
authenticated ROS 2 monitoring mode. One RCLPY executor on the Laptop
reads the public domain and provides shared bounded telemetry. The
browser shows real map, TF, projected scan, odometry, available paths,
native action feedback and Bridge data. Real mode starts independently
of the simulator. Camera, IMU and battery remain unavailable.

The prepared Dashboard can observe RViz missions. Web goal intake,
waypoint execution, initial pose, remote cancel/STOP, speed changes
and manual controls remain outside the accepted real deployment. The
tight-route progress failure is an open navigation gate. A safe Web
motion release also needs acceptance of action ownership across RViz
and Dashboard and cancel on abrupt backend loss. Native Humble goals
can outlive their ActionClient.

## Rollback

The pre-edit local bundles and original costmap changes are in
`~/amr-master-preedit.ck8uy2/`. Restore the app checkout at `0e99fa8`
with its saved local patch if needed, control at `a55a399`, and the
Dashboard at `6427910`. Save or commit current work before checking
out a baseline. The Pi source backup is
`~/amr-backups/master-predeploy.tar.gz`. After STOP and closed launches,
extract it under `/home/ubuntu` and rebuild the existing overlay using
the [deployment commands](PHASE_6F3.md#deployment). The stateful
Dashboard account store and Caddy CA are outside the checkout.
