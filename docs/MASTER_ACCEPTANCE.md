# PBL4 master acceptance

## Waypoint hold on a transient LiDAR delay

The field log on 2 December 2026 at 23:58:22 +07 reported a structurally
valid scan at 504.3 ms age and 121.8 ms between scan callbacks. The
velocity gate immediately requested cancellation and Nav2 accepted
requests for the pose, path and waypoint actions. The age is measured
from the LiDAR header. The callback interval measures the two recent
arrivals and gives no breakdown of scan acquisition, DDS delivery,
executor queue and the quiet time since the last callback. The
original incident log did not record those components. The velocity
gate now logs them separately on a stale scan.

The motion cutoff remains 500 ms at the Laptop, with the existing
command and clock budgets on the Pi. An eligible LiDAR-only delay
sends zero immediately and retains the same native task for up to one
second. The budget covers one fresh scan, a local costmap update and
the existing UART stationary verification. While held, a new scan
must arrive with valid odometry and TF, the same task and authority
must remain active, and the Pi must confirm stationary STOP. The
existing local costmap publishes its footprint after an update.
Only a newly generated Controller command after that update can
resume a retained task. The stock Controller also tests
`isCurrent()` before computing its output. Persistent loss, invalid
data, action cancellation, link expiry and E-stop retire the task.
The command link deadman and epoch revocation still apply. Following
a hard stop, the gate requests native cancellation and keeps motion
inhibited until the previous actions have retired. In combined
hard-fault trials, some Humble Waypoint Follower cancellations held
the action for over eight seconds after UART STOP. The independent
fault trials completed native cancellation without replay.

The Pi must observe the independent E-stop's auxiliary contact to
permit automatic resume. The optional `estop_gpio` input is active
high when healthy. A transition, open contact or read failure
latches the Bridge until restart. On the deployed robot the input
is currently unconfigured and automatic resume is therefore
disabled. The physical contact was emulated only in mock tests.
The Pi was operated in software stationary-only mode and no motor
power was enabled for verification.

Read [Quick Start](../QUICK_START.md#terminal-1--raspberry-pi-4)
for launch options. The existing costmap and Feasible RPP settings
are used unchanged. References are
[Articulated Robotics Navigation with Nav2](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/nav2/),
[Humble observation freshness](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/observation_buffer.cpp),
[Humble costmap update](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/costmap_2d_ros.cpp)
and [Humble Controller](https://github.com/ros-navigation/navigation2/blob/humble/nav2_controller/src/controller_server.cpp).

Verification used a Humble full-stack mock with a PTY ESP32. Three
scans were injected at 504.3 ms acquisition-to-publication age in one
native FollowWaypoints action. All three waypoints succeeded.
Cancel during hold, sustained loss, loss of the command stream and
E-stop prevented replay. An authenticated WebSocket STOP during
hold verified STOP and a subsequent new route. A two-second block of
DDS packets on the Pi Wi-Fi interface invalidated the old command
epoch. The read-only UART Bridge recovered its DDS link, retained
verified stationary STOP and verified STOP again on shutdown. The
Pi LiDAR did not start streaming during the new hardware tests. The
driver first timed out and then returned `80008002` starting the scan
mode on retry. Fresh physical scan timing and loaded-motion resume
remain unverified. The Laptop, Pi and Dashboard frontend were
rebuilt. The ESP32 bridge/protocol suite passed 129 tests and
15 targeted Dashboard backend tests passed. The Pi backup before this change is
`~/amr-backups/pre-waypoint-scan-hold.tar.gz`. The prior revisions
are my_amr `90ed8ef` and ESP32_AMR `4aeae81`.

## Single-domain Navigation on ROS 2 Humble

| | Laptop | Pi4 |
| --- | --- | --- |
| Previous | Navigation Guard, SSH control connection, Nav2 source and a clock helper | Pi Authority, SSH connector, private DDS Adapter, Motor Bridge and a joint telemetry worker |
| Current | One Navigation velocity node next to native Nav2 servers | One Motor Bridge with UART, command deadman, encoder telemetry and STOP verification |

Wheel odometry and the robot state publisher stay on the Laptop. The LiDAR
stays on the Pi. RViz and the Web Dashboard submit native Humble actions.
The Controller Server publishes Twist to `/amr/nav2_cmd_vel`. The Laptop
velocity node forwards short-lived TwistStamped messages on
`/amr/cmd_vel` over DDS domain 42 to the Pi. The Pi
checks the exact DDS endpoint, original controller stamp, feedback deadline
and current Bridge epoch before UART motion. A transport loss rotates the
epoch, verifies STOP and requires a fresh neutral sample. The Laptop then
requires the old native tasks to retire before admitting a new one. The
native lifecycle manager handles each node. The velocity node observes
lifecycle transitions and seeds its initial state at discovery.

The remaining velocity node is needed for scan/odometry/TF freshness and
to revoke a native Web action when its browser lease disappears. The
Bridge retains the 230 ms command deadman, UART startup handshake, STOP
on shutdown, prior RPM and velocity limits, and stationary encoder
verification. Firmware watchdog, stall protection and PI remain in
ESP32, with an independent physical E-stop. Feasible RPP still projects
the actual Twist for collisions. Both active Obstacle Layers expect a
scan observation within 0.50 s. In Humble this is a period measured since a
cloud was last buffered after the TF filter. The local gate separately
checks the original sensor stamps and a live transform chain because a
recently buffered observation can carry old sensor data.

The command path assumes a trusted LAN and synchronized host clocks.
DDS graph discovery and the exact sample writer GID distinguish ordinary
wrong writers and concurrent publishers. This network does not use DDS
Security identities. The Web lease is local to the Laptop user and allows
only one selected interface to drive. The Pi can stay running when
switching the Laptop launch between RViz and Web.

The approach follows the direct velocity path in Articulated Robotics
and uses the running Humble interfaces. References are
[Articulated Robotics Navigation with Nav2](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/nav2/),
[Articubot launch](https://github.com/joshnewans/articubot_one/blob/main/launch/launch_robot.launch.py),
[Humble observation buffer](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/observation_buffer.cpp)
and [Humble controller](https://github.com/ros-navigation/navigation2/blob/humble/nav2_controller/src/controller_server.cpp).

## 2 December 2026 incident

- At 23:06:57.396 +07 the Guard marked odometry invalid at 21.3 ms.
  The old validator checked the frame pair, finite position, quaternion
  norm and whether the timestamp was already in the future at callback.
  The contemporaneous logs do not contain the message or rejection reason.
  Wheel odometry normally emitted `odom`/ `base_link` with a normalized
  quaternion. The first logged encoder sample gap/rebaseline came at
  23:07:11.119, after the lock. A future stamp at callback or malformed
  sample cannot be resolved from the archived logs. The new gate records
  these cases separately. During today's later soak, odometry had a median
  apparent age of −1.46 ms because the Pi timestamp leads the Laptop by
  a few milliseconds. That reproduces the old strict timestamp check's
  rejection condition independently. The new gate allows the existing
  ±20 ms inter-host clock budget and subtracts it from each freshness
  deadline.
- At 23:07:07.397 the Guard exhausted its recovery window and closed the
  command path. Pi bridge logs report cancellation/shutdown and verified
  final STOP, followed by the passive read-only bridge. At 23:08:37.243
  and 23:08:42.663 controller lookups requested odometry TF 1.605 s and
  7.065 s ahead of the last common transform. These errors occurred after
  teardown. RViz had already recorded smaller TF gaps before teardown.
  The later Progress Checker failures, by themselves, do not identify a
  wheel RPM fault.
- The previously recorded scan took 797.5 ms on the Pi before inter-host
  DDS. USB adapter `cp210x`, driver SDK 2.0.0, firmware 1.29 and
  Sensitivity mode at nominal 10 Hz were observed. The precise cause of
  the LiDAR acquisition outlier remains unresolved. Transform tolerances
  and motion limits use the operating baseline.

## Verification and rollout

Use the [quick start](../QUICK_START.md) for exact start commands. The
deployed Pi source, control directory and build are separate from the
previous overlay.

- Humble with mock UART and synthetic scans verified ten sequential Goals,
  preemption, an ordinary abort then a subsequent successful Goal,
  explicit cancel, three FollowWaypoints, NavigateThroughPoses, a curved
  route with asymmetric wheel speeds, and detouring around a new obstacle.
  One Goal ran 136.4 s. A new Goal succeeded after 305 s idle.
- A scan gap just over the freshness limit, a scan gap over 3 s, one
  malformed odometry quaternion, interrupted AMCL TF and a stopped
  velocity process each yielded measured STOP. The old action retired
  without replay. A new Goal reached the mock UART in the same bringup.
  A source pause exercised the transport deadman while the Pi bridge
  stayed up. A physical Wi-Fi outage remains untested.
- The Pi booted with the new address in software stationary-only mode.
  Motor-power isolation and loaded motion were not independently
  verified. LiDAR, odometry, AMCL and the TF chain were recorded for
  585 s while the motor bridge held STOP. The AMCL seed was
  (−0.825 m, −1.116 m, −0.059 rad), based on the earlier on-site pose.
  AMCL reported (−0.782 m, −1.081 m, −0.054 rad) at its first update.
  The scan interval was 123.2 ms at p50 and odometry was 60.0 ms at p50.
  Laptop scan DDS delivery was 0.47 ms at p50 and 245.29 ms at maximum.
  Odometry age reached 304.49 ms on the Laptop. The controlled 4 s LiDAR
  process pause produced a 10.14 s interval between scan stamps including
  driver recovery. Both costmaps reported stale observations and scans
  and AMCL TF resumed afterwards. The first soak received a second
  SIGINT during final UART verification. The updated shutdown handler
  completes the bounded STOP despite repeated signals. The subsequent
  two-host smoke verified the command link, all three TF links, motor
  unavailability in stationary mode, final STOP and both serial ports
  released.
- Caddy issued a leaf for `192.168.1.9`. HTTPS returned 200 with SAN IP
  verification and the original CA. The existing account store remains
  in use. The mock exercised route, initial pose, Stop, Cancel, backend
  death and browser disconnect. Manual Control remains simulation-only.
- The ESP32 bridge/firmware protocol suite passed 128 tests. The AMR
  launch suite passed 20 tests. The Dashboard backend passed 302 tests
  with one environment-dependent skip and the two browser monitoring
  tests passed. The Laptop build, Pi build and Dashboard frontend build
  succeeded. The ESP32 firmware did not change.
- Local non-motion logs are under `~/amr_debug/native-navigation/`.
  The initial Pi soak logs are in
  `~/.ros/amr-bringup/pi/20261202-162709-2313/`.

## Rollback from single-domain Navigation

Local bundles and the private configuration snapshot are under
`~/pbl4-backups/architecture-20261202-232131/`. Source baselines are
`f3477fc` for my_amr, `fb6887a` for ESP32_AMR and `9b730c3` for the
Dashboard. The Pi backup is `~/amr-backups/pre-native-navigation.tar.gz`.
Stop both launches and verify STOP. For an immediate architecture
fallback, source the original Pi overlay
`~/robot_ws/install-phase6f1/setup.bash` and run its robot bringup with
`pi:=192.168.1.11 laptop:=192.168.1.9`. Use `legacy_navigation:=true`
on the current Laptop Navigation launch to match that overlay. For a
source rollback, check out the baseline revisions in clean worktrees and
rebuild. The new HTTPS address can be kept with the previous Dashboard
revision. The private snapshot retains the original LAN settings and CA.

## Historical acceptance before single-domain Navigation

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

## Dashboard at the master baseline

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

## Final completion

`my_amr::FeasibleRpp` derives from the Humble RPP plugin. It uses the
original planner output, slowdown rules and collision checks. Commands
already feasible at the wheels retain their original values. For an
unsupported arc the plugin scales linear and angular velocity together
when both wheels can reach 5.55 RPM inside the active speed cap, angular
limit and Bridge wheel ceiling including trim reserve. The reproduced
3.72/9.46 RPM pair would require roughly 5.55/14.1 RPM, above the
14 RPM command ceiling after sync reserve. RPP checks a turn toward the
target for such an arc and recomputes on the next control iteration. The actual adjusted
Twist passes the stock collision projection over its full time horizon.
The firmware floor, PI, gain settings, Progress Checker, costmaps and
maximum velocities are retained. Earlier characterization below 5 RPM
was conducted with the wheels raised and does not justify loaded motion
below the existing floor.

The previous offset-obstacle mock was repeated with the same costmap
and disturbance. It passed with a lateral detour, Goal success and verified
STOP. Startup, long Goal and idle-duration results in the earlier section
describe the master baseline. The current regression checks changed
wheel and browser paths directly. ROS wheel staging and the motor Bridge
retain measured STOP and source watchdogs.

The 797.5 ms sample was measured on the Pi from the LiDAR driver during
its blocking scan read, before inter-host DDS. Its cause within USB,
sensor or driver scheduling is unresolved. The LiDAR driver, mode and
freshness deadlines were retained. The existing safety pause and fresh
Goal requirement remain active.

### Dashboard control and release

Run the standard launcher for monitoring. After physical acceptance,
start Laptop Navigation with `web_control:=true` to grant the local
Dashboard exclusive motion mode. Switch back by stopping both bringups
with verified STOP and starting with the default settings. The Dashboard
runs on the same Laptop and under the same Linux user as the Nav2 source.
RViz motion requests are canceled in Web mode. Dashboard-tagged requests
are canceled in standard RViz mode.

The Dashboard submits native NavigateToPose and NavigateThroughPoses.
The browser stores its own named points, ordering and Home. Operator
controls include map selection, AMCL Initial Pose, Goal, route, Go Home,
Cancel, STOP and the stationary Nav2 cap settings 0.045/0.050 m/s.
Observer sessions receive telemetry. Initial Pose and speed changes
require verified STOP and idle actions. The adjusted cap remains operable
above the Bridge's loaded-motion floor. The current Real interface keeps
manual hold-to-drive unavailable because this configuration has no
accepted collision-checked teleoperation path.

A single same-user file lock binds a tagged native Goal UUID to the Web
owner. The source checks lock ownership and a 250 ms monotonic expiry
before forwarding motion. The backend renews only while its ROS timer and
authenticated browser connection remain healthy. Dropping the lock
prevents further admission even when native cancel is delayed. SIGKILL
releases the lock in the kernel. An expired lock cannot renew, and the
guard cancels the exact invalid native task. Ordinary native RViz tasks
remain independent of passive Dashboard clients. The browser heartbeat
only monitors its connection, so it imposes no mission-duration limit.

In the full-stack mock, an unowned RViz request in Web mode canceled
without motion. The genuine Dashboard ROS executor submitted a three-point
route, changed the speed cap, rejected a request for 0.10 m/s and provided
an AMCL seed. Backend SIGKILL and lost browser ownership verified STOP,
and a subsequent new task used a new UUID. Real motion under Web ownership
remains pending. In the isolated Pi check, the Dashboard ROS client
published a real AMCL initial pose, received the resulting TF and
projected scan, and both native action interfaces were discovered.
The production robot stayed in stationary verification mode through
verified STOP and serial release.

### Final rollback

Pre-edit local bundles and the original YAML and backup are in
`~/amr-completion-preedit.oxJBZ6/`. The previous revisions are app
`3292905`, control `f9e3d33`, Dashboard `8c0deb2`. The Pi backup is
`~/amr-backups/completion-predeploy.tar.gz`. Stop both bringups and verify
STOP before restoring both Pi source directories. The Pi overlay build
uses `--cmake-args -DAMR_BUILD_NAV_CONTROLLER=OFF` since the controller
runs on the Laptop. Rebuild the Laptop overlay and Dashboard separately.
