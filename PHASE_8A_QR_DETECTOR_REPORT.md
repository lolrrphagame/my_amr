# Phase 8A — QR Decoder Compatibility Report

Date: 9 December 2026

## Baseline and scope

The Phase 8A baseline was my_amr main at
3bc0976fbaa597fd1bc132fd95e591430dc226e6. The previously recorded
ESP32_AMR and PBL4_Dashboard baselines were
2257e81de6a39a314ad37d2259f1bfe209d2483a and
99dbb17341d9888b465f4de933bd7fdb38047baf. This compatibility pass changed
only my_amr. Existing untracked backup, cache, and acceptance evidence was
preserved. No Pi access, deployment, motor, navigation, firmware, or network
configuration changes were made.

## Root cause and decoder choice

The reproduced OpenCV failure is in the decoder backend, not image loading or
grayscale conversion. The host imports
/usr/lib/python3/dist-packages/cv2.cpython-310-x86_64-linux-gnu.so,
OpenCV 4.5.4. The known 348×348 uint8 grayscale fixture loads correctly and
OpenCV detects its QR geometry, but QRCodeDetector.detectAndDecode returns an
empty string and reports: “Library QUIRC is not linked. No decoding is
performed.”

The existing cv2.wechat_qrcode_WeChatQRCode implementation was also tested.
It decodes a single code, but on the two-code fixture it returned only
CODE-A and one quadrilateral spanning the whole image. That result cannot
reliably reject ambiguity, so it is not used.

The detector now uses the Ubuntu Pyzbar binding to the existing ZBar library.
It passes only ZBarSymbol.QRCODE, rejects more than one result, accepts only
strict UTF-8 bytes, and applies the existing payload limits. OpenCV remains
responsible for cv_bridge image conversion and grayscale preprocessing.
There is one decoder path; no OpenCV QR fallback remains.

The installed OpenCV build and library were not replaced. On this Laptop,
libzbar0 0.23.92-4build2 was already installed. python3-pyzbar 0.1.8-3.1 is
available in Ubuntu 22.04 Jammy as an architecture-independent package;
Jammy provides libzbar0 builds for amd64 and arm64. See the
[Jammy Python package index](https://packages.ubuntu.com/en/jammy/python/)
and [Jammy libzbar0 package details](https://packages.ubuntu.com/jammy/libs/libzbar0).

The Laptop's apt simulation for
apt-get install --no-install-recommends python3-pyzbar showed one new
package, zero upgrades, and zero removals. No system package was installed
and no sudo command was run. To run the real decoder tests locally, the
official Ubuntu .deb was extracted into a temporary directory and used with
the already-installed libzbar. This did not modify system package state.

## Preserved Phase 8A behavior

The scanner remains disabled by default. It subscribes only after the
/amr/qr/set_enabled service passes its fixture smoke check. Image QoS,
latest-frame handling, the 5 FPS limit, three-frame confirmation,
duplicate suppression, camera-gap handling, status, and detection message
contracts are unchanged. Decoding remains local to the Pi. The node still
has no motion publishers or Nav2 action clients.

Payloads are returned as opaque strings. The realistic cargo fixture is
exactly:

~~~json
{"type":"AMR_CARGO","v":1,"cargo_id":"PKG001","cargo_name":"ESP32-S3","quantity":10,"destination":"A"}
~~~

It has no product_id field. The detector does not validate cargo data or
perform inventory, warehouse, routing, or mission work. Ordinary text and an
external URL fixture are also decoded and returned as data; neither is
opened or executed.

## Compatibility-pass file changes

- Modified amr_bringup/qr_detector_core.py to use QR-only Pyzbar/ZBar and
  reject invalid UTF-8 and multiple results.
- Modified scripts/amr_qr_detector.py to use the new decoder and check the
  cargo fixture before enabling.
- Modified package.xml to add the python3-pyzbar runtime dependency.
- Modified tests/test_qr_detector.py to check actual cargo, text, URL, and
  multiple-code fixtures, plus invalid UTF-8 and decoder errors.
- Replaced tests/fixtures/qr_phase8a_payload.png with the cargo JSON QR.
- Added tests/fixtures/qr_phase8a_text.png and
  tests/fixtures/qr_phase8a_url.png.
- Added tools/qr_decoder_smoke.py, which runs without ROS.
- Updated this report.

CMakeLists.txt was not changed in this compatibility pass; the existing
Phase 8A install rule already installs qr_phase8a_payload.png for the node's
startup smoke check.

## Validation results

- Before the fix, the required OpenCV decode test failed; the previous full
  Phase 8A suite was 55 passed and 1 failed.
- After the fix, the full source-tree pytest suite was 58 passed. It ran
  using the official Ubuntu Pyzbar package extracted under /tmp, plus the
  host's installed libzbar. The system package itself remains uninstalled.
- The standalone smoke script passed and compared the exact cargo JSON.
- Actual ZBar fixtures passed for cargo JSON, ordinary text, and an external
  URL. The actual two-code image was rejected as ambiguous. Invalid UTF-8,
  oversized payload, empty image, and decoder-exception regressions passed.
- Isolated colcon build --packages-select my_amr --symlink-install passed.
  The executable and standalone launch argument checks passed.
- A local launch under ROS_DOMAIN_ID=227 and ROS_LOCALHOST_ONLY=1 started
  disabled. With the temporary Pyzbar path, enabling passed the decoder
  smoke check and status changed to waiting_for_camera; disabling returned
  status to disabled. No camera, motor, or navigation process was started.
- Flake8 on the five changed/new Python files passed.
- Package-wide lint results retain the Phase 7F baseline failures. The
  Phase 7F baseline was 210 tests, 161 failures, and 3 skipped; before this
  compatibility pass it was 218, 161, and 3; now it is 220, 161, and 3.
  Failure counts remain copyright 12, cpplint 9, flake8 127, pep257 5,
  uncrustify 3, and 5 CTest failures. The added files introduce no new
  package-wide lint failures.

## Dependency installation

No dependency was installed by this change. The package dependency is
python3-pyzbar; apt pulls in libzbar0 if the system does not already have it.
The package is in Jammy Universe. Inspect the proposed transaction before
installing on either host.

Laptop, Ubuntu 22.04 amd64:

~~~bash
sudo apt-get -s install --no-install-recommends python3-pyzbar
sudo apt-get install --no-install-recommends python3-pyzbar
~~~

Raspberry Pi, Ubuntu 22.04 arm64:

~~~bash
sudo apt-get -s install --no-install-recommends python3-pyzbar
sudo apt-get install --no-install-recommends python3-pyzbar
~~~

Review the simulation first. The Laptop simulation required only the Python
binding because libzbar was already present. The Pi's installed package state
was not inspected; its simulation will show whether libzbar or any of its
runtime dependencies must also be added. Do not proceed if apt proposes
unrelated upgrades or removals.

## Standalone Pi decoder smoke test

Run this before building or installing the ROS QR node. Transfer only the
smoke script and one fixture from the Laptop:

~~~bash
amr_pi=ubuntu@192.168.50.11
cd "$HOME/dev_ws/src/my_amr"
ssh "$amr_pi" 'mkdir -p "$HOME/robot_ws/qr-decoder-smoke"'
rsync -aR \
  ./tools/qr_decoder_smoke.py \
  ./tests/fixtures/qr_phase8a_payload.png \
  "$amr_pi:robot_ws/qr-decoder-smoke/"
~~~

After installing the Python binding on the Pi:

~~~bash
cd ~/robot_ws/qr-decoder-smoke
python3 tools/qr_decoder_smoke.py
~~~

It loads the PNG with the installed OpenCV, asks Pyzbar/ZBar to decode only
QR symbols, and compares the decoded UTF-8 text byte-for-byte with the
expected cargo JSON. It requires no ROS setup or camera.

The same smoke command can be run on the Laptop after installing
python3-pyzbar:

~~~bash
cd "$HOME/dev_ws/src/my_amr"
python3 tools/qr_decoder_smoke.py
~~~

## Isolated Pi node deployment

No Pi connection or deployment was made. After the standalone smoke passes,
stage the complete source into a new directory. Do not replace the active
source or the install-navigation overlay:

~~~bash
amr_pi=ubuntu@192.168.50.11
ssh "$amr_pi" 'mkdir -p "$HOME/robot_ws/src_qr_phase8a/my_amr"'
rsync -a \
  --exclude=.git \
  --exclude=__pycache__ \
  --exclude=.pytest_cache \
  --exclude='*.pyc' \
  --exclude='*.bak' \
  "$HOME/dev_ws/src/my_amr/" \
  "$amr_pi:robot_ws/src_qr_phase8a/my_amr/"
~~~

Build into a separate install overlay on the Pi:

~~~bash
source /opt/ros/humble/setup.bash
source ~/camera_ws/install/setup.bash
source ~/robot_ws/install-navigation/setup.bash
cd ~/robot_ws
colcon --log-base log-qr-phase8a build \
  --base-paths src_qr_phase8a \
  --build-base build-qr-phase8a \
  --install-base install-qr-phase8a \
  --symlink-install \
  --packages-select my_amr \
  --cmake-args -DAMR_BUILD_NAV_CONTROLLER=OFF -DBUILD_TESTING=OFF
source ~/robot_ws/install-qr-phase8a/setup.bash
ros2 pkg prefix my_amr
ros2 pkg executables my_amr
ros2 launch my_amr qr_detector.launch.py --show-args
~~~

## Safe stationary camera test

The robot has no independent hardware emergency stop. Keep it attended and
stationary. Do not start Motor Bridge, Nav2, Dashboard ROS control, or any
velocity publisher.

Terminal 1 starts only the existing camera:

~~~bash
source /opt/ros/humble/setup.bash
source ~/camera_ws/install/setup.bash
source ~/robot_ws/install-navigation/setup.bash
source ~/robot_ws/install-qr-phase8a/setup.bash
ros2 run camera_ros camera_node --ros-args \
  -p frame_id:=camera_link_optical \
  -p width:=640 \
  -p height:=480
~~~

Terminal 2 starts the detector disabled:

~~~bash
source /opt/ros/humble/setup.bash
source ~/camera_ws/install/setup.bash
source ~/robot_ws/install-navigation/setup.bash
source ~/robot_ws/install-qr-phase8a/setup.bash
ros2 launch my_amr qr_detector.launch.py
~~~

Terminal 3 watches the retained current status:

~~~bash
source /opt/ros/humble/setup.bash
source ~/camera_ws/install/setup.bash
source ~/robot_ws/install-navigation/setup.bash
source ~/robot_ws/install-qr-phase8a/setup.bash
ros2 topic echo /amr/qr/status
~~~

In another Pi terminal, explicitly enable and then watch detections:

~~~bash
source /opt/ros/humble/setup.bash
source ~/camera_ws/install/setup.bash
source ~/robot_ws/install-navigation/setup.bash
source ~/robot_ws/install-qr-phase8a/setup.bash
ros2 service call /amr/qr/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /amr/qr/detection
~~~

Stop scanning explicitly, then Ctrl+C the detector and camera terminals:

~~~bash
ros2 service call /amr/qr/set_enabled std_srvs/srv/SetBool '{data: false}'
~~~

The detector publishes only the JSON event, never images.

ROS image topics are not restricted to the Pi just because the intended
subscriber is local. Check
ros2 topic info /camera/image_raw --verbose and
ros2 topic info /camera/image_raw/compressed --verbose for unintended
subscribers, especially on the Laptop. Compare ip -s link show wlan0 before
and during camera operation; investigate sustained image-sized traffic.
No remote image subscriber or image stream was started during local tests.

During future Pi acceptance, sample detector CPU and resident memory:

~~~bash
pid="$(pgrep -n -f '[a]mr_qr_detector.py')"
top -b -d 1 -n 60 -p "$pid"
~~~

Keep the CPU and RES columns with the acceptance record. Physical camera
decoding and Pi resource use remain unverified.

## Rollback

Stop the standalone nodes. The active install-navigation overlay and its
rollback symlink remain untouched. Use a fresh shell to return to it:

~~~bash
source /opt/ros/humble/setup.bash
source ~/robot_ws/install-navigation/setup.bash
~~~

Remove only the isolated Phase 8A files after confirming they are no longer
in use:

~~~bash
rm -rf \
  ~/robot_ws/qr-decoder-smoke \
  ~/robot_ws/src_qr_phase8a \
  ~/robot_ws/build-qr-phase8a \
  ~/robot_ws/install-qr-phase8a \
  ~/robot_ws/log-qr-phase8a
~~~
