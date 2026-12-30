#!/usr/bin/env python3
# Copyright 2026 TanLoc
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Opt-in local ROS image subscriber for bounded QR detection."""

from collections import deque
import math
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
from cv_bridge import CvBridgeError
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool

from amr_bringup.qr_detector_core import QRDecodeResult
from amr_bringup.qr_detector_core import QRDetectionCore
from amr_bringup.qr_detector_core import DECODER_SMOKE_PAYLOAD
from amr_bringup.qr_detector_core import decode_qr
from amr_bringup.qr_detector_core import detection_event_json
from amr_bringup.qr_detector_core import image_to_grayscale


STATUS_DISABLED = "disabled"
STATUS_WAITING = "waiting_for_camera"
STATUS_SCANNING = "scanning"
STATUS_CONFIRMED = "confirmed_detection"
STATUS_ERROR = "camera_or_decoding_error"
CAMERA_TIMEOUT_SECONDS = 2.0
STATUS_TIMER_SECONDS = 0.5
CONFIRMED_STATUS_SECONDS = 1.0


def _image_stamp_key(message):
    stamp = getattr(getattr(message, "header", None), "stamp", None)
    if stamp is None:
        return None
    seconds = int(getattr(stamp, "sec", 0))
    nanoseconds = int(getattr(stamp, "nanosec", 0))
    if seconds == 0 and nanoseconds == 0:
        return None
    return seconds, nanoseconds


class AMRQRDetector(Node):
    """Subscribe to one local camera topic and publish confirmed QR events."""

    def __init__(self):
        super().__init__("amr_qr_detector")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("detection_topic", "/amr/qr/detection")
        self.declare_parameter("status_topic", "/amr/qr/status")
        self.declare_parameter("enable_service", "/amr/qr/set_enabled")
        self.declare_parameter("enabled", False)
        self.declare_parameter("max_processing_fps", 5.0)
        self.declare_parameter("confirmation_frames", 3)
        self.declare_parameter("absence_seconds", 1.0)

        self._image_topic = str(self.get_parameter("image_topic").value)
        self._detection_topic = str(
            self.get_parameter("detection_topic").value
        )
        self._status_topic = str(self.get_parameter("status_topic").value)
        self._enable_service_name = str(
            self.get_parameter("enable_service").value
        )
        self._max_processing_fps = float(
            self.get_parameter("max_processing_fps").value
        )
        confirmation_frames = int(
            self.get_parameter("confirmation_frames").value
        )
        absence_seconds = float(
            self.get_parameter("absence_seconds").value
        )
        if not math.isfinite(self._max_processing_fps):
            raise ValueError("max_processing_fps must be finite")
        if self._max_processing_fps <= 0:
            raise ValueError("max_processing_fps must be positive")
        if not math.isfinite(absence_seconds) or absence_seconds < 0:
            raise ValueError("absence_seconds must be finite and nonnegative")
        if confirmation_frames < 1:
            raise ValueError("confirmation_frames must be at least one")

        self._core = QRDetectionCore(
            confirmation_frames=confirmation_frames,
            absence_seconds=absence_seconds,
        )
        self._bridge = CvBridge()
        self._subscription = None
        self._status = None
        self._last_rx_monotonic = None
        self._last_processed_monotonic = None
        self._recent_processed_stamps = deque(maxlen=64)
        self._frame_sequence = 0
        self._confirmed_status_until = None

        event_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._event_publisher = self.create_publisher(
            String, self._detection_topic, event_qos
        )
        self._status_publisher = self.create_publisher(
            String, self._status_topic, status_qos
        )
        self._enable_service = self.create_service(
            SetBool,
            self._enable_service_name,
            self._handle_enable,
        )
        self._status_timer = self.create_timer(
            STATUS_TIMER_SECONDS,
            self._handle_status_timer,
        )

        self._set_status(STATUS_DISABLED)
        if bool(self.get_parameter("enabled").value):
            self._enable_scanner()

    def _set_status(self, status, detail=None):
        if status == self._status:
            return
        self._status = status
        message = String()
        message.data = status
        self._status_publisher.publish(message)
        if status == STATUS_ERROR:
            reason = detail or "Image conversion or QR decoding failed"
            self.get_logger().warning(reason)

    def _handle_enable(self, request, response):
        if request.data:
            if not self._core.enabled:
                enabled = self._enable_scanner()
            else:
                enabled = True
            response.success = enabled
            response.message = (
                "QR scanner enabled"
                if enabled
                else "QR decoder self-test failed; scanner remains disabled"
            )
        else:
            if self._core.enabled or self._status != STATUS_DISABLED:
                self._disable_scanner()
            response.success = True
            response.message = "QR scanner disabled"
        return response

    def _enable_scanner(self):
        ready, detail = self._decoder_ready()
        if not ready:
            self._set_status(STATUS_ERROR, detail)
            return False
        self._core.set_enabled(True)
        self._last_rx_monotonic = None
        self._last_processed_monotonic = None
        self._recent_processed_stamps.clear()
        self._frame_sequence = 0
        self._confirmed_status_until = None
        self._set_status(STATUS_WAITING)
        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._subscription = self.create_subscription(
            Image,
            self._image_topic,
            self._handle_image,
            image_qos,
        )
        return True

    def _decoder_ready(self):
        fixture = (
            Path(get_package_share_directory("my_amr"))
            / "qr_fixtures"
            / "qr_phase8a_payload.png"
        )
        image = cv2.imread(str(fixture), cv2.IMREAD_GRAYSCALE)
        if image is None:
            return False, "QR decoder self-test fixture is unavailable"
        result = decode_qr(image)
        if result.payload != DECODER_SMOKE_PAYLOAD:
            reason = result.error or "payload did not match the fixture"
            return False, (
                "QR decoder self-test failed: {}".format(reason)
            )
        return True, None

    def _disable_scanner(self):
        if self._subscription is not None:
            self.destroy_subscription(self._subscription)
            self._subscription = None
        self._core.set_enabled(False)
        self._last_rx_monotonic = None
        self._last_processed_monotonic = None
        self._recent_processed_stamps.clear()
        self._frame_sequence = 0
        self._confirmed_status_until = None
        self._set_status(STATUS_DISABLED)

    def _handle_image(self, message):
        if not self._core.enabled:
            return

        now = time.monotonic()
        stamp_key = _image_stamp_key(message)
        if (
            stamp_key is not None
            and stamp_key in self._recent_processed_stamps
        ):
            return
        self._last_rx_monotonic = now

        frame_period = 1.0 / self._max_processing_fps
        if (
            self._last_processed_monotonic is not None
            and now - self._last_processed_monotonic < frame_period
        ):
            return

        self._last_processed_monotonic = now
        if stamp_key is not None:
            self._recent_processed_stamps.append(stamp_key)
        self._frame_sequence += 1
        try:
            image = self._bridge.imgmsg_to_cv2(
                message,
                desired_encoding="passthrough",
            )
            grayscale = image_to_grayscale(image, message.encoding)
            result = decode_qr(grayscale)
        except (CvBridgeError, ValueError, cv2.error) as exc:
            result = QRDecodeResult(valid_frame=False, error=str(exc))
        except Exception as exc:
            result = QRDecodeResult(valid_frame=False, error=str(exc))

        if result.error:
            self._core.process_frame(
                result,
                now=now,
                frame_id=self._frame_sequence,
            )
            self._set_status(STATUS_ERROR, result.error)
            return

        payload = self._core.process_frame(
            result,
            now=now,
            frame_id=self._frame_sequence,
        )
        if payload is not None:
            stamp = self.get_clock().now().to_msg()
            event = String()
            event.data = detection_event_json(
                payload,
                stamp.sec,
                stamp.nanosec,
            )
            self._event_publisher.publish(event)
            self._confirmed_status_until = now + CONFIRMED_STATUS_SECONDS
            self._set_status(STATUS_CONFIRMED)
            return

        if self._status in (STATUS_WAITING, STATUS_ERROR):
            self._set_status(STATUS_SCANNING)

    def _handle_status_timer(self):
        # Repeat the retained state so remote consumers can detect a stalled node.
        self._status_publisher.publish(String(data=self._status))
        if not self._core.enabled:
            return

        now = time.monotonic()
        if (
            self._last_rx_monotonic is None
            or now - self._last_rx_monotonic >= CAMERA_TIMEOUT_SECONDS
        ):
            if self._status != STATUS_WAITING:
                self._core.interrupt()
                self._last_processed_monotonic = None
                self._recent_processed_stamps.clear()
                self._set_status(STATUS_WAITING)
            return

        if (
            self._status == STATUS_CONFIRMED
            and self._confirmed_status_until is not None
            and now >= self._confirmed_status_until
        ):
            self._confirmed_status_until = None
            self._set_status(STATUS_SCANNING)


def main(args=None):
    """Run the disabled-by-default QR detector node."""
    import rclpy

    rclpy.init(args=args)
    node = AMRQRDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._core.enabled:
            node._disable_scanner()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
