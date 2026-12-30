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

"""Pure image conversion, QR decoding, and confirmation helpers."""

from collections import OrderedDict
from dataclasses import dataclass
import json
import time
from typing import Optional
import uuid

import cv2
import numpy as np


MAX_QR_PAYLOAD_CHARS = 2048
MAX_QR_PAYLOAD_BYTES = 4096
MAX_TRACKED_CODES = 64
DECODER_SMOKE_PAYLOAD = (
    '{"type":"AMR_CARGO","v":1,"cargo_id":"PKG001",'
    '"cargo_name":"ESP32-S3","quantity":10,"destination":"A"}'
)

_SUPPORTED_ENCODINGS = {
    "mono8",
    "8UC1",
    "bgr8",
    "rgb8",
    "bgra8",
    "rgba8",
}


class UnsupportedImageEncoding(ValueError):
    """Raised for unsupported or malformed ROS image data."""


@dataclass(frozen=True)
class QRDecodeResult:
    """One safe outcome from a QR detector call."""

    payload: Optional[str] = None
    valid_frame: bool = True
    ambiguous: bool = False
    rejected: bool = False
    error: Optional[str] = None


@dataclass
class _TrackedCode:
    """Duplicate-suppression state for a previously published payload."""

    armed: bool = False
    absence_since: Optional[float] = None


def image_to_grayscale(image, encoding):
    """Convert a passthrough cv_bridge image to an 8-bit gray image."""
    if encoding not in _SUPPORTED_ENCODINGS:
        raise UnsupportedImageEncoding(
            "Unsupported ROS image encoding: {}".format(encoding)
        )

    array = np.asarray(image)
    if (
        array.ndim < 2
        or array.size == 0
        or array.shape[0] == 0
        or array.shape[1] == 0
    ):
        raise UnsupportedImageEncoding("Image has no pixels")

    if encoding in ("mono8", "8UC1"):
        if array.ndim != 2 or array.dtype != np.uint8:
            raise UnsupportedImageEncoding(
                "Encoding {} requires an 8-bit single-channel image".format(
                    encoding
                )
            )
        return np.ascontiguousarray(array)

    expected_channels = 4 if encoding in ("bgra8", "rgba8") else 3
    if (
        array.ndim != 3
        or array.shape[2] != expected_channels
        or array.dtype != np.uint8
    ):
        raise UnsupportedImageEncoding(
            "Encoding {} requires an 8-bit {}-channel image".format(
                encoding, expected_channels
            )
        )

    conversions = {
        "bgr8": cv2.COLOR_BGR2GRAY,
        "rgb8": cv2.COLOR_RGB2GRAY,
        "bgra8": cv2.COLOR_BGRA2GRAY,
        "rgba8": cv2.COLOR_RGBA2GRAY,
    }
    return cv2.cvtColor(array, conversions[encoding])


def _decode_barcodes(grayscale):
    from pyzbar.pyzbar import ZBarSymbol
    from pyzbar.pyzbar import decode

    return decode(grayscale, symbols=[ZBarSymbol.QRCODE])


def _decode_payload(data):
    if not isinstance(data, bytes) or not data:
        return QRDecodeResult(valid_frame=False, rejected=True)
    if len(data) > MAX_QR_PAYLOAD_BYTES:
        return QRDecodeResult(valid_frame=False, rejected=True)
    try:
        payload = data.decode("utf-8")
    except UnicodeDecodeError:
        return QRDecodeResult(valid_frame=False, rejected=True)
    if len(payload) > MAX_QR_PAYLOAD_CHARS:
        return QRDecodeResult(valid_frame=False, rejected=True)
    return QRDecodeResult(payload=payload)


def _decode_symbols(symbols):
    if not symbols:
        return QRDecodeResult()
    if len(symbols) > 1:
        return QRDecodeResult(valid_frame=False, ambiguous=True)
    return _decode_payload(getattr(symbols[0], "data", None))


def decode_qr(grayscale):
    """Decode one bounded UTF-8 QR payload and reject ambiguous frames."""
    try:
        return _decode_symbols(_decode_barcodes(grayscale))
    except Exception as exc:  # Decoder errors must not crash the scanner.
        return QRDecodeResult(valid_frame=False, error=str(exc))


class QRConfirmationTracker:
    """Confirm fresh frames and suppress continuously visible codes."""

    def __init__(
        self,
        confirmation_frames=3,
        absence_seconds=1.0,
        frame_gap_seconds=1.0,
        max_tracked_codes=MAX_TRACKED_CODES,
    ):
        if confirmation_frames < 1:
            raise ValueError("confirmation_frames must be at least one")
        if absence_seconds < 0:
            raise ValueError("absence_seconds cannot be negative")
        if frame_gap_seconds <= 0:
            raise ValueError("frame_gap_seconds must be positive")
        if max_tracked_codes < 1:
            raise ValueError("max_tracked_codes must be positive")

        self.confirmation_frames = confirmation_frames
        self.absence_seconds = float(absence_seconds)
        self.frame_gap_seconds = float(frame_gap_seconds)
        self.max_tracked_codes = max_tracked_codes
        self.reset()

    def reset(self):
        """Clear confirmation and duplicate state for a scanner restart."""
        self._pending_payload = None
        self._pending_count = 0
        self._pending_emitted = False
        self._last_frame_id = None
        self._last_frame_at = None
        self._tracked = OrderedDict()

    def interrupt(self):
        """Break continuity without counting missing images as absence."""
        self._reset_pending()
        self._last_frame_id = None
        self._last_frame_at = None
        for tracked in self._tracked.values():
            tracked.absence_since = None

    def _reset_pending(self):
        self._pending_payload = None
        self._pending_count = 0
        self._pending_emitted = False

    def _mark_absent(self, tracked, now):
        if tracked.armed:
            return
        if tracked.absence_since is None:
            tracked.absence_since = now
        elif now - tracked.absence_since >= self.absence_seconds:
            tracked.armed = True

    def _store_new_code(self, payload):
        self._tracked[payload] = _TrackedCode()
        self._tracked.move_to_end(payload)
        while len(self._tracked) > self.max_tracked_codes:
            self._tracked.popitem(last=False)

    def observe(
        self,
        payload,
        now=None,
        frame_id=None,
        absence_evidence=True,
    ):
        """Record one processed frame and return a newly confirmed payload."""
        if now is None:
            now = time.monotonic()
        now = float(now)

        if frame_id is not None and frame_id == self._last_frame_id:
            return None

        if self._last_frame_at is not None:
            gap = now - self._last_frame_at
            if gap < 0 or gap > self.frame_gap_seconds:
                self.interrupt()

        self._last_frame_id = frame_id
        self._last_frame_at = now

        if not absence_evidence:
            self._reset_pending()
            for tracked in self._tracked.values():
                tracked.absence_since = None
            return None

        if payload == "":
            payload = None
        if payload is not None and (
            not isinstance(payload, str)
            or len(payload) > MAX_QR_PAYLOAD_CHARS
            or len(payload.encode("utf-8")) > MAX_QR_PAYLOAD_BYTES
        ):
            self._reset_pending()
            for tracked in self._tracked.values():
                tracked.absence_since = None
            return None

        for tracked_payload, tracked in list(self._tracked.items()):
            if tracked_payload == payload:
                tracked.absence_since = None
                self._tracked.move_to_end(tracked_payload)
            else:
                self._mark_absent(tracked, now)

        if payload is None:
            self._reset_pending()
            return None

        if payload != self._pending_payload:
            self._pending_payload = payload
            self._pending_count = 0
            self._pending_emitted = False
        if self._pending_count < self.confirmation_frames:
            self._pending_count += 1
        if (
            self._pending_count < self.confirmation_frames
            or self._pending_emitted
        ):
            return None

        self._pending_emitted = True
        tracked = self._tracked.get(payload)
        if tracked is None:
            self._store_new_code(payload)
            return payload
        if tracked.armed:
            tracked.armed = False
            tracked.absence_since = None
            self._tracked.move_to_end(payload)
            return payload
        return None


class QRDetectionCore:
    """Gate QR recognition on explicit scanner enablement."""

    def __init__(
        self,
        confirmation_frames=3,
        absence_seconds=1.0,
        frame_gap_seconds=1.0,
    ):
        self.enabled = False
        self.tracker = QRConfirmationTracker(
            confirmation_frames=confirmation_frames,
            absence_seconds=absence_seconds,
            frame_gap_seconds=frame_gap_seconds,
        )

    def set_enabled(self, enabled):
        """Enable or disable recognition, resetting state on transitions."""
        enabled = bool(enabled)
        if enabled != self.enabled:
            self.enabled = enabled
            self.tracker.reset()

    def interrupt(self):
        """Clear pending data after a camera gap or scanner interruption."""
        self.tracker.interrupt()

    def process_frame(
        self,
        result,
        now=None,
        frame_id=None,
    ):
        """Return a confirmed payload only while explicitly enabled."""
        if not self.enabled:
            return None
        evidence = (
            result.valid_frame
            and not result.ambiguous
            and not result.rejected
        )
        return self.tracker.observe(
            result.payload,
            now=now,
            frame_id=frame_id,
            absence_evidence=evidence,
        )


def detection_event_json(payload, seconds, nanoseconds, event_id=None):
    """Serialize a bounded JSON event without interpreting its payload."""
    if not isinstance(payload, str) or not payload:
        raise ValueError("payload must be a nonempty string")
    if (
        len(payload) > MAX_QR_PAYLOAD_CHARS
        or len(payload.encode("utf-8")) > MAX_QR_PAYLOAD_BYTES
    ):
        raise ValueError("payload exceeds the configured length limit")
    event = {
        "schema_version": 1,
        "event_id": event_id or str(uuid.uuid4()),
        "detected_at": {
            "sec": int(seconds),
            "nanosec": int(nanoseconds),
        },
        "payload": payload,
    }
    return json.dumps(event, ensure_ascii=False, separators=(",", ":"))
