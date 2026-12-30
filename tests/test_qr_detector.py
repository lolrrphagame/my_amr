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

"""Local regression coverage for the opt-in camera QR scanner."""

import ast
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

import amr_bringup.qr_detector_core as qr_detector_core
from amr_bringup.qr_detector_core import DECODER_SMOKE_PAYLOAD
from amr_bringup.qr_detector_core import QRDecodeResult
from amr_bringup.qr_detector_core import QRDetectionCore
from amr_bringup.qr_detector_core import decode_qr
from amr_bringup.qr_detector_core import detection_event_json
from amr_bringup.qr_detector_core import image_to_grayscale
from amr_bringup.qr_detector_core import UnsupportedImageEncoding


FIXTURES = Path(__file__).parent / "fixtures"
CARGO_PAYLOAD = DECODER_SMOKE_PAYLOAD
TEXT_PAYLOAD = "Ordinary AMR QR text: AMR-TEST-42"
URL_PAYLOAD = "https://example.com/qr-test?source=amr&mode=check"
NODE_SCRIPT = Path(__file__).parents[1] / "scripts" / "amr_qr_detector.py"
LAUNCH_FILE = Path(__file__).parents[1] / "launch" / "qr_detector.launch.py"


def _observe(core, result, frame_id, now):
    return core.process_frame(result, now=now, frame_id=frame_id)


def _enabled_core(**kwargs):
    core = QRDetectionCore(**kwargs)
    core.set_enabled(True)
    return core


def _decode_fixture(filename):
    image = cv2.imread(
        str(FIXTURES / filename),
        cv2.IMREAD_GRAYSCALE,
    )
    assert image is not None
    return decode_qr(image)


def test_zbar_decodes_realistic_cargo_json_fixture():
    """Require an actual decoder result from the cargo QR image."""
    result = _decode_fixture("qr_phase8a_payload.png")
    assert result.payload == CARGO_PAYLOAD, result
    assert json.loads(result.payload) == {
        "type": "AMR_CARGO",
        "v": 1,
        "cargo_id": "PKG001",
        "cargo_name": "ESP32-S3",
        "quantity": 10,
        "destination": "A",
    }
    assert "product_id" not in json.loads(result.payload)


def test_zbar_returns_ordinary_text_as_data():
    result = _decode_fixture("qr_phase8a_text.png")
    assert result.payload == TEXT_PAYLOAD


def test_zbar_returns_external_url_as_data_without_opening_it():
    result = _decode_fixture("qr_phase8a_url.png")
    assert result.payload == URL_PAYLOAD


def test_confirmation_requires_three_distinct_frames():
    core = _enabled_core()
    result = QRDecodeResult(payload="A")
    assert _observe(core, result, 1, 0.0) is None
    assert _observe(core, result, 2, 0.2) is None
    assert _observe(core, result, 2, 0.3) is None
    assert _observe(core, result, 3, 0.4) == "A"


def test_confirmation_rejects_before_third_frame():
    core = _enabled_core()
    result = QRDecodeResult(payload="A")
    assert _observe(core, result, 1, 0.0) is None
    assert _observe(core, result, 2, 0.2) is None


def test_empty_and_invalid_frames_reset_confirmation():
    core = _enabled_core()
    valid = QRDecodeResult(payload="A")
    invalid = QRDecodeResult(valid_frame=False, rejected=True)
    assert _observe(core, valid, 1, 0.0) is None
    assert _observe(core, valid, 2, 0.2) is None
    assert _observe(core, QRDecodeResult(), 3, 0.4) is None
    assert _observe(core, valid, 4, 0.6) is None
    assert _observe(core, invalid, 5, 0.8) is None
    assert _observe(core, valid, 6, 1.0) is None
    assert _observe(core, valid, 7, 1.2) is None
    assert _observe(core, valid, 8, 1.4) == "A"


def test_different_payloads_break_consecutive_confirmation():
    core = _enabled_core()
    assert _observe(core, QRDecodeResult(payload="A"), 1, 0.0) is None
    assert _observe(core, QRDecodeResult(payload="B"), 2, 0.2) is None
    assert _observe(core, QRDecodeResult(payload="A"), 3, 0.4) is None
    assert _observe(core, QRDecodeResult(payload="A"), 4, 0.6) is None
    assert _observe(core, QRDecodeResult(payload="A"), 5, 0.8) == "A"


def test_multiple_qr_fixture_is_rejected_as_ambiguous():
    result = _decode_fixture("qr_phase8a_multiple.png")
    assert result.ambiguous
    assert result.payload is None


def test_multiple_decoder_results_are_not_arbitrarily_selected(monkeypatch):
    symbols = [
        SimpleNamespace(data=b"A"),
        SimpleNamespace(data=b"B"),
    ]
    monkeypatch.setattr(
        qr_detector_core,
        "_decode_barcodes",
        lambda image: symbols,
    )
    result = decode_qr(np.zeros((20, 20), dtype=np.uint8))
    assert result.ambiguous
    assert result.payload is None


def test_blank_frame_is_a_valid_absence_observation():
    result = decode_qr(np.zeros((20, 20), dtype=np.uint8))
    assert result.payload is None
    assert result.valid_frame
    assert not result.ambiguous


def test_duplicate_is_suppressed_until_fresh_absence_period():
    core = _enabled_core(absence_seconds=1.0)
    code = QRDecodeResult(payload="A")
    for frame_id, now in enumerate((0.0, 0.2, 0.4), start=1):
        event = _observe(core, code, frame_id, now)
    assert event == "A"

    for frame_id, now in enumerate((0.6, 0.8, 1.0, 1.2, 1.4), start=4):
        assert _observe(core, code, frame_id, now) is None

    empty = QRDecodeResult()
    for frame_id, now in enumerate((1.6, 1.8, 2.0, 2.2, 2.4, 2.6), start=9):
        assert _observe(core, empty, frame_id, now) is None

    events = []
    for frame_id, now in enumerate((2.8, 3.0, 3.2), start=15):
        events.append(_observe(core, code, frame_id, now))
    assert events == [None, None, "A"]


def test_camera_gap_does_not_count_as_qr_absence():
    core = _enabled_core(absence_seconds=1.0)
    code = QRDecodeResult(payload="A")
    for frame_id, now in enumerate((0.0, 0.2, 0.4), start=1):
        event = _observe(core, code, frame_id, now)
    assert event == "A"
    assert _observe(core, QRDecodeResult(), 4, 0.6) is None

    for frame_id, now in enumerate((5.0, 5.2, 5.4), start=5):
        assert _observe(core, code, frame_id, now) is None


def test_repeated_frame_id_cannot_confirm_a_code():
    core = _enabled_core()
    code = QRDecodeResult(payload="A")
    assert _observe(core, code, 1, 0.0) is None
    assert _observe(core, code, 1, 0.2) is None
    assert _observe(core, code, 2, 0.4) is None
    assert _observe(core, code, 3, 0.6) == "A"


def test_disable_and_reenable_clears_confirmation_and_duplicates():
    core = _enabled_core()
    code = QRDecodeResult(payload="A")
    for frame_id, now in enumerate((0.0, 0.2, 0.4), start=1):
        event = _observe(core, code, frame_id, now)
    assert event == "A"

    core.set_enabled(False)
    assert _observe(core, code, 4, 0.6) is None
    core.set_enabled(True)
    for frame_id, now in enumerate((0.8, 1.0, 1.2), start=5):
        event = _observe(core, code, frame_id, now)
    assert event == "A"


def test_disabled_core_never_publishes_a_detection():
    core = QRDetectionCore()
    code = QRDecodeResult(payload="A")
    assert _observe(core, code, 1, 0.0) is None
    assert _observe(core, code, 2, 0.2) is None
    assert _observe(core, code, 3, 0.4) is None


@pytest.mark.parametrize(
    ("encoding", "image"),
    [
        ("mono8", np.zeros((10, 10), dtype=np.uint8)),
        ("8UC1", np.zeros((10, 10), dtype=np.uint8)),
        ("bgr8", np.zeros((10, 10, 3), dtype=np.uint8)),
        ("rgb8", np.zeros((10, 10, 3), dtype=np.uint8)),
        ("bgra8", np.zeros((10, 10, 4), dtype=np.uint8)),
        ("rgba8", np.zeros((10, 10, 4), dtype=np.uint8)),
    ],
)
def test_supported_image_encodings_convert_to_grayscale(encoding, image):
    grayscale = image_to_grayscale(image, encoding)
    assert grayscale.shape == (10, 10)
    assert grayscale.dtype == np.uint8


@pytest.mark.parametrize(
    ("image", "encoding"),
    [
        (np.empty((0, 0), dtype=np.uint8), "mono8"),
        (np.zeros((10, 10, 4), dtype=np.uint8), "XRGB8888"),
        (np.zeros((10, 10, 4), dtype=np.uint8), "8UC4"),
        (np.zeros((10, 10, 3), dtype=np.uint16), "bgr8"),
        (np.zeros((10, 10, 3), dtype=np.uint8), "mono8"),
        (None, "mono8"),
    ],
)
def test_invalid_images_and_unsupported_encodings_are_rejected(
    image, encoding
):
    with pytest.raises(UnsupportedImageEncoding):
        image_to_grayscale(image, encoding)


def test_oversized_payload_is_rejected(monkeypatch):
    monkeypatch.setattr(
        qr_detector_core,
        "_decode_barcodes",
        lambda image: [SimpleNamespace(data=b"A" * 4097)],
    )
    result = decode_qr(np.zeros((20, 20), dtype=np.uint8))
    assert result.payload is None
    assert result.rejected
    assert not result.valid_frame

    core = _enabled_core()
    assert _observe(core, result, 1, 0.0) is None
    with pytest.raises(ValueError, match="length limit"):
        detection_event_json("A" * 2049, 1, 2)


def test_invalid_utf8_payload_is_rejected(monkeypatch):
    monkeypatch.setattr(
        qr_detector_core,
        "_decode_barcodes",
        lambda image: [SimpleNamespace(data=b"\xff")],
    )
    result = decode_qr(np.zeros((20, 20), dtype=np.uint8))
    assert result.payload is None
    assert result.rejected
    assert not result.error


def test_decoder_exception_is_reported_without_raising(monkeypatch):
    def raise_decoder_error(image):
        raise RuntimeError("synthetic decoder failure")

    monkeypatch.setattr(
        qr_detector_core,
        "_decode_barcodes",
        raise_decoder_error,
    )
    result = decode_qr(np.zeros((20, 20), dtype=np.uint8))
    assert result.error == "synthetic decoder failure"
    assert result.payload is None


def test_detection_message_has_compact_versioned_structure():
    message = detection_event_json(
        CARGO_PAYLOAD,
        123,
        456,
        event_id="phase8a-test-event",
    )
    event = json.loads(message)
    assert set(event) == {
        "schema_version",
        "event_id",
        "detected_at",
        "payload",
    }
    assert event == {
        "schema_version": 1,
        "event_id": "phase8a-test-event",
        "detected_at": {"sec": 123, "nanosec": 456},
        "payload": CARGO_PAYLOAD,
    }
    assert " " not in message


def test_node_has_no_motion_publishers_or_navigation_actions():
    node_source = NODE_SCRIPT.read_text()
    core_source = (
        Path(__file__).parents[1] / "amr_bringup" / "qr_detector_core.py"
    ).read_text()
    tree = ast.parse(node_source)
    imported_modules = set()
    publisher_calls = []
    action_client_calls = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported_modules.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            imported_modules.add(node.module or "")
        elif isinstance(node, ast.Call) and isinstance(
            node.func, ast.Attribute
        ):
            if node.func.attr == "create_publisher":
                publisher_calls.append(node)
            if node.func.attr in ("create_client", "ActionClient"):
                action_client_calls.append(node)

    assert publisher_calls
    assert len(publisher_calls) == 2
    assert not action_client_calls
    assert not any(
        module.startswith(("geometry_msgs", "nav2_msgs", "action_msgs"))
        for module in imported_modules
    )
    assert "cmd_vel" not in node_source
    assert "NavigateToPose" not in node_source
    assert "eval(" not in core_source
    assert "exec(" not in core_source
    assert "webbrowser" not in core_source
    assert "requests." not in core_source
    launch_source = LAUNCH_FILE.read_text()
    assert "motor_bridge" not in launch_source
    assert "nav2" not in launch_source.lower()
