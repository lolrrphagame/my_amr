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

"""Decode the bundled cargo QR fixture without importing ROS."""

from pathlib import Path
import sys

import cv2


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
EXPECTED_PAYLOAD = (
    '{"type":"AMR_CARGO","v":1,"cargo_id":"PKG001",'
    '"cargo_name":"ESP32-S3","quantity":10,"destination":"A"}'
)


def main():
    """Compare the cargo fixture using the installed QR decoder."""
    try:
        from pyzbar.pyzbar import ZBarSymbol
        from pyzbar.pyzbar import decode
    except Exception as exc:
        print("QR smoke test failed: {}".format(exc))
        return 2

    fixture = (
        REPOSITORY_ROOT
        / "tests"
        / "fixtures"
        / "qr_phase8a_payload.png"
    )
    image = cv2.imread(str(fixture), cv2.IMREAD_GRAYSCALE)
    if image is None:
        print("QR smoke test failed: fixture could not be read")
        return 1

    symbols = decode(image, symbols=[ZBarSymbol.QRCODE])
    if len(symbols) != 1:
        print("QR smoke test failed: expected exactly one QR code")
        return 1
    try:
        payload = symbols[0].data.decode("utf-8")
    except UnicodeDecodeError:
        print("QR smoke test failed: payload is not UTF-8")
        return 1
    if payload != EXPECTED_PAYLOAD:
        print("QR smoke test failed: {!r}".format(payload))
        return 1

    print("QR smoke test passed: {}".format(payload))
    return 0


if __name__ == "__main__":
    sys.exit(main())
