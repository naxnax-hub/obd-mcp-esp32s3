#!/usr/bin/env python3
"""
Wireless HTTP OTA firmware uploader for OBD-MCP (ESP32-S3).

Usage:
    python3 tools/ota_flash.py
    python3 tools/ota_flash.py --host http://192.168.32.139 --password obdmcp2026
    python3 tools/ota_flash.py --file .pio/build/seeed_xiao_esp32s3/firmware.bin
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import urllib.error
import urllib.request
import uuid

DEFAULT_BIN = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    ".pio",
    "build",
    "seeed_xiao_esp32s3",
    "firmware.bin",
)


def build_multipart(field_name: str, filename: str, data: bytes) -> tuple[bytes, str]:
    boundary = f"----ObdMcpOta{uuid.uuid4().hex}"
    parts = [
        f"--{boundary}\r\n".encode("utf-8"),
        (
            f'Content-Disposition: form-data; name="{field_name}"; '
            f'filename="{filename}"\r\n'
        ).encode("utf-8"),
        b"Content-Type: application/octet-stream\r\n\r\n",
        data,
        f"\r\n--{boundary}--\r\n".encode("utf-8"),
    ]
    return b"".join(parts), f"multipart/form-data; boundary={boundary}"


def main() -> int:
    parser = argparse.ArgumentParser(description="Upload firmware.bin to OBD-MCP over Wi-Fi OTA")
    parser.add_argument("--host", default="http://obd-mcp.local", help="Adapter base URL")
    parser.add_argument("--password", default="obdmcp2026", help="OTA password (X-OTA-Password)")
    parser.add_argument("--file", default=DEFAULT_BIN, help="Path to compiled firmware.bin")
    parser.add_argument("--no-wait", action="store_true", help="Do not wait for reboot verification")
    args = parser.parse_args()

    if not os.path.isfile(args.file):
        sys.stderr.write(f"ERROR: firmware file not found: {args.file}\nRun `pio run` first.\n")
        return 1

    with open(args.file, "rb") as f:
        fw_bytes = f.read()

    base = args.host.rstrip("/")
    url = f"{base}/ota"
    body, content_type = build_multipart("firmware", os.path.basename(args.file), fw_bytes)

    print(f"[OTA] Uploading {len(fw_bytes)} bytes to {url} ...")
    req = urllib.request.Request(
        url,
        data=body,
        headers={
            "Content-Type": content_type,
            "X-OTA-Password": args.password,
        },
        method="POST",
    )

    try:
        with urllib.request.urlopen(req, timeout=60) as resp:
            reply = resp.read().decode("utf-8", errors="replace")
            print(f"[OTA] HTTP {resp.status}: {reply}")
    except urllib.error.HTTPError as exc:
        err_body = exc.read().decode("utf-8", errors="replace")
        sys.stderr.write(f"[OTA] FAILED HTTP {exc.code}: {err_body}\n")
        return 1
    except Exception as exc:
        sys.stderr.write(f"[OTA] FAILED: {exc}\n")
        return 1

    if args.no_wait:
        return 0

    print("[OTA] Waiting for ESP32-S3 reboot and verifying /api/status ...")
    time.sleep(3.5)
    deadline = time.time() + 25.0
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(f"{base}/api/status", timeout=3) as r:
                status = json.loads(r.read().decode("utf-8"))
                print(
                    f"[OTA] Reboot verified! version={status.get('version')} "
                    f"spi_ok={status.get('spi_ok')} can={status.get('can_status')} "
                    f"security={status.get('security_mode')}"
                )
                return 0
        except Exception:
            time.sleep(1.0)

    sys.stderr.write("[OTA] Timed out waiting for adapter to come back online after reboot.\n")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
