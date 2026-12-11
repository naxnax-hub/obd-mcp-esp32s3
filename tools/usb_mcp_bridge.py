#!/usr/bin/env python3
"""
Stdio <-> USB-Serial bridge for the native ESP32-S3 OBD-MCP server.

Usage:
    pip install pyserial
    python tools/usb_mcp_bridge.py              # auto-detects XIAO ESP32S3 (VID 0x303A)
    python tools/usb_mcp_bridge.py --port COM5  # explicit serial port

MCP Client Config (stdio):
    {
      "mcpServers": {
        "obd-yaris-usb": {
          "command": "python",
          "args": ["Y:/WIBECODING/OBD_MCP_NAX/tools/usb_mcp_bridge.py"]
        }
      }
    }
"""

from __future__ import annotations

import argparse
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.stderr.write("ERROR: pyserial is required. Install it with: pip install pyserial\n")
    sys.exit(1)

ESPRESSIF_VID = 0x303A


def find_esp32s3_port() -> str | None:
    for port in list_ports.comports():
        if port.vid == ESPRESSIF_VID:
            return port.device
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description="OBD-MCP USB-Serial <-> stdio bridge")
    parser.add_argument("--port", help="Serial port (e.g. COM5, /dev/ttyACM0). Auto-detected if omitted.")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    args = parser.parse_args()

    port_name = args.port or find_esp32s3_port()
    if not port_name:
        sys.stderr.write(
            "ERROR: Could not auto-detect XIAO ESP32S3 (VID 0x303A). "
            "Pass --port COMx explicitly.\n"
        )
        return 1

    # Assert DTR=True (required by ESP32-S3 HWCDC on Windows to emit TX data)
    # while keeping RTS=False so the ESP32-S3 is NOT reset on connect.
    ser = serial.Serial()
    ser.port = port_name
    ser.baudrate = args.baud
    ser.timeout = 0.1
    ser.write_timeout = 2.0
    ser.dtr = True
    ser.rts = False
    ser.open()

    sys.stderr.write(f"[usb_mcp_bridge] Connected to {port_name} @ {args.baud} baud\n")
    sys.stderr.flush()

    stop_event = threading.Event()

    def serial_to_stdout() -> None:
        buf = bytearray()
        while not stop_event.is_set():
            try:
                chunk = ser.read(256)
            except serial.SerialException as exc:
                sys.stderr.write(f"[usb_mcp_bridge] Serial read error: {exc}\n")
                stop_event.set()
                break
            if not chunk:
                continue
            buf.extend(chunk)
            while b"\n" in buf:
                line_bytes, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                line = line_bytes.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith("{"):
                    sys.stdout.write(line + "\n")
                    sys.stdout.flush()
                else:
                    # Keep MCP stdout strictly valid JSON; route any non-JSON text to stderr
                    sys.stderr.write(f"[esp32] {line}\n")
                    sys.stderr.flush()

    reader = threading.Thread(target=serial_to_stdout, daemon=True)
    reader.start()

    try:
        for raw_line in sys.stdin:
            line = raw_line.strip()
            if not line:
                continue
            ser.write((line + "\n").encode("utf-8"))
            ser.flush()
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    finally:
        stop_event.set()
        time.sleep(0.05)
        try:
            ser.close()
        except Exception:
            pass

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
