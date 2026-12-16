#!/usr/bin/env python3
"""
Bench & Safety Verification Suite for OBD-MCP Stage 2 (v2.0.0-stage2) over USB-C.

Validates on the built-in 2017 Toyota Yaris Hybrid simulator:
  - Hardware self-test (SPI OSC 0xE00, 20/40 MHz crystal, ACAN2517FD REC/TEC=0)
  - All 11 MCP tools registered via tools/list
  - Interlock #1: Strict READ_ONLY on boot (all Stage 2 writes blocked)
  - Interlock #2: Timed arm_write_mode + manual disarm + automatic timer expiry
  - Interlock #3: Local ESP32 PID 0x0D == 0 km/h verification
  - Defense-in-depth: query_isotp_readonly blocks writes even while WRITE_ARMED
  - Stage 2 procedures: set_hv_battery_fan (+ 21 8E readback), clear_dtcs (confirm),
    calibrate_abs_zero_point (status in READ_ONLY + start_calibration with confirm)

Usage:
  python3 tools/test_stage2_usb.py [--port /dev/ttyACM0]
"""

import argparse
import json
import sys
import time

import serial
from serial.tools import list_ports

ESPRESSIF_VID = 0x303A


def auto_detect_port():
    for p in list_ports.comports():
        if p.vid == ESPRESSIF_VID:
            return p.device
    return "/dev/ttyACM0"


class UsbMcpClient:
    def __init__(self, port, baud=115200):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 4.0
        self.ser.dtr = True
        self.ser.rts = False
        self.ser.open()
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self._id = 0

    def close(self):
        self.ser.close()

    def rpc(self, method, params=None, notify=False):
        req = {"jsonrpc": "2.0", "method": method}
        if not notify:
            self._id += 1
            req["id"] = self._id
        if params is not None:
            req["params"] = params
        line = json.dumps(req, separators=(",", ":")) + "\n"
        self.ser.write(line.encode("utf-8"))
        self.ser.flush()
        if notify:
            time.sleep(0.1)
            return None
        deadline = time.time() + 5.0
        while time.time() < deadline:
            raw = self.ser.readline()
            if not raw:
                continue
            text = raw.decode("utf-8", errors="replace").strip()
            if not text.startswith("{"):
                continue
            try:
                obj = json.loads(text)
            except json.JSONDecodeError as exc:
                raise RuntimeError(
                    f"Malformed JSON-RPC line on {method} (id={req['id']}, len={len(raw)}): "
                    f"{exc} | tail={text[-80:]!r}"
                ) from exc
            if obj.get("id") == req["id"]:
                return obj
        raise TimeoutError(f"No JSON-RPC response for {method} (id={req['id']})")

    def call_tool(self, name, arguments=None):
        resp = self.rpc("tools/call", {"name": name, "arguments": arguments or {}})
        assert "result" in resp, f"RPC error for {name}: {resp}"
        res = resp["result"]
        is_error = bool(res.get("isError", False))
        content = res.get("content", [])
        payload_text = content[0]["text"] if content else "{}"
        try:
            data = json.loads(payload_text)
        except json.JSONDecodeError:
            data = {"raw_text": payload_text}
        return is_error, data


def check(cond, label, detail=""):
    status = "PASS" if cond else "FAIL"
    print(f"[{status}] {label}" + (f" -> {detail}" if detail else ""))
    if not cond:
        raise AssertionError(f"Check failed: {label} ({detail})")


def run_suite(port):
    client = None
    for attempt in range(5):
        try:
            client = UsbMcpClient(port)
            init = client.rpc("initialize", {
                "protocolVersion": "2025-03-26",
                "capabilities": {},
                "clientInfo": {"name": "stage2-verifier", "version": "1.0"},
            })
            break
        except Exception as exc:
            if client:
                client.close()
                client = None
            print(f"Waiting for ESP32-S3 USB MCP on {port} (attempt {attempt + 1}/5): {exc}")
            time.sleep(1.0)
    if not client:
        sys.exit(1)

    try:
        server_info = init["result"]["serverInfo"]
        check(server_info.get("version") == "2.2.0-stage2",
              "MCP initialize version", json.dumps(server_info))
        client.rpc("notifications/initialized", notify=True)

        # 1. tools/list
        tools_resp = client.rpc("tools/list")
        tool_names = [t["name"] for t in tools_resp["result"]["tools"]]
        expected_tools = {
            "get_adapter_status", "set_simulation_mode", "get_yaris_hybrid_status",
            "read_obd_pid", "read_dtcs", "query_isotp_readonly",
            "arm_write_mode", "disarm_write_mode", "clear_dtcs",
            "set_hv_battery_fan", "calibrate_abs_zero_point",
        }
        check(set(tool_names) == expected_tools,
              f"tools/list has all {len(expected_tools)} tools", f"count={len(tool_names)}")

        # Ensure simulator is active and disarmed before starting
        err, _ = client.call_tool("set_simulation_mode", {"enabled": True})
        check(not err, "set_simulation_mode(true)")
        err, _ = client.call_tool("disarm_write_mode")
        check(not err, "Ensure READ_ONLY precondition")

        # 2. Adapter status
        err, st = client.call_tool("get_adapter_status")
        check(not err, "get_adapter_status succeeds")
        check(st.get("version") == "2.2.0-stage2", "version == 2.2.0-stage2")
        check(st.get("active_transport") == "USB_SERIAL_MCP", "active_transport == USB_SERIAL_MCP")
        check(st["spi"]["ok"] and st["spi"]["osc_ready"], "SPI & OSCRDY OK", st["spi"]["osc_register_0xE00"])
        check(st["can"]["initialized"] and st["can"]["rec"] == 0 and st["can"]["tec"] == 0,
              "ACAN2517FD READY, REC=0, TEC=0", st["can"]["status"])
        check(st["network"]["wifi_enabled"] is False, "Wi-Fi OFF on USB-C")
        sec = st["security"]
        check(sec.get("mode") == "READ_ONLY" and sec.get("write_armed") is False,
              "Interlock #1: READ_ONLY active", json.dumps(sec))
        check(sec.get("stage2_writes_compiled") is True, "stage2_writes_compiled == true")

        # 3. Negative safety tests in READ_ONLY
        for label, tool, args in [
            ("READ_ONLY blocks set_hv_battery_fan", "set_hv_battery_fan", {"speed_step": 4}),
            ("READ_ONLY blocks clear_dtcs", "clear_dtcs", {"confirm": True}),
            ("READ_ONLY blocks calibrate_abs_zero_point(start_calibration)",
             "calibrate_abs_zero_point", {"action": "start_calibration", "confirm": True}),
            ("READ_ONLY blocks query_isotp_readonly(Mode 0x30)",
             "query_isotp_readonly", {"tx_id": "0x7E2", "payload_hex": "30 81 00 04"}),
            ("READ_ONLY blocks unwhitelisted CAN ID 0x123",
             "query_isotp_readonly", {"tx_id": "0x123", "payload_hex": "21 81"}),
        ]:
            err, d = client.call_tool(tool, args)
            check(err and d.get("blocked_by_safety") is True, label, d.get("error", ""))

        # 4. Read-only tools
        err, abs_st = client.call_tool("calibrate_abs_zero_point", {"action": "status"})
        check(not err, "calibrate_abs_zero_point(action=status) works in READ_ONLY")

        err, yaris = client.call_tool("get_yaris_hybrid_status")
        check(not err and yaris.get("hv_battery_soc_percent") is not None,
              "get_yaris_hybrid_status works", f"SOC={yaris.get('hv_battery_soc_percent')}%")

        # 5. Arming validation
        err, d = client.call_tool("arm_write_mode", {"reason": "ab", "timeout_sec": 15})
        check(err and d.get("armed") is False, "arm_write_mode rejects reason < 3 chars")

        err, arm = client.call_tool("arm_write_mode", {"reason": "Stage 2 USB bench verification", "timeout_sec": 25})
        check(not err and arm.get("armed") is True and arm.get("verified_speed_kmh") == 0,
              "Interlock #3: arm_write_mode verifies PID 0x0D == 0 km/h")

        # 6. Defense-in-depth while ARMED
        for desc, tx_id, payload in [
            ("Mode 0x30 on 0x7E2", "0x7E2", "30 81 00 04"),
            ("Mode 0x04 on 0x7DF", "0x7DF", "04"),
            ("Mode 0x31 on 0x7B0", "0x7B0", "31 01"),
            ("Mode 0x2E coding on 0x7E2", "0x7E2", "2E F1 90 01"),
        ]:
            err, d = client.call_tool("query_isotp_readonly", {"tx_id": tx_id, "payload_hex": payload})
            check(err and d.get("blocked_by_safety") is True,
                  f"Defense-in-depth while ARMED: query_isotp_readonly blocks {desc}")

        # 7. Stage 2 procedures while ARMED
        err, fan4 = client.call_tool("set_hv_battery_fan", {"speed_step": 4})
        check(not err and fan4.get("ok") is True and fan4.get("hv_fan_raw_21_8E") == 0x7F,
              "set_hv_battery_fan(4) + 21 8E voltage ~9.96V (0x7F)", json.dumps(fan4))

        err, fan0 = client.call_tool("set_hv_battery_fan", {"speed_step": 0})
        check(not err and fan0.get("ok") is True and fan0.get("hv_fan_raw_21_8E") == 0,
              "set_hv_battery_fan(0) + 21 8E voltage == 0V", json.dumps(fan0))

        err, _ = client.call_tool("clear_dtcs", {"confirm": False})
        check(err, "clear_dtcs rejects confirm=false")

        err, clr = client.call_tool("clear_dtcs", {"confirm": True})
        check(not err and clr.get("ok") is True, "clear_dtcs(confirm=true) succeeds")

        err, dtc_after = client.call_tool("read_dtcs")
        total_after = len(dtc_after.get("active_dtcs", [])) + len(dtc_after.get("pending_dtcs", []))
        check(not err and total_after == 0, "read_dtcs after clear shows 0 DTCs")

        err, _ = client.call_tool("calibrate_abs_zero_point", {"action": "start_calibration", "confirm": False})
        check(err, "calibrate_abs_zero_point(start_calibration) rejects confirm=false")

        err, cal = client.call_tool("calibrate_abs_zero_point", {"action": "start_calibration", "confirm": True})
        check(not err and cal.get("ok") is True, "calibrate_abs_zero_point(start_calibration, confirm=true) succeeds")

        # 8. Manual disarm
        err, dis = client.call_tool("disarm_write_mode")
        check(not err and dis.get("armed") is False and dis.get("security_mode") == "READ_ONLY",
              "disarm_write_mode returns to READ_ONLY")

        err, d = client.call_tool("set_hv_battery_fan", {"speed_step": 2})
        check(err and d.get("blocked_by_safety") is True, "Writes blocked after disarm_write_mode")

        # 9. Automatic timer expiry (5 seconds)
        err, arm5 = client.call_tool("arm_write_mode", {"reason": "Auto-disarm timer test", "timeout_sec": 5})
        check(not err and arm5.get("armed") is True and arm5.get("timeout_sec") == 5,
              "arm_write_mode(timeout_sec=5) armed")
        print("  Waiting 6.2s for WriteManager auto-disarm timer...")
        time.sleep(6.2)

        err, st2 = client.call_tool("get_adapter_status")
        check(not err and st2["security"]["mode"] == "READ_ONLY" and st2["security"]["write_armed"] is False,
              "Interlock #2: Auto-disarm timer expired -> READ_ONLY")

        err, d = client.call_tool("set_hv_battery_fan", {"speed_step": 1})
        check(err and d.get("blocked_by_safety") is True, "Writes blocked after auto-disarm timer")

        print("\n=== ALL STAGE 2 BENCH & SAFETY TESTS PASSED 100% ===")
    finally:
        client.close()


def main():
    parser = argparse.ArgumentParser(description="OBD-MCP Stage 2 USB-C bench verification suite")
    parser.add_argument("--port", default=None, help="Serial port (auto-detects XIAO ESP32S3 by default)")
    args = parser.parse_args()
    port = args.port or auto_detect_port()
    print(f"Testing OBD-MCP Stage 2 on {port}...")
    run_suite(port)


if __name__ == "__main__":
    main()
