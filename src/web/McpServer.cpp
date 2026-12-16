#include "McpServer.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "config.h"
#include "util/Logger.h"

namespace obd_mcp {

McpServer::McpServer(CanDriver& can,
                     ObdProtocol& obd,
                     SafetyPolicy& safety,
                     WriteManager& writeMgr,
                     WifiManager& wifi)
    : can_(can), obd_(obd), safety_(safety), writeMgr_(writeMgr), wifi_(wifi) {}

void McpServer::setActiveTransport(ActiveTransport transport, bool usbHostConnected) {
    activeTransport_ = transport;
    usbHostConnected_ = usbHostConnected;
}

const char* McpServer::transportName(ActiveTransport transport) {
    return (transport == ActiveTransport::USB_SERIAL_MCP) ? "USB_SERIAL_MCP" : "WIFI_HTTP_MCP";
}

const char* McpServer::policyName(TransportPolicy policy) {
    switch (policy) {
        case TransportPolicy::AUTO_USB_PRIORITY: return "AUTO_USB_PRIORITY";
        case TransportPolicy::WIFI_ONLY:         return "WIFI_ONLY";
        case TransportPolicy::USB_ONLY:          return "USB_ONLY";
        default:                                 return "UNKNOWN";
    }
}

void McpServer::registerRoutes(WebServer& server) {
    server.on("/mcp", HTTP_POST, [this, &server]() { handleMcpPost(server); });
    server.on("/mcp", HTTP_OPTIONS, [this, &server]() { handleMcpOptions(server); });
    server.on("/mcp", HTTP_GET, [this, &server]() { handleMcpGet(server); });
    server.on("/mcp", HTTP_DELETE, [this, &server]() { handleMcpDelete(server); });
}

void McpServer::sendCorsHeaders(WebServer& server) {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "POST, GET, DELETE, OPTIONS");
    server.sendHeader("Access-Control-Allow-Headers",
                      "Content-Type, Accept, Mcp-Session-Id, MCP-Protocol-Version");
    server.sendHeader("Cache-Control", "no-store");
}

void McpServer::handleMcpOptions(WebServer& server) {
    sendCorsHeaders(server);
    server.send(204);
}

void McpServer::handleMcpGet(WebServer& server) {
    sendCorsHeaders(server);
    server.sendHeader("Allow", "POST, DELETE, OPTIONS");
    server.send(405, "application/json; charset=utf-8",
                "{\"error\":\"Method Not Allowed: use POST /mcp for JSON-RPC 2.0\"}");
}

void McpServer::handleMcpDelete(WebServer& server) {
    sendCorsHeaders(server);
    server.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

double McpServer::round2(float v) {
    return std::round(static_cast<double>(v) * 100.0) / 100.0;
}

double McpServer::round3(float v) {
    return std::round(static_cast<double>(v) * 1000.0) / 1000.0;
}

bool McpServer::parseUintOrHex(JsonVariantConst val, uint32_t& out) {
    if (val.is<uint32_t>()) {
        out = val.as<uint32_t>();
        return true;
    }
    if (val.is<int64_t>()) {
        const int64_t signedVal = val.as<int64_t>();
        if (signedVal < 0) return false;
        out = static_cast<uint32_t>(signedVal);
        return true;
    }
    if (val.is<const char*>()) {
        String s = val.as<const char*>();
        s.trim();
        if (s.length() == 0) return false;
        char* endPtr = nullptr;
        // Treat string CAN IDs / PIDs as hex ("0x7E2", "7E2", "0x0C", "0C")
        const unsigned long parsed = std::strtoul(s.c_str(), &endPtr, 16);
        if (endPtr == s.c_str() || *endPtr != '\0') {
            return false;
        }
        out = static_cast<uint32_t>(parsed);
        return true;
    }
    return false;
}

void McpServer::buildJsonRpcError(JsonVariantConst id,
                                  int code,
                                  const char* message,
                                  String& outJson) {
    JsonDocument doc;
    doc["jsonrpc"] = "2.0";
    if (!id.isNull()) {
        doc["id"].set(id);
    } else {
        doc["id"] = nullptr;
    }
    JsonObject err = doc["error"].to<JsonObject>();
    err["code"] = code;
    err["message"] = message;

    outJson = "";
    serializeJson(doc, outJson);
}

JsonRpcOutcome McpServer::processJsonRpc(const String& requestBody, String& outResponseJson) {
    outResponseJson = "";

    if (requestBody.length() == 0) {
        buildJsonRpcError(JsonVariantConst(), -32700, "Empty request body", outResponseJson);
        return JsonRpcOutcome::BAD_REQUEST;
    }

    JsonDocument reqDoc;
    const DeserializationError parseErr = deserializeJson(reqDoc, requestBody);
    if (parseErr) {
        buildJsonRpcError(JsonVariantConst(), -32700, "JSON parse error", outResponseJson);
        return JsonRpcOutcome::BAD_REQUEST;
    }

    if (!reqDoc.is<JsonObject>()) {
        buildJsonRpcError(JsonVariantConst(), -32600, "Invalid JSON-RPC request object", outResponseJson);
        return JsonRpcOutcome::BAD_REQUEST;
    }

    const JsonObjectConst req = reqDoc.as<JsonObjectConst>();
    const char* jsonrpc = req["jsonrpc"] | "";
    const char* method = req["method"] | "";

    if (std::strcmp(jsonrpc, "2.0") != 0 || method[0] == '\0') {
        buildJsonRpcError(req["id"], -32600,
                          "Invalid Request: jsonrpc='2.0' and non-empty method required",
                          outResponseJson);
        return JsonRpcOutcome::BAD_REQUEST;
    }

    const JsonVariantConst idVar = req["id"];
    const bool hasId = idVar.is<int64_t>() || idVar.is<uint64_t>() ||
                       idVar.is<double>() || idVar.is<const char*>();

    // Notifications (messages without `id`) MUST NOT produce a JSON-RPC response body.
    if (!hasId) {
        logf("[MCP] Notification received: %s\n", method);
        return JsonRpcOutcome::NOTIFICATION;
    }

    logf("[MCP] Request: %s\n", method);

    JsonDocument respDoc;
    respDoc["jsonrpc"] = "2.0";
    respDoc["id"].set(idVar);

    const JsonObjectConst params = req["params"].as<JsonObjectConst>();

    if (std::strcmp(method, "initialize") == 0) {
        handleInitialize(params, respDoc["result"].to<JsonObject>());
    } else if (std::strcmp(method, "ping") == 0) {
        respDoc["result"].to<JsonObject>();
    } else if (std::strcmp(method, "tools/list") == 0) {
        handleToolsList(respDoc["result"].to<JsonObject>());
    } else if (std::strcmp(method, "tools/call") == 0) {
        int rpcErrCode = 0;
        String rpcErrMsg;
        if (!handleToolsCall(params, respDoc["result"].to<JsonObject>(), rpcErrCode, rpcErrMsg)) {
            buildJsonRpcError(idVar, rpcErrCode, rpcErrMsg.c_str(), outResponseJson);
            return JsonRpcOutcome::RESPONSE;
        }
    } else {
        buildJsonRpcError(idVar, -32601, "Method not found", outResponseJson);
        return JsonRpcOutcome::RESPONSE;
    }

    serializeJson(respDoc, outResponseJson);
    return JsonRpcOutcome::RESPONSE;
}

void McpServer::handleMcpPost(WebServer& server) {
    String outJson;
    const JsonRpcOutcome outcome = processJsonRpc(server.arg("plain"), outJson);
    sendCorsHeaders(server);

    switch (outcome) {
        case JsonRpcOutcome::NOTIFICATION:
            // Per MCP Streamable HTTP spec: HTTP 202 Accepted with empty body
            server.send(202);
            break;
        case JsonRpcOutcome::BAD_REQUEST:
            server.send(400, "application/json; charset=utf-8", outJson);
            break;
        case JsonRpcOutcome::RESPONSE:
        default:
            server.send(200, "application/json; charset=utf-8", outJson);
            break;
    }
}

void McpServer::buildAdapterStatusJson(String& outJson, bool pretty) {
    JsonDocument doc;
    toolGetAdapterStatus(doc);
    outJson = "";
    if (pretty) {
        serializeJsonPretty(doc, outJson);
    } else {
        serializeJson(doc, outJson);
    }
}

void McpServer::handleInitialize(JsonObjectConst params, JsonObject result) {
    const char* clientProto = params["protocolVersion"] | kMcpProtocolVersion;
    String negotiated = kMcpProtocolVersion;
    if (std::strncmp(clientProto, "2024-", 5) == 0 ||
        std::strncmp(clientProto, "2025-", 5) == 0) {
        negotiated = clientProto;
    }

    result["protocolVersion"] = negotiated;

    JsonObject caps = result["capabilities"].to<JsonObject>();
    JsonObject toolsCap = caps["tools"].to<JsonObject>();
    toolsCap["listChanged"] = false;

    JsonObject info = result["serverInfo"].to<JsonObject>();
    info["name"] = kFirmwareName;
    info["version"] = kFirmwareVersion;

    result["instructions"] =
        "Native ESP32-S3 OBD-II / ISO-TP diagnostic MCP server (Stage 2: READ_ONLY on boot + "
        "guarded Toyota service writes with timed arm_write_mode and local ESP32 PID 0x0D == 0 km/h "
        "interlock). Simulation mode defaults to true (2017 Toyota Yaris Hybrid XP130); call "
        "set_simulation_mode(false) to query the physical CAN bus.";
}

void McpServer::handleToolsList(JsonObject result) {
    JsonArray tools = result["tools"].to<JsonArray>();

    auto addToolBase = [&](const char* name,
                           const char* description,
                           bool readOnlyHint) -> JsonObject {
        JsonObject t = tools.add<JsonObject>();
        t["name"] = name;
        t["description"] = description;
        JsonObject ann = t["annotations"].to<JsonObject>();
        ann["readOnlyHint"] = readOnlyHint;
        ann["destructiveHint"] = false;
        ann["idempotentHint"] = true;
        JsonObject schema = t["inputSchema"].to<JsonObject>();
        schema["type"] = "object";
        schema["properties"].to<JsonObject>();
        return t;
    };

    // 1. get_adapter_status
    addToolBase(
        "get_adapter_status",
        "Get adapter hardware & transport diagnostics: active transport (USB_SERIAL_MCP vs "
        "WIFI_HTTP_MCP), MCP2518FD SPI status (OSC 0xE00), auto-detected crystal frequency "
        "(CiTBC), CAN controller state & error counters, security mode (READ_ONLY), simulation "
        "mode, Wi-Fi/IP status, and blocked TX count.",
        true);

    // 2. set_simulation_mode
    {
        JsonObject t = addToolBase(
            "set_simulation_mode",
            "Switch data source between built-in 2017 Toyota Yaris Hybrid simulator (true, default) "
            "and the physical MCP2518FD CAN bus (false).",
            false);
        JsonObject props = t["inputSchema"]["properties"].as<JsonObject>();
        JsonObject enabledProp = props["enabled"].to<JsonObject>();
        enabledProp["type"] = "boolean";
        enabledProp["description"] = "true = built-in Yaris Hybrid simulator, false = live CAN bus";
        JsonArray req = t["inputSchema"]["required"].to<JsonArray>();
        req.add("enabled");
    }

    // 3. get_yaris_hybrid_status
    {
        JsonObject t = addToolBase(
            "get_yaris_hybrid_status",
            "Query 2017 Toyota Yaris Hybrid (XP130) HV ECU (0x7E2 -> 0x7EA, calibrated Mode 0x21/0x01 over ISO-TP) "
            "or simulator: HV battery SOC (%), 10 NiMH block voltages & internal resistances (mOhm), "
            "voltage spread (delta V), pack current & WIN/WOUT limits, pack temperatures, MG1/MG2 inverter "
            "& boost converter temperatures/VL/VH voltages, MG1/MG2 motor temps/RPMs, and 12V aux battery voltage.",
            true);
        JsonObject props = t["inputSchema"]["properties"].as<JsonObject>();
        JsonObject rawProp = props["include_raw"].to<JsonObject>();
        rawProp["type"] = "boolean";
        rawProp["description"] = "Optional: include diagnostic ISO-TP frame count details";
    }

    // 4. read_obd_pid
    {
        JsonObject t = addToolBase(
            "read_obd_pid",
            "Read a standard OBD-II Mode 0x01 PID (e.g. 0x05 coolant temp, 0x0C RPM, 0x0D speed, "
            "0x42 12V voltage, 0x5B HV battery SOC). Returns decoded value and raw hex bytes.",
            true);
        JsonObject props = t["inputSchema"]["properties"].as<JsonObject>();
        JsonObject pidProp = props["pid"].to<JsonObject>();
        pidProp["type"] = "string";
        pidProp["description"] = "OBD-II Mode 01 PID in hex (e.g. '0x0C', '0D', '5B') or integer 0..255";
        JsonObject txProp = props["tx_id"].to<JsonObject>();
        txProp["type"] = "string";
        txProp["description"] = "Optional whitelisted TX CAN ID in hex (default '0x7DF'; e.g. '0x7E0', '0x7E2')";
        JsonArray req = t["inputSchema"]["required"].to<JsonArray>();
        req.add("pid");
    }

    // 5. read_dtcs
    addToolBase(
        "read_dtcs",
        "Read active/confirmed (Mode 0x03) and pending (Mode 0x07) Diagnostic Trouble Codes (DTCs) "
        "from ECM (0x7E0) and HV Control ECU (0x7E2).",
        true);

    // 6. query_isotp_readonly
    {
        JsonObject t = addToolBase(
            "query_isotp_readonly",
            "Send a generic Read-Only ISO-TP (ISO 15765-2) Single-Frame request and assemble Single "
            "or Multi-Frame responses (First Frame -> automatic Flow Control 0x30 -> Consecutive Frames). "
            "Enforces Stage 1 TX ID whitelist (0x7DF, 0x7E0-0x7E7, 0x7B0, 0x7C0, 0x7C4) and Read-Only "
            "service whitelist (0x01, 0x02, 0x03, 0x07, 0x09, 0x0A, 0x19, 0x21, 0x22, 0x3E).",
            true);
        JsonObject props = t["inputSchema"]["properties"].as<JsonObject>();

        JsonObject txProp = props["tx_id"].to<JsonObject>();
        txProp["type"] = "string";
        txProp["description"] = "Whitelisted 11-bit CAN TX ID in hex (e.g. '0x7E2', '0x7E0', '0x7B0', '0x7C0')";

        JsonObject payProp = props["payload_hex"].to<JsonObject>();
        payProp["type"] = "string";
        payProp["description"] = "Request bytes in hex starting with Read-Only SID (e.g. '21 81', '09 02', '22 F1 90')";

        JsonObject rxProp = props["rx_id"].to<JsonObject>();
        rxProp["type"] = "string";
        rxProp["description"] = "Optional expected 11-bit CAN RX ID in hex (omit for automatic tx_id + 0x08)";

        JsonObject toProp = props["timeout_ms"].to<JsonObject>();
        toProp["type"] = "integer";
        toProp["description"] = "Optional response timeout in milliseconds (50..3000, default 450)";

        JsonObject extProp = props["ext_addr"].to<JsonObject>();
        extProp["type"] = "string";
        extProp["description"] = "Optional ISO-TP extended target sub-address byte in hex for 0x750 gateway (e.g. '0x2A' for TPMS, '0x40' for Body)";

        JsonArray req = t["inputSchema"]["required"].to<JsonArray>();
        req.add("tx_id");
        req.add("payload_hex");
    }

    // 7. arm_write_mode (Stage 2 interlock #2 + #3)
    {
        JsonObject t = addToolBase(
            "arm_write_mode",
            "Temporarily arm Stage 2 write mode (WRITE_ARMED) for 5..120 seconds after verifying "
            "locally inside ESP32 that vehicle speed (PID 0x0D) is strictly 0 km/h. Adapter always "
            "reverts to READ_ONLY automatically on timeout, disarm, or power cycle.",
            false);
        t["annotations"]["idempotentHint"] = false;
        JsonObject props = t["inputSchema"]["properties"].as<JsonObject>();
        JsonObject reasonProp = props["reason"].to<JsonObject>();
        reasonProp["type"] = "string";
        reasonProp["description"] = "Human-readable reason for arming writes (min 3 chars)";
        JsonObject toProp = props["timeout_sec"].to<JsonObject>();
        toProp["type"] = "integer";
        toProp["description"] = "Auto-disarm timeout in seconds (5..120, default 30)";
        JsonArray req = t["inputSchema"]["required"].to<JsonArray>();
        req.add("reason");
    }

    // 8. disarm_write_mode
    addToolBase(
        "disarm_write_mode",
        "Immediately return adapter from WRITE_ARMED back to strict READ_ONLY mode.",
        false);

    // 9. clear_dtcs (Mode 0x04)
    {
        JsonObject t = addToolBase(
            "clear_dtcs",
            "Clear OBD-II Diagnostic Trouble Codes (Mode 0x04) on 0x7DF (ECM+HV), 0x7E0 (ECM), "
            "or 0x7E2 (HV ECU). Requires WRITE_ARMED, confirm=true, and live PID 0x0D == 0 km/h.",
            false);
        t["annotations"]["destructiveHint"] = true;
        t["annotations"]["idempotentHint"] = false;
        JsonObject props = t["inputSchema"]["properties"].as<JsonObject>();
        JsonObject txProp = props["tx_id"].to<JsonObject>();
        txProp["type"] = "string";
        txProp["description"] = "Target CAN ID: '0x7DF' (default), '0x7E0', or '0x7E2'";
        JsonObject confProp = props["confirm"].to<JsonObject>();
        confProp["type"] = "boolean";
        confProp["description"] = "Must be explicitly true to execute Mode 0x04 clear";
        JsonArray req = t["inputSchema"]["required"].to<JsonArray>();
        req.add("confirm");
    }

    // 10. set_hv_battery_fan (Mode 0x30 on 0x7E2)
    {
        JsonObject t = addToolBase(
            "set_hv_battery_fan",
            "Control 2017 Toyota Yaris Hybrid HV battery cooling fan speed (Mode 0x30 LID 0x81 "
            "on HV ECU 0x7E2, steps 0..6 where 0=OFF/Auto and 6=Max) and read back actual step "
            "from PID 21 8E. Requires WRITE_ARMED and live PID 0x0D == 0 km/h.",
            false);
        t["annotations"]["idempotentHint"] = false;
        JsonObject props = t["inputSchema"]["properties"].as<JsonObject>();
        JsonObject spdProp = props["speed_step"].to<JsonObject>();
        spdProp["type"] = "integer";
        spdProp["description"] = "Fan speed step 0..6 (0=OFF/Auto return to ECU, 1..6=manual speed)";
        JsonArray req = t["inputSchema"]["required"].to<JsonArray>();
        req.add("speed_step");
    }

    // 11. calibrate_abs_zero_point (Mode 0x31 on 0x7B0 + READ_ONLY sensor status)
    {
        JsonObject t = addToolBase(
            "calibrate_abs_zero_point",
            "Toyota ABS/VSC (0x7B0) steering angle & yaw rate zero-point utility. "
            "action='status' reads live wheel speeds & yaw/steering sensors (READ_ONLY). "
            "action='start_calibration' sends Mode 0x31 routine on 0x7B0 (requires WRITE_ARMED, "
            "confirm=true, flat level ground, Park P, and live PID 0x0D == 0 km/h).",
            false);
        t["annotations"]["idempotentHint"] = false;
        JsonObject props = t["inputSchema"]["properties"].as<JsonObject>();
        JsonObject actProp = props["action"].to<JsonObject>();
        actProp["type"] = "string";
        actProp["description"] = "'status' (read-only sensors) or 'start_calibration' (Mode 0x31)";
        JsonObject ridProp = props["routine_id"].to<JsonObject>();
        ridProp["type"] = "string";
        ridProp["description"] = "Optional Mode 0x31 local routine ID hex byte (default '0x01')";
        JsonObject confProp = props["confirm"].to<JsonObject>();
        confProp["type"] = "boolean";
        confProp["description"] = "Must be explicitly true when action='start_calibration'";
        JsonArray req = t["inputSchema"]["required"].to<JsonArray>();
        req.add("action");
    }
}

bool McpServer::handleToolsCall(JsonObjectConst params,
                                JsonObject result,
                                int& rpcErrCode,
                                String& rpcErrMsg) {
    const char* toolName = params["name"] | "";
    if (toolName[0] == '\0') {
        rpcErrCode = -32602;
        rpcErrMsg = "Missing required 'name' parameter in tools/call";
        return false;
    }

    const JsonObjectConst args = params["arguments"].as<JsonObjectConst>();
    JsonDocument payload;
    bool toolOk = false;

    if (std::strcmp(toolName, "get_adapter_status") == 0) {
        toolOk = toolGetAdapterStatus(payload);
    } else if (std::strcmp(toolName, "set_simulation_mode") == 0) {
        toolOk = toolSetSimulationMode(args, payload);
    } else if (std::strcmp(toolName, "get_yaris_hybrid_status") == 0) {
        toolOk = toolGetYarisHybridStatus(args, payload);
    } else if (std::strcmp(toolName, "read_obd_pid") == 0) {
        toolOk = toolReadObdPid(args, payload);
    } else if (std::strcmp(toolName, "read_dtcs") == 0) {
        toolOk = toolReadDtcs(payload);
    } else if (std::strcmp(toolName, "query_isotp_readonly") == 0) {
        toolOk = toolQueryIsoTpReadOnly(args, payload);
    } else if (std::strcmp(toolName, "arm_write_mode") == 0) {
        toolOk = toolArmWriteMode(args, payload);
    } else if (std::strcmp(toolName, "disarm_write_mode") == 0) {
        toolOk = toolDisarmWriteMode(payload);
    } else if (std::strcmp(toolName, "clear_dtcs") == 0) {
        toolOk = toolClearDtcs(args, payload);
    } else if (std::strcmp(toolName, "set_hv_battery_fan") == 0) {
        toolOk = toolSetHvBatteryFan(args, payload);
    } else if (std::strcmp(toolName, "calibrate_abs_zero_point") == 0) {
        toolOk = toolCalibrateAbsZeroPoint(args, payload);
    } else {
        rpcErrCode = -32602;
        rpcErrMsg = String("Unknown tool: ") + toolName;
        return false;
    }

    String serialized;
    serializeJsonPretty(payload, serialized);

    JsonArray content = result["content"].to<JsonArray>();
    JsonObject item = content.add<JsonObject>();
    item["type"] = "text";
    item["text"] = serialized;
    result["isError"] = !toolOk;
    return true;
}

bool McpServer::toolGetAdapterStatus(JsonDocument& out) {
    can_.refreshErrorCounters();
    const CanDiagnostics& diag = can_.diagnostics();
    const NetworkStatus net = wifi_.status();

    char oscHex[16];
    char devHex[16];
    char errHex[16];
    std::snprintf(oscHex, sizeof(oscHex), "0x%08lX", static_cast<unsigned long>(diag.oscRegister));
    std::snprintf(devHex, sizeof(devHex), "0x%08lX", static_cast<unsigned long>(diag.devIdRegister));
    std::snprintf(errHex, sizeof(errHex), "0x%08lX", static_cast<unsigned long>(diag.acanErrorCode));

    out["firmware"] = kFirmwareName;
    out["version"] = kFirmwareVersion;
    out["hardware"] = kDeviceModel;
    out["uptime_sec"] = millis() / 1000UL;
    out["active_transport"] = transportName(activeTransport_);
    out["transport_policy"] = policyName(kTransportPolicy);
    out["usb_host_connected"] = usbHostConnected_;
    out["simulation_mode"] = can_.isSimulationMode();
    out["data_source"] = can_.isSimulationMode() ? "SIMULATOR_YARIS_HYBRID" : "LIVE_CAN_BUS";

    JsonObject spi = out["spi"].to<JsonObject>();
    spi["ok"] = diag.spiOk;
    spi["osc_register_0xE00"] = oscHex;
    spi["osc_ready"] = diag.oscReady;
    spi["devid_register_0xE24"] = devHex;

    JsonObject xtal = out["crystal"].to<JsonObject>();
    xtal["detected"] = CanDriver::crystalLabel(diag.detectedCrystal);
    xtal["measured_mhz"] = round3(diag.measuredClockMHz);
    xtal["citbc_delta_ticks"] = diag.tbcDeltaTicks;
    xtal["measure_window_us"] = diag.measureWindowUs;

    JsonObject canObj = out["can"].to<JsonObject>();
    canObj["initialized"] = diag.canInitialized;
    canObj["status"] = diag.initStatusText;
    canObj["protocol"] = CanDriver::protocolModeLabel(diag.protocolMode);
    canObj["acan_error_code"] = errHex;
    canObj["tx_frames"] = diag.txCount;
    canObj["rx_frames"] = diag.rxCount;
    canObj["tx_errors"] = diag.txErrors;
    canObj["rec"] = diag.rec;
    canObj["tec"] = diag.tec;

    JsonObject sec = out["security"].to<JsonObject>();
    sec["mode"] = safety_.currentModeName();
    sec["write_armed"] = writeMgr_.isWriteArmed();
    sec["remaining_arm_sec"] = writeMgr_.remainingArmSeconds();
    sec["last_arm_reason"] = writeMgr_.lastArmReason();
    sec["blocked_tx_count"] = safety_.blockedCount();
    sec["last_block_reason"] = safety_.lastBlockReason();
    sec["stage2_writes_compiled"] = writeMgr_.isWriteFeatureCompiled();
    sec["ota_endpoint"] = net.wifiEnabled ? (net.mdnsUrl + kOtaEndpointPath) : "";

    JsonObject netObj = out["network"].to<JsonObject>();
    netObj["wifi_enabled"] = net.wifiEnabled;
    netObj["wifi_mode"] = net.modeName;
    netObj["ssid"] = net.ssid;
    netObj["ip"] = net.ipAddress;
    netObj["mdns_url"] = net.wifiEnabled ? net.mdnsUrl : "";
    netObj["mcp_url"] = net.wifiEnabled ? (net.mdnsUrl + "/mcp") : "usb-serial://ndjson";
    netObj["rssi_dbm"] = net.rssi;

    return true;
}

bool McpServer::toolSetSimulationMode(JsonObjectConst args, JsonDocument& out) {
    if (!args["enabled"].is<bool>()) {
        out["ok"] = false;
        out["error"] = "Missing boolean argument 'enabled'";
        return false;
    }

    const bool enabled = args["enabled"].as<bool>();
    can_.setSimulationMode(enabled);

    out["ok"] = true;
    out["simulation_mode"] = can_.isSimulationMode();
    out["data_source"] = can_.isSimulationMode() ? "SIMULATOR_YARIS_HYBRID" : "LIVE_CAN_BUS";
    out["security_mode"] = safety_.currentModeName();
    if (!enabled && !can_.diagnostics().canInitialized) {
        out["warning"] = String("Live CAN bus selected, but MCP2518FD is not ready: ") +
                         can_.diagnostics().initStatusText;
    }
    return true;
}

bool McpServer::toolGetYarisHybridStatus(JsonObjectConst args, JsonDocument& out) {
    const bool includeRaw = args["include_raw"] | false;
    const YarisHybridStatus st = obd_.readYarisHybridStatus();

    out["ok"] = st.ok;
    out["vehicle_profile"] = "2017 Toyota Yaris Hybrid (XP130 / 10-block NiMH)";
    out["ecu"] = "HV Control ECU (0x7E2 -> 0x7EA)";
    out["simulation_mode"] = st.simulationMode;
    out["security_mode"] = safety_.currentModeName();

    if (!st.ok) {
        out["error"] = st.error;
        return false;
    }

    if (st.hasSoc) {
        out["hv_battery_soc_percent"] = round2(st.socPercent);
    }

    if (st.hasBlockVoltages || st.hasBlockResistances || st.hasPackCurrent ||
        st.hasPowerLimits || st.hasSocStats || st.hasHvFan) {
        JsonObject hv = out["hv_battery"].to<JsonObject>();
        if (st.hasBlockVoltages) {
            hv["pack_voltage_v"] = round2(st.packVoltageV);
            hv["min_block_v"] = round3(st.minBlockV);
            hv["min_block_number"] = st.minBlockNumber;
            hv["max_block_v"] = round3(st.maxBlockV);
            hv["max_block_number"] = st.maxBlockNumber;
            hv["voltage_spread_v"] = round3(st.voltageSpreadV);
            hv["spread_health"] = (st.voltageSpreadV < 0.30f)
                                      ? "GOOD (<0.30V)"
                                      : ((st.voltageSpreadV < 0.60f) ? "MONITOR" : "CHECK_IMBALANCE");

            JsonArray blocks = hv["block_voltages_v"].to<JsonArray>();
            for (int i = 0; i < 10; ++i) {
                blocks.add(round3(st.blockVoltagesV[i]));
            }
        }

        if (st.hasBlockResistances) {
            JsonArray resArr = hv["block_resistances_mohm"].to<JsonArray>();
            for (int i = 0; i < 10; ++i) {
                resArr.add(st.blockResistancesMohm[i]);
            }
        }

        if (st.hasPackCurrent) {
            hv["pack_current_a"] = round2(st.packCurrentA);
            hv["pack_current_direction"] = (st.packCurrentA < -0.5f)
                                               ? "CHARGING"
                                               : ((st.packCurrentA > 0.5f) ? "DISCHARGING" : "IDLE");
        }

        if (st.hasPowerLimits) {
            hv["delta_soc_percent"] = round2(st.deltaSocPercent);
            hv["charge_limit_win_kw"] = round2(st.chargeLimitWinKw);
            hv["discharge_limit_wout_kw"] = round2(st.dischargeLimitWoutKw);
        }

        if (st.hasSocStats) {
            hv["soc_after_ig_on_percent"] = round2(st.socAfterIgOnPercent);
            hv["soc_max_percent"] = round2(st.socMaxPercent);
            hv["soc_min_percent"] = round2(st.socMinPercent);
        }

        if (st.hasHvFan) {
            hv["cooling_fan_voltage_v"] = round2(st.hvFanVoltageV);
            hv["cooling_fan_raw_21_8E"] = st.hvFanRaw;
        }
    }

    if (st.hasBatteryTemps) {
        JsonObject bt = out["hv_battery_temperatures_c"].to<JsonObject>();
        bt["intake_air"] = round2(st.batteryIntakeTempC);
        bt["sensor_1"] = round2(st.batteryTempsC[0]);
        bt["sensor_2"] = round2(st.batteryTempsC[1]);
        bt["sensor_3"] = round2(st.batteryTempsC[2]);
    }

    if (st.hasInverterTemp) {
        JsonObject inv = out["inverter_temperatures_c"].to<JsonObject>();
        if (st.hasMg1InverterTemp) {
            inv["mg1_inverter"] = round2(st.inverterMg1TempC);
        }
        if (st.hasMg2InverterTemp) {
            inv["mg2_inverter"] = round2(st.inverterMg2TempC);
        }
        if (st.hasConverterTemp) {
            inv["boost_converter"] = round2(st.inverterConverterTempC);
        }
    }

    if (st.hasBoostVoltages) {
        JsonObject bv = out["boost_converter_voltages_v"].to<JsonObject>();
        bv["vl_input_v"] = round2(st.boostVoltageVlV);
        bv["vh_output_v"] = round2(st.boostVoltageVhV);
    }

    if (st.hasMg1Motor || st.hasMg2Motor) {
        JsonObject mot = out["motors"].to<JsonObject>();
        if (st.hasMg1Motor) {
            mot["mg1_temp_c"] = round2(st.mg1MotorTempC);
            mot["mg1_rpm"] = st.mg1Rpm;
        }
        if (st.hasMg2Motor) {
            mot["mg2_temp_c"] = round2(st.mg2MotorTempC);
            mot["mg2_rpm"] = st.mg2Rpm;
        }
    }

    if (st.hasAux12V) {
        out["aux_12v_battery_v"] = round2(st.auxBattery12V);
    }

    if (st.hasFuelLevel || st.hasOutsideTemp) {
        JsonObject veh = out["vehicle_body"].to<JsonObject>();
        if (st.hasFuelLevel) {
            veh["fuel_level_l"] = round2(st.fuelLevelL);
        }
        if (st.hasOutsideTemp) {
            veh["outside_temp_c"] = round2(st.outsideTempC);
        }
    }

    if (includeRaw) {
        out["isotp_frames_received"] = st.totalIsoTpFrames;
    }

    return true;
}

bool McpServer::toolReadObdPid(JsonObjectConst args, JsonDocument& out) {
    uint32_t pidVal = 0;
    if (!parseUintOrHex(args["pid"], pidVal) || pidVal > 0xFFUL) {
        out["ok"] = false;
        out["error"] = "Invalid 'pid': expected hex string (e.g. '0x0C' or '0D') or integer 0..255";
        return false;
    }

    uint32_t txId = 0x7DFUL;
    if (!args["tx_id"].isNull()) {
        if (!parseUintOrHex(args["tx_id"], txId) || txId > 0x7FFUL) {
            out["ok"] = false;
            out["error"] = "Invalid 'tx_id': expected 11-bit CAN ID (e.g. '0x7DF', '0x7E0', '0x7E2')";
            return false;
        }
    }

    const ObdPidReading r = obd_.readMode01Pid(static_cast<uint8_t>(pidVal), txId);

    char pidHex[8];
    char txHex[8];
    char rxHex[8];
    std::snprintf(pidHex, sizeof(pidHex), "0x%02X", static_cast<unsigned>(r.pid));
    std::snprintf(txHex, sizeof(txHex), "0x%03lX", static_cast<unsigned long>(r.txId));
    std::snprintf(rxHex, sizeof(rxHex), "0x%03lX", static_cast<unsigned long>(r.rxId));

    out["ok"] = r.ok;
    out["simulation_mode"] = can_.isSimulationMode();
    out["tx_id"] = txHex;
    out["pid"] = pidHex;

    if (!r.ok) {
        out["blocked_by_safety"] = r.blockedBySafety;
        out["error"] = r.error;
        return false;
    }

    out["rx_id"] = rxHex;
    out["name"] = r.name;
    if (r.hasNumericValue) {
        out["value"] = round3(r.value);
    }
    out["unit"] = r.unit;
    out["raw_hex"] = ObdProtocol::bytesToHex(r.rawBytes);
    out["frames_received"] = r.framesReceived;
    return true;
}

bool McpServer::toolReadDtcs(JsonDocument& out) {
    const DtcScanResult res = obd_.readDtcs();

    out["ok"] = res.ok;
    out["simulation_mode"] = can_.isSimulationMode();
    out["ecus_responded"] = res.ecusResponded;

    auto writeList = [](JsonArray arr, const std::vector<DtcEntry>& list) {
        for (const auto& d : list) {
            JsonObject item = arr.add<JsonObject>();
            item["code"] = d.code;
            item["category"] = d.category;
            item["ecu"] = d.ecuName;
            char rxBuf[8];
            std::snprintf(rxBuf, sizeof(rxBuf), "0x%03lX", static_cast<unsigned long>(d.rxCanId));
            item["rx_id"] = rxBuf;
        }
    };

    writeList(out["active_dtcs"].to<JsonArray>(), res.activeDtcs);
    writeList(out["pending_dtcs"].to<JsonArray>(), res.pendingDtcs);
    writeList(out["history_dtcs"].to<JsonArray>(), res.historyDtcs);
    out["active_count"] = res.activeDtcs.size();
    out["pending_count"] = res.pendingDtcs.size();
    out["history_count"] = res.historyDtcs.size();

    JsonArray ecuArr = out["ecu_statuses"].to<JsonArray>();
    for (const auto& es : res.ecuStatuses) {
        JsonObject eObj = ecuArr.add<JsonObject>();
        eObj["ecu"] = es.ecuName;
        char txBuf[8];
        std::snprintf(txBuf, sizeof(txBuf), "0x%03lX", static_cast<unsigned long>(es.txCanId));
        eObj["tx_id"] = txBuf;
        eObj["responded"] = es.responded;
        eObj["protocol"] = es.protocol;
        eObj["dtc_count"] = es.dtcCount;
        if (es.rawHex.length() > 0) {
            eObj["raw_hex"] = es.rawHex;
        }
    }

    if (!res.ok) {
        out["error"] = res.error;
        return false;
    }
    return true;
}

bool McpServer::toolQueryIsoTpReadOnly(JsonObjectConst args, JsonDocument& out) {
    uint32_t txId = 0;
    if (!parseUintOrHex(args["tx_id"], txId) || txId > 0x7FFUL) {
        out["ok"] = false;
        out["error"] = "Invalid 'tx_id': expected whitelisted 11-bit hex CAN ID (e.g. '0x7E2')";
        return false;
    }

    const char* payloadHexRaw = args["payload_hex"] | "";
    std::vector<uint8_t> reqBytes;
    if (!ObdProtocol::parseHexBytes(String(payloadHexRaw), reqBytes) || reqBytes.empty()) {
        out["ok"] = false;
        out["error"] = "Invalid 'payload_hex': expected hex bytes such as '21 81' or '09 02'";
        return false;
    }

    uint32_t rxId = 0;
    if (!args["rx_id"].isNull()) {
        if (!parseUintOrHex(args["rx_id"], rxId) || rxId > 0x7FFUL) {
            out["ok"] = false;
            out["error"] = "Invalid 'rx_id': expected 11-bit CAN ID in hex";
            return false;
        }
    }

    uint32_t timeoutMs = kIsoTpDefaultTimeoutMs;
    if (args["timeout_ms"].is<uint32_t>()) {
        timeoutMs = args["timeout_ms"].as<uint32_t>();
        if (timeoutMs < 50UL) timeoutMs = 50UL;
        if (timeoutMs > 3000UL) timeoutMs = 3000UL;
    }

    int16_t extAddr = -1;
    if (!args["ext_addr"].isNull()) {
        uint32_t extVal = 0;
        if (!parseUintOrHex(args["ext_addr"], extVal) || extVal > 0xFFUL) {
            out["ok"] = false;
            out["error"] = "Invalid 'ext_addr': expected single hex byte (e.g. '0x2A' or '0x40')";
            return false;
        }
        extAddr = static_cast<int16_t>(extVal);
    }

    // Defense-in-depth: even while Stage 2 WRITE_ARMED is active, query_isotp_readonly
    // MUST NEVER transmit non-read service IDs (writes must use dedicated Stage 2 tools).
    if (safety_.currentMode() == SecurityMode::WRITE_ARMED &&
        !SafetyPolicy::isAllowedReadService(reqBytes[0])) {
        char txHexBlock[8];
        std::snprintf(txHexBlock, sizeof(txHexBlock), "0x%03lX", static_cast<unsigned long>(txId));
        out["ok"] = false;
        out["simulation_mode"] = can_.isSimulationMode();
        out["security_mode"] = safety_.currentModeName();
        out["tx_id"] = txHexBlock;
        out["request_hex"] = ObdProtocol::bytesToHex(reqBytes);
        out["blocked_by_safety"] = true;
        out["error"] = "query_isotp_readonly only allows Read-Only SIDs; use dedicated Stage 2 tools for writes";
        return false;
    }

    const IsoTpResponse resp = obd_.queryIsoTpReadOnly(txId, rxId, reqBytes, timeoutMs, extAddr);

    char txHex[8];
    char rxHex[8];
    std::snprintf(txHex, sizeof(txHex), "0x%03lX", static_cast<unsigned long>(txId));
    std::snprintf(rxHex, sizeof(rxHex), "0x%03lX", static_cast<unsigned long>(resp.rxCanId));

    out["ok"] = resp.ok;
    out["simulation_mode"] = can_.isSimulationMode();
    out["security_mode"] = safety_.currentModeName();
    out["tx_id"] = txHex;
    out["request_hex"] = ObdProtocol::bytesToHex(reqBytes);

    if (resp.blockedBySafety) {
        out["blocked_by_safety"] = true;
        out["error"] = resp.error;
        return false;
    }

    if (!resp.ok) {
        out["timed_out"] = resp.timedOut;
        out["negative_response"] = resp.negativeResponse;
        if (resp.negativeResponse) {
            char nrcHex[8];
            std::snprintf(nrcHex, sizeof(nrcHex), "0x%02X", resp.nrc);
            out["nrc"] = nrcHex;
            out["rx_id"] = rxHex;
            out["response_hex"] = ObdProtocol::bytesToHex(resp.payload);
        }
        out["error"] = resp.error;
        return false;
    }

    out["rx_id"] = rxHex;
    out["frames_received"] = resp.framesReceived;
    out["response_length"] = resp.payload.size();
    out["response_hex"] = ObdProtocol::bytesToHex(resp.payload);
    return true;
}

void McpServer::populateWriteActionJson(const WriteActionResult& r, JsonDocument& out) {
    char txHex[8];
    char rxHex[8];
    std::snprintf(txHex, sizeof(txHex), "0x%03lX", static_cast<unsigned long>(r.txId));
    std::snprintf(rxHex, sizeof(rxHex), "0x%03lX", static_cast<unsigned long>(r.rxId));

    out["ok"] = r.ok;
    out["simulation_mode"] = can_.isSimulationMode();
    out["security_mode"] = safety_.currentModeName();
    out["remaining_arm_sec"] = writeMgr_.remainingArmSeconds();
    out["tx_id"] = txHex;
    out["request_hex"] = ObdProtocol::bytesToHex(r.requestBytes);

    if (r.blockedBySafety) {
        out["blocked_by_safety"] = true;
        out["error"] = r.error;
        return;
    }

    if (!r.ok) {
        out["timed_out"] = r.timedOut;
        out["negative_response"] = r.negativeResponse;
        if (r.negativeResponse) {
            char nrcHex[8];
            std::snprintf(nrcHex, sizeof(nrcHex), "0x%02X", r.nrc);
            out["nrc"] = nrcHex;
            out["rx_id"] = rxHex;
            out["response_hex"] = ObdProtocol::bytesToHex(r.responseBytes);
        }
        out["error"] = r.error;
        return;
    }

    out["rx_id"] = rxHex;
    out["response_hex"] = ObdProtocol::bytesToHex(r.responseBytes);
}

bool McpServer::toolArmWriteMode(JsonObjectConst args, JsonDocument& out) {
    const char* reasonRaw = args["reason"] | "";
    uint32_t timeoutSec = kWriteArmDefaultSec;
    if (args["timeout_sec"].is<uint32_t>()) {
        timeoutSec = args["timeout_sec"].as<uint32_t>();
    }

    const ArmWriteResult res = writeMgr_.armWriteMode(String(reasonRaw), timeoutSec);
    out["ok"] = res.armed;
    out["armed"] = res.armed;
    out["security_mode"] = safety_.currentModeName();
    out["timeout_sec"] = res.timeoutSec;
    out["remaining_arm_sec"] = writeMgr_.remainingArmSeconds();
    out["simulation_mode"] = can_.isSimulationMode();
    out["speed_check_ok"] = writeMgr_.lastSpeedCheckOk();
    if (writeMgr_.lastSpeedCheckOk()) {
        out["verified_speed_kmh"] = writeMgr_.lastVerifiedSpeedKmh();
    }
    out["message"] = res.message;
    return res.armed;
}

bool McpServer::toolDisarmWriteMode(JsonDocument& out) {
    writeMgr_.disarm();
    out["ok"] = true;
    out["armed"] = false;
    out["security_mode"] = safety_.currentModeName();
    out["remaining_arm_sec"] = 0;
    out["message"] = "Adapter returned to strict READ_ONLY mode.";
    return true;
}

bool McpServer::toolClearDtcs(JsonObjectConst args, JsonDocument& out) {
    const bool confirmed = args["confirm"] | false;
    if (!confirmed) {
        out["ok"] = false;
        out["security_mode"] = safety_.currentModeName();
        out["error"] = "Explicit confirm=true is required to execute Mode 0x04 DTC clear";
        return false;
    }

    uint32_t txId = 0x7DFUL;
    if (!args["tx_id"].isNull()) {
        if (!parseUintOrHex(args["tx_id"], txId) || txId > 0x7FFUL) {
            out["ok"] = false;
            out["error"] = "Invalid 'tx_id': expected '0x7DF', '0x7E0', or '0x7E2'";
            return false;
        }
    }

    const WriteActionResult r = obd_.clearDtcs(txId);
    populateWriteActionJson(r, out);
    if (r.ok) {
        out["note"] = "Mode 0x04 accepted (0x44). Readiness monitors will reset until next drive cycle.";
    }
    return r.ok;
}

bool McpServer::toolSetHvBatteryFan(JsonObjectConst args, JsonDocument& out) {
    uint32_t speedStep = 99;
    if (!parseUintOrHex(args["speed_step"], speedStep) || speedStep > 6UL) {
        out["ok"] = false;
        out["error"] = "Invalid 'speed_step': expected integer 0..6 (0=OFF/Auto, 6=Max)";
        return false;
    }

    const WriteActionResult r = obd_.setHvBatteryFan(static_cast<uint8_t>(speedStep));
    populateWriteActionJson(r, out);
    out["requested_speed_step"] = speedStep;
    if (r.hasReadbackValue) {
        out["hv_fan_raw_21_8E"] = r.readbackValue;
        out["hv_fan_voltage_v"] = round2((static_cast<float>(r.readbackValue) * 20.0f) / 255.0f);
    }
    if (r.ok) {
        out["note"] = (speedStep == 0)
                          ? "HV fan control returned to automatic ECU regulation."
                          : "HV fan override active briefly; Toyota HV ECU auto-reverts if not refreshed.";
    }
    return r.ok;
}

bool McpServer::toolCalibrateAbsZeroPoint(JsonObjectConst args, JsonDocument& out) {
    const char* action = args["action"] | "";
    out["ecu"] = "ABS / VSC Skid Control ECU (0x7B0 -> 0x7B8)";
    out["simulation_mode"] = can_.isSimulationMode();
    out["security_mode"] = safety_.currentModeName();

    if (std::strcmp(action, "status") == 0) {
        const AbsSensorSnapshot snap = obd_.readAbsSensors();
        out["ok"] = snap.ok;
        out["action"] = "status";
        if (!snap.ok) {
            out["error"] = snap.error;
            return false;
        }
        if (snap.hasWheelSpeeds) {
            JsonArray ws = out["wheel_speeds_kmh"].to<JsonArray>();
            for (int i = 0; i < 4; ++i) {
                ws.add(snap.wheelSpeedsRaw[i]);
            }
            out["pid_21_03_hex"] = snap.pid03Hex;
        }
        if (snap.hasSteeringYaw) {
            out["steering_angle_deg"] = round2(snap.steeringAngleDeg);
            out["yaw_rate_dps"] = snap.yawRateDps;
        }
        if (snap.hasBrakeSensors) {
            JsonObject brk = out["brake_system"].to<JsonObject>();
            brk["pedal_stroke_1_v"] = round2(snap.brakeStroke1V);
            brk["pedal_stroke_2_v"] = round2(snap.brakeStroke2V);
            brk["stroke_sum_v"] = round2(snap.brakeStroke1V + snap.brakeStroke2V);
            brk["accumulator_v"] = round2(snap.brakeAccumulatorV);
            brk["master_cylinder_v"] = round2(snap.brakeMasterCylV);
            out["pid_21_04_hex"] = snap.pid04Hex;
        }
        if (snap.pid06Hex.length() > 0) {
            out["pid_21_06_yaw_g_hex"] = snap.pid06Hex;
        }
        if (snap.pid47Hex.length() > 0) {
            out["pid_21_47_steering_yaw_hex"] = snap.pid47Hex;
        }
        return true;
    }

    if (std::strcmp(action, "start_calibration") == 0) {
        const bool confirmed = args["confirm"] | false;
        if (!confirmed) {
            out["ok"] = false;
            out["action"] = "start_calibration";
            out["error"] = "Explicit confirm=true is required for ABS zero-point calibration (ensure flat ground, Park P, steering centered)";
            return false;
        }

        uint32_t routineId = 0x01UL;
        if (!args["routine_id"].isNull()) {
            if (!parseUintOrHex(args["routine_id"], routineId) || routineId > 0xFFUL) {
                out["ok"] = false;
                out["error"] = "Invalid 'routine_id': expected hex byte (e.g. '0x01' or '0x1F')";
                return false;
            }
        }

        const WriteActionResult r = obd_.calibrateAbsZeroPoint(static_cast<uint8_t>(routineId));
        populateWriteActionJson(r, out);
        out["action"] = "start_calibration";
        return r.ok;
    }

    out["ok"] = false;
    out["error"] = "Invalid 'action': expected 'status' or 'start_calibration'";
    return false;
}

}  // namespace obd_mcp
