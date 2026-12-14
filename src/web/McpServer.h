#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <WebServer.h>

#include "can/CanDriver.h"
#include "config.h"
#include "net/WifiManager.h"
#include "obd/ObdProtocol.h"
#include "safety/SafetyPolicy.h"
#include "safety/WriteManager.h"

namespace obd_mcp {

enum class JsonRpcOutcome : uint8_t {
    RESPONSE = 0,      // Valid JSON-RPC response payload in outResponseJson (HTTP 200 / Serial)
    NOTIFICATION = 1,  // Notification without `id` (HTTP 202 Accepted / silent on stdio)
    BAD_REQUEST = 2    // Parse or framing error in outResponseJson (HTTP 400 / Serial)
};

enum class ActiveTransport : uint8_t {
    USB_SERIAL_MCP = 0,
    WIFI_HTTP_MCP = 1
};

// =============================================================================
// McpServer — Native Model Context Protocol Server (JSON-RPC 2.0)
//
// Shared engine supporting BOTH transports without duplicating logic:
//   - Streamable HTTP (POST /mcp) when running over Wi-Fi
//   - Line-delimited JSON-RPC 2.0 (NDJSON / stdio) via UsbMcpTransport over USB-C
//
// Methods: initialize, ping, tools/list, tools/call, notifications (HTTP 202)
// Stage 1 Read-Only Tools (1..6) + Stage 2 Guarded Service Tools (7..11):
//   1. get_adapter_status
//   2. set_simulation_mode
//   3. get_yaris_hybrid_status
//   4. read_obd_pid
//   5. read_dtcs
//   6. query_isotp_readonly
//   7. arm_write_mode
//   8. disarm_write_mode
//   9. clear_dtcs
//  10. set_hv_battery_fan
//  11. calibrate_abs_zero_point
// =============================================================================
class McpServer {
public:
    McpServer(CanDriver& can,
              ObdProtocol& obd,
              SafetyPolicy& safety,
              WriteManager& writeMgr,
              WifiManager& wifi);

    void registerRoutes(WebServer& server);

    void setActiveTransport(ActiveTransport transport, bool usbHostConnected);
    ActiveTransport activeTransport() const { return activeTransport_; }
    static const char* transportName(ActiveTransport transport);
    static const char* policyName(TransportPolicy policy);

    // Transport-agnostic JSON-RPC 2.0 dispatcher (used by both HTTP and USB-Serial)
    JsonRpcOutcome processJsonRpc(const String& requestBody, String& outResponseJson);

    // Convenience helper for Serial Monitor `status` shortcut
    void buildAdapterStatusJson(String& outJson, bool pretty = false);

private:
    void sendCorsHeaders(WebServer& server);
    void handleMcpPost(WebServer& server);
    void handleMcpOptions(WebServer& server);
    void handleMcpGet(WebServer& server);
    void handleMcpDelete(WebServer& server);

    static void buildJsonRpcError(JsonVariantConst id,
                                  int code,
                                  const char* message,
                                  String& outJson);

    void handleInitialize(JsonObjectConst params, JsonObject result);
    void handleToolsList(JsonObject result);
    bool handleToolsCall(JsonObjectConst params,
                         JsonObject result,
                         int& rpcErrCode,
                         String& rpcErrMsg);

    // Individual MCP tool implementations
    bool toolGetAdapterStatus(JsonDocument& outPayload);
    bool toolSetSimulationMode(JsonObjectConst args, JsonDocument& outPayload);
    bool toolGetYarisHybridStatus(JsonObjectConst args, JsonDocument& outPayload);
    bool toolReadObdPid(JsonObjectConst args, JsonDocument& outPayload);
    bool toolReadDtcs(JsonDocument& outPayload);
    bool toolQueryIsoTpReadOnly(JsonObjectConst args, JsonDocument& outPayload);
    bool toolArmWriteMode(JsonObjectConst args, JsonDocument& outPayload);
    bool toolDisarmWriteMode(JsonDocument& outPayload);
    bool toolClearDtcs(JsonObjectConst args, JsonDocument& outPayload);
    bool toolSetHvBatteryFan(JsonObjectConst args, JsonDocument& outPayload);
    bool toolCalibrateAbsZeroPoint(JsonObjectConst args, JsonDocument& outPayload);

    void populateWriteActionJson(const WriteActionResult& r, JsonDocument& out);

    static bool parseUintOrHex(JsonVariantConst val, uint32_t& out);
    static double round2(float v);
    static double round3(float v);

    CanDriver& can_;
    ObdProtocol& obd_;
    SafetyPolicy& safety_;
    WriteManager& writeMgr_;
    WifiManager& wifi_;

    ActiveTransport activeTransport_ = ActiveTransport::WIFI_HTTP_MCP;
    bool usbHostConnected_ = false;
};

}  // namespace obd_mcp
