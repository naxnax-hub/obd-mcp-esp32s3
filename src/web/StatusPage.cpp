#include "StatusPage.h"

#include <ArduinoJson.h>
#include <cstdio>

#include "config.h"

namespace obd_mcp {

StatusPage::StatusPage(CanDriver& can,
                       SafetyPolicy& safety,
                       WriteManager& writeMgr,
                       WifiManager& wifi)
    : can_(can), safety_(safety), writeMgr_(writeMgr), wifi_(wifi) {}

void StatusPage::registerRoutes(WebServer& server) {
    server.on("/", HTTP_GET, [this, &server]() { handleRoot(server); });
    server.on("/api/status", HTTP_GET, [this, &server]() { handleJsonStatus(server); });
}

String StatusPage::htmlEscape(const String& in) {
    String out;
    out.reserve(in.length() + 16);
    for (size_t i = 0; i < in.length(); ++i) {
        switch (in[i]) {
            case '&':  out += "&amp;";  break;
            case '<':  out += "&lt;";   break;
            case '>':  out += "&gt;";   break;
            case '"':  out += "&quot;"; break;
            case '\'': out += "&#39;";  break;
            default:   out += in[i];    break;
        }
    }
    return out;
}

void StatusPage::handleJsonStatus(WebServer& server) {
    can_.refreshErrorCounters();
    const CanDiagnostics& diag = can_.diagnostics();
    const NetworkStatus net = wifi_.status();

    JsonDocument doc;
    doc["firmware"] = kFirmwareName;
    doc["version"] = kFirmwareVersion;
    doc["active_transport"] = "WIFI_HTTP_MCP";
    doc["security_mode"] = safety_.currentModeName();
    doc["write_armed"] = writeMgr_.isWriteArmed();
    doc["remaining_arm_sec"] = writeMgr_.remainingArmSeconds();
    doc["stage2_writes_compiled"] = writeMgr_.isWriteFeatureCompiled();
    doc["data_source"] = can_.isSimulationMode() ? "SIMULATOR" : "LIVE_CAN_BUS";
    doc["simulation_mode"] = can_.isSimulationMode();
    doc["spi_ok"] = diag.spiOk;
    doc["crystal_mhz"] = diag.measuredClockMHz;
    doc["crystal_detected"] = CanDriver::crystalLabel(diag.detectedCrystal);
    doc["can_initialized"] = diag.canInitialized;
    doc["can_status"] = diag.initStatusText;
    doc["ip_address"] = net.ipAddress;
    doc["mdns_url"] = net.mdnsUrl;
    doc["mcp_endpoint"] = net.mdnsUrl + "/mcp";
    doc["ota_endpoint"] = net.mdnsUrl + kOtaEndpointPath;

    String json;
    serializeJson(doc, json);
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json; charset=utf-8", json);
}

void StatusPage::handleRoot(WebServer& server) {
    can_.refreshErrorCounters();
    const CanDiagnostics& diag = can_.diagnostics();
    const NetworkStatus net = wifi_.status();

    char oscBuf[16];
    char devBuf[16];
    char errBuf[16];
    std::snprintf(oscBuf, sizeof(oscBuf), "0x%08lX", static_cast<unsigned long>(diag.oscRegister));
    std::snprintf(devBuf, sizeof(devBuf), "0x%08lX", static_cast<unsigned long>(diag.devIdRegister));
    std::snprintf(errBuf, sizeof(errBuf), "0x%08lX", static_cast<unsigned long>(diag.acanErrorCode));

    const String spiBadge = diag.spiOk
                                ? "<span class='badge ok'>SPI OK</span>"
                                : "<span class='badge err'>SPI ERROR</span>";
    const String canBadge = diag.canInitialized
                                ? "<span class='badge ok'>READY</span>"
                                : "<span class='badge warn'>NOT READY</span>";
    const String secBadge = (safety_.currentMode() == SecurityMode::READ_ONLY)
                                ? "<span class='badge ok'>READ_ONLY</span>"
                                : "<span class='badge warn'>WRITE_ARMED</span>";
    const String srcBadge = can_.isSimulationMode()
                                ? "<span class='badge info'>SIMULATOR (Yaris Hybrid)</span>"
                                : "<span class='badge warn'>LIVE CAN BUS</span>";

    String html;
    html.reserve(3600);
    html += "<!DOCTYPE html><html lang='ru'><head><meta charset='utf-8'>";
    html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
    html += "<title>OBD-MCP Adapter Status</title><style>";
    html += "body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:20px;}";
    html += ".wrap{max-width:760px;margin:0 auto;}";
    html += "h1{font-size:1.35rem;margin:0 0 6px;}";
    html += ".sub{color:#94a3b8;font-size:.9rem;margin-bottom:18px;}";
    html += ".card{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:14px 16px;margin-bottom:14px;}";
    html += ".card h2{font-size:1rem;margin:0 0 10px;color:#38bdf8;}";
    html += "table{width:100%;border-collapse:collapse;font-size:.92rem;}";
    html += "td{padding:6px 4px;border-bottom:1px solid #293548;vertical-align:top;}";
    html += "td:first-child{color:#94a3b8;width:44%;}";
    html += "tr:last-child td{border-bottom:none;}";
    html += "code{background:#0f172a;padding:2px 6px;border-radius:4px;color:#f8fafc;font-size:.86rem;}";
    html += ".badge{display:inline-block;padding:2px 8px;border-radius:999px;font-weight:600;font-size:.78rem;}";
    html += ".ok{background:#064e3b;color:#6ee7b7;}.warn{background:#78350f;color:#fcd34d;}";
    html += ".err{background:#7f1d1d;color:#fca5a5;}.info{background:#1e3a8a;color:#93c5fd;}";
    html += ".btn{display:inline-block;background:#0284c7;color:#fff;text-decoration:none;padding:8px 14px;border-radius:6px;font-size:.88rem;margin-right:8px;}";
    html += "</style></head><body><div class='wrap'>";

    html += "<h1>OBD-MCP Diagnostic Adapter</h1><div class='sub'>";
    html += htmlEscape(kDeviceModel);
    html += " &middot; ";
    html += htmlEscape(kFirmwareVersion);
    html += " &middot; Uptime: ";
    html += String(millis() / 1000UL);
    html += " s</div>";

    // Card 1: Hardware & MCP2518FD
    html += "<div class='card'><h2>MCP2518FD &amp; SPI Diagnostics</h2><table>";
    html += "<tr><td>SPI Status (OSC 0xE00)</td><td>";
    html += spiBadge;
    html += " <code>";
    html += oscBuf;
    html += "</code> (OSCRDY=";
    html += String(diag.oscReady ? 1 : 0);
    html += ")</td></tr>";

    html += "<tr><td>DEVID (0xE24)</td><td><code>";
    html += devBuf;
    html += "</code></td></tr>";

    html += "<tr><td>Measured Crystal (CiTBC 20 ms)</td><td><b>";
    html += String(diag.measuredClockMHz, 3);
    html += " MHz</b> &rarr; <code>";
    html += htmlEscape(CanDriver::crystalLabel(diag.detectedCrystal));
    html += "</code> (";
    html += String(diag.tbcDeltaTicks);
    html += " ticks / ";
    html += String(diag.measureWindowUs);
    html += " &mu;s)</td></tr>";

    html += "<tr><td>CAN Controller</td><td>";
    html += canBadge;
    html += " ";
    html += htmlEscape(diag.initStatusText);
    if (!diag.canInitialized && diag.acanErrorCode != 0) {
        html += " <code>";
        html += errBuf;
        html += "</code>";
    }
    html += "</td></tr>";

    html += "<tr><td>CAN Counters</td><td>TX: ";
    html += String(diag.txCount);
    html += " &middot; RX: ";
    html += String(diag.rxCount);
    html += " &middot; REC: ";
    html += String(diag.rec);
    html += " &middot; TEC: ";
    html += String(diag.tec);
    html += "</td></tr></table></div>";

    // Card 2: Security & Mode
    html += "<div class='card'><h2>Security &amp; Data Source</h2><table>";
    html += "<tr><td>Security Mode</td><td>";
    html += secBadge;
    html += "</td></tr>";

    html += "<tr><td>Data Source</td><td>";
    html += srcBadge;
    html += "</td></tr>";

    html += "<tr><td>Blocked TX Frames</td><td>";
    html += String(safety_.blockedCount());
    html += " (Last: ";
    html += htmlEscape(safety_.lastBlockReason());
    html += ")</td></tr>";

    html += "<tr><td>Stage 2 WriteManager</td><td>";
    if (!writeMgr_.isWriteFeatureCompiled()) {
        html += "Compiled OUT (Stage 1 strict READ_ONLY)";
    } else if (writeMgr_.isWriteArmed()) {
        html += "<span class='badge warn'>WRITE_ARMED</span> (";
        html += String(writeMgr_.remainingArmSeconds());
        html += " s left &middot; ";
        html += htmlEscape(writeMgr_.lastArmReason());
        html += ")";
    } else {
        html += "<span class='badge ok'>Enabled (disarmed / READ_ONLY)</span>";
    }
    html += "</td></tr></table></div>";

    // Card 3: Network & MCP Endpoint
    html += "<div class='card'><h2>Network &amp; MCP Server</h2><table>";
    html += "<tr><td>Active Transport</td><td><span class='badge info'>WIFI_HTTP_MCP</span> (USB-C not connected)</td></tr>";
    html += "<tr><td>Wi-Fi Mode / SSID</td><td><code>";
    html += htmlEscape(net.modeName);
    html += "</code> / <code>";
    html += htmlEscape(net.ssid);
    html += "</code>";
    if (!net.apMode && net.connected) {
        html += " (";
        html += String(net.rssi);
        html += " dBm)";
    }
    html += "</td></tr>";

    html += "<tr><td>IP Address</td><td><code>";
    html += htmlEscape(net.ipAddress);
    html += "</code></td></tr>";

    html += "<tr><td>mDNS Endpoint</td><td><code>";
    html += htmlEscape(net.mdnsUrl);
    html += "/mcp</code> (";
    html += net.mdnsRunning ? "active" : "inactive";
    html += ")</td></tr>";

    html += "<tr><td>Direct MCP Endpoint</td><td><code>http://";
    html += htmlEscape(net.ipAddress);
    html += "/mcp</code> (POST, JSON-RPC 2.0 / MCP ";
    html += htmlEscape(kMcpProtocolVersion);
    html += ")</td></tr>";
    html += "<tr><td>Wi-Fi OTA Endpoint</td><td><code>POST ";
    html += htmlEscape(kOtaEndpointPath);
    html += "</code> (header <code>";
    html += htmlEscape(kOtaAuthHeaderName);
    html += "</code>)</td></tr></table></div>";

    // Card 4: Secure Wi-Fi OTA Upload Form
    html += "<div class='card'><h2>Wi-Fi OTA Firmware Update</h2>";
    html += "<form method='POST' action='/ota' enctype='multipart/form-data'>";
    html += "<input type='password' name='password' placeholder='OTA Password' required ";
    html += "style='padding:6px 8px;border-radius:6px;border:1px solid #475569;background:#0f172a;color:#e2e8f0;margin-right:8px;'>";
    html += "<input type='file' name='firmware' accept='.bin' required style='color:#cbd5e1;margin-right:8px;'>";
    html += "<button type='submit' class='btn' style='border:none;cursor:pointer;'>Upload .bin</button>";
    html += "</form></div>";

    html += "<a class='btn' href='/'>Refresh</a>";
    html += "<a class='btn' href='/api/status'>JSON Status</a>";
    html += "</div></body></html>";

    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "text/html; charset=utf-8", html);
}

}  // namespace obd_mcp
