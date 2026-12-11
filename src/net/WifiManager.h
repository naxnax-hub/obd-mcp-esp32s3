#pragma once

#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>

namespace obd_mcp {

struct NetworkStatus {
    bool wifiEnabled = false;
    bool connected = false;
    bool apMode = false;
    bool mdnsRunning = false;
    String modeName = "WIFI_OFF";
    String ssid;
    String ipAddress = "0.0.0.0";
    String mdnsUrl;
    int32_t rssi = 0;
};

// =============================================================================
// WifiManager — STA with 10 s timeout -> Automatic Fallback AP ("OBD-MCP") + mDNS
//               Supports full radio shutdown via stop() for USB-C-only mode.
// =============================================================================
class WifiManager {
public:
    WifiManager() = default;

    // Attempts WIFI_STA using WIFI_STA_SSID / WIFI_STA_PASSWORD for up to 10 s.
    // On failure, automatically starts SoftAP "OBD-MCP" at 192.168.4.1 + mDNS.
    void begin();

    // Cleanly stops mDNS and powers down the Wi-Fi radio (WIFI_OFF).
    void stop();

    bool isEnabled() const { return enabled_; }

    // Refreshes RSSI / live IP info for status reporting
    NetworkStatus status() const;

private:
    bool startStaMode();
    void startFallbackApMode();
    void startMdns();

    bool enabled_ = false;
    bool apMode_ = false;
    bool mdnsRunning_ = false;
    String activeSsid_;
};

}  // namespace obd_mcp
