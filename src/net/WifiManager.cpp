#include "WifiManager.h"

#include <cstring>

#include "config.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.h.example"
#endif
#include "util/Logger.h"

namespace obd_mcp {

bool WifiManager::startStaMode() {
    const String ssid = WIFI_STA_SSID;
    const String pass = WIFI_STA_PASSWORD;

    if (ssid.length() == 0) {
        logln("[WIFI] WIFI_STA_SSID is empty -> skipping STA, starting fallback AP");
        return false;
    }

    if (ssid == "YOUR_HOTSPOT_SSID") {
        logln("[WIFI] Notice: WIFI_STA_SSID still uses template placeholder in include/secrets.h");
    }

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);  // Keep mDNS (obd-mcp.local) and HTTP MCP latency consistently crisp
    WiFi.setHostname(kMdnsHostname);
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid.c_str(), pass.c_str());

    logf("[WIFI] Connecting to STA SSID '%s' (timeout %lu ms)...",
         ssid.c_str(),
         static_cast<unsigned long>(kWifiStaTimeoutMs));

    const uint32_t startMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < kWifiStaTimeoutMs) {
        delay(250);
        logf(".");
    }
    logln("");

    if (WiFi.status() == WL_CONNECTED) {
        apMode_ = false;
        activeSsid_ = ssid;
        logf("[WIFI] Connected! IP=%s RSSI=%ld dBm\n",
             WiFi.localIP().toString().c_str(),
             static_cast<long>(WiFi.RSSI()));
        return true;
    }

    logln("[WIFI] STA connection timed out -> switching to fallback AP mode");
    WiFi.disconnect(true, false);
    delay(100);
    return false;
}

void WifiManager::startFallbackApMode() {
    WiFi.mode(WIFI_AP);
    const IPAddress apIp(192, 168, 4, 1);
    const IPAddress apGw(192, 168, 4, 1);
    const IPAddress apSubnet(255, 255, 255, 0);
    WiFi.softAPConfig(apIp, apGw, apSubnet);

    const bool started = (std::strlen(kFallbackApPassword) >= 8)
                             ? WiFi.softAP(kFallbackApSsid, kFallbackApPassword)
                             : WiFi.softAP(kFallbackApSsid);

    apMode_ = true;
    activeSsid_ = kFallbackApSsid;

    if (started) {
        logf("[WIFI] Fallback AP started: SSID='%s', Password='%s', IP=%s\n",
             kFallbackApSsid,
             kFallbackApPassword,
             WiFi.softAPIP().toString().c_str());
    } else {
        logln("[WIFI] ERROR: Failed to start fallback SoftAP");
    }
}

void WifiManager::startMdns() {
    if (MDNS.begin(kMdnsHostname)) {
        MDNS.addService("http", "tcp", kHttpServerPort);
        mdnsRunning_ = true;
        logf("[MDNS] Responder started: http://%s.local (MCP: http://%s.local/mcp)\n",
             kMdnsHostname,
             kMdnsHostname);
    } else {
        mdnsRunning_ = false;
        logln("[MDNS] Warning: Failed to start mDNS responder");
    }
}

void WifiManager::begin() {
    enabled_ = true;
    if (!startStaMode()) {
        startFallbackApMode();
    }
    startMdns();
}

void WifiManager::stop() {
    if (mdnsRunning_) {
        MDNS.end();
        mdnsRunning_ = false;
    }
    WiFi.softAPdisconnect(true);
    WiFi.disconnect(true, false);
    WiFi.mode(WIFI_OFF);
    enabled_ = false;
    apMode_ = false;
    activeSsid_ = "";
}

NetworkStatus WifiManager::status() const {
    NetworkStatus st;
    st.wifiEnabled = enabled_;
    st.apMode = apMode_;
    st.mdnsRunning = mdnsRunning_;
    st.ssid = activeSsid_;
    st.mdnsUrl = String("http://") + kMdnsHostname + ".local";

    if (!enabled_) {
        st.connected = false;
        st.modeName = "WIFI_OFF";
        st.ipAddress = "0.0.0.0";
        st.rssi = 0;
        return st;
    }

    if (apMode_) {
        st.connected = true;
        st.modeName = "AP_FALLBACK";
        st.ipAddress = WiFi.softAPIP().toString();
        st.rssi = 0;
    } else if (WiFi.status() == WL_CONNECTED) {
        st.connected = true;
        st.modeName = "WIFI_STA";
        st.ipAddress = WiFi.localIP().toString();
        st.rssi = WiFi.RSSI();
    } else {
        st.connected = false;
        st.modeName = "STA_RECONNECTING";
        st.ipAddress = "0.0.0.0";
        st.rssi = 0;
    }
    return st;
}

}  // namespace obd_mcp
