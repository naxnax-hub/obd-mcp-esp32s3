#pragma once

#include <Arduino.h>
#include <WebServer.h>

#include "can/CanDriver.h"
#include "net/WifiManager.h"
#include "safety/SafetyPolicy.h"
#include "safety/WriteManager.h"

namespace obd_mcp {

// =============================================================================
// StatusPage — Lightweight Offline-Capable HTML Diagnostics Dashboard (GET /)
//              + JSON Snapshot (GET /api/status)
// =============================================================================
class StatusPage {
public:
    StatusPage(CanDriver& can,
               SafetyPolicy& safety,
               WriteManager& writeMgr,
               WifiManager& wifi);

    void registerRoutes(WebServer& server);

private:
    void handleRoot(WebServer& server);
    void handleJsonStatus(WebServer& server);
    static String htmlEscape(const String& in);

    CanDriver& can_;
    SafetyPolicy& safety_;
    WriteManager& writeMgr_;
    WifiManager& wifi_;
};

}  // namespace obd_mcp
