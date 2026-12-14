#pragma once

#include <Arduino.h>
#include <WebServer.h>

#include "can/CanDriver.h"
#include "safety/WriteManager.h"

namespace obd_mcp {

// =============================================================================
// OtaManager — Password-Protected Wi-Fi HTTP Firmware Updater (POST /ota)
//
// Safety Guarantees:
//   1. Requires OTA password via HTTP header `X-OTA-Password` (or `password` query
//      param for browser uploads). Password comes from `OTA_PASSWORD` in local
//      `include/secrets.h`, falling back to `kFallbackApPassword` if unset.
//   2. Immediately disarms WriteManager back to READ_ONLY when upload begins.
//   3. Refuses OTA on live CAN bus if PID 0x0D responds with vehicle speed > 0 km/h
//      (still permits OTA when parked at 0 km/h, ignition OFF, or simulator mode).
//   4. Uses ESP32 dual-OTA flash slots via <Update.h> with full MD5/write checks.
// =============================================================================
class OtaManager {
public:
    OtaManager(CanDriver& can, WriteManager& writeMgr);

    void registerRoutes(WebServer& server);

    static const char* configuredPassword();

private:
    bool checkAuth(WebServer& server) const;
    void handleUploadChunk(WebServer& server);
    void handleUploadComplete(WebServer& server);

    CanDriver& can_;
    WriteManager& writeMgr_;

    bool authorized_ = false;
    bool updateStarted_ = false;
    bool updateSucceeded_ = false;
    bool failed_ = false;
    uint16_t httpStatus_ = 400;
    size_t bytesWritten_ = 0;
    String errorMsg_;
};

}  // namespace obd_mcp
