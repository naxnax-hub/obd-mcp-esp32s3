#include "OtaManager.h"

#include <Update.h>
#include <cstring>

#include "config.h"
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#include "util/Logger.h"

namespace obd_mcp {

OtaManager::OtaManager(CanDriver& can, WriteManager& writeMgr)
    : can_(can), writeMgr_(writeMgr) {}

const char* OtaManager::configuredPassword() {
#if defined(OTA_PASSWORD)
    return OTA_PASSWORD;
#else
    return kFallbackApPassword;
#endif
}

bool OtaManager::checkAuth(WebServer& server) const {
    const char* expected = configuredPassword();
    if (expected == nullptr || std::strlen(expected) == 0) {
        return false;
    }
    if (server.hasHeader(kOtaAuthHeaderName) &&
        server.header(kOtaAuthHeaderName).equals(expected)) {
        return true;
    }
    if (server.hasArg("password") && server.arg("password").equals(expected)) {
        return true;
    }
    return false;
}

void OtaManager::registerRoutes(WebServer& server) {
    static const char* kCollectedHeaders[] = {kOtaAuthHeaderName};
    server.collectHeaders(kCollectedHeaders, 1);

    server.on(
        kOtaEndpointPath,
        HTTP_POST,
        [this, &server]() { handleUploadComplete(server); },
        [this, &server]() { handleUploadChunk(server); });
}

void OtaManager::handleUploadChunk(WebServer& server) {
    HTTPUpload& upload = server.upload();

    if (upload.status == UPLOAD_FILE_START) {
        authorized_ = false;
        updateStarted_ = false;
        updateSucceeded_ = false;
        failed_ = false;
        httpStatus_ = 200;
        bytesWritten_ = 0;
        errorMsg_ = "";

        // Safety #1: Immediately return adapter to READ_ONLY before flashing
        writeMgr_.disarm();

        // Safety #2: Verify OTA password
        if (!checkAuth(server)) {
            failed_ = true;
            httpStatus_ = 401;
            errorMsg_ = "Unauthorized: provide valid X-OTA-Password header or password query param";
            logln("[OTA] Rejected unauthorized upload attempt");
            return;
        }
        authorized_ = true;

        // Safety #3: Never flash while vehicle is moving (if live bus answers PID 0x0D > 0)
        if (!can_.isSimulationMode()) {
            uint8_t speedKmh = 0;
            if (writeMgr_.probeVehicleSpeed(speedKmh) && speedKmh > 0) {
                failed_ = true;
                httpStatus_ = 409;
                errorMsg_ = String("Refused OTA while vehicle is moving (PID 0x0D = ") +
                            speedKmh + " km/h)";
                logf("[OTA] %s\n", errorMsg_.c_str());
                return;
            }
        }

        logf("[OTA] Starting firmware upload: %s\n", upload.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
            failed_ = true;
            httpStatus_ = 500;
            errorMsg_ = String("Update.begin failed: ") + Update.errorString();
            logf("[OTA] %s\n", errorMsg_.c_str());
            return;
        }
        updateStarted_ = true;
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (!authorized_ || !updateStarted_ || failed_) {
            return;
        }
        const size_t written = Update.write(upload.buf, upload.currentSize);
        if (written != upload.currentSize) {
            failed_ = true;
            httpStatus_ = 500;
            errorMsg_ = String("Update.write failed: ") + Update.errorString();
            logf("[OTA] %s\n", errorMsg_.c_str());
            Update.abort();
            return;
        }
        bytesWritten_ += written;
    } else if (upload.status == UPLOAD_FILE_END) {
        if (!authorized_ || !updateStarted_ || failed_) {
            return;
        }
        if (bytesWritten_ == 0) {
            failed_ = true;
            httpStatus_ = 400;
            errorMsg_ = "Empty firmware upload";
            Update.abort();
            return;
        }
        if (!Update.end(true)) {
            failed_ = true;
            httpStatus_ = 500;
            errorMsg_ = String("Update.end failed: ") + Update.errorString();
            logf("[OTA] %s\n", errorMsg_.c_str());
            return;
        }
        updateSucceeded_ = true;
        logf("[OTA] Firmware verified (%u bytes). Rebooting...\n",
             static_cast<unsigned>(bytesWritten_));
    } else if (upload.status == UPLOAD_FILE_ABORTED) {
        if (updateStarted_) {
            Update.abort();
        }
        failed_ = true;
        httpStatus_ = 400;
        errorMsg_ = "OTA upload aborted by client";
        logln("[OTA] Upload aborted");
    }
}

void OtaManager::handleUploadComplete(WebServer& server) {
    server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Connection", "close");

    if (!authorized_ && !failed_) {
        // Request had no multipart file payload at all
        if (!checkAuth(server)) {
            server.send(401, "application/json; charset=utf-8",
                        "{\"ok\":false,\"error\":\"Unauthorized: missing X-OTA-Password\"}");
            return;
        }
        server.send(400, "application/json; charset=utf-8",
                    "{\"ok\":false,\"error\":\"Expected multipart/form-data file upload (field 'firmware')\"}");
        return;
    }

    if (failed_ || !updateSucceeded_) {
        String body = "{\"ok\":false,\"error\":\"";
        String escaped = errorMsg_;
        escaped.replace("\"", "'");
        body += escaped;
        body += "\"}";
        server.send(httpStatus_, "application/json; charset=utf-8", body);
        return;
    }

    String okBody = "{\"ok\":true,\"bytes\":";
    okBody += String(static_cast<unsigned long>(bytesWritten_));
    okBody += ",\"rebooting\":true}";
    server.send(200, "application/json; charset=utf-8", okBody);

    delay(400);
    ESP.restart();
}

}  // namespace obd_mcp
