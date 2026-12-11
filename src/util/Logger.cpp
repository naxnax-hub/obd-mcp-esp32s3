#include "Logger.h"

#include <cstdarg>
#include <cstdio>

namespace obd_mcp {

namespace {
bool gSerialLoggingEnabled = false;
}

void setSerialLoggingEnabled(bool enabled) {
    gSerialLoggingEnabled = enabled;
}

bool isSerialLoggingEnabled() {
    return gSerialLoggingEnabled;
}

void logln(const char* msg) {
    if (!gSerialLoggingEnabled) {
        return;
    }
    Serial.println(msg);
}

void logf(const char* fmt, ...) {
    if (!gSerialLoggingEnabled) {
        return;
    }
    char buf[256];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    Serial.print(buf);
}

}  // namespace obd_mcp
