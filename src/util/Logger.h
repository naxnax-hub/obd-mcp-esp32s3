#pragma once

#include <Arduino.h>

namespace obd_mcp {

// Controls whether human-readable diagnostic logs are printed to USB Serial.
// Automatically disabled while USB-C is serving raw MCP JSON-RPC (NDJSON) so
// debug text never corrupts JSON-RPC frames read by an MCP client.
void setSerialLoggingEnabled(bool enabled);
bool isSerialLoggingEnabled();

void logln(const char* msg = "");
void logf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

}  // namespace obd_mcp
