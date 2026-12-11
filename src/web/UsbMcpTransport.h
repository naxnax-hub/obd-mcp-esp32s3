#pragma once

#include <Arduino.h>

#include "config.h"
#include "web/McpServer.h"

namespace obd_mcp {

// =============================================================================
// UsbMcpTransport — Native MCP over USB-C Serial (Line-Delimited JSON-RPC 2.0)
//
// Protocol:
//   - Reads newline-terminated (`\n`) JSON-RPC 2.0 messages from USB Serial.
//   - Dispatches them through the exact same McpServer::processJsonRpc() engine
//     as POST /mcp, writing compact single-line JSON responses terminated by `\n`.
//   - Notifications without `id` produce no output (per MCP stdio spec).
//   - Convenience for human Serial Monitor testing: typing `status` (plain text)
//     outputs a readable JSON status snapshot without affecting JSON-RPC clients.
// =============================================================================
class UsbMcpTransport {
public:
    explicit UsbMcpTransport(McpServer& mcp);

    void resetBuffer();
    void poll();

private:
    void handleLine(const String& rawLine);

    McpServer& mcp_;
    String rxBuffer_;
    bool overflowed_ = false;
};

}  // namespace obd_mcp
