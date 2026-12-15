#include "UsbMcpTransport.h"

namespace obd_mcp {

UsbMcpTransport::UsbMcpTransport(McpServer& mcp)
    : mcp_(mcp) {
    rxBuffer_.reserve(512);
}

void UsbMcpTransport::resetBuffer() {
    rxBuffer_ = "";
    overflowed_ = false;
}

void UsbMcpTransport::poll() {
    while (Serial.available() > 0) {
        const int ch = Serial.read();
        if (ch < 0) {
            break;
        }
        const char c = static_cast<char>(ch);

        if (c == '\r') {
            continue;
        }

        if (c == '\n') {
            if (overflowed_) {
                Serial.println(
                    "{\"jsonrpc\":\"2.0\",\"id\":null,"
                    "\"error\":{\"code\":-32700,\"message\":\"Line exceeds buffer limit\"}}");
                overflowed_ = false;
                rxBuffer_ = "";
                continue;
            }
            if (rxBuffer_.length() > 0) {
                handleLine(rxBuffer_);
                rxBuffer_ = "";
            }
            continue;
        }

        if (overflowed_) {
            continue;
        }

        if (rxBuffer_.length() >= kUsbMcpMaxLineBytes) {
            overflowed_ = true;
            rxBuffer_ = "";
        } else {
            rxBuffer_ += c;
        }
    }
}

void UsbMcpTransport::handleLine(const String& rawLine) {
    String line = rawLine;
    line.trim();
    if (line.length() == 0) {
        return;
    }

    // Human bench-test shortcut in Serial Monitor (never sent by JSON-RPC MCP clients)
    if (line.equalsIgnoreCase("status")) {
        String statusJson;
        mcp_.buildAdapterStatusJson(statusJson, true);
        statusJson += '\n';
        Serial.write(reinterpret_cast<const uint8_t*>(statusJson.c_str()), statusJson.length());
        Serial.flush();
        return;
    }

    String responseJson;
    const JsonRpcOutcome outcome = mcp_.processJsonRpc(line, responseJson);
    if (outcome != JsonRpcOutcome::NOTIFICATION && responseJson.length() > 0) {
        // MCP stdio / NDJSON: strictly one compact JSON object per line, sent
        // in a single atomic HWCDC write + flush to prevent USB CDC truncation.
        responseJson += '\n';
        Serial.write(reinterpret_cast<const uint8_t*>(responseJson.c_str()), responseJson.length());
        Serial.flush();
    }
}

}  // namespace obd_mcp
