#pragma once

#include <Arduino.h>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "can/CanDriver.h"
#include "config.h"
#include "safety/SafetyPolicy.h"

namespace obd_mcp {

struct IsoTpResponse {
    bool ok = false;
    bool blockedBySafety = false;
    bool timedOut = false;
    bool negativeResponse = false;
    uint8_t nrc = 0;
    uint32_t rxCanId = 0;
    uint16_t framesReceived = 0;
    std::vector<uint8_t> payload;
    String error;
};

// =============================================================================
// IsoTpTransport — ISO 15765-2 Transport over CAN 2.0B (and CAN-FD ready)
//
// Features:
//   - Single Frame TX (1..7 bytes CAN 2.0B, up to 62 bytes CAN-FD)
//   - Single Frame RX (including automatic handling of UDS 0x7F xx 0x78 Pending)
//   - Multi-frame RX: First Frame (0x1x) -> automatic Flow Control (0x30) ->
//     Consecutive Frames (0x21..0x2F..0x20) sequence verification & reassembly
//   - Automatic physical response ID derivation (0x7E2->0x7EA, 0x7B0->0x7B8, etc.)
// =============================================================================
class IsoTpTransport {
public:
    IsoTpTransport(CanDriver& can, SafetyPolicy& safety);

    // Derive default response CAN ID for a diagnostic request ID (0 => accept 0x7E8..0x7EF)
    static uint32_t defaultRxIdForTx(uint32_t txId);

    // Derive physical ECU TX ID for Flow Control when responding to rxId
    static uint32_t flowControlTxIdFor(uint32_t requestTxId, uint32_t respondingRxId);

    // Execute a synchronous Single-Frame request and assemble SF or FF+CF response.
    // Set extTargetAddr >= 0 (0x00..0xFF) for ISO 15765-2 Extended Addressing (e.g. Toyota 0x750 sub 0x2A).
    IsoTpResponse transceive(uint32_t txId,
                             uint32_t expectedRxId,
                             const uint8_t* reqPayload,
                             size_t reqLen,
                             uint32_t timeoutMs = kIsoTpDefaultTimeoutMs,
                             int16_t extTargetAddr = -1);

private:
    bool matchesRxId(uint32_t txId, uint32_t expectedRxId, uint32_t actualRxId) const;
    bool sendFlowControl(uint32_t fcTxId, int16_t extTargetAddr, String* errOut);

    CanDriver& can_;
    SafetyPolicy& safety_;
};

}  // namespace obd_mcp
