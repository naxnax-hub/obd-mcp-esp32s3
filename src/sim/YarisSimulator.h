#pragma once

#include <Arduino.h>
#include <cstdint>
#include <deque>
#include <vector>

#include "can/CanDriver.h"

namespace obd_mcp {

// =============================================================================
// YarisSimulator — Virtual 2017 Toyota Yaris Hybrid (XP130 / NHP130) CAN Bus
//
// Implements ICanBusSimulator at the raw 8-byte CAN frame layer:
//   - Responds to 0x7DF (functional), 0x7E0 (ECM), 0x7E2 (HV ECU),
//     0x7B0 (ABS/VSC), 0x7C0 (Combination Meter)
//   - Automatically segments responses > 7 bytes into ISO-TP First Frame (0x10)
//     and waits for a real Flow Control (0x30) frame before emitting
//     Consecutive Frames (0x21..0x2F..0x20).
//   - Produces realistic, gently varying 10-block NiMH HV battery telemetry
//     (144 V nominal pack), SOC, inverter temperature, 12 V aux battery,
//     standard OBD-II Mode 0x01 PIDs, Mode 0x03/0x07 DTCs, and Mode 0x09 VIN.
// =============================================================================
class YarisSimulator : public ICanBusSimulator {
public:
    YarisSimulator();

    void onTxFrame(const CanFrame& frame) override;
    bool popRxFrame(CanFrame& outFrame) override;
    void clearRxQueue() override;

private:
    struct PendingMultiFrame {
        bool active = false;
        uint32_t expectedFcTxId = 0;
        uint32_t responseRxId = 0;
        std::vector<uint8_t> payload;
        size_t offset = 0;
        uint8_t nextSn = 1;
    };

    void handleSingleFrameRequest(uint32_t txId, const uint8_t* payload, size_t len);
    void handleFlowControl(uint32_t txId, const uint8_t* data, uint8_t len);
    void enqueueIsoTpResponse(uint32_t requestTxId,
                              uint32_t rxId,
                              const std::vector<uint8_t>& payload);
    void enqueueNegativeResponse(uint32_t rxId, uint8_t reqSid, uint8_t nrc);

    std::vector<uint8_t> buildMode01Response(uint32_t targetTxId, uint8_t pid, bool& supported);
    std::vector<uint8_t> buildMode03Response(uint32_t targetTxId);
    std::vector<uint8_t> buildMode07Response(uint32_t targetTxId);
    std::vector<uint8_t> buildMode09Response(uint8_t pid, bool& supported);
    std::vector<uint8_t> buildToyotaMode21Response(uint32_t targetTxId, uint8_t pid, bool& supported);

    float slowRipple(float amplitude, float periodSec, float phaseRad = 0.0f) const;

    std::deque<CanFrame> rxQueue_;
    PendingMultiFrame pendingMf_;

    // Stateful Stage 2 bench simulation variables
    bool pendingHvDtcPresent_ = true;
    uint8_t simHvFanStep_ = 0;
};

}  // namespace obd_mcp
