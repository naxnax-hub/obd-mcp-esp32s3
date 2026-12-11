#pragma once

#include <cstddef>
#include <cstdint>

namespace obd_mcp {

class WriteManager;

enum class SecurityMode : uint8_t {
    READ_ONLY = 0,
    WRITE_ARMED = 1
};

struct SafetyDecision {
    bool allowed = false;
    const char* reason = "OK";

    SafetyDecision() = default;
    SafetyDecision(bool isAllowed, const char* msg) : allowed(isAllowed), reason(msg) {}
};

// =============================================================================
// SafetyPolicy — Enforced directly inside CanDriver::sendFrame() and IsoTpTransport
//
// Stage 1 Hard Guarantees:
//   - Only 11-bit standard CAN IDs in explicit diagnostic whitelist:
//       0x7DF, 0x7E0..0x7E7, 0x7B0, 0x7C0, 0x7C4
//   - Only Read-Only OBD-II / Toyota / UDS service IDs:
//       0x01, 0x02, 0x03, 0x07, 0x09, 0x0A, 0x19, 0x21, 0x22, 0x3E
//   - ISO-TP Flow Control (PCI 0x30..0x32) permitted only on physical whitelisted
//     ECU IDs (never on functional broadcast 0x7DF).
//   - All write/clear/calibration services are blocked unless Stage 2 WriteManager
//     is compiled in, armed via timed token, and verifies vehicle speed == 0 km/h.
// =============================================================================
class SafetyPolicy {
public:
    explicit SafetyPolicy(WriteManager* writeManager = nullptr);

    void attachWriteManager(WriteManager* writeManager);

    SecurityMode currentMode() const;
    const char* currentModeName() const;

    // Static Stage 1 whitelist predicates
    static bool isAllowedTxId(uint32_t canId);
    static bool isAllowedPhysicalTxId(uint32_t canId);
    static bool isAllowedReadService(uint8_t serviceId);
    static bool isKnownWriteService(uint8_t serviceId);

    // High-level ISO-TP request validation (before framing)
    SafetyDecision validateIsoTpRequest(uint32_t txId, const uint8_t* payload, size_t len);

    // Low-level CAN frame validation (called on EVERY outgoing frame in CanDriver)
    SafetyDecision validateCanTxFrame(uint32_t txId,
                                      bool extendedId,
                                      bool isFd,
                                      const uint8_t* data,
                                      uint8_t len);

    uint32_t blockedCount() const { return blockedCount_; }
    const char* lastBlockReason() const { return lastBlockReason_; }

private:
    SafetyDecision reject(const char* reason);
    SafetyDecision authorizeService(uint32_t txId, uint8_t serviceId);

    WriteManager* writeManager_ = nullptr;
    uint32_t blockedCount_ = 0;
    const char* lastBlockReason_ = "None";
};

}  // namespace obd_mcp
