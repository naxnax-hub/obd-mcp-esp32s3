#include "SafetyPolicy.h"
#include "WriteManager.h"

namespace obd_mcp {

SafetyPolicy::SafetyPolicy(WriteManager* writeManager)
    : writeManager_(writeManager) {}

void SafetyPolicy::attachWriteManager(WriteManager* writeManager) {
    writeManager_ = writeManager;
}

SecurityMode SafetyPolicy::currentMode() const {
    if (writeManager_ != nullptr && writeManager_->isWriteArmed()) {
        return SecurityMode::WRITE_ARMED;
    }
    return SecurityMode::READ_ONLY;
}

const char* SafetyPolicy::currentModeName() const {
    return (currentMode() == SecurityMode::WRITE_ARMED) ? "WRITE_ARMED" : "READ_ONLY";
}

bool SafetyPolicy::isAllowedPhysicalTxId(uint32_t canId) {
    if (canId >= 0x7E0UL && canId <= 0x7E7UL) {
        return true;
    }
    switch (canId) {
        case 0x750UL:  // Toyota Extended-Address Gateway (strict READ_ONLY: 0x2A TPMS, 0x40 Body, 0x90 Entry)
        case 0x780UL:  // Toyota SRS Airbag (strict READ_ONLY)
        case 0x7A1UL:  // Toyota EMPS Electric Power Steering (strict READ_ONLY)
        case 0x7B0UL:  // Toyota ABS / VSC / Traction
        case 0x7C0UL:  // Toyota Combination Meter
        case 0x7C4UL:  // Toyota A/C / HVAC
        case 0x7D0UL:  // Toyota Safety Sense Forward Recognition Camera / PCS (strict READ_ONLY)
            return true;
        default:
            return false;
    }
}

bool SafetyPolicy::isAllowedTxId(uint32_t canId) {
    return (canId == 0x7DFUL) || isAllowedPhysicalTxId(canId);
}

bool SafetyPolicy::isAllowedReadService(uint8_t serviceId) {
    switch (serviceId) {
        case 0x01:  // OBD-II Show Current Data
        case 0x02:  // OBD-II Freeze Frame Data
        case 0x03:  // OBD-II Stored DTCs
        case 0x07:  // OBD-II Pending DTCs
        case 0x09:  // OBD-II Vehicle Information
        case 0x0A:  // OBD-II Permanent DTCs
        case 0x13:  // KWP2000 ReadDiagnosticTroubleCodes (Toyota chassis/body DTCs)
        case 0x18:  // KWP2000 ReadDiagnosticTroubleCodesByStatus (Toyota DTCs)
        case 0x19:  // UDS ReadDTCInformation
        case 0x21:  // Toyota Enhanced ReadDataByLocalIdentifier
        case 0x22:  // UDS ReadDataByIdentifier
        case 0x3E:  // UDS TesterPresent
            return true;
        default:
            return false;
    }
}

bool SafetyPolicy::isKnownWriteService(uint8_t serviceId) {
    switch (serviceId) {
        case 0x04:  // Clear / Reset Emission-Related Diagnostic Information
        case 0x10:  // DiagnosticSessionControl
        case 0x11:  // ECUReset
        case 0x14:  // ClearDiagnosticInformation (UDS)
        case 0x2E:  // WriteDataByIdentifier (UDS)
        case 0x2F:  // InputOutputControlByIdentifier (UDS)
        case 0x30:  // Toyota InputOutputControlByLocalIdentifier (e.g., HV fan)
        case 0x31:  // RoutineControl (e.g., steering / yaw zero-point calibration)
            return true;
        default:
            return false;
    }
}

SafetyDecision SafetyPolicy::reject(const char* reason) {
    ++blockedCount_;
    lastBlockReason_ = reason;
    return SafetyDecision{false, reason};
}

SafetyDecision SafetyPolicy::authorizeService(uint32_t txId, uint8_t serviceId) {
    if (isAllowedReadService(serviceId)) {
        return SafetyDecision{true, "Allowed Read-Only service"};
    }

    // Stage 2 extension seam: WriteManager verifies armed state, timeout,
    // allowed Toyota write procedure, and live PID 0x0D == 0 km/h interlock.
    if (writeManager_ != nullptr) {
        const WriteAuthResult writeAuth = writeManager_->authorizeWrite(txId, serviceId);
        if (writeAuth.allowed) {
            return SafetyDecision{true, writeAuth.reason};
        }
        return reject(writeAuth.reason);
    }

    if (isKnownWriteService(serviceId)) {
        return reject("Write/control service blocked in Stage 1 READ_ONLY mode");
    }
    return reject("Service ID not in Stage 1 Read-Only whitelist");
}

SafetyDecision SafetyPolicy::validateIsoTpRequest(uint32_t txId,
                                                  const uint8_t* payload,
                                                  size_t len) {
    if (!isAllowedTxId(txId)) {
        return reject("TX CAN ID not in diagnostic whitelist");
    }
    if (payload == nullptr || len == 0) {
        return reject("Empty ISO-TP payload");
    }
    if (txId == 0x750UL || txId == 0x780UL || txId == 0x7A1UL || txId == 0x7D0UL) {
        if (isAllowedReadService(payload[0])) {
            return SafetyDecision{true, "Allowed Read-Only service on safety/body ECU"};
        }
        return reject("Safety/body ECU (0x750/0x780/0x7A1/0x7D0) is strictly Read-Only");
    }
    return authorizeService(txId, payload[0]);
}

SafetyDecision SafetyPolicy::validateCanTxFrame(uint32_t txId,
                                                bool extendedId,
                                                bool isFd,
                                                const uint8_t* data,
                                                uint8_t len) {
    if (extendedId) {
        return reject("Extended 29-bit CAN IDs are blocked by Stage 1 policy");
    }
    if (!isAllowedTxId(txId)) {
        return reject("TX CAN ID not in Stage 1 whitelist");
    }
    if (data == nullptr || len < 2) {
        return reject("CAN frame too short to inspect ISO-TP PCI");
    }

    // Toyota Extended-Address Gateway (0x750): byte 0 = target ECU sub-address, byte 1 = ISO-TP PCI.
    // Strictly Read-Only (0x2A = TPMS, 0x40 = Main Body) + ISO-TP Flow Control for multi-frame RX.
    if (txId == 0x750UL) {
        if (len < 3) {
            return reject("Extended-address frame on 0x750 too short");
        }
        const uint8_t subAddr = data[0];
        if (subAddr != 0x2AU && subAddr != 0x40U && subAddr != 0x90U) {
            return reject("Sub-address on 0x750 not in Read-Only whitelist (0x2A TPMS, 0x40 Body, 0x90 Entry)");
        }
        const uint8_t extPci = (data[1] >> 4) & 0x0F;
        if (extPci == 0x0) {
            const uint8_t sfLen = data[1] & 0x0F;
            if (sfLen < 1 || sfLen > 6 || len < static_cast<uint8_t>(sfLen + 2)) {
                return reject("Malformed extended-address Single Frame on 0x750");
            }
            if (isAllowedReadService(data[2])) {
                return SafetyDecision{true, "Allowed Read-Only extended-address SF on 0x750"};
            }
            return reject("Non-read service blocked on Toyota gateway 0x750");
        }
        if (extPci == 0x3) {
            const uint8_t flowStatus = data[1] & 0x0F;
            if (flowStatus <= 0x02 && len >= 4) {
                return SafetyDecision{true, "Allowed extended-address ISO-TP Flow Control on 0x750"};
            }
            return reject("Malformed extended-address Flow Control on 0x750");
        }
        return reject("Only Read-Only SF and Flow Control allowed on Toyota gateway 0x750");
    }

    const uint8_t pciType = (data[0] >> 4) & 0x0F;

    switch (pciType) {
        case 0x0: {
            // ISO-TP Single Frame (SF)
            const uint8_t sfLen = data[0] & 0x0F;
            if (sfLen > 0) {
                // Classical CAN 2.0B / CAN-FD short SF (1..7 bytes)
                if (sfLen > 7 || len < static_cast<uint8_t>(sfLen + 1)) {
                    return reject("Malformed ISO-TP Single Frame length");
                }
                return authorizeService(txId, data[1]);
            }
            // CAN-FD Escape Single Frame (byte 0 == 0x00, byte 1 == SF_DL >= 8, byte 2 == SID)
            if (!isFd || len < 3 || data[1] < 8) {
                return reject("Invalid ISO-TP Single Frame header");
            }
            return authorizeService(txId, data[2]);
        }

        case 0x3: {
            // ISO-TP Flow Control (FC) — receiver handshake during multi-frame RX
            const uint8_t flowStatus = data[0] & 0x0F;
            if (flowStatus > 0x02 || len < 3) {
                return reject("Malformed ISO-TP Flow Control frame");
            }
            if (!isAllowedPhysicalTxId(txId)) {
                return reject("ISO-TP Flow Control forbidden on broadcast ID 0x7DF");
            }
            return SafetyDecision{true, "Allowed ISO-TP Flow Control"};
        }

        case 0x1: {
            // ISO-TP First Frame (FF)
            if (len < 3) {
                return reject("Malformed ISO-TP First Frame");
            }
            uint8_t sid = data[2];
            if ((data[0] & 0x0F) == 0 && data[1] == 0) {
                if (!isFd || len < 7) {
                    return reject("Malformed CAN-FD 32-bit ISO-TP First Frame");
                }
                sid = data[6];
            }
            return authorizeService(txId, sid);
        }

        case 0x2: {
            // ISO-TP Consecutive Frame (CF) — not used by Stage 1 read queries
            if (writeManager_ != nullptr && writeManager_->hasActiveWriteSession(txId)) {
                return SafetyDecision{true, "Allowed Stage 2 write Consecutive Frame"};
            }
            return reject("ISO-TP Consecutive Frame TX blocked in Stage 1 READ_ONLY mode");
        }

        default:
            return reject("Unknown ISO-TP PCI nibble blocked");
    }
}

}  // namespace obd_mcp
