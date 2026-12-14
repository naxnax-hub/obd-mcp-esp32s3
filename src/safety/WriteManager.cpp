#include "WriteManager.h"

#include "config.h"
#include "util/Logger.h"

namespace obd_mcp {

WriteManager::WriteManager() {
    // Interlock #1: Always start in strict READ_ONLY on every power-up / reset.
    disarm();
}

void WriteManager::setVehicleSpeedProvider(VehicleSpeedQueryFn fn, void* ctx) {
    speedProvider_ = fn;
    speedProviderCtx_ = ctx;
}

bool WriteManager::isWriteFeatureCompiled() const {
    return (OBD_MCP_ENABLE_STAGE2_WRITES != 0);
}

void WriteManager::disarm() {
    armed_ = false;
    armedUntilMs_ = 0;
    activeWriteSessionTxId_ = 0;
    activeWriteSessionUntilMs_ = 0;
    lastVerifiedZeroMs_ = 0;
}

void WriteManager::tick() {
    if (!armed_) {
        return;
    }
    // Wrap-safe deadline check
    if (static_cast<int32_t>(millis() - armedUntilMs_) >= 0) {
        logln("[SAFETY] Write arm timer expired -> returning to READ_ONLY");
        disarm();
    }
    if (activeWriteSessionTxId_ != 0 &&
        static_cast<int32_t>(millis() - activeWriteSessionUntilMs_) >= 0) {
        activeWriteSessionTxId_ = 0;
    }
}

bool WriteManager::isWriteArmed() const {
#if OBD_MCP_ENABLE_STAGE2_WRITES == 0
    return false;
#else
    if (!armed_) {
        return false;
    }
    return static_cast<int32_t>(millis() - armedUntilMs_) < 0;
#endif
}

uint32_t WriteManager::remainingArmSeconds() const {
    if (!isWriteArmed()) {
        return 0;
    }
    const uint32_t remainingMs = armedUntilMs_ - millis();
    return (remainingMs + 999UL) / 1000UL;
}

ArmWriteResult WriteManager::armWriteMode(const String& reason, uint32_t timeoutSec) {
    ArmWriteResult res;
#if OBD_MCP_ENABLE_STAGE2_WRITES == 0
    (void)reason;
    (void)timeoutSec;
    disarm();
    res.armed = false;
    res.timeoutSec = 0;
    res.message = "Write mode is disabled at compile time in Stage 1 (strict READ_ONLY).";
    return res;
#else
    if (reason.length() < 3) {
        res.armed = false;
        res.message = "A non-empty reason (>= 3 chars) is required to arm write mode.";
        return res;
    }

    uint32_t clampedSec = timeoutSec;
    if (clampedSec < kWriteArmMinTimeoutSec) clampedSec = kWriteArmMinTimeoutSec;
    if (clampedSec > kWriteArmMaxTimeoutSec) clampedSec = kWriteArmMaxTimeoutSec;

    String speedErr;
    if (!verifyVehicleStoppedLocally(speedErr)) {
        disarm();
        res.armed = false;
        res.message = String("Refused to arm write mode: ") + speedErr;
        return res;
    }

    armed_ = true;
    armedUntilMs_ = millis() + (clampedSec * 1000UL);
    armReason_ = reason;

    res.armed = true;
    res.timeoutSec = clampedSec;
    res.message = "WRITE_ARMED temporarily enabled; auto-disarm timer started.";
    return res;
#endif
}

bool WriteManager::isAllowedStage2WriteTarget(uint32_t txId, uint8_t serviceId) {
    switch (serviceId) {
        case 0x04:  // Clear OBD-II DTCs
            return (txId == 0x7DFUL || txId == 0x7E0UL || txId == 0x7E2UL);
        case 0x30:  // Toyota Active Test / IO Control (e.g., HV battery cooling fan)
            return (txId == 0x7E2UL);
        case 0x31:  // UDS/Toyota RoutineControl (e.g., steering angle / yaw calibration)
            return (txId == 0x7B0UL || txId == 0x7E2UL);
        default:
            return false;
    }
}

bool WriteManager::probeVehicleSpeed(uint8_t& outSpeedKmh) const {
    if (speedProvider_ == nullptr) {
        return false;
    }
    return speedProvider_(outSpeedKmh, speedProviderCtx_);
}

bool WriteManager::verifyVehicleStoppedLocally(String& outError) {
    if (speedProvider_ == nullptr) {
        lastSpeedCheckOk_ = false;
        lastVerifiedSpeedKmh_ = 0xFF;
        outError = "Local vehicle speed probe not attached";
        return false;
    }
    uint8_t speedKmh = 0xFF;
    if (!speedProvider_(speedKmh, speedProviderCtx_)) {
        lastSpeedCheckOk_ = false;
        lastVerifiedSpeedKmh_ = 0xFF;
        outError = "Failed to verify vehicle speed (PID 0x0D unreachable)";
        return false;
    }
    lastSpeedCheckOk_ = true;
    lastVerifiedSpeedKmh_ = speedKmh;
    if (speedKmh != 0) {
        lastVerifiedZeroMs_ = 0;
        outError = String("Vehicle is moving (PID 0x0D = ") + speedKmh + " km/h; must be 0 km/h)";
        return false;
    }
    lastVerifiedZeroMs_ = millis();
    return true;
}

WriteAuthResult WriteManager::authorizeWrite(uint32_t txId, uint8_t serviceId) {
#if OBD_MCP_ENABLE_STAGE2_WRITES == 0
    (void)txId;
    (void)serviceId;
    return WriteAuthResult{false, "Write service blocked: Stage 1 strict READ_ONLY"};
#else
    tick();
    if (!isWriteArmed()) {
        return WriteAuthResult{false, "Write service blocked: adapter is in READ_ONLY (call arm_write_mode)"};
    }
    if (!isAllowedStage2WriteTarget(txId, serviceId)) {
        return WriteAuthResult{false, "Write service/ECU combination not in Stage 2 whitelist"};
    }

    // Interlock #3: Fresh local ESP32 check of PID 0x0D == 0 km/h immediately before TX.
    // Reuse a proof only within kWriteSpeedFreshnessMs (250 ms) so validateIsoTpRequest()
    // and CanDriver::sendFrame() within the same write call do not double-poll the bus.
    const bool hasFreshZeroProof =
        (lastVerifiedZeroMs_ != 0) &&
        ((millis() - lastVerifiedZeroMs_) <= kWriteSpeedFreshnessMs);

    if (!hasFreshZeroProof) {
        String speedErr;
        if (!verifyVehicleStoppedLocally(speedErr)) {
            disarm();
            return WriteAuthResult{false, "Write blocked & disarmed: vehicle speed != 0 km/h or unreadable"};
        }
    }

    activeWriteSessionTxId_ = txId;
    activeWriteSessionUntilMs_ = millis() + 2000UL;
    return WriteAuthResult{true, "Authorized Stage 2 write (armed + speed == 0 km/h)"};
#endif
}

bool WriteManager::hasActiveWriteSession(uint32_t txId) const {
    if (!isWriteArmed()) {
        return false;
    }
    return (activeWriteSessionTxId_ == txId) &&
           (static_cast<int32_t>(millis() - activeWriteSessionUntilMs_) < 0);
}

}  // namespace obd_mcp
