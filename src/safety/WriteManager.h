#pragma once

#include <Arduino.h>
#include <cstdint>

namespace obd_mcp {

// =============================================================================
// Compile-Time Guard for Stage 2 Write / Calibration Procedures
// Keep 0 on Stage 1 (Bench Test + Strict Read-Only).
// Setting to 1 in Stage 2 activates timed arm_write_mode() and speed interlock.
// =============================================================================
#ifndef OBD_MCP_ENABLE_STAGE2_WRITES
#define OBD_MCP_ENABLE_STAGE2_WRITES 0
#endif

struct WriteAuthResult {
    bool allowed = false;
    const char* reason = "Stage 1 READ_ONLY";

    WriteAuthResult() = default;
    WriteAuthResult(bool isAllowed, const char* msg) : allowed(isAllowed), reason(msg) {}
};

struct ArmWriteResult {
    bool armed = false;
    uint32_t timeoutSec = 0;
    String message;
};

// Callback injected from ObdProtocol so WriteManager performs a fresh local
// PID 0x0D (Vehicle Speed) check inside the ESP32 before any write frame.
using VehicleSpeedQueryFn = bool (*)(uint8_t& outSpeedKmh, void* ctx);

// =============================================================================
// WriteManager — Architectural Seam for Stage 2 Toyota Service Procedures
//
// Planned Stage 2 procedures (guarded by all three interlocks):
//   - Mode 0x04: Clear DTCs (0x7DF / 0x7E0 / 0x7E2)
//   - Mode 0x30: HV Battery Cooling Fan Control (0x7E2)
//   - Mode 0x31: Steering Angle & Yaw Rate Zero-Point Calibration (0x7B0)
//
// Mandatory Interlocks:
//   1. Always boots into READ_ONLY (never persisted across resets/power cycles).
//   2. Explicit temporary arming via MCP tool `arm_write_mode(reason, timeout_sec)`
//      with automatic timer expiration back to READ_ONLY.
//   3. Local ESP32 speed verification right before transmitting any write frame:
//      Mode 0x01 PID 0x0D MUST succeed and return strictly 0 km/h.
// =============================================================================
class WriteManager {
public:
    WriteManager();

    // Inject local OBD speed query provider (called during setup)
    void setVehicleSpeedProvider(VehicleSpeedQueryFn fn, void* ctx);

    // Must be called periodically from loop() to enforce automatic timer disarm
    void tick();

    // Stage 2 MCP hook: arm_write_mode(reason, timeout_sec)
    ArmWriteResult armWriteMode(const String& reason, uint32_t timeoutSec);

    // Immediately return to READ_ONLY
    void disarm();

    // State inspection
    bool isWriteFeatureCompiled() const;
    bool isWriteArmed() const;
    uint32_t remainingArmSeconds() const;
    const String& lastArmReason() const { return armReason_; }
    bool lastSpeedCheckOk() const { return lastSpeedCheckOk_; }
    uint8_t lastVerifiedSpeedKmh() const { return lastVerifiedSpeedKmh_; }

    // Called by SafetyPolicy when evaluating a non-read service ID
    WriteAuthResult authorizeWrite(uint32_t txId, uint8_t serviceId);

    // Multi-frame write session tracking (used for CF validation in Stage 2)
    bool hasActiveWriteSession(uint32_t txId) const;

    // Explicit Stage 2 Toyota service procedure whitelist
    static bool isAllowedStage2WriteTarget(uint32_t txId, uint8_t serviceId);

    // Optional live speed query helper (also used by OTA safety gate)
    bool probeVehicleSpeed(uint8_t& outSpeedKmh) const;

private:
    bool verifyVehicleStoppedLocally(String& outError);

    bool armed_ = false;
    uint32_t armedUntilMs_ = 0;
    String armReason_;
    uint32_t activeWriteSessionTxId_ = 0;
    uint32_t activeWriteSessionUntilMs_ = 0;
    uint32_t lastVerifiedZeroMs_ = 0;
    bool lastSpeedCheckOk_ = false;
    uint8_t lastVerifiedSpeedKmh_ = 0xFF;

    VehicleSpeedQueryFn speedProvider_ = nullptr;
    void* speedProviderCtx_ = nullptr;
};

}  // namespace obd_mcp
