#pragma once

#include <Arduino.h>
#include <cstdint>

namespace obd_mcp {

// =============================================================================
// UsbHostDetector — Hardware USB-C Host Detection for ESP32-S3 (HWCDC / JTAG)
//
// Reads the ESP32-S3 USB_SERIAL_JTAG_FRAM_NUM_REG (SOF frame counter).
// A live PC USB host sends Start-Of-Frame (SOF) tokens every 1 ms, causing
// FRAM_NUM_REG to increment continuously — even before any COM terminal opens.
// On standalone 12V OBD power (or a dumb 5V charger), FRAM_NUM_REG stays static.
// =============================================================================
class UsbHostDetector {
public:
    UsbHostDetector() = default;

    // Boot-time probe: waits up to `maxWaitMs` for USB host SOF enumeration.
    // Returns true as soon as 2 consecutive SOF frame increments are observed.
    bool detectOnBoot(uint32_t maxWaitMs);

    // Non-blocking periodic poll for loop(); returns true if the debounced
    // USB host state transitioned (connected <-> disconnected).
    bool update(uint32_t debounceMs);

    bool isHostConnected() const { return debouncedConnected_; }
    uint32_t lastSofFrame() const { return lastFrameNum_; }

private:
    static uint32_t readSofFrameReg();

    bool debouncedConnected_ = false;
    bool pendingState_ = false;
    uint32_t pendingSinceMs_ = 0;
    uint32_t lastPollMs_ = 0;
    uint32_t lastSofActivityMs_ = 0;
    uint32_t lastFrameNum_ = 0;
};

}  // namespace obd_mcp
