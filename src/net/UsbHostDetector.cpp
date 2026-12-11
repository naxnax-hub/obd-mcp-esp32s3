#include "UsbHostDetector.h"

#include <soc/soc.h>
#include <soc/usb_serial_jtag_reg.h>

namespace obd_mcp {

uint32_t UsbHostDetector::readSofFrameReg() {
#if defined(USB_SERIAL_JTAG_FRAM_NUM_REG)
    return REG_READ(USB_SERIAL_JTAG_FRAM_NUM_REG) & 0x07FFUL;
#else
    return Serial ? millis() : 0UL;
#endif
}

bool UsbHostDetector::detectOnBoot(uint32_t maxWaitMs) {
    lastFrameNum_ = readSofFrameReg();
    const uint32_t startMs = millis();
    uint8_t consecutiveChanges = 0;

    while ((millis() - startMs) < maxWaitMs) {
        delay(25);
        const uint32_t cur = readSofFrameReg();
        if (cur != lastFrameNum_) {
            lastFrameNum_ = cur;
            lastSofActivityMs_ = millis();
            ++consecutiveChanges;
            if (consecutiveChanges >= 2) {
                debouncedConnected_ = true;
                pendingState_ = true;
                lastPollMs_ = millis();
                return true;
            }
        } else {
            consecutiveChanges = 0;
        }
    }

    debouncedConnected_ = false;
    pendingState_ = false;
    lastPollMs_ = millis();
    return false;
}

bool UsbHostDetector::update(uint32_t debounceMs) {
    const uint32_t now = millis();
    if ((now - lastPollMs_) < 200UL) {
        return false;
    }
    lastPollMs_ = now;

    const uint32_t cur = readSofFrameReg();
    if (cur != lastFrameNum_) {
        lastFrameNum_ = cur;
        lastSofActivityMs_ = now;
    }

    // USB full-speed host sends SOF every 1 ms; 600 ms without change => unplugged
    const bool rawConnected =
        (lastSofActivityMs_ != 0) && ((now - lastSofActivityMs_) < 600UL);

    if (rawConnected != pendingState_) {
        pendingState_ = rawConnected;
        pendingSinceMs_ = now;
        return false;
    }

    if (pendingState_ != debouncedConnected_ && (now - pendingSinceMs_) >= debounceMs) {
        debouncedConnected_ = pendingState_;
        return true;
    }

    return false;
}

}  // namespace obd_mcp
