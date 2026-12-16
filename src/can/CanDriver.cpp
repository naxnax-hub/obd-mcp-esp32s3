#include "CanDriver.h"

#include <cstring>
#include <esp_timer.h>

#include "util/Logger.h"

namespace obd_mcp {

ACAN2517FD* CanDriver::s_activeCanInstance = nullptr;

void IRAM_ATTR CanDriver::isrTrampoline() {
    if (s_activeCanInstance != nullptr) {
        s_activeCanInstance->isr();
    }
}

CanDriver::CanDriver(SafetyPolicy& safety)
    : safety_(safety),
      can_(kPinCanCs, SPI, kPinCanInt) {}

void CanDriver::attachSimulator(ICanBusSimulator* simulator) {
    simulator_ = simulator;
}

void CanDriver::setSimulationMode(bool enabled) {
    simulationMode_ = enabled;
    flushRx();
}

const char* CanDriver::crystalLabel(CrystalFreq freq) {
    switch (freq) {
        case CrystalFreq::MHZ_20:    return "20 MHz";
        case CrystalFreq::MHZ_40:    return "40 MHz";
        case CrystalFreq::MHZ_4_PLL: return "4 MHz (10x PLL)";
        default:                     return "Unknown";
    }
}

const char* CanDriver::protocolModeLabel(CanProtocolMode mode) {
    switch (mode) {
        case CanProtocolMode::CAN_20B_500K:   return "CAN 2.0B 500 kbps";
        case CanProtocolMode::CAN_FD_500K_2M: return "CAN-FD 500 kbps / 2 Mbps";
        default:                              return "Unknown";
    }
}

void CanDriver::spiResetController() {
    SPI.beginTransaction(SPISettings(kSpiProbeClockHz, MSBFIRST, SPI_MODE0));
    digitalWrite(kPinCanCs, LOW);
    SPI.transfer(0x00);  // RESET opcode 0b0000 + addr[11:8] = 0
    SPI.transfer(0x00);  // addr[7:0] = 0
    digitalWrite(kPinCanCs, HIGH);
    SPI.endTransaction();
}

uint32_t CanDriver::spiReadReg32(uint16_t addr) {
    const uint16_t cmd = static_cast<uint16_t>((0x3U << 12) | (addr & 0x0FFFU));
    SPI.beginTransaction(SPISettings(kSpiProbeClockHz, MSBFIRST, SPI_MODE0));
    digitalWrite(kPinCanCs, LOW);
    SPI.transfer(static_cast<uint8_t>((cmd >> 8) & 0xFFU));
    SPI.transfer(static_cast<uint8_t>(cmd & 0xFFU));
    // MCP2518FD SFRs are Little-Endian over SPI (LSB first)
    const uint32_t b0 = SPI.transfer(0x00);
    const uint32_t b1 = SPI.transfer(0x00);
    const uint32_t b2 = SPI.transfer(0x00);
    const uint32_t b3 = SPI.transfer(0x00);
    digitalWrite(kPinCanCs, HIGH);
    SPI.endTransaction();
    return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

void CanDriver::spiWriteReg32(uint16_t addr, uint32_t value) {
    const uint16_t cmd = static_cast<uint16_t>((0x2U << 12) | (addr & 0x0FFFU));
    SPI.beginTransaction(SPISettings(kSpiProbeClockHz, MSBFIRST, SPI_MODE0));
    digitalWrite(kPinCanCs, LOW);
    SPI.transfer(static_cast<uint8_t>((cmd >> 8) & 0xFFU));
    SPI.transfer(static_cast<uint8_t>(cmd & 0xFFU));
    SPI.transfer(static_cast<uint8_t>(value & 0xFFU));
    SPI.transfer(static_cast<uint8_t>((value >> 8) & 0xFFU));
    SPI.transfer(static_cast<uint8_t>((value >> 16) & 0xFFU));
    SPI.transfer(static_cast<uint8_t>((value >> 24) & 0xFFU));
    digitalWrite(kPinCanCs, HIGH);
    SPI.endTransaction();
}

bool CanDriver::probeSpiAndDetectCrystal() {
    diag_.spiOk = false;
    diag_.oscReady = false;
    diag_.detectedCrystal = CrystalFreq::UNKNOWN;
    diag_.measuredClockMHz = 0.0f;
    diag_.tbcDeltaTicks = 0;
    diag_.measureWindowUs = 0;

    pinMode(kPinCanCs, OUTPUT);
    digitalWrite(kPinCanCs, HIGH);
    pinMode(kPinCanInt, INPUT_PULLUP);

    SPI.begin(kPinSpiSck, kPinSpiMiso, kPinSpiMosi, kPinCanCs);
    delay(2);

    // 1. Reset MCP2518FD into Configuration Mode and verify SPI via OSC (0xE00)
    spiResetController();
    delay(5);

    uint32_t osc = 0;
    const uint32_t pollStart = millis();
    do {
        osc = spiReadReg32(kMcpRegOsc);
        if (osc != 0x00000000UL && osc != 0xFFFFFFFFUL && (osc & kMcpOscBitOscRdy) != 0) {
            break;
        }
        delay(1);
    } while ((millis() - pollStart) < 25UL);

    diag_.oscRegister = osc;
    diag_.devIdRegister = spiReadReg32(kMcpRegDevId);

    if (osc == 0x00000000UL || osc == 0xFFFFFFFFUL) {
        diag_.initStatusText =
            "SPI no response (OSC=0x" + String(osc, HEX) +
            "). Check D3/D8/D9/D10 wiring and 3V3 supply.";
        logf("[CAN] %s\n", diag_.initStatusText.c_str());
        return false;
    }

    diag_.spiOk = true;
    diag_.oscReady = (osc & kMcpOscBitOscRdy) != 0;

    logf("[CAN] SPI OK: OSC(0xE00)=0x%08lX (OSCRDY=%u), DEVID(0xE24)=0x%08lX\n",
         static_cast<unsigned long>(diag_.oscRegister),
         diag_.oscReady ? 1U : 0U,
         static_cast<unsigned long>(diag_.devIdRegister));

    if (!diag_.oscReady) {
        diag_.initStatusText =
            "SPI OK but MCP2518FD OSCRDY=0 (crystal not oscillating).";
        logf("[CAN] %s\n", diag_.initStatusText.c_str());
        return false;
    }

    // 2. Measure crystal frequency using internal Time Base Counter CiTBC (0x010)
    //    and CiTSCON (0x014) over a 20 ms gate.
    //    After RESET: PLLEN=0, SCLKDIV=0 -> SYSCLK == Fosc.
    const bool sclkDiv2 = (osc & kMcpOscBitSclkDiv) != 0;

    // Stop & clear TBC, prescaler = 1 (TBCPRE[9:0] = 0)
    spiWriteReg32(kMcpRegCiTsCon, 0x00000000UL);
    spiWriteReg32(kMcpRegCiTbc, 0x00000000UL);

    // Enable TBC (bit 16 TBCEN = 1, TBCPRE = 0)
    spiWriteReg32(kMcpRegCiTsCon, kMcpTsConBitTbcEn);

    const uint32_t tbcStart = spiReadReg32(kMcpRegCiTbc);
    const int64_t t0Us = esp_timer_get_time();

    delay(kCrystalMeasureWindowMs);

    const uint32_t tbcEnd = spiReadReg32(kMcpRegCiTbc);
    const int64_t t1Us = esp_timer_get_time();

    // Stop TBC before handing over to ACAN2517FD
    spiWriteReg32(kMcpRegCiTsCon, 0x00000000UL);

    const uint32_t deltaTicks = tbcEnd - tbcStart;
    const uint32_t deltaUs = static_cast<uint32_t>(t1Us - t0Us);
    diag_.tbcDeltaTicks = deltaTicks;
    diag_.measureWindowUs = deltaUs;

    if (deltaTicks == 0 || deltaUs == 0) {
        diag_.initStatusText = "SPI OK, but CiTBC did not increment during 20 ms window.";
        logf("[CAN] %s\n", diag_.initStatusText.c_str());
        return false;
    }

    // ticks / microseconds == MHz directly
    double measuredMHz = static_cast<double>(deltaTicks) / static_cast<double>(deltaUs);
    if (sclkDiv2) {
        measuredMHz *= 2.0;
    }
    diag_.measuredClockMHz = static_cast<float>(measuredMHz);

    if (measuredMHz >= 30.0 && measuredMHz <= 48.0) {
        diag_.detectedCrystal = CrystalFreq::MHZ_40;
    } else if (measuredMHz >= 15.0 && measuredMHz < 30.0) {
        diag_.detectedCrystal = CrystalFreq::MHZ_20;
    } else if (measuredMHz >= 3.0 && measuredMHz < 6.0) {
        diag_.detectedCrystal = CrystalFreq::MHZ_4_PLL;
    } else {
        diag_.detectedCrystal = CrystalFreq::UNKNOWN;
        diag_.initStatusText =
            "SPI OK, unsupported crystal frequency measured: " +
            String(diag_.measuredClockMHz, 3) + " MHz";
        logf("[CAN] %s\n", diag_.initStatusText.c_str());
        return false;
    }

    logf("[CAN] Crystal auto-detected: %.3f MHz (delta=%lu ticks / %lu us) -> %s\n",
         diag_.measuredClockMHz,
         static_cast<unsigned long>(deltaTicks),
         static_cast<unsigned long>(deltaUs),
         crystalLabel(diag_.detectedCrystal));
    return true;
}

String CanDriver::describeAcanError(uint32_t errCode) {
    if (errCode == 0) {
        return "OK";
    }
    String s = "ACAN2517FD error 0x" + String(errCode, HEX);
    if ((errCode & 0x00010000UL) != 0 || (errCode & 0x00000001UL) != 0) {
        s += " (mode transition timeout; on USB-only bench power without 12V, ATA6560 has no 5V)";
    }
    return s;
}

bool CanDriver::initAcanController(CanProtocolMode mode) {
    diag_.canInitialized = false;
    diag_.protocolMode = mode;

    ACAN2517FDSettings::Oscillator oscSetting = ACAN2517FDSettings::OSC_40MHz;
    switch (diag_.detectedCrystal) {
        case CrystalFreq::MHZ_20:
            oscSetting = ACAN2517FDSettings::OSC_20MHz;
            break;
        case CrystalFreq::MHZ_40:
            oscSetting = ACAN2517FDSettings::OSC_40MHz;
            break;
        case CrystalFreq::MHZ_4_PLL:
            oscSetting = ACAN2517FDSettings::OSC_4MHz10xPLL;
            break;
        default:
            diag_.initStatusText = "Cannot configure ACAN2517FD: unknown crystal frequency";
            return false;
    }

    const DataBitRateFactor dataFactor =
        (mode == CanProtocolMode::CAN_FD_500K_2M) ? DataBitRateFactor::x4 : DataBitRateFactor::x1;

    ACAN2517FDSettings settings(oscSetting, kDefaultCanBitrateBps, dataFactor);
    settings.mRequestedMode = (mode == CanProtocolMode::CAN_FD_500K_2M)
                                  ? ACAN2517FDSettings::NormalFD
                                  : ACAN2517FDSettings::Normal20B;
    settings.mDriverTransmitFIFOSize = 16;
    settings.mDriverReceiveFIFOSize = 32;

    ACAN2517FDFilters filters;
    // Hardware acceptance filter in MCP2518FD silicon: accept only 11-bit diagnostic
    // IDs 0x700..0x7FF (covers 0x758, 0x7B8, 0x7C8, 0x7CC, 0x7E8..0x7EF) so 500+ Hz
    // powertrain broadcast frames never flood the RX FIFO or lock INT low on live cars.
    filters.appendFilter(kStandard, 0x700UL, 0x700UL, nullptr);

    s_activeCanInstance = &can_;
    const uint32_t err = can_.begin(settings, &CanDriver::isrTrampoline, filters);
    diag_.acanErrorCode = err;

    if (err != 0) {
        diag_.initStatusText = describeAcanError(err);
        logf("[CAN] %s\n", diag_.initStatusText.c_str());
        return false;
    }

    diag_.canInitialized = true;
    diag_.initStatusText = String("READY (") + protocolModeLabel(mode) + ", " +
                           crystalLabel(diag_.detectedCrystal) + ")";
    refreshErrorCounters();
    logf("[CAN] MCP2518FD initialized: %s\n", diag_.initStatusText.c_str());
    return true;
}

bool CanDriver::begin(CanProtocolMode mode) {
    if (!probeSpiAndDetectCrystal()) {
        return false;
    }
    return initAcanController(mode);
}

void CanDriver::refreshErrorCounters() {
    if (!diag_.canInitialized) {
        return;
    }
    const uint32_t trec = can_.errorCounters();
    diag_.errorCountersReg = trec;
    diag_.rec = static_cast<uint8_t>(trec & 0xFFU);
    diag_.tec = static_cast<uint8_t>((trec >> 8) & 0xFFU);
}

void CanDriver::flushRx() {
    if (simulator_ != nullptr) {
        simulator_->clearRxQueue();
    }
    if (diag_.canInitialized) {
        if (digitalRead(kPinCanInt) == LOW && can_.mISRSemaphore != nullptr) {
            xSemaphoreGive(can_.mISRSemaphore);
            delay(1);
        }
        CANFDMessage discard;
        while (can_.receive(discard)) {
            // drain stale frames
        }
    }
}

bool CanDriver::sendFrame(const CanFrame& frame, String* blockOrErrorOut) {
    // Hard safety enforcement on EVERY outgoing frame (both live bus and simulator)
    const SafetyDecision decision =
        safety_.validateCanTxFrame(frame.id, frame.extended, frame.fd, frame.data, frame.len);
    if (!decision.allowed) {
        logf("[SAFETY BLOCK] TX ID=0x%03lX len=%u data0=0x%02X data1=0x%02X -> %s\n",
             static_cast<unsigned long>(frame.id),
             frame.len,
             frame.len > 0 ? frame.data[0] : 0,
             frame.len > 1 ? frame.data[1] : 0,
             decision.reason);
        if (blockOrErrorOut != nullptr) {
            *blockOrErrorOut = decision.reason;
        }
        return false;
    }

    if (simulationMode_) {
        if (simulator_ == nullptr) {
            if (blockOrErrorOut != nullptr) {
                *blockOrErrorOut = "Simulation mode enabled but no simulator attached";
            }
            return false;
        }
        ++diag_.txCount;
        simulator_->onTxFrame(frame);
        return true;
    }

    if (!diag_.canInitialized) {
        if (blockOrErrorOut != nullptr) {
            *blockOrErrorOut = String("Physical CAN bus unavailable: ") + diag_.initStatusText;
        }
        return false;
    }

    CANFDMessage msg;
    msg.id = frame.id;
    msg.ext = frame.extended;
    if (frame.fd) {
        msg.type = frame.brs ? CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH
                             : CANFDMessage::CANFD_NO_BIT_RATE_SWITCH;
    } else {
        msg.type = CANFDMessage::CAN_DATA;
    }
    msg.len = (frame.len <= 64) ? frame.len : 64;
    if (msg.len > 0) {
        std::memcpy(msg.data, frame.data, msg.len);
    }

    if (digitalRead(kPinCanInt) == LOW && can_.mISRSemaphore != nullptr) {
        xSemaphoreGive(can_.mISRSemaphore);
    }

    const bool ok = can_.tryToSend(msg);
    if (ok) {
        ++diag_.txCount;
    } else {
        ++diag_.txErrors;
        if (blockOrErrorOut != nullptr) {
            *blockOrErrorOut = "ACAN2517FD transmit queue full or bus error";
        }
    }
    return ok;
}

bool CanDriver::receiveFrame(CanFrame& outFrame) {
    if (simulationMode_) {
        if (simulator_ != nullptr && simulator_->popRxFrame(outFrame)) {
            ++diag_.rxCount;
            return true;
        }
        return false;
    }

    if (!diag_.canInitialized) {
        return false;
    }

    // Watchdog against missed FALLING edge on active-low MCP2518FD INT pin
    if (digitalRead(kPinCanInt) == LOW && can_.mISRSemaphore != nullptr) {
        xSemaphoreGive(can_.mISRSemaphore);
    }

    CANFDMessage msg;
    if (!can_.receive(msg)) {
        return false;
    }

    outFrame.id = msg.id;
    outFrame.extended = msg.ext;
    outFrame.fd = (msg.type == CANFDMessage::CANFD_NO_BIT_RATE_SWITCH ||
                   msg.type == CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH);
    outFrame.brs = (msg.type == CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH);
    outFrame.len = (msg.len <= 64) ? msg.len : 64;
    if (outFrame.len > 0) {
        std::memcpy(outFrame.data, msg.data, outFrame.len);
    }
    ++diag_.rxCount;
    return true;
}

}  // namespace obd_mcp
