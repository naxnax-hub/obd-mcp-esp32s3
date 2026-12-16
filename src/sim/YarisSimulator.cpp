#include "YarisSimulator.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "config.h"

namespace obd_mcp {

namespace {
constexpr float kTwoPi = 6.28318530718f;

uint16_t encodeToyotaVoltage(float volts) {
    if (volts < 0.0f) volts = 0.0f;
    if (volts > 79.99f) volts = 79.99f;
    return static_cast<uint16_t>(std::lround((volts * 65535.0f) / 79.99f));
}

uint16_t encodeToyotaBatteryTemp(float tempC) {
    // Formula: tempC = (raw * 255.9 / 65535.0) - 50.0
    float shifted = tempC + 50.0f;
    if (shifted < 0.0f) shifted = 0.0f;
    if (shifted > 255.9f) shifted = 255.9f;
    return static_cast<uint16_t>(std::lround((shifted * 65535.0f) / 255.9f));
}
}  // namespace

YarisSimulator::YarisSimulator() = default;

float YarisSimulator::slowRipple(float amplitude, float periodSec, float phaseRad) const {
    const float tSec = static_cast<float>(millis()) * 0.001f;
    return amplitude * std::sin((kTwoPi * tSec / periodSec) + phaseRad);
}

void YarisSimulator::clearRxQueue() {
    rxQueue_.clear();
    pendingMf_.active = false;
    pendingMf_.payload.clear();
}

bool YarisSimulator::popRxFrame(CanFrame& outFrame) {
    if (rxQueue_.empty()) {
        return false;
    }
    outFrame = rxQueue_.front();
    rxQueue_.pop_front();
    return true;
}

void YarisSimulator::onTxFrame(const CanFrame& frame) {
    if (frame.extended || frame.len < 2) {
        return;
    }

    // Toyota Extended-Address Gateway (0x750 -> 0x758, e.g. sub 0x2A = TPMS)
    if (frame.id == 0x750UL && frame.len >= 3) {
        const uint8_t subAddr = frame.data[0];
        const uint8_t extPci = (frame.data[1] >> 4) & 0x0F;
        if (subAddr == 0x2AU && extPci == 0x0) {
            const uint8_t sfLen = frame.data[1] & 0x0F;
            if (sfLen >= 1 && sfLen <= 6 && frame.len >= static_cast<uint8_t>(sfLen + 2) &&
                frame.data[2] == 0x13U) {
                CanFrame resp;
                resp.id = 0x758UL;
                resp.extended = false;
                resp.fd = false;
                resp.brs = false;
                resp.len = 8;
                std::memset(resp.data, kIsoTpPaddingByte, sizeof(resp.data));
                resp.data[0] = 0x2AU;
                resp.data[1] = 0x02U;
                resp.data[2] = 0x53U;
                resp.data[3] = 0x00U;
                rxQueue_.push_back(resp);
            }
        }
        return;
    }

    const uint8_t pciType = (frame.data[0] >> 4) & 0x0F;
    if (pciType == 0x0) {
        const uint8_t sfLen = frame.data[0] & 0x0F;
        if (sfLen >= 1 && sfLen <= 7 && frame.len >= static_cast<uint8_t>(sfLen + 1)) {
            handleSingleFrameRequest(frame.id, &frame.data[1], sfLen);
        }
    } else if (pciType == 0x3) {
        handleFlowControl(frame.id, frame.data, frame.len);
    }
}

void YarisSimulator::handleFlowControl(uint32_t txId, const uint8_t* data, uint8_t len) {
    if (!pendingMf_.active || len < 3) {
        return;
    }
    if (txId != pendingMf_.expectedFcTxId) {
        return;
    }

    const uint8_t flowStatus = data[0] & 0x0F;
    if (flowStatus == 0x02) {
        // Overflow -> abort transfer
        pendingMf_.active = false;
        pendingMf_.payload.clear();
        return;
    }
    if (flowStatus != 0x00) {
        // WAIT (0x01) -> keep waiting
        return;
    }

    const uint8_t blockSize = data[1];  // 0 = send all remaining Consecutive Frames
    uint8_t framesSentInBlock = 0;

    while (pendingMf_.offset < pendingMf_.payload.size()) {
        CanFrame cf;
        cf.id = pendingMf_.responseRxId;
        cf.extended = false;
        cf.fd = false;
        cf.brs = false;
        cf.len = 8;
        std::memset(cf.data, kIsoTpPaddingByte, sizeof(cf.data));

        cf.data[0] = static_cast<uint8_t>(0x20U | (pendingMf_.nextSn & 0x0FU));
        const size_t remaining = pendingMf_.payload.size() - pendingMf_.offset;
        const size_t chunk = std::min<size_t>(7, remaining);
        std::memcpy(&cf.data[1], &pendingMf_.payload[pendingMf_.offset], chunk);

        rxQueue_.push_back(cf);
        pendingMf_.offset += chunk;
        pendingMf_.nextSn = static_cast<uint8_t>((pendingMf_.nextSn + 1U) & 0x0FU);
        ++framesSentInBlock;

        if (blockSize > 0 && framesSentInBlock >= blockSize) {
            return;  // Wait for next FC
        }
    }

    pendingMf_.active = false;
    pendingMf_.payload.clear();
}

void YarisSimulator::enqueueIsoTpResponse(uint32_t requestTxId,
                                          uint32_t rxId,
                                          const std::vector<uint8_t>& payload) {
    if (payload.empty()) {
        return;
    }

    if (payload.size() <= 7) {
        CanFrame sf;
        sf.id = rxId;
        sf.extended = false;
        sf.fd = false;
        sf.brs = false;
        sf.len = 8;
        std::memset(sf.data, kIsoTpPaddingByte, sizeof(sf.data));
        sf.data[0] = static_cast<uint8_t>(payload.size() & 0x0FU);
        std::memcpy(&sf.data[1], payload.data(), payload.size());
        rxQueue_.push_back(sf);
        return;
    }

    // Multi-frame: push ISO-TP First Frame (0x1x) and wait for Flow Control (0x30)
    CanFrame ff;
    ff.id = rxId;
    ff.extended = false;
    ff.fd = false;
    ff.brs = false;
    ff.len = 8;
    std::memset(ff.data, kIsoTpPaddingByte, sizeof(ff.data));

    const size_t totalLen = payload.size();
    ff.data[0] = static_cast<uint8_t>(0x10U | ((totalLen >> 8) & 0x0FU));
    ff.data[1] = static_cast<uint8_t>(totalLen & 0xFFU);
    std::memcpy(&ff.data[2], payload.data(), 6);
    rxQueue_.push_back(ff);

    pendingMf_.active = true;
    pendingMf_.responseRxId = rxId;
    pendingMf_.expectedFcTxId = (requestTxId == 0x7DFUL) ? (rxId - 0x08UL) : requestTxId;
    pendingMf_.payload = payload;
    pendingMf_.offset = 6;
    pendingMf_.nextSn = 1;
}

void YarisSimulator::enqueueNegativeResponse(uint32_t rxId, uint8_t reqSid, uint8_t nrc) {
    const std::vector<uint8_t> neg = {0x7F, reqSid, nrc};
    enqueueIsoTpResponse(rxId - 0x08UL, rxId, neg);
}

void YarisSimulator::handleSingleFrameRequest(uint32_t txId, const uint8_t* payload, size_t len) {
    const uint8_t sid = payload[0];

    // Determine responding ECU address
    uint32_t rxId = 0;
    if (txId == 0x7DFUL) {
        // Functional broadcast: route PID 0x5B (HV SOC) to HV ECU 0x7EA, others to ECM 0x7E8
        if (sid == 0x01 && len >= 2 && payload[1] == 0x5B) {
            rxId = 0x7EAUL;
        } else {
            rxId = 0x7E8UL;
        }
    } else if (txId == 0x7E0UL || txId == 0x7E2UL ||
               txId == 0x7B0UL || txId == 0x7C0UL || txId == 0x7C4UL) {
        rxId = txId + 0x08UL;
    } else {
        // Non-existent ECU on Yaris Hybrid -> silence (timeout)
        return;
    }

    // UDS TesterPresent (0x3E)
    if (sid == 0x3E) {
        enqueueIsoTpResponse(txId, rxId, {0x7E, 0x00});
        return;
    }

    // OBD-II Mode 0x01 (Current Data)
    if (sid == 0x01 && len >= 2) {
        bool supported = false;
        const auto resp = buildMode01Response(txId, payload[1], supported);
        if (supported) {
            enqueueIsoTpResponse(txId, rxId, resp);
        } else {
            enqueueNegativeResponse(rxId, sid, 0x12);  // SubFunctionNotSupported
        }
        return;
    }

    // OBD-II Mode 0x03 (Stored / Active DTCs)
    if (sid == 0x03) {
        enqueueIsoTpResponse(txId, rxId, buildMode03Response(txId));
        return;
    }

    // OBD-II Mode 0x04 (Clear DTCs — Stage 2 bench test)
    if (sid == 0x04) {
        if (txId == 0x7DFUL || txId == 0x7E2UL) {
            pendingHvDtcPresent_ = false;
        }
        enqueueIsoTpResponse(txId, rxId, {0x44});
        return;
    }

    // OBD-II Mode 0x07 (Pending DTCs)
    if (sid == 0x07) {
        enqueueIsoTpResponse(txId, rxId, buildMode07Response(txId));
        return;
    }

    // OBD-II Mode 0x0A (Permanent DTCs)
    if (sid == 0x0A) {
        enqueueIsoTpResponse(txId, rxId, {0x4A, 0x00});
        return;
    }

    // Toyota KWP2000 Mode 0x13 / 0x18 (Chassis & Body DTCs on ABS / Cluster / A/C)
    if (sid == 0x13) {
        enqueueIsoTpResponse(txId, rxId, {0x53, 0x00});
        return;
    }
    if (sid == 0x18) {
        enqueueIsoTpResponse(txId, rxId, {0x58, 0x00});
        return;
    }

    // OBD-II Mode 0x09 (Vehicle Information, e.g., VIN)
    if (sid == 0x09 && len >= 2) {
        bool supported = false;
        const auto resp = buildMode09Response(payload[1], supported);
        if (supported) {
            enqueueIsoTpResponse(txId, rxId, resp);
        } else {
            enqueueNegativeResponse(rxId, sid, 0x12);
        }
        return;
    }

    // Toyota Enhanced Mode 0x21 (ReadDataByLocalIdentifier)
    if (sid == 0x21 && len >= 2) {
        bool supported = false;
        const auto resp = buildToyotaMode21Response(txId, payload[1], supported);
        if (supported) {
            enqueueIsoTpResponse(txId, rxId, resp);
        } else {
            enqueueNegativeResponse(rxId, sid, 0x31);  // RequestOutOfRange
        }
        return;
    }

    // Toyota Mode 0x30 (Active Test / IO Control — HV battery cooling fan on 0x7E2)
    if (sid == 0x30 && txId == 0x7E2UL && len >= 4 && payload[1] == 0x81) {
        const uint8_t opt = payload[2];
        const uint8_t step = payload[3];
        if (step <= 6U && (opt == 0x06U || opt == 0x00U)) {
            simHvFanStep_ = step;
            enqueueIsoTpResponse(txId, rxId, {0x70, 0x81, opt, step});
        } else {
            enqueueNegativeResponse(rxId, sid, 0x31);
        }
        return;
    }

    // Toyota / UDS Mode 0x31 (RoutineControl — ABS/VSC zero-point calibration on 0x7B0)
    if (sid == 0x31 && txId == 0x7B0UL && len >= 2) {
        enqueueIsoTpResponse(txId, rxId, {0x71, payload[1], 0x00});
        return;
    }

    // UDS Mode 0x22 (ReadDataByIdentifier — future 2023-2026 vehicle compatibility test)
    if (sid == 0x22 && len >= 3 && payload[1] == 0xF1 && payload[2] == 0x90) {
        // DID 0xF190 = VIN (17 ASCII chars -> multi-frame ISO-TP!)
        const char* vin = "VNKKD3D300A123456";
        std::vector<uint8_t> resp = {0x62, 0xF1, 0x90};
        resp.insert(resp.end(), vin, vin + 17);
        enqueueIsoTpResponse(txId, rxId, resp);
        return;
    }

    enqueueNegativeResponse(rxId, sid, 0x11);  // ServiceNotSupported
}

std::vector<uint8_t> YarisSimulator::buildMode01Response(uint32_t targetTxId,
                                                         uint8_t pid,
                                                         bool& supported) {
    (void)targetTxId;
    supported = true;

    switch (pid) {
        case 0x00:
            // Supported PIDs [01..20]: 04, 05, 0B, 0C, 0D, 0F, 10, 11, 1F
            return {0x41, 0x00, 0x18, 0x3A, 0x80, 0x02};

        case 0x04: {  // Calculated Engine Load (~18% during idle warm-up, or 0% EV)
            const uint8_t load = static_cast<uint8_t>(std::lround((14.5f + slowRipple(2.5f, 18.0f)) * 2.55f));
            return {0x41, 0x04, load};
        }

        case 0x05: {  // Engine Coolant Temp (~74 C)
            const uint8_t ect = static_cast<uint8_t>(std::lround(74.0f + slowRipple(1.5f, 45.0f)) + 40);
            return {0x41, 0x05, ect};
        }

        case 0x0B:  // Intake Manifold Pressure (34 kPa)
            return {0x41, 0x0B, 34};

        case 0x0C: {  // Engine RPM (0 rpm in READY EV standstill — authentic Yaris Hybrid idle!)
            const uint16_t raw = 0;  // 0 rpm in EV mode
            return {0x41, 0x0C, static_cast<uint8_t>(raw >> 8), static_cast<uint8_t>(raw & 0xFF)};
        }

        case 0x0D:  // Vehicle Speed (strictly 0 km/h — bench parked!)
            return {0x41, 0x0D, 0x00};

        case 0x0F:  // Intake Air Temperature (24 C)
            return {0x41, 0x0F, static_cast<uint8_t>(24 + 40)};

        case 0x10: {  // MAF Air Flow Rate (0.00 g/s in EV idle)
            return {0x41, 0x10, 0x00, 0x00};
        }

        case 0x11:  // Throttle Position (~14.9%)
            return {0x41, 0x11, 0x26};

        case 0x1F: {  // Run Time Since Start (seconds)
            const uint16_t sec = static_cast<uint16_t>((millis() / 1000UL) & 0xFFFFUL);
            return {0x41, 0x1F, static_cast<uint8_t>(sec >> 8), static_cast<uint8_t>(sec & 0xFF)};
        }

        case 0x2F:  // Fuel Tank Level (~68%)
            return {0x41, 0x2F, 0xAD};

        case 0x42: {  // Control Module Voltage (12V Aux rail ~14.12 V in READY mode)
            const float v12 = 14.12f + slowRipple(0.05f, 15.0f);
            const uint16_t mv = static_cast<uint16_t>(std::lround(v12 * 1000.0f));
            return {0x41, 0x42, static_cast<uint8_t>(mv >> 8), static_cast<uint8_t>(mv & 0xFF)};
        }

        case 0x46:  // Ambient Air Temp (21 C)
            return {0x41, 0x46, static_cast<uint8_t>(21 + 40)};

        case 0x5B: {  // Hybrid Battery Pack SOC (~61.2%)
            const float soc = 61.2f + slowRipple(0.8f, 60.0f);
            const uint8_t raw = static_cast<uint8_t>(std::lround(soc * 2.55f));
            return {0x41, 0x5B, raw};
        }

        default:
            supported = false;
            return {};
    }
}

std::vector<uint8_t> YarisSimulator::buildMode03Response(uint32_t targetTxId) {
    (void)targetTxId;
    // Healthy car: 0 active / confirmed DTCs on both ECM (0x7E0) and HV ECU (0x7E2)
    return {0x43, 0x00};
}

std::vector<uint8_t> YarisSimulator::buildMode07Response(uint32_t targetTxId) {
    if (targetTxId == 0x7E2UL && pendingHvDtcPresent_) {
        // Simulated informational pending hybrid DTC on HV ECU (P0A7F) so bench tests
        // can verify Mode 0x07 DTC parsing and Stage 2 Mode 0x04 clearing end-to-end.
        // P0A7F = 0b00 (P) | 0x0A, 0x7F -> bytes 0x0A, 0x7F
        return {0x47, 0x01, 0x0A, 0x7F};
    }
    return {0x47, 0x00};
}

std::vector<uint8_t> YarisSimulator::buildMode09Response(uint8_t pid, bool& supported) {
    if (pid == 0x02) {
        // Multi-frame Mode 09 PID 02 VIN (20 bytes -> FF + FC 0x30 + 2x CF!)
        supported = true;
        const char* vin = "VNKKD3D300A123456";  // Toyota Yaris Hybrid (France) format
        std::vector<uint8_t> resp = {0x49, 0x02, 0x01};
        resp.insert(resp.end(), vin, vin + 17);
        return resp;
    }
    supported = false;
    return {};
}

std::vector<uint8_t> YarisSimulator::buildToyotaMode21Response(uint32_t targetTxId,
                                                               uint8_t pid,
                                                               bool& supported) {
    supported = true;

    // HV Control ECU (0x7E2 -> 0x7EA) — layouts verified on live 2017 Toyota Yaris Hybrid XP130
    if (targetTxId == 0x7E2UL) {
        if (pid == 0x81) {
            // 10 NiMH Block Voltages + 4 trailing bytes (total 26 bytes -> FF + FC + 3 CFs)
            static constexpr float kBaseBlockVolts[10] = {
                15.18f, 15.15f, 15.14f, 15.12f, 15.09f,
                15.10f, 15.13f, 15.16f, 15.17f, 15.19f
            };
            std::vector<uint8_t> resp;
            resp.reserve(26);
            resp.push_back(0x61);
            resp.push_back(0x81);
            float packSumV = 0.0f;
            for (int i = 0; i < 10; ++i) {
                const float v = kBaseBlockVolts[i] +
                                slowRipple(0.015f, 25.0f + i * 2.0f, static_cast<float>(i) * 0.6f);
                packSumV += v;
                const uint16_t raw = encodeToyotaVoltage(v);
                resp.push_back(static_cast<uint8_t>((raw >> 8) & 0xFF));
                resp.push_back(static_cast<uint8_t>(raw & 0xFF));
            }
            // Trailing status + pack voltage (0.1 V/LSB), matching live NHP130 26-byte payload
            const uint16_t totalDeciV = static_cast<uint16_t>(std::lround(packSumV * 10.0f));
            resp.push_back(0xAE);
            resp.push_back(0x76);
            resp.push_back(static_cast<uint8_t>((totalDeciV >> 8) & 0xFF));
            resp.push_back(static_cast<uint8_t>(totalDeciV & 0xFF));
            return resp;
        }

        if (pid == 0x95) {
            // 10 NiMH Block Internal Resistances (12 bytes -> multi-frame ISO-TP, 1 mOhm/LSB)
            return {0x61, 0x95, 20, 19, 19, 19, 19, 18, 19, 19, 19, 20};
        }

        if (pid == 0x87) {
            // HV Battery Pack Temperature Sensors (Intake + 3 pack thermistors, 10 bytes)
            const float tempsC[4] = {
                23.4f + slowRipple(0.3f, 50.0f, 0.0f),  // Intake air
                28.1f + slowRipple(0.4f, 55.0f, 0.5f),  // Pack sensor 1
                29.6f + slowRipple(0.4f, 60.0f, 1.0f),  // Pack sensor 2
                28.4f + slowRipple(0.3f, 52.0f, 1.5f)   // Pack sensor 3
            };
            std::vector<uint8_t> resp = {0x61, 0x87};
            for (float tc : tempsC) {
                const uint16_t raw = encodeToyotaBatteryTemp(tc);
                resp.push_back(static_cast<uint8_t>((raw >> 8) & 0xFF));
                resp.push_back(static_cast<uint8_t>(raw & 0xFF));
            }
            return resp;
        }

        if (pid == 0x70) {
            // MG1 Inverter Temperature (6 bytes, A - 40 C)
            const uint8_t mg1Inv = static_cast<uint8_t>(std::lround(34.0f + slowRipple(1.0f, 40.0f)) + 40);
            return {0x61, 0x70, mg1Inv, mg1Inv, mg1Inv, 0x00};
        }

        if (pid == 0x71) {
            // MG2 Inverter Temperature (6 bytes, A - 40 C)
            const uint8_t mg2Inv = static_cast<uint8_t>(std::lround(35.0f + slowRipple(1.2f, 42.0f)) + 40);
            return {0x61, 0x71, mg2Inv, mg2Inv, mg2Inv, 0x00};
        }

        if (pid == 0x74) {
            // Boost Converter Temperature (A - 40 C) + VL/VH Voltages (0.5 V/LSB), 11 bytes
            const uint8_t conv = static_cast<uint8_t>(std::lround(33.0f + slowRipple(1.0f, 38.0f)) + 40);
            const uint16_t vlRaw = static_cast<uint16_t>(std::lround(151.0f * 2.0f));
            const uint16_t vhRaw = static_cast<uint16_t>(std::lround(152.5f * 2.0f));
            return {
                0x61, 0x74,
                conv, conv, conv, conv, 0x00,
                static_cast<uint8_t>((vlRaw >> 8) & 0xFF), static_cast<uint8_t>(vlRaw & 0xFF),
                static_cast<uint8_t>((vhRaw >> 8) & 0xFF), static_cast<uint8_t>(vhRaw & 0xFF)
            };
        }

        if (pid == 0x61) {
            // MG1 Motor Temperature (A - 40 C) + MG1 RPM (0 rpm = 0x8000 in EV standstill), 7 bytes
            const uint8_t mg1Mot = static_cast<uint8_t>(std::lround(38.0f + slowRipple(1.0f, 45.0f)) + 40);
            return {0x61, 0x61, mg1Mot, mg1Mot, mg1Mot, 0x80, 0x00};
        }

        if (pid == 0x62) {
            // MG2 Motor Temperature (A - 40 C) + MG2 RPM (0 rpm = 0x8000 in EV standstill), 7 bytes
            const uint8_t mg2Mot = static_cast<uint8_t>(std::lround(37.0f + slowRipple(1.0f, 48.0f)) + 40);
            return {0x61, 0x62, mg2Mot, mg2Mot, mg2Mot, 0x80, 0x00};
        }

        if (pid == 0x75) {
            // Auxiliary 12V voltage in bytes [5..6] (mV, / 1000.0 V), 8 bytes matching live Yaris
            const float aux12V = 14.35f + slowRipple(0.04f, 15.0f);
            const uint16_t auxMv = static_cast<uint16_t>(std::lround(aux12V * 1000.0f));
            return {
                0x61, 0x75,
                0x20, 0x10, 0x8B,
                static_cast<uint8_t>((auxMv >> 8) & 0xFF),
                static_cast<uint8_t>(auxMv & 0xFF),
                0x80
            };
        }

        if (pid == 0x8A) {
            // HV Battery Pack Current mirror (6 bytes)
            const float packCurrA = 1.65f + slowRipple(0.25f, 12.0f);  // >0 = discharging
            const uint16_t currRaw = static_cast<uint16_t>(std::lround((packCurrA + 327.68f) * 100.0f));
            return {
                0x61, 0x8A,
                static_cast<uint8_t>((currRaw >> 8) & 0xFF),
                static_cast<uint8_t>(currRaw & 0xFF),
                0x00, 0x00
            };
        }

        if (pid == 0x8E) {
            // HV Battery Cooling Fan Voltage (verified live XP130: raw * 20.0 / 255.0 V)
            // Step 0=0V, Step 4=0x7F (~9.96V), Step 6=0xA2 (~12.71V)
            static constexpr uint8_t kSimFanVoltRaw[7] = {0x00, 0x30, 0x4A, 0x64, 0x7F, 0x91, 0xA2};
            const uint8_t idx = (simHvFanStep_ <= 6U) ? simHvFanStep_ : 0U;
            return {0x61, 0x8E, kSimFanVoltRaw[idx]};
        }

        if (pid == 0x98) {
            // HV Battery Pack Current, WIN/WOUT Limits, Delta-SOC & SOC stats (10 bytes)
            // Techstream convention: >0 = discharging in EV READY standstill (~ +1.65 A)
            const float packCurrA = 1.65f + slowRipple(0.25f, 12.0f);
            const uint16_t currRaw = static_cast<uint16_t>(std::lround((packCurrA + 327.68f) * 100.0f));
            return {
                0x61, 0x98,
                static_cast<uint8_t>((currRaw >> 8) & 0xFF),
                static_cast<uint8_t>(currRaw & 0xFF),
                0x64,  // WIN charge limit: (100/2) - 64 = -14.0 kW
                0x9A,  // WOUT discharge limit: (154/2) - 64 = +13.0 kW
                0x00,  // Delta-SOC: 0.0%
                0x7A,  // SOC after IG-ON: 61.0% (122 * 0.5)
                0x7B,  // SOC Max: 61.5%
                0x78   // SOC Min: 60.0%
            };
        }
    }

    // ABS / VSC ECU (0x7B0 -> 0x7B8) — verified live PIDs on 2017 Yaris Hybrid
    if (targetTxId == 0x7B0UL) {
        if (pid == 0x03) {
            return {0x61, 0x03, 0x00, 0x00, 0x00, 0x00};  // 4 wheel speeds = 0 km/h
        }
        if (pid == 0x04) {
            return {0x61, 0x04, 0x2E, 0xD1, 0xA9, 0x19};  // ECB brake stroke, accumulator, PMC1
        }
        if (pid == 0x06) {
            return {0x61, 0x06, 0x80, 0x80, 0x80, 0x00};  // Yaw=0 dps, Steering=0.0 deg
        }
        if (pid == 0x47) {
            return {0x61, 0x47, 0x00, 0x00, 0x80, 0x80, 0x00};  // Steering/yaw sensor bank
        }
        if (pid == 0x01) {
            return {0x61, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        }
    }

    // Combination Meter (0x7C0 -> 0x7C8) — verified live XP130
    if (targetTxId == 0x7C0UL) {
        if (pid == 0x29) {
            return {0x61, 0x29, 0x19};  // 12.5 L (0.5 L/LSB)
        }
        if (pid == 0x23) {
            return {0x61, 0x23, 0x21};  // 13.0 C (A - 20 C)
        }
    }

    supported = false;
    return {};
}

}  // namespace obd_mcp
