#include "ObdProtocol.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>

namespace obd_mcp {

ObdProtocol::ObdProtocol(IsoTpTransport& isotp, const CanDriver& can)
    : isotp_(isotp), can_(can) {}

String ObdProtocol::decodeDtcWord(uint16_t word) {
    static constexpr char kPrefixes[4] = {'P', 'C', 'B', 'U'};
    const char prefix = kPrefixes[(word >> 14) & 0x03U];
    const uint8_t d1 = static_cast<uint8_t>((word >> 12) & 0x03U);
    const uint8_t d2 = static_cast<uint8_t>((word >> 8) & 0x0FU);
    const uint8_t d3 = static_cast<uint8_t>((word >> 4) & 0x0FU);
    const uint8_t d4 = static_cast<uint8_t>(word & 0x0FU);

    char buf[8];
    std::snprintf(buf, sizeof(buf), "%c%u%X%X%X", prefix, d1, d2, d3, d4);
    return String(buf);
}

String ObdProtocol::bytesToHex(const std::vector<uint8_t>& bytes) {
    String out;
    out.reserve(bytes.size() * 3);
    char buf[4];
    for (size_t i = 0; i < bytes.size(); ++i) {
        std::snprintf(buf, sizeof(buf), i == 0 ? "%02X" : " %02X", bytes[i]);
        out += buf;
    }
    return out;
}

bool ObdProtocol::parseHexBytes(const String& hexStr, std::vector<uint8_t>& outBytes) {
    outBytes.clear();
    String cleaned;
    cleaned.reserve(hexStr.length());

    for (size_t i = 0; i < hexStr.length(); ++i) {
        const char c = hexStr[i];
        if (std::isxdigit(static_cast<unsigned char>(c))) {
            cleaned += c;
        } else if (c == ' ' || c == ',' || c == ':' || c == '-' || c == '\t') {
            continue;
        } else if ((c == 'x' || c == 'X') && (cleaned.length() % 2 == 1) &&
                   cleaned[cleaned.length() - 1] == '0') {
            // Support "0x21 0x81" style tokens by stripping the leading "0" before 'x'
            cleaned.remove(cleaned.length() - 1);
        } else {
            return false;
        }
    }

    if (cleaned.length() == 0 || (cleaned.length() % 2) != 0) {
        return false;
    }

    outBytes.reserve(cleaned.length() / 2);
    for (size_t i = 0; i < cleaned.length(); i += 2) {
        char pair[3] = {cleaned[i], cleaned[i + 1], '\0'};
        outBytes.push_back(static_cast<uint8_t>(std::strtoul(pair, nullptr, 16)));
    }
    return true;
}

void ObdProtocol::decodeKnownMode01Pid(ObdPidReading& r, const uint8_t* d, size_t len) {
    if (len < 1) {
        r.name = "Unknown PID";
        return;
    }
    const uint8_t A = d[0];
    const uint8_t B = (len >= 2) ? d[1] : 0;

    switch (r.pid) {
        case 0x04:
            r.name = "Calculated Engine Load";
            r.unit = "%";
            r.value = (A * 100.0f) / 255.0f;
            r.hasNumericValue = true;
            break;
        case 0x05:
            r.name = "Engine Coolant Temperature";
            r.unit = "C";
            r.value = static_cast<float>(A) - 40.0f;
            r.hasNumericValue = true;
            break;
        case 0x0B:
            r.name = "Intake Manifold Absolute Pressure";
            r.unit = "kPa";
            r.value = static_cast<float>(A);
            r.hasNumericValue = true;
            break;
        case 0x0C:
            r.name = "Engine RPM";
            r.unit = "rpm";
            if (len >= 2) {
                r.value = static_cast<float>((static_cast<uint16_t>(A) << 8) | B) / 4.0f;
                r.hasNumericValue = true;
            }
            break;
        case 0x0D:
            r.name = "Vehicle Speed";
            r.unit = "km/h";
            r.value = static_cast<float>(A);
            r.hasNumericValue = true;
            break;
        case 0x0F:
            r.name = "Intake Air Temperature";
            r.unit = "C";
            r.value = static_cast<float>(A) - 40.0f;
            r.hasNumericValue = true;
            break;
        case 0x10:
            r.name = "MAF Air Flow Rate";
            r.unit = "g/s";
            if (len >= 2) {
                r.value = static_cast<float>((static_cast<uint16_t>(A) << 8) | B) / 100.0f;
                r.hasNumericValue = true;
            }
            break;
        case 0x11:
            r.name = "Throttle Position";
            r.unit = "%";
            r.value = (A * 100.0f) / 255.0f;
            r.hasNumericValue = true;
            break;
        case 0x1F:
            r.name = "Run Time Since Engine Start";
            r.unit = "s";
            if (len >= 2) {
                r.value = static_cast<float>((static_cast<uint16_t>(A) << 8) | B);
                r.hasNumericValue = true;
            }
            break;
        case 0x2F:
            r.name = "Fuel Tank Level Input";
            r.unit = "%";
            r.value = (A * 100.0f) / 255.0f;
            r.hasNumericValue = true;
            break;
        case 0x42:
            r.name = "Control Module Voltage";
            r.unit = "V";
            if (len >= 2) {
                r.value = static_cast<float>((static_cast<uint16_t>(A) << 8) | B) / 1000.0f;
                r.hasNumericValue = true;
            }
            break;
        case 0x46:
            r.name = "Ambient Air Temperature";
            r.unit = "C";
            r.value = static_cast<float>(A) - 40.0f;
            r.hasNumericValue = true;
            break;
        case 0x5B:
            r.name = "Hybrid Battery Pack Remaining Life (SOC)";
            r.unit = "%";
            r.value = (A * 100.0f) / 255.0f;
            r.hasNumericValue = true;
            break;
        default: {
            char buf[24];
            std::snprintf(buf, sizeof(buf), "OBD-II Mode 01 PID 0x%02X", r.pid);
            r.name = buf;
            r.unit = "raw";
            r.hasNumericValue = false;
            break;
        }
    }
}

ObdPidReading ObdProtocol::readMode01Pid(uint8_t pid, uint32_t txId) {
    ObdPidReading reading;
    reading.txId = txId;
    reading.pid = pid;

    const uint8_t req[2] = {0x01, pid};
    const IsoTpResponse resp = isotp_.transceive(txId, 0, req, sizeof(req));
    reading.blockedBySafety = resp.blockedBySafety;
    reading.rxId = resp.rxCanId;
    reading.framesReceived = resp.framesReceived;

    if (!resp.ok) {
        reading.error = resp.error;
        return reading;
    }
    if (resp.payload.size() < 3 || resp.payload[0] != 0x41 || resp.payload[1] != pid) {
        reading.error = "Unexpected Mode 0x01 response format";
        reading.rawBytes = resp.payload;
        return reading;
    }

    reading.rawBytes.assign(resp.payload.begin() + 2, resp.payload.end());
    decodeKnownMode01Pid(reading, reading.rawBytes.data(), reading.rawBytes.size());
    reading.ok = true;
    return reading;
}

bool ObdProtocol::scanEcuDtcs(uint32_t txId,
                              const char* ecuName,
                              uint8_t mode,
                              const char* category,
                              std::vector<DtcEntry>& outList) {
    const uint8_t req[1] = {mode};
    const IsoTpResponse resp = isotp_.transceive(txId, txId + 0x08UL, req, sizeof(req));
    if (!resp.ok || resp.payload.empty()) {
        return false;
    }
    const uint8_t expectedPosSid = static_cast<uint8_t>(mode + 0x40U);
    if (resp.payload[0] != expectedPosSid) {
        return false;
    }

    // ISO 15765-4 CAN format: [0x43/0x47, numDtcs, hi1, lo1, hi2, lo2, ...]
    if (resp.payload.size() < 2) {
        return true;
    }
    const uint8_t declaredCount = resp.payload[1];
    size_t idx = 2;
    uint8_t parsed = 0;

    while ((idx + 1) < resp.payload.size() && parsed < declaredCount) {
        const uint16_t word =
            (static_cast<uint16_t>(resp.payload[idx]) << 8) | resp.payload[idx + 1];
        idx += 2;
        ++parsed;
        if (word == 0x0000U) {
            continue;
        }
        DtcEntry entry;
        entry.code = decodeDtcWord(word);
        entry.category = category;
        entry.ecuName = ecuName;
        entry.rxCanId = resp.rxCanId;
        entry.rawWord = word;
        outList.push_back(entry);
    }
    return true;
}

bool ObdProtocol::scanToyotaKwpDtcs(uint32_t txId,
                                    int16_t extTargetAddr,
                                    const char* ecuName,
                                    std::vector<DtcEntry>& outActive,
                                    std::vector<DtcEntry>& outHistory,
                                    EcuDtcStatus& outStatus) {
    outStatus.ecuName = ecuName;
    outStatus.txCanId = txId;
    outStatus.rxCanId = txId + 0x08UL;
    outStatus.responded = false;
    outStatus.dtcCount = 0;

    auto parseKwp53 = [&](const std::vector<uint8_t>& payload,
                          uint32_t rxId,
                          const char* category,
                          std::vector<DtcEntry>& targetList) -> uint8_t {
        if (payload.empty() || payload[0] != 0x53U) {
            return 0;
        }
        if (payload.size() == 2 && payload[1] == 0x00U) {
            return 0;
        }
        size_t idx = 1;
        size_t maxPairs = (payload.size() - 1) / 2;
        if (payload.size() >= 2 &&
            payload.size() == (2U + 2U * static_cast<size_t>(payload[1]))) {
            idx = 2;
            maxPairs = payload[1];
        }
        uint8_t added = 0;
        for (size_t i = 0; i < maxPairs && (idx + 1) < payload.size(); ++i, idx += 2) {
            const uint16_t word =
                (static_cast<uint16_t>(payload[idx]) << 8) | payload[idx + 1];
            if (word == 0x0000U) {
                continue;
            }
            DtcEntry entry;
            entry.code = decodeDtcWord(word);
            entry.category = category;
            entry.ecuName = ecuName;
            entry.rxCanId = rxId;
            entry.rawWord = word;
            targetList.push_back(entry);
            ++added;
        }
        return added;
    };

    // 1. Prefer split Current (13 81) + History (13 82) when supported (Cluster, A/C, TPMS)
    {
        const uint8_t reqCur[2] = {0x13, 0x81};
        const IsoTpResponse rCur =
            isotp_.transceive(txId, txId + 0x08UL, reqCur, sizeof(reqCur), 450UL, extTargetAddr);
        if (rCur.ok && !rCur.payload.empty() && rCur.payload[0] == 0x53U) {
            outStatus.responded = true;
            outStatus.rxCanId = rCur.rxCanId;
            outStatus.protocol = "KWP 13 81/82";
            outStatus.dtcCount += parseKwp53(rCur.payload, rCur.rxCanId, "active", outActive);
            String rawCombined = "cur:" + bytesToHex(rCur.payload);

            const uint8_t reqHist[2] = {0x13, 0x82};
            const IsoTpResponse rHist =
                isotp_.transceive(txId, txId + 0x08UL, reqHist, sizeof(reqHist), 450UL, extTargetAddr);
            if (rHist.ok && !rHist.payload.empty() && rHist.payload[0] == 0x53U) {
                outStatus.dtcCount += parseKwp53(rHist.payload, rHist.rxCanId, "history", outHistory);
                rawCombined += " | hist:" + bytesToHex(rHist.payload);
            }
            outStatus.rawHex = rawCombined;
            return true;
        }
    }

    // 2. Fallback: Toyota combined Mode 13 80 / plain Mode 13 / KWP 18 02 FF 00 (e.g. ABS 0x7B0)
    struct KwpAttempt {
        const uint8_t bytes[4];
        size_t len;
        const char* label;
    };
    static constexpr KwpAttempt kAttempts[] = {
        {{0x13, 0x80, 0x00, 0x00}, 2, "KWP 13 80"},
        {{0x13, 0x00, 0x00, 0x00}, 1, "KWP 13"},
        {{0x18, 0x02, 0xFF, 0x00}, 4, "KWP 18 02 FF 00"}
    };

    for (const auto& att : kAttempts) {
        const IsoTpResponse resp =
            isotp_.transceive(txId, txId + 0x08UL, att.bytes, att.len, 450UL, extTargetAddr);
        if (!resp.ok || resp.payload.empty()) {
            if (resp.negativeResponse) {
                outStatus.rawHex = bytesToHex(resp.payload);
                outStatus.protocol = att.label;
            }
            continue;
        }

        outStatus.responded = true;
        outStatus.rxCanId = resp.rxCanId;
        outStatus.protocol = att.label;
        outStatus.rawHex = bytesToHex(resp.payload);

        if (resp.payload[0] == 0x53U) {
            outStatus.dtcCount += parseKwp53(resp.payload, resp.rxCanId, "active", outActive);
            return true;
        }
        if (resp.payload[0] == 0x58U && resp.payload.size() >= 2) {
            const uint8_t declaredCount = resp.payload[1];
            size_t idx = 2;
            for (uint8_t i = 0; i < declaredCount && (idx + 2) < resp.payload.size(); ++i, idx += 3) {
                const uint16_t word =
                    (static_cast<uint16_t>(resp.payload[idx]) << 8) | resp.payload[idx + 1];
                if (word == 0x0000U) {
                    continue;
                }
                DtcEntry entry;
                entry.code = decodeDtcWord(word);
                entry.category = "active";
                entry.ecuName = ecuName;
                entry.rxCanId = resp.rxCanId;
                entry.rawWord = word;
                outActive.push_back(entry);
                ++outStatus.dtcCount;
            }
            return true;
        }
    }

    return false;
}

DtcScanResult ObdProtocol::readDtcs() {
    DtcScanResult res;
    struct TargetEcu {
        uint32_t txId;
        int16_t extAddr;
        const char* name;
    };
    static constexpr TargetEcu kObdTargets[] = {
        {0x7E0UL, -1, "ECM"},
        {0x7E2UL, -1, "HV_ECU"}
    };

    for (const auto& ecu : kObdTargets) {
        EcuDtcStatus st;
        st.ecuName = ecu.name;
        st.txCanId = ecu.txId;
        st.rxCanId = ecu.txId + 0x08UL;
        st.protocol = "OBD-II 03/07";

        const size_t beforeActive = res.activeDtcs.size();
        const size_t beforePending = res.pendingDtcs.size();
        if (scanEcuDtcs(ecu.txId, ecu.name, 0x03, "active", res.activeDtcs)) {
            st.responded = true;
        }
        if (scanEcuDtcs(ecu.txId, ecu.name, 0x07, "pending", res.pendingDtcs)) {
            st.responded = true;
        }
        st.dtcCount = static_cast<uint8_t>(
            (res.activeDtcs.size() - beforeActive) + (res.pendingDtcs.size() - beforePending));
        if (st.responded) {
            ++res.ecusResponded;
        }
        res.ecuStatuses.push_back(st);
    }

    // Chassis, Safety, Body & TPMS ECUs on 2017 Toyota Yaris Hybrid (KWP2000 Mode 0x13 81/82 / 13 80)
    static constexpr TargetEcu kToyotaBodyTargets[] = {
        {0x7B0UL, -1,   "ABS_VSC"},
        {0x7C0UL, -1,   "CLUSTER"},
        {0x7C4UL, -1,   "AC_HVAC"},
        {0x780UL, -1,   "SRS_AIRBAG"},
        {0x7A1UL, -1,   "EPS"},
        {0x7D0UL, -1,   "TSS_CAMERA"},
        {0x750UL, 0x2A, "TPMS"},
        {0x750UL, 0x40, "MAIN_BODY"},
        {0x750UL, 0x90, "ENTRY_START"}
    };
    for (const auto& ecu : kToyotaBodyTargets) {
        EcuDtcStatus st;
        if (scanToyotaKwpDtcs(ecu.txId, ecu.extAddr, ecu.name, res.activeDtcs, res.historyDtcs, st)) {
            ++res.ecusResponded;
        }
        res.ecuStatuses.push_back(st);
    }

    res.ok = (res.ecusResponded > 0);
    if (!res.ok) {
        res.error = "No ECU responded to OBD-II (0x03/0x07) or Toyota KWP (0x13/0x18) DTC queries";
    }
    return res;
}

YarisHybridStatus ObdProtocol::readYarisHybridStatus() {
    YarisHybridStatus st;
    st.simulationMode = can_.isSimulationMode();

    constexpr uint32_t kHvTx = 0x7E2UL;
    constexpr uint32_t kHvRx = 0x7EAUL;

    // 1. Mode 0x21 PID 0x81 — 10 NiMH Block Voltages (Multi-frame ISO-TP: 26 bytes on NHP130)
    //    Verified live on 2017 Yaris Hybrid XP130: bytes [2..21] = 10x uint16 (raw * 79.99 / 65535 V)
    {
        const uint8_t req[2] = {0x21, 0x81};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 22 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x81) {
            st.hasBlockVoltages = true;
            st.packVoltageV = 0.0f;
            st.minBlockV = 999.0f;
            st.maxBlockV = 0.0f;

            for (int i = 0; i < 10; ++i) {
                const size_t pos = 2 + static_cast<size_t>(i * 2);
                const uint16_t raw =
                    (static_cast<uint16_t>(resp.payload[pos]) << 8) | resp.payload[pos + 1];
                const float volts = (static_cast<float>(raw) * 79.99f) / 65535.0f;
                st.blockVoltagesV[i] = volts;
                st.packVoltageV += volts;
                if (volts < st.minBlockV) {
                    st.minBlockV = volts;
                    st.minBlockNumber = static_cast<uint8_t>(i + 1);
                }
                if (volts > st.maxBlockV) {
                    st.maxBlockV = volts;
                    st.maxBlockNumber = static_cast<uint8_t>(i + 1);
                }
            }
            st.voltageSpreadV = st.maxBlockV - st.minBlockV;
        }
    }

    // 2. Mode 0x21 PID 0x95 — 10 NiMH Block Internal Resistances (Multi-frame ISO-TP: 12 bytes)
    //    Verified live on 2017 Yaris Hybrid XP130: bytes [2..11] = 10x uint8 (1 mOhm/LSB)
    {
        const uint8_t req[2] = {0x21, 0x95};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 12 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x95) {
            for (int i = 0; i < 10; ++i) {
                st.blockResistancesMohm[i] = resp.payload[2 + static_cast<size_t>(i)];
            }
            st.hasBlockResistances = true;
        }
    }

    // 3. Mode 0x21 PID 0x98 — HV Battery Pack Current, Power Limits (WIN/WOUT), Delta-SOC & SOC stats
    //    Verified live on 2017 Yaris Hybrid XP130 (10 bytes):
    //      [2..3] IB current: (raw / 100.0) - 327.68 A (Techstream: >0 discharging, <0 charging)
    //      [4]    WIN charge power limit:     (byte / 2.0) - 64.0 kW
    //      [5]    WOUT discharge power limit: (byte / 2.0) - 64.0 kW
    //      [6]    Delta SOC:                  byte * 0.5 %
    //      [7..9] SOC after IG-ON, Max, Min:  byte * 0.5 %
    {
        const uint8_t req[2] = {0x21, 0x98};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 4 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x98) {
            const uint16_t currRaw =
                (static_cast<uint16_t>(resp.payload[2]) << 8) | resp.payload[3];
            st.packCurrentA = (static_cast<float>(currRaw) / 100.0f) - 327.68f;
            st.hasPackCurrent = true;

            if (resp.payload.size() >= 7) {
                st.chargeLimitWinKw = (static_cast<float>(resp.payload[4]) * 0.5f) - 64.0f;
                st.dischargeLimitWoutKw = (static_cast<float>(resp.payload[5]) * 0.5f) - 64.0f;
                st.deltaSocPercent = static_cast<float>(resp.payload[6]) * 0.5f;
                st.hasPowerLimits = true;
            }
            if (resp.payload.size() >= 10) {
                st.socAfterIgOnPercent = static_cast<float>(resp.payload[7]) * 0.5f;
                st.socMaxPercent = static_cast<float>(resp.payload[8]) * 0.5f;
                st.socMinPercent = static_cast<float>(resp.payload[9]) * 0.5f;
                st.hasSocStats = true;
            }
        }
    }

    // 4. Real-time HV Battery SOC via standard Mode 0x01 PID 0x5B on HV ECU (0x7E2 -> 0x7EA)
    //    Verified live on 2017 Yaris Hybrid XP130 (identical to Mode 21 PID 01 last byte)
    {
        const ObdPidReading socPid = readMode01Pid(0x5B, kHvTx);
        st.totalIsoTpFrames += socPid.framesReceived;
        if (socPid.ok && socPid.hasNumericValue) {
            st.socPercent = socPid.value;
            st.hasSoc = true;
        }
    }

    // 5. Mode 0x21 PID 0x87 — HV Battery Pack Temperatures (Multi-frame ISO-TP: 10 bytes)
    //    Verified live on 2017 Yaris Hybrid XP130: 4x uint16 ((raw * 255.9 / 65535) - 50 C)
    {
        const uint8_t req[2] = {0x21, 0x87};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 10 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x87) {
            auto decodeTemp = [&](size_t offset) -> float {
                const uint16_t raw =
                    (static_cast<uint16_t>(resp.payload[offset]) << 8) | resp.payload[offset + 1];
                return ((static_cast<float>(raw) * 255.9f) / 65535.0f) - 50.0f;
            };
            st.batteryIntakeTempC = decodeTemp(2);
            st.batteryTempsC[0] = decodeTemp(4);
            st.batteryTempsC[1] = decodeTemp(6);
            st.batteryTempsC[2] = decodeTemp(8);
            st.hasBatteryTemps = true;
        }
    }

    // 6. Mode 0x21 PID 0x70 — MG1 Inverter Temperature (A - 40 C, verified live)
    {
        const uint8_t req[2] = {0x21, 0x70};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 3 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x70) {
            st.inverterMg1TempC = static_cast<float>(resp.payload[2]) - 40.0f;
            st.hasMg1InverterTemp = true;
        }
    }

    // 7. Mode 0x21 PID 0x71 — MG2 Inverter Temperature (A - 40 C, verified live)
    {
        const uint8_t req[2] = {0x21, 0x71};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 3 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x71) {
            st.inverterMg2TempC = static_cast<float>(resp.payload[2]) - 40.0f;
            st.hasMg2InverterTemp = true;
        }
    }

    // 8. Mode 0x21 PID 0x74 — Boost Converter Temperature (A - 40 C) + VL/VH Voltages (raw / 2 V)
    //    Verified live on 2017 Yaris Hybrid XP130 (11 bytes)
    {
        const uint8_t req[2] = {0x21, 0x74};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 3 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x74) {
            st.inverterConverterTempC = static_cast<float>(resp.payload[2]) - 40.0f;
            st.hasConverterTemp = true;
            if (resp.payload.size() >= 11) {
                const uint16_t vlRaw =
                    (static_cast<uint16_t>(resp.payload[7]) << 8) | resp.payload[8];
                const uint16_t vhRaw =
                    (static_cast<uint16_t>(resp.payload[9]) << 8) | resp.payload[10];
                st.boostVoltageVlV = static_cast<float>(vlRaw) * 0.5f;
                st.boostVoltageVhV = static_cast<float>(vhRaw) * 0.5f;
                st.hasBoostVoltages = true;
            }
        }
    }
    st.hasInverterTemp = (st.hasMg1InverterTemp || st.hasMg2InverterTemp || st.hasConverterTemp);

    // 9. Mode 0x21 PID 0x61 & 0x62 — MG1 / MG2 Motor Temperatures (A - 40 C) & RPMs (raw - 32768)
    {
        const uint8_t req[2] = {0x21, 0x61};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 7 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x61) {
            st.mg1MotorTempC = static_cast<float>(resp.payload[2]) - 40.0f;
            const uint16_t rpmRaw =
                (static_cast<uint16_t>(resp.payload[5]) << 8) | resp.payload[6];
            st.mg1Rpm = static_cast<int32_t>(rpmRaw) - 32768;
            st.hasMg1Motor = true;
        }
    }
    {
        const uint8_t req[2] = {0x21, 0x62};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 7 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x62) {
            st.mg2MotorTempC = static_cast<float>(resp.payload[2]) - 40.0f;
            const uint16_t rpmRaw =
                (static_cast<uint16_t>(resp.payload[5]) << 8) | resp.payload[6];
            st.mg2Rpm = static_cast<int32_t>(rpmRaw) - 32768;
            st.hasMg2Motor = true;
        }
    }

    // 10. 12V Auxiliary Battery Voltage — primary via standard Mode 0x01 PID 0x42 on HV ECU (0x7E2)
    //     Fallback to Mode 0x21 PID 0x75 bytes [5..6] in mV (/ 1000.0 V)
    {
        const ObdPidReading v12Pid = readMode01Pid(0x42, kHvTx);
        st.totalIsoTpFrames += v12Pid.framesReceived;
        if (v12Pid.ok && v12Pid.hasNumericValue) {
            st.auxBattery12V = v12Pid.value;
            st.hasAux12V = true;
        }
    }
    if (!st.hasAux12V) {
        const uint8_t req[2] = {0x21, 0x75};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 7 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x75) {
            const uint16_t auxRaw =
                (static_cast<uint16_t>(resp.payload[5]) << 8) | resp.payload[6];
            st.auxBattery12V = static_cast<float>(auxRaw) / 1000.0f;
            st.hasAux12V = true;
        }
    }

    // 11. Mode 0x21 PID 0x8E — HV Battery Cooling Fan Voltage (verified live XP130: raw * 20.0 / 255.0 V)
    {
        const uint8_t req[2] = {0x21, 0x8E};
        const IsoTpResponse resp = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req));
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 3 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x8E) {
            st.hvFanRaw = resp.payload[2];
            st.hvFanVoltageV = (static_cast<float>(resp.payload[2]) * 20.0f) / 255.0f;
            st.hasHvFan = true;
        }
    }

    // 12. Combination Meter (0x7C0 -> 0x7C8) — Fuel Level (21 29: A * 0.5 L) & Outside Temp (21 23: A - 20 C)
    {
        const uint8_t reqFuel[2] = {0x21, 0x29};
        const IsoTpResponse resp = isotp_.transceive(0x7C0UL, 0x7C8UL, reqFuel, sizeof(reqFuel), 250UL);
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 3 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x29) {
            st.fuelLevelL = static_cast<float>(resp.payload[2]) * 0.5f;
            st.hasFuelLevel = true;
        }
    }
    {
        const uint8_t reqTemp[2] = {0x21, 0x23};
        const IsoTpResponse resp = isotp_.transceive(0x7C0UL, 0x7C8UL, reqTemp, sizeof(reqTemp), 250UL);
        st.totalIsoTpFrames += resp.framesReceived;
        if (resp.ok && resp.payload.size() >= 3 &&
            resp.payload[0] == 0x61 && resp.payload[1] == 0x23) {
            st.outsideTempC = static_cast<float>(resp.payload[2]) - 20.0f;
            st.hasOutsideTemp = true;
        }
    }

    st.ok = (st.hasBlockVoltages || st.hasSoc || st.hasInverterTemp || st.hasAux12V);
    if (!st.ok) {
        st.error = "HV ECU (0x7E2) did not respond to Mode 0x21/0x01 queries";
    }
    return st;
}

IsoTpResponse ObdProtocol::queryIsoTpReadOnly(uint32_t txId,
                                              uint32_t expectedRxId,
                                              const std::vector<uint8_t>& payload,
                                              uint32_t timeoutMs,
                                              int16_t extTargetAddr) {
    return isotp_.transceive(txId, expectedRxId, payload.data(), payload.size(), timeoutMs, extTargetAddr);
}

AbsSensorSnapshot ObdProtocol::readAbsSensors() {
    AbsSensorSnapshot snap;
    constexpr uint32_t kAbsTx = 0x7B0UL;
    constexpr uint32_t kAbsRx = 0x7B8UL;

    {
        const uint8_t req[2] = {0x21, 0x03};
        const IsoTpResponse r = isotp_.transceive(kAbsTx, kAbsRx, req, sizeof(req), 600UL);
        if (r.ok && r.payload.size() >= 6 && r.payload[0] == 0x61 && r.payload[1] == 0x03) {
            snap.hasWheelSpeeds = true;
            for (int i = 0; i < 4; ++i) {
                snap.wheelSpeedsRaw[i] = r.payload[2 + static_cast<size_t>(i)];
            }
            snap.pid03Hex = bytesToHex(r.payload);
        }
    }
    {
        // Verified live on 2017 Yaris Hybrid XP130:
        //   [2] Brake Stroke Sensor 1 (A * 5/255 V), [3] Sensor 2 (inverted, A+B~255),
        //   [4] Brake Accumulator Pressure (C * 5/255 V), [5] Master Cylinder Pressure PMC1 (D * 5/255 V)
        const uint8_t req[2] = {0x21, 0x04};
        const IsoTpResponse r = isotp_.transceive(kAbsTx, kAbsRx, req, sizeof(req), 600UL);
        if (r.ok && r.payload.size() >= 6 && r.payload[0] == 0x61 && r.payload[1] == 0x04) {
            snap.hasBrakeSensors = true;
            snap.brakeStroke1V = (static_cast<float>(r.payload[2]) * 5.0f) / 255.0f;
            snap.brakeStroke2V = (static_cast<float>(r.payload[3]) * 5.0f) / 255.0f;
            snap.brakeAccumulatorV = (static_cast<float>(r.payload[4]) * 5.0f) / 255.0f;
            snap.brakeMasterCylV = (static_cast<float>(r.payload[5]) * 5.0f) / 255.0f;
            snap.pid04Hex = bytesToHex(r.payload);
        }
    }
    {
        // Verified live on 2017 Yaris Hybrid XP130:
        //   [2] Yaw Rate (A - 128 deg/s),
        //   [4..5] Steering Angle ((uint16 - 32768) * 0.1 deg, 1.5 deg resolution, +left / -right)
        const uint8_t req[2] = {0x21, 0x06};
        const IsoTpResponse r = isotp_.transceive(kAbsTx, kAbsRx, req, sizeof(req), 600UL);
        if (r.ok) {
            snap.pid06Hex = bytesToHex(r.payload);
            if (r.payload.size() >= 6 && r.payload[0] == 0x61 && r.payload[1] == 0x06) {
                snap.hasSteeringYaw = true;
                snap.yawRateDps = static_cast<int16_t>(r.payload[2]) - 128;
                const uint16_t steerRaw =
                    (static_cast<uint16_t>(r.payload[4]) << 8) | r.payload[5];
                snap.steeringAngleDeg = (static_cast<float>(static_cast<int32_t>(steerRaw) - 32768)) * 0.1f;
            }
        }
    }
    {
        const uint8_t req[2] = {0x21, 0x47};
        const IsoTpResponse r = isotp_.transceive(kAbsTx, kAbsRx, req, sizeof(req), 600UL);
        if (r.ok) {
            snap.pid47Hex = bytesToHex(r.payload);
        }
    }

    snap.ok = snap.hasWheelSpeeds || snap.hasBrakeSensors || snap.hasSteeringYaw ||
              snap.pid06Hex.length() > 0 || snap.pid47Hex.length() > 0;
    if (!snap.ok) {
        snap.error = "ABS/VSC ECU (0x7B0) did not respond to Mode 0x21 sensor queries";
    }
    return snap;
}

WriteActionResult ObdProtocol::clearDtcs(uint32_t txId) {
    WriteActionResult res;
    res.txId = txId;

    if (txId != 0x7DFUL && txId != 0x7E0UL && txId != 0x7E2UL) {
        res.blockedBySafety = true;
        res.error = "clear_dtcs only allows TX IDs 0x7DF, 0x7E0, or 0x7E2";
        return res;
    }

    const uint8_t req[1] = {0x04};
    res.requestBytes = {0x04};
    const uint32_t expectedRx = (txId == 0x7DFUL) ? 0UL : (txId + 0x08UL);
    const IsoTpResponse r = isotp_.transceive(txId, expectedRx, req, sizeof(req), 1000UL);

    res.blockedBySafety = r.blockedBySafety;
    res.timedOut = r.timedOut;
    res.negativeResponse = r.negativeResponse;
    res.nrc = r.nrc;
    res.rxId = r.rxCanId;
    res.responseBytes = r.payload;

    if (!r.ok) {
        res.error = r.error;
        return res;
    }
    if (r.payload.empty() || r.payload[0] != 0x44) {
        res.error = "Unexpected Mode 0x04 response (expected positive SID 0x44)";
        return res;
    }

    res.ok = true;
    return res;
}

WriteActionResult ObdProtocol::setHvBatteryFan(uint8_t speedStep) {
    WriteActionResult res;
    constexpr uint32_t kHvTx = 0x7E2UL;
    constexpr uint32_t kHvRx = 0x7EAUL;
    res.txId = kHvTx;

    if (speedStep > 6U) {
        res.error = "Invalid speed_step: expected integer 0..6 (0=OFF/Auto, 6=Max)";
        return res;
    }

    // Toyota KWP2000-over-CAN Mode 0x30 (InputOutputControlByLocalIdentifier):
    //   LID 0x81 = HV Battery Cooling Fan
    //   Control option 0x06 = ShortTermAdjustment (steps 1..6), 0x00 = ReturnControlToECU (step 0)
    const uint8_t ctrlOpt = (speedStep == 0U) ? 0x00U : 0x06U;
    uint8_t req[4] = {0x30, 0x81, ctrlOpt, speedStep};
    res.requestBytes.assign(req, req + sizeof(req));

    IsoTpResponse r = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req), 800UL);

    // Some Toyota HV ECU calibrations accept 0x00 as control option for speed steps 1..6
    if (!r.ok && !r.blockedBySafety && r.negativeResponse && speedStep > 0U &&
        (r.nrc == 0x12 || r.nrc == 0x31)) {
        req[2] = 0x00U;
        res.requestBytes.assign(req, req + sizeof(req));
        r = isotp_.transceive(kHvTx, kHvRx, req, sizeof(req), 800UL);
    }

    res.blockedBySafety = r.blockedBySafety;
    res.timedOut = r.timedOut;
    res.negativeResponse = r.negativeResponse;
    res.nrc = r.nrc;
    res.rxId = r.rxCanId;
    res.responseBytes = r.payload;

    if (!r.ok) {
        res.error = r.error;
        return res;
    }
    if (r.payload.empty() || r.payload[0] != 0x70) {
        res.error = "Unexpected Mode 0x30 response (expected positive SID 0x70)";
        return res;
    }

    res.ok = true;

    // On live hardware the HV battery blower takes ~0.5-1.0s to ramp voltage on 21 8E
    if (!can_.isSimulationMode()) {
        delay(650);
    }

    // Verify actual HV fan drive voltage via verified Read-Only PID 21 8E on 0x7E2
    const uint8_t fbReq[2] = {0x21, 0x8E};
    const IsoTpResponse fb = isotp_.transceive(kHvTx, kHvRx, fbReq, sizeof(fbReq), 500UL);
    if (fb.ok && fb.payload.size() >= 3 && fb.payload[0] == 0x61 && fb.payload[1] == 0x8E) {
        res.hasReadbackValue = true;
        res.readbackValue = fb.payload[2];
    }
    return res;
}

WriteActionResult ObdProtocol::calibrateAbsZeroPoint(uint8_t routineId) {
    WriteActionResult res;
    constexpr uint32_t kAbsTx = 0x7B0UL;
    constexpr uint32_t kAbsRx = 0x7B8UL;
    res.txId = kAbsTx;

    const uint8_t req[2] = {0x31, routineId};
    res.requestBytes = {0x31, routineId};
    const IsoTpResponse r = isotp_.transceive(kAbsTx, kAbsRx, req, sizeof(req), 1500UL);

    res.blockedBySafety = r.blockedBySafety;
    res.timedOut = r.timedOut;
    res.negativeResponse = r.negativeResponse;
    res.nrc = r.nrc;
    res.rxId = r.rxCanId;
    res.responseBytes = r.payload;

    if (!r.ok) {
        res.error = r.error;
        return res;
    }
    if (r.payload.empty() || r.payload[0] != 0x71) {
        res.error = "Unexpected Mode 0x31 response (expected positive SID 0x71)";
        return res;
    }

    res.ok = true;
    return res;
}

bool ObdProtocol::queryVehicleSpeedCallback(uint8_t& outSpeedKmh, void* ctx) {
    if (ctx == nullptr) {
        return false;
    }
    auto* self = static_cast<ObdProtocol*>(ctx);
    const ObdPidReading speed = self->readMode01Pid(0x0D, 0x7DFUL);
    if (!speed.ok || !speed.hasNumericValue || speed.rawBytes.empty()) {
        return false;
    }
    outSpeedKmh = speed.rawBytes[0];
    return true;
}

}  // namespace obd_mcp
