#pragma once

#include <Arduino.h>
#include <cstdint>
#include <vector>

#include "transport/IsoTpTransport.h"

namespace obd_mcp {

struct ObdPidReading {
    bool ok = false;
    bool blockedBySafety = false;
    uint32_t txId = 0x7DF;
    uint32_t rxId = 0;
    uint8_t pid = 0;
    String name;
    String unit;
    bool hasNumericValue = false;
    float value = 0.0f;
    std::vector<uint8_t> rawBytes;
    uint16_t framesReceived = 0;
    String error;
};

struct DtcEntry {
    String code;        // e.g. "P0A7F"
    String category;    // "active" or "pending"
    String ecuName;     // "ECM" or "HV_ECU"
    uint32_t rxCanId = 0;
    uint16_t rawWord = 0;
};

struct EcuDtcStatus {
    String ecuName;
    uint32_t txCanId = 0;
    uint32_t rxCanId = 0;
    bool responded = false;
    String protocol;    // "OBD-II 03/07" or "KWP 13/18"
    String rawHex;
    uint8_t dtcCount = 0;
};

struct DtcScanResult {
    bool ok = false;
    std::vector<DtcEntry> activeDtcs;
    std::vector<DtcEntry> pendingDtcs;
    std::vector<DtcEntry> historyDtcs;
    std::vector<EcuDtcStatus> ecuStatuses;
    uint8_t ecusResponded = 0;
    String error;
};

struct WriteActionResult {
    bool ok = false;
    bool blockedBySafety = false;
    bool timedOut = false;
    bool negativeResponse = false;
    uint8_t nrc = 0;
    uint32_t txId = 0;
    uint32_t rxId = 0;
    std::vector<uint8_t> requestBytes;
    std::vector<uint8_t> responseBytes;
    bool hasReadbackValue = false;
    uint8_t readbackValue = 0;
    String error;
};

struct AbsSensorSnapshot {
    bool ok = false;
    bool hasWheelSpeeds = false;
    uint8_t wheelSpeedsRaw[4] = {};  // 0x7B0 21 03 (FL, FR, RL, RR in km/h)
    bool hasBrakeSensors = false;
    float brakeStroke1V = 0.0f;      // 0x7B0 21 04 byte A * 5.0 / 255
    float brakeStroke2V = 0.0f;      // 0x7B0 21 04 byte B * 5.0 / 255 (complementary: V1+V2~5V)
    float brakeAccumulatorV = 0.0f;  // 0x7B0 21 04 byte C * 5.0 / 255
    float brakeMasterCylV = 0.0f;    // 0x7B0 21 04 byte D * 5.0 / 255
    bool hasSteeringYaw = false;
    float steeringAngleDeg = 0.0f;   // 0x7B0 21 06 [C,D]: (uint16 - 32768) * 0.1 deg (+left/-right)
    int16_t yawRateDps = 0;          // 0x7B0 21 06 [A]: A - 128 deg/s
    String pid03Hex;
    String pid04Hex;                 // 0x7B0 21 04 (ECB brake sensors)
    String pid06Hex;                 // 0x7B0 21 06 (yaw / steering angle)
    String pid47Hex;                 // 0x7B0 21 47 (steering / yaw bank)
    String error;
};

struct YarisHybridStatus {
    bool ok = false;
    bool simulationMode = true;

    // HV NiMH Battery Pack (2017 Yaris Hybrid XP130: 10 blocks / 20 modules, 144V nominal)
    bool hasSoc = false;
    float socPercent = 0.0f;

    bool hasBlockVoltages = false;
    float blockVoltagesV[10] = {};
    float packVoltageV = 0.0f;
    float minBlockV = 0.0f;
    float maxBlockV = 0.0f;
    float voltageSpreadV = 0.0f;
    uint8_t minBlockNumber = 0;   // 1..10
    uint8_t maxBlockNumber = 0;   // 1..10

    bool hasBlockResistances = false;
    uint16_t blockResistancesMohm[10] = {};  // Mode 21 PID 95: 1 mOhm/LSB

    bool hasPackCurrent = false;
    float packCurrentA = 0.0f;    // Techstream convention: >0 discharging, <0 charging

    bool hasPowerLimits = false;
    float chargeLimitWinKw = 0.0f;      // Mode 21 PID 98 byte 4: (raw/2) - 64 kW
    float dischargeLimitWoutKw = 0.0f;  // Mode 21 PID 98 byte 5: (raw/2) - 64 kW
    float deltaSocPercent = 0.0f;       // Mode 21 PID 98 byte 6: raw * 0.5 %

    bool hasSocStats = false;
    float socAfterIgOnPercent = 0.0f;   // Mode 21 PID 98 byte 7: raw * 0.5 %
    float socMaxPercent = 0.0f;         // Mode 21 PID 98 byte 8: raw * 0.5 %
    float socMinPercent = 0.0f;         // Mode 21 PID 98 byte 9: raw * 0.5 %

    bool hasBatteryTemps = false;
    float batteryIntakeTempC = 0.0f;
    float batteryTempsC[3] = {};

    bool hasInverterTemp = false;
    bool hasMg1InverterTemp = false;
    bool hasMg2InverterTemp = false;
    bool hasConverterTemp = false;
    float inverterMg1TempC = 0.0f;       // Mode 21 PID 70: A - 40 C
    float inverterMg2TempC = 0.0f;       // Mode 21 PID 71: A - 40 C
    float inverterConverterTempC = 0.0f; // Mode 21 PID 74: A - 40 C

    bool hasBoostVoltages = false;
    float boostVoltageVlV = 0.0f;        // Mode 21 PID 74 bytes 7..8: raw / 2 V (pre-boost)
    float boostVoltageVhV = 0.0f;        // Mode 21 PID 74 bytes 9..10: raw / 2 V (post-boost)

    bool hasMg1Motor = false;
    float mg1MotorTempC = 0.0f;          // Mode 21 PID 61: A - 40 C
    int32_t mg1Rpm = 0;                  // Mode 21 PID 61 bytes 5..6: raw - 32768

    bool hasMg2Motor = false;
    float mg2MotorTempC = 0.0f;          // Mode 21 PID 62: A - 40 C
    int32_t mg2Rpm = 0;                  // Mode 21 PID 62 bytes 5..6: raw - 32768

    bool hasAux12V = false;
    float auxBattery12V = 0.0f;          // Mode 01 PID 42 on 0x7E2 (fallback 21 75 / 1000)

    bool hasHvFan = false;
    uint8_t hvFanRaw = 0;                // Mode 21 PID 8E on 0x7E2
    float hvFanVoltageV = 0.0f;          // Verified live XP130: raw * 20.0 / 255.0 V

    bool hasFuelLevel = false;
    float fuelLevelL = 0.0f;             // Verified live 0x7C0 21 29: raw * 0.5 L

    bool hasOutsideTemp = false;
    float outsideTempC = 0.0f;           // Verified live 0x7C0 21 23: raw - 20 C

    uint16_t totalIsoTpFrames = 0;
    String error;
};

// =============================================================================
// ObdProtocol — Standard OBD-II (Mode 01/03/07) + Toyota Yaris Hybrid Mode 0x21
// =============================================================================
class ObdProtocol {
public:
    ObdProtocol(IsoTpTransport& isotp, const CanDriver& can);

    // Read a single standard OBD-II Mode 0x01 PID (default TX ID = 0x7DF or physical ECU)
    ObdPidReading readMode01Pid(uint8_t pid, uint32_t txId = 0x7DFUL);

    // Read active (Mode 0x03) and pending (Mode 0x07) DTCs across ECM (0x7E0) & HV ECU (0x7E2)
    DtcScanResult readDtcs();

    // Poll 2017 Toyota Yaris Hybrid HV ECU (0x7E2 -> 0x7EA) using Mode 0x21 / Mode 0x01
    YarisHybridStatus readYarisHybridStatus();

    // Raw Read-Only ISO-TP passthrough (validated by SafetyPolicy)
    IsoTpResponse queryIsoTpReadOnly(uint32_t txId,
                                     uint32_t expectedRxId,
                                     const std::vector<uint8_t>& payload,
                                     uint32_t timeoutMs = kIsoTpDefaultTimeoutMs,
                                     int16_t extTargetAddr = -1);

    // Read-Only ABS/VSC sensor snapshot (0x7B0 -> 0x7B8) for pre/post calibration checks
    AbsSensorSnapshot readAbsSensors();

    // Stage 2 guarded Toyota service procedures (enforced by SafetyPolicy + WriteManager)
    WriteActionResult clearDtcs(uint32_t txId = 0x7DFUL);
    WriteActionResult setHvBatteryFan(uint8_t speedStep);
    WriteActionResult calibrateAbsZeroPoint(uint8_t routineId = 0x01U);

    // Local ESP32 speed probe callback for Stage 2 WriteManager (PID 0x0D == 0 km/h check)
    static bool queryVehicleSpeedCallback(uint8_t& outSpeedKmh, void* ctx);

    // Formatting utilities
    static String decodeDtcWord(uint16_t word);
    static String bytesToHex(const std::vector<uint8_t>& bytes);
    static bool parseHexBytes(const String& hexStr, std::vector<uint8_t>& outBytes);

private:
    void decodeKnownMode01Pid(ObdPidReading& reading, const uint8_t* data, size_t dataLen);
    bool scanEcuDtcs(uint32_t txId,
                     const char* ecuName,
                     uint8_t mode,
                     const char* category,
                     std::vector<DtcEntry>& outList);
    bool scanToyotaKwpDtcs(uint32_t txId,
                           int16_t extTargetAddr,
                           const char* ecuName,
                           std::vector<DtcEntry>& outActive,
                           std::vector<DtcEntry>& outHistory,
                           EcuDtcStatus& outStatus);

    IsoTpTransport& isotp_;
    const CanDriver& can_;
};

}  // namespace obd_mcp
