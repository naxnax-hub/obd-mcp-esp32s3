#pragma once

#include <ACAN2517FD.h>
#include <Arduino.h>
#include <SPI.h>
#include <cstdint>

#include "config.h"
#include "safety/SafetyPolicy.h"

namespace obd_mcp {

enum class CanProtocolMode : uint8_t {
    CAN_20B_500K = 0,   // 2017 Toyota Yaris Hybrid (XP130): 500 kbps Classical CAN 2.0B
    CAN_FD_500K_2M = 1  // Future 2023-2026 vehicles: 500 kbps arb / 2 Mbps data CAN-FD
};

enum class CrystalFreq : uint8_t {
    UNKNOWN = 0,
    MHZ_4_PLL = 4,
    MHZ_20 = 20,
    MHZ_40 = 40
};

struct CanFrame {
    uint32_t id = 0;
    bool extended = false;
    bool fd = false;
    bool brs = false;
    uint8_t len = 0;
    uint8_t data[64] = {};
};

struct CanDiagnostics {
    bool spiOk = false;
    uint32_t oscRegister = 0;
    uint32_t devIdRegister = 0;
    bool oscReady = false;
    uint32_t tbcDeltaTicks = 0;
    uint32_t measureWindowUs = 0;
    float measuredClockMHz = 0.0f;
    CrystalFreq detectedCrystal = CrystalFreq::UNKNOWN;

    bool canInitialized = false;
    uint32_t acanErrorCode = 0;
    String initStatusText = "Not initialized";
    CanProtocolMode protocolMode = CanProtocolMode::CAN_20B_500K;

    uint32_t txCount = 0;
    uint32_t rxCount = 0;
    uint32_t txErrors = 0;
    uint32_t errorCountersReg = 0;
    uint8_t rec = 0;
    uint8_t tec = 0;
};

// Virtual CAN bus interface implemented by YarisSimulator so that simulation mode
// exercises the exact same SafetyPolicy + ISO-TP framing/reassembly code paths
// without placing any frames on the physical CAN wires.
class ICanBusSimulator {
public:
    virtual ~ICanBusSimulator() = default;
    virtual void onTxFrame(const CanFrame& frame) = 0;
    virtual bool popRxFrame(CanFrame& outFrame) = 0;
    virtual void clearRxQueue() = 0;
};

class CanDriver {
public:
    explicit CanDriver(SafetyPolicy& safety);

    // Attach optional virtual ECU simulator (used when simulationMode == true)
    void attachSimulator(ICanBusSimulator* simulator);

    // Runs SPI check (OSC 0xE00), 20 ms CiTBC crystal auto-detection, and ACAN2517FD::begin()
    bool begin(CanProtocolMode mode = CanProtocolMode::CAN_20B_500K);

    // Simulation mode switch (defaults to true for safe bench testing)
    void setSimulationMode(bool enabled);
    bool isSimulationMode() const { return simulationMode_; }

    // Frame TX (ALWAYS gated by SafetyPolicy!) and RX
    bool sendFrame(const CanFrame& frame, String* blockOrErrorOut = nullptr);
    bool receiveFrame(CanFrame& outFrame);
    void flushRx();

    // Refresh hardware TEC/REC counters when MCP2518FD is initialized
    void refreshErrorCounters();

    const CanDiagnostics& diagnostics() const { return diag_; }
    const SafetyPolicy& safetyPolicy() const { return safety_; }
    static const char* crystalLabel(CrystalFreq freq);
    static const char* protocolModeLabel(CanProtocolMode mode);

private:
    static void IRAM_ATTR isrTrampoline();
    static ACAN2517FD* s_activeCanInstance;

    // Low-level MCP2518FD SPI helpers used prior to ACAN2517FD::begin()
    void spiResetController();
    uint32_t spiReadReg32(uint16_t addr);
    void spiWriteReg32(uint16_t addr, uint32_t value);
    bool probeSpiAndDetectCrystal();
    bool initAcanController(CanProtocolMode mode);
    static String describeAcanError(uint32_t errCode);

    SafetyPolicy& safety_;
    ICanBusSimulator* simulator_ = nullptr;
    ACAN2517FD can_;
    CanDiagnostics diag_;
    bool simulationMode_ = kDefaultSimulationMode;
};

}  // namespace obd_mcp
