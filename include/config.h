#pragma once

#include <Arduino.h>
#include <cstdint>

namespace obd_mcp {

// =============================================================================
// Firmware & MCP Server Identity
// =============================================================================
constexpr const char* kFirmwareName        = "obd-mcp-adapter";
constexpr const char* kFirmwareVersion     = "2.0.0-stage2";
constexpr const char* kMcpProtocolVersion  = "2025-03-26";
constexpr const char* kDeviceModel         = "XIAO-ESP32S3 + MCP2518FD";

// =============================================================================
// Hardware Pinout — Seeed Studio XIAO ESP32S3 <-> MCP2518FD
// Silkscreen aliases from pins_arduino.h for seeed_xiao_esp32s3:
//   D1 = GPIO2, D3 = GPIO4, D8 = GPIO7 (SCK), D9 = GPIO8 (MISO), D10 = GPIO9 (MOSI)
// =============================================================================
constexpr uint8_t kPinCanCs   = D3;   // nCS
constexpr uint8_t kPinSpiMosi = D10;  // SDI (MOSI)
constexpr uint8_t kPinSpiMiso = D9;   // SDO (MISO)
constexpr uint8_t kPinSpiSck  = D8;   // SCK
constexpr uint8_t kPinCanInt  = D1;   // INT (active-low open-drain)

// =============================================================================
// MCP2518FD Low-Level SPI & Register Constants (Microchip DS20006027A)
// =============================================================================
constexpr uint32_t kSpiProbeClockHz         = 1000000UL;  // 1 MHz safe probe speed
constexpr uint16_t kMcpRegCiTbc             = 0x010;      // 32-bit Time Base Counter
constexpr uint16_t kMcpRegCiTsCon           = 0x014;      // 32-bit Time Stamp Control
constexpr uint16_t kMcpRegOsc               = 0xE00;      // 32-bit Oscillator Control
constexpr uint16_t kMcpRegDevId             = 0xE24;      // 32-bit Device / Revision ID

constexpr uint32_t kMcpOscBitPllEn          = (1UL << 0);
constexpr uint32_t kMcpOscBitOscDis         = (1UL << 2);
constexpr uint32_t kMcpOscBitSclkDiv        = (1UL << 4);
constexpr uint32_t kMcpOscBitOscRdy         = (1UL << 10);
constexpr uint32_t kMcpTsConBitTbcEn        = (1UL << 16);

constexpr uint32_t kCrystalMeasureWindowMs  = 20UL;       // 20 ms CiTBC measurement gate

// =============================================================================
// CAN / CAN-FD & ISO-TP Timing Parameters
// =============================================================================
constexpr uint32_t kDefaultCanBitrateBps    = 500000UL;   // 2017 Yaris Hybrid: 500 kbps CAN 2.0B
constexpr uint32_t kIsoTpDefaultTimeoutMs   = 450UL;      // Default ECU response timeout
constexpr uint32_t kIsoTpCfTimeoutMs        = 250UL;      // Consecutive Frame N_Cr timeout
constexpr uint8_t  kIsoTpFcBlockSize        = 0x00;       // 0 = send all remaining CFs without pause
constexpr uint8_t  kIsoTpFcStMinMs          = 0x00;       // 0 ms minimum separation time
constexpr uint8_t  kIsoTpPaddingByte        = 0x00;       // ISO 15765-4 / Toyota 8-byte padding
constexpr size_t   kIsoTpMaxPayloadBytes    = 256;        // Enough for multi-frame Mode 0x21 / DTCs

// =============================================================================
// Transport Policy (USB-C Priority vs Wi-Fi)
//   AUTO_USB_PRIORITY : USB-C host detected -> USB-only MCP (Wi-Fi OFF);
//                       no USB host (12V OBD) -> Wi-Fi + HTTP MCP + Status UI.
//   WIFI_ONLY         : Always enable Wi-Fi (keeps Serial for human debug logs).
//   USB_ONLY          : Always USB-C MCP (Wi-Fi permanently OFF).
// =============================================================================
enum class TransportPolicy : uint8_t {
    AUTO_USB_PRIORITY = 0,
    WIFI_ONLY         = 1,
    USB_ONLY          = 2
};

constexpr TransportPolicy kTransportPolicy  = TransportPolicy::AUTO_USB_PRIORITY;
constexpr uint32_t kUsbDetectBootWaitMs     = 1800UL;     // Wait on boot for PC USB SOF packets
constexpr uint32_t kUsbHotplugDebounceMs    = 2500UL;     // Debounce hot-plug / hot-unplug switch
constexpr size_t   kUsbMcpMaxLineBytes      = 2048;       // Max JSON-RPC line length over USB Serial

// =============================================================================
// Network / HTTP / mDNS Settings
// =============================================================================
constexpr uint32_t kWifiStaTimeoutMs        = 10000UL;    // 10 s STA timeout before AP fallback
constexpr uint16_t kHttpServerPort          = 80;
constexpr const char* kMdnsHostname         = "obd-mcp";  // http://obd-mcp.local
constexpr const char* kFallbackApSsid       = "OBD-MCP";
constexpr const char* kFallbackApPassword   = "obdmcp2026"; // >= 8 chars (WPA2); "" for open AP

// =============================================================================
// Stage 1 Default Operating Behavior
// =============================================================================
constexpr bool kDefaultSimulationMode       = true;       // Safe bench test without car by default

// =============================================================================
// Stage 2 Safety Limits (WriteManager) & Wi-Fi OTA
// =============================================================================
constexpr uint32_t kWriteArmMinTimeoutSec     = 5UL;
constexpr uint32_t kWriteArmMaxTimeoutSec     = 120UL;
constexpr uint32_t kWriteArmDefaultSec        = 30UL;
constexpr uint32_t kWriteSpeedFreshnessMs     = 250UL;   // Avoid duplicate PID 0x0D query within same TX
constexpr const char* kOtaEndpointPath        = "/ota";
constexpr const char* kOtaAuthHeaderName      = "X-OTA-Password";

}  // namespace obd_mcp
