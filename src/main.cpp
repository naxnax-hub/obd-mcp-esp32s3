// =============================================================================
// OBD-MCP Adapter Firmware — Main Entry Point
// Hardware  : Seeed Studio XIAO ESP32S3 + MCP2518FD + ATA6560
// Target    : 2017 Toyota Yaris Hybrid (XP130, CAN 2.0B 500 kbps) + CAN-FD ready
// Stage     : Stage 2 (WriteManager + Toyota 0x04/0x30/0x31 + Secure Wi-Fi OTA)
// Transport : AUTO_USB_PRIORITY — USB-C connected -> USB-only MCP (Wi-Fi OFF);
//             No USB host (12V OBD) -> Wi-Fi ("kato" -> AP "OBD-MCP") + HTTP MCP
// =============================================================================

#include <Arduino.h>
#include <WebServer.h>

#include "can/CanDriver.h"
#include "config.h"
#include "net/OtaManager.h"
#include "net/UsbHostDetector.h"
#include "net/WifiManager.h"
#include "obd/ObdProtocol.h"
#include "safety/SafetyPolicy.h"
#include "safety/WriteManager.h"
#include "sim/YarisSimulator.h"
#include "transport/IsoTpTransport.h"
#include "util/Logger.h"
#include "web/McpServer.h"
#include "web/StatusPage.h"
#include "web/UsbMcpTransport.h"

using namespace obd_mcp;

namespace {

// Core modules wired via explicit dependency injection
WriteManager    gWriteManager;
SafetyPolicy    gSafetyPolicy(&gWriteManager);
CanDriver       gCanDriver(gSafetyPolicy);
YarisSimulator  gYarisSimulator;
IsoTpTransport  gIsoTp(gCanDriver, gSafetyPolicy);
ObdProtocol     gObd(gIsoTp, gCanDriver);
WifiManager     gWifi;
UsbHostDetector gUsbDetector;
OtaManager      gOtaManager(gCanDriver, gWriteManager);
StatusPage      gStatusPage(gCanDriver, gSafetyPolicy, gWriteManager, gWifi);
McpServer       gMcpServer(gCanDriver, gObd, gSafetyPolicy, gWriteManager, gWifi);
UsbMcpTransport gUsbMcp(gMcpServer);
WebServer       gHttpServer(kHttpServerPort);

bool gUsbModeActive = false;
bool gHttpRunning = false;

void activateUsbOnlyMode() {
    if (gHttpRunning) {
        gHttpServer.stop();
        gHttpRunning = false;
    }
    // Power down Wi-Fi radio completely while working via USB-C
    gWifi.stop();

    // Keep USB Serial 100% clean for JSON-RPC 2.0 NDJSON (MCP stdio)
    setSerialLoggingEnabled(false);
    gUsbMcp.resetBuffer();
    gMcpServer.setActiveTransport(ActiveTransport::USB_SERIAL_MCP, true);
    gUsbModeActive = true;
}

void activateWifiMode() {
    gUsbModeActive = false;

    // Allow human Serial debug logs only when explicitly running WIFI_ONLY
    setSerialLoggingEnabled(kTransportPolicy == TransportPolicy::WIFI_ONLY);

    gWifi.begin();
    if (!gHttpRunning) {
        gHttpServer.begin();
        gHttpRunning = true;
    }

    gMcpServer.setActiveTransport(ActiveTransport::WIFI_HTTP_MCP, gUsbDetector.isHostConnected());

    const NetworkStatus net = gWifi.status();
    logf("[HTTP] Server listening on port %u\n", kHttpServerPort);
    logf("[HTTP] Status page : http://%s/  (or %s/)\n",
         net.ipAddress.c_str(),
         net.mdnsUrl.c_str());
    logf("[HTTP] MCP endpoint: http://%s/mcp  (or %s/mcp)\n",
         net.ipAddress.c_str(),
         net.mdnsUrl.c_str());
    logln("============================================================");
}

}  // namespace

void setup() {
#if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE && defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    // Enlarge HWCDC buffers BEFORE Serial.begin() (defaults are only 256 B).
    // Keeps large NDJSON MCP replies (e.g. tools/list ~6.4 KB) atomic in the TX
    // ring buffer and avoids HWCDC::write()'s multi-chunk ISR stall/truncation.
    Serial.setRxBufferSize(2048);
    Serial.setTxBufferSize(16384);
    Serial.setTxTimeoutMs(500);
#endif
    Serial.begin(115200);

    // 1. Determine initial transport BEFORE emitting any Serial logs or enabling Wi-Fi
    bool startInUsbMode = false;
    switch (kTransportPolicy) {
        case TransportPolicy::USB_ONLY:
            startInUsbMode = true;
            break;
        case TransportPolicy::WIFI_ONLY:
            startInUsbMode = false;
            break;
        case TransportPolicy::AUTO_USB_PRIORITY:
        default:
            startInUsbMode = gUsbDetector.detectOnBoot(kUsbDetectBootWaitMs);
            break;
    }

    // In USB-MCP mode, disable human boot logs so Serial remains pure JSON-RPC 2.0
    setSerialLoggingEnabled(!startInUsbMode);

    logln("");
    logln("============================================================");
    logf("  %s %s (%s)\n", kFirmwareName, kFirmwareVersion, kDeviceModel);
    logf("  Transport Policy : %s | Initial Mode : %s\n",
         McpServer::policyName(kTransportPolicy),
         startInUsbMode ? "USB_SERIAL_MCP" : "WIFI_HTTP_MCP");
    logf("  Security Mode    : READ_ONLY on boot (Stage 2 WriteManager %s)\n",
         gWriteManager.isWriteFeatureCompiled() ? "ENABLED, disarmed" : "compiled OUT");
    logln("============================================================");

    // 2. Wire Stage 2 local speed interlock probe (PID 0x0D == 0 km/h)
    gWriteManager.setVehicleSpeedProvider(&ObdProtocol::queryVehicleSpeedCallback, &gObd);

    // 3. Attach built-in 2017 Yaris Hybrid simulator (enabled by default for bench tests)
    gCanDriver.attachSimulator(&gYarisSimulator);
    gCanDriver.setSimulationMode(kDefaultSimulationMode);

    // 4. Run MCP2518FD SPI self-diagnostics, 20 ms CiTBC crystal auto-detection,
    //    and ACAN2517FD initialization (500 kbps CAN 2.0B).
    const bool canOk = gCanDriver.begin(CanProtocolMode::CAN_20B_500K);
    logf("[BOOT] CAN hardware ready: %s | Data source: %s\n",
         canOk ? "YES" : "NO (bench simulator still available)",
         gCanDriver.isSimulationMode() ? "SIMULATOR" : "LIVE_CAN");

    // 5. Register HTTP routes once (safe across HTTP stop/start on USB hot-plug)
    gStatusPage.registerRoutes(gHttpServer);
    gMcpServer.registerRoutes(gHttpServer);
    gOtaManager.registerRoutes(gHttpServer);
    gHttpServer.onNotFound([]() {
        gHttpServer.send(404, "application/json; charset=utf-8",
                         "{\"error\":\"Not Found\",\"endpoints\":[\"/\",\"/api/status\",\"/mcp\",\"/ota\"]}");
    });

    // 6. Activate initial transport (USB-only with Wi-Fi OFF, or Wi-Fi + HTTP MCP)
    if (startInUsbMode) {
        activateUsbOnlyMode();
    } else {
        activateWifiMode();
    }
}

void loop() {
    gWriteManager.tick();

    if (gUsbModeActive) {
        gUsbMcp.poll();
    } else if (gHttpRunning) {
        gHttpServer.handleClient();
    }

    // Dynamic hot-plug / hot-unplug transport switching in AUTO_USB_PRIORITY mode:
    //   - Unplugging USB-C while powered from 12V OBD -> enables Wi-Fi after 2.5 s
    //   - Plugging USB-C into a PC -> disables Wi-Fi and switches to USB-C MCP
    if (kTransportPolicy == TransportPolicy::AUTO_USB_PRIORITY) {
        if (gUsbDetector.update(kUsbHotplugDebounceMs)) {
            if (gUsbDetector.isHostConnected()) {
                activateUsbOnlyMode();
            } else {
                activateWifiMode();
            }
        }
    }
}
