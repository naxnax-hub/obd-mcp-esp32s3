#include "IsoTpTransport.h"

#include <algorithm>
#include <cstring>

namespace obd_mcp {

IsoTpTransport::IsoTpTransport(CanDriver& can, SafetyPolicy& safety)
    : can_(can), safety_(safety) {}

uint32_t IsoTpTransport::defaultRxIdForTx(uint32_t txId) {
    if (txId == 0x7DFUL) {
        return 0;  // Functional broadcast accepts 0x7E8..0x7EF
    }
    if ((txId >= 0x7E0UL && txId <= 0x7E7UL) ||
        txId == 0x7B0UL || txId == 0x7C0UL || txId == 0x7C4UL) {
        return txId + 0x08UL;
    }
    return txId + 0x08UL;
}

uint32_t IsoTpTransport::flowControlTxIdFor(uint32_t requestTxId, uint32_t respondingRxId) {
    if (requestTxId != 0x7DFUL) {
        return requestTxId;
    }
    if (respondingRxId >= 0x7E8UL && respondingRxId <= 0x7EFUL) {
        return respondingRxId - 0x08UL;
    }
    return 0x7E0UL;
}

bool IsoTpTransport::matchesRxId(uint32_t txId,
                                 uint32_t expectedRxId,
                                 uint32_t actualRxId) const {
    if (expectedRxId != 0) {
        return actualRxId == expectedRxId;
    }
    if (txId == 0x7DFUL) {
        return (actualRxId >= 0x7E8UL && actualRxId <= 0x7EFUL);
    }
    return actualRxId == defaultRxIdForTx(txId);
}

bool IsoTpTransport::sendFlowControl(uint32_t fcTxId, int16_t extTargetAddr, String* errOut) {
    CanFrame fc;
    fc.id = fcTxId;
    fc.extended = false;
    fc.fd = false;
    fc.brs = false;
    fc.len = 8;
    std::memset(fc.data, kIsoTpPaddingByte, sizeof(fc.data));
    const size_t off = (extTargetAddr >= 0) ? 1U : 0U;
    if (extTargetAddr >= 0) {
        fc.data[0] = static_cast<uint8_t>(extTargetAddr & 0xFF);
    }
    fc.data[off + 0] = 0x30;  // Flow Control: Continue To Send (CTS)
    fc.data[off + 1] = kIsoTpFcBlockSize;
    fc.data[off + 2] = kIsoTpFcStMinMs;
    return can_.sendFrame(fc, errOut);
}

IsoTpResponse IsoTpTransport::transceive(uint32_t txId,
                                         uint32_t expectedRxId,
                                         const uint8_t* reqPayload,
                                         size_t reqLen,
                                         uint32_t timeoutMs,
                                         int16_t extTargetAddr) {
    IsoTpResponse resp;

    if (reqPayload == nullptr || reqLen == 0) {
        resp.error = "Empty ISO-TP request payload";
        return resp;
    }

    const bool useExtAddr = (extTargetAddr >= 0);
    const size_t extOff = useExtAddr ? 1U : 0U;
    const bool useFd = !useExtAddr && (can_.diagnostics().protocolMode == CanProtocolMode::CAN_FD_500K_2M);
    const size_t maxSfPayload = useExtAddr ? 6U : (useFd ? 62U : 7U);
    if (reqLen > maxSfPayload) {
        resp.error = "Request payload exceeds ISO-TP Single Frame limit";
        return resp;
    }

    // High-level policy check (CanDriver::sendFrame also independently enforces SafetyPolicy)
    const SafetyDecision decision = safety_.validateIsoTpRequest(txId, reqPayload, reqLen);
    if (!decision.allowed) {
        resp.blockedBySafety = true;
        resp.error = decision.reason;
        return resp;
    }

    const uint8_t requestSid = reqPayload[0];

    // Clear stale buffered frames before starting a fresh request/response exchange
    can_.flushRx();

    // Build ISO-TP Single Frame
    CanFrame tx;
    tx.id = txId;
    tx.extended = false;
    tx.fd = useFd && (reqLen > 7);
    tx.brs = tx.fd;
    std::memset(tx.data, kIsoTpPaddingByte, sizeof(tx.data));

    if (useExtAddr) {
        tx.len = 8;
        tx.data[0] = static_cast<uint8_t>(extTargetAddr & 0xFF);
        tx.data[1] = static_cast<uint8_t>(reqLen & 0x0F);
        std::memcpy(&tx.data[2], reqPayload, reqLen);
    } else if (reqLen <= 7) {
        tx.len = 8;
        tx.data[0] = static_cast<uint8_t>(reqLen & 0x0F);
        std::memcpy(&tx.data[1], reqPayload, reqLen);
    } else {
        // CAN-FD escape Single Frame (ISO 15765-2:2016)
        tx.data[0] = 0x00;
        tx.data[1] = static_cast<uint8_t>(reqLen);
        std::memcpy(&tx.data[2], reqPayload, reqLen);
        const size_t rawLen = reqLen + 2;
        static constexpr uint8_t kFdDlcTable[] = {12, 16, 20, 24, 32, 48, 64};
        tx.len = 64;
        for (uint8_t dlcLen : kFdDlcTable) {
            if (rawLen <= dlcLen) {
                tx.len = dlcLen;
                break;
            }
        }
    }

    String txErr;
    if (!can_.sendFrame(tx, &txErr)) {
        resp.blockedBySafety = (txErr.indexOf("blocked") >= 0 || txErr.indexOf("whitelist") >= 0);
        resp.error = txErr.length() > 0 ? txErr : "Failed to transmit ISO-TP request";
        return resp;
    }

    uint32_t deadline = millis() + timeoutMs;
    bool inMultiFrame = false;
    uint32_t activeRxId = 0;
    size_t expectedTotalLen = 0;
    uint8_t expectedSn = 1;

    while (static_cast<int32_t>(millis() - deadline) < 0) {
        CanFrame rx;
        if (!can_.receiveFrame(rx)) {
            delay(1);  // Feed FreeRTOS & Wi-Fi tasks without burning CPU
            continue;
        }

        if (rx.extended || rx.len < static_cast<uint8_t>(2 + extOff)) {
            continue;
        }
        if (useExtAddr && rx.data[0] != static_cast<uint8_t>(extTargetAddr & 0xFF)) {
            continue;
        }

        if (!inMultiFrame) {
            if (!matchesRxId(txId, expectedRxId, rx.id)) {
                continue;
            }

            const uint8_t pciType = (rx.data[extOff] >> 4) & 0x0F;

            if (pciType == 0x0) {
                // Single Frame response
                size_t sfLen = rx.data[extOff] & 0x0F;
                size_t payloadOffset = extOff + 1U;
                if (sfLen == 0) {
                    if (rx.len < static_cast<uint8_t>(3 + extOff)) continue;
                    sfLen = rx.data[extOff + 1U];
                    payloadOffset = extOff + 2U;
                }
                if (sfLen == 0 || payloadOffset + sfLen > rx.len) {
                    continue;
                }

                // Check for UDS/OBD Negative Response: 0x7F <reqSid> <NRC>
                if (sfLen >= 3 && rx.data[payloadOffset] == 0x7F &&
                    rx.data[payloadOffset + 1] == requestSid) {
                    const uint8_t nrc = rx.data[payloadOffset + 2];
                    if (nrc == 0x78) {
                        // ResponsePending — extend timeout and keep waiting
                        deadline = millis() + timeoutMs;
                        continue;
                    }
                    resp.rxCanId = rx.id;
                    resp.framesReceived = 1;
                    resp.negativeResponse = true;
                    resp.nrc = nrc;
                    resp.payload.assign(rx.data + payloadOffset,
                                        rx.data + payloadOffset + sfLen);
                    resp.error = "ECU negative response (NRC 0x" + String(nrc, HEX) + ")";
                    return resp;
                }

                resp.ok = true;
                resp.rxCanId = rx.id;
                resp.framesReceived = 1;
                resp.payload.assign(rx.data + payloadOffset,
                                    rx.data + payloadOffset + sfLen);
                return resp;
            }

            if (pciType == 0x1) {
                // First Frame (FF) of multi-frame response
                size_t totalLen =
                    (static_cast<size_t>(rx.data[extOff] & 0x0F) << 8) | rx.data[extOff + 1U];
                size_t dataOffset = extOff + 2U;
                if (totalLen == 0 && !useExtAddr && rx.len >= 6) {
                    // ISO 15765-2:2016 32-bit FF length escape
                    totalLen = (static_cast<size_t>(rx.data[2]) << 24) |
                               (static_cast<size_t>(rx.data[3]) << 16) |
                               (static_cast<size_t>(rx.data[4]) << 8) |
                               static_cast<size_t>(rx.data[5]);
                    dataOffset = 6;
                }
                if (totalLen == 0 || totalLen > kIsoTpMaxPayloadBytes) {
                    resp.error = "Invalid or oversized ISO-TP First Frame length (" +
                                 String(totalLen) + " bytes)";
                    return resp;
                }

                resp.rxCanId = rx.id;
                resp.framesReceived = 1;
                resp.payload.clear();
                resp.payload.reserve(totalLen);

                const size_t firstChunk =
                    (rx.len > dataOffset)
                        ? std::min(totalLen, static_cast<size_t>(rx.len - dataOffset))
                        : 0;
                resp.payload.insert(resp.payload.end(),
                                    rx.data + dataOffset,
                                    rx.data + dataOffset + firstChunk);

                if (resp.payload.size() >= totalLen) {
                    resp.ok = true;
                    return resp;
                }

                // Automatically send ISO-TP Flow Control (0x30 CTS) to physical ECU address
                const uint32_t fcTxId = flowControlTxIdFor(txId, rx.id);
                String fcErr;
                if (!sendFlowControl(fcTxId, extTargetAddr, &fcErr)) {
                    resp.error = "Failed to send ISO-TP Flow Control: " + fcErr;
                    return resp;
                }

                inMultiFrame = true;
                activeRxId = rx.id;
                expectedTotalLen = totalLen;
                expectedSn = 1;
                deadline = millis() + kIsoTpCfTimeoutMs;
            }
        } else {
            // Waiting for Consecutive Frames (0x2x) from activeRxId
            if (rx.id != activeRxId) {
                continue;
            }
            const uint8_t pciType = (rx.data[extOff] >> 4) & 0x0F;
            if (pciType != 0x2) {
                continue;
            }

            const uint8_t sn = rx.data[extOff] & 0x0F;
            if (sn != expectedSn) {
                resp.error = "ISO-TP CF sequence mismatch (expected " +
                             String(expectedSn) + ", got " + String(sn) + ")";
                return resp;
            }

            const size_t remaining = expectedTotalLen - resp.payload.size();
            const size_t chunk = std::min(remaining, static_cast<size_t>(rx.len - (extOff + 1U)));
            resp.payload.insert(resp.payload.end(),
                                rx.data + extOff + 1U,
                                rx.data + extOff + 1U + chunk);
            ++resp.framesReceived;
            expectedSn = static_cast<uint8_t>((expectedSn + 1) & 0x0F);
            deadline = millis() + kIsoTpCfTimeoutMs;

            if (resp.payload.size() >= expectedTotalLen) {
                resp.ok = true;
                return resp;
            }
        }
    }

    resp.timedOut = true;
    resp.error = inMultiFrame
                     ? "Timeout waiting for ISO-TP Consecutive Frame"
                     : "Timeout waiting for ECU response";
    return resp;
}

}  // namespace obd_mcp
