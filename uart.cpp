#include "uart.hpp"
#include "inputs.hpp"
#include "logging.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "freertos/queue.h"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG            = "UART2";
    constexpr UBaseType_t kTxQueueLength = 16;
    constexpr size_t      kMaxFrameLen   = 48;

    QueueHandle_t s_txQueue    = nullptr;
    TaskHandle_t  s_taskHandle = nullptr;

    uint8_t computeXorChecksum(const char* payload) {
        uint8_t cs = 0;
        for (const char* p = payload; *p != '\0'; ++p) {
            cs ^= static_cast<uint8_t>(*p);
        }
        return cs;
    }

    /**
     * @brief Validates and parses a received ASCII frame:
     *        $<CMD_ID>,<DURATION_MS>*<HEX_XOR>\n
     *        and pushes the decoded ButtonEvent into InputController's queue.
     */
    void processRxFrame(char* line) {
        if (line == nullptr || line[0] != '$') {
            return;
        }

        char* star = strchr(line + 1, '*');
        if (star == nullptr) {
            sysLog.warn(TAG, "Dropped frame without checksum: %s", line);
            return;
        }

        *star = '\0';
        const char* payload = line + 1;
        const char* hexStr  = star + 1;

        char* endPtr = nullptr;
        const unsigned long rxCs = strtoul(hexStr, &endPtr, 16);
        if (endPtr == hexStr || rxCs > 0xFF) {
            sysLog.warn(TAG, "Invalid checksum format in frame");
            return;
        }

        const uint8_t calcCs = computeXorChecksum(payload);
        if (static_cast<uint8_t>(rxCs) != calcCs) {
            sysLog.warn(TAG, "Checksum mismatch (rx: 0x%02lX, calc: 0x%02X)", rxCs, calcCs);
            return;
        }

        char* comma = strchr(const_cast<char*>(payload), ',');
        if (comma == nullptr) {
            return;
        }
        *comma = '\0';

        const unsigned long cmdVal = strtoul(payload, &endPtr, 10);
        if (endPtr == payload || cmdVal > static_cast<unsigned long>(CMD_ALL_LAMPS_OFF)) {
            sysLog.warn(TAG, "Invalid EventType ID: %lu", cmdVal);
            return;
        }

        const auto rxCmd = static_cast<EventType>(cmdVal);

        // Echo-loop guard: only accept commands meant for ESP2 -> ESP1 control
        // (ignores any echoed CMD_BRAKE_ON/OFF or CMD_IGNITION_ON/OFF frames)
        if (rxCmd != CMD_HAZARD_ON && rxCmd != CMD_OFF &&
            rxCmd != CMD_HORN_ON && rxCmd != CMD_HORN_OFF &&
            rxCmd != CMD_RELAY7_ON && rxCmd != CMD_RELAY7_OFF &&
            rxCmd != CMD_RELAY8_ON && rxCmd != CMD_RELAY8_OFF &&
            rxCmd != CMD_ALL_LAMPS_ON && rxCmd != CMD_ALL_LAMPS_OFF) {
            sysLog.debug(TAG, "Ignored non-ESP2 command ID: %lu", cmdVal);
            return;
        }

        const unsigned long durVal = strtoul(comma + 1, &endPtr, 10);
        if (endPtr == (comma + 1)) {
            return;
        }

        QueueHandle_t q = inputs.queueHandle();
        if (q != nullptr) {
            const ButtonEvent evt{
                static_cast<EventType>(cmdVal),
                static_cast<uint32_t>(durVal)
            };
            if (xQueueSend(q, &evt, 0) != pdTRUE) {
                sysLog.warn(TAG, "Event queue full! Dropped UART cmd %lu", cmdVal);
            } else {
                sysLog.debug(TAG, "RX cmd=%lu dur=%lu ms", cmdVal, durVal);
            }
        }
    }
    void runUartTask(void* arg) {
        char   rxBuf[kMaxFrameLen] = {};
        size_t rxLen               = 0;

        ButtonEvent txEvt;

        while (true) {
            // 1. Transmit any queued outgoing commands
            while (s_txQueue != nullptr && xQueueReceive(s_txQueue, &txEvt, 0) == pdTRUE) {
                char payload[28];
                snprintf(payload, sizeof(payload), "%u,%lu",
                         static_cast<unsigned>(txEvt.type),
                         static_cast<unsigned long>(txEvt.durationMs));
                const uint8_t cs = computeXorChecksum(payload);

                char frame[kMaxFrameLen];
                snprintf(frame, sizeof(frame), "$%s*%02X\n", payload, cs);
                Serial2.print(frame);
            }

            // 2. Read and assemble incoming newline-terminated frames
            while (Serial2.available() > 0) {
                const int c = Serial2.read();
                if (c < 0) break;

                if (c == '\r') {
                    continue;
                }
                if (c == '\n') {
                    if (rxLen > 0) {
                        rxBuf[rxLen] = '\0';
                        processRxFrame(rxBuf);
                        rxLen = 0;
                    }
                } else if (c == '$') {
                    // Start of new frame (resets partial/corrupted buffer cleanly)
                    rxBuf[0] = '$';
                    rxLen    = 1;
                } else if (rxLen > 0 && rxLen < (kMaxFrameLen - 1)) {
                    rxBuf[rxLen++] = static_cast<char>(c);
                } else {
                    // Overflow or noise outside a '$' frame: discard
                    rxLen = 0;
                }
            }

            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        }
    }

} // namespace

// ============================================================================
// Public UartController Interface (Global Instance)
// ============================================================================
UartController extUart;

esp_err_t UartController::begin(UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    if (!useExtUart) {
        sysLog.info(TAG, "External UART2 communication disabled via useExtUart = false");
        return ESP_OK;
    }
    if (s_txQueue == nullptr) {
        s_txQueue = xQueueCreate(kTxQueueLength, sizeof(ButtonEvent));
        if (s_txQueue == nullptr) {
            sysLog.error(TAG, "Failed to create UART2 TX queue!");
            return ESP_ERR_NO_MEM;
        }
    }

    Serial2.begin(kExtUartBaudRate, SERIAL_8N1, kExtUartRxPin, kExtUartTxPin);
    pinMode(kExtUartRxPin, INPUT_PULLUP); // Keep RX idle-HIGH during Light Sleep even if peer is disconnected

    if (s_taskHandle == nullptr) {
        BaseType_t res = xTaskCreatePinnedToCore(
            &runUartTask,
            "uart2_task",
            stackSize,
            nullptr,
            taskPriority,
            &s_taskHandle,
            coreId
        );
        if (res != pdPASS) {
            sysLog.error(TAG, "Failed to create UART2 worker task!");
            return ESP_ERR_NO_MEM;
        }
    }

    sysLog.info(TAG, "UART2 started (RX: GPIO %u, TX: GPIO %u @ %lu baud)",
                kExtUartRxPin, kExtUartTxPin, kExtUartBaudRate);
    return ESP_OK;
}

void UartController::sendCommand(EventType cmd, uint32_t durationMs) const noexcept {
    if (!useExtUart || s_txQueue == nullptr) return;
    const ButtonEvent evt{cmd, durationMs};
    xQueueSend(s_txQueue, &evt, 0);
}

void UartController::prepareForSleep() const noexcept {
    if (!useExtUart || s_taskHandle == nullptr) return;

    if (s_txQueue != nullptr) {
        uint32_t waitedMs = 0;
        while (uxQueueMessagesWaiting(s_txQueue) > 0 && waitedMs < 60) {
            vTaskDelay(pdMS_TO_TICKS(5));
            waitedMs += 5;
        }
    }
    Serial2.flush();
}

void UartController::resumeFromSleep() const noexcept {
    if (useExtUart && s_taskHandle != nullptr) {
        xTaskNotifyGive(s_taskHandle);
    }
}

UBaseType_t UartController::stackWordsRemaining() const noexcept {
    return (s_taskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_taskHandle) : 0;
}
