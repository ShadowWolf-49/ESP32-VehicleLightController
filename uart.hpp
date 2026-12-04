#pragma once

#include <Arduino.h>
#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "config.hpp"

// ============================================================================
// External ESP32-to-ESP32 UART2 (Serial2) Command & Telemetry Bridge
// ============================================================================
struct UartController {
    /**
     * @brief Initializes Serial2 on kExtUartRxPin (GPIO 15) / kExtUartTxPin (GPIO 23),
     *        creates the TX queue, and starts the background UART worker task.
     */
    esp_err_t begin(UBaseType_t taskPriority = 5,
                    uint32_t stackSize = 2560,
                    BaseType_t coreId = 0) const;

    /**
     * @brief Queues a command event and optional duration/value to send to the
     *        connected ESP32 over UART2 (non-blocking).
     *        Wire format: $<CMD_ID>,<DURATION_MS>*<XOR_CHECKSUM_HEX>\n
     */
    void sendCommand(EventType cmd, uint32_t durationMs = 0) const noexcept;

    /**
     * @brief Flushes pending TX bytes before ESP32 Light Sleep.
     */
    void prepareForSleep() const noexcept;

    /**
     * @brief Resumes UART2 processing after ESP32 Light Sleep wakeup.
     */
    void resumeFromSleep() const noexcept;

    /**
     * @brief Returns minimum free stack words remaining for the UART worker task.
     */
    UBaseType_t stackWordsRemaining() const noexcept;
};

// Global external UART controller instance (Defined in uart.cpp)
extern UartController extUart;