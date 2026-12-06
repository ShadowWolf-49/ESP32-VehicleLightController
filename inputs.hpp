#pragma once

#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "config.hpp"

// ============================================================================
// Hybrid IRAM-ISR + FreeRTOS Task Input Controller
// ============================================================================
struct InputController {
    /**
     * @brief Configures GPIOs, attaches IRAM edge interrupts, creates the FreeRTOS
     *        event queue & state mailboxes, and starts the background input task.
     */
    esp_err_t begin(UBaseType_t taskPriority = kInputTaskPriority,
                    uint32_t stackSize = kInputTaskStack,
                    BaseType_t coreId = kInputTaskCore) const;

    /**
     * @brief Returns the raw FreeRTOS event queue handle consumed by EventDispatcher.
     */
    QueueHandle_t queueHandle() const noexcept;

    /**
     * @brief Returns a bitmask of currently pressed hardware inputs (kMaskLeft..kMaskIgnition).
     */
    uint8_t getRawMask() const noexcept;

    /**
     * @brief Returns true if the physical brake switch is currently held.
     */
    bool isBrakePressed() const noexcept;

    /**
     * @brief Resets active signal tracking to Off via FreeRTOS mailbox overwrite.
     */
    void notifySignalsOff() const noexcept;

    /**
     * @brief Pauses input polling and detaches edge interrupts before Light Sleep.
     */
    bool prepareForSleep() const noexcept;

    /**
     * @brief Re-attaches edge interrupts after Light Sleep and resumes polling
     *        with any pin mask that triggered wakeup.
     */
    void resumeFromSleep(uint8_t wokenMask = 0) const noexcept;

    /**
     * @brief Returns minimum free stack words remaining for the input polling task.
     */
    UBaseType_t stackWordsRemaining() const noexcept;
};

// Global input controller instance (Defined in inputs.cpp)
extern InputController inputs;
