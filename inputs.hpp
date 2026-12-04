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
     * @brief Configures GPIOs, installs the IRAM ISR service, creates the FreeRTOS
     *        event queue & state mailboxes, and starts the background input task.
     */
    esp_err_t begin(UBaseType_t queueLength = kButtonQueueLength,
                    UBaseType_t taskPriority = kInputTaskPriority,
                    uint32_t stackSize = kInputTaskStack,
                    BaseType_t coreId = kInputTaskCore) const;

    /**
     * @brief Blocks up to ticksToWait for the next ButtonEvent from the queue.
     */
    bool receiveEvent(ButtonEvent& outEvent, TickType_t ticksToWait = portMAX_DELAY) const;

    /**
     * @brief Returns the raw FreeRTOS event queue handle.
     */
    QueueHandle_t queueHandle() const noexcept;

    /**
     * @brief Resets active signal tracking to Off via FreeRTOS mailbox overwrite.
     */
    void notifySignalsOff() const noexcept;

    /**
     * @brief Peeks the physical brake switch mailbox (returns true if held).
     */
    bool isBrakePressed() const noexcept;

    /**
    * @brief Returns a bitmask of currently pressed hardware inputs (kMaskLeft..kMaskIgnition).
    */
    uint8_t getRawMask() const noexcept;

    /**
     * @brief Pauses input polling and disables button edge interrupts before Light Sleep.
     *        Returns false if any momentary button or ignition is currently active.
     */
    bool prepareForSleep() const noexcept;

    /**
     * @brief Re-enables button edge interrupts after Light Sleep and wakes the polling
     *        task immediately if any button is currently active or triggered wakeup.
     */
    void resumeFromSleep(uint8_t wokenMask = 0) const noexcept;

    /**
    * @brief Returns minimum free stack words remaining for the input polling task.
    */
    UBaseType_t stackWordsRemaining() const noexcept;
};

// Global input controller instance (Defined in inputs.cpp)
extern InputController inputs;
