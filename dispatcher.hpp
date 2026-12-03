#pragma once

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "config.hpp"

// ============================================================================
// Central FreeRTOS Event Dispatcher Controller
// ============================================================================
struct EventDispatcher {
    /**
     * @brief Launches the dedicated background FreeRTOS event consumer task
     *        pinned to the configured core with custom stack and priority.
     */
    esp_err_t begin(UBaseType_t taskPriority = kEventTaskPriority,
                    uint32_t stackSize = kEventTaskStack,
                    BaseType_t coreId = kEventTaskCore) const;

    /**
    * @brief Returns minimum free stack words remaining for the event dispatcher task.
    */
    UBaseType_t stackWordsRemaining() const noexcept;
};

// Global event dispatcher instance (Defined in dispatcher.cpp)
extern EventDispatcher events;
