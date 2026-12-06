#pragma once

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "config.hpp"
#include "dispatcher.hpp"

// ============================================================================
// Captive-Portal Wi-Fi AP & Web Configuration / Diagnostics Server
// ============================================================================
struct WebPortalController {
    /**
     * @brief Starts the captive-portal Wi-Fi Access Point and background HTTP server
     *        task (or resets the inactivity timer if already running).
     */
    void start(UBaseType_t taskPriority = kWebTaskPriority,
               uint32_t stackSize = kWebTaskStack,
               BaseType_t coreId = kWebTaskCore) const;

    /**
     * @brief Signals the web portal task to shut down Wi-Fi and self-delete cleanly.
     */
    void stop() const noexcept;

    /**
     * @brief Returns true while the Wi-Fi portal task is active.
     */
    bool isRunning() const noexcept;

    /**
     * @brief Thread-safely returns the active portalTimeoutMs setting.
     */
    uint32_t getPortalTimeoutMs() const noexcept;

    /**
     * @brief Returns minimum free stack words remaining for the web portal task.
     */
    UBaseType_t stackWordsRemaining() const noexcept;
};

// Global web portal controller instance (Defined in web_portal.cpp)
extern WebPortalController webPortal;
