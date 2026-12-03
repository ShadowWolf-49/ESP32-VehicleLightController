#pragma once

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "config.hpp"

// ============================================================================
// Multi-Core Power Profile & ESP32 Light-Sleep Supervisor
// ============================================================================
    struct SupervisorStackStats {
        UBaseType_t supervisorWords = 0;
        UBaseType_t core0WdtWords   = 0;
    };

struct SystemSupervisor {
    /**
     * @brief Launches the background power-management supervisor task on Core 1.
     */
    esp_err_t begin(UBaseType_t taskPriority = kSupervisorTaskPriority,
                    uint32_t stackSize = kSupervisorTaskStack,
                    BaseType_t coreId = kSupervisorTaskCore) const;

    /**
    * @brief Returns minimum free stack words for supervisor_task and core0_wdt_task.
    */
    SupervisorStackStats stackWordsRemaining() const noexcept;
};

// Global supervisor instance (Defined in supervisor.cpp)
extern SystemSupervisor supervisor;
