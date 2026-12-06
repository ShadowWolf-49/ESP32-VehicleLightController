#pragma once

#include <cstddef>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "config.hpp"

// ============================================================================
// System-Wide FreeRTOS Task Stack Telemetry
// ============================================================================
struct TaskStackInfo {
    const char* name;                       // Human-readable task label
    BaseType_t  coreId;                     // Assigned CPU core (0 or 1)
    UBaseType_t (*getFreeWords)() noexcept; // Live stack high-water mark reader

    UBaseType_t freeWords() const noexcept {
        return (getFreeWords != nullptr) ? getFreeWords() : 0;
    }
};

struct TaskStackList {
    const TaskStackInfo* items = nullptr;
    size_t               count = 0;

    const TaskStackInfo* begin() const noexcept { return items; }
    const TaskStackInfo* end()   const noexcept { return items + count; }
    size_t               size()  const noexcept { return count; }
    const TaskStackInfo& operator[](size_t i) const noexcept { return items[i]; }
};

// ============================================================================
// Central FreeRTOS Event Dispatcher Controller
// ============================================================================
struct EventDispatcher {
    esp_err_t begin(UBaseType_t taskPriority = kEventTaskPriority,
                    uint32_t stackSize = kEventTaskStack,
                    BaseType_t coreId = kEventTaskCore) const;

    UBaseType_t stackWordsRemaining() const noexcept;

    /**
     * @brief Returns a view of all registered system tasks for stack telemetry.
     *        Add new tasks as a single line in dispatcher.cpp.
     */
    TaskStackList allStackWordsRemaining() const noexcept;
};

extern EventDispatcher events;
