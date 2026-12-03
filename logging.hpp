#pragma once

#include <Arduino.h>
#include <cstdarg>
#include <cstddef>
#include "freertos/FreeRTOS.h"
#include "config.hpp"

// ============================================================================
// Asynchronous FreeRTOS Queue + 30-Entry Ring-Buffer Logger Struct
// ============================================================================
struct Logger {
    /**
     * @brief Initializes Serial (when enabled), creates the FreeRTOS log queue
     *        and buffer mutex, and starts the background logger worker task.
     */
    void begin(UBaseType_t queueLength = kLogQueueLength,
               UBaseType_t taskPriority = kLogTaskPriority,
               uint32_t stackSize = kLogTaskStack,
               BaseType_t coreId = kLogTaskCore) const;

    /**
     * @brief Enqueues a critical or recoverable error message (non-blocking).
     */
    void error(const char* tag, const char* format, ...) const;

    /**
     * @brief Enqueues a non-fatal warning message (non-blocking).
     */
    void warn(const char* tag, const char* format, ...) const;

    /**
     * @brief Enqueues a standard informational message (non-blocking).
     */
    void info(const char* tag, const char* format, ...) const;

    /**
     * @brief Enqueues a verbose debug message (non-blocking).
     */
    void debug(const char* tag, const char* format, ...) const;

    /**
     * @brief Returns how many log lines are currently stored in the RAM buffer (0..30).
     */
    size_t count() const;

    /**
     * @brief Prints all stored buffer entries to Serial in chronological order.
     */
    void dumpToSerial() const;

    /**
     * @brief Returns all stored buffer entries as a valid JSON array of strings
     *        ready to serve from a /api/logs web endpoint.
     */
    String getLogsJson(bool newestFirst = true) const;

    /**
     * @brief Returns all stored buffer entries as a single newline-separated String
     *        ready to render inside a webpage <pre> block or plain-text endpoint.
     */
    String getLogsText(bool newestFirst = true) const;

    /**
     * @brief Erases all stored entries from the 30-event RAM ring buffer.
     */
    void clearBuffer() const;

    /**
    * @brief Returns minimum free stack words remaining for the logger worker task.
    */
    UBaseType_t stackWordsRemaining() const noexcept;
};

// Global logger instance (Defined in logging.cpp)
extern Logger sysLog;
