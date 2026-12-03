#include "logging.hpp"
#include <cstdio>
#include <cstring>
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {

    // ========================================================================
    // 1. Module-Private Queue Message, Ring Buffer & Sync Primitives
    // ========================================================================
    struct LogEntry {
        char line[kLogLineMaxLength];
    };

    QueueHandle_t     s_logQueue    = nullptr; // FreeRTOS queue carrying formatted LogEntry items
    SemaphoreHandle_t s_bufferMutex = nullptr; // Mutex protecting the 30-entry RAM ring buffer
    TaskHandle_t      s_logTask     = nullptr; // Handle to the background logger worker task

    char   s_buffer[kLogBufferCapacity][kLogLineMaxLength] = {};
    size_t s_head  = 0; // Points to the next write slot in s_buffer
    size_t s_count = 0; // Number of valid entries currently stored (0..30)

    // ========================================================================
    // 2. Internal Ring-Buffer & Formatting Helpers
    // ========================================================================

    /**
     * @brief Unlocked ring-buffer lookup (caller MUST hold s_bufferMutex before calling).
     */
    const char* getEntryUnlocked(size_t index) {
        if (index >= s_count) {
            return "";
        }
        const size_t oldest = (s_count < kLogBufferCapacity) ? 0 : s_head;
        const size_t actual = (oldest + index) % kLogBufferCapacity;
        return s_buffer[actual];
    }

    /**
     * @brief Appends a formatted line into the 30-entry RAM ring buffer safely.
     */
    void pushToRingBuffer(const char* line) {
        if (s_bufferMutex == nullptr) return;

        if (xSemaphoreTake(s_bufferMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            strncpy(s_buffer[s_head], line, kLogLineMaxLength - 1);
            s_buffer[s_head][kLogLineMaxLength - 1] = '\0';
            s_head = (s_head + 1) % kLogBufferCapacity;
            if (s_count < kLogBufferCapacity) {
                ++s_count;
            }
            xSemaphoreGive(s_bufferMutex);
        }
    }

    /**
     * @brief Formats a log message and pushes it onto s_logQueue without blocking.
     */
    void enqueueLog(const char* levelStr, const char* tag, const char* format, va_list args) {
        char msgBuffer[kLogLineMaxLength];
        vsnprintf(msgBuffer, sizeof(msgBuffer), format, args);

        LogEntry entry;
        snprintf(entry.line, sizeof(entry.line), "[%8lu ms] [%s] [%s] %s", millis(), levelStr, tag, msgBuffer);

        // If log.begin() hasn't run yet, fall back to immediate output so early logs aren't lost
        if (s_logQueue == nullptr) {
            if (logTarget == LOG_TO_SERIAL || logTarget == LOG_TO_BOTH) {
                Serial.println(entry.line);
            }
            return;
        }

        // Non-blocking send (0 ticks): drops message rather than stalling real-time tasks
        xQueueSend(s_logQueue, &entry, 0);
    }

    // ========================================================================
    // 3. Background Logger Worker Task (Pinned to Core 0)
    // ========================================================================

    /**
     * @brief Sleeps at 0% CPU until a LogEntry arrives in s_logQueue, then handles
     *        slow Serial UART transmission and ring-buffer storage asynchronously.
     */
    void runLoggerTask(void* arg) {
        LogEntry entry;

        while (true) {
            if (xQueueReceive(s_logQueue, &entry, portMAX_DELAY) == pdTRUE) {
                if (!useLogging) {
                    continue;
                }

                if (logTarget == LOG_TO_SERIAL || logTarget == LOG_TO_BOTH) {
                    Serial.println(entry.line);
                }

                if (logTarget == LOG_TO_BUFFER || logTarget == LOG_TO_BOTH) {
                    pushToRingBuffer(entry.line);
                }
            }
        }
    }

} // namespace
// ============================================================================
// 4. Public Logger Interface (Global Instance)
// ============================================================================
Logger sysLog;

void Logger::begin(UBaseType_t queueLength, UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    if (useLogging && (logTarget == LOG_TO_SERIAL || logTarget == LOG_TO_BOTH)) {
        Serial.begin(kSerialBaudRate);
        // Short delay allows native USB CDC serial ports (ESP32-S3/C3) to enumerate
        delay(100);
    }

    if (s_bufferMutex == nullptr) {
        s_bufferMutex = xSemaphoreCreateMutex();
    }
    clearBuffer();

    if (s_logQueue == nullptr) {
        s_logQueue = xQueueCreate(queueLength, sizeof(LogEntry));
    }

    if (s_logQueue != nullptr && s_logTask == nullptr) {
        xTaskCreatePinnedToCore(&runLoggerTask, "log_worker_task", stackSize, nullptr, taskPriority, &s_logTask, coreId);
    }
}

void Logger::error(const char* tag, const char* format, ...) const {
    if (!useLogging || LOG_LEVEL_ERROR > logLevel) return;
    va_list args;
    va_start(args, format);
    enqueueLog("ERR ", tag, format, args);
    va_end(args);
}

void Logger::warn(const char* tag, const char* format, ...) const {
    if (!useLogging || LOG_LEVEL_WARN > logLevel) return;
    va_list args;
    va_start(args, format);
    enqueueLog("WARN", tag, format, args);
    va_end(args);
}

void Logger::info(const char* tag, const char* format, ...) const {
    if (!useLogging || LOG_LEVEL_INFO > logLevel) return;
    va_list args;
    va_start(args, format);
    enqueueLog("INFO", tag, format, args);
    va_end(args);
}

void Logger::debug(const char* tag, const char* format, ...) const {
    if (!useLogging || LOG_LEVEL_DEBUG > logLevel) return;
    va_list args;
    va_start(args, format);
    enqueueLog("DBG ", tag, format, args);
    va_end(args);
}

size_t Logger::count() const {
    if (s_bufferMutex == nullptr) return 0;

    size_t c = 0;
    if (xSemaphoreTake(s_bufferMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        c = s_count;
        xSemaphoreGive(s_bufferMutex);
    }
    return c;
}

void Logger::dumpToSerial() const {
    if (s_bufferMutex == nullptr) return;

    if (xSemaphoreTake(s_bufferMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        Serial.printf("--- Stored Logs (%u / %u) ---\n",
                      static_cast<unsigned>(s_count),
                      static_cast<unsigned>(kLogBufferCapacity));
        for (size_t i = 0; i < s_count; ++i) {
            Serial.println(getEntryUnlocked(i));
        }
        Serial.println("-----------------------------");
        xSemaphoreGive(s_bufferMutex);
    }
}

String Logger::getLogsJson(bool newestFirst) const {
    String out;
    out.reserve(kLogBufferCapacity * 72);
    out += '[';

    if (s_bufferMutex != nullptr && xSemaphoreTake(s_bufferMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        for (size_t i = 0; i < s_count; ++i) {
            if (i > 0) {
                out += ',';
            }

            const size_t logicalIdx = newestFirst ? (s_count - 1 - i) : i;
            const char* line        = getEntryUnlocked(logicalIdx);

            out += '"';
            for (const char* p = line; *p != '\0'; ++p) {
                switch (*p) {
                    case '"':  out += "\\\""; break;
                    case '\\': out += "\\\\"; break;
                    case '\n': out += "\\n";  break;
                    case '\r': out += "\\r";  break;
                    case '\t': out += "\\t";  break;
                    default:   out += *p;     break;
                }
            }
            out += '"';
        }
        xSemaphoreGive(s_bufferMutex);
    }

    out += ']';
    return out;
}

String Logger::getLogsText(bool newestFirst) const {
    String out;
    out.reserve(kLogBufferCapacity * 64);

    if (s_bufferMutex != nullptr && xSemaphoreTake(s_bufferMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        for (size_t i = 0; i < s_count; ++i) {
            const size_t logicalIdx = newestFirst ? (s_count - 1 - i) : i;
            out += getEntryUnlocked(logicalIdx);
            out += '\n';
        }
        xSemaphoreGive(s_bufferMutex);
    }

    return out;
}

void Logger::clearBuffer() const {
    if (s_bufferMutex == nullptr) return;

    if (xSemaphoreTake(s_bufferMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        s_head  = 0;
        s_count = 0;
        xSemaphoreGive(s_bufferMutex);
    }
}

UBaseType_t Logger::stackWordsRemaining() const noexcept {
    return (s_logTask != nullptr) ? uxTaskGetStackHighWaterMark(s_logTask) : 0;
}
