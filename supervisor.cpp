#include "supervisor.hpp"
#include "logging.hpp"
#include "inputs.hpp"
#include "outputs.hpp"
#include "mpu_sensor.hpp"
#include "web_portal.hpp"
#include "driver/gpio.h"
#include "esp_sleep.h"
#include "esp_task_wdt.h"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG = "SUPERVISOR";

    TaskHandle_t s_supervisorTaskHandle = nullptr;
    TaskHandle_t s_core0WdtTaskHandle   = nullptr;

    enum PowerProfile : uint8_t {
        PROFILE_UNKNOWN = 0,
        PROFILE_ACTIVE  = 1, // Ignition ON: Full system + MPU6050 active
        PROFILE_PARTIAL = 2, // Ignition OFF, but Hazards ON or Web Portal active: MPU6050 sleeping
        PROFILE_STANDBY = 3  // Ignition OFF, Hazards OFF, Web Portal OFF: Light Sleep eligible
    };

    void setTaskWdt(TaskHandle_t handle, bool& isSubscribed, bool enable) {
        if (handle == nullptr) return;
        if (enable && !isSubscribed) {
            if (esp_task_wdt_add(handle) == ESP_OK) {
                isSubscribed = true;
            }
        } else if (!enable && isSubscribed) {
            if (esp_task_wdt_delete(handle) == ESP_OK) {
                isSubscribed = false;
            }
        }
    }

    /**
     * @brief Lightweight Core 0 heartbeat task subscribed to the Hardware Task Watchdog.
     *        Verifies Core 0 FreeRTOS scheduler health without waking idle output tasks.
     */
    void runCore0WatchdogTask(void* arg) {
        while (true) {
            // Only reset WDT while currently subscribed (avoids ESP_ERR_NOT_FOUND during sleep)
            if (esp_task_wdt_status(nullptr) == ESP_OK) {
                esp_task_wdt_reset();
            }
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    void runSupervisorTask(void* arg) {
        PowerProfile activeProfile     = PROFILE_UNKNOWN;
        uint32_t     standbyStartMs    = 0;
        bool         superWdtSubscribed = false;
        bool         core0WdtSubscribed = false;

        // Subscribe both Core 1 (supervisor) and Core 0 (heartbeat) to the Hardware Watchdog
        setTaskWdt(s_supervisorTaskHandle, superWdtSubscribed, true);
        setTaskWdt(s_core0WdtTaskHandle,   core0WdtSubscribed, true);

        while (true) {
            if (superWdtSubscribed) {
                esp_task_wdt_reset();
            }

            const uint32_t now           = millis();
            const bool     ignitionOn    = !useIgnition || ((inputs.getRawMask() & kMaskIgnition) != 0);
            const bool     hazardActive  = outputs.getDiagState().hazardActive;
            const bool     portalRunning = webPortal.isRunning();

            PowerProfile targetProfile = PROFILE_STANDBY;
            if (ignitionOn) {
                targetProfile = PROFILE_ACTIVE;
            } else if (hazardActive || portalRunning) {
                targetProfile = PROFILE_PARTIAL;
            }

            if (targetProfile != activeProfile) {
                activeProfile = targetProfile;

                if (activeProfile == PROFILE_ACTIVE) {
                    standbyStartMs = 0;
                    mpuSensor.setSleep(false);
                    sysLog.info(TAG, "Profile 1 (Active): MPU6050 awake, full telemetry enabled");
                } else if (activeProfile == PROFILE_PARTIAL) {
                    standbyStartMs = 0;
                    mpuSensor.setSleep(true);
                    sysLog.info(TAG, "Profile 2 (Stationary Hazard/Portal): MPU6050 in low-power sleep");
                } else {
                    standbyStartMs = now;
                    mpuSensor.setSleep(true);
                    sysLog.info(TAG, "Profile 3 (Idle): Waiting %lu ms before Light Sleep", sleepDelayMs);
                }
            }

            // Enter ESP32 Light Sleep once idle in Profile 3 for sleepDelayMs
            if (activeProfile == PROFILE_STANDBY && useLightSleep &&
                (now - standbyStartMs >= sleepDelayMs)) {

                // Double-check no input, hazard, or web portal woke up in the last millisecond
                if ((inputs.getRawMask() & (kMaskIgnition | kMaskHazard)) != 0 ||
                    outputs.getDiagState().hazardActive ||
                    webPortal.isRunning()) {
                    activeProfile = PROFILE_UNKNOWN;
                    vTaskDelay(pdMS_TO_TICKS(20));
                    continue;
                }

                sysLog.info(TAG, "Entering ESP32 Light Sleep (Wake: Ignition or Hazard)...");
                outputs.allOff();
                mpuSensor.setSleep(true);

                // Pause input polling task & disable normal edge interrupts before configuring level wakeup
                if (!inputs.prepareForSleep()) {
                    activeProfile = PROFILE_UNKNOWN;
                    vTaskDelay(pdMS_TO_TICKS(20));
                    continue;
                }

                // Unsubscribe both heartbeat tasks from WDT BEFORE halting clocks in Light Sleep
                setTaskWdt(s_core0WdtTaskHandle,   core0WdtSubscribed, false);
                setTaskWdt(s_supervisorTaskHandle, superWdtSubscribed, false);

                // Allow UART log buffer a brief moment to finish transmitting before halting clocks
                vTaskDelay(pdMS_TO_TICKS(50));
                Serial.flush();

                const gpio_int_type_t wakeLevel = kActiveLowButtons ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL;
                const auto ignPin = static_cast<gpio_num_t>(Ignition.value);
                const auto hazPin = static_cast<gpio_num_t>(Hazard.value);

                gpio_wakeup_enable(ignPin, wakeLevel);
                gpio_wakeup_enable(hazPin, wakeLevel);
                esp_sleep_enable_gpio_wakeup();

                // CPU halts here at ultra-low power until Ignition or Hazard is asserted
                esp_light_sleep_start();

                // Disable level wakeup immediately and restore edge ISRs + input task
                gpio_wakeup_disable(ignPin);
                gpio_wakeup_disable(hazPin);
                esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);

                // Re-subscribe both Core 1 & Core 0 heartbeat tasks to the Hardware Watchdog
                setTaskWdt(s_supervisorTaskHandle, superWdtSubscribed, true);
                setTaskWdt(s_core0WdtTaskHandle,   core0WdtSubscribed, true);
                if (superWdtSubscribed) {
                    esp_task_wdt_reset();
                }

                inputs.resumeFromSleep();

                sysLog.info(TAG, "Woke from Light Sleep (Cause: %d)", static_cast<int>(esp_sleep_get_wakeup_cause()));
                activeProfile  = PROFILE_UNKNOWN;
                standbyStartMs = millis();

                // Give btn_ctrl_task 30 ms to read the waking pin and emit CMD_IGNITION_ON or CMD_HAZARD_ON
                vTaskDelay(pdMS_TO_TICKS(30));
                continue;
            }

            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }

} // namespace

SystemSupervisor supervisor;

esp_err_t SystemSupervisor::begin(UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    // 1. Configure ESP-IDF 5.x / Arduino Core 3.x Hardware Task Watchdog (3.0s panic timeout)
    esp_task_wdt_config_t wdtCfg = {};
    wdtCfg.timeout_ms     = kWatchdogTimeoutMs;
    wdtCfg.idle_core_mask = 0;    // Monitor explicit heartbeat tasks rather than idle tasks
    wdtCfg.trigger_panic  = true; // Force clean hardware reset if Core 0 or Core 1 hangs

    esp_err_t wdtErr = esp_task_wdt_init(&wdtCfg);
    if (wdtErr == ESP_ERR_INVALID_STATE) {
        // Watchdog already initialized by Arduino Core: reconfigure with our timeout & panic rules
        wdtErr = esp_task_wdt_reconfigure(&wdtCfg);
    }
    if (wdtErr != ESP_OK) {
        sysLog.warn(TAG, "Task Watchdog init/reconfigure returned %d", wdtErr);
    }

    // 2. Spawn Core 0 scheduler heartbeat task
    if (xTaskCreatePinnedToCore(
            &runCore0WatchdogTask,
            "core0_wdt_task",
            kCore0WdtTaskStack,
            nullptr,
            kCore0WdtTaskPriority,
            &s_core0WdtTaskHandle,
            kCore0WdtTaskCore) != pdPASS) {
        sysLog.error(TAG, "Failed to create Core 0 watchdog task!");
        return ESP_ERR_NO_MEM;
    }

    // 3. Spawn Core 1 power & Light-Sleep supervisor task
    if (xTaskCreatePinnedToCore(
            &runSupervisorTask,
            "supervisor_task",
            stackSize,
            nullptr,
            taskPriority,
            &s_supervisorTaskHandle,
            coreId) != pdPASS) {
        sysLog.error(TAG, "Failed to create supervisor task!");
        return ESP_ERR_NO_MEM;
    }

    sysLog.info(TAG, "Power supervisor & dual-core Watchdog started (%lu ms timeout)", kWatchdogTimeoutMs);
    return ESP_OK;
}

SupervisorStackStats SystemSupervisor::stackWordsRemaining() const noexcept {
    SupervisorStackStats stats;
    stats.supervisorWords = (s_supervisorTaskHandle != nullptr)
        ? uxTaskGetStackHighWaterMark(s_supervisorTaskHandle) : 0;
    stats.core0WdtWords   = (s_core0WdtTaskHandle != nullptr)
        ? uxTaskGetStackHighWaterMark(s_core0WdtTaskHandle) : 0;
    return stats;
}