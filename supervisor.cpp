#include "supervisor.hpp"
#include "logging.hpp"
#include "inputs.hpp"
#include "outputs.hpp"
#include "mpu_sensor.hpp"
#include "web_portal.hpp"
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "esp_sleep.h"
#include "esp_task_wdt.h"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG = "SUPERVISOR";

    TaskHandle_t s_supervisorTaskHandle = nullptr;
    TaskHandle_t s_core0WdtTaskHandle   = nullptr;

    enum PowerProfile : uint8_t {
        PROFILE_UNKNOWN = 0,
        PROFILE_ACTIVE  = 1, // Ignition ON (or active lights/inputs when !useIgnition)
        PROFILE_PARTIAL = 2, // Stationary Hazard or timed Web Portal active
        PROFILE_STANDBY = 3  // Completely idle: Light Sleep eligible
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

    bool anySignalOrInputActive() {
        const uint8_t activeMask = useIgnition
            ? inputs.getRawMask()
            : (inputs.getRawMask() & ~kMaskIgnition);

        if (activeMask != 0) {
            return true;
        }

        const OutputDiagState st = outputs.getDiagState();
        return st.frontLeft || st.frontRight || st.rearLeft || st.rearRight ||
               st.horn || st.brakeRequested || st.hazardActive ||
               st.relay7 || st.relay8;
    }
    void configureSleepWakePins(bool enable) {
        const gpio_int_type_t wakeLevel = kActiveLowButtons ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL;

        // Allow incoming UART2 start-bit (LOW level on GPIO 15) to wake ESP32 when UART2 is enabled
        if (useExtUart) {
            const auto uartRxPin = static_cast<gpio_num_t>(kExtUartRxPin);
            if (enable) {
                gpio_wakeup_enable(uartRxPin, GPIO_INTR_LOW_LEVEL);
            } else {
                gpio_wakeup_disable(uartRxPin);
            }
        }

        if (useIgnition) {
            const auto ignPin = static_cast<gpio_num_t>(Ignition.value);
            const auto hazPin = static_cast<gpio_num_t>(Hazard.value);
            if (enable) {
                gpio_wakeup_enable(ignPin, wakeLevel);
                gpio_wakeup_enable(hazPin, wakeLevel);
            } else {
                gpio_wakeup_disable(ignPin);
                gpio_wakeup_disable(hazPin);
            }
        } else {
            // Standalone mode (!useIgnition): wake immediately on Left, Right, Hazard, Horn, or Brake
            for (size_t i = 0; i < NUM_BUTTONS; ++i) {
                if (buttons[i] == &Ignition) continue;
                const auto pin = static_cast<gpio_num_t>(buttons[i]->value);
                if (enable) {
                    gpio_wakeup_enable(pin, wakeLevel);
                } else {
                    gpio_wakeup_disable(pin);
                }
            }
        }
    }

    uint8_t readWokenButtonMask() {
        uint8_t mask = inputs.getRawMask();
        const uint32_t st0 = GPIO.status;
        const uint32_t st1 = GPIO.status1.val;

        for (size_t i = 0; i < NUM_BUTTONS; ++i) {
            const uint8_t pin = buttons[i]->value;
            const bool intrLatched = (pin < 32)
                ? ((st0 & (1UL << pin)) != 0)
                : ((st1 & (1UL << (pin - 32))) != 0);
            if (intrLatched) {
                mask |= (1 << i);
            }
        }
        return mask;
    }

    /**
     * @brief Lightweight Core 0 heartbeat task subscribed to the Hardware Task Watchdog.
     *        Verifies Core 0 FreeRTOS scheduler health without waking idle output tasks.
     */
    void runCore0WatchdogTask(void* arg) {
        while (true) {
            if (esp_task_wdt_status(nullptr) == ESP_OK) {
                esp_task_wdt_reset();
            }
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }
    void runSupervisorTask(void* arg) {
        PowerProfile activeProfile      = PROFILE_UNKNOWN;
        uint32_t     standbyStartMs     = 0;
        bool         superWdtSubscribed = false;
        bool         core0WdtSubscribed = false;

        setTaskWdt(s_supervisorTaskHandle, superWdtSubscribed, true);
        setTaskWdt(s_core0WdtTaskHandle,   core0WdtSubscribed, true);

        while (true) {
            if (superWdtSubscribed) {
                esp_task_wdt_reset();
            }

            const uint32_t        now          = millis();
            const uint32_t        portalTmo    = webPortal.getPortalTimeoutMs();
            const bool            ignPinOn     = (inputs.getRawMask() & kMaskIgnition) != 0;
            const OutputDiagState outDiag      = outputs.getDiagState();
            const bool            auxActive    = outDiag.relay7 || outDiag.relay8;
            const bool            hazardActive = outDiag.hazardActive;
            const bool            portalBlocks = (portalTmo > 0) && webPortal.isRunning();
            const bool            systemActive = useIgnition
                ? ignPinOn
                : (!useLightSleep || anySignalOrInputActive());

            PowerProfile targetProfile = PROFILE_STANDBY;
            if (systemActive) {
                targetProfile = PROFILE_ACTIVE;
            } else if (hazardActive || auxActive || portalBlocks) {
                targetProfile = PROFILE_PARTIAL;
            }

            if (targetProfile != activeProfile) {
                activeProfile = targetProfile;
                const bool mpuReady = mpuSensor.isAvailable();

                if (activeProfile == PROFILE_ACTIVE) {
                    standbyStartMs = 0;
                    mpuSensor.setSleep(false);
                    if (mpuReady) {
                        sysLog.info(TAG, "Profile 1 (Active): Full system active, MPU6050 awake");
                    } else {
                        sysLog.info(TAG, "Profile 1 (Active): Full system active");
                    }
                } else if (activeProfile == PROFILE_PARTIAL) {
                    standbyStartMs = 0;
                    mpuSensor.setSleep(true);
                    if (mpuReady) {
                        sysLog.info(TAG, "Profile 2 (Stationary Hazard/Portal): MPU6050 in low-power sleep");
                    } else {
                        sysLog.info(TAG, "Profile 2 (Stationary Hazard/Portal)");
                    }
                } else {
                    standbyStartMs = now;
                    mpuSensor.setSleep(true);
                    if (useLightSleep) {
                        sysLog.info(TAG, "Profile 3 (Idle): Waiting %lu ms before Light Sleep", sleepDelayMs);
                    } else {
                        sysLog.info(TAG, "Profile 3 (Idle): Light Sleep disabled, staying awake");
                    }
                }
            }
            // Enter ESP32 Light Sleep once idle in Profile 3 for sleepDelayMs
            if (activeProfile == PROFILE_STANDBY && useLightSleep &&
                (now - standbyStartMs >= sleepDelayMs)) {

                // Double-check no input, output, aux relay, or timed portal woke up in the last millisecond
                const OutputDiagState sleepCheckDiag = outputs.getDiagState();
                const bool wokeBeforeSleep = useIgnition
                    ? (((inputs.getRawMask() & (kMaskIgnition | kMaskHazard)) != 0) ||
                       sleepCheckDiag.hazardActive || sleepCheckDiag.relay7 || sleepCheckDiag.relay8)
                    : anySignalOrInputActive();

                if (wokeBeforeSleep || ((webPortal.getPortalTimeoutMs() > 0) && webPortal.isRunning())) {
                    activeProfile = PROFILE_UNKNOWN;
                    vTaskDelay(pdMS_TO_TICKS(20));
                    continue;
                }

                sysLog.info(TAG, "Entering ESP32 Light Sleep...");

                // If portalTimeoutMs == 0 ("always on"), cleanly stop Wi-Fi before halting clocks
                const bool restartPortalOnWake = (webPortal.getPortalTimeoutMs() == 0) && autoLaunchWebOnIgn && webPortal.isRunning();
                if (webPortal.isRunning()) {
                    webPortal.stop();
                    uint32_t waitMs = 0;
                    while (webPortal.isRunning() && waitMs < 500) {
                        vTaskDelay(pdMS_TO_TICKS(10));
                        waitMs += 10;
                    }
                }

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

                // Notify dispatcher -> companion ESP32 before halting clocks in Light Sleep
                if (QueueHandle_t q = inputs.queueHandle(); q != nullptr) {
                    const ButtonEvent sleepEvt{CMD_SLEEP_ENTER, 0};
                    xQueueSend(q, &sleepEvt, 0);
                }
                vTaskDelay(pdMS_TO_TICKS(5)); // Yields to higher-priority event_ctrl_task to flush UART2

                Serial.flush();

                configureSleepWakePins(true);
                esp_sleep_enable_gpio_wakeup();

                // CPU halts here at ultra-low power until a configured wakeup pin is asserted
                esp_light_sleep_start();

                // Capture which pin woke the chip BEFORE clearing wakeup/interrupt status
                const uint8_t wokenMask = readWokenButtonMask();

                // Disable level wakeup immediately and restore edge ISRs + input task
                configureSleepWakePins(false);
                esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);

                // Re-subscribe both Core 1 & Core 0 heartbeat tasks to the Hardware Watchdog
                setTaskWdt(s_supervisorTaskHandle, superWdtSubscribed, true);
                setTaskWdt(s_core0WdtTaskHandle,   core0WdtSubscribed, true);
                if (superWdtSubscribed) {
                    esp_task_wdt_reset();
                }

                inputs.resumeFromSleep(wokenMask);
                if (QueueHandle_t q = inputs.queueHandle(); q != nullptr) {
                    const ButtonEvent wakeEvt{CMD_WAKE_UP, 0};
                    xQueueSend(q, &wakeEvt, 0);
                }
                vTaskDelay(pdMS_TO_TICKS(5)); // Yields to higher-priority event_ctrl_task to flush UART2

                if (restartPortalOnWake) {
                    webPortal.start();
                }

                sysLog.info(TAG, "Woke from Light Sleep (Cause: %d)", static_cast<int>(esp_sleep_get_wakeup_cause()));
                activeProfile  = PROFILE_UNKNOWN;
                standbyStartMs = millis();

                // Give btn_ctrl_task / uart2_task 30 ms to process the waking event
                vTaskDelay(pdMS_TO_TICKS(30));
                continue;
            }

            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }

} // namespace
// ============================================================================
// Public SystemSupervisor Interface (Global Instance)
// ============================================================================
SystemSupervisor supervisor;

esp_err_t SystemSupervisor::begin(UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    // 1. Configure ESP-IDF 5.x / Arduino Core 3.x Hardware Task Watchdog (3.0s panic timeout)
    esp_task_wdt_config_t wdtCfg = {};
    wdtCfg.timeout_ms     = kWatchdogTimeoutMs;
    wdtCfg.idle_core_mask = 0;    // Monitor explicit heartbeat tasks rather than idle tasks
    wdtCfg.trigger_panic  = true; // Force clean hardware reset if Core 0 or Core 1 hangs

    esp_err_t wdtErr = esp_task_wdt_reconfigure(&wdtCfg);
    if (wdtErr == ESP_ERR_INVALID_STATE) {
        // Watchdog not yet initialized by Arduino Core: initialize it now
        wdtErr = esp_task_wdt_init(&wdtCfg);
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
