#include "inputs.hpp"
#include "logging.hpp"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG = "INPUTS";

    // ========================================================================
    // 1. Module-Private State, Plain Enums & 1-Item FreeRTOS Mailboxes
    // ========================================================================
    enum State : uint8_t {
        STATE_IDLE,           // No momentary buttons pressed
        STATE_DEBOUNCE_COMBO, // Waiting up to comboWindowMs to detect multi-button combinations
        STATE_SINGLE_ACTIVE,  // Tracking a single held button (Left, Right, or Horn) until release
        STATE_COMBO_LOCKED    // Event already fired; ignoring remaining buttons until all release
    };

    // Tracks which directional/hazard signal is currently active for toggle/cancel logic
    enum SignalState : uint8_t {
        SIG_OFF,    // All turn signals and hazards are currently off
        SIG_LEFT,   // Left turn signal is currently active
        SIG_RIGHT,  // Right turn signal is currently active
        SIG_HAZARD  // Hazard lights are currently active
    };

    QueueHandle_t     s_queue          = nullptr; // FreeRTOS event queue holding pending ButtonEvent items
    QueueHandle_t     s_signalMailbox  = nullptr; // 1-item mailbox storing current SignalState
    QueueHandle_t     s_brakeMailbox   = nullptr; // 1-item mailbox storing physical brake switch state (bool)
    SemaphoreHandle_t s_sleepMutex     = nullptr; // Mutex protecting task/ISR state during Light Sleep transition
    TaskHandle_t      s_taskHandle     = nullptr; // Handle to the background button polling task
    bool              s_inLightSleep   = false;   // True while ESP32 is preparing for or inside Light Sleep

    // ========================================================================
    // 2. Thread-Safe Mailbox & Hardware Helpers
    // ========================================================================

    SignalState getActiveSignal() {
        SignalState sig = SIG_OFF;
        if (s_signalMailbox != nullptr) {
            xQueuePeek(s_signalMailbox, &sig, 0);
        }
        return sig;
    }

    void setActiveSignal(SignalState sig) {
        if (s_signalMailbox != nullptr) {
            xQueueOverwrite(s_signalMailbox, &sig);
        }
    }

    void setPhysicalBrake(bool pressed) {
        if (s_brakeMailbox != nullptr) {
            xQueueOverwrite(s_brakeMailbox, &pressed);
        }
    }

    /**
     * @brief Enables or disables hardware interrupts on all configured button pins.
     */
    void setInterruptsEnabled(bool enable) {
        for (size_t i = 0; i < NUM_BUTTONS; ++i) {
            const auto pin = static_cast<gpio_num_t>(buttons[i]->value);
            if (enable) {
                gpio_intr_enable(pin);
            } else {
                gpio_intr_disable(pin);
            }
        }
    }

    /**
     * @brief GPIO Interrupt Service Routine (ISR).
     *
     * Marked with IRAM_ATTR so it executes from internal Instruction RAM.
     * Disables interrupts on all button pins immediately to prevent mechanical
     * contact bounce from flooding the CPU, then wakes the worker task.
     */
    void IRAM_ATTR onButtonIsr(void* arg) {
        for (size_t i = 0; i < NUM_BUTTONS; ++i) {
            gpio_intr_disable(static_cast<gpio_num_t>(buttons[i]->value));
        }

        BaseType_t higherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(s_taskHandle, &higherPriorityTaskWoken);
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
    }

    /**
     * @brief Reads all configured GPIOs and returns a bitmask of active inputs.
     */
    uint8_t readButtonsMask() {
        const int activeLevel = kActiveLowButtons ? 0 : 1;
        uint8_t mask = 0;

        for (size_t i = 0; i < NUM_BUTTONS; ++i) {
            if (gpio_get_level(static_cast<gpio_num_t>(buttons[i]->value)) == activeLevel) {
                mask |= (1 << i);
            }
        }
        return mask;
    }

    /**
     * @brief Packages an EventType and duration into a ButtonEvent and sends it to the queue.
     */
    void sendEvent(EventType type, uint32_t durationMs = 0) {
        const ButtonEvent evt{type, durationMs};
        // Non-blocking send (0 ticks) so input polling never stalls if consumer lags
        if (xQueueSend(s_queue, &evt, 0) != pdTRUE) {
            sysLog.warn(TAG, "Queue full! Dropped event ID: %u", static_cast<unsigned>(type));
        }
    }

    // ========================================================================
    // 3. Directional Turn Signal & Hazard Override Logic
    // ========================================================================

    /**
     * @brief Handles Left or Right button presses, applying hazardOffStyle rules
     *        when Hazards are active and toggling off (CMD_OFF) if already active.
     */
    void handleDirectionalPress(bool isLeft, bool isQuickTap, uint32_t durationMs, State& outNextState) {
        const SignalState targetSignal  = isLeft ? SIG_LEFT : SIG_RIGHT;
        const SignalState currentSignal = getActiveSignal();
        const EventType pressCmd        = isLeft ? CMD_LEFT : CMD_RIGHT;
        const EventType timeCmd         = isLeft ? CMD_LEFT_TIME : CMD_RIGHT_TIME;

        // 1. Check hazard override behavior if Hazards are currently active
        if (currentSignal == SIG_HAZARD) {
            if (hazardOffStyle == HAZARD_IGNORE_TURNS) {
                // Option 1: Ignore Left/Right while Hazards are on
                outNextState = isQuickTap ? STATE_IDLE : STATE_COMBO_LOCKED;
                return;
            } 
            else if (hazardOffStyle == HAZARD_CANCEL_ALL_OFF) {
                // Option 3: Cancel Hazards and turn all signals off
                setActiveSignal(SIG_OFF);
                sendEvent(CMD_OFF);
                outNextState = isQuickTap ? STATE_IDLE : STATE_COMBO_LOCKED;
                return;
            }
            // HAZARD_SWITCH_TO_TURN: Fall through to override Hazards with the turn signal
        }

        // 2. Pressing the same directional button that is already active cancels it
        if (currentSignal == targetSignal) {
            setActiveSignal(SIG_OFF);
            sendEvent(CMD_OFF);
            outNextState = isQuickTap ? STATE_IDLE : STATE_COMBO_LOCKED;
            return;
        }

        // 3. Activate the requested turn signal
        setActiveSignal(targetSignal);
        sendEvent(pressCmd);

        if (isQuickTap) {
            // Button was already released inside the combo window: send duration now
            sendEvent(timeCmd, durationMs);
            outNextState = STATE_IDLE;
        } else {
            // Button is still held down: transition to STATE_SINGLE_ACTIVE to measure release duration
            outNextState = STATE_SINGLE_ACTIVE;
        }
    }
    // ========================================================================
    // 4. Main Button Processing Task (State Machine)
    // ========================================================================

    void runTaskLoop(void* arg) {
        uint8_t prevStateSwitch   = 0;
        TickType_t ignitionOnTick = 0;

        while (true) {
            // Sleep indefinitely (0% CPU usage) until woken by onButtonIsr()
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

            if (s_sleepMutex != nullptr && xSemaphoreTake(s_sleepMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                if (s_inLightSleep) {
                    xSemaphoreGive(s_sleepMutex);
                    continue;
                }
                xSemaphoreGive(s_sleepMutex);
            }

            uint8_t current = readButtonsMask();

            // Glitch filter: if the pin already returned to idle, ignore noise spike
            if (current == 0 && prevStateSwitch == 0) {
                if (s_sleepMutex != nullptr && xSemaphoreTake(s_sleepMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    if (!s_inLightSleep) {
                        setInterruptsEnabled(true);
                    }
                    xSemaphoreGive(s_sleepMutex);
                }
                continue;
            }

            State state = STATE_IDLE;
            uint8_t trackedMomentary = 0;
            TickType_t pressStartTick = 0;

            // Active polling loop: runs at kPollIntervalMs while any input is active
            while (current != 0 || prevStateSwitch != 0 || state != STATE_IDLE) {
                const TickType_t now = xTaskGetTickCount();

                // ------------------------------------------------------------
                // Part A: Maintained Switches (Ignition & Brake)
                // ------------------------------------------------------------
                const uint8_t rawStateSwitch = current & kStateSwitchMask;
                const bool isIgnitionOn      = (rawStateSwitch & kMaskIgnition) != 0;

                // When useIgnition is true and Ignition is OFF, mask out Brake so it is
                // blocked while OFF and triggers cleanly if held when Ignition turns ON.
                const uint8_t effectiveStateSwitch = (!useIgnition || isIgnitionOn)
                                                         ? rawStateSwitch
                                                         : (rawStateSwitch & ~kMaskBrake);

                const uint8_t changedSwitch = effectiveStateSwitch ^ prevStateSwitch;

                if (changedSwitch & kMaskIgnition) {
                    if (isIgnitionOn) {
                        ignitionOnTick = now;
                        sendEvent(CMD_IGNITION_ON);

                        // Fire CMD_CONFIG immediately if Left+Right+Hazard are already held at turn-on
                        if (useIgnition && ((current & kMomentaryMask) == kComboConfig)) {
                            sendEvent(CMD_CONFIG);
                            trackedMomentary = kComboConfig;
                            state = STATE_COMBO_LOCKED;
                        }
                    } else {
                        sendEvent(CMD_IGNITION_OFF);
                        // Cancel active Left/Right blinker when Ignition turns OFF (keep Hazards)
                        if (useIgnition && getActiveSignal() != SIG_HAZARD) {
                            setActiveSignal(SIG_OFF);
                        }
                    }
                }

                if (changedSwitch & kMaskBrake) {
                    const bool brakeEngaged = (effectiveStateSwitch & kMaskBrake) != 0;
                    setPhysicalBrake(brakeEngaged);
                    sendEvent(brakeEngaged ? CMD_BRAKE_ON : CMD_BRAKE_OFF);
                }

                prevStateSwitch = effectiveStateSwitch;

                // ------------------------------------------------------------
                // Part B: Momentary Buttons & Combos State Machine
                // ------------------------------------------------------------
                const uint8_t rawMomentary  = current & kMomentaryMask;
                // When useIgnition is true and Ignition is OFF, allow ONLY the Hazard button
                const uint8_t allowedMask   = (!useIgnition || isIgnitionOn) ? kMomentaryMask : kMaskHazard;
                const uint8_t currMomentary = current & allowedMask;

                switch (state) {
                    // --------------------------------------------------------
                    // STATE 1: Waiting for initial momentary button press
                    // --------------------------------------------------------
                    case STATE_IDLE:
                        if (useIgnition && !isIgnitionOn && (rawMomentary & ~kMaskHazard) != 0) {
                            // Block Horn+Hazard (CMD_WEB) and other buttons while Ignition is OFF
                            state = STATE_COMBO_LOCKED;
                        } else if (currMomentary != 0) {
                            trackedMomentary = currMomentary;
                            pressStartTick   = now;
                            state            = STATE_DEBOUNCE_COMBO;
                        }
                        break;

                    // --------------------------------------------------------
                    // STATE 2: Wait up to comboWindowMs to detect multi-button combos
                    // --------------------------------------------------------
                    case STATE_DEBOUNCE_COMBO: {
                        if (useIgnition && !isIgnitionOn && (rawMomentary & ~kMaskHazard) != 0) {
                            state = STATE_COMBO_LOCKED;
                            break;
                        }
                        trackedMomentary |= currMomentary;

                        // Extend combo window to configIgnWindowMs right after Ignition ON
                        // if held buttons are part of Left + Right + Hazard
                        const bool inIgnConfigGrace = useIgnition && isIgnitionOn &&
                            (pdTICKS_TO_MS(now - ignitionOnTick) <= configIgnWindowMs) &&
                            ((trackedMomentary & ~kComboConfig) == 0);

                        const uint32_t effectiveComboWindowMs =
                            (inIgnConfigGrace && configIgnWindowMs > comboWindowMs)
                                ? configIgnWindowMs
                                : comboWindowMs;

                        if (trackedMomentary == kComboConfig) {
                            // When useIgnition is true, CMD_CONFIG is only permitted at Ignition turn-on
                            const bool allowConfig = !useIgnition ||
                                (isIgnitionOn && (pdTICKS_TO_MS(now - ignitionOnTick) <= configIgnWindowMs));

                            if (allowConfig) {
                                sendEvent(CMD_CONFIG);
                            }
                            state = STATE_COMBO_LOCKED;
                        } 
                        else if (trackedMomentary == kComboEnableWeb) {
                            sendEvent(CMD_WEB);
                            state = STATE_COMBO_LOCKED;
                        } 
                        else if (currMomentary == 0) {
                            // Quick tap: released before comboWindowMs expired
                            const uint32_t duration = pdTICKS_TO_MS(now - pressStartTick);

                            if (trackedMomentary == kMaskLeft) {
                                handleDirectionalPress(true, true, duration, state);
                            } else if (trackedMomentary == kMaskRight) {
                                handleDirectionalPress(false, true, duration, state);
                            } else if (trackedMomentary == kMaskHazard) {
                                if (getActiveSignal() == SIG_HAZARD) {
                                    setActiveSignal(SIG_OFF);
                                    sendEvent(CMD_OFF);
                                } else {
                                    setActiveSignal(SIG_HAZARD);
                                    sendEvent(CMD_HAZARD_ON);
                                }
                                state = STATE_IDLE;
                            } else if (trackedMomentary == kMaskHorn) {
                                sendEvent(CMD_HORN_ON);
                                sendEvent(CMD_HORN_OFF);
                                state = STATE_IDLE;
                            } else {
                                state = STATE_IDLE;
                            }
                        } 
                        else if (pdTICKS_TO_MS(now - pressStartTick) >= effectiveComboWindowMs) {
                            // Combo window expired: commit to single button
                            if (trackedMomentary == kMaskLeft) {
                                handleDirectionalPress(true, false, 0, state);
                            } else if (trackedMomentary == kMaskRight) {
                                handleDirectionalPress(false, false, 0, state);
                            } else if (trackedMomentary == kMaskHazard) {
                                if (getActiveSignal() == SIG_HAZARD) {
                                    setActiveSignal(SIG_OFF);
                                    sendEvent(CMD_OFF);
                                } else {
                                    setActiveSignal(SIG_HAZARD);
                                    sendEvent(CMD_HAZARD_ON);
                                }
                                state = STATE_COMBO_LOCKED;
                            } else if (trackedMomentary == kMaskHorn) {
                                sendEvent(CMD_HORN_ON);
                                state = STATE_SINGLE_ACTIVE;
                            } else {
                                // Unrecognized multi-button press: ignore until released
                                state = STATE_COMBO_LOCKED;
                            }
                        }
                        break;
                    }
                    // --------------------------------------------------------
                    // STATE 3: Single button held; wait for release to send time/off
                    // --------------------------------------------------------
                    case STATE_SINGLE_ACTIVE:
                        if ((currMomentary & trackedMomentary) == 0) {
                            const uint32_t duration = pdTICKS_TO_MS(now - pressStartTick);

                            if (trackedMomentary == kMaskLeft) {
                                sendEvent(CMD_LEFT_TIME, duration);
                            } else if (trackedMomentary == kMaskRight) {
                                sendEvent(CMD_RIGHT_TIME, duration);
                            } else if (trackedMomentary == kMaskHorn) {
                                sendEvent(CMD_HORN_OFF);
                            }

                            state = (currMomentary == 0) ? STATE_IDLE : STATE_COMBO_LOCKED;
                        }
                        break;

                    // --------------------------------------------------------
                    // STATE 4: Suppress events until all momentary buttons release
                    // --------------------------------------------------------
                    case STATE_COMBO_LOCKED:
                        if ((current & kMomentaryMask) == 0) {
                            state = STATE_IDLE;
                        }
                        break;
                }

                vTaskDelay(pdMS_TO_TICKS(kPollIntervalMs));
                current = readButtonsMask();
            }

            // All switches/buttons are idle: re-arm hardware interrupts before sleeping
            if (s_sleepMutex != nullptr && xSemaphoreTake(s_sleepMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                if (!s_inLightSleep) {
                    setInterruptsEnabled(true);
                }
                xSemaphoreGive(s_sleepMutex);
            }
        }
    }

} // namespace

// ============================================================================
// 5. Public InputController Interface (Global Instance)
// ============================================================================
InputController inputs;

esp_err_t InputController::begin(UBaseType_t queueLength, UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    // 1. Create the FreeRTOS event queue and 1-item state mailboxes
    s_queue         = xQueueCreate(queueLength, sizeof(ButtonEvent));
    s_signalMailbox = xQueueCreate(1, sizeof(SignalState));
    s_brakeMailbox  = xQueueCreate(1, sizeof(bool));
    s_sleepMutex    = xSemaphoreCreateMutex();

    if (s_queue == nullptr || s_signalMailbox == nullptr || s_brakeMailbox == nullptr || s_sleepMutex == nullptr) {
        sysLog.error(TAG, "Failed to create FreeRTOS queues/mailboxes");
        return ESP_ERR_NO_MEM;
    }

    setActiveSignal(SIG_OFF);
    setPhysicalBrake(false);

    // 2. Create the background worker task BEFORE enabling GPIO interrupts so
    //    s_taskHandle is guaranteed to be valid if an interrupt fires immediately.
    BaseType_t res = xTaskCreatePinnedToCore(&runTaskLoop, "btn_ctrl_task", stackSize, nullptr, taskPriority, &s_taskHandle, coreId);
    if (res != pdPASS) {
        sysLog.error(TAG, "Failed to create button task");
        return ESP_ERR_NO_MEM;
    }

    // 3. Build a 64-bit GPIO mask from all configured Button objects
    uint64_t pinBitMask = 0;
    for (size_t i = 0; i < NUM_BUTTONS; ++i) {
        pinBitMask |= (1ULL << buttons[i]->value);
    }

    // 4. Configure all button pins with the active edge and internal pull resistors
    gpio_config_t ioConf = {};
    ioConf.intr_type    = kActiveLowButtons ? GPIO_INTR_NEGEDGE : GPIO_INTR_POSEDGE;
    ioConf.mode         = GPIO_MODE_INPUT;
    ioConf.pin_bit_mask = pinBitMask;
    ioConf.pull_down_en = (!kActiveLowButtons && kEnableInternalPullups) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;
    ioConf.pull_up_en   = (kActiveLowButtons && kEnableInternalPullups) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;

    esp_err_t err = gpio_config(&ioConf);
    if (err != ESP_OK) {
        sysLog.error(TAG, "gpio_config failed: %d", err);
        return err;
    }

    // 5. Install GPIO ISR service with ESP_INTR_FLAG_IRAM so interrupts remain
    //    active even when Flash cache is disabled (e.g., NVS writes or OTA).
    err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        sysLog.error(TAG, "gpio_install_isr_service failed: %d", err);
        return err;
    }

    // 6. Attach the IRAM ISR handler to each configured button pin
    for (size_t i = 0; i < NUM_BUTTONS; ++i) {
        const auto pin = static_cast<gpio_num_t>(buttons[i]->value);
        err = gpio_isr_handler_add(pin, &onButtonIsr, nullptr);
        if (err != ESP_OK) {
            sysLog.error(TAG, "Failed to attach ISR on GPIO %u: %d", pin, err);
            return err;
        }
    }

    // 7. Boot-time check: wake the task immediately if Ignition or any button is already active
    if (readButtonsMask() != 0) {
        xTaskNotifyGive(s_taskHandle);
    }

    sysLog.info(TAG, "Initialized (%u inputs on Core %d)", NUM_BUTTONS, coreId);
    return ESP_OK;
}

bool InputController::receiveEvent(ButtonEvent& outEvent, TickType_t ticksToWait) const {
    return (s_queue != nullptr) && (xQueueReceive(s_queue, &outEvent, ticksToWait) == pdTRUE);
}

QueueHandle_t InputController::queueHandle() const noexcept {
    return s_queue;
}

void InputController::notifySignalsOff() const noexcept {
    setActiveSignal(SIG_OFF);
}

bool InputController::isBrakePressed() const noexcept {
    bool pressed = false;
    if (s_brakeMailbox != nullptr) {
        xQueuePeek(s_brakeMailbox, &pressed, 0);
    }
    return pressed;
}

uint8_t InputController::getRawMask() const noexcept {
    return readButtonsMask();
}

bool InputController::prepareForSleep() const noexcept {
    if (s_sleepMutex == nullptr) return false;
    if (xSemaphoreTake(s_sleepMutex, pdMS_TO_TICKS(50)) != pdTRUE) {
        return false;
    }

    if ((readButtonsMask() & (kMaskIgnition | kMaskHazard)) != 0) {
        xSemaphoreGive(s_sleepMutex);
        return false;
    }

    s_inLightSleep = true;
    setInterruptsEnabled(false);
    xSemaphoreGive(s_sleepMutex);
    return true;
}

void InputController::resumeFromSleep() const noexcept {
    if (s_sleepMutex != nullptr && xSemaphoreTake(s_sleepMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        s_inLightSleep = false;
        setInterruptsEnabled(true);
        if (readButtonsMask() != 0 && s_taskHandle != nullptr) {
            xTaskNotifyGive(s_taskHandle);
        }
        xSemaphoreGive(s_sleepMutex);
    }
}

UBaseType_t InputController::stackWordsRemaining() const noexcept {
    return (s_taskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_taskHandle) : 0;
}