#include "inputs.hpp"
#include "outputs.hpp"
#include "logging.hpp"
#include <cstdio>
#include "freertos/task.h"

namespace {
    constexpr const char* TAG             = "INPUTS";
    constexpr size_t      kEventQueueSize = 16;

    // 1-item FreeRTOS mailboxes for lock-free cross-core state sharing (zero volatile)
    QueueHandle_t s_isrNotifyMailbox    = nullptr; // uint32_t: timestamp of last GPIO edge interrupt
    QueueHandle_t s_signalsOffMailbox   = nullptr; // bool: true when outputs/MPU canceled signals externally
    QueueHandle_t s_sleepControlMailbox = nullptr; // SleepControlState: coordinated Light Sleep handoff
    QueueHandle_t s_eventQueue          = nullptr; // ButtonEvent: outgoing queue to EventDispatcher

    TaskHandle_t  s_taskHandle          = nullptr;

    struct SleepControlState {
        bool    paused     = false;
        bool    hasWakePin = false;
        uint8_t wakeMask   = 0;
    };

    // Debounce & state-machine tracking (owned exclusively by input_poll_task)
    uint8_t       s_lastRawState        = 0;
    uint8_t       s_debouncedState      = 0;
    uint32_t      s_lastDebounceTime    = 0;
    bool          s_initialSyncDone     = false;
    uint32_t      s_ignOnTimestampMs    = 0;
    bool          s_prevIgnActive       = false;

    enum InputState : uint8_t {
        STATE_IDLE = 0,
        STATE_COMBO_WAIT,
        STATE_SINGLE_ACTIVE,
        STATE_COMBO_LOCKED
    };

    // ========================================================================
    // 1. Mailbox Helpers & IRAM Hardware Interrupt Service Routines
    // ========================================================================
    template <typename T>
    T peekMailbox(QueueHandle_t mailbox, T defaultVal) {
        T val = defaultVal;
        if (mailbox != nullptr) {
            xQueuePeek(mailbox, &val, 0);
        }
        return val;
    }

    template <typename T>
    void writeMailbox(QueueHandle_t mailbox, T val) {
        if (mailbox != nullptr) {
            xQueueOverwrite(mailbox, &val);
        }
    }

    void IRAM_ATTR onInputEdgeISR() {
        const uint32_t now = xTaskGetTickCountFromISR() * portTICK_PERIOD_MS;
        BaseType_t woken = pdFALSE;
        if (s_isrNotifyMailbox != nullptr) {
            xQueueOverwriteFromISR(s_isrNotifyMailbox, &now, &woken);
        }
        if (woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }

    uint8_t readPinMask() noexcept {
        uint8_t mask = 0;
        for (size_t i = 0; i < NUM_BUTTONS; ++i) {
            const int state = digitalRead(buttons[i]->value);
            const bool active = kActiveLowButtons ? (state == LOW) : (state == HIGH);
            if (active) {
                mask |= (1 << i);
            }
        }
        return mask;
    }

    void postEvent(EventType type, uint32_t durationMs = 0) {
        if (s_eventQueue == nullptr) return;
        const ButtonEvent evt{type, durationMs};
        if (xQueueSend(s_eventQueue, &evt, 0) != pdTRUE) {
            sysLog.warn(TAG, "Event queue full! Dropped event ID: %u", static_cast<unsigned>(type));
        }
    }
    void handleDirectionalPress(uint8_t dirMask, EventType dirCmd,
                                bool& signalActive, EventType& activeSignalCmd,
                                bool& isQuickTap, InputState& state,
                                uint8_t& trackedMomentary, uint32_t pressStartTime) {
        const OutputDiagState diag = outputs.getDiagState();

        // Sync local signalActive flag if outputs or MPU auto-cancel turned signals off
        if (!diag.frontLeft && !diag.frontRight && !diag.rearLeft && !diag.rearRight && !diag.hazardActive) {
            signalActive    = false;
            activeSignalCmd = CMD_NONE;
        }

        if (signalActive) {
            // Check if Hazard is currently active and user configured a special override behavior
            if (diag.hazardActive) {
                if (hazardOffStyle == HAZARD_IGNORE_TURNS) {
                    sysLog.debug(TAG, "Ignored turn press while Hazard active (Style 1)");
                    state            = STATE_COMBO_LOCKED;
                    trackedMomentary = 0;
                    return;
                }
                if (hazardOffStyle == HAZARD_SWITCH_TO_TURN) {
                    sysLog.info(TAG, "Switched directly from Hazard to %s", (dirCmd == CMD_LEFT) ? "LEFT" : "RIGHT");
                    postEvent(CMD_HAZARD_OFF);
                    postEvent(dirCmd);
                    activeSignalCmd  = dirCmd;
                    isQuickTap       = false;
                    state            = STATE_SINGLE_ACTIVE;
                    trackedMomentary = dirMask;
                    return;
                }
            }

            // Default (or HAZARD_CANCEL_ALL_OFF): cancel active turn signal or hazard
            postEvent(CMD_OFF);
            signalActive     = false;
            activeSignalCmd  = CMD_NONE;
            isQuickTap       = false;
            state            = STATE_COMBO_LOCKED;
            trackedMomentary = 0;
            return;
        }

        // Start new directional turn signal
        postEvent(dirCmd);
        signalActive    = true;
        activeSignalCmd = dirCmd;
        isQuickTap      = false;

        if (comboWindowMs == 0) {
            state            = STATE_SINGLE_ACTIVE;
            trackedMomentary = dirMask;
        } else {
            state            = STATE_COMBO_WAIT;
            trackedMomentary = dirMask;
        }
    }

    // ========================================================================
    // 2. High-Priority Debounce & Combo State Machine Task (Core 1)
    // ========================================================================
    void runInputTask(void* arg) {
        InputState state            = STATE_IDLE;
        uint8_t    trackedMomentary = 0;
        uint32_t   pressStartTime   = 0;

        bool       signalActive     = false;
        EventType  activeSignalCmd  = CMD_NONE;
        bool       isQuickTap       = false;
        bool       hornActive       = false;
        bool       brakeActive      = false;
        bool       ignActive        = false;

        uint32_t   lastSeenIsrMs    = peekMailbox(s_isrNotifyMailbox, 0U);
        bool       wasPaused        = false;

        while (true) {
            const SleepControlState sleepCtrl = peekMailbox(s_sleepControlMailbox, SleepControlState{});
            if (sleepCtrl.paused) {
                wasPaused = true;
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }

            const uint32_t now = millis();

            if (wasPaused) {
                wasPaused = false;
                uint8_t liveMask = readPinMask();
                if (sleepCtrl.hasWakePin) {
                    liveMask |= sleepCtrl.wakeMask;
                }
                s_lastRawState     = liveMask;
                s_debouncedState   = liveMask;
                s_lastDebounceTime = now;
                lastSeenIsrMs      = peekMailbox(s_isrNotifyMailbox, 0U);
            }

            if (peekMailbox(s_signalsOffMailbox, false)) {
                writeMailbox(s_signalsOffMailbox, false);
                signalActive    = false;
                activeSignalCmd = CMD_NONE;
                isQuickTap      = false;
            }

            const uint32_t latestIsrMs = peekMailbox(s_isrNotifyMailbox, 0U);
            if (latestIsrMs != lastSeenIsrMs) {
                lastSeenIsrMs = latestIsrMs;
            }

            const uint8_t currentRaw = readPinMask();
            if (currentRaw != s_lastRawState) {
                s_lastRawState     = currentRaw;
                s_lastDebounceTime = now;
            }

            if (!s_initialSyncDone) {
                s_initialSyncDone = true;
                s_debouncedState  = currentRaw;

                brakeActive = (currentRaw & kMaskBrake) != 0;
                postEvent(brakeActive ? CMD_BRAKE_ON : CMD_BRAKE_OFF);

                ignActive       = (currentRaw & kMaskIgnition) != 0;
                s_prevIgnActive = ignActive;
                if (ignActive) {
                    s_ignOnTimestampMs = now;
                }
                postEvent(ignActive ? CMD_IGNITION_ON : CMD_IGNITION_OFF);
            } else if ((now - s_lastDebounceTime) >= debounceDelayMs) {
                s_debouncedState = currentRaw;
            }

            // 1. Level-Sensitive Brake Switch Edge Detection
            const bool currBrake = (s_debouncedState & kMaskBrake) != 0;
            if (currBrake != brakeActive) {
                brakeActive = currBrake;
                postEvent(brakeActive ? CMD_BRAKE_ON : CMD_BRAKE_OFF);
            }

            // 2. Level-Sensitive Ignition Switch Edge Detection
            const bool currIgn = (s_debouncedState & kMaskIgnition) != 0;
            if (currIgn != ignActive) {
                ignActive = currIgn;
                if (ignActive && !s_prevIgnActive) {
                    s_ignOnTimestampMs = now;
                }
                s_prevIgnActive = ignActive;
                postEvent(ignActive ? CMD_IGNITION_ON : CMD_IGNITION_OFF);
            }

            // 3. Enforce Ignition-OFF Input Lockout when useIgnition == true
            //    Hazard and Horn remain permitted with Ignition OFF;
            //    Left+Right+Hazard is also permitted within calIgnWindowMs of Ignition ON.
            const uint8_t rawMomentary = s_debouncedState & kMomentaryMask;
            uint8_t allowedMask = kMomentaryMask;
            if (useIgnition && !ignActive) {
                allowedMask = kMaskHazard | kMaskHorn;
                if ((rawMomentary == kComboCalibrate) && (now - s_ignOnTimestampMs <= calIgnWindowMs)) {
                    allowedMask = kMomentaryMask;
                }
            }
            const uint8_t currMomentary = rawMomentary & allowedMask;

            // 4. Independent Direct Horn Relay Control
            //    Suppressed during multi-button combos (Hazard+Horn / Left+Right+Hazard)
            const bool suppressHorn = (state == STATE_COMBO_WAIT && currMomentary != kMaskHorn) ||
                                      (state == STATE_COMBO_LOCKED);
            const bool wantHorn     = ((currMomentary & kMaskHorn) != 0) && !suppressHorn;

            if (wantHorn != hornActive) {
                hornActive = wantHorn;
                postEvent(hornActive ? CMD_HORN_ON : CMD_HORN_OFF);
            }
            // 5. Momentary Button & Multi-Button Chord State Machine
            if (state == STATE_IDLE) {
                if (currMomentary != 0) {
                    if (currMomentary == kComboCalibrate || currMomentary == kComboEnableWeb) {
                        postEvent(currMomentary == kComboCalibrate ? CMD_CALIBRATE : CMD_WEB);
                        state            = STATE_COMBO_LOCKED;
                        trackedMomentary = 0;
                    } else if (currMomentary == kMaskLeft || currMomentary == kMaskRight) {
                        pressStartTime = now;
                        const EventType dirCmd = (currMomentary == kMaskLeft) ? CMD_LEFT : CMD_RIGHT;
                        handleDirectionalPress(currMomentary, dirCmd, signalActive, activeSignalCmd,
                                               isQuickTap, state, trackedMomentary, pressStartTime);
                    } else if (currMomentary == kMaskHazard || currMomentary == kMaskHorn) {
                        pressStartTime   = now;
                        trackedMomentary = currMomentary;
                        state            = (comboWindowMs == 0 && currMomentary != kMaskHazard)
                                               ? STATE_SINGLE_ACTIVE
                                               : STATE_COMBO_WAIT;
                    } else {
                        state            = STATE_COMBO_LOCKED;
                        trackedMomentary = 0;
                    }
                }
            } else if (state == STATE_COMBO_WAIT) {
                if (currMomentary == kComboCalibrate || currMomentary == kComboEnableWeb) {
                    postEvent(currMomentary == kComboCalibrate ? CMD_CALIBRATE : CMD_WEB);
                    state            = STATE_COMBO_LOCKED;
                    trackedMomentary = 0;
                } else if (currMomentary == 0) {
                    // Released without triggering a combo
                    if (trackedMomentary == kMaskLeft || trackedMomentary == kMaskRight) {
                        const uint32_t durationMs = now - pressStartTime;
                        const EventType timedCmd = (trackedMomentary == kMaskLeft) ? CMD_LEFT_TIME : CMD_RIGHT_TIME;
                        postEvent(timedCmd, durationMs);
                        isQuickTap = true;
                    } else if (trackedMomentary == kMaskHazard) {
                        const OutputDiagState diag = outputs.getDiagState();
                        if (diag.hazardActive) {
                            postEvent(CMD_OFF);
                            signalActive    = false;
                            activeSignalCmd = CMD_NONE;
                        } else {
                            postEvent(CMD_HAZARD_ON);
                            signalActive    = true;
                            activeSignalCmd = CMD_HAZARD_ON;
                        }
                        isQuickTap = false;
                    }
                    state            = STATE_IDLE;
                    trackedMomentary = 0;
                } else if ((currMomentary & ~trackedMomentary) != 0) {
                    // Another button pressed alongside trackedMomentary:
                    // keep waiting if it's a valid subset of a combo (e.g., Hazard + Left), else lock out
                    const bool validPartialCombo =
                        ((currMomentary & ~kComboCalibrate) == 0) ||
                        ((currMomentary & ~kComboEnableWeb) == 0);
                    if (!validPartialCombo) {
                        state            = STATE_COMBO_LOCKED;
                        trackedMomentary = 0;
                    }
                } else if (trackedMomentary != kMaskHazard && (now - pressStartTime >= comboWindowMs)) {
                    // Non-hazard single button held past comboWindowMs -> promote to single-button hold
                    state = STATE_SINGLE_ACTIVE;
                }
            } else if (state == STATE_SINGLE_ACTIVE) {
                if ((currMomentary & ~trackedMomentary) != 0) {
                    // Another momentary button was pressed mid-hold -> abort single-press release timing
                    state            = STATE_COMBO_LOCKED;
                    trackedMomentary = 0;
                } else if ((currMomentary & trackedMomentary) == 0) {
                    if (trackedMomentary == kMaskLeft || trackedMomentary == kMaskRight) {
                        const uint32_t durationMs = now - pressStartTime;
                        const EventType timedCmd = (trackedMomentary == kMaskLeft) ? CMD_LEFT_TIME : CMD_RIGHT_TIME;
                        postEvent(timedCmd, durationMs);
                    }
                    state            = STATE_IDLE;
                    trackedMomentary = 0;
                }
            } else if (state == STATE_COMBO_LOCKED) {
                if (currMomentary == 0) {
                    state            = STATE_IDLE;
                    trackedMomentary = 0;
                }
            }

            // Adaptive polling: 10 ms while active or debouncing; 25 ms when completely idle
            const bool activeOrDebouncing = (state != STATE_IDLE) || (currentRaw != s_debouncedState) || hornActive;
            vTaskDelay(pdMS_TO_TICKS(activeOrDebouncing ? 10 : 25));
        }
    }

} // namespace
// ============================================================================
// 3. Public InputController Interface (Global Instance)
// ============================================================================
InputController inputs;

esp_err_t InputController::begin(UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    s_isrNotifyMailbox    = xQueueCreate(1, sizeof(uint32_t));
    s_signalsOffMailbox   = xQueueCreate(1, sizeof(bool));
    s_sleepControlMailbox = xQueueCreate(1, sizeof(SleepControlState));
    s_eventQueue          = xQueueCreate(kEventQueueSize, sizeof(ButtonEvent));

    if (!s_isrNotifyMailbox || !s_signalsOffMailbox || !s_sleepControlMailbox || !s_eventQueue) {
        sysLog.error(TAG, "Failed to create input mailboxes or event queue!");
        return ESP_ERR_NO_MEM;
    }

    writeMailbox(s_isrNotifyMailbox, 0U);
    writeMailbox(s_signalsOffMailbox, false);
    writeMailbox(s_sleepControlMailbox, SleepControlState{});

    const uint8_t pinModeType = kEnableInternalPullups ? INPUT_PULLUP : INPUT;
    for (size_t i = 0; i < NUM_BUTTONS; ++i) {
        pinMode(buttons[i]->value, pinModeType);
        attachInterrupt(digitalPinToInterrupt(buttons[i]->value), &onInputEdgeISR, CHANGE);
    }

    const uint8_t initialRaw = readPinMask();
    s_lastRawState     = initialRaw;
    s_debouncedState   = initialRaw;
    s_lastDebounceTime = millis();

    BaseType_t res = xTaskCreatePinnedToCore(
        &runInputTask,
        "input_poll_task",
        stackSize,
        nullptr,
        taskPriority,
        &s_taskHandle,
        coreId
    );
    if (res != pdPASS) {
        sysLog.error(TAG, "Failed to create input polling task!");
        return ESP_ERR_NO_MEM;
    }

    sysLog.info(TAG, "Input scanner & edge interrupts initialized on Core %d", coreId);
    return ESP_OK;
}

QueueHandle_t InputController::queueHandle() const noexcept {
    return s_eventQueue;
}

uint8_t InputController::getRawMask() const noexcept {
    return readPinMask();
}

bool InputController::isBrakePressed() const noexcept {
    return (readPinMask() & kMaskBrake) != 0;
}

void InputController::notifySignalsOff() const noexcept {
    writeMailbox(s_signalsOffMailbox, true);
}

bool InputController::prepareForSleep() const noexcept {
    if (s_sleepControlMailbox == nullptr) return false;
    for (size_t i = 0; i < NUM_BUTTONS; ++i) {
        detachInterrupt(digitalPinToInterrupt(buttons[i]->value));
    }
    writeMailbox(s_sleepControlMailbox, SleepControlState{true, false, 0});
    vTaskDelay(pdMS_TO_TICKS(15));
    return true;
}

void InputController::resumeFromSleep(uint8_t wokenMask) const noexcept {
    for (size_t i = 0; i < NUM_BUTTONS; ++i) {
        attachInterrupt(digitalPinToInterrupt(buttons[i]->value), &onInputEdgeISR, CHANGE);
    }
    writeMailbox(s_sleepControlMailbox, SleepControlState{false, wokenMask != 0, wokenMask});
}

UBaseType_t InputController::stackWordsRemaining() const noexcept {
    return (s_taskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_taskHandle) : 0;
}
