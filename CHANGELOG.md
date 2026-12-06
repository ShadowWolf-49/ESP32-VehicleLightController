# Changelog

All notable changes to the **ESP32 Multi-Core Vehicle Light Controller** are documented in this file.

## - 2026-12-06

*Upgraded from **V1.1.1** to **V1.1.2**.*

### Added
- **UART2 All-Corner Lamps Override (`config.hpp`, `outputs.hpp`, `outputs.cpp`, `dispatcher.cpp`, `uart.cpp`):**
  - Added `CMD_ALL_LAMPS_ON` (`$26,0*00\n`) and `CMD_ALL_LAMPS_OFF` (`$27,0*01\n`) along with `OutputController::allLampsOn()` and `OutputController::allLampsOff()` so a connected 2nd ESP32 over UART2 can force all 4 corner lights (`FL`, `FR`, `RL`, `RR`) ON or OFF without energizing the horn, running lights, or auxiliary relays.
  - Verified and documented incoming `CMD_HORN_ON` (`$8,0*38\n`) and `CMD_HORN_OFF` (`$9,0*39\n`) UART2 commands from the companion ESP32.

### Changed
- **Documentation & Roadmap (`README.md`):**
  - Documented all supported incoming UART2 frames (`CMD_HORN_ON/OFF`, `CMD_ALL_LAMPS_ON/OFF`, `CMD_HAZARD_ON/OFF`, `CMD_OFF`, and `CMD_RELAY7/8_ON/OFF`), updated companion project links (**ESP32 CAN-Bus & LoRa Vehicle Gateway** and **ESP32 LoRa Remote Key Fob**), and updated the Roadmap with the planned **2-Tier Plugin Bus Architecture (V2.x Branch)**.

### Fixed
- **Stuck Brake Light Recovery (`mpu_sensor.cpp`):**
  - Fixed `updateBrakeDetection()` so `s_brakeStateMailbox` always clears and emits `CMD_AUTO_BRAKE_OFF` when deceleration recovers above `mpuBrakeOffThreshold` while the physical brake pedal is still held, preventing brake lights from staying stuck ON after releasing the pedal at a stop.
- **Cross-Core `portalTimeoutMs` Synchronization (`web_portal.hpp`, `web_portal.cpp`, `supervisor.cpp`):**
  - Added thread-safe `WebPortalController::getPortalTimeoutMs()` protected by `s_portalMutex` and refreshed `s_portalStartTimeMs` on `/save` so lowering the timeout mid-session cannot shut down the HTTP server before the response finishes sending.
- **Light-Sleep UART2 Wakeup Stability (`uart.cpp`, `config.hpp`):**
  - Enabled the internal pull-up resistor (`INPUT_PULLUP`) on `GPIO 15` (`kExtUartRxPin`) in `UartController::begin()` to keep the RX line idle-HIGH during Light Sleep when the peer ESP32 is disconnected or asleep, and updated outdated `GPIO 34` comments in `config.hpp`.
- **Turn Signal Queue, Multi-Button Hold Lockout & Hazard Duty Cycle (`inputs.cpp`, `outputs.cpp`, `storage.cpp`):**
  - Upgraded the blinker command buffer to a 4-item FIFO queue (`s_blinkerCmdQueue`), fixed indefinite latching on long holds (`> 3.0 s`), added `inputs.notifySignalsOff()` + `mpuSensor.setActiveTurnSignal(CMD_OFF)` on timed turn-signal auto-cancel, and phase-locked Hazard+Brake modulation to the full hazard cycle to eliminate 50 Hz relay chatter.
  - Transitioned `STATE_SINGLE_ACTIVE` into `STATE_COMBO_LOCKED` if a second momentary button is pressed mid-hold so timed release events (`CMD_LEFT_TIME` / `CMD_RIGHT_TIME`) do not fire on multi-button presses.
  - Reordered `OutputController::allOff()` to overwrite command mailboxes before zeroing output state mailboxes and physical GPIOs, and added a defensive `captureFactoryDefaultsOnce()` call at the top of `ConfigStorage::resetDefaults()`.
- **Pinout Table Formatting (`README.md`):**
  - Fixed the missing column pipe on the **Relay 8** pinout table row.

## - 2026-12-05

*Upgraded from **V1.1.0** to **V1.1.1**.*

### Added
- **Dynamic 1-Line-Per-Task Stack Registry (`dispatcher.hpp`, `dispatcher.cpp`, `web_portal.cpp`, `web_portal.hpp`):**
  - Added `TaskStackInfo` / `TaskStackList` and `events.allStackWordsRemaining()` using a `constexpr` Flash table of stateless stack-reader lambdas across all active FreeRTOS tasks.
  - Added `WebPortalController::stackWordsRemaining()` and updated `/diagnostics` HTML generation, `/diag-data` JSON serialization, and client-side JavaScript to iterate dynamically over the task list.

### Changed
- **Centralized UART2 Event & Sleep Routing (`dispatcher.cpp`, `supervisor.cpp`, `uart.cpp`):**
  - Routed `CMD_SLEEP_ENTER` and `CMD_WAKE_UP` through `EventDispatcher` so all `extUart` control is isolated to `setup()` and `dispatcher.cpp`, removing `uart.hpp` dependencies from `supervisor.cpp` and `web_portal.cpp`.
  - Updated `uart2_task` to block on `ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10))` for zero-latency wakeup when `extUart.resumeFromSleep()` is called.
- **Documentation & Roadmap (`README.md`):**
  - Documented the optional companion **ESP32 CAN-Bus + LoRa Gateway** project (OBD-II/CAN RPM & gear telemetry + long-range LoRa remote start over UART2).
  - Documented the planned 3-tier file decoupling and single-include `.cpp` architecture refactor.

### Fixed
- **Cross-Core NVS Thread Safety (`storage.hpp`, `storage.cpp`, `mpu_sensor.cpp`):**
  - Added a shared FreeRTOS mutex (`storage.lockNvs()` / `storage.unlockNvs()`) serializing `Preferences` NVS flash writes between Core 0 (`web_portal_task`) and Core 1 (`mpu_telem_task` calibration).
- **UART2 Light-Sleep TX Drain (`uart.cpp`):**
  - Updated `UartController::prepareForSleep()` to wait until `s_txQueue` drains completely before calling `Serial2.flush()` prior to entering ESP32 Light Sleep.
- **Ignition-OFF Output & Relay Cleanup (`dispatcher.cpp`, `web_portal.cpp`, `storage.cpp`):**
  - Cleared active auto-brake, emergency strobe, and auxiliary relays (`OutRelay7`, `OutRelay8`) immediately on `CMD_IGNITION_OFF`, settings saves, and factory resets when `useIgnition` is enabled.
- **Web Portal HTML Escaping & JSON Buffer Headroom (`web_portal.cpp`):**
  - Added `escapeHtml()` sanitization when rendering `AP_SSID` and `AP_PASS` text inputs to prevent quotes or angle brackets from breaking form HTML.
  - Increased `/diag-data` static JSON response buffer from `1536` to `2048` bytes.
## - 2026-12-04

*Upgraded from **V1.0.0** to **V1.1.0**.*

### Added
- **External ESP32 UART2 Communication (`uart.hpp`, `uart.cpp`):**
  - Bidirectional `Serial2` link on `GPIO 15` (RX, internal pull-up) and `GPIO 23` (TX) at `115200` baud.
  - Checksum-validated ASCII packet protocol (`$<CMD_ID>,<DURATION_MS>*<XOR_HEX>\n`) feeding directly into `InputController`'s FreeRTOS event queue.
  - Configurable via `useExtUart` (`Use External Communication` toggle in Web Portal & NVS).
  - Light-Sleep LOW-level wakeup support on `GPIO 15` when `useExtUart` is enabled.
- **Web Portal Usability & Diagnostics (`web_portal.cpp`, `storage.hpp`, `storage.cpp`):**
  - Per-setting inline revert-to-default (`↺`) buttons on all 40 configuration options backed by boot-time `FactoryDefaults` snapshots from `config.cpp`.
  - Live 1-second session countdown header across **Settings**, **Diagnostics**, **Live Logs**, and **About & Pinout**.
  - Automatic inactivity timer reset on user navigation, saves, calibrations, and log buffer clears.
  - Support for `portalTimeoutMs = 0` (`Never (Always On)`).
  - Added Core 0 `uart2_task` stack headroom monitoring (`stkUart`) to Live System Diagnostics.

### Changed
- **Human-Readable Web Portal Units (`web_portal.cpp`):**
  - Converted all millisecond timing fields on the Settings page to **seconds** (`sec`) with decimal input support (e.g., `0.4` or `.4`).
  - Converted all flash rate inputs from half-period to **full-period** (ON + OFF cycle in seconds).
  - Updated label `Ignition Config Window` to `Ignition Calibration Window (sec)` and renamed `CMD_CONFIG` / `configIgnWindowMs` to `CMD_CALIBRATE` / `calIgnWindowMs`.
- **Phase-Locked Hazard Brake Duty Cycle (`outputs.cpp`, `config.cpp`, `storage.cpp`):**
  - Synchronized rear brake duty-cycle modulation directly to `runHazardTask`'s live `phaseStartMs` and `flashOn` state to eliminate phase drift and relay chatter.
  - Clamped `hazardBrakeDutyPercent` to `15%–85%` (default `85%`).
- **Button State Machine & Blinker Queue (`inputs.cpp`, `outputs.cpp`, `dispatcher.cpp`):**
  - Hazards now engage upon button release rather than combo-window timeout.
  - Holding **Hazard** acts as a modifier for **Hazard + Horn** (`CMD_WEB`, allowed even with Ignition OFF) and **Hazard + Left + Right** (`CMD_CALIBRATE`).
  - Upgraded `s_blinkerCmdMailbox` from a 1-item overwrite mailbox to a 4-item FIFO queue so quick taps (`<= comboWindowMs`) never lose release duration events.
  - `CMD_LEFT` and `CMD_RIGHT` now explicitly call `outputs.setHazardsOff()` so `HAZARD_SWITCH_TO_TURN` cleanly overrides active Hazards.
  - `CMD_AUTO_BRAKE_OFF` now clears emergency strobe escalation even while the physical brake pedal remains held, allowing emergency braking to re-arm on subsequent panic stops.

### Fixed
- **Light-Sleep & Supervisor Stability (`supervisor.cpp`, `inputs.cpp`):**
  - Ensured `SystemSupervisor` remains in **Profile 1 (Active)** whenever `useIgnition == false` and `useLightSleep == false`.
  - Added `readWokenButtonMask()` so ultra-brief button taps that wake the ESP32 from Light Sleep still execute their intended command.
  - Fixed ESP-IDF 5.x / Arduino Core 3.x boot `task_wdt` warning by calling `esp_task_wdt_reconfigure()` prior to `esp_task_wdt_init()`.
  - Fixed immediate output cutoff (`outputs.allOff()`) before sending the reboot HTTP response.

## - 2026-12-03

### Fixed
* **Standalone Boot Web Portal Launch:** Auto-launched `webPortal.start()` during `setup()` when `autoLaunchWebOnIgn` is enabled and `useIgnition` is `false` (or `Ignition` is already ON at boot).
* **Standalone Power Profile Supervision:** Treated `useIgnition == false` as `ignitionOn = true` inside `supervisor.cpp` so the controller remains in **Profile 1 (Active)** instead of entering Light Sleep when no ignition wire is used.
* **Running Lights Interlock (`OutRunning`):** Gated `outputs.setIgnition(...)` on `useIgnition && ignPinOn` across `setup()`, `dispatcher.cpp`, `web_portal.cpp`, and `storage.cpp` so Running Lights only energize when Ignition Lockout is enabled and physical Ignition (`GPIO 4`) is ON.
## - 2026-12-03

*Upgraded from **V0.8.6** to **V1.0.0**.*

### Architecture & Codebase Refactoring
* **Modular C++ Controller Architecture:** Replaced global variables, raw FreeRTOS handles, and `.h` headers (`relays.h`, `config.h`, `inputs.h`, `mpu_sensor.h`, `storage.h`, `supervisor.h`, `web_portal.h`) from V0.8.6 with encapsulated, `#pragma once` C++ controller interfaces (`config.hpp`, `storage.hpp`, `inputs.hpp`, `mpu_sensor.hpp`, `outputs.hpp`, `dispatcher.hpp`, `supervisor.hpp`, `logging.hpp`, and `web_portal.hpp`).
* **Centralized Event Dispatcher (`dispatcher.hpp/.cpp`):** Introduced a dedicated Core 1 event consumer (`event_ctrl_task`) that routes all button, switch, ignition, calibration, and MPU6050 events through a single FreeRTOS queue (`ButtonEvent`) instead of scattered cross-task queue overwrites.
* **Inverted Dual-Core Task Pinning:**
  * **Core 1 (`APP_CPU`):** Runs high-priority real-time inputs (`btn_ctrl_task`), MPU6050 sensor fusion (`mpu_telem_task`), central event routing (`event_ctrl_task`), and power/Light-Sleep supervision (`supervisor_task`).
  * **Core 0 (`PRO_CPU`):** Runs all 5 dedicated lighting/relay tasks (`blinker_task`, `hazard_task`, `brake_task`, `horn_task`, `ignition_task`), asynchronous logging (`log_worker_task`), the captive Wi-Fi web portal (`web_portal_task`), and the Core 0 Watchdog heartbeat (`core0_wdt_task`).
* **Lock-Free Mailboxes & Mutexes:** Replaced `volatile` globals and `vTaskSuspend()`/`vTaskResume()` task manipulation with 1-item FreeRTOS mailboxes (`xQueueOverwrite` / `xQueuePeek`) and dedicated mutexes (`s_gpioMutex`, `s_brakeCmdMutex`, `s_portalMutex`, `s_sleepMutex`, `s_bufferMutex`).
* **Reclaimed `loopTask` Memory:** Deleted Arduino's default `loop()` task (`vTaskDelete(nullptr)`) after `setup()` completes to reclaim 8 KB of heap RAM.

### Added
* **Dedicated Running Lights (DRL) Subsystem (`OutRunning` on `GPIO 27`):** Added `useRunningLights` toggle and `ignition_task` so running lights energize automatically whenever Ignition is ON.
* **Configurable Hazard Override Behavior (`hazardOffStyle`):** Added 3 selectable modes when pressing Left or Right during active Hazards: `1` (Ignore Turns), `2` (Switch to Turn), or `3` (Cancel All Off).
* **Straight-Line Turn Yaw Reset (`mpuTurnResetMs`):** Added configurable straight-driving timer (`3000 ms` default) that resets accumulated turn yaw if the vehicle straightens out before completing a corner.
* **Asynchronous Logger & 30-Line RAM Ring Buffer (`logging.hpp/.cpp`):** Replaced blocking `Serial.printf` calls with a non-blocking FreeRTOS log queue (`sysLog.error/warn/info/debug`) supporting Serial-only, 30-entry RAM ring buffer, or combined output.
* **Live Ring-Buffer Log Viewer (`/logs`):** Added a conditional **Live Logs** page and `/logs-data` / `/logs-clear` endpoints in the Web Portal when buffer logging is active.
* **Configurable Light Sleep Delay & Auto-Launch Controls:** Added `useLightSleep` (`true` default), `sleepDelayMs` (`3000 ms` default), `useIgnition` (`true` default), and `autoLaunchWebOnIgn` (`true` default) to NVS (`"VLC_Cfg"`) and the Web Portal.
* **Per-Task FreeRTOS Stack Diagnostics:** Replaced periodic 5-second Serial stack dumps (`systemDiagnosticsTask`) with on-demand `stackWordsRemaining()` reporting across all 12 tasks on Core 0 and Core 1 inside `/diagnostics`.
### Changed
* **Hardware Output Pinout Reassignment (`config.cpp`):**
  * Moved **Horn** from `GPIO 27` (`HornRelay`) to `GPIO 14` (`OutHorn`) and assigned `GPIO 27` to **Running Lights** (`OutRunning`).
  * Enabled `GPIO_MODE_INPUT_OUTPUT` on all 6 active output pins so `getDiagState()` reads back live physical pin states accurately.
* **Input Driver Refactor (`inputs.hpp/.cpp`):**
  * Replaced `digitalRead` inside the ISR with an `IRAM_ATTR` edge-triggered interrupt (`onButtonIsr`) that disables bounce interrupts immediately and wakes `btn_ctrl_task` via `vTaskNotifyGiveFromISR`.
  * Added `configIgnWindowMs` (`250 ms` default) grace window at Ignition ON for the `Left + Right + Hazard` calibration combo, and changed the Web Portal combo to `Horn + Hazard` (`kComboEnableWeb`).
* **Lighting & Hazard Modulation Tuning (`config.cpp` & `outputs.cpp`):**
  * Separated `hazardRateMs` (`400 ms`) from `blinkerRateMs` (`400 ms`).
  * Updated 3-tier turn signal defaults: `blinkerShortPressMaxMs` (`500 ms` -> `3200 ms` run), `blinkerMedPressMaxMs` (`5000 ms` -> `16000 ms` run), and `> 5000 ms` for indefinite latch.
  * Updated brake flash defaults (`brakeFlashRateMs = 100 ms`, `brakeFlashDurationMs = 600 ms`, `emergencyFlashRateMs = 60 ms`, `emergencyFlashDurationMs = 2000 ms`) and switched Hazard+Brake blending to `50 Hz` (`20 ms` period) PWM at `hazardBrakeDutyPercent = 35%`.
* **MPU6050 Calibration & Threshold Defaults (`config.cpp` & `mpu_sensor.cpp`):**
  * Changed calibration from blocking the calling task to asynchronous background execution inside `mpu_telem_task` (`mpuSensor.calibrate()`).
  * Updated defaults: `mpuCalSamples = 200` (clamped `200..1000`), `mpuBrakeOnThreshold = -2.5 m/s²`, `mpuBrakeOffThreshold = -1.0 m/s²`, `mpuEmergencyThreshold = -6.5 m/s²`, and `mpuYawCancelDeg = 65.0°`.
* **NVS Storage & Portal Timeout (`storage.cpp` & `web_portal.cpp`):**
  * Renamed NVS configuration namespace from `"SysConfig"` (31 settings) to `"VLC_Cfg"` (39 settings) with factory-default snapshot capture on first boot.
  * Raised minimum portal timeout (`kMinPortalTimeoutMs`) from `60,000 ms` to `180,000 ms` (`180 s`) and protected active OTA uploads (`s_otaInProgress`) from early shutdown on Ignition OFF.
* **Light Sleep & Watchdog Supervisor (`supervisor.hpp/.cpp`):**
  * Replaced task suspension (`vTaskSuspend`) during Light Sleep and OTA with clean `inputs.prepareForSleep()` / `resumeFromSleep()` handshakes and `outputs.allOff()`.
  * Kept the system awake in **Profile 2** while the Web Portal is active (`webPortal.isRunning()`) and added `esp_task_wdt_reconfigure()` compatibility for ESP-IDF 5.x / Arduino Core 3.x.

### Removed
* Removed `systemDiagnosticsTask` periodic Serial printing task (`diagnosticsOn` flag) in favor of on-demand web diagnostics.
* Removed unused `SpareButton1` (`GPIO 2`), `SpareButton2` (`GPIO 15`), `SpareRelay2` (`GPIO 12`), `SpareRelay3` (`GPIO 13`), and onboard `ledPin` (`GPIO 23`) from active GPIO initialization.

## - Baseline Pre-Release
* Initial dual-core implementation (`relays.h`, `config.h`, `inputs.h`, `mpu_sensor.h`, `storage.h`, `supervisor.h`, `web_portal.h`) with Core 0 relay tasks, Core 1 input/MPU/portal tasks, `"SysConfig"` NVS storage, and captive OTA web server.
