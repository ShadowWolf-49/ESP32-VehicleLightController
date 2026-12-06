# ESP32 Multi-Core Vehicle Light Controller

A deterministic, real-time automotive lighting controller built using the **Arduino IDE** for the **Aceirmc ESP32-WROOM-32E 8-Channel Relay Development Board** paired with an optional **KEAcvise GY-521 (MPU6050) 6-Axis IMU Module** and an optional **External ESP32 UART2 Bridge**. Designed to separate high-speed lighting actuation and network services from real-time input scanning, motion telemetry, and power supervision across the ESP32's dual cores.

## Overview

Modern vehicle lighting requires immediate, deterministic response for safety-critical signals (braking, deceleration, turn indicators, and hazards) alongside customizable lighting timings. By pinning input scanning, MPU6050 sensor fusion, event routing, and power/light-sleep supervision to **Core 1** while running dedicated output tasks, external UART2 communication, asynchronous ring-buffer logging, and the captive Wi-Fi web portal on **Core 0**, this firmware ensures network traffic and serial logging never delay critical vehicle light responses.

## Key Features

* **Dual-Core FreeRTOS Task Separation:**
  * **Core 1 (`APP_CPU` — Real-Time Inputs, Telemetry & Supervision):** Dedicated to IRAM-safe button interrupts & combo state machines (`input_poll_task`), MPU6050 I2C sensor fusion (`mpu_telem_task`), central event routing (`event_ctrl_task`), and 3-profile power/light-sleep management (`supervisor_task`).
  * **Core 0 (`PRO_CPU` — Dedicated Output Subsystems, UART2, Logger & Wi-Fi Portal):** Runs independent output tasks (`blinker_task`, `hazard_task`, `brake_task`, `horn_task`, `running_task`) with a mutex-protected corner arbitrator, external ESP32-to-ESP32 `Serial2` communication (`uart2_task`), asynchronous Serial/RAM ring-buffer logging (`log_worker_task`), and the captive Wi-Fi configuration/diagnostics/OTA server (`web_portal_task`), plus a Core 0 hardware watchdog heartbeat (`core0_wdt_task`).
* **Smart Priority Masking & Phase-Locked Brake/Hazard Blending:**
  * **Corner Priority Arbitrator:** Enforces deterministic output priority across all 4 corner lights: `Calibration 3x Flash > UART2 All-Lamps Override > Hazards > Turn Signals > Brake Lights`.
  * **Turn + Brake Priority:** When braking while a turn signal is active, the turning side flashes cleanly (both ON and OFF phases) while the opposite rear light maintains brake illumination.
  * **Phase-Locked Hazard + Brake Duty-Cycle Blending:** When braking with Hazards active, rear lights modulate continuously at a configurable duty cycle (`15%–85%`, `85%` ON / `15%` OFF by default) locked directly to `hazard_task`'s live ON/OFF phase across the full hazard cycle—eliminating phase drift and mechanical relay chatter while front lights flash symmetrically at `hazardRateMs`.
  * **Configurable Hazard Override Style (`hazardOffStyle`):** Choose whether pressing Left or Right during active Hazards ignores the turn input (`1`), switches directly to the turn signal (`2`), or cancels all signals off (`3`).
* **IMU-Assisted Motion & Braking Detection (Optional):**
  * **Auto-Brake & Emergency Strobe:** Uses gravity-compensated forward deceleration to trigger standard brake lights (`-2.5 m/s²` default) or rapid emergency brake strobing (`-6.5 m/s²` default)—even during engine braking or downshifting without touching the pedal.
  * **Auto-Turn Signal Cancel:** Integrates Z-axis gyroscope yaw rate to automatically cancel turn signals after completing a corner (`65°` threshold default), with automatic yaw reset (`3s` default) if steering straightens out before completing a turn.
* **3-Tier Turn Signal Press Durations & Modifier Combos:**
  * Supports short micro-taps (`<= 0.5s` press runs for `3.2s`), medium presses (`> 0.5s and <= 3.0s` press runs for `16s`), and long holds (`> 3.0s` latches ON indefinitely until canceled manually or by MPU yaw completion).
  * Hazards trigger cleanly upon button release; holding **Hazard** acts as a modifier key so **Hazard + Horn** launches the Web Portal even when Ignition is OFF, and **Hazard + Left + Right** triggers MPU6050 calibration.
* **External ESP32-to-ESP32 UART2 Bridge (`Serial2` — Optional):**
  * Bidirectional `115200` baud ASCII link on **GPIO 15 (RX, internal pull-up)** and **GPIO 23 (TX)** using XOR-checksummed frames (`$<CMD_ID>,<DURATION_MS>*<HEX>\n`), complete with Light-Sleep `LOW`-level RX wakeup.
  * Supports incoming companion commands for **Horn (`CMD_HORN_ON/OFF`)**, **All-Corner Lamps (`CMD_ALL_LAMPS_ON/OFF`)**, **Hazards (`CMD_HAZARD_ON/OFF`)**, **Signal Cancel (`CMD_OFF`)**, and **Auxiliary Relays 7 & 8 (`CMD_RELAY7_ON/OFF`, `CMD_RELAY8_ON/OFF`)**.
* **8 Onboard Relay Circuits:** Drives Front Left, Front Right, Rear Left/Brake, Rear Right/Brake, Running Lights (DRLs tied to Ignition ON), Horn, plus 2 auxiliary relays (`GPIO 12`, `GPIO 13`) controllable via UART2 commands (`CMD_RELAY7_ON/OFF`, `CMD_RELAY8_ON/OFF`).
* **3-Profile Power & ESP32 Light-Sleep Supervisor:**
  * **Profile 1 (Active):** Full system active with MPU6050 telemetry running (stays permanently active when `useIgnition = false` and `useLightSleep = false`).
  * **Profile 2 (Stationary — Ignition OFF, Hazards, Aux Relays 7/8, or Timed Web Portal Active):** Places MPU6050 into low-power hardware sleep while keeping Hazards, Auxiliary Relays 7/8, and/or the Wi-Fi configuration portal running.
  * **Profile 3 (Deep Standby — ESP32 Light Sleep):** When `useLightSleep` is enabled and Ignition, Hazards, Aux Relays 7/8, and timed Web Portal have been inactive for `sleepDelayMs` (`3s` default), grounds all outputs, sleeps the MPU6050, and enters ESP32 Light Sleep—waking immediately on `Ignition` (`GPIO 4`), `Hazard` (`GPIO 5`), standalone switches (`!useIgnition`), or incoming `UART2 RX` (`GPIO 15`, when `useExtUart` is enabled).
* **Dual-Core Hardware Task Watchdog (`esp_task_wdt`):** Monitors both Core 0 (`core0_wdt_task`) and Core 1 (`supervisor_task`) with a `3s` panic timeout and cleanly unsubscribes/re-subscribes across Light Sleep transitions.
* **Captive Wi-Fi Configuration, Live Diagnostics, Live Logs & Safe OTA Portal:**
  * Launches a Wi-Fi Access Point (`Vehicle_Light_Config`) with wildcard DNS captive portal redirection (`http://192.168.4.1`) automatically on Ignition ON / standalone boot (when `autoLaunchWebOnIgn` is enabled) or manually via **Hazard + Horn**.
  * Displays all timing settings in **seconds (`sec`)** (supporting decimals like `0.4` or `.4`) and flash rates as **full periods**, includes inline **Revert to Default (`↺`)** buttons next to any modified setting, live 1-second session countdown across all pages (with `0 = Never (Always On)` support), live RAM updates, persistent NVS flash saves (`"VLC_Cfg"` namespace), factory reset, remote reboot, background MPU6050 calibration, `0.1s` live hardware I/O & 13-task stack headroom diagnostics, a live 30-line RAM ring-buffer log viewer, and validated OTA (`.bin`) firmware updates with automatic output shutdown.
## Architecture

| Core | Assigned FreeRTOS Tasks | Priority | Role |
| :--- | :--- | :--- | :--- |
| **Core 1 (`APP_CPU`)** | `input_poll_task` (`inputs.cpp`) | `10` (High) | IRAM ISR wakeup, debounce, combo detection, and 3-tier hold timing |
| **Core 1 (`APP_CPU`)** | `mpu_telem_task` (`mpu_sensor.cpp`) | `8` (Med-High) | MPU6050 I2C complementary pitch filter, auto-brake, and yaw turn-cancel |
| **Core 1 (`APP_CPU`)** | `event_ctrl_task` (`dispatcher.cpp`) | `6` (Medium) | Central command router coordinating inputs, MPU interlocks, outputs, UART2, and portal |
| **Core 1 (`APP_CPU`)** | `supervisor_task` (`supervisor.cpp`) | `4` (Normal) | 3-profile power state machine, Core 1 WDT heartbeat, and Light-Sleep manager |
| **Core 0 (`PRO_CPU`)** | `blinker_task`, `hazard_task`, `brake_task` (`outputs.cpp`) | `9` (High) | Deterministic turn-signal, hazard, brake strobe, and phase-locked hazard duty timing |
| **Core 0 (`PRO_CPU`)** | `horn_task` (`outputs.cpp`) | `7` (Medium) | Dedicated Horn relay controller |
| **Core 0 (`PRO_CPU`)** | `running_task` (`outputs.cpp`) | `5` (Normal) | Dedicated Running Lights (DRL) relay controller |
| **Core 0 (`PRO_CPU`)** | `uart2_task` (`uart.cpp`) | `5` (Normal) | External ESP32-to-ESP32 `Serial2` XOR-checksummed frame TX/RX bridge |
| **Core 0 (`PRO_CPU`)** | `web_portal_task` (`web_portal.cpp`) | `3` (Low) | Captive DNS server, HTTP settings/diagnostics/logs/about pages, and OTA updater |
| **Core 0 (`PRO_CPU`)** | `core0_wdt_task` (`supervisor.cpp`) | `3` (Low) | Lightweight Core 0 FreeRTOS scheduler heartbeat for `esp_task_wdt` |
| **Core 0 (`PRO_CPU`)** | `log_worker_task` (`logging.cpp`) | `2` (Low) | Non-blocking Serial UART output and 30-entry RAM ring-buffer storage |

*Cross-core state sharing uses 1-item FreeRTOS mailboxes (`xQueueOverwrite` / `xQueuePeek`), FreeRTOS FIFO queues, mutexes (`s_gpioMutex`, `s_brakeCmdMutex`, `s_portalMutex`, `s_bufferMutex`, `s_nvsMutex`), and `IRAM_ATTR` GPIO interrupts.*

## Repository Structure

```text
├── VehicleLightController.ino      # Entry point: NVS load, task initialization, and loopTask cleanup
├── config.hpp / config.cpp         # Semantic version, GPIO definitions, task constants, and default settings
├── storage.hpp / storage.cpp       # NVS ("VLC_Cfg") first-boot initialization, save, load, and factory reset
├── inputs.hpp / inputs.cpp         # IRAM button ISR, debounce/combo state machine, and sleep handshake
├── mpu_sensor.hpp / mpu_sensor.cpp # MPU6050 calibration ("IMU_Cal"), complementary filter, auto-brake & yaw cancel
├── outputs.hpp / outputs.cpp       # 5 actuator tasks, corner priority arbitrator, aux relays & diagnostics state
├── dispatcher.hpp / dispatcher.cpp # Core 1 central event router, UART2 dispatch, and task stack registry
├── uart.hpp / uart.cpp             # External ESP32-to-ESP32 Serial2 XOR-checksummed command & telemetry bridge
├── supervisor.hpp / supervisor.cpp # 3-profile power manager, dual-core WDT, and ESP32 Light-Sleep supervisor
├── logging.hpp / logging.cpp       # Asynchronous FreeRTOS queue logger with Serial & 30-line RAM ring buffer
└── web_portal.hpp / web_portal.cpp # Captive DNS + HTTP server, Settings, 0.1s Diagnostics, Live Logs & OTA
```

## Hardware Components

* **Main Controller Board:** Aceirmc ESP32-WROOM-32E 8-Channel 5V Relay Development Board
* **Inertial Sensor Module (Optional):** KEAcvise GY-521 MPU6050 6-Axis Accelerometer & Gyroscope (I2C)
* **Secondary ESP32 Module (Optional):** External ESP32 connected over 3.3V UART2 (`GPIO 15` RX / `GPIO 23` TX)
* **Power Connection:** Direct `7V–30V DC` terminal block wired to fused 12V/24V vehicle power *(do not connect AC mains in a vehicle installation)*
* **Programming Adapter:** USB-to-TTL Serial Adapter (3.3V logic) connected to the board's `TX`, `RX`, `GND`, and `3V3` programming header
## Pinout Configuration

*Note: Verify relay and input GPIO mappings against your specific board silkscreen and `config.hpp`.*

### 1. Onboard 8-Channel Relay Mapping

| Relay Channel | ESP32 GPIO | Assigned Vehicle Circuit | Terminal Contact |
| :--- | :--- | :--- | :--- |
| **Relay 1** | `GPIO 32` | Front Left Light (`OutFrontLeft`) | `COM` / `NO` |
| **Relay 2** | `GPIO 33` | Front Right Light (`OutFrontRight`) | `COM` / `NO` |
| **Relay 3** | `GPIO 25` | Rear Left / Brake Light (`OutRearLeft`) | `COM` / `NO` |
| **Relay 4** | `GPIO 26` | Rear Right / Brake Light (`OutRearRight`) | `COM` / `NO` |
| **Relay 5** | `GPIO 27` | Running Lights / DRL (`OutRunning`) | `COM` / `NO` |
| **Relay 6** | `GPIO 14` | Horn Relay (`OutHorn`) | `COM` / `NO` |
| **Relay 7** | `GPIO 12` | Auxiliary Relay 7 (`OutRelay7`, UART2 controlled) | `COM` / `NO` |
| **Relay 8** | `GPIO 13` | Auxiliary Relay 8 (`OutRelay8`, UART2 controlled) | `COM` / `NO` |

### 2. Switch & Button Input Mapping (Active-LOW with Internal Pull-Ups)

| Input Channel | ESP32 GPIO | Assigned Vehicle Circuit | Switch Type / Notes |
| :--- | :--- | :--- | :--- |
| **Button 1** | `GPIO 18` | Left Turn (`Left`) | Momentary push-button (3-tier tap/hold durations) |
| **Button 2** | `GPIO 19` | Right Turn (`Right`) | Momentary push-button (3-tier tap/hold durations) |
| **Button 3** | `GPIO 5` | Hazard (`Hazard`) | Momentary push-button (works with Ignition OFF & wakes from Light Sleep) |
| **Button 4** | `GPIO 16` | Horn (`Horn`) | Momentary push-button (`Hazard + Horn` launches Web Portal) |
| **Button 5** | `GPIO 17` | Brake Switch (`Brake`) | Maintained brake pedal/lever switch |
| **Button 6** | `GPIO 4` | Ignition (`Ignition`) | Maintained key-on sense (wakes from Light Sleep & locks out non-hazard inputs when OFF) |

### 3. GY-521 MPU6050 IMU Wiring (I2C — Optional)

| GY-521 Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **VCC** | `3V3` | Use 3.3V output from the ESP32 header |
| **GND** | `GND` | Common ground |
| **SDA** | `GPIO 21` | Default ESP32 I2C Data |
| **SCL** | `GPIO 22` | Default ESP32 I2C Clock |
| **AD0** | `GND` | Sets I2C address to `0x68` |

**Sensor Mounting & Calibration:**
* Mount the GY-521 with the **+Y axis** pointing toward the front of the vehicle (or set `vehicleYDirection = -1.0` in the web portal if mounted backward) and the **X axis** across the vehicle side-to-side within `±45°` pitch.
* On first boot with `useMPU = true` (when uncalibrated in NVS namespace `"IMU_Cal"`), the controller automatically runs a static calibration (`200` samples = `2.0 s` default).
* To recalibrate on a level, stationary surface, click **Calibrate MPU6050** in the web portal, hold **Left + Right + Hazard** when turning Ignition ON (`GPIO 4`), or hold **Hazard** and press **Left + Right** when `useIgnition = false`. All 4 corner lights will flash 3 times upon success.

### 4. External ESP32-to-ESP32 UART2 Wiring (`Serial2` — Optional)

| Controller Pin | Connected ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **GPIO 15 (`kExtUartRxPin`)** | `TX` (`3.3V`) | `115200` baud `8N1`; internal pull-up keeps line `HIGH` during Light Sleep |
| **GPIO 23 (`kExtUartTxPin`)** | `RX` (`3.3V`) | `115200` baud `8N1`; clean output with no boot-strapping conflicts |
| **GND** | `GND` | Common ground reference required |

**UART2 Wire Protocol:**
Frames use newline-terminated ASCII with a bitwise XOR checksum over `<CMD_ID>,<DURATION_MS>`:
```text
$<CMD_ID>,<DURATION_MS>*<XOR_HEX>\n
```

#### Supported Incoming Frames (`ESP2 -> Main`)

| Command | Wire Frame (`durationMs = 0`) | Effect on Main Controller |
| :--- | :--- | :--- |
| `CMD_HAZARD_ON` | `$5,0*35\n` | Engages 4-way hazard flashers |
| `CMD_HAZARD_OFF` | `$6,0*36\n` | Disengages 4-way hazard flashers |
| `CMD_OFF` | `$7,0*37\n` | Cancels active turn signals and hazards |
| `CMD_HORN_ON` | `$8,0*38\n` | Energizes Horn Relay (`GPIO 14`) |
| `CMD_HORN_OFF` | `$9,0*39\n` | De-energizes Horn Relay (`GPIO 14`) |
| `CMD_RELAY7_ON` | `$22,0*04\n` | Energizes Auxiliary Relay 7 (`GPIO 12`) |
| `CMD_RELAY7_OFF` | `$23,0*05\n` | De-energizes Auxiliary Relay 7 (`GPIO 12`) |
| `CMD_RELAY8_ON` | `$24,0*02\n` | Energizes Auxiliary Relay 8 (`GPIO 13`) |
| `CMD_RELAY8_OFF` | `$25,0*03\n` | De-energizes Auxiliary Relay 8 (`GPIO 13`) |
| `CMD_ALL_LAMPS_ON` | `$26,0*00\n` | Forces all 4 corner lights (`FL`, `FR`, `RL`, `RR`) solid ON |
| `CMD_ALL_LAMPS_OFF` | `$27,0*01\n` | Clears all-corner lamps override and turns corner lights OFF |

#### Outgoing Status Events (`Main -> ESP2`)
* `CMD_HAZARD_ON` / `CMD_HAZARD_OFF` / `CMD_OFF`
* `CMD_BRAKE_ON` / `CMD_BRAKE_OFF`
* `CMD_IGNITION_ON` / `CMD_IGNITION_OFF`
* `CMD_SLEEP_ENTER` / `CMD_WAKE_UP`

## Getting Started (Arduino IDE)

### 1. Arduino IDE & Board Setup
1. Install the latest Arduino IDE.
2. Open **File > Preferences** and add the Espressif ESP32 board manager URL to *Additional Boards Manager URLs*:
   ```text
   https://github.io
   ```
3. Go to **Tools > Board > Boards Manager**, search for **esp32** by Espressif Systems, and click **Install** (ESP32 Arduino Core 3.x / ESP-IDF 5.x).
4. Select **Tools > Board > ESP32 Arduino > ESP32 Dev Module** and choose a partition scheme with OTA support (such as *Default 4MB with spiffs* or *Minimal SPIFFS*).

### 2. Required Arduino Libraries
Install the following libraries via **Sketch > Include Library > Manage Libraries**:
* **Adafruit MPU6050** (by Adafruit)
* **Adafruit Unified Sensor** (by Adafruit)

*(All other dependencies—`WiFi`, `DNSServer`, `WebServer`, `Update`, `Preferences`, and `Wire`—are built into the ESP32 Arduino core.)*

### 3. Flashing the Firmware
1. Connect your 3.3V USB-to-TTL adapter (`TX` -> `RX`, `RX` -> `TX`, `GND` -> `GND`, `3V3` -> `3V3`).
2. Hold down the onboard **`IO0` (BOOT)** button, press and release **`EN` (RESET)**, then release **`IO0`** to enter bootloader mode.
3. Select the correct COM port under **Tools > Port** and click **Upload** in the Arduino IDE.
4. Press **`EN` (RESET)** once uploading finishes to boot the dual-core firmware.

### 4. Accessing the Captive Wi-Fi Configuration Portal
* **Automatic Launch:** Enabled by default (`autoLaunchWebOnIgn = true`). Launches the Wi-Fi Access Point (`Vehicle_Light_Config`, Password: `12345678`) on Ignition ON (or immediately at boot when `useIgnition = false`) for `portalTimeoutMs` (`300 s` / 5 minutes default; minimum `180 s`, or `0` = never auto-close). Any page navigation, save, or maintenance action resets the inactivity timer.
* **Manual Launch Combo:** Hold **Hazard** (`GPIO 5`) and press **Horn** (`GPIO 16`)—or press both together within `0.08 s`—to start the portal or reset its inactivity timer (works with Ignition ON or OFF).
* Connect to `Vehicle_Light_Config`—your phone or laptop should open the captive portal automatically, or you can browse directly to **`http://192.168.4.1`**.
* *Mobile OTA Tip:* Some phone captive portal popups block `<input type="file">` dialogs. If selecting a `.bin` file does not work inside the popup, open **`http://192.168.4.1`** directly in Safari or Chrome.
## Configuration Parameters Reference

All 41 runtime parameters are stored on first boot and persisted in Non-Volatile Storage (`Preferences` namespace `"VLC_Cfg"`) via `storage.cpp`. On the Web Portal, all timing parameters are entered in **seconds (`sec`)** (supporting decimals like `0.4` or `.4`), flash rates are entered as **full periods**, and any setting changed from its `config.cpp` factory default displays an inline **`↺`** revert button.

### Feature Toggles

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Default | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Use Ignition Lockout** | `useIgnition` | `useIgn` | `bool` | `false` | Blocks non-hazard inputs & combos when Ignition (`GPIO 4`) is OFF. |
| **Use Running Lights** | `useRunningLights` | `useRun` | `bool` | `true` | Energizes `OutRunning` (`GPIO 27`) when `useIgnition` and Ignition are ON. |
| **Use Brake Lights** | `useBrakelights` | `useBrk` | `bool` | `true` | Enables rear brake light outputs from pedal and MPU auto-brake. |
| **Use MPU6050 Telemetry*** | `useMPU` | `useMpu` | `bool` | `false` | Master toggle for MPU6050 I2C initialization & telemetry task *(Save + Reboot to start)*. |
| **Use MPU Auto-Brake** | `useMPUBrake` | `mpuBrk` | `bool` | `true` | Triggers standard & emergency brake lights on forward deceleration. |
| **Use MPU Auto-Turn Cancel** | `useMPUTurnSignal` | `mpuTrn` | `bool` | `true` | Auto-cancels turn signals using Z-axis gyro yaw integration. |
| **Use Automatic Light Sleep** | `useLightSleep` | `useSlp` | `bool` | `false` | Enters ESP32 Light Sleep after `sleepDelayMs` when parked and idle. |
| **Use System Logging*** | `useLogging` | `useLog` | `bool` | `true` | Master toggle for Serial & RAM ring-buffer logging *(Save + Reboot to start)*. |
| **Use External Communication*** | `useExtUart` | `useUart` | `bool` | `true` | Master toggle for external ESP32 UART2 (`Serial2`) bridge *(Save + Reboot to start)*. |

### Input, Hazard & Power Behavior

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Web Default | C++ Default (ms) | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Hazard Override Style** | `hazardOffStyle` | `hazStyle` | `HazardOffStyle` | `1` | `1` | `1` = Ignore Turns, `2` = Switch to Turn, `3` = Cancel All Off. |
| **Button Combo Window (sec)** | `comboWindowMs` | `comboMs` | `uint32_t` | `0.08 s` | `80 ms` | Simultaneous button detection window. |
| **Ignition Calibration Window (sec)** | `calIgnWindowMs` | `calIgnMs` | `uint32_t` | `0.25 s` | `250 ms` | Grace window after Ignition ON for `Left + Right + Hazard` calibration. |
| **Light Sleep Idle Delay (sec)** | `sleepDelayMs` | `slpDlyMs` | `uint32_t` | `3 s` | `3000 ms` | Idle time (min `0.5 s` / `500 ms`) before entering Light Sleep. |

### Logging & Wi-Fi Portal Settings

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Web Default | C++ Default | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Log Severity Level** | `logLevel` | `logLvl` | `LogLevel` | `3` | `3` | `0` = Error, `1` = Warn, `2` = Info, `3` = Debug (All). |
| **Log Output Target** | `logTarget` | `logTgt` | `LogTarget` | `2` | `2` | `0` = Serial Only, `1` = Buffer Only (Live Web), `2` = Serial & Buffer. |
| **Wi-Fi SSID Name** | `AP_SSID` | `apSsid` | `String` | `"Vehicle_Light_Config"` | `"Vehicle_Light_Config"` | Access Point SSID (`1–31` characters). |
| **Wi-Fi Password (8+ chars)** | `AP_PASS` | `apPass` | `String` | `"12345678"` | `"12345678"` | WPA2 Access Point password (`8–63` characters). |
| **Auto-Launch Portal on Ignition ON** | `autoLaunchWebOnIgn` | `webIgn` | `bool` | `true` | `true` | Auto-launches Wi-Fi portal on Ignition ON (or boot if `!useIgnition`). |
| **Portal Timeout (sec; 0 = never, min 180)** | `portalTimeoutMs` | `webTmo` | `uint32_t` | `300 s` | `300000 ms` | Portal auto-shutdown timer (`0` = never close, otherwise min `180 s`). |

### Turn Signal, Hazard & Brake Modulation Timings

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Web Default | C++ Default (ms) | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Blinker Full-Period Rate (sec)** | `blinkerRateMs` | `blkRate` | `uint32_t` | `0.8 s` | `400 ms` (half) | Full ON + OFF cycle (`0.4 s` ON + `0.4 s` OFF). |
| **Hazard Full-Period Rate (sec)** | `hazardRateMs` | `hazRate` | `uint32_t` | `0.8 s` | `400 ms` (half) | Full ON + OFF cycle (`0.4 s` ON + `0.4 s` OFF). |
| **Short Tap Max Press (sec)** | `blinkerShortPressMaxMs` | `blkShPrs` | `uint32_t` | `0.5 s` | `500 ms` | Release `<= 0.5 s` triggers short lane-change duration. |
| **Medium Press Max Hold (sec)** | `blinkerMedPressMaxMs` | `blkMdPrs` | `uint32_t` | `3 s` | `3000 ms` | Release `0.501–3.0 s` triggers medium duration (`> 3.0 s` = indefinite). |
| **Short Tap Run Duration (sec)** | `blinkerShortDurationMs` | `blkShDur` | `uint32_t` | `3.2 s` | `3200 ms` | Auto-cancel runtime for a short tap (4 full blinks @ `0.8 s`). |
| **Medium Press Run Duration (sec)** | `blinkerMedDurationMs` | `blkMdDur` | `uint32_t` | `16 s` | `16000 ms` | Auto-cancel runtime for a medium press (20 full blinks @ `0.8 s`). |
| **Brake Flash Full-Period (sec)** | `brakeFlashRateMs` | `brkFlRt` | `uint32_t` | `0.2 s` | `100 ms` (half) | Initial brake flash full ON + OFF cycle (`0.1 s` ON + `0.1 s` OFF). |
| **Brake Flash Duration (sec)** | `brakeFlashDurationMs` | `brkFlDur` | `uint32_t` | `0.6 s` | `600 ms` | Total initial flash duration before solid ON (`0` = solid immediately). |
| **Emergency Flash Full-Period (sec)** | `emergencyFlashRateMs` | `emgFlRt` | `uint32_t` | `0.12 s` | `60 ms` (half) | Rapid emergency strobe full ON + OFF cycle (`0.06 s` ON + `0.06 s` OFF). |
| **Emergency Flash Duration (sec)** | `emergencyFlashDurationMs` | `emgFlDur` | `uint32_t` | `2 s` | `2000 ms` | Total rapid emergency strobe duration before solid ON. |
| **Hazard Active Brake Duty (%)** | `hazardBrakeDutyPercent` | `hazDuty` | `uint8_t` | `85%` | `85` | Rear lamp duty cycle (`15%–85%`) phase-locked to active Hazards. |

### MPU6050 Calibration & Thresholds

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Web Default | C++ Default | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Vehicle Y Direction (1 / -1)** | `vehicleYDirection` | `vehYDir` | `float` | `1.0` | `1.0` | `1.0` if MPU6050 `+Y` points forward; `-1.0` if mounted backward. |
| **Calibration Samples (200..1000)** | `mpuCalSamples` | `calSamp` | `uint16_t` | `200` | `200` | Static calibration sample count (`@ 10 ms/sample`, clamped `200..1000`). |
| **Brake On Threshold (m/s²)** | `mpuBrakeOnThreshold` | `brkOnTh` | `float` | `-2.5` | `-2.5` | Forward deceleration (`m/s²`) required to engage auto-brake. |
| **Brake Off Threshold (m/s²)** | `mpuBrakeOffThreshold` | `brkOffTh` | `float` | `-1.0` | `-1.0` | Hysteresis recovery threshold (`m/s²`) to release auto-brake. |
| **Emergency Threshold (m/s²)** | `mpuEmergencyThreshold` | `emgTh` | `float` | `-6.5` | `-6.5` | Severe deceleration (`m/s²`) required to trigger emergency brake strobe. |
| **Brake Confirm Time (sec)** | `mpuBrakeConfirmMs` | `brkCnfMs` | `uint32_t` | `0.12 s` | `120 ms` | Sustained deceleration debounce time before auto-brake engages. |
| **Emergency Confirm Time (sec)** | `mpuEmergencyConfirmMs` | `emgCnfMs` | `uint32_t` | `0.08 s` | `80 ms` | Sustained hard deceleration debounce time before emergency strobe. |
| **Brake Release Hold Time (sec)** | `mpuBrakeReleaseMs` | `brkRelMs` | `uint32_t` | `0.25 s` | `250 ms` | Recovery hold delay above `brkOffTh` before auto-brake turns OFF. |
| **Yaw Turn Cancel Angle (deg)** | `mpuYawCancelDeg` | `yawDeg` | `float` | `65.0` | `65.0` | Cumulative yaw rotation (`deg`) required to auto-cancel an active turn signal. |
| **Straight-Line Yaw Reset (sec)** | `mpuTurnResetMs` | `trnRstMs` | `uint32_t` | `3 s` | `3000 ms` | Straight driving duration (`|gyroZ| < 5 deg/s`) that resets accumulated yaw (`0` = off). |

*\*Hardware startup flags (`useMPU`, `useLogging`, `useExtUart`) are evaluated at boot in `setup()`, so enabling them from a disabled boot state requires **Save to Flash** followed by **Reboot Controller**.*
## Roadmap
* ~~Add running lights (DRLs) tied to Ignition ON state~~ *(Completed)*
* ~~Add OTA to web configuration~~ *(Completed)*
* ~~Add live RAM ring-buffer log viewer to web portal~~ *(Completed)*
* ~~Add external ESP32-to-ESP32 UART2 command & telemetry bridge~~ *(Completed)*
* Add remote start & CAN-Bus / LoRa integration via optional companion projects (UART2):
  * **Separate Companion Firmware ([ESP32 CAN-Bus & LoRa Vehicle Gateway](../ESP32-Vehicle-Gateway) & [ESP32 LoRa Remote Key Fob](../ESP32-Remote-Keyfob)):** Optional standalone ESP32 projects that read vehicle CAN-bus telemetry (RPM, gear position, speed, and safety interlocks) and receive long-range LoRa fob commands (press-and-hold to start / press-and-hold to stop), driving **Relay 7 (`GPIO 12`)** and **Relay 8 (`GPIO 13`)** on this controller via `CMD_RELAY7_ON/OFF` and `CMD_RELAY8_ON/OFF` (plus horn and all-lamps finder commands) over the existing UART2 ASCII bridge.
  * **Main Controller Compatibility:** Already supports auxiliary relay actuation (`CMD_RELAY7_ON/OFF`, `CMD_RELAY8_ON/OFF`), horn/all-lamps/hazard triggers, and Light-Sleep wakeups when paired with the companion gateway, while remaining 100% standalone when `useExtUart` is disabled.
* Architecture & modularity refactor (**2-Tier Plugin Bus Architecture — V2.x Branch**):
  * **Tier 0 (`config.hpp` / `config.cpp`):** Centralize shared data structs (`FactoryDefaults`, `OutputDiagState`, `MpuCalibrationData`, `TaskStackInfo`), cross-core NVS mutex (`lockNvs()`/`unlockNvs()`), global `postSystemEvent()` queue helper, and `__attribute__((weak))` subsystem hooks.
  * **Tier 1 (Independent Subsystems):** Decouple `logging`, `storage`, `inputs`, `outputs`, `mpu_sensor`, `uart`, `web_portal`, and `supervisor` so each module includes only `config.hpp` (+ SDK headers) and communicates via events or weak hooks—allowing any optional `.cpp` module to be omitted without build errors.
  * **Tier 2 (`dispatcher.hpp` / `dispatcher.cpp` & `.ino`):** Route all cross-module coordination through `EventDispatcher` and enforce single-header `.cpp` includes (`#include "<module>.hpp"` only) across all files.

## Automotive Safety Disclaimer

> **WARNING:** Modifying vehicle lighting systems is subject to local, state, and federal road safety regulations (such as DOT/SAE or ECE standards). Ensure all custom lighting modes, strobes, and auxiliary light bars comply with local laws before operating on public roads. Always mount the relay board inside a non-conductive, vibration-resistant enclosure, install appropriate inline automotive fuses on all 12V/24V supply lines, and verify fail-safe relay states before driving.

## Contributing

Contributions, bug reports, and feature requests are welcome. All contributions submitted to this repository are governed by the same **AGPL-3.0** license.

1. Fork the repository
2. Create a feature branch (`git checkout -b feature/imu-braking-threshold`)
3. Commit your changes (`git commit -m 'Add configurable G-force braking threshold'`)
4. Push to the branch (`git push origin feature/imu-braking-threshold`)
5. Open a Pull Request

## License & Attribution

**ESP32 Multi-Core Vehicle Light Controller**  
Copyright (C) 2026 Rocky Andersen

This firmware is licensed under the **GNU Affero General Public License v3.0 (AGPL-3.0)**. See the [LICENSE](./LICENSE) file for the full legal text.

### Summary of Terms
* **Keep Source Open:** If you modify this firmware, distribute it on hardware, or connect it to a network/web interface, you must release the complete corresponding source code under the same AGPL-3.0 license.
* **No Hardware Lockdowns:** Commercial hardware running this firmware must allow end-users to flash modified versions of the code.
* **Preserve Credit:** All original copyright notices, author attributions, and license texts must remain intact in any copies or derivative works.

### Commercial Licensing
If you are a business or hardware manufacturer looking to integrate this firmware into a proprietary, closed-source commercial product without AGPL-3.0 obligations, please contact Rocky Andersen (`rlandersen@net-shadow.net`) to inquire about a private commercial license.
