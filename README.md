# ESP32 Multi-Core Vehicle Light Controller

A deterministic, real-time automotive lighting controller built using the **Arduino IDE** for the **Aceirmc ESP32-WROOM-32E 8-Channel Relay Development Board** paired with an optional **KEAcvise GY-521 (MPU6050) 6-Axis IMU Module**. Designed to separate high-speed lighting actuation and network services from real-time input scanning, motion telemetry, and power supervision across the ESP32's dual cores.

## Overview

Modern vehicle lighting requires immediate, deterministic response for safety-critical signals (braking, deceleration, turn indicators, and hazards) alongside customizable lighting timings. By pinning input scanning, MPU6050 sensor fusion, event routing, and power/light-sleep supervision to **Core 1** while running dedicated output tasks, asynchronous ring-buffer logging, and the captive Wi-Fi web portal on **Core 0**, this firmware ensures network traffic and serial logging never delay critical vehicle light responses.

## Key Features

* **Dual-Core FreeRTOS Task Separation:**
  * **Core 1 (`APP_CPU` — Real-Time Inputs, Telemetry & Supervision):** Dedicated to IRAM-safe button interrupts & combo state machines (`btn_ctrl_task`), MPU6050 I2C sensor fusion (`mpu_telem_task`), central event routing (`event_ctrl_task`), and 3-profile power/light-sleep management (`supervisor_task`).
  * **Core 0 (`PRO_CPU` — Dedicated Output Subsystems, Logger & Wi-Fi Portal):** Runs 5 independent output tasks (`blinker_task`, `hazard_task`, `brake_task`, `horn_task`, `ignition_task`) with a mutex-protected corner arbitrator, asynchronous Serial/RAM ring-buffer logging (`log_worker_task`), and the captive Wi-Fi configuration/diagnostics/OTA server (`web_portal_task`), plus a Core 0 hardware watchdog heartbeat (`core0_wdt_task`).
* **Smart Priority Masking & Brake/Hazard Blending:**
  * **Corner Priority Arbitrator:** Enforces deterministic output priority across all 4 corner lights: `Calibration 3x Flash > Hazards > Turn Signals > Brake Lights`.
  * **Turn + Brake Priority:** When braking while a turn signal is active, the turning side flashes cleanly (both ON and OFF phases) while the opposite rear light maintains brake illumination.
  * **Hazard + Brake Duty-Cycle Blending:** When braking with Hazards active, rear lights modulate continuously at a configurable `50 Hz` duty cycle (`35%` ON / `65%` OFF by default) while front lights flash symmetrically at `hazardRateMs`.
  * **Configurable Hazard Override Style (`hazardOffStyle`):** Choose whether pressing Left or Right during active Hazards ignores the turn input (`1`), switches directly to the turn signal (`2`), or cancels all signals off (`3`).
* **IMU-Assisted Motion & Braking Detection (Optional):**
  * **Auto-Brake & Emergency Strobe:** Uses gravity-compensated forward deceleration to trigger standard brake lights (`-2.5 m/s²` default) or rapid emergency brake strobing (`-6.5 m/s²` default)—even during engine braking or downshifting without touching the pedal.
  * **Auto-Turn Signal Cancel:** Integrates Z-axis gyroscope yaw rate to automatically cancel turn signals after completing a corner (`65°` threshold default), with automatic yaw reset (`3000 ms` default) if steering straightens out before completing a turn.
* **3-Tier Turn Signal Press Durations:** Supports short micro-taps (`<= 500 ms` press runs for `3.2 s`), medium presses (`501–5000 ms` press runs for `16.0 s`), and long holds (`> 5000 ms` latches ON indefinitely until canceled manually or by MPU yaw completion).
* **6 Active Output Circuits + 2 Spare Relays:** Drives Front Left, Front Right, Rear Left/Brake, Rear Right/Brake, Running Lights (DRLs tied to Ignition ON), and Horn, leaving 2 onboard relays (`GPIO 12`, `GPIO 13`) spare for future accessories.
* **3-Profile Power & ESP32 Light-Sleep Supervisor:**
  * **Profile 1 (Active — Ignition ON):** Full system active with MPU6050 telemetry running.
  * **Profile 2 (Stationary — Ignition OFF, Hazards or Web Portal Active):** Places MPU6050 into low-power hardware sleep while keeping Hazards and/or the Wi-Fi configuration portal running.
  * **Profile 3 (Deep Standby — ESP32 Light Sleep):** When `useLightSleep` is enabled and Ignition, Hazards, and Web Portal have been inactive for `sleepDelayMs` (`3000 ms` default), grounds all outputs, sleeps the MPU6050, and enters ESP32 Light Sleep—waking immediately on `Ignition` (`GPIO 4`) or `Hazard` (`GPIO 5`).
* **Dual-Core Hardware Task Watchdog (`esp_task_wdt`):** Monitors both Core 0 (`core0_wdt_task`) and Core 1 (`supervisor_task`) with a `3000 ms` panic timeout and cleanly unsubscribes/re-subscribes across Light Sleep transitions.
* **Captive Wi-Fi Configuration, Live Diagnostics, Live Logs & Safe OTA Portal:**
  * Launches a Wi-Fi Access Point (`Vehicle_Light_Config`) with wildcard DNS captive portal redirection (`http://192.168.4.1`) automatically on Ignition ON (when `autoLaunchWebOnIgn` is enabled) or manually via **Horn + Hazard**.
  * Includes live RAM updates, persistent NVS flash saves (`"VLC_Cfg"` namespace), factory reset, remote reboot, background MPU6050 calibration, `100 ms` live hardware I/O & 12-task stack headroom diagnostics, a live 30-line RAM ring-buffer log viewer (active when `logTarget` uses Buffer), and validated OTA (`.bin`) firmware updates with automatic output shutdown.

## Architecture

| Core | Assigned FreeRTOS Tasks | Priority | Role |
| :--- | :--- | :--- | :--- |
| **Core 1 (`APP_CPU`)** | `btn_ctrl_task` (`inputs.cpp`) | `10` (High) | IRAM ISR wakeup, debounce, combo detection, and 3-tier hold timing |
| **Core 1 (`APP_CPU`)** | `mpu_telem_task` (`mpu_sensor.cpp`) | `8` (Med-High) | MPU6050 I2C complementary pitch filter, auto-brake, and yaw turn-cancel |
| **Core 1 (`APP_CPU`)** | `event_ctrl_task` (`dispatcher.cpp`) | `6` (Medium) | Central command router coordinating inputs, MPU interlocks, outputs, and portal |
| **Core 1 (`APP_CPU`)** | `supervisor_task` (`supervisor.cpp`) | `4` (Normal) | 3-profile power state machine, Core 1 WDT heartbeat, and Light-Sleep manager |
| **Core 0 (`PRO_CPU`)** | `blinker_task`, `hazard_task`, `brake_task` (`outputs.cpp`) | `9` (High) | Deterministic turn-signal, hazard, brake strobe, and hazard PWM timing |
| **Core 0 (`PRO_CPU`)** | `horn_task` (`outputs.cpp`) | `7` (Medium) | Dedicated Horn relay controller |
| **Core 0 (`PRO_CPU`)** | `ignition_task` (`outputs.cpp`) | `5` (Normal) | Dedicated Running Lights (DRL) relay controller |
| **Core 0 (`PRO_CPU`)** | `web_portal_task` (`web_portal.cpp`) | `3` (Low) | Captive DNS server, HTTP settings/diagnostics/logs pages, and OTA updater |
| **Core 0 (`PRO_CPU`)** | `log_worker_task` (`logging.cpp`) | `2` (Low) | Non-blocking Serial UART output and 30-entry RAM ring-buffer storage |
| **Core 0 (`PRO_CPU`)** | `core0_wdt_task` (`supervisor.cpp`) | `1` (Lowest) | Lightweight Core 0 FreeRTOS scheduler heartbeat for `esp_task_wdt` |

*Cross-core state sharing uses 1-item FreeRTOS mailboxes (`xQueueOverwrite` / `xQueuePeek`), FreeRTOS queues, mutexes (`s_gpioMutex`, `s_brakeCmdMutex`, `s_portalMutex`, `s_sleepMutex`, `s_bufferMutex`), and `IRAM_ATTR` GPIO interrupts.*

## Repository Structure

```text
├── VehicleLightController.ino      # Entry point: NVS load, task initialization, and loopTask cleanup
├── config.hpp / config.cpp         # GPIO definitions, FreeRTOS task constants, and default runtime settings
├── storage.hpp / storage.cpp       # NVS ("VLC_Cfg") first-boot initialization, save, load, and factory reset
├── inputs.hpp / inputs.cpp         # IRAM button ISR, debounce/combo state machine, and sleep handshake
├── mpu_sensor.hpp / mpu_sensor.cpp # MPU6050 calibration ("IMU_Cal"), complementary filter, auto-brake & yaw cancel
├── outputs.hpp / outputs.cpp       # 5 independent output tasks, corner priority arbitrator, and diagnostics state
├── dispatcher.hpp / dispatcher.cpp # Core 1 central event router for buttons, MPU events, Ignition, and Web Portal
├── supervisor.hpp / supervisor.cpp # 3-profile power manager, dual-core WDT, and ESP32 Light-Sleep supervisor
├── logging.hpp / logging.cpp       # Asynchronous FreeRTOS queue logger with Serial & 30-line RAM ring buffer
└── web_portal.hpp / web_portal.cpp # Captive DNS + HTTP server, Settings, 100ms Diagnostics, Live Logs & OTA
```
## Hardware Components

* **Main Controller Board:** Aceirmc ESP32-WROOM-32E 8-Channel 5V Relay Development Board
* **Inertial Sensor Module (Optional):** KEAcvise GY-521 MPU6050 6-Axis Accelerometer & Gyroscope (I2C)
* **Power Connection:** Direct `7V–30V DC` terminal block wired to fused 12V/24V vehicle power *(do not connect AC mains in a vehicle installation)*
* **Programming Adapter:** USB-to-TTL Serial Adapter (3.3V logic) connected to the board's `TX`, `RX`, `GND`, and `3V3` programming header

## Pinout Configuration

*Note: Verify relay and input GPIO mappings against your specific board silkscreen and `config.cpp`.*

### 1. Onboard 8-Channel Relay Mapping

| Relay Channel | ESP32 GPIO | Assigned Vehicle Circuit | Terminal Contact |
| :--- | :--- | :--- | :--- |
| **Relay 1** | `GPIO 32` | Front Left Light (`OutFrontLeft`) | `COM` / `NO` |
| **Relay 2** | `GPIO 33` | Front Right Light (`OutFrontRight`) | `COM` / `NO` |
| **Relay 3** | `GPIO 25` | Rear Left / Brake Light (`OutRearLeft`) | `COM` / `NO` |
| **Relay 4** | `GPIO 26` | Rear Right / Brake Light (`OutRearRight`) | `COM` / `NO` |
| **Relay 5** | `GPIO 27` | Running Lights / DRL (`OutRunning`) | `COM` / `NO` |
| **Relay 6** | `GPIO 14` | Horn Relay (`OutHorn`) | `COM` / `NO` |
| **Relay 7** | `GPIO 12` | Spare Relay 1 | `COM` / `NO` |
| **Relay 8** | `GPIO 13` | Spare Relay 2 | `COM` / `NO` |

### 2. Switch & Button Input Mapping (Active-LOW with Internal Pull-Ups)

| Input Channel | ESP32 GPIO | Assigned Vehicle Circuit | Switch Type / Notes |
| :--- | :--- | :--- | :--- |
| **Button 1** | `GPIO 18` | Left Turn (`Left`) | Momentary push-button (3-tier tap/hold durations) |
| **Button 2** | `GPIO 19` | Right Turn (`Right`) | Momentary push-button (3-tier tap/hold durations) |
| **Button 3** | `GPIO 5` | Hazard (`Hazard`) | Momentary push-button (works with Ignition OFF & wakes from Light Sleep) |
| **Button 4** | `GPIO 16` | Horn (`Horn`) | Momentary push-button (`Horn + Hazard` launches Web Portal) |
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
* On first boot (when uncalibrated in NVS namespace `"IMU_Cal"`), the controller automatically runs a static calibration (`200` samples = `2.0 s` default).
* To recalibrate on a level, stationary surface, either click **Calibrate MPU6050** in the web portal or hold **Left + Right + Hazard** when turning Ignition ON (`GPIO 4`). All 4 corner lights will flash 3 times upon success.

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
* **Automatic Launch on Ignition ON:** Enabled by default (`autoLaunchWebOnIgn = true`). Turning Ignition ON launches the Wi-Fi Access Point (`Vehicle_Light_Config`, Password: `12345678`) for `portalTimeoutMs` (`300,000 ms` / 5 minutes default; `180,000 ms` minimum). When `useIgnition` is enabled, turning Ignition OFF shuts down the portal automatically (unless an OTA upload is actively in progress).
* **Manual Launch Combo:** Press **Horn + Hazard** (`GPIO 16 + GPIO 5`) together (when Ignition is ON, or anytime if `useIgnition` is disabled) to start the portal or reset its inactivity timer.
* Connect to `Vehicle_Light_Config`—your phone or laptop should open the captive portal automatically, or you can browse directly to **`http://192.168.4.1`**.
* *Mobile OTA Tip:* Some phone captive portal popups block `<input type="file">` dialogs. If selecting a `.bin` file does not work inside the popup, open **`http://192.168.4.1`** directly in Safari or Chrome.
## Configuration Parameters Reference

All 39 runtime parameters are stored on first boot and persisted in Non-Volatile Storage (`Preferences` namespace `"VLC_Cfg"`) via `storage.cpp`.

### Feature Toggles

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Default | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Use Ignition Lockout** | `useIgnition` | `useIgn` | `bool` | `true` | Blocks non-hazard inputs & combos when Ignition (`GPIO 4`) is OFF. |
| **Use Running Lights** | `useRunningLights` | `useRun` | `bool` | `true` | Energizes `OutRunning` (`GPIO 27`) whenever Ignition is ON. |
| **Use Brake Lights** | `useBrakelights` | `useBrk` | `bool` | `true` | Enables rear brake light outputs from pedal and MPU auto-brake. |
| **Use MPU6050 Telemetry*** | `useMPU` | `useMpu` | `bool` | `true` | Master toggle for MPU6050 I2C initialization & telemetry task *(Save + Reboot to start)*. |
| **Use MPU Auto-Brake** | `useMPUBrake` | `mpuBrk` | `bool` | `true` | Triggers standard & emergency brake lights on forward deceleration. |
| **Use MPU Auto-Turn Cancel** | `useMPUTurnSignal` | `mpuTrn` | `bool` | `true` | Auto-cancels turn signals using Z-axis gyro yaw integration. |
| **Use Automatic Light Sleep** | `useLightSleep` | `useSlp` | `bool` | `true` | Enters ESP32 Light Sleep after `sleepDelayMs` when parked and idle. |
| **Use System Logging*** | `useLogging` | `useLog` | `bool` | `true` | Master toggle for Serial & RAM ring-buffer logging *(Save + Reboot to start)*. |

### Input, Hazard & Power Behavior

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Default | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Hazard Override Style** | `hazardOffStyle` | `hazStyle` | `HazardOffStyle` | `1` | `1` = Ignore Turns, `2` = Switch to Turn, `3` = Cancel All Off. |
| **Button Combo Window (ms)** | `comboWindowMs` | `comboMs` | `uint32_t` | `80` | Simultaneous button detection window (`ms`). |
| **Ignition Config Window (ms)** | `configIgnWindowMs` | `cfgIgnMs` | `uint32_t` | `250` | Grace window (`ms`) after Ignition ON for `Left + Right + Hazard` calibration. |
| **Light Sleep Idle Delay (ms)** | `sleepDelayMs` | `slpDlyMs` | `uint32_t` | `3000` | Idle time (`ms`, min `500`) after Ignition/Hazards/Portal stop before Light Sleep. |

### Logging & Wi-Fi Portal Settings

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Default | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Log Severity Level** | `logLevel` | `logLvl` | `LogLevel` | `3` | `0` = Error, `1` = Warn, `2` = Info, `3` = Debug (All). |
| **Log Output Target** | `logTarget` | `logTgt` | `LogTarget` | `0` | `0` = Serial Only, `1` = Buffer Only (Live Web), `2` = Serial & Buffer. |
| **Wi-Fi SSID Name** | `AP_SSID` | `apSsid` | `String` | `"Vehicle_Light_Config"` | Access Point SSID (`1–31` characters). |
| **Wi-Fi Password (8+ chars)** | `AP_PASS` | `apPass` | `String` | `"12345678"` | WPA2 Access Point password (`8–63` characters). |
| **Auto-Launch Portal on Ignition ON** | `autoLaunchWebOnIgn` | `webIgn` | `bool` | `true` | Automatically launches the Wi-Fi portal when Ignition turns ON. |
| **Portal Timeout (ms)** | `portalTimeoutMs` | `webTmo` | `uint32_t` | `300000` | Portal auto-shutdown timer (`ms`; minimum `180000` ms / 180 s). |

### Turn Signal, Hazard & Brake Modulation Timings

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Default | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Blinker Half-Period Rate (ms)** | `blinkerRateMs` | `blkRate` | `uint32_t` | `400` | ON/OFF flash half-period (`ms`) for Left/Right turn signals. |
| **Hazard Half-Period Rate (ms)** | `hazardRateMs` | `hazRate` | `uint32_t` | `400` | ON/OFF flash half-period (`ms`) for Hazard lights. |
| **Short Tap Max Press (ms)** | `blinkerShortPressMaxMs` | `blkShPrs` | `uint32_t` | `500` | Release `<= 500 ms` triggers short lane-change duration. |
| **Medium Press Max Hold (ms)** | `blinkerMedPressMaxMs` | `blkMdPrs` | `uint32_t` | `5000` | Release `501–5000 ms` triggers medium duration (`> 5000 ms` = indefinite). |
| **Short Tap Run Duration (ms)** | `blinkerShortDurationMs` | `blkShDur` | `uint32_t` | `3200` | Auto-cancel runtime (`ms`) for a short tap. |
| **Medium Press Run Duration (ms)** | `blinkerMedDurationMs` | `blkMdDur` | `uint32_t` | `16000` | Auto-cancel runtime (`ms`) for a medium press. |
| **Brake Flash Half-Period (ms)** | `brakeFlashRateMs` | `brkFlRt` | `uint32_t` | `100` | Initial brake strobe toggle half-period (`ms`). |
| **Brake Flash Duration (ms)** | `brakeFlashDurationMs` | `brkFlDur` | `uint32_t` | `600` | Total initial strobe duration (`ms`) before solid ON (`0` = solid immediately). |
| **Emergency Flash Half-Period (ms)** | `emergencyFlashRateMs` | `emgFlRt` | `uint32_t` | `60` | Rapid emergency brake strobe toggle half-period (`ms`). |
| **Emergency Flash Duration (ms)** | `emergencyFlashDurationMs` | `emgFlDur` | `uint32_t` | `2000` | Total rapid emergency strobe duration (`ms`) before solid ON. |
| **Hazard Active Brake Duty (%)** | `hazardBrakeDutyPercent` | `hazDuty` | `uint8_t` | `35` | Rear lamp PWM duty cycle (`0–100%`) when braking during active Hazards. |

### MPU6050 Calibration & Thresholds

| Web Portal Label | C++ Variable (`config.cpp`) | NVS Key (`VLC_Cfg`) | Type | Default | Description & Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Vehicle Y Direction (1 / -1)** | `vehicleYDirection` | `vehYDir` | `float` | `1.0` | `1.0` if MPU6050 `+Y` points forward; `-1.0` if mounted backward. |
| **Calibration Samples (200..1000)** | `mpuCalSamples` | `calSamp` | `uint16_t` | `200` | Static calibration sample count (`@ 10 ms/sample`, clamped `200..1000`). |
| **Brake On Threshold (m/s²)** | `mpuBrakeOnThreshold` | `brkOnTh` | `float` | `-2.5` | Forward deceleration (`m/s²`) required to engage auto-brake. |
| **Brake Off Threshold (m/s²)** | `mpuBrakeOffThreshold` | `brkOffTh` | `float` | `-1.0` | Hysteresis recovery threshold (`m/s²`) to release auto-brake. |
| **Emergency Threshold (m/s²)** | `mpuEmergencyThreshold` | `emgTh` | `float` | `-6.5` | Severe deceleration (`m/s²`) required to trigger emergency brake strobe. |
| **Brake Confirm Time (ms)** | `mpuBrakeConfirmMs` | `brkCnfMs` | `uint32_t` | `120` | Sustained deceleration debounce time (`ms`) before auto-brake engages. |
| **Emergency Confirm Time (ms)** | `mpuEmergencyConfirmMs` | `emgCnfMs` | `uint32_t` | `80` | Sustained hard deceleration debounce time (`ms`) before emergency strobe. |
| **Brake Release Hold Time (ms)** | `mpuBrakeReleaseMs` | `brkRelMs` | `uint32_t` | `250` | Recovery hold delay (`ms`) above `brkOffTh` before auto-brake turns OFF. |
| **Yaw Turn Cancel Angle (deg)** | `mpuYawCancelDeg` | `yawDeg` | `float` | `65.0` | Cumulative yaw rotation (`deg`) required to auto-cancel an active turn signal. |
| **Straight-Line Yaw Reset (ms)** | `mpuTurnResetMs` | `trnRstMs` | `uint32_t` | `3000` | Straight driving duration (`|gyroZ| < 5 deg/s`) that resets accumulated yaw (`0` = off). |

*\*Hardware startup flags (`useMPU`, `useLogging`) are evaluated at boot in `setup()`, so enabling them from a disabled boot state requires **Save to Flash** followed by **Reboot Controller**.*

## Roadmap
* ~~Add running lights (DRLs) tied to Ignition ON state~~ *(Completed)*
* ~~Add OTA to web configuration~~ *(Completed)*
* ~~Add live RAM ring-buffer log viewer to web portal~~ *(Completed)*
* Add remote start integration:
  * Tachometer / RPM pulse input to verify engine running state
  * Secondary ESP32 wireless remote fob (press-and-hold to start / press-and-hold to stop)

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
