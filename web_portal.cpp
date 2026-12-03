#include "web_portal.hpp"
#include "storage.hpp"
#include "logging.hpp"
#include "inputs.hpp"
#include "outputs.hpp"
#include "mpu_sensor.hpp"
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Update.h>
#include <cstdarg>
#include <cstdio>
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG                 = "PORTAL";
    constexpr byte        DNS_PORT            = 53;
    constexpr uint32_t    kMinPortalTimeoutMs = 180000; // 180 seconds minimum

    WebServer         s_server(80);
    DNSServer         s_dnsServer;
    SemaphoreHandle_t s_portalMutex       = nullptr;
    TaskHandle_t      s_portalTaskHandle  = nullptr;
    bool              s_stopRequested     = false;
    bool              s_otaInProgress     = false;
    uint32_t          s_portalStartTimeMs = 0;

    uint32_t getRemainingSeconds() {
        uint32_t startMs = 0;
        if (s_portalMutex != nullptr && xSemaphoreTake(s_portalMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            startMs = s_portalStartTimeMs;
            xSemaphoreGive(s_portalMutex);
        }
        const uint32_t elapsed = millis() - startMs;
        return (elapsed < portalTimeoutMs) ? (portalTimeoutMs - elapsed) / 1000 : 0;
    }

    void setPortalOtaState(bool inProgress, bool refreshTimer = true) {
        if (s_portalMutex != nullptr && xSemaphoreTake(s_portalMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            s_otaInProgress = inProgress;
            if (refreshTimer) {
                s_portalStartTimeMs = millis();
            }
            xSemaphoreGive(s_portalMutex);
        }
    }

    bool isBufferLoggingActive() {
        return useLogging && (logTarget == LOG_TO_BUFFER || logTarget == LOG_TO_BOTH);
    }

    String formatRemainingTime() {
        const uint32_t remSec = getRemainingSeconds();
        return String(remSec / 60) + "m " + String(remSec % 60) + "s";
    }

    String buildNavBar(const char* activePage) {
        String nav = "<div class='nav'>";
        nav += "<a href='/' class='btn" + String(strcmp(activePage, "cfg") == 0 ? " btn-active" : "") + "'>Settings</a>";
        nav += "<a href='/diagnostics' class='btn" + String(strcmp(activePage, "diag") == 0 ? " btn-active" : "") + "'>Diagnostics</a>";
        if (isBufferLoggingActive()) {
            nav += "<a href='/logs' class='btn" + String(strcmp(activePage, "logs") == 0 ? " btn-active" : "") + "'>Live Logs</a>";
        }
        nav += "<a href='/about' class='btn" + String(strcmp(activePage, "about") == 0 ? " btn-active" : "") + "'>About &amp; Pinout</a>";
        nav += "</div>";
        return nav;
    }
    String buildDiagnosticsHTML() {
        String html;
        html.reserve(6800);
        html += F("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                  "<title>Live System Diagnostics</title><style>"
                  "body{font-family:Arial,sans-serif;background:#121212;color:#eee;margin:0;padding:15px;}"
                  "h2{color:#4db8ff;margin-bottom:5px;}h3{color:#ffcc00;border-bottom:1px solid #333;padding-bottom:4px;margin-top:20px;}"
                  ".timer{color:#aaa;font-size:0.9em;margin-bottom:12px;}"
                  ".nav{display:flex;flex-wrap:wrap;gap:8px;margin-bottom:15px;align-items:center;}"
                  ".btn{padding:8px 14px;background:#37474f;color:#fff;text-decoration:none;border:none;border-radius:5px;font-weight:bold;font-size:0.9em;cursor:pointer;}"
                  ".btn-active{background:#0288d1;}.btn-pause{background:#ef6c00;}"
                  ".card{background:#1e1e1e;padding:10px;border-radius:5px;margin-bottom:10px;}"
                  ".row{display:flex;justify-content:space-between;padding:5px 0;border-bottom:1px solid #2a2a2a;font-size:0.92em;}"
                  ".row:last-child{border-bottom:none;}.val{font-family:monospace;color:#81c784;font-weight:bold;}"
                  ".warn{color:#ff5252;}"
                  ".grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px;}"
                  ".lamp{padding:10px;border-radius:5px;text-align:center;font-weight:bold;font-size:0.88em;background:#262626;color:#777;border:1px solid #333;transition:0.05s;}"
                  ".lamp-amber{background:#ffb300;color:#000;border-color:#ffe082;box-shadow:0 0 10px #ffb300;}"
                  ".lamp-red{background:#e53935;color:#fff;border-color:#ff8a80;box-shadow:0 0 10px #e53935;}"
                  ".lamp-blue{background:#039be5;color:#fff;border-color:#81d4fa;box-shadow:0 0 10px #039be5;}"
                  ".lamp-green{background:#2e7d32;color:#fff;border-color:#81c784;box-shadow:0 0 10px #2e7d32;}"
                  "</style></head><body>");

        html += F("<h2>Live System Diagnostics</h2>"
                  "<div class='timer'>Portal closes in: <b id='remTime'>--</b> | Uptime: <b id='uptime'>--</b></div>");
        html += buildNavBar("diag");
        html += F("<div style='margin-bottom:12px;'><button id='toggleBtn' class='btn btn-pause' onclick='toggleLive()'>Pause Live</button></div>");

        html += F("<h3>Live Output Channels</h3><div class='card'>"
                  "<div class='grid'>"
                  "<div id='oFL' class='lamp'>FRONT LEFT: OFF</div>"
                  "<div id='oFR' class='lamp'>FRONT RIGHT: OFF</div>"
                  "<div id='oRL' class='lamp'>REAR LEFT: OFF</div>"
                  "<div id='oRR' class='lamp'>REAR RIGHT: OFF</div>"
                  "</div>"
                  "<div class='grid' style='margin-bottom:0;'>"
                  "<div id='oRun' class='lamp'>RUNNING LIGHTS: OFF</div>"
                  "<div id='oHorn' class='lamp'>HORN RELAY: OFF</div>"
                  "</div></div>");

        html += F("<h3>Live Hardware Inputs</h3><div class='card'>"
                  "<div class='grid' style='grid-template-columns:1fr 1fr 1fr;'>"
                  "<div id='bLeft' class='lamp'>LEFT</div>"
                  "<div id='bRight' class='lamp'>RIGHT</div>"
                  "<div id='bHaz' class='lamp'>HAZARD</div>"
                  "<div id='bHorn' class='lamp'>HORN</div>"
                  "<div id='bBrake' class='lamp'>BRAKE</div>"
                  "<div id='bIgn' class='lamp'>IGNITION</div>"
                  "</div></div>");

        auto addRow = [&](const char* label, const char* id) {
            html += "<div class='row'><span>" + String(label) + "</span><span class='val' id='" + String(id) + "'>Loading...</span></div>";
        };

        html += F("<h3>System Memory &amp; FreeRTOS Stack Headroom</h3><div class='card'>");
        addRow("Free Heap Memory", "heap");
        addRow("Core 1: Inputs Task Stack", "stkInput");
        addRow("Core 1: MPU6050 Telemetry Stack", "stkMpu");
        addRow("Core 1: Event Dispatcher Stack", "stkEvent");
        addRow("Core 1: Power Supervisor Stack", "stkSuper");
        addRow("Core 0: Blinkers Task Stack", "stkBlink");
        addRow("Core 0: Hazards Task Stack", "stkHaz");
        addRow("Core 0: Brakes Task Stack", "stkBrake");
        addRow("Core 0: Horn Relay Task Stack", "stkHorn");
        addRow("Core 0: Running Lights Stack", "stkIgn");
        addRow("Core 0: Web Portal Task Stack", "stkPortal");
        addRow("Core 0: Logger Worker Stack", "stkLog");
        addRow("Core 0: Watchdog Heartbeat Stack", "stkWdt0");
        addRow("Brake Output Requested", "brakeReq");
        addRow("Hazard Mode Active", "hazActive");
        addRow("MPU Auto-Brake Engaged", "mpuBrake");
        html += F("</div>");

        html += F("<h3>MPU6050 Sensor &amp; Stored Calibration</h3><div class='card'>");
        addRow("MPU6050 Hardware Status", "mpuOnline");
        addRow("Calibration Status", "mpuCal");
        addRow("Mounted Chassis Pitch", "pitch");
        addRow("Calibrated Gravity Vector", "grav");
        addRow("Accel Bias [X, Y, Z]", "biasA");
        addRow("Gyro Bias [X, Y, Z]", "biasG");
        html += F("</div>");

        html += F("<script>"
                  "let live=true,busy=false;"
                  "function setVal(id,t,w){const e=document.getElementById(id);if(!e)return;e.textContent=t;if(w!==undefined)e.className=w?'val warn':'val';}"
                  "function setStk(id,w){setVal(id,w>0?(w+' words ('+(w*4)+' B)'):'Stopped / Disabled',w>0&&w<150);}"
                  "function setLamp(id,lbl,on,cls){const e=document.getElementById(id);if(!e)return;if(lbl)e.textContent=lbl+(on?': ON':': OFF');e.className=on?('lamp '+cls):'lamp';}"
                  "function toggleLive(){live=!live;const b=document.getElementById('toggleBtn');b.textContent=live?'Pause Live':'Resume Live';b.style.background=live?'#ef6c00':'#2e7d32';}"
                  "async function fetchDiag(){if(!live||busy)return;busy=true;try{"
                  "const r=await fetch('/diag-data');const d=await r.json();"
                  "setLamp('oFL','FRONT LEFT',d.oFL,'lamp-amber');"
                  "setLamp('oFR','FRONT RIGHT',d.oFR,'lamp-amber');"
                  "setLamp('oRL','REAR LEFT',d.oRL,'lamp-red');"
                  "setLamp('oRR','REAR RIGHT',d.oRR,'lamp-red');"
                  "setLamp('oRun','RUNNING LIGHTS',d.oRun,'lamp-blue');"
                  "setLamp('oHorn','HORN RELAY',d.oHorn,'lamp-blue');"
                  "setLamp('bLeft',null,d.bLeft,'lamp-green');"
                  "setLamp('bRight',null,d.bRight,'lamp-green');"
                  "setLamp('bHaz',null,d.bHaz,'lamp-green');"
                  "setLamp('bHorn',null,d.bHorn,'lamp-green');"
                  "setLamp('bBrake',null,d.bBrake,'lamp-green');"
                  "setLamp('bIgn',null,d.bIgn,'lamp-green');"
                  "setVal('remTime',d.remTime);setVal('uptime',d.uptime);"
                  "setVal('heap',d.heap,d.heapWarn);"
                  "setStk('stkInput',d.stkInput);setStk('stkMpu',d.stkMpu);setStk('stkEvent',d.stkEvent);setStk('stkSuper',d.stkSuper);"
                  "setStk('stkBlink',d.stkBlink);setStk('stkHaz',d.stkHaz);setStk('stkBrake',d.stkBrake);setStk('stkHorn',d.stkHorn);"
                  "setStk('stkIgn',d.stkIgn);setStk('stkPortal',d.stkPortal);setStk('stkLog',d.stkLog);setStk('stkWdt0',d.stkWdt0);"
                  "setVal('brakeReq',d.brakeReq);setVal('hazActive',d.hazActive);setVal('mpuBrake',d.mpuBrake);"
                  "setVal('mpuOnline',d.mpuOnline,d.mpuOnlineWarn);setVal('mpuCal',d.mpuCal,!d.mpuCalOk);"
                  "setVal('pitch',d.pitch);setVal('grav',d.grav);setVal('biasA',d.biasA);setVal('biasG',d.biasG);"
                  "}catch(e){}finally{busy=false;}}"
                  "fetchDiag();setInterval(fetchDiag,100);"
                  "</script></body></html>");

        return html;
    }
    String buildLogsHTML() {
        String html;
        html.reserve(4200);
        html += F("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                  "<title>Live System Logs</title><style>"
                  "body{font-family:Arial,sans-serif;background:#121212;color:#eee;margin:0;padding:15px;}"
                  "h2{color:#4db8ff;margin-bottom:5px;}"
                  ".timer{color:#aaa;font-size:0.9em;margin-bottom:12px;}"
                  ".nav{display:flex;flex-wrap:wrap;gap:8px;margin-bottom:15px;align-items:center;}"
                  ".btn{padding:8px 14px;background:#37474f;color:#fff;text-decoration:none;border:none;border-radius:5px;font-weight:bold;font-size:0.9em;cursor:pointer;}"
                  ".btn-active{background:#0288d1;}.btn-pause{background:#ef6c00;}.btn-clear{background:#c62828;}"
                  ".logbox{background:#0d0d0d;border:1px solid #333;border-radius:6px;padding:12px;font-family:monospace;font-size:0.85em;"
                  "line-height:1.45;color:#a5d6a7;min-height:280px;max-height:65vh;overflow-y:auto;white-space:pre-wrap;word-break:break-word;}"
                  "</style></head><body>");

        html += F("<h2>Live Ring-Buffer Logs (Last 30 Events)</h2>"
                  "<div class='timer'>Portal closes in: <b id='remTime'>--</b> | Stored lines: <b id='logCount'>0</b> / 30</div>");
        html += buildNavBar("logs");
        html += F("<div style='display:flex;gap:10px;margin-bottom:12px;'>"
                  "<button id='toggleBtn' class='btn btn-pause' onclick='toggleLive()'>Pause Live</button>"
                  "<button class='btn btn-clear' onclick='clearLogs()'>Clear Buffer</button>"
                  "</div>"
                  "<div id='logBox' class='logbox'>Loading logs...</div>"
                  "<script>"
                  "let live=true,busy=false;"
                  "function toggleLive(){live=!live;const b=document.getElementById('toggleBtn');b.textContent=live?'Pause Live':'Resume Live';b.style.background=live?'#ef6c00':'#2e7d32';}"
                  "async function clearLogs(){await fetch('/logs-clear',{method:'POST'});fetchLogs();}"
                  "async function fetchLogs(){if(!live||busy)return;busy=true;try{"
                  "const r=await fetch('/logs-data');if(!r.ok)return;const d=await r.json();"
                  "document.getElementById('remTime').textContent=d.remTime;"
                  "document.getElementById('logCount').textContent=d.logs.length;"
                  "document.getElementById('logBox').textContent=d.logs.length?d.logs.join('\\n'):'(No log entries stored in buffer)';"
                  "}catch(e){}finally{busy=false;}}"
                  "fetchLogs();setInterval(fetchLogs,500);"
                  "</script></body></html>");
        return html;
    }

    String buildConfigHTML(const String& statusBanner = "") {
        String html;
        html.reserve(11500);
        html += F("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                  "<title>Vehicle Light Controller</title><style>"
                  "body{font-family:Arial,sans-serif;background:#121212;color:#eee;margin:0;padding:15px;}"
                  "h2{color:#4db8ff;margin-bottom:5px;}h3{color:#ffcc00;border-bottom:1px solid #333;padding-bottom:4px;margin-top:20px;}"
                  ".timer{color:#aaa;font-size:0.9em;margin-bottom:12px;}"
                  ".nav{display:flex;flex-wrap:wrap;gap:8px;margin-bottom:15px;align-items:center;}"
                  ".btn{padding:8px 14px;background:#37474f;color:#fff;text-decoration:none;border:none;border-radius:5px;font-weight:bold;font-size:0.9em;cursor:pointer;}"
                  ".btn-active{background:#0288d1;}"
                  ".banner{background:#1b5e20;color:#fff;padding:10px;border-radius:5px;margin-bottom:15px;font-weight:bold;}"
                  ".banner-err{background:#b71c1c;}"
                  ".row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;padding:6px;background:#1e1e1e;border-radius:4px;}"
                  "label{font-size:0.95em;flex:1;padding-right:10px;}"
                  "input[type=number],input[type=text],select{width:155px;padding:6px;background:#2c2c2c;color:#fff;border:1px solid #555;border-radius:4px;font-size:0.95em;}"
                  "input[type=checkbox]{transform:scale(1.4);margin-right:10px;}"
                  ".btns{position:sticky;bottom:0;background:#121212;padding:12px 0;display:flex;gap:10px;border-top:1px solid #333;}"
                  "button{flex:1;padding:12px;font-size:1em;font-weight:bold;border:none;border-radius:5px;cursor:pointer;}"
                  ".btn-ram{background:#0288d1;color:#fff;}.btn-flash{background:#2e7d32;color:#fff;}"
                  "</style></head><body>");

        html += "<h2>ESP32 Vehicle Light Controller</h2>";
        html += "<div class='timer'>Portal auto-closes in: <b>" + formatRemainingTime() + "</b></div>";
        html += buildNavBar("cfg");

        if (statusBanner.length() > 0) {
            const bool isErr = statusBanner.startsWith("ERROR");
            html += "<div class='banner" + String(isErr ? " banner-err" : "") + "'>" + statusBanner + "</div>";
        }

        html += F("<form action='/save' method='POST'>");

        auto addNum = [&](const char* label, const char* name, const String& val, const char* step, const char* minAttr = "") {
            html += "<div class='row'><label>" + String(label) + "</label>"
                    "<input type='number' step='" + String(step) + "' name='" + String(name) + "' value='" + val + "' " + String(minAttr) + " required></div>";
        };

        auto addBool = [&](const char* label, const char* name, bool checked) {
            html += "<div class='row'><label>" + String(label) + "</label>"
                    "<input type='checkbox' name='" + String(name) + "' value='1'" + (checked ? " checked" : "") + "></div>";
        };

        auto addText = [&](const char* label, const char* name, const String& val, int minLen, int maxLen) {
            html += "<div class='row'><label>" + String(label) + "</label>"
                    "<input type='text' name='" + String(name) + "' value='" + val + "' minlength='" + String(minLen) + "' maxlength='" + String(maxLen) + "' required></div>";
        };
        html += F("<h3>Feature Toggles</h3>");
        addBool("Use Ignition Lockout", "useIgn", useIgnition);
        addBool("Use Running Lights", "useRun", useRunningLights);
        addBool("Use Brake Lights", "useBrk", useBrakelights);
        addBool("Use MPU6050 Telemetry*", "useMpu", useMPU);
        addBool("Use MPU Auto-Brake", "useMpuBrk", useMPUBrake);
        addBool("Use MPU Auto-Turn Cancel", "useMpuTurn", useMPUTurnSignal);
        addBool("Use Automatic Light Sleep", "useSlp", useLightSleep);
        addBool("Use System Logging*", "useLog", useLogging);


        html += F("<h3>Input &amp; Hazard Behavior</h3>");
        html += "<div class='row'><label>Hazard Override Style</label><select name='hazStyle'>"
                "<option value='1'" + String(hazardOffStyle == HAZARD_IGNORE_TURNS ? " selected" : "") + ">1 - Ignore Turns</option>"
                "<option value='2'" + String(hazardOffStyle == HAZARD_SWITCH_TO_TURN ? " selected" : "") + ">2 - Switch to Turn</option>"
                "<option value='3'" + String(hazardOffStyle == HAZARD_CANCEL_ALL_OFF ? " selected" : "") + ">3 - Cancel All Off</option>"
                "</select></div>";
        addNum("Button Combo Window (ms)", "comboMs", String(comboWindowMs), "1", "min='10'");
        addNum("Ignition Config Window (ms)", "cfgIgnMs", String(configIgnWindowMs), "1", "min='50'");
        addNum("Light Sleep Idle Delay (ms)", "slpDlyMs", String(sleepDelayMs), "100", "min='500'");


        html += F("<h3>Logging Configuration</h3>");
        html += "<div class='row'><label>Log Severity Level</label><select name='logLvl'>"
                "<option value='0'" + String(logLevel == LOG_LEVEL_ERROR ? " selected" : "") + ">0 - Error Only</option>"
                "<option value='1'" + String(logLevel == LOG_LEVEL_WARN ? " selected" : "") + ">1 - Warn &amp; Error</option>"
                "<option value='2'" + String(logLevel == LOG_LEVEL_INFO ? " selected" : "") + ">2 - Info, Warn &amp; Error</option>"
                "<option value='3'" + String(logLevel == LOG_LEVEL_DEBUG ? " selected" : "") + ">3 - Debug (All)</option>"
                "</select></div>";
        html += "<div class='row'><label>Log Output Target</label><select name='logTgt'>"
                "<option value='0'" + String(logTarget == LOG_TO_SERIAL ? " selected" : "") + ">0 - Serial Only</option>"
                "<option value='1'" + String(logTarget == LOG_TO_BUFFER ? " selected" : "") + ">1 - Buffer Only (Live Web)</option>"
                "<option value='2'" + String(logTarget == LOG_TO_BOTH ? " selected" : "") + ">2 - Serial &amp; Buffer</option>"
                "</select></div>";

        html += F("<h3>Wi-Fi Portal Settings</h3>");
        addText("Wi-Fi SSID Name", "apSsid", AP_SSID, 1, 31);
        addText("Wi-Fi Password (8+ chars)", "apPass", AP_PASS, 8, 63);
        addBool("Auto-Launch Portal on Ignition ON", "webIgn", autoLaunchWebOnIgn);
        addNum("Portal Timeout (ms, min 180000)", "webTmo", String(portalTimeoutMs), "1000", "min='180000'");

        html += F("<h3>Turn Signal &amp; Hazard Timings</h3>");
        addNum("Blinker Half-Period Rate (ms)", "blkRate", String(blinkerRateMs), "1", "min='50'");
        addNum("Hazard Half-Period Rate (ms)", "hazRate", String(hazardRateMs), "1", "min='50'");
        addNum("Short Tap Max Press (ms)", "blkShPrs", String(blinkerShortPressMaxMs), "1", "min='50'");
        addNum("Medium Press Max Hold (ms)", "blkMdPrs", String(blinkerMedPressMaxMs), "1", "min='100'");
        addNum("Short Tap Run Duration (ms)", "blkShDur", String(blinkerShortDurationMs), "1", "min='200'");
        addNum("Medium Press Run Duration (ms)", "blkMdDur", String(blinkerMedDurationMs), "1", "min='200'");

        html += F("<h3>Brake Light &amp; Hazard Modulation</h3>");
        addNum("Brake Flash Half-Period (ms)", "brkFlRt", String(brakeFlashRateMs), "1", "min='0'");
        addNum("Brake Flash Duration (ms)", "brkFlDur", String(brakeFlashDurationMs), "1", "min='0'");
        addNum("Emergency Flash Half-Period (ms)", "emgFlRt", String(emergencyFlashRateMs), "1", "min='0'");
        addNum("Emergency Flash Duration (ms)", "emgFlDur", String(emergencyFlashDurationMs), "1", "min='0'");
        addNum("Hazard Active Brake Duty (%)", "hazDuty", String(hazardBrakeDutyPercent), "1", "min='0' max='100'");

        html += F("<h3>MPU6050 Calibration &amp; Thresholds</h3>");
        addNum("Vehicle Y Direction (1 / -1)", "vehYDir", String(vehicleYDirection, 1), "1");
        addNum("Calibration Samples (200..1000)", "calSamp", String(mpuCalSamples), "1", "min='200' max='1000'");
        addNum("Brake On Threshold (m/s&sup2;)", "brkOnTh", String(mpuBrakeOnThreshold, 2), "0.01");
        addNum("Brake Off Threshold (m/s&sup2;)", "brkOffTh", String(mpuBrakeOffThreshold, 2), "0.01");
        addNum("Emergency Threshold (m/s&sup2;)", "emgTh", String(mpuEmergencyThreshold, 2), "0.01");
        addNum("Brake Confirm Time (ms)", "brkCnfMs", String(mpuBrakeConfirmMs), "1", "min='0'");
        addNum("Emergency Confirm Time (ms)", "emgCnfMs", String(mpuEmergencyConfirmMs), "1", "min='0'");
        addNum("Brake Release Hold Time (ms)", "brkRelMs", String(mpuBrakeReleaseMs), "1", "min='0'");
        addNum("Yaw Turn Cancel Angle (deg)", "yawDeg", String(mpuYawCancelDeg, 1), "0.1", "min='5'");
        addNum("Straight-Line Yaw Reset (ms)", "trnRstMs", String(mpuTurnResetMs), "1", "min='0'");

        html += F("<p style='font-size:0.8em;color:#888;'>*Note: Hardware startup flags (Use MPU6050, Use System Logging) require Save to Flash + Reboot to initialize tasks.</p>"
                  "<div class='btns'>"
                  "<button type='submit' name='action' value='ram' class='btn-ram'>Update RAM Only</button>"
                  "<button type='submit' name='action' value='flash' class='btn-flash'>Save to Flash</button>"
                  "</div></form>"

                  "<h3>Maintenance &amp; Calibration</h3>"
                  "<div style='display:flex;flex-wrap:wrap;gap:10px;margin-bottom:20px;'>"
                  "<form action='/calibrate' method='POST' style='flex:1;min-width:140px;' onsubmit=\"return confirm('Ensure vehicle is parked on level ground and completely stationary. Start MPU6050 calibration?');\">"
                  "<button type='submit' style='width:100%;background:#6a1b9a;color:#fff;'>Calibrate MPU6050</button>"
                  "</form>"
                  "<form action='/reset-defaults' method='POST' style='flex:1;min-width:140px;' onsubmit=\"return confirm('Reset ALL settings back to factory defaults and overwrite Flash?');\">"
                  "<button type='submit' style='width:100%;background:#c62828;color:#fff;'>Reset to Defaults</button>"
                  "</form>"
                  "<form action='/reboot' method='POST' style='flex:1;min-width:140px;' onsubmit=\"return confirm('Reboot the ESP32 controller now? Unsaved RAM changes will be lost.');\">"
                  "<button type='submit' style='width:100%;background:#e65100;color:#fff;'>Reboot Controller</button>"
                  "</form>"
                  "</div>"

                  "<h3>Firmware Update (OTA)</h3>"
                  "<p style='font-size:0.8em;color:#888;margin-top:4px;'>Note: If your phone&apos;s captive Wi-Fi popup blocks file selection, open <b>http://192.168.4.1</b> directly in Safari or Chrome.</p>"
                  "<form id='otaForm' action='/update' method='POST' enctype='multipart/form-data' style='margin-bottom:25px;'>"
                  "<div class='row' style='gap:10px;'>"
                  "<input type='file' id='otaFile' name='firmware' accept='.bin' required style='flex:1;color:#ccc;'>"
                  "<button type='submit' id='otaBtn' style='flex:0 0 auto;padding:10px 16px;background:#00695c;color:#fff;'>Flash .bin</button>"
                  "</div>"
                  "<div id='otaWrap' style='display:none;margin-top:12px;'>"
                  "<div style='width:100%;background:#2a2a2a;border-radius:6px;overflow:hidden;height:22px;border:1px solid #444;'>"
                  "<div id='otaBar' style='width:0%;height:100%;background:#00897b;transition:width 0.15s;text-align:center;line-height:22px;font-size:12px;font-weight:bold;color:#fff;'>0%</div>"
                  "</div>"
                  "<div id='otaStatus' style='margin-top:6px;font-size:13px;color:#aaa;'>Preparing upload...</div>"
                  "</div>"
                  "</form>"

                  "<script>"
                  "document.getElementById('otaForm').addEventListener('submit', function(e) {"
                  "  e.preventDefault();"
                  "  var f = document.getElementById('otaFile').files[0];"
                  "  if (!f) return;"
                  "  var lowName = f.name.toLowerCase();"
                  "  if (lowName.indexOf('bootloader') !== -1 || lowName.indexOf('partitions') !== -1 || lowName.indexOf('boot_app') !== -1) {"
                  "    alert('Invalid file: Do not flash bootloader or partition binaries. Select your compiled application .bin file.');"
                  "    return;"
                  "  }"
                  "  var reader = new FileReader();"
                  "  reader.onload = function(ev) {"
                  "    var h = new Uint8Array(ev.target.result);"
                  "    if (h.length < 1 || h[0] !== 0xE9) {"
                  "      alert('Invalid ESP32 firmware binary (missing 0xE9 magic byte).');"
                  "      return;"
                  "    }"
                  "    if (!confirm('Upload and flash ' + f.name + '? All outputs will turn OFF during update.')) return;"
                  "    var btn = document.getElementById('otaBtn');"
                  "    var wrap = document.getElementById('otaWrap');"
                  "    var bar = document.getElementById('otaBar');"
                  "    var st = document.getElementById('otaStatus');"
                  "    btn.disabled = true;"
                  "    btn.style.opacity = '0.5';"
                  "    wrap.style.display = 'block';"
                  "    bar.style.background = '#00897b';"
                  "    bar.style.width = '0%';"
                  "    bar.textContent = '0%';"
                  "    st.style.color = '#aaa';"
                  "    var fd = new FormData();"
                  "    fd.append('firmware', f);"
                  "    var xhr = new XMLHttpRequest();"
                  "    xhr.open('POST', '/update', true);"
                  "    xhr.upload.onprogress = function(p) {"
                  "      if (p.lengthComputable) {"
                  "        var pct = Math.round((p.loaded / p.total) * 100);"
                  "        bar.style.width = pct + '%';"
                  "        bar.textContent = pct + '%';"
                  "        st.textContent = pct < 100"
                  "          ? 'Uploading firmware (' + Math.round(p.loaded / 1024) + ' KB)...'"
                  "          : 'Verifying & finalizing flash...';"
                  "      }"
                  "    };"
                  "    xhr.onload = function() {"
                  "      if (xhr.status === 200 && xhr.responseText.indexOf('OK') === 0) {"
                  "        bar.style.background = '#2e7d32';"
                  "        bar.style.width = '100%';"
                  "        bar.textContent = '100%';"
                  "        st.style.color = '#81c784';"
                  "        st.textContent = 'Update successful! Rebooting controller, reloading in 6s...';"
                  "        setTimeout(function() { window.location.href = '/'; }, 6000);"
                  "      } else {"
                  "        bar.style.background = '#c62828';"
                  "        bar.style.color = '#ff5252';"
                  "        bar.textContent = 'Failed';"
                  "        st.textContent = 'Update failed: ' + (xhr.responseText || 'Server error');"
                  "        btn.disabled = false;"
                  "        btn.style.opacity = '1';"
                  "      }"
                  "    };"
                  "    xhr.onerror = function() {"
                  "      bar.style.background = '#c62828';"
                  "      bar.style.color = '#ff5252';"
                  "      bar.textContent = 'Error';"
                  "      st.textContent = 'Connection lost during upload.';"
                  "      btn.disabled = false;"
                  "      btn.style.opacity = '1';"
                  "    };"
                  "    xhr.send(fd);"
                  "  };"
                  "  reader.readAsArrayBuffer(f.slice(0, 4));"
                  "});"
                  "</script></body></html>");
        return html;
    }

    String buildAboutHTML() {
        String html;
        html.reserve(4400);
        html += F("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                  "<title>About - Vehicle Light Controller</title><style>"
                  "body{font-family:Arial,sans-serif;background:#121212;color:#eee;margin:0;padding:15px;line-height:1.45;}"
                  "h2{color:#4db8ff;margin-bottom:5px;}h3{color:#ffcc00;border-bottom:1px solid #333;padding-bottom:4px;margin-top:20px;}"
                  ".timer{color:#aaa;font-size:0.9em;margin-bottom:12px;}"
                  ".nav{display:flex;flex-wrap:wrap;gap:8px;margin-bottom:15px;align-items:center;}"
                  ".btn{padding:8px 14px;background:#37474f;color:#fff;text-decoration:none;border-radius:5px;font-weight:bold;font-size:0.9em;}"
                  ".btn-active{background:#0288d1;}"
                  ".card{background:#1e1e1e;padding:12px;border-radius:5px;margin-bottom:12px;font-size:0.93em;}"
                  ".card p{margin:6px 0;}.card b{color:#81d4fa;}"
                  ".row{display:flex;justify-content:space-between;padding:5px 0;border-bottom:1px solid #2a2a2a;font-size:0.9em;}"
                  ".row:last-child{border-bottom:none;}.pin{font-family:monospace;color:#81c784;font-weight:bold;}"
                  "</style></head><body>");

        html += F("<h2>ESP32 Multi-Core Vehicle Light Controller</h2>");
        html += "<div class='timer'>Portal auto-closes in: <b>" + formatRemainingTime() + "</b></div>";
        html += buildNavBar("about");

        html += F("<h3>System Architecture</h3><div class='card'>"
                  "<p><b>Core 1 (Inputs, MPU6050 &amp; Event Dispatcher):</b> Handles IRAM GPIO interrupts, button combo timing, 6-axis IMU sensor fusion, and event routing.</p>"
                  "<p><b>Core 0 (Outputs, Logger &amp; Wi-Fi Portal):</b> Runs deterministic FreeRTOS tasks for Blinkers, Hazards, Brakes, Horn, Running Lights, asynchronous Serial/Buffer logging, and this Wi-Fi portal.</p>"
                  "<p><b>Storage Layer:</b> Uses <code>Preferences.h</code> (NVS) to save MPU6050 calibration offsets and runtime settings across power cycles.</p>"
                  "</div>");

        html += F("<h3>Hardware GPIO Pinout</h3><div class='card'>"
                  "<div class='row'><span>Left / Right Turn Inputs</span><span class='pin'>GPIO 18 / GPIO 19</span></div>"
                  "<div class='row'><span>Hazard / Horn Inputs</span><span class='pin'>GPIO 5 / GPIO 16</span></div>"
                  "<div class='row'><span>Brake Switch / Ignition Inputs</span><span class='pin'>GPIO 17 / GPIO 4</span></div>"
                  "<div class='row'><span>Front Left / Right Outputs</span><span class='pin'>GPIO 32 / GPIO 33</span></div>"
                  "<div class='row'><span>Rear Left / Right Outputs</span><span class='pin'>GPIO 25 / GPIO 26</span></div>"
                  "<div class='row'><span>Running Lights / Horn Relay</span><span class='pin'>GPIO 27 / GPIO 14</span></div>"
                  "<div class='row'><span>MPU6050 I2C (SDA / SCL)</span><span class='pin'>GPIO 21 / GPIO 22</span></div>"
                  "</div>"
                  "<h3>Button Shortcuts</h3><div class='card'>"
                  "<p><b>MPU6050 Calibration:</b> Hold Left + Right + Hazard at Ignition ON (or use the button on Settings).</p>"
                  "<p><b>Launch Web Portal:</b> Press Horn + Hazard together (or auto-launch on Ignition ON).</p>"
                  "</div></body></html>");
        return html;
    }
        // ========================================================================
    // 2. HTTP Endpoint Handlers
    // ========================================================================

    void handleRootPage() {
        s_server.send(200, "text/html", buildConfigHTML());
    }

    void handleDiagnosticsPage() {
        s_server.send(200, "text/html", buildDiagnosticsHTML());
    }

    void handleAboutPage() {
        s_server.send(200, "text/html", buildAboutHTML());
    }

    void handleLogsPage() {
        if (!isBufferLoggingActive()) {
            s_server.sendHeader("Location", "/", true);
            s_server.send(302, "text/plain", "");
            return;
        }
        s_server.send(200, "text/html", buildLogsHTML());
    }

    void handleLogsJson() {
        if (!isBufferLoggingActive()) {
            s_server.send(403, "application/json", "{\"error\":\"Buffer logging disabled\"}");
            return;
        }
        String json;
        json.reserve(kLogBufferCapacity * 75 + 64);
        json += "{\"remTime\":\"" + formatRemainingTime() + "\",\"logs\":";
        json += sysLog.getLogsJson(true);
        json += "}";
        s_server.send(200, "application/json", json);
    }

    void handleLogsClear() {
        if (!isBufferLoggingActive()) {
            s_server.send(403, "text/plain", "Buffer logging disabled");
            return;
        }
        sysLog.clearBuffer();
        s_server.send(200, "text/plain", "OK");
    }

    void handleDiagnosticsJSON() {
        static char json[1536];
        size_t pos = 0;

        const uint32_t remSec   = getRemainingSeconds();
        const uint32_t freeHeap = ESP.getFreeHeap();

        auto appendFmt = [&](const char* fmt, ...) {
            if (pos >= sizeof(json)) return;
            va_list args;
            va_start(args, fmt);
            const int written = vsnprintf(json + pos, sizeof(json) - pos, fmt, args);
            va_end(args);
            if (written > 0) {
                pos += static_cast<size_t>(written);
                if (pos >= sizeof(json)) pos = sizeof(json) - 1;
            }
        };

        const UBaseType_t portalWords = (s_portalTaskHandle != nullptr)
            ? uxTaskGetStackHighWaterMark(s_portalTaskHandle)
            : 0;

        const OutputStackStats     outStk = outputs.stackWordsRemaining();
        const SupervisorStackStats supStk = supervisor.stackWordsRemaining();
        const OutputDiagState      outSt  = outputs.getDiagState();
        const uint8_t              inMsk  = inputs.getRawMask();
        const MpuCalibrationData   cal    = mpuSensor.getCalibrationData();

        appendFmt("{\"remTime\":\"%um %us\",\"uptime\":\"%us\",\"heap\":\"%u bytes\",\"heapWarn\":%s,",
                  static_cast<unsigned>(remSec / 60), static_cast<unsigned>(remSec % 60),
                  static_cast<unsigned>(millis() / 1000),
                  static_cast<unsigned>(freeHeap),
                  (freeHeap < 20000) ? "true" : "false");

        appendFmt("\"stkInput\":%u,\"stkMpu\":%u,\"stkEvent\":%u,\"stkSuper\":%u,"
                  "\"stkBlink\":%u,\"stkHaz\":%u,\"stkBrake\":%u,\"stkHorn\":%u,"
                  "\"stkIgn\":%u,\"stkPortal\":%u,\"stkLog\":%u,\"stkWdt0\":%u,",
                  static_cast<unsigned>(inputs.stackWordsRemaining()),
                  static_cast<unsigned>(mpuSensor.stackWordsRemaining()),
                  static_cast<unsigned>(events.stackWordsRemaining()),
                  static_cast<unsigned>(supStk.supervisorWords),
                  static_cast<unsigned>(outStk.blinkerWords),
                  static_cast<unsigned>(outStk.hazardWords),
                  static_cast<unsigned>(outStk.brakeWords),
                  static_cast<unsigned>(outStk.hornWords),
                  static_cast<unsigned>(outStk.ignitionWords),
                  static_cast<unsigned>(portalWords),
                  static_cast<unsigned>(sysLog.stackWordsRemaining()),
                  static_cast<unsigned>(supStk.core0WdtWords));

        appendFmt("\"brakeReq\":\"%s\",\"hazActive\":\"%s\",\"mpuBrake\":\"%s\",",
                  outSt.brakeRequested ? "YES" : "NO",
                  outSt.hazardActive ? "ACTIVE" : "OFF",
                  mpuSensor.isBrakeActive() ? "ENGAGED" : "IDLE");

        appendFmt("\"mpuOnline\":\"%s\",\"mpuOnlineWarn\":%s,\"mpuCal\":\"%s\",\"mpuCalOk\":%s,",
                  mpuSensor.isAvailable() ? "ONLINE" : "OFFLINE",
                  !mpuSensor.isAvailable() ? "true" : "false",
                  cal.calibrated ? "CALIBRATED" : "UNCALIBRATED",
                  cal.calibrated ? "true" : "false");

        appendFmt("\"pitch\":\"%.2f deg\",\"grav\":\"%.4f m/s\\u00B2\",",
                  cal.mountPitchDeg, cal.gravity);

        appendFmt("\"biasA\":\"%.3f, %.3f, %.3f\",\"biasG\":\"%.4f, %.4f, %.4f\",",
                  cal.accelBiasX, cal.accelBiasY, cal.accelBiasZ,
                  cal.gyroBiasX, cal.gyroBiasY, cal.gyroBiasZ);

        appendFmt("\"oFL\":%s,\"oFR\":%s,\"oRL\":%s,\"oRR\":%s,\"oRun\":%s,\"oHorn\":%s,",
                  outSt.frontLeft ? "true" : "false",
                  outSt.frontRight ? "true" : "false",
                  outSt.rearLeft ? "true" : "false",
                  outSt.rearRight ? "true" : "false",
                  outSt.running ? "true" : "false",
                  outSt.horn ? "true" : "false");

        appendFmt("\"bLeft\":%s,\"bRight\":%s,\"bHaz\":%s,\"bHorn\":%s,\"bBrake\":%s,\"bIgn\":%s}",
                  (inMsk & kMaskLeft) ? "true" : "false",
                  (inMsk & kMaskRight) ? "true" : "false",
                  (inMsk & kMaskHazard) ? "true" : "false",
                  (inMsk & kMaskHorn) ? "true" : "false",
                  (inMsk & kMaskBrake) ? "true" : "false",
                  (inMsk & kMaskIgnition) ? "true" : "false");

        s_server.send(200, "application/json", json);
    }

    void handleSavePage() {
        // 1. Boolean Feature Toggles
        useIgnition        = s_server.hasArg("useIgn");
        useRunningLights   = s_server.hasArg("useRun");
        useBrakelights     = s_server.hasArg("useBrk");
        useMPU             = s_server.hasArg("useMpu");
        useMPUBrake        = s_server.hasArg("useMpuBrk");
        useMPUTurnSignal   = s_server.hasArg("useMpuTurn");
        useLightSleep      = s_server.hasArg("useSlp");
        useLogging         = s_server.hasArg("useLog");
        autoLaunchWebOnIgn = s_server.hasArg("webIgn");

        // Running Lights require useIgnition == true AND physical Ignition ON;
        // enforce Ignition-OFF turn-signal lockout immediately if useIgnition is active
        const bool ignPinOn = (inputs.getRawMask() & kMaskIgnition) != 0;
        outputs.setIgnition(useIgnition && ignPinOn);

        if (useIgnition && !ignPinOn) {
            if (!outputs.getDiagState().hazardActive) {
                inputs.notifySignalsOff();
                mpuSensor.setActiveTurnSignal(CMD_OFF);
                outputs.setBlinkersOff();
            }
        }

        // 2. Enums
        if (s_server.hasArg("hazStyle")) {
            const int v = s_server.arg("hazStyle").toInt();
            if (v >= 1 && v <= 3) hazardOffStyle = static_cast<HazardOffStyle>(v);
        }
        if (s_server.hasArg("logLvl")) {
            const int v = s_server.arg("logLvl").toInt();
            if (v >= 0 && v <= 3) logLevel = static_cast<LogLevel>(v);
        }
        if (s_server.hasArg("logTgt")) {
            const int v = s_server.arg("logTgt").toInt();
            if (v >= 0 && v <= 2) logTarget = static_cast<LogTarget>(v);
        }

        // Flush stale entries from the 30-line RAM ring buffer if buffer logging is now inactive
        if (!isBufferLoggingActive()) {
            sysLog.clearBuffer();
        }

        // 3. Wi-Fi Portal Settings
        if (s_server.hasArg("apSsid") && s_server.arg("apSsid").length() > 0) {
            AP_SSID = s_server.arg("apSsid");
        }
        if (s_server.hasArg("apPass") && s_server.arg("apPass").length() >= 8) {
            AP_PASS = s_server.arg("apPass");
        }
        if (s_server.hasArg("webTmo")) {
            const uint32_t t = static_cast<uint32_t>(s_server.arg("webTmo").toInt());
            portalTimeoutMs = (t < kMinPortalTimeoutMs) ? kMinPortalTimeoutMs : t;
        }

        // 4. Timings & Counts
        if (s_server.hasArg("comboMs"))  comboWindowMs            = s_server.arg("comboMs").toInt();
        if (s_server.hasArg("cfgIgnMs")) configIgnWindowMs        = s_server.arg("cfgIgnMs").toInt();
        if (s_server.hasArg("slpDlyMs")) {
            const uint32_t d = static_cast<uint32_t>(s_server.arg("slpDlyMs").toInt());
            sleepDelayMs = (d < 500) ? 500 : d;
        }
        if (s_server.hasArg("blkRate"))  blinkerRateMs            = s_server.arg("blkRate").toInt();
        if (s_server.hasArg("hazRate"))  hazardRateMs             = s_server.arg("hazRate").toInt();
        if (s_server.hasArg("blkShPrs")) blinkerShortPressMaxMs   = s_server.arg("blkShPrs").toInt();
        if (s_server.hasArg("blkMdPrs")) blinkerMedPressMaxMs     = s_server.arg("blkMdPrs").toInt();
        if (s_server.hasArg("blkShDur")) blinkerShortDurationMs   = s_server.arg("blkShDur").toInt();
        if (s_server.hasArg("blkMdDur")) blinkerMedDurationMs     = s_server.arg("blkMdDur").toInt();
        if (s_server.hasArg("brkFlRt"))  brakeFlashRateMs         = s_server.arg("brkFlRt").toInt();
        if (s_server.hasArg("brkFlDur")) brakeFlashDurationMs     = s_server.arg("brkFlDur").toInt();
        if (s_server.hasArg("emgFlRt"))  emergencyFlashRateMs     = s_server.arg("emgFlRt").toInt();
        if (s_server.hasArg("emgFlDur")) emergencyFlashDurationMs = s_server.arg("emgFlDur").toInt();
        if (s_server.hasArg("hazDuty")) {
            const int d = s_server.arg("hazDuty").toInt();
            hazardBrakeDutyPercent = (d < 0) ? 0 : ((d > 100) ? 100 : static_cast<uint8_t>(d));
        }

        // 5. MPU6050 Settings
        if (s_server.hasArg("vehYDir"))  vehicleYDirection        = (s_server.arg("vehYDir").toFloat() < 0.0f) ? -1.0f : 1.0f;
        if (s_server.hasArg("calSamp")) {
            int s = s_server.arg("calSamp").toInt();
            if (s < kMpuMinCalSamples) s = kMpuMinCalSamples;
            if (s > kMpuMaxCalSamples) s = kMpuMaxCalSamples;
            mpuCalSamples = static_cast<uint16_t>(s);
        }
        if (s_server.hasArg("brkOnTh"))  mpuBrakeOnThreshold      = s_server.arg("brkOnTh").toFloat();
        if (s_server.hasArg("brkOffTh")) mpuBrakeOffThreshold     = s_server.arg("brkOffTh").toFloat();
        if (s_server.hasArg("emgTh"))    mpuEmergencyThreshold    = s_server.arg("emgTh").toFloat();
        if (s_server.hasArg("brkCnfMs")) mpuBrakeConfirmMs        = s_server.arg("brkCnfMs").toInt();
        if (s_server.hasArg("emgCnfMs")) mpuEmergencyConfirmMs    = s_server.arg("emgCnfMs").toInt();
        if (s_server.hasArg("brkRelMs")) mpuBrakeReleaseMs        = s_server.arg("brkRelMs").toInt();
        if (s_server.hasArg("yawDeg"))   mpuYawCancelDeg          = s_server.arg("yawDeg").toFloat();
        if (s_server.hasArg("trnRstMs")) mpuTurnResetMs           = s_server.arg("trnRstMs").toInt();

        const String action = s_server.arg("action");
        String msg;
        if (action == "flash") {
            storage.save();
            msg = "SUCCESS: Settings applied to RAM and saved permanently to Flash!";
            sysLog.info(TAG, "Updated RAM and committed settings to NVS");
        } else {
            msg = "SUCCESS: Running RAM variables updated (Temporary until reboot).";
            sysLog.info(TAG, "Updated running RAM settings only");
        }

        s_server.send(200, "text/html", buildConfigHTML(msg));
    }

    void handleCalibratePage() {
        if (!mpuSensor.isAvailable()) {
            s_server.send(200, "text/html", buildConfigHTML("ERROR: MPU6050 sensor disabled or not detected on I2C bus."));
            return;
        }

        if (mpuSensor.calibrate()) {
            s_server.send(200, "text/html", buildConfigHTML("SUCCESS: MPU6050 calibration started in background (watch for 3x corner flash)."));
        } else {
            s_server.send(200, "text/html", buildConfigHTML("ERROR: Calibration already in progress."));
        }
    }

    void handleResetDefaultsPage() {
        storage.resetDefaults();
        s_server.send(200, "text/html", buildConfigHTML("SUCCESS: All settings reset to factory defaults and saved to Flash!"));
    }

    void handleRebootPage() {
        sysLog.warn(TAG, "Remote reboot requested via Web Portal");

        String html = F("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                        "<meta http-equiv='refresh' content='5;url=/'>"
                        "<title>Rebooting...</title><style>"
                        "body{font-family:Arial,sans-serif;background:#121212;color:#eee;text-align:center;padding:40px 15px;}"
                        "h2{color:#ffb300;}p{color:#aaa;line-height:1.5;}"
                        "</style></head><body>"
                        "<h2>Rebooting Controller...</h2>"
                        "<p>All outputs have been safely turned OFF.<br>"
                        "If Auto-Launch on Ignition ON is enabled, this page will reload in 5 seconds.</p>"
                        "</body></html>");

        s_server.send(200, "text/html", html);
        vTaskDelay(pdMS_TO_TICKS(500));
        outputs.allOff();
        Serial.flush();
        ESP.restart();
    }
    void handleOtaComplete() {
        if (!Update.hasError()) {
            s_server.send(200, "text/plain", "OK");
            vTaskDelay(pdMS_TO_TICKS(500));
            outputs.allOff();
            Serial.flush();
            ESP.restart();
        } else {
            s_server.send(500, "text/plain", "FAIL (Error " + String(Update.getError()) + ")");
        }
    }

    void handleOtaUpload() {
        HTTPUpload& upload = s_server.upload();
        static bool otaRejected = false;

        if (upload.status == UPLOAD_FILE_START) {
            sysLog.warn(TAG, "Starting OTA firmware update: %s", upload.filename.c_str());
            otaRejected = false;
            setPortalOtaState(true, true);
            outputs.allOff();

            if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                Update.printError(Serial);
                otaRejected = true;
                setPortalOtaState(false, true);
            }
        } else if (upload.status == UPLOAD_FILE_WRITE) {
            if (otaRejected) return;
            setPortalOtaState(true, true);

            if (upload.totalSize == 0 && upload.currentSize > 0 && upload.buf[0] != 0xE9) {
                sysLog.error(TAG, "OTA rejected: missing 0xE9 magic byte");
                Update.abort();
                otaRejected = true;
                setPortalOtaState(false, true);
                return;
            }

            if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
                Update.printError(Serial);
                Update.abort();
                otaRejected = true;
                setPortalOtaState(false, true);
            }
        } else if (upload.status == UPLOAD_FILE_END) {
            setPortalOtaState(false, true);
            if (otaRejected) return;
            if (Update.end(true)) {
                sysLog.info(TAG, "OTA update successful (%u bytes)", upload.totalSize);
            } else {
                Update.printError(Serial);
                otaRejected = true;
            }
        } else if (upload.status == UPLOAD_FILE_ABORTED) {
            sysLog.warn(TAG, "OTA upload aborted by client");
            setPortalOtaState(false, true);
            if (!otaRejected) {
                Update.abort();
                otaRejected = true;
            }
        }
    }


    void handleCaptiveRedirect() {
        s_server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
        s_server.send(302, "text/plain", "");
    }
    // ========================================================================
    // 3. Background FreeRTOS Portal Worker Task
    // ========================================================================

    void runPortalTask(void* arg) {
        if (portalTimeoutMs < kMinPortalTimeoutMs) {
            portalTimeoutMs = kMinPortalTimeoutMs;
        }

        WiFi.mode(WIFI_AP);
        WiFi.softAP(AP_SSID.c_str(), AP_PASS.c_str());
        vTaskDelay(pdMS_TO_TICKS(100));

        if (s_portalMutex != nullptr && xSemaphoreTake(s_portalMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            s_stopRequested     = false;
            s_otaInProgress     = false;
            s_portalStartTimeMs = millis();
            xSemaphoreGive(s_portalMutex);
        }

        s_dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
        s_dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());

        s_server.on("/", HTTP_GET, handleRootPage);
        s_server.on("/save", HTTP_POST, handleSavePage);
        s_server.on("/calibrate", HTTP_POST, handleCalibratePage);
        s_server.on("/reset-defaults", HTTP_POST, handleResetDefaultsPage);
        s_server.on("/reboot", HTTP_POST, handleRebootPage);
        s_server.on("/update", HTTP_POST, handleOtaComplete, handleOtaUpload);
        s_server.on("/diagnostics", HTTP_GET, handleDiagnosticsPage);
        s_server.on("/diag-data", HTTP_GET, handleDiagnosticsJSON);
        s_server.on("/logs", HTTP_GET, handleLogsPage);
        s_server.on("/logs-data", HTTP_GET, handleLogsJson);
        s_server.on("/logs-clear", HTTP_POST, handleLogsClear);
        s_server.on("/about", HTTP_GET, handleAboutPage);
        s_server.onNotFound(handleCaptiveRedirect);
        s_server.begin();

        sysLog.info(TAG, "Captive Wi-Fi Portal active (SSID: %s | IP: %s | Timeout: %lu s)",
                    AP_SSID.c_str(), WiFi.softAPIP().toString().c_str(), portalTimeoutMs / 1000);

        while (true) {
            bool shouldExit = false;
            if (s_portalMutex != nullptr && xSemaphoreTake(s_portalMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                shouldExit = !s_otaInProgress &&
                             (s_stopRequested || (millis() - s_portalStartTimeMs >= portalTimeoutMs));
                xSemaphoreGive(s_portalMutex);
            }
            if (shouldExit) {
                break;
            }

            s_dnsServer.processNextRequest();
            s_server.handleClient();
            vTaskDelay(pdMS_TO_TICKS(10));
        }


        sysLog.info(TAG, "Shutting down Wi-Fi Portal...");
        s_dnsServer.stop();
        s_server.stop();
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);

        if (s_portalMutex != nullptr && xSemaphoreTake(s_portalMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            s_stopRequested    = false;
            s_portalTaskHandle = nullptr;
            xSemaphoreGive(s_portalMutex);
        }
        vTaskDelete(nullptr);
    }


} // namespace

// ============================================================================
// 4. Public WebPortalController Interface (Global Instance)
// ============================================================================
WebPortalController webPortal;

void WebPortalController::start(UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    if (s_portalMutex == nullptr) {
        s_portalMutex = xSemaphoreCreateMutex();
        if (s_portalMutex == nullptr) {
            sysLog.error(TAG, "Failed to create web portal mutex!");
            return;
        }
    }

    if (xSemaphoreTake(s_portalMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (s_portalTaskHandle == nullptr) {
            s_stopRequested     = false;
            s_portalStartTimeMs = millis();
            BaseType_t res = xTaskCreatePinnedToCore(
                &runPortalTask,
                "web_portal_task",
                stackSize,
                nullptr,
                taskPriority,
                &s_portalTaskHandle,
                coreId
            );
            if (res != pdPASS) {
                s_portalTaskHandle = nullptr;
                sysLog.error(TAG, "Failed to create web portal task!");
            }
        } else {
            s_stopRequested     = false;
            s_portalStartTimeMs = millis();
            sysLog.info(TAG, "Web portal already active: reset inactivity timer");
        }
        xSemaphoreGive(s_portalMutex);
    }
}

void WebPortalController::stop() const noexcept {
    if (s_portalMutex != nullptr && xSemaphoreTake(s_portalMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (s_portalTaskHandle != nullptr) {
            s_stopRequested = true;
        }
        xSemaphoreGive(s_portalMutex);
    }
}

bool WebPortalController::isRunning() const noexcept {
    bool running = false;
    if (s_portalMutex != nullptr && xSemaphoreTake(s_portalMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        running = (s_portalTaskHandle != nullptr);
        xSemaphoreGive(s_portalMutex);
    }
    return running;
}

