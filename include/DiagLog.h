#pragma once
// Diagnostic log readable over the network (http://<clock>/api/log, /api/diag).
//
// - Text lines with a timestamp kept in RTC memory: they survive a crash, a watchdog reset
//   and a software restart (not a power cut).
// - Copied to LittleFS (/diag.log) every few minutes and after important events, so the history
//   also survives unplugging the clock.
// - "Breadcrumbs": what the main loop and the data fetch task were doing last. After a crash or
//   a watchdog reset they are written to the log, so we know where the clock got stuck.

#include <Arduino.h>
#include <ArduinoJson.h>

void diagBegin();     // very early in setup(): reset reason, RTC buffer
void diagFsReady();   // once LittleFS is mounted: restore the saved log after a power cut, boot count
void diagLoop();      // from loop(): periodic health line and saving to flash
void diagFlushNow();  // save to flash now (e.g. before a restart); loop task only

void diagLog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
// same, and save to flash soon (errors, OTA, restarts...)
void diagLogImportant(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

// What a task is doing now (string literal!). task 0 = main loop, 1 = data fetch task.
void diagCrumb(uint8_t task, const char *what);

void diagWifiConnected(const char *ip, int rssi);
void diagWifiDisconnected(uint8_t reason);

String diagLogText();
void diagClear();
void diagStatus(JsonObject o); // reset reason, uptime, memory, Wi-Fi ...
const char *diagResetReason();

// Main loop watchdog: restarts the clock when loop() is stuck longer than the timeout.
void diagWatchdogStart();
void diagWatchdogPause();  // before code that legitimately blocks for long (setup portal)
void diagWatchdogFeed();   // inside long but healthy operations (uploads)
