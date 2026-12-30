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
String diagEventsText(); // long-term log of important events (/api/events)
void diagSetFetchTask(void *taskHandle); // for the stack reserve in the health line
bool diagCoreDumpInfo(size_t &addr, size_t &size); // crash dump stored in flash (by the panic handler)
void diagClear();
void diagStatus(JsonObject o); // reset reason, uptime, memory, Wi-Fi ...
const char *diagResetReason();

// Start-up step (string literal). After an abnormal reset (crash, watchdog) every step is also stored
// in NVS, so even when that start hangs and the power is cut, the next start logs where it stopped.
void diagBootStage(const char *stage);

// Watchdog: diagBegin() already watches setup(); diagWatchdogStart() at the end of setup()
// switches to watching loop(). Restarts the clock when it is stuck longer than the timeout.
void diagWatchdogStart();
// Called right before a planned restart (also the loop guard's reset), e.g. to latch the display CS lines.
void diagSetBeforeRestart(void (*fn)());
void diagWatchdogPause();  // before code that legitimately blocks for long (setup portal)
void diagWatchdogFeed();   // inside long but healthy operations (uploads)
