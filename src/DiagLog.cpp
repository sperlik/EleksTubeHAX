#include "DiagLog.h"

#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_core_dump.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_spi_flash.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <sdkconfig.h>
// The RTC watchdog API of this core is complete only for the classic ESP32 (IPSTube); the ESP32-S3 header
// is incomplete and the ESP32-C3 has no implementation -> the other chips use a normal restart instead.
#if CONFIG_IDF_TARGET_ESP32
#define DIAG_HAS_RTC_WDT 1
#include <soc/rtc_wdt.h>
#include <soc/rtc.h>
#include <soc/rtc_cntl_reg.h>
#include <esp32/clk.h>
#include <esp32/rom/rtc.h>
#else
#define DIAG_HAS_RTC_WDT 0
#endif
// IPSTube (classic ESP32): the flash API of this core (LittleFS, NVS, OTA) runs at the 80 MHz the core libraries
// were compiled with, although the slow flash of this clock is meant to run at 40 MHz (image header, cache).
#if CONFIG_IDF_TARGET_ESP32 && defined(HARDWARE_IPSTUBE_CLOCK)
#define DIAG_FLASH_40 1
#include <esp_flash.h>
#include <soc/soc.h>
// Head of spi_flash_hal_context_t (hal/spi_flash_hal.h, fixed layout shared with the ROM). The HAL header itself
// does not compile as C++, so only the fields used here are mirrored; checked at run time before use.
struct FlashHostHead
{
  const void *driver;   // spi_flash_host_inst_t
  volatile void *spi;   // SPI1 registers for the main flash
  int cs_num;
  uint8_t extra_dummy;
  uint8_t cs_setup;
  uint8_t cs_hold;
  uint8_t reserved2;
  uint32_t clock_conf;  // SPI clock register value
};
#else
#define DIAG_FLASH_40 0
#endif
static char flashSpeedNote[64] = "unchanged";
#include <stdarg.h>

#include "Clock.h"

#ifndef ROTATION_BUILD
#define ROTATION_BUILD 0
#endif

static const uint32_t DIAG_MAGIC = 0xD1A6C0E3UL; // change whenever DiagRtc changes (old content is dropped)
static const uint16_t DIAG_BUF = 3584;           // RTC slow memory holds the newest lines
static const char *DIAG_FILE = "/diag.log";
// Long-term event log: only important lines (starts, crashes, stalls, errors), survives power cuts,
// kept for weeks. Written by the main loop only (never from other tasks).
static const char *EVENTS_FILE = "/events.log";
static const char *EVENTS_OLD = "/events.old";
static const size_t EVENTS_MAX = 16384;
static char evPending[1536];
static size_t evLen = 0;
// Flash read check: CRC of the first 64 kB of the running program, read again every 10 min.
static const uint32_t FLASH_CHECK_EVERY_MS = 10UL * 60UL * 1000UL;
static const size_t FLASH_CHECK_BYTES = 65536;
static uint32_t flashCrc = 0, flashChecks = 0, flashMismatches = 0, lastFlashCheckMs = 0;
static bool flashCrcSet = false;
static const uint32_t FLUSH_EVERY_MS = 60UL * 60UL * 1000UL; // regular save to flash (was 5 min: fewer flash writes)
static const uint32_t FLUSH_SOON_MS = 30000UL;               // after an important event (several events -> one write)
static const uint32_t HEALTH_EVERY_MS = 30UL * 60UL * 1000UL;
static const uint32_t WDT_TIMEOUT_S = 120; // also covers the Wi-Fi connect wait in setup()
// Hardware RTC watchdog as a backstop: resets the chip even when both CPU cores are frozen
// (the task watchdog needs a working interrupt). Longer than the task watchdog, so that one normally reports first.
static const uint32_t RWDT_TIMEOUT_MS = 180000;
static const uint32_t RWDT_STAGE1_MS = 30000; // after stage 0: full chip reset (RTC part too)
// Loop guard: a small task on the other core checks that the main loop keeps moving. It does not need
// the task watchdog interrupt (which did not reset a clock frozen for hours on 17.12.).
static const uint32_t GUARD_LOOP_LIMIT_MS = 60000;   // main loop
static const uint32_t GUARD_SETUP_LIMIT_MS = 150000; // a single start-up step
static const uint32_t GUARD_MAGIC = 0x6A0D1E55UL;
static volatile uint32_t progressMs = 0; // last sign of life of the main loop (loop pass, step, feed)

struct DiagRtc
{
  uint32_t magic;
  uint32_t build;            // firmware build the crumbs belong to (string pointers are only valid in the same build)
  uint16_t len;
  const char *crumb[2];      // last activity: [0] main loop, [1] fetch task
  uint32_t crumbMs[2];       // millis() when it was set
  uint32_t lastMs;           // millis() of the last log line / crumb (uptime just before a reset)
  uint32_t lastClock;        // wall clock of the last main loop pass: day << 17 | seconds of the day (0 = unknown)
  uint32_t guardFired;       // GUARD_MAGIC when the loop guard reset the clock
  uint32_t guardStuckS;      // how long the main loop did not move
  const char *guardCrumb;    // where it was stuck
  // stall analysis: RTC slow clock ticks keep counting through a system reset (not a power cut)
  uint64_t loopTicks;        // RTC time of the last main loop pass
  uint64_t guardTicks;       // RTC time when the guard task last ran
  uint32_t guardAliveMs;     // millis() when the guard task last ran
  uint32_t guardMaxIdleMs;   // longest loop idle time the guard has seen
  uint8_t guardMode;         // guard mode at that time (0 off, 1 setup, 2 loop)
  uint8_t rwdtOn;            // hardware RTC watchdog enabled (as read from its register)
  uint32_t rwdtCfg0;         // RTC watchdog config register (stages, enable) as the guard last saw it
  uint32_t rwdtStage0Ms;     // RTC watchdog stage 0 timeout as the guard last saw it
  uint32_t clockGapMaxS;     // longest time the RTC clock ran on while the CPU clock (millis) did not
  char buf[DIAG_BUF];
};
RTC_NOINIT_ATTR static DiagRtc rtc;

static portMUX_TYPE diagMux = portMUX_INITIALIZER_UNLOCKED;
static bool dirty = false;
static uint32_t flushDueMs = 0;   // 0 = regular interval
static uint32_t lastFlushMs = 0;
static uint32_t lastHealthMs = 0;
static esp_reset_reason_t resetReason = ESP_RST_UNKNOWN;
static bool rtcWasValid = false;
static uint32_t bootCount = 0;
static uint32_t wifiDisconnects = 0;
static uint8_t lastDisconnectReason = 0;
static uint16_t disconnectsSinceConnect = 0;
static uint8_t wdtMode = 0; // 0 off, 1 watching setup() (manual feed), 2 watching loop() (fed by the core)
static bool abnormalBoot = false; // started after a crash / watchdog reset
static uint32_t prevUptimeS = 0; // uptime before the reset (only after a software/crash reset)
static String prevCrumbText;
static uint32_t prevLastClock = 0;
static String guardText; // set when the previous reset came from the loop guard
static String stallText2; // hardware watchdog settings and chip stop of the previous run
static String stallText; // timing of the previous run's end (crash/watchdog/guard resets)
static TaskHandle_t fetchTaskHandle = nullptr;
static TaskHandle_t guardTaskHandle = nullptr;

// free stack (bytes) of a task by name, 0 when unknown
static unsigned stackFree(const char *name)
{
  TaskHandle_t t = xTaskGetHandle(name);
  return t ? (unsigned)uxTaskGetStackHighWaterMark(t) : 0u;
}

void diagSetFetchTask(void *taskHandle) { fetchTaskHandle = (TaskHandle_t)taskHandle; }

bool diagCoreDumpInfo(size_t &addr, size_t &size)
{
  addr = size = 0;
  return esp_core_dump_image_get(&addr, &size) == ESP_OK && size > 0;
}

// After a crash: the panic handler stored a core dump in flash - log where it happened.
// simple checksum of the stored dump: tells a new dump from one that was already reported
static uint32_t coreDumpChecksum(size_t addr, size_t size)
{
  uint8_t *buf = (uint8_t *)malloc(1024);
  if (!buf)
    return 0;
  uint32_t h = 2166136261UL; // FNV-1a
  for (size_t off = 0; off < size; off += 1024)
  {
    const size_t n = (size - off) < 1024 ? (size - off) : 1024;
    if (spi_flash_read(addr + off, buf, n) != ESP_OK)
      break;
    for (size_t i = 0; i < n; i++)
      h = (h ^ buf[i]) * 16777619UL;
  }
  free(buf);
  return h ^ (uint32_t)size;
}

static void logCoreDumpSummary()
{
  size_t addr, size;
  if (!diagCoreDumpInfo(addr, size))
  {
    diagLog("crash dump: none in flash");
    return;
  }
  const uint32_t sum32 = coreDumpChecksum(addr, size);
  {
    Preferences p;
    if (p.begin("hax_diag", false))
    {
      const uint32_t reported = p.getUInt("cd_sum", 0);
      if (sum32 && reported == sum32)
      {
        p.end();
        diagLog("crash dump: only the old one in flash (already reported) - this reset wrote none");
        return;
      }
      p.putUInt("cd_sum", sum32);
      p.end();
    }
  }
  esp_core_dump_summary_t *sum = (esp_core_dump_summary_t *)calloc(1, sizeof(esp_core_dump_summary_t));
  if (!sum)
    return;
  if (esp_core_dump_get_summary(sum) == ESP_OK)
  {
#if defined(__XTENSA__) // ESP32 / ESP32-S3: exception cause, address and backtrace are in the summary
    diagLogImportant("CRASH in task '%s' at PC 0x%08lx, cause %lu, address 0x%08lx (dump %u B, /api/coredump)",
                     sum->exc_task, (unsigned long)sum->exc_pc, (unsigned long)sum->ex_info.exc_cause,
                     (unsigned long)sum->ex_info.exc_vaddr, (unsigned)size);
    char bt[160];
    size_t used = 0;
    const uint32_t depth = sum->exc_bt_info.depth < 16 ? sum->exc_bt_info.depth : 16;
    for (uint32_t i = 0; i < depth && used + 12 < sizeof(bt); i++)
      used += snprintf(bt + used, sizeof(bt) - used, " %08lx", (unsigned long)sum->exc_bt_info.bt[i]);
    bt[used] = 0;
    diagLogImportant("backtrace%s:%s", sum->exc_bt_info.corrupted ? " (corrupted)" : "", bt);
#else // RISC-V chips: different summary layout
    diagLogImportant("CRASH in task '%s' at PC 0x%08lx (dump %u B, /api/coredump)", sum->exc_task,
                     (unsigned long)sum->exc_pc, (unsigned)size);
#endif
  }
  else
    diagLogImportant("crash dump in flash (%u B), summary not readable - download /api/coredump", (unsigned)size);
  free(sum);
}
static uint32_t setupStartMs = 0, stageStartMs = 0, slowestStageMs = 0;
static const char *slowestStage = nullptr, *currentStage = nullptr;

static void rwdtStart()
{
#if DIAG_HAS_RTC_WDT
  rtc_wdt_protect_off();
  rtc_wdt_disable();
  rtc_wdt_set_length_of_reset_signal(RTC_WDT_SYS_RESET_SIG, RTC_WDT_LENGTH_3_2us);
  rtc_wdt_set_stage(RTC_WDT_STAGE0, RTC_WDT_STAGE_ACTION_RESET_SYSTEM); // keeps RTC memory (the log)
  rtc_wdt_set_time(RTC_WDT_STAGE0, RWDT_TIMEOUT_MS);
  // second stage: if the system reset did not bring the clock back, reset the whole chip incl. the RTC part
  rtc_wdt_set_stage(RTC_WDT_STAGE1, RTC_WDT_STAGE_ACTION_RESET_RTC);
  rtc_wdt_set_time(RTC_WDT_STAGE1, RWDT_STAGE1_MS);
  rtc_wdt_enable();
  // rtc_wdt_enable() also sets "pause in sleep": the watchdog must keep counting whatever state the chip is in
  REG_CLR_BIT(RTC_CNTL_WDTCONFIG0_REG, RTC_CNTL_WDT_PAUSE_IN_SLP);
  rtc_wdt_protect_on();
#endif
}

static void rwdtStop()
{
#if DIAG_HAS_RTC_WDT
  rtc_wdt_protect_off();
  rtc_wdt_disable();
  rtc_wdt_protect_on();
#endif
}

static inline uint64_t rtcTicks()
{
#if DIAG_HAS_RTC_WDT
  return rtc_time_get();
#else
  return 0;
#endif
}

// seconds between two RTC tick values
static uint32_t ticksToS(uint64_t from, uint64_t to)
{
#if DIAG_HAS_RTC_WDT
  if (!from || to < from)
    return 0;
  return (uint32_t)(rtc_time_slowclk_to_us(to - from, esp_clk_slowclk_cal_get()) / 1000000ULL);
#else
  return 0;
#endif
}

static inline bool rwdtEnabledNow()
{
#if DIAG_HAS_RTC_WDT
  return REG_GET_BIT(RTC_CNTL_WDTCONFIG0_REG, RTC_CNTL_WDT_EN) != 0;
#else
  return false;
#endif
}

static inline void rwdtFeed()
{
#if DIAG_HAS_RTC_WDT
  rtc_wdt_feed();
#endif
}

static void (*beforeRestartHook)() = nullptr;
void diagSetBeforeRestart(void (*fn)()) { beforeRestartHook = fn; }

static uint8_t guardModeShadow = 0; // copy of wdtMode for the guard task (0 = not watching)

// Hard reset by the RTC hardware watchdog with a very short timeout: no software shutdown path,
// so it also works when the stuck main loop holds a lock (Wi-Fi, heap, file system...).
static void guardReset(uint32_t stuckMs)
{
  rtc.guardFired = GUARD_MAGIC;
  rtc.guardStuckS = stuckMs / 1000UL;
  rtc.guardCrumb = rtc.crumb[0];
  if (beforeRestartHook)
    beforeRestartHook();
#if DIAG_HAS_RTC_WDT
  rtc_wdt_protect_off();
  rtc_wdt_disable();
  rtc_wdt_set_length_of_reset_signal(RTC_WDT_SYS_RESET_SIG, RTC_WDT_LENGTH_3_2us);
  rtc_wdt_set_stage(RTC_WDT_STAGE0, RTC_WDT_STAGE_ACTION_RESET_SYSTEM); // keeps RTC memory (the log)
  rtc_wdt_set_time(RTC_WDT_STAGE0, 20);
  rtc_wdt_enable();
  rtc_wdt_feed();
  rtc_wdt_protect_on();
  for (;;)
    ; // wait for the reset
#else
  esp_restart(); // other chips: normal software restart (RTC memory is kept as well)
#endif
}

static void guardTask(void *)
{
  uint64_t prevTicks = 0;
  uint32_t prevMs = 0;
  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(2000));
    const uint8_t mode = guardModeShadow;
    const uint32_t nowMs = millis();
    const uint64_t nowTicks = rtcTicks();
    // RTC time ran on much longer than the CPU time: the whole chip was stopped (clock or bus) and came back
    if (prevTicks)
    {
      const uint32_t rtcS = ticksToS(prevTicks, nowTicks);
      const uint32_t cpuS = (nowMs - prevMs) / 1000UL;
      if (rtcS > cpuS + 5 && rtcS - cpuS > rtc.clockGapMaxS)
        rtc.clockGapMaxS = rtcS - cpuS;
    }
    prevTicks = nowTicks;
    prevMs = nowMs;
    rtc.guardAliveMs = nowMs;
    rtc.guardTicks = nowTicks;
    rtc.guardMode = mode;
    rtc.rwdtOn = rwdtEnabledNow();
#if DIAG_HAS_RTC_WDT
    rtc.rwdtCfg0 = REG_READ(RTC_CNTL_WDTCONFIG0_REG);
    {
      const uint32_t hz = rtc_clk_slow_freq_get_hz();
      rtc.rwdtStage0Ms = hz ? (uint32_t)((uint64_t)REG_READ(RTC_CNTL_WDTCONFIG1_REG) * 1000ULL / hz) : 0;
    }
#endif
    if (mode == 0)
      continue;
    const uint32_t last = progressMs; // read before millis(): the loop may update it in between
    const int32_t idle = (int32_t)(millis() - last);
    if (idle > 0 && (uint32_t)idle > rtc.guardMaxIdleMs)
      rtc.guardMaxIdleMs = (uint32_t)idle;
    if (idle > (int32_t)(mode == 1 ? GUARD_SETUP_LIMIT_MS : GUARD_LOOP_LIMIT_MS))
      guardReset((uint32_t)idle);
  }
}

// raw reset cause of the chip (ESP32: 12 software, 16 RTC watchdog full reset, ...), -1 when unknown
static int hwResetCode()
{
#if DIAG_HAS_RTC_WDT
  return (int)rtc_get_reset_reason(0);
#else
  return -1;
#endif
}

const char *diagResetReason()
{
  switch (resetReason)
  {
  case ESP_RST_POWERON:
    return "zapnutí napájení";
  case ESP_RST_EXT:
    return "externí reset";
  case ESP_RST_SW:
    return "restart programem";
  case ESP_RST_PANIC:
    return "pád programu (panic)";
  case ESP_RST_INT_WDT:
    return "watchdog (přerušení)";
  case ESP_RST_TASK_WDT:
    return "watchdog – program zamrzl";
  case ESP_RST_WDT:
    return "watchdog";
  case ESP_RST_DEEPSLEEP:
    return "probuzení";
  case ESP_RST_BROWNOUT:
    return "pokles napětí (brownout)";
  case ESP_RST_SDIO:
    return "SDIO";
  default:
    return "neznámý";
  }
}

static const char *resetReasonCode()
{
  switch (resetReason)
  {
  case ESP_RST_POWERON:
    return "poweron";
  case ESP_RST_EXT:
    return "external";
  case ESP_RST_SW:
    return "software";
  case ESP_RST_PANIC:
    return "panic";
  case ESP_RST_INT_WDT:
    return "int_wdt";
  case ESP_RST_TASK_WDT:
    return "task_wdt";
  case ESP_RST_WDT:
    return "wdt";
  case ESP_RST_BROWNOUT:
    return "brownout";
  default:
    return "other";
  }
}

// Append text (already formatted) to the RTC buffer, dropping the oldest lines when full.
static void appendRaw(const char *text, size_t n)
{
  if (n >= DIAG_BUF)
  {
    text += n - (DIAG_BUF - 1);
    n = DIAG_BUF - 1;
  }
  portENTER_CRITICAL(&diagMux);
  if (rtc.len > DIAG_BUF)
    rtc.len = 0; // damaged
  if (rtc.len + n > DIAG_BUF)
  {
    // drop whole lines from the start until there is room (+ some slack)
    const size_t need = rtc.len + n - DIAG_BUF + DIAG_BUF / 8; // always > 0
    size_t cut = need < rtc.len ? need : rtc.len;
    while (cut < rtc.len && rtc.buf[cut - 1] != '\n')
      cut++;
    memmove(rtc.buf, rtc.buf + cut, rtc.len - cut);
    rtc.len -= cut;
  }
  for (size_t i = 0; i < n; i++)
    rtc.buf[rtc.len + i] = text[i] ? text[i] : ' '; // never store NUL: the text is read as a C string
  rtc.len += n;
  rtc.lastMs = millis();
  portEXIT_CRITICAL(&diagMux);
}

static int timePrefix(char *out, size_t size)
{
  if (uclock.getYear() >= 2020)
    return snprintf(out, size, "%02u.%02u. %02u:%02u:%02u ", uclock.getDay(), uclock.getMonth(), uclock.getHour24(),
                    uclock.getMinute(), uclock.getSecond());
  return snprintf(out, size, "+%lus ", (unsigned long)(millis() / 1000UL));
}

static void vlog(bool important, const char *fmt, va_list ap)
{
  char line[256];
  int p = timePrefix(line, sizeof(line));
  if (p < 0 || p >= (int)sizeof(line))
    p = 0;
  int n = vsnprintf(line + p, sizeof(line) - p - 1, fmt, ap);
  if (n < 0)
    n = 0;
  size_t len = strnlen(line, sizeof(line) - 2);
  line[len++] = '\n';
  line[len] = 0;
  Serial.print("[diag] ");
  Serial.print(line);
  appendRaw(line, len);
  dirty = true;
  if (important)
  {
    portENTER_CRITICAL(&diagMux);
    if (evLen + len < sizeof(evPending))
    {
      memcpy(evPending + evLen, line, len);
      evLen += len;
    }
    portEXIT_CRITICAL(&diagMux);
    const uint32_t due = millis() + FLUSH_SOON_MS;
    if (flushDueMs == 0 || (int32_t)(due - flushDueMs) < 0)
      flushDueMs = due ? due : 1;
  }
}

void diagLog(const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  vlog(false, fmt, ap);
  va_end(ap);
}

void diagLogImportant(const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  vlog(true, fmt, ap);
  va_end(ap);
}

void diagCrumb(uint8_t task, const char *what)
{
  if (task > 1)
    return;
  rtc.crumb[task] = what;
  rtc.crumbMs[task] = millis();
  rtc.lastMs = millis();
}

#if DIAG_FLASH_40
static uint32_t fnvBytes(const uint8_t *p, size_t n)
{
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < n; i++)
  {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}
#endif

// Run the flash API (SPI1) at 40 MHz like the cache. Checked against the same data read through the cache:
// on any difference the old setting stays. Called first thing in setup(), before anything else uses the flash.
static void flashTo40MHz()
{
#if DIAG_FLASH_40
  static const uint32_t CLK_40 = 0x00001001UL; // SPI_FLASH_LL_CLKREG_VAL_40MHZ of this core
  static const uint32_t CLK_80 = 0x80000000UL; // SPI_FLASH_LL_CLKREG_VAL_80MHZ
  esp_flash_t *chip = esp_flash_default_chip;
  if (!chip || !chip->host)
  {
    snprintf(flashSpeedNote, sizeof(flashSpeedNote), "no flash chip info, unchanged");
    return;
  }
  FlashHostHead *host = (FlashHostHead *)chip->host;
  if (host->spi != (volatile void *)DR_REG_SPI1_BASE || host->cs_num != 0)
  {
    snprintf(flashSpeedNote, sizeof(flashSpeedNote), "host layout unknown, unchanged");
    return;
  }
  const uint32_t oldClk = host->clock_conf;
  const uint8_t oldDummy = host->extra_dummy;
  if (oldClk == CLK_40)
  {
    snprintf(flashSpeedNote, sizeof(flashSpeedNote), "40 MHz already");
    return;
  }
  if (oldClk != CLK_80)
  {
    snprintf(flashSpeedNote, sizeof(flashSpeedNote), "clock %08lx unknown, unchanged", (unsigned long)oldClk);
    return;
  }
  const esp_partition_t *part = esp_ota_get_running_partition();
  const size_t n = 4096;
  uint8_t *buf = (uint8_t *)malloc(n);
  const void *mapped = nullptr;
  spi_flash_mmap_handle_t handle;
  if (!part || !buf || spi_flash_mmap(part->address, n, SPI_FLASH_MMAP_DATA, &mapped, &handle) != ESP_OK)
  {
    free(buf);
    snprintf(flashSpeedNote, sizeof(flashSpeedNote), "80 MHz, test not possible");
    return;
  }
  const uint32_t viaCache = fnvBytes((const uint8_t *)mapped, n);
  spi_flash_munmap(handle);
  // the extra dummy cycles compensate the GPIO matrix delay in SPI clocks: half as many at half the clock
  host->clock_conf = CLK_40;
  host->extra_dummy = oldDummy / 2;
  const bool ok = esp_flash_read(chip, buf, part->address, n) == ESP_OK && fnvBytes(buf, n) == viaCache;
  if (!ok)
  {
    host->clock_conf = oldClk;
    host->extra_dummy = oldDummy;
  }
  free(buf);
  if (ok)
    snprintf(flashSpeedNote, sizeof(flashSpeedNote), "80 -> 40 MHz (dummy %u -> %u), check OK", (unsigned)oldDummy,
             (unsigned)(oldDummy / 2));
  else
    snprintf(flashSpeedNote, sizeof(flashSpeedNote), "40 MHz check FAILED, kept 80 MHz (dummy %u)",
             (unsigned)oldDummy);
#endif
}

void diagBegin()
{
  flashTo40MHz();
  resetReason = esp_reset_reason();
  rtcWasValid = rtc.magic == DIAG_MAGIC && rtc.len <= DIAG_BUF && resetReason != ESP_RST_POWERON &&
                resetReason != ESP_RST_BROWNOUT;
  if (rtcWasValid)
  {
    prevUptimeS = rtc.lastMs / 1000UL;
    prevLastClock = rtc.lastClock;
    {
      const uint64_t nowTicks = rtcTicks();
      char tmp[200];
      snprintf(tmp, sizeof(tmp),
               "stall analysis: loop stopped %lu s before this start, guard last ran %lu s before this start "
               "(at uptime %lu s, mode %u, longest loop idle seen %lu s), hw watchdog %s",
               (unsigned long)ticksToS(rtc.loopTicks, nowTicks), (unsigned long)ticksToS(rtc.guardTicks, nowTicks),
               (unsigned long)(rtc.guardAliveMs / 1000UL), rtc.guardMode, (unsigned long)(rtc.guardMaxIdleMs / 1000UL),
               rtc.rwdtOn ? "on" : "OFF");
      stallText = tmp;
      snprintf(tmp, sizeof(tmp), "stall analysis 2: hw watchdog cfg %08lx, stage 0 %lu s, longest chip stop seen %lu s",
               (unsigned long)rtc.rwdtCfg0, (unsigned long)(rtc.rwdtStage0Ms / 1000UL),
               (unsigned long)rtc.clockGapMaxS);
      stallText2 = tmp;
    }
    if (rtc.guardFired == GUARD_MAGIC)
    {
      char tmp[120];
      snprintf(tmp, sizeof(tmp), "LOOP GUARD reset: main loop did not move for %lu s, stuck at: %s",
               (unsigned long)rtc.guardStuckS,
               (rtc.build == (uint32_t)ROTATION_BUILD && rtc.guardCrumb) ? rtc.guardCrumb : "?");
      guardText = tmp;
    }
    if (rtc.build == (uint32_t)ROTATION_BUILD)
    {
      // pointers are string literals of this same firmware -> still valid
      char tmp[160];
      snprintf(tmp, sizeof(tmp), "loop: %s (%lu s before the end), fetch: %s (%lu s before the end)",
               rtc.crumb[0] ? rtc.crumb[0] : "-",
               (unsigned long)((rtc.lastMs - rtc.crumbMs[0]) / 1000UL),
               rtc.crumb[1] ? rtc.crumb[1] : "-",
               (unsigned long)((rtc.lastMs - rtc.crumbMs[1]) / 1000UL));
      prevCrumbText = tmp;
    }
  }
  else
  {
    memset(&rtc, 0, sizeof(rtc));
    rtc.magic = DIAG_MAGIC;
  }
  rtc.build = ROTATION_BUILD;
  rtc.crumb[0] = rtc.crumb[1] = nullptr;
  rtc.crumbMs[0] = rtc.crumbMs[1] = 0;

  abnormalBoot = resetReason == ESP_RST_PANIC || resetReason == ESP_RST_INT_WDT || resetReason == ESP_RST_TASK_WDT ||
                 resetReason == ESP_RST_WDT || resetReason == ESP_RST_BROWNOUT;
  if (abnormalBoot)
  {
    // remember this start in NVS: if it hangs and the power is cut, the next start still knows about it
    Preferences p;
    if (p.begin("hax_diag", false))
    {
      p.putString("abn_reason", resetReasonCode());
      p.putString("abn_prev", prevCrumbText);
      p.putString("abn_stage", "setup: start");
      p.end();
    }
  }

  rtc.lastClock = 0;
  rtc.guardFired = 0;
  rtc.loopTicks = rtc.guardTicks = 0;
  rtc.guardAliveMs = rtc.guardMaxIdleMs = 0;
  rtc.guardMode = rtc.rwdtOn = 0;
  rtc.rwdtCfg0 = rtc.rwdtStage0Ms = rtc.clockGapMaxS = 0;
  setupStartMs = stageStartMs = millis();
  progressMs = millis();

  // watch setup() too: a start that hangs restarts by itself instead of staying black
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  if (esp_task_wdt_add(NULL) == ESP_OK)
    wdtMode = 1;
  rwdtStart();
  guardModeShadow = 1;
  xTaskCreatePinnedToCore(guardTask, "loopGuard", 2048, nullptr, 3, &guardTaskHandle, 0); // core 0, the loop runs on core 1
}

void diagBootStage(const char *stage)
{
  // measure how long each start-up step took
  const uint32_t now = millis();
  if (currentStage && now - stageStartMs > slowestStageMs)
  {
    slowestStageMs = now - stageStartMs;
    slowestStage = currentStage;
  }
  currentStage = stage;
  stageStartMs = now;
  progressMs = now;
  diagCrumb(0, stage);
  diagWatchdogFeed();
  if (!abnormalBoot)
    return;
  Preferences p;
  if (p.begin("hax_diag", false))
  {
    p.putString("abn_stage", stage);
    p.end();
  }
}

void diagFsReady()
{
  {
    Preferences p;
    if (p.begin("hax_diag", false))
    {
      bootCount = p.getUInt("boots", 0) + 1;
      p.putUInt("boots", bootCount);
      p.end();
    }
  }

  if (!rtcWasValid)
  {
    // power cut: the RTC buffer is gone -> put the saved history in front of what was logged since boot
    File f = LittleFS.open(DIAG_FILE, "r");
    if (f)
    {
      const size_t size = f.size();
      const size_t room = DIAG_BUF - DIAG_BUF / 4; // keep space for the new lines
      if (size > 0)
      {
        char *old = (char *)malloc(room);
        if (old)
        {
          if (size > room)
            f.seek(size - room);
          size_t n = f.read((uint8_t *)old, room);
          // start at a line boundary
          size_t start = 0;
          if (size > room)
          {
            while (start < n && old[start] != '\n')
              start++;
            if (start < n)
              start++;
          }
          char *cur = (char *)malloc(DIAG_BUF);
          if (cur)
          {
            portENTER_CRITICAL(&diagMux);
            size_t curLen = rtc.len;
            memcpy(cur, rtc.buf, curLen);
            portEXIT_CRITICAL(&diagMux);
            rtc.len = 0;
            appendRaw(old + start, n - start);
            static const char sep[] = "---- power was cut ----\n";
            appendRaw(sep, sizeof(sep) - 1);
            appendRaw(cur, curLen);
            free(cur);
          }
          free(old);
        }
      }
      f.close();
    }
  }

  {
    // an abnormal start that did not finish (power was cut while it hung)?
    Preferences p;
    if (p.begin("hax_diag", false))
    {
      if (p.isKey("abn_stage"))
      {
        const String st = p.getString("abn_stage", "");
        if (!rtcWasValid && st != "running")
          diagLogImportant("EARLIER START after '%s' did not finish - stuck at: %s (before that: %s)",
                           p.getString("abn_reason", "?").c_str(), st.c_str(), p.getString("abn_prev", "-").c_str());
        if (!abnormalBoot)
        {
          p.remove("abn_stage");
          p.remove("abn_reason");
          p.remove("abn_prev");
        }
      }
      p.end();
    }
  }
  diagLogImportant("START build %d, boot #%lu, reset reason: %s (hw %d), free heap %u B, flash API: %s",
                   (int)ROTATION_BUILD, (unsigned long)bootCount, resetReasonCode(), hwResetCode(),
                   (unsigned)ESP.getFreeHeap(), flashSpeedNote);
  if (guardText.length())
    diagLogImportant("%s", guardText.c_str());
  if (resetReason == ESP_RST_PANIC || resetReason == ESP_RST_TASK_WDT || resetReason == ESP_RST_INT_WDT)
    logCoreDumpSummary();
  if (stallText.length() && resetReason != ESP_RST_SW)
  {
    diagLogImportant("%s", stallText.c_str());
    diagLogImportant("%s", stallText2.c_str());
  }
  if (rtcWasValid)
  {
    char since[24] = "?";
    if (prevLastClock)
    {
      const uint32_t sec = prevLastClock & 0x1FFFF;
      snprintf(since, sizeof(since), "%02lu. %02lu:%02lu:%02lu", (unsigned long)(prevLastClock >> 17),
               (unsigned long)(sec / 3600), (unsigned long)(sec / 60 % 60), (unsigned long)(sec % 60));
    }
    diagLogImportant("before the reset: up %lu s, last loop pass %s; last activity: %s", (unsigned long)prevUptimeS, since,
            prevCrumbText.length() ? prevCrumbText.c_str() : "(other build - unknown)");
  }
  diagLog("setup took %lu s (slowest step: %s, %lu s)", (unsigned long)((millis() - setupStartMs) / 1000UL),
          slowestStage ? slowestStage : "-", (unsigned long)(slowestStageMs / 1000UL));
  lastHealthMs = millis();
  lastFlushMs = millis();
}

void diagFlushNow()
{
  char *copy = (char *)malloc(DIAG_BUF);
  if (!copy)
    return;
  portENTER_CRITICAL(&diagMux);
  const size_t n = rtc.len;
  memcpy(copy, rtc.buf, n);
  portEXIT_CRITICAL(&diagMux);
  File f = LittleFS.open(DIAG_FILE, "w");
  if (f)
  {
    f.write((const uint8_t *)copy, n);
    f.close();
  }
  free(copy);
  dirty = false;
  flushDueMs = 0;
  lastFlushMs = millis();
}

static void writeEvents()
{
  char buf[sizeof(evPending)];
  portENTER_CRITICAL(&diagMux);
  const size_t n = evLen;
  memcpy(buf, evPending, n);
  evLen = 0;
  portEXIT_CRITICAL(&diagMux);
  if (!n)
    return;
  File f = LittleFS.open(EVENTS_FILE, "a");
  if (!f)
    return;
  const size_t size = f.size();
  f.write((const uint8_t *)buf, n);
  f.close();
  if (size + n > EVENTS_MAX)
  {
    LittleFS.remove(EVENTS_OLD);
    LittleFS.rename(EVENTS_FILE, EVENTS_OLD);
  }
}

static uint32_t crcFlash(const esp_partition_t *part, bool &ok, uint32_t &ms)
{
  const uint32_t t0 = millis();
  uint8_t *buf = (uint8_t *)malloc(4096);
  ok = buf != nullptr;
  uint32_t h = 2166136261UL; // FNV-1a
  for (size_t off = 0; ok && off < FLASH_CHECK_BYTES && off < part->size; off += 4096)
  {
    if (esp_partition_read(part, off, buf, 4096) != ESP_OK)
      ok = false;
    else
      for (size_t i = 0; i < 4096; i++)
        h = (h ^ buf[i]) * 16777619UL;
  }
  free(buf);
  ms = millis() - t0;
  return h;
}

// Read the same 64 kB of the program again and compare: flash returning wrong data is logged directly.
static void checkFlash(uint32_t now)
{
  if (flashCrcSet && now - lastFlashCheckMs < FLASH_CHECK_EVERY_MS)
    return;
  lastFlashCheckMs = now;
  const esp_partition_t *part = esp_ota_get_running_partition();
  if (!part)
    return;
  bool ok;
  uint32_t ms;
  const uint32_t crc = crcFlash(part, ok, ms);
  if (!ok)
  {
    diagLogImportant("FLASH READ ERROR (esp_partition_read failed)");
    return;
  }
  if (!flashCrcSet)
  {
    flashCrc = crc;
    flashCrcSet = true;
    diagLog("flash check: reference %08lx (%u kB of the program, %lu ms)", (unsigned long)crc,
            (unsigned)(FLASH_CHECK_BYTES / 1024), (unsigned long)ms);
    return;
  }
  flashChecks++;
  if (crc != flashCrc)
  {
    flashMismatches++;
    bool ok2;
    uint32_t ms2;
    const uint32_t again = crcFlash(part, ok2, ms2);
    diagLogImportant("FLASH READ MISMATCH #%lu: %08lx instead of %08lx, read again: %08lx (%s), %lu ms",
                     (unsigned long)flashMismatches, (unsigned long)crc, (unsigned long)flashCrc, (unsigned long)again,
                     again == flashCrc ? "OK again - transient" : "still wrong", (unsigned long)ms);
  }
}

void diagLoop()
{
  const uint32_t now = millis();
  checkFlash(now);
  {
    static uint32_t lastEvMs = 0;
    if (evLen && now - lastEvMs >= 5000UL)
    {
      lastEvMs = now;
      writeEvents();
    }
  }
  progressMs = now;
  rwdtFeed();
  static uint32_t lastClockMs = 0;
  if (now - lastClockMs >= 1000 && uclock.getYear() >= 2020)
  {
    lastClockMs = now;
    rtc.loopTicks = rtcTicks();
    rtc.lastClock = ((uint32_t)uclock.getDay() << 17) |
                    (uint32_t)(uclock.getHour24() * 3600UL + uclock.getMinute() * 60UL + uclock.getSecond());
  }
  if (now - lastHealthMs >= HEALTH_EVERY_MS)
  {
    lastHealthMs = now;
    diagLog("health: up %lu min, heap %u B (min %u, block %u), Wi-Fi %s %d dBm, stack reserve loop %u fetch %u "
            "guard %u events %u tiT %u sys_evt %u B",
            (unsigned long)(now / 60000UL), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
            (unsigned)ESP.getMaxAllocHeap(), WiFi.isConnected() ? "OK" : "DOWN",
            WiFi.isConnected() ? (int)WiFi.RSSI() : 0, (unsigned)uxTaskGetStackHighWaterMark(NULL),
            fetchTaskHandle ? (unsigned)uxTaskGetStackHighWaterMark(fetchTaskHandle) : 0u,
            guardTaskHandle ? (unsigned)uxTaskGetStackHighWaterMark(guardTaskHandle) : 0u,
            stackFree("arduino_events"), stackFree("tiT"), stackFree("sys_evt"));
  }
  if (!dirty)
    return;
  if ((flushDueMs && (int32_t)(now - flushDueMs) >= 0) || now - lastFlushMs >= FLUSH_EVERY_MS)
    diagFlushNow();
}

void diagWifiConnected(const char *ip, int rssi)
{
  const float txDbm = WiFi.getTxPower() / 4.0f; // unit 0.25 dBm
  if (disconnectsSinceConnect > 1)
    diagLogImportant("Wi-Fi connected (%s, %d dBm, TX %.1f dBm) after %u failed attempts", ip, rssi, txDbm,
                     disconnectsSinceConnect);
  else
    diagLog("Wi-Fi connected (%s, %d dBm, TX %.1f dBm)", ip, rssi, txDbm);
  disconnectsSinceConnect = 0;
}

void diagWifiDisconnected(uint8_t reason)
{
  wifiDisconnects++;
  lastDisconnectReason = reason;
  // log the first disconnect, then only every 20th attempt (reconnect tries repeat this event)
  if (disconnectsSinceConnect == 0 || disconnectsSinceConnect % 20 == 0)
    diagLogImportant("Wi-Fi disconnected, reason code %u (attempt %u)", reason, disconnectsSinceConnect + 1);
  disconnectsSinceConnect++;
}

String diagEventsText()
{
  String s;
  for (const char *name : {EVENTS_OLD, EVENTS_FILE})
  {
    File f = LittleFS.open(name, "r");
    if (!f)
      continue;
    while (f.available())
    {
      char buf[512];
      const size_t n = f.read((uint8_t *)buf, sizeof(buf) - 1);
      if (!n)
        break;
      for (size_t i = 0; i < n; i++)
        if (!buf[i])
          buf[i] = '?';
      buf[n] = 0;
      s += buf;
    }
    f.close();
  }
  return s.length() ? s : String("(no events yet)\n");
}

String diagLogText()
{
  String s;
  char *copy = (char *)malloc(DIAG_BUF + 1);
  if (!copy)
    return "out of memory\n";
  portENTER_CRITICAL(&diagMux);
  const size_t n = rtc.len;
  memcpy(copy, rtc.buf, n);
  portEXIT_CRITICAL(&diagMux);
  for (size_t i = 0; i < n; i++)
    if (!copy[i])
      copy[i] = '?';
  copy[n] = 0;
  s = copy;
  free(copy);
  return s;
}

void diagClear()
{
  portENTER_CRITICAL(&diagMux);
  rtc.len = 0;
  portEXIT_CRITICAL(&diagMux);
  diagLogImportant("log cleared");
}

void diagStatus(JsonObject o)
{
  o["reset_reason"] = diagResetReason();
  o["reset_code"] = resetReasonCode();
  o["boots"] = bootCount;
  o["uptime_s"] = millis() / 1000UL;
  if (rtcWasValid)
    o["previous_uptime_s"] = prevUptimeS;
  if (prevCrumbText.length())
    o["previous_activity"] = prevCrumbText;
  o["heap_free"] = ESP.getFreeHeap();
  o["heap_min"] = ESP.getMinFreeHeap();
  o["heap_max_block"] = ESP.getMaxAllocHeap();
  o["wifi_connected"] = WiFi.isConnected();
  o["rssi"] = WiFi.isConnected() ? WiFi.RSSI() : 0;
  o["tx_power_dbm"] = WiFi.getTxPower() / 4.0f;
  o["wifi_disconnects"] = wifiDisconnects;
  o["last_disconnect_reason"] = lastDisconnectReason;
  o["watchdog_s"] = wdtMode ? WDT_TIMEOUT_S : 0;
  o["hw_watchdog"] = rwdtEnabledNow();
  o["guard_mode"] = guardModeShadow;
  o["guard_seen_s"] = (millis() - rtc.guardAliveMs) / 1000UL; // should be 0..2
  o["activity"] = rtc.crumb[0] ? rtc.crumb[0] : "-";
  o["fetch_activity"] = rtc.crumb[1] ? rtc.crumb[1] : "-";
  o["log_bytes"] = rtc.len;
  o["flash_checks"] = flashChecks;
  o["flash_mismatches"] = flashMismatches;
  size_t cdAddr, cdSize;
  o["coredump_bytes"] = diagCoreDumpInfo(cdAddr, cdSize) ? cdSize : 0;
  o["stack_free_loop"] = uxTaskGetStackHighWaterMark(NULL);
  if (fetchTaskHandle)
    o["stack_free_fetch"] = uxTaskGetStackHighWaterMark(fetchTaskHandle);
  if (guardTaskHandle)
    o["stack_free_guard"] = uxTaskGetStackHighWaterMark(guardTaskHandle);
  o["stack_free_events"] = stackFree("arduino_events");
  o["stack_free_tiT"] = stackFree("tiT");
  o["stack_free_sys_evt"] = stackFree("sys_evt");
}

void diagWatchdogStart()
{
  // setup() finished: watch loop() instead (the core feeds it before every loop() call)
  if (wdtMode == 1)
    esp_task_wdt_delete(NULL);
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  enableLoopWDT();
  progressMs = millis();
  wdtMode = 2;
  guardModeShadow = 2;
  rwdtStart(); // fed in diagLoop() every loop pass
  diagLog("watchdogs: task %lu s, loop guard %lu s, hw %s", (unsigned long)WDT_TIMEOUT_S,
          (unsigned long)(GUARD_LOOP_LIMIT_MS / 1000UL), rwdtEnabledNow() ? "on 180 s, then full reset after 30 s" : "OFF");
  diagBootStage("running");
}

void diagWatchdogPause()
{
  if (wdtMode == 1)
    esp_task_wdt_delete(NULL);
  else if (wdtMode == 2)
    disableLoopWDT();
  wdtMode = 0;
  guardModeShadow = 0;
  rwdtStop();
}

void diagWatchdogFeed()
{
  if (wdtMode)
  {
    progressMs = millis();
    esp_task_wdt_reset();
    rwdtFeed();
  }
}
