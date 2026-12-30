/*
 * Info rotation mode for the IPSTube: TIME -> WEATHER -> BTC.
 * See include/InfoRotation.h for the overview.
 */

#include "InfoRotation.h"

#ifdef INFO_ROTATION

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <math.h>
#include <vector>
#include <LittleFS.h>
#include "TFTs.h"
#include "Backlights.h"
#include "Clock.h"
#include "StoredConfig.h"
#include "SetupPortal.h"
#include "DiagLog.h"
#include "NetLock.h"
#include <esp_spi_flash.h>

extern TFTs tfts;
extern StoredConfig stored_config;
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
bool isNightTime(uint8_t current_hour); // main.cpp
void dimmingSettingsChanged();          // main.cpp: applies the night LED level
#endif
extern char UniqueDeviceName[32];

InfoRotation infoRotation;

//----------------------------------------------------------------------------
// Settings (NVS namespace "hax_rot")
//----------------------------------------------------------------------------

#define ROT_NAMESPACE "hax_rot"
#ifndef ROTATION_BUILD
#define ROTATION_BUILD 0 // set by the CI workflow (-D ROTATION_BUILD=<run number>), compared by the app
#endif
#define ROT_MIN_SECONDS 3
#define ROT_MAX_SECONDS 600
#define WEATHER_REFRESH_MS (10UL * 60UL * 1000UL) // 10 minutes
#define BTC_REFRESH_MS (5UL * 60UL * 1000UL)      // 5 minutes (the clock pauses ~1-3 s for each download)
#define RETRY_MS (30UL * 1000UL)                  // after a failed request
#define DATA_MAX_AGE_MS (60UL * 60UL * 1000UL)    // older data is not shown

struct RotationSettings
{
  bool enabled = true;
  uint16_t seconds = 10;   // how long the time screen is shown (before build 13: every screen)
  uint16_t secWeather = 10; // how long the weather screen is shown
  uint16_t secBtc = 10;     // how long the BTC screen is shown
  bool showWeather = true; // the time screen is always part of the rotation
  bool showBtc = true;
  float lat = 50.0755f; // Praha
  float lon = 14.4378f;
  char city[48] = "Praha";
  uint8_t weatherFace = 255; // clock face for the weather screen digits+symbols (255 = not set yet -> default)
  uint8_t btcFace = 255;     // clock face for the BTC screen digits+symbols
  bool hideSeconds = false; // time screen: HH : MM + weather icon instead of HH MM SS
  bool whiteColon = false;  // always use the plain white colon instead of the clock face colon images
  char pin[16] = "";        // optional PIN for firmware updates (empty = no PIN)
  uint32_t ledRgb = Backlights::NO_CUSTOM_COLOR; // LED color from the app's color picker (0xRRGGBB), or the hue colors
  // Night dimming times (on/off and the night brightness levels live in hax, shared with Home Assistant)
  uint8_t nightMode = 0;        // 0 = fixed times, 1 = from sunset
  uint16_t nightStart = 22 * 60; // fixed start, minutes after midnight
  uint16_t nightEnd = 7 * 60;    // fixed end (also the "not before" time of morning mode 2)
  int16_t sunsetOffset = 30;     // minutes after sunset (negative = before)
  uint8_t morningMode = 2;       // 0 = fixed end, 1 = sunrise, 2 = sunrise but not before nightEnd
  int16_t sunriseOffset = 0;     // minutes after sunrise
};

// hax night hours seen at load / last sync: a change from Home Assistant is taken over as fixed times
static uint8_t seenHaxStart = 255, seenHaxEnd = 255;

struct WeatherData
{
  bool valid = false;
  float temperature = 0; // °C
  int humidity = 0;      // %
  float precipitation = 0; // mm (current hour)
  int code = 0;          // WMO weather code
  bool isDay = true;
  uint32_t fetchedMs = 0;
  uint32_t version = 0;
};

struct BtcData
{
  bool valid = false;
  double usd = 0;
  uint32_t fetchedMs = 0;
  uint32_t version = 0;
};

static RotationSettings settings;
static WeatherData weather;
static BtcData btc;
static portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool weatherRefreshRequested = true;
static volatile bool btcRefreshRequested = true;
static volatile int8_t faceRequested = 0;
// Last fetch errors. Written by the fetch task (core 0), read by the web server (core 1):
// fixed buffers copied under dataMux - an Arduino String here was a data race that could corrupt the heap.
static char lastWeatherError[48] = "";
static char lastBtcError[48] = "";

static void setFetchError(char *dst, const char *msg)
{
  portENTER_CRITICAL(&dataMux);
  strlcpy(dst, msg, sizeof(lastWeatherError));
  portEXIT_CRITICAL(&dataMux);
}

// copy for the reader (web server / log)
static void getFetchError(const char *src, char *out, size_t size)
{
  portENTER_CRITICAL(&dataMux);
  strlcpy(out, src, size);
  portEXIT_CRITICAL(&dataMux);
}

static WebServer server(80);

static void loadSettings()
{
  Preferences p;
  if (!p.begin(ROT_NAMESPACE, true))
    return; // nothing stored yet -> defaults
  settings.enabled = p.getBool("en", settings.enabled);
  settings.seconds = constrain(p.getUShort("sec", settings.seconds), ROT_MIN_SECONDS, ROT_MAX_SECONDS);
  settings.secWeather = constrain(p.getUShort("secw", settings.seconds), ROT_MIN_SECONDS, ROT_MAX_SECONDS);
  settings.secBtc = constrain(p.getUShort("secb", settings.seconds), ROT_MIN_SECONDS, ROT_MAX_SECONDS);
  settings.showWeather = p.getBool("wx", settings.showWeather);
  settings.showBtc = p.getBool("btc", settings.showBtc);
  settings.lat = p.getFloat("lat", settings.lat);
  settings.lon = p.getFloat("lon", settings.lon);
  if (p.isKey("city"))
    p.getString("city", settings.city, sizeof(settings.city));
  const uint8_t oldInfoFace = p.getUChar("iface", 255); // before build 11 one face for both screens
  settings.weatherFace = p.getUChar("wface", oldInfoFace);
  settings.btcFace = p.getUChar("bface", oldInfoFace);
  settings.hideSeconds = p.getBool("nosec", settings.hideSeconds);
  settings.whiteColon = p.getBool("wcol", settings.whiteColon);
  settings.ledRgb = p.getULong("lrgb", settings.ledRgb);
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  settings.nightStart = hax.night_start_hour * 60; // defaults: the hours known so far
  settings.nightEnd = hax.day_start_hour * 60;
#endif
  settings.nightMode = p.getUChar("nmode", settings.nightMode) ? 1 : 0;
  settings.nightStart = p.getUShort("nstart", settings.nightStart) % 1440;
  settings.nightEnd = p.getUShort("nend", settings.nightEnd) % 1440;
  settings.sunsetOffset = constrain(p.getShort("soff", settings.sunsetOffset), -180, 240);
  settings.morningMode = p.getUChar("mmode", settings.morningMode);
  if (settings.morningMode > 2)
    settings.morningMode = 2;
  settings.sunriseOffset = constrain(p.getShort("roff", settings.sunriseOffset), -180, 240);
  if (p.isKey("pin"))
    p.getString("pin", settings.pin, sizeof(settings.pin));
  p.end();
}

static void saveSettings()
{
  Preferences p;
  if (!p.begin(ROT_NAMESPACE, false))
  {
    Serial.println("Rotation: could not open settings storage, NOT saved!");
    return;
  }
  p.putBool("en", settings.enabled);
  p.putUShort("sec", settings.seconds);
  p.putUShort("secw", settings.secWeather);
  p.putUShort("secb", settings.secBtc);
  p.putBool("wx", settings.showWeather);
  p.putBool("btc", settings.showBtc);
  p.putFloat("lat", settings.lat);
  p.putFloat("lon", settings.lon);
  p.putString("city", settings.city);
  p.putUChar("wface", settings.weatherFace);
  p.putUChar("bface", settings.btcFace);
  p.putBool("nosec", settings.hideSeconds);
  p.putBool("wcol", settings.whiteColon);
  p.putULong("lrgb", settings.ledRgb);
  p.putUChar("nmode", settings.nightMode);
  p.putUShort("nstart", settings.nightStart);
  p.putUShort("nend", settings.nightEnd);
  p.putShort("soff", settings.sunsetOffset);
  p.putUChar("mmode", settings.morningMode);
  p.putShort("roff", settings.sunriseOffset);
  p.putString("pin", settings.pin);
  p.end();
  Serial.println("Rotation: settings saved.");
}

//----------------------------------------------------------------------------
// Data fetching (background task on core 0)
//----------------------------------------------------------------------------

static bool httpsGetUnlocked(const String &url, String &body, String &error);

// The whole request runs under the network lock (DNS + connect + transfer): see NetLock.h.
static bool httpsGet(const String &url, String &body, String &error)
{
  if (!netLockTake(20000))
  {
    error = "network busy";
    return false;
  }
  const bool ok = httpsGetUnlocked(url, body, error);
  netLockGive();
  return ok;
}

static bool httpsGetUnlocked(const String &url, String &body, String &error)
{
  // a TLS handshake needs ~40 kB of contiguous heap; do not even try when it is not there
  if (ESP.getMaxAllocHeap() < 40000)
  {
    error = "low memory (" + String(ESP.getMaxAllocHeap()) + " B block)";
    return false;
  }
  WiFiClientSecure client;
  client.setInsecure(); // public, read-only data; no certificate bundle on the clock
  HTTPClient http;
  // short limits: the download blocks the main loop (worst case ~10 s instead of minutes)
  client.setHandshakeTimeout(5); // seconds (default 120)
  http.setConnectTimeout(5000);
  http.setTimeout(5000);
  http.setReuse(false);
  if (!http.begin(client, url))
  {
    error = "begin failed";
    return false;
  }
  http.addHeader("User-Agent", "EleksTubeHAX-IPSTube");
  const int code = http.GET();
  if (code != 200)
  {
    error = "HTTP " + String(code);
    http.end();
    return false;
  }
  const int size = http.getSize(); // -1 = unknown (chunked)
  if (size > 16384)
  {
    error = "response too big (" + String(size) + " B)";
    http.end();
    client.stop();
    return false;
  }
  body = http.getString();
  http.end();
  client.stop();
  return true;
}

static void fetchWeather()
{
  float lat, lon;
  portENTER_CRITICAL(&dataMux);
  lat = settings.lat;
  lon = settings.lon;
  portEXIT_CRITICAL(&dataMux);

  const String url = "https://api.open-meteo.com/v1/forecast?latitude=" + String(lat, 4) +
                     "&longitude=" + String(lon, 4) +
                     "&current=temperature_2m,relative_humidity_2m,precipitation,weather_code,is_day";
  String body, error;
  if (!httpsGet(url, body, error))
  {
    setFetchError(lastWeatherError, error.c_str());
    Serial.printf("Rotation: weather fetch failed (%s)\n", error.c_str());
    return;
  }
  JsonDocument doc;
  if (deserializeJson(doc, body))
  {
    setFetchError(lastWeatherError, "bad JSON");
    return;
  }
  JsonObject cur = doc["current"];
  if (cur.isNull() || cur["temperature_2m"].isNull())
  {
    setFetchError(lastWeatherError, "no current data");
    return;
  }
  // read the JSON first, keep the critical section short (no library calls with interrupts disabled)
  const float temp = cur["temperature_2m"].as<float>();
  const int hum = cur["relative_humidity_2m"] | 0;
  const float prec = cur["precipitation"] | 0.0f;
  const int code = cur["weather_code"] | 0;
  const bool day = (cur["is_day"] | 1) != 0;
  portENTER_CRITICAL(&dataMux);
  weather.temperature = temp;
  weather.humidity = hum;
  weather.precipitation = prec;
  weather.code = code;
  weather.isDay = day;
  weather.valid = true;
  weather.fetchedMs = millis();
  weather.version++;
  portEXIT_CRITICAL(&dataMux);
  setFetchError(lastWeatherError, "");
  Serial.printf("Rotation: weather %.1f C, %d %%, %.1f mm, code %d\n",
                weather.temperature, weather.humidity, weather.precipitation, weather.code);
}

static void fetchBtc()
{
  String body, error;
  if (!httpsGet("https://api.coinbase.com/v2/prices/BTC-USD/spot", body, error))
  {
    setFetchError(lastBtcError, error.c_str());
    Serial.printf("Rotation: BTC fetch failed (%s)\n", error.c_str());
    return;
  }
  JsonDocument doc;
  if (deserializeJson(doc, body))
  {
    setFetchError(lastBtcError, "bad JSON");
    return;
  }
  const char *amount = doc["data"]["amount"];
  if (amount == nullptr)
  {
    setFetchError(lastBtcError, "no amount");
    return;
  }
  const double usd = atof(amount);
  if (usd <= 0)
  {
    setFetchError(lastBtcError, "invalid amount");
    return;
  }
  portENTER_CRITICAL(&dataMux);
  btc.usd = usd;
  btc.valid = true;
  btc.fetchedMs = millis();
  btc.version++;
  portEXIT_CRITICAL(&dataMux);
  setFetchError(lastBtcError, "");
  Serial.printf("Rotation: BTC %.0f USD\n", usd);
}

// Downloads run in the main loop, strictly one thing at a time (serial, never in parallel with drawing).
// Every crash with a known activity (15.-22.12.) happened while the old download task on the other core
// was fetching BTC over HTTPS and the main loop read clock face images from LittleFS.
static uint32_t lastWeatherTry = 0, lastBtcTry = 0;
static bool weatherTried = false, btcTried = false;
static String loggedWeatherError = "~", loggedBtcError = "~"; // log only changes (first result too)

// At most one download per call; true when something was downloaded.
static bool fetchOne()
{
  if (WiFi.status() != WL_CONNECTED || !settings.enabled)
    return false;
  const uint32_t now = millis();
  if (settings.showWeather)
  {
    const uint32_t wait = weather.valid ? WEATHER_REFRESH_MS : RETRY_MS;
    if (weatherRefreshRequested || !weatherTried || now - lastWeatherTry > wait)
    {
      weatherRefreshRequested = false;
      weatherTried = true;
      lastWeatherTry = now;
      diagCrumb(0, "weather download");
      fetchWeather();
      diagCrumb(0, "rotation");
      char err[48];
      getFetchError(lastWeatherError, err, sizeof(err));
      if (loggedWeatherError != err)
      {
        if (err[0])
          diagLogImportant("weather: ERROR %s", err);
        else
          diagLog("weather: OK (%.1f C)", weather.temperature);
        loggedWeatherError = err;
      }
      return true;
    }
  }
  if (settings.showBtc)
  {
    const uint32_t wait = btc.valid ? BTC_REFRESH_MS : RETRY_MS;
    if (btcRefreshRequested || !btcTried || now - lastBtcTry > wait)
    {
      btcRefreshRequested = false;
      btcTried = true;
      lastBtcTry = now;
      diagCrumb(0, "BTC download");
      fetchBtc();
      diagCrumb(0, "rotation");
      char err[48];
      getFetchError(lastBtcError, err, sizeof(err));
      if (loggedBtcError != err)
      {
        if (err[0])
          diagLogImportant("BTC: ERROR %s", err);
        else
          diagLog("BTC: OK (%.0f USD)", btc.usd);
        loggedBtcError = err;
      }
      return true;
    }
  }
  return false;
}

//----------------------------------------------------------------------------
// Drawing helpers
//----------------------------------------------------------------------------

// Display position from the left (0 = D1 ... 5 = D6) -> digit index used by the TFT/ChipSelect code.
static const uint8_t POS[NUM_DIGITS] = {HOURS_TENS, HOURS_ONES, MINUTES_TENS, MINUTES_ONES, SECONDS_TENS, SECONDS_ONES};

#define COL_TEXT TFT_WHITE
#define COL_ICON TFT_CYAN
#define COL_SUN TFT_YELLOW
#define COL_RAIN 0x3D9F // light blue
#define COL_BTC 0xFD20  // orange

static const int CX = TFT_WIDTH / 2;

// Select one display and clear it; must be followed by endDraw().
static void beginDraw(uint8_t pos)
{
  tfts.chip_select.setDigit(POS[pos]);
  tfts.fillScreen(TFT_BLACK);
}

static void endDraw()
{
#ifdef CS_DIRECT_GPIO
  tfts.chip_select.update();
#endif
  // restore the defaults the menu code relies on
  tfts.setTextSize(1);
  tfts.setTextDatum(TL_DATUM);
  tfts.setFreeFont(NULL);
}

// Draw a clock face digit (same images as the time) at display position pos.
static void drawFaceDigit(uint8_t pos, uint8_t value)
{
  tfts.setDigit(POS[pos], value, TFTs::force);
}

// Symbol image belonging to the current clock face, e.g. "/8dol.bmp" for face 8.
// Returns false if the face has no such image -> the caller draws a generic symbol.
static bool drawFaceSymbol(uint8_t pos, const char *name)
{
  char path[24];
  snprintf(path, sizeof(path), "/%u%s.bmp", (unsigned)tfts.current_graphic, name);
  if (!LittleFS.exists(path))
    return false;
  tfts.chip_select.setDigit(POS[pos]);
  const bool ok = tfts.DrawImageFile(path);
  endDraw();
  return ok;
}

static void drawBigText(const char *text, uint16_t color, uint8_t size, int y = TFT_HEIGHT / 2)
{
  tfts.setFreeFont(&FreeSansBold24pt7b);
  tfts.setTextSize(size);
  tfts.setTextDatum(MC_DATUM);
  tfts.setTextColor(color);
  tfts.drawString(text, CX, y);
}

// Cloud outline (like the original weather screen): outer shape in color, inner shape black.
static void cloudShape(int cx, int cy, int grow, uint16_t color)
{
  tfts.fillCircle(cx - 20, cy + 6, 16 + grow, color);
  tfts.fillCircle(cx + 2, cy - 8, 22 + grow, color);
  tfts.fillCircle(cx + 24, cy + 6, 15 + grow, color);
  tfts.fillRoundRect(cx - 36 - grow, cy + 4 - grow, 76 + 2 * grow, 18 + 2 * grow, 9, color);
}

static void drawCloud(int cx, int cy, uint16_t color)
{
  cloudShape(cx, cy, 4, color);
  cloudShape(cx, cy, 0, TFT_BLACK);
}

static void drawSun(int cx, int cy, int r)
{
  for (int i = 0; i < 8; i++)
  {
    const float a = i * PI / 4;
    tfts.drawWideLine(cx + cosf(a) * (r + 8), cy + sinf(a) * (r + 8),
                      cx + cosf(a) * (r + 20), cy + sinf(a) * (r + 20), 5, COL_SUN, TFT_BLACK);
  }
  tfts.fillCircle(cx, cy, r, COL_SUN);
}

static void drawMoon(int cx, int cy, int r)
{
  tfts.fillCircle(cx, cy, r, COL_SUN);
  tfts.fillCircle(cx + r / 2, cy - r / 3, r - 2, TFT_BLACK);
}

static void drawDrop(int cx, int cy, int r, uint16_t color)
{
  tfts.fillCircle(cx, cy + r / 2, r, color);
  tfts.fillTriangle(cx - r + 1, cy + r / 2 - 4, cx + r - 1, cy + r / 2 - 4, cx, cy - r - r / 2, color);
}

static void drawRainLines(int cx, int cy, uint16_t color)
{
  for (int i = -1; i <= 1; i++)
    tfts.drawWideLine(cx + i * 22 + 6, cy, cx + i * 22 - 4, cy + 22, 5, color, TFT_BLACK);
}

static void drawSnowFlakes(int cx, int cy)
{
  for (int i = -1; i <= 1; i++)
  {
    const int x = cx + i * 24, y = cy + 10 + (i == 0 ? 10 : 0);
    tfts.drawWideLine(x - 7, y, x + 7, y, 3, COL_TEXT, TFT_BLACK);
    tfts.drawWideLine(x - 4, y - 6, x + 4, y + 6, 3, COL_TEXT, TFT_BLACK);
    tfts.drawWideLine(x - 4, y + 6, x + 4, y - 6, 3, COL_TEXT, TFT_BLACK);
  }
}

static void drawLightning(int cx, int cy)
{
  tfts.fillTriangle(cx + 4, cy, cx - 12, cy + 26, cx + 2, cy + 24, COL_SUN);
  tfts.fillTriangle(cx + 2, cy + 18, cx + 14, cy + 18, cx - 6, cy + 46, COL_SUN);
}

// WMO weather code -> icon, centred at (cx, cy).
static void drawWeatherIcon(int code, bool isDay, int cx, int cy)
{
  if (code == 0) // clear sky
  {
    if (isDay)
      drawSun(cx, cy, 26);
    else
      drawMoon(cx, cy, 30);
  }
  else if (code <= 2) // mainly clear / partly cloudy
  {
    if (isDay)
      drawSun(cx + 18, cy - 22, 16);
    else
      drawMoon(cx + 20, cy - 24, 18);
    drawCloud(cx - 4, cy + 10, COL_ICON);
  }
  else if (code == 3) // overcast
  {
    drawCloud(cx, cy, COL_ICON);
  }
  else if (code == 45 || code == 48) // fog
  {
    for (int i = 0; i < 4; i++)
      tfts.fillRoundRect(cx - 40 + (i % 2) * 8, cy - 30 + i * 18, 72, 9, 4, COL_ICON);
  }
  else if ((code >= 71 && code <= 77) || code == 85 || code == 86) // snow
  {
    drawCloud(cx, cy - 18, COL_ICON);
    drawSnowFlakes(cx, cy + 22);
  }
  else if (code >= 95) // thunderstorm
  {
    drawCloud(cx, cy - 18, COL_ICON);
    drawLightning(cx, cy + 14);
  }
  else // drizzle, rain, showers (51-67, 80-82)
  {
    drawCloud(cx, cy - 18, COL_ICON);
    drawRainLines(cx, cy + 22, COL_RAIN);
  }
}

static void drawMinus(int y, int w, int h)
{
  tfts.fillRoundRect(CX - w / 2, y - h / 2, w, h, h / 3, COL_TEXT);
}

//----------------------------------------------------------------------------
// Night dimming: fixed times or by the sun at the weather location
//----------------------------------------------------------------------------

// Sunrise/sunset in local minutes after midnight for today (NOAA approximation, about +-2 min).
// Returns false in polar day/night (no sunrise or sunset today).
static bool sunTimesToday(int &sunrise, int &sunset)
{
  static const uint16_t cum[] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};
  const uint16_t y = uclock.getYear();
  const uint8_t m = uclock.getMonth(), d = uclock.getDay();
  if (y < 2020 || m < 1 || m > 12)
    return false; // time not set yet
  int n = cum[m - 1] + d;
  if (m > 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0))
    n++;
  const float lat = settings.lat * DEG_TO_RAD, lon = settings.lon;
  const float g = 2.0f * PI / 365.0f * (n - 1);
  const float eqtime = 229.18f * (0.000075f + 0.001868f * cosf(g) - 0.032077f * sinf(g) -
                                  0.014615f * cosf(2 * g) - 0.040849f * sinf(2 * g));
  const float decl = 0.006918f - 0.399912f * cosf(g) + 0.070257f * sinf(g) - 0.006758f * cosf(2 * g) +
                     0.000907f * sinf(2 * g) - 0.002697f * cosf(3 * g) + 0.00148f * sinf(3 * g);
  const float c = cosf(90.833f * DEG_TO_RAD) / (cosf(lat) * cosf(decl)) - tanf(lat) * tanf(decl);
  if (c < -1.0f || c > 1.0f)
    return false;
  const float ha = acosf(c) * RAD_TO_DEG;
  const int tz = (int)(uclock.getTimeZoneOffset() / 60); // local offset incl. DST, minutes
  sunrise = (int)lroundf(720.0f - 4.0f * (lon + ha) - eqtime) + tz;
  sunset = (int)lroundf(720.0f - 4.0f * (lon - ha) - eqtime) + tz;
  sunrise = ((sunrise % 1440) + 1440) % 1440;
  sunset = ((sunset % 1440) + 1440) % 1440;
  return true;
}

static int wrapMin(int v) { return ((v % 1440) + 1440) % 1440; }

// Today's night window [start, end) in local minutes after midnight.
static void nightWindowToday(int &start, int &end, int &sunrise, int &sunset, bool &sunOk)
{
  sunOk = sunTimesToday(sunrise, sunset);
  if (!sunOk)
    sunrise = sunset = -1;
  start = settings.nightStart;
  end = settings.nightEnd;
  if (settings.nightMode == 1 && sunOk)
  {
    start = wrapMin(sunset + settings.sunsetOffset);
    if (settings.morningMode == 1)
      end = wrapMin(sunrise + settings.sunriseOffset);
    else if (settings.morningMode == 2)
      end = max(wrapMin(sunrise + settings.sunriseOffset), (int)settings.nightEnd);
  }
}

static void syncNightHoursToHax()
{
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  hax.night_start_hour = settings.nightStart / 60;
  hax.day_start_hour = settings.nightEnd / 60;
  seenHaxStart = hax.night_start_hour;
  seenHaxEnd = hax.day_start_hour;
  hax.markDirty();
#endif
}

bool InfoRotation::isNightNow()
{
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  if (!hax.night_enabled)
    return false;
#endif
  int start, end, sunrise, sunset;
  bool sunOk;
  nightWindowToday(start, end, sunrise, sunset, sunOk);
  if (start == end)
    return false;
  const int now = uclock.getHour24() * 60 + uclock.getMinute();
  if (start > end) // across midnight
    return now >= start || now < end;
  return now >= start && now < end;
}

//----------------------------------------------------------------------------
// Screens
//----------------------------------------------------------------------------

// True if clock face f has the BTC/weather symbol images (e.g. /3dol.bmp).
static bool faceHasSymbols(uint8_t f)
{
  char path[16];
  snprintf(path, sizeof(path), "/%udol.bmp", (unsigned)f);
  return LittleFS.exists(path);
}

// Default style for the info screens: "Neon" if present, else the first face with symbols, else 0.
static uint8_t defaultInfoFace()
{
  for (uint8_t i = 1; i <= tfts.NumberOfClockFaces; i++)
    if (tfts.clockFaceToName(i) == "Neon" && faceHasSymbols(i))
      return i;
  for (uint8_t i = 1; i <= tfts.NumberOfClockFaces; i++)
    if (faceHasSymbols(i))
      return i;
  return 0;
}

// Clock face for an info screen: the chosen one if it has symbols, otherwise the default.
// Faces installed from the online library (digits only) are never used here.
static uint8_t infoFaceToUse(uint8_t f)
{
  if (f >= 1 && f <= tfts.NumberOfClockFaces && faceHasSymbols(f))
    return f;
  const uint8_t d = defaultInfoFace();
  return d ? d : tfts.current_graphic;
}

static bool validInfoFace(long f) { return f >= 1 && f <= tfts.NumberOfClockFaces && faceHasSymbols((uint8_t)f); }

// Temporarily switches tfts.current_graphic so clock face digits/symbols come from the info screen's face.
struct FaceSwitch
{
  uint8_t saved;
  explicit FaceSwitch(uint8_t face) : saved(tfts.current_graphic) { tfts.current_graphic = infoFaceToUse(face); }
  ~FaceSwitch() { tfts.current_graphic = saved; }
};

void InfoRotation::drawWeather()
{
  diagCrumb(0, "draw weather");
  FaceSwitch faceSwitch(settings.weatherFace);
  WeatherData w;
  portENTER_CRITICAL(&dataMux);
  w = weather;
  portEXIT_CRITICAL(&dataMux);
  drawnWeatherVersion = w.version;

  // D1: weather icon
  beginDraw(0);
  drawWeatherIcon(w.code, w.isDay, CX, 110);
  endDraw();

  // D2-D3: temperature, whole degrees, clock face digits
  int t = (int)lroundf(w.temperature);
  t = constrain(t, -99, 99);
  const int a = abs(t);
  if (a >= 10)
  {
    drawFaceDigit(1, a / 10);
    if (t < 0)
    { // small minus in front of the tens digit (-12 -> "-1" "2")
      tfts.chip_select.setDigit(POS[1]);
      tfts.fillRoundRect(0, 110, 34, 18, 6, TFT_BLACK);
      tfts.fillRoundRect(3, 113, 28, 12, 5, COL_TEXT);
      endDraw();
    }
  }
  else if (t < 0)
  { // big minus on its own display (-5 -> "-" "5")
    if (!drawFaceSymbol(1, "min"))
    {
      beginDraw(1);
      drawMinus(TFT_HEIGHT / 2, 80, 20);
      endDraw();
    }
  }
  else
  {
    drawFaceDigit(1, TFTs::blanked);
  }
  drawFaceDigit(2, a % 10);

  // D4: °C
  if (!drawFaceSymbol(3, "degc"))
  {
    beginDraw(3);
    tfts.fillCircle(28, 78, 15, COL_TEXT);
    tfts.fillCircle(28, 78, 9, TFT_BLACK);
    drawBigText("C", COL_TEXT, 3, 128);
    endDraw();
  }

  // D5: humidity icon + value
  beginDraw(4);
  drawDrop(CX, 70, 26, COL_ICON);
  char buf[16];
  snprintf(buf, sizeof(buf), "%d%%", constrain(w.humidity, 0, 100));
  drawBigText(buf, COL_TEXT, 1, 175);
  endDraw();

  // D6: precipitation icon + value in mm
  beginDraw(5);
  drawCloud(CX, 50, COL_ICON);
  drawRainLines(CX, 88, COL_RAIN);
  if (w.precipitation < 10.0f)
    snprintf(buf, sizeof(buf), "%.1f", w.precipitation);
  else
    snprintf(buf, sizeof(buf), "%d", (int)lroundf(w.precipitation));
  drawBigText(buf, COL_TEXT, 1, 160);
  tfts.setFreeFont(&FreeSansBold18pt7b);
  tfts.setTextSize(1);
  tfts.setTextDatum(MC_DATUM);
  tfts.drawString("mm", CX, 205);
  endDraw();
}

void InfoRotation::drawBtc()
{
  diagCrumb(0, "draw BTC");
  FaceSwitch faceSwitch(settings.btcFace);
  BtcData b;
  portENTER_CRITICAL(&dataMux);
  b = btc;
  portEXIT_CRITICAL(&dataMux);
  drawnBtcVersion = b.version;

  // thousands of USD with one decimal: 59480 -> 59.5K, max 999.9K
  long tenths = lround(b.usd / 100.0);
  tenths = constrain(tenths, 0L, 9999L);
  const int whole = tenths / 10;
  const int decimal = tenths % 10;

  // D1: hundreds digit, or "$" when the price is below 100K
  if (whole >= 100)
    drawFaceDigit(0, whole / 100);
  else if (!drawFaceSymbol(0, "dol"))
  {
    beginDraw(0);
    drawBigText("$", COL_BTC, 3);
    endDraw();
  }
  // D2: tens (blank if below 10K)
  if (whole >= 10)
    drawFaceDigit(1, (whole / 10) % 10);
  else
    drawFaceDigit(1, TFTs::blanked);
  // D3: ones
  drawFaceDigit(2, whole % 10);
  // D4: decimal point
  if (!drawFaceSymbol(3, "dot"))
  {
    beginDraw(3);
    tfts.fillCircle(CX, 195, 17, COL_TEXT);
    endDraw();
  }
  // D5: tenths
  drawFaceDigit(4, decimal);
  // D6: "K"
  if (!drawFaceSymbol(5, "k"))
  {
    beginDraw(5);
    drawBigText("K", COL_BTC, 3);
    endDraw();
  }
}

//----------------------------------------------------------------------------
// Time without seconds: D1-D2 hours, D3 blinking colon, D4-D5 minutes, D6 weather icon
//----------------------------------------------------------------------------

static void drawColon(bool on)
{
  // per-face images /<face>col.bmp (on) and /<face>col0.bmp (off); white dots if missing or chosen
  if (!settings.whiteColon && drawFaceSymbol(2, on ? "col" : "col0"))
    return;
  beginDraw(2);
  if (on)
  {
    tfts.fillCircle(CX, 88, 13, COL_TEXT);
    tfts.fillCircle(CX, 152, 13, COL_TEXT);
  }
  endDraw();
}

void InfoRotation::drawTimeNoSeconds(bool force)
{
  const TFTs::show_t show = force ? TFTs::force : TFTs::yes;
  tfts.setDigit(POS[0], uclock.getHoursTens(), show);
  tfts.setDigit(POS[1], uclock.getHoursOnes(), show);
  tfts.setDigit(POS[3], uclock.getMinutesTens(), show);
  tfts.setDigit(POS[4], uclock.getMinutesOnes(), show);

  const int8_t sec = uclock.getSecond();
  if (force || sec != colonSecond)
  {
    colonSecond = sec;
    const bool on = (sec % 2) == 0; // 1 s on, 1 s off
    if (force || on != colonOn)
    {
      colonOn = on;
      drawColon(on);
    }
  }

  if (force || weather.version != timeIconVersion)
  {
    timeIconVersion = weather.version;
    WeatherData w;
    portENTER_CRITICAL(&dataMux);
    w = weather;
    portEXIT_CRITICAL(&dataMux);
    beginDraw(5);
    if (w.valid && (millis() - w.fetchedMs) < DATA_MAX_AGE_MS)
      drawWeatherIcon(w.code, w.isDay, CX, 120);
    endDraw();
  }
}

bool InfoRotation::drawsTime() const
{
  return current == SCREEN_TIME && settings.hideSeconds && lastMenuIdle && lastDisplaysOn;
}

//----------------------------------------------------------------------------
// Rotation state machine
//----------------------------------------------------------------------------

static bool weatherShowable()
{
  return settings.showWeather && weather.valid && (millis() - weather.fetchedMs) < DATA_MAX_AGE_MS;
}

static bool btcShowable()
{
  return settings.showBtc && btc.valid && (millis() - btc.fetchedMs) < DATA_MAX_AGE_MS;
}

InfoRotation::Screen InfoRotation::nextScreen() const
{
  for (uint8_t i = 1; i <= SCREEN_COUNT; i++)
  {
    const Screen s = (Screen)((current + i) % SCREEN_COUNT);
    if (s == SCREEN_TIME)
      return s;
    if (s == SCREEN_WEATHER && weatherShowable())
      return s;
    if (s == SCREEN_BTC && btcShowable())
      return s;
  }
  return SCREEN_TIME;
}

void InfoRotation::showScreen(Screen s)
{
  current = s;
  screenStartMs = millis();
  if (s == SCREEN_TIME)
    timeRedrawPending = true;
  else if (s == SCREEN_WEATHER)
    drawWeather();
  else
    drawBtc();
}

int8_t InfoRotation::takeFaceRequest()
{
  const int8_t f = faceRequested;
  faceRequested = 0;
  return f;
}

void InfoRotation::redraw()
{
  if (current == SCREEN_TIME)
    timeRedrawPending = true;
  else if (current == SCREEN_WEATHER)
    drawWeather();
  else
    drawBtc();
}

bool InfoRotation::interceptClockDraw(bool force)
{
  if (!showingTime())
  {
    if (force)
      redraw(); // e.g. day/night switch while weather/BTC is shown
    return true;
  }
  if (drawsTime())
  {
    if (force)
      timeRedrawPending = true; // repaint the HH:MM layout instead of the 6-digit clock
    return true;
  }
  return false;
}

bool InfoRotation::consumeTimeRedraw()
{
  const bool r = timeRedrawPending;
  timeRedrawPending = false;
  return r;
}

// Clock face images that fail to load (19./20.12.: all displays blank while the program ran normally,
// crash 'assert failed: lfs_file_read ... lfs_mlist_isopen'): log them and remount LittleFS when it repeats.
static bool remountFs()
{
  LittleFS.end();
  const bool ok = LittleFS.begin(false, "/littlefs", 5, "littlefs");
  tfts.InvalidateImageInBuffer();
  return ok;
}

static void sendJson(int code, JsonDocument &doc);

static void watchImageLoads()
{
  static uint32_t lastCheckMs = 0, lastLogMs = 0, lastRemountMs = 0, loggedTotal = 0, loggedRetries = 0,
                  lastRetryLogMs = 0;
  static bool remounted = false;
  const uint32_t now = millis();
  if (now - lastCheckMs < 2000UL)
    return;
  lastCheckMs = now;
  if (tfts.imageFailTotal != loggedTotal && (lastLogMs == 0 || now - lastLogMs >= 60000UL))
  {
    diagLogImportant("image load failed: %s (%s), %u in a row, %lu in total", tfts.imageFailFile,
                     tfts.imageFailReason, tfts.imageFailStreak, (unsigned long)tfts.imageFailTotal);
    loggedTotal = tfts.imageFailTotal;
    lastLogMs = now;
  }
  if (tfts.imageRetryOk != loggedRetries && (lastRetryLogMs == 0 || now - lastRetryLogMs >= 60000UL))
  {
    diagLog("image read failed once, retry OK: %s (%s), %lu retries in total", tfts.imageRetryFile,
            tfts.imageRetryReason, (unsigned long)tfts.imageRetryOk);
    loggedRetries = tfts.imageRetryOk;
    lastRetryLogMs = now;
  }
  if (tfts.imageFailStreak >= 3 && (!remounted || now - lastRemountMs >= 10UL * 60UL * 1000UL))
  {
    const bool ok = remountFs();
    diagLogImportant("images keep failing -> file system remounted (%s)", ok ? "OK" : "FAILED");
    remounted = true;
    lastRemountMs = now;
    tfts.imageFailStreak = 0;
    infoRotation.redraw();
  }
}

// Read every file of the file system completely (GET /api/fs/check): damaged files vs. a temporary fault.
static void handleFsCheck()
{
  const uint32_t t0 = millis();
  JsonDocument doc;
  JsonArray errors = doc["errors"].to<JsonArray>();
  uint32_t files = 0, bytes = 0, bad = 0;
  uint8_t *buf = (uint8_t *)malloc(1024);
  File root = LittleFS.open("/");
  if (!root || !buf)
  {
    doc["ok"] = false;
    doc["error"] = !buf ? "out of memory" : "cannot open the file system root";
  }
  else
  {
    for (File f = root.openNextFile(); f; f = root.openNextFile())
    {
      diagWatchdogFeed();
      files++;
      const size_t size = f.size();
      size_t got = 0;
      bool bmpOk = true;
      while (got < size)
      {
        const size_t n = f.read(buf, 1024);
        if (n == 0)
          break;
        if (got == 0 && n >= 2 && String(f.name()).endsWith(".bmp"))
          bmpOk = buf[0] == 'B' && buf[1] == 'M';
        got += n;
      }
      bytes += got;
      if (got != size || !bmpOk)
      {
        bad++;
        if (errors.size() < 12)
        {
          JsonObject e = errors.add<JsonObject>();
          e["file"] = f.name();
          e["size"] = size;
          e["read"] = got;
          if (!bmpOk)
            e["error"] = "not a BMP";
        }
      }
      f.close();
    }
    root.close();
    doc["ok"] = bad == 0;
  }
  free(buf);
  doc["files"] = files;
  doc["bytes"] = bytes;
  doc["bad"] = bad;
  doc["ms"] = millis() - t0;
  doc["image_failures_total"] = tfts.imageFailTotal;
  diagLogImportant("file system check: %lu files, %lu B, %lu bad, %lu ms", (unsigned long)files,
                   (unsigned long)bytes, (unsigned long)bad, (unsigned long)(millis() - t0));
  sendJson(200, doc);
}

void InfoRotation::loop(bool menuIdle, bool displaysOn)
{
  watchImageLoads();

  // every minute: are all display CS pins still plain GPIO outputs? (a blank D5 after a crash)
  static uint32_t lastPinCheckMs = 0;
  if (millis() - lastPinCheckMs >= 60000UL)
  {
    lastPinCheckMs = millis();
    char report[120];
    if (!tfts.chip_select.checkPins(report, sizeof(report)))
    {
      diagLogImportant("display CS pins wrong: %s -> reclaiming", report);
      tfts.chip_select.reclaimPins();
      redraw();
    }
  }

  startServerIfPossible();
  if (serverStarted)
  {
    diagCrumb(0, "web request");
    server.handleClient();
    diagCrumb(0, "rotation");
  }

#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  // night hours changed from Home Assistant -> use them as the fixed times
  if (seenHaxStart != hax.night_start_hour || seenHaxEnd != hax.day_start_hour)
  {
    if (seenHaxStart != 255)
    {
      settings.nightStart = hax.night_start_hour * 60;
      settings.nightEnd = hax.day_start_hour * 60;
      settings.nightMode = 0;
      saveSettings();
      dimmingSettingsChanged();
    }
    seenHaxStart = hax.night_start_hour;
    seenHaxEnd = hax.day_start_hour;
  }
#endif

  // a hue chosen with the clock buttons or from Home Assistant replaces the picked RGB color -> forget it
  if (backlights.getCustomColor() != settings.ledRgb)
  {
    settings.ledRgb = backlights.getCustomColor();
    saveSettings();
  }

  // menu or displays toggled -> the other drawer (main / this module) must repaint everything
  if (menuIdle != lastMenuIdle || displaysOn != lastDisplaysOn)
    timeRedrawPending = true;
  lastMenuIdle = menuIdle;
  lastDisplaysOn = displaysOn;
  if (drawsTime())
  {
    diagCrumb(0, "draw time HH:MM");
    drawTimeNoSeconds(consumeTimeRedraw());
    diagCrumb(0, "rotation");
  }

  // Download (weather / BTC) right after this pass has drawn, never near a minute change or a screen
  // switch, so the pause (~1-3 s) does not delay what is shown.
  {
    const uint8_t sec = uclock.getSecond();
    bool safe = sec >= 2 && sec <= 52;
    if (safe && settings.enabled && menuIdle && displaysOn)
    {
      const uint16_t sSec = current == SCREEN_WEATHER ? settings.secWeather
                            : current == SCREEN_BTC   ? settings.secBtc
                                                      : settings.seconds;
      const uint32_t shown = millis() - screenStartMs;
      safe = shown + 4000UL < (uint32_t)sSec * 1000UL; // at least 4 s until the next screen
    }
    if (safe)
    {
      diagWatchdogFeed();
      fetchOne();
      diagWatchdogFeed();
    }
  }

  if (!settings.enabled || !menuIdle || !displaysOn)
  {
    if (current != SCREEN_TIME)
      showScreen(SCREEN_TIME);
    screenStartMs = millis(); // restart the time screen period when rotation resumes
    return;
  }

  const uint16_t screenSec = current == SCREEN_WEATHER ? settings.secWeather
                             : current == SCREEN_BTC   ? settings.secBtc
                                                       : settings.seconds;
  if (millis() - screenStartMs >= (uint32_t)screenSec * 1000UL)
  {
    const Screen next = nextScreen();
    if (next != current)
      showScreen(next);
    else
      screenStartMs = millis();
    return;
  }

  // new data while an info screen is shown -> redraw it
  if (current == SCREEN_WEATHER && weather.version != drawnWeatherVersion)
    drawWeather();
  else if (current == SCREEN_BTC && btc.version != drawnBtcVersion)
    drawBtc();
}

//----------------------------------------------------------------------------
// HTTP API + settings page
//----------------------------------------------------------------------------

static const char ROT_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="cs"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>IPSTube</title>
<style>
:root{--bg:#0b0d14;--card:#151a26;--line:#252c3d;--txt:#e8ebf3;--mut:#8a93a8;--acc:#7c4dff;--acc2:#00d1ff;--ok:#2ecc71;--err:#ff5c7a}
*{box-sizing:border-box}body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:radial-gradient(circle at 20% -10%,#24164a 0,transparent 45%),radial-gradient(circle at 110% 10%,#06324a 0,transparent 40%),var(--bg);color:var(--txt);min-height:100vh}
main{max-width:560px;margin:auto;padding:16px 14px 40px}
header{display:flex;align-items:center;gap:12px;margin:6px 0 16px}
.logo{width:44px;height:44px;border-radius:12px;background:linear-gradient(135deg,var(--acc),var(--acc2));display:grid;place-items:center;font-weight:800;font-size:14px;box-shadow:0 0 24px #7c4dff66}
h1{font-size:20px;margin:0}.sub{color:var(--mut);font-size:13px}
.card{background:var(--card);border:1px solid var(--line);border-radius:16px;padding:14px 16px;margin:12px 0}
.card h2{font-size:13px;text-transform:uppercase;letter-spacing:.08em;color:var(--acc2);margin:0 0 10px}
.row{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:8px 0;border-top:1px solid var(--line)}
.row:first-of-type{border-top:0}.row label{flex:1}.row label.sw{flex:none}
.now{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.tile{background:#0f1320;border:1px solid var(--line);border-radius:12px;padding:12px}
.big{font-size:28px;font-weight:700}.mut{color:var(--mut);font-size:13px}
select,input[type=text],input[type=number],input[type=password]{background:#0f1320;color:var(--txt);border:1px solid var(--line);border-radius:10px;padding:9px 10px;font-size:15px;max-width:100%}
select{min-width:170px}
button{background:linear-gradient(135deg,var(--acc),#5a35d6);color:#fff;border:0;border-radius:10px;padding:10px 14px;font-size:15px;font-weight:600;cursor:pointer}
button.sec{background:#222a3c}button:disabled{opacity:.5}
input[type=range]{width:100%;accent-color:var(--acc)}
.sw{position:relative;width:48px;height:28px;flex:none}.sw input{display:none}
.sw span{position:absolute;inset:0;background:#2a3248;border-radius:28px;transition:.2s;cursor:pointer}
.sw span:before{content:"";position:absolute;width:22px;height:22px;left:3px;top:3px;background:#fff;border-radius:50%;transition:.2s}
.sw input:checked+span{background:var(--acc)}.sw input:checked+span:before{transform:translateX(20px)}
.cpk{width:52px;height:36px;padding:0;border:2px solid #fff3;border-radius:10px;background:none;flex:none;cursor:pointer}
.dot{width:18px;height:18px;border-radius:50%;display:inline-block;vertical-align:middle;border:2px solid #fff3}
#res div{padding:9px 6px;border-top:1px solid var(--line);cursor:pointer}#res div:hover{background:#1c2232}
.bar{height:10px;background:#0f1320;border-radius:6px;overflow:hidden;margin-top:10px}.bar i{display:block;height:100%;width:0;background:linear-gradient(90deg,var(--acc),var(--acc2))}
.msg{font-size:14px;margin-top:8px}.ok{color:var(--ok)}.err{color:var(--err)}
.flex{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
a{color:var(--acc2)}
</style></head><body><main>
<header><div class="logo">IPS</div><div><h1 id="dev">IPSTube</h1><div class="sub" id="fw"></div></div></header>

<section class="card"><h2>Právě teď</h2><div class="now">
<div class="tile"><div class="mut" id="city">Počasí</div><div class="big" id="temp">–</div><div class="mut" id="wx"></div></div>
<div class="tile"><div class="mut">Bitcoin</div><div class="big" id="btcK">–</div><div class="mut" id="btcU"></div></div>
</div></section>

<section class="card"><h2>Ciferník</h2>
<div class="row"><label>Čas</label><select id="face" onchange="post('/api/face',{index:this.value})"></select></div>
<div class="row"><label>Ciferník počasí</label><select id="wface" onchange="post('/api/rotation',{weather_face:this.value})"></select></div>
<div class="row"><label>Ciferník BTC</label><select id="bface" onchange="post('/api/rotation',{btc_face:this.value})"></select></div>
</section>

<section class="card"><h2>Rotace</h2>
<div class="row"><label>Zapnuto <div class="mut">čas → počasí → Bitcoin</div></label><label class="sw"><input type="checkbox" id="en" onchange="post('/api/rotation',{enabled:b(this)})"><span></span></label></div>
<div class="row"><label>Čas <b id="secv"></b> s<input type="range" id="sec" min="3" max="120" oninput="secv.textContent=this.value" onchange="post('/api/rotation',{seconds_time:this.value})"></label></div>
<div class="row"><label>Počasí <b id="secwv"></b> s<input type="range" id="secw" min="3" max="120" oninput="secwv.textContent=this.value" onchange="post('/api/rotation',{seconds_weather:this.value})"></label></div>
<div class="row"><label>Bitcoin <b id="secbv"></b> s<input type="range" id="secb" min="3" max="120" oninput="secbv.textContent=this.value" onchange="post('/api/rotation',{seconds_btc:this.value})"></label></div>
<div class="row"><label>Počasí</label><label class="sw"><input type="checkbox" id="wxen" onchange="post('/api/rotation',{weather:b(this)})"><span></span></label></div>
<div class="row"><label>Bitcoin</label><label class="sw"><input type="checkbox" id="btcen" onchange="post('/api/rotation',{btc:b(this)})"><span></span></label></div>
</section>

<section class="card"><h2>Město pro počasí</h2>
<div class="row"><label>Nastaveno</label><b id="curcity">–</b></div>
<div class="flex"><input type="text" id="q" placeholder="Např. Duchcov" style="flex:1" onkeydown="if(event.key=='Enter')find()"><button onclick="find()">Hledat</button></div>
<div id="res"></div></section>

<section class="card"><h2>Displej</h2>
<div class="row"><label>Displeje zapnuté</label><label class="sw"><input type="checkbox" id="don" onchange="post('/api/settings',{display:b(this)})"><span></span></label></div>
<div class="row"><label>Jas <b id="brv"></b> %<input type="range" id="br" min="10" max="255" oninput="brv.textContent=Math.round(this.value/2.55)" onchange="post('/api/settings',{brightness:this.value})"></label></div>
<div class="row"><label>24hodinový formát</label><label class="sw"><input type="checkbox" id="h24" onchange="post('/api/settings',{twelve_hour:this.checked?0:1})"><span></span></label></div>
<div class="row"><label>Skrýt sekundy <div class="mut">HH : MM a ikona počasí</div></label><label class="sw"><input type="checkbox" id="nosec" onchange="post('/api/settings',{hide_seconds:b(this)})"><span></span></label></div>
<div class="row"><label>Bílá dvojtečka <div class="mut">jinak podle ciferníku, pokud má vlastní</div></label><label class="sw"><input type="checkbox" id="wcol" onchange="post('/api/settings',{white_colon:b(this)})"><span></span></label></div>
</section>

<section class="card"><h2>LED podsvícení</h2>
<div class="row"><label>LED zapnuté</label><label class="sw"><input type="checkbox" id="lon" onchange="post('/api/settings',{led_power:b(this)})"><span></span></label></div>
<div class="row"><label>Režim</label><select id="lpat" onchange="post('/api/settings',{led_pattern:this.value})"></select></div>
<div class="row"><label>Barva <div class="mut">pro režimy constant, pulse a breath</div></label><input type="color" id="lrgb" class="cpk" onchange="post('/api/settings',{led_rgb:this.value.slice(1)})"></div>
<div class="row"><label>Jas LED <b id="liv"></b> / 7<input type="range" id="li" min="0" max="7" oninput="liv.textContent=this.value" onchange="post('/api/settings',{led_intensity:this.value})"></label></div>
</section>

<section class="card"><h2>Aktualizace firmwaru</h2>
<div class="mut" id="otainfo"></div>
<div class="row"><label>Co aktualizovat</label><select id="target"><option value="app">Program (ipstube-app.bin)</option><option value="fs">Ciferníky (ipstube-fs.bin)</option></select></div>
<div class="row"><label>Soubor</label><input type="file" id="file" accept=".bin"></div>
<div class="row" id="pinrow"><label>PIN</label><input type="password" id="pin" placeholder="PIN" style="width:120px"></div>
<div class="flex" style="margin-top:8px"><button id="upbtn" onclick="upload()">Nahrát do hodin</button><a href="https://github.com/sperlik/EleksTubeHAX/releases" target="_blank">Stáhnout z GitHubu</a></div>
<div class="bar"><i id="prog"></i></div><div class="msg" id="upmsg"></div>
</section>

<section class="card"><h2>PIN pro aktualizace</h2>
<div class="flex"><input type="password" id="newpin" placeholder="Nový PIN (prázdné = bez PINu)" style="flex:1"><button class="sec" onclick="setPin()">Uložit PIN</button></div>
<div class="msg" id="pinmsg"></div></section>

<section class="card"><h2>Diagnostika</h2>
<div class="row"><label>Poslední restart</label><b id="rst">–</b></div>
<div class="row"><label>Běží</label><b id="upt">–</b></div>
<div class="row"><a href="/api/log" target="_blank" style="color:var(--acc2)">Otevřít diagnostický log</a><a href="/api/events" target="_blank" style="color:var(--acc2)">Historie událostí</a><a href="/api/diag" target="_blank" style="color:var(--mut)">JSON</a></div>
<div class="row" id="cdrow" style="display:none"><label>Záznam pádu</label><a href="/api/coredump" style="color:var(--acc2)">Stáhnout</a></div>
<div class="flex"><button class="sec" onclick="fsCheck()">Zkontrolovat soubory</button><button class="sec" onclick="reinitDisp()">Znovu nastavit displeje</button><button onclick="restartClock()">Restartovat hodiny</button></div>
<div class="msg" id="diagmsg"></div></section>
</main><script>
let s={};const $=id=>document.getElementById(id);const b=e=>e.checked?1:0;
const pats={Dark:'Vypnuto',Test:'Test',Constant:'Stálá barva',Rainbow:'Duha',Pulse:'Pulz',Breath:'Dýchání'};
function pinv(){return $('pin').value||(()=>{try{return localStorage.getItem('pin')||''}catch(e){return ''}})()}
function opts(sel,list,val,off){sel.innerHTML='';list.forEach((n,i)=>{const o=document.createElement('option');o.value=i+off;o.textContent=(off?(i+1)+'  ':'')+(pats[n]||n);o.selected=(i+off)==val;sel.appendChild(o);});}
function render(){$('dev').textContent=s.device||'IPSTube';
$('fw').textContent='firmware '+s.firmware+(s.build?' · build '+s.build:'')+' · '+location.host;
const w=s.weather||{};$('city').textContent=(s.location||{}).city||'Počasí';{const d=s.diag||{};$('cdrow').style.display=d.coredump_bytes>0?'':'none';$('rst').textContent=d.reset_reason||'–';const u=d.uptime_s||0;$('upt').textContent=u>=86400?Math.floor(u/86400)+' d '+Math.floor(u%86400/3600)+' h':u>=3600?Math.floor(u/3600)+' h '+Math.floor(u%3600/60)+' min':Math.floor(u/60)+' min';}{const l=s.location||{};$('curcity').textContent=l.city?l.city+' ('+(+l.lat).toFixed(3)+', '+(+l.lon).toFixed(3)+')':'–';}
$('temp').textContent=w.valid?w.temperature.toFixed(1)+' °C':'–';
$('wx').textContent=w.valid?('vlhkost '+w.humidity+' % · srážky '+w.precipitation.toFixed(1)+' mm'):(w.error||'');
const c=s.btc||{};$('btcK').textContent=c.valid?'$'+(Math.round(c.usd/100)/10).toFixed(1)+'K':'–';
$('btcU').textContent=c.valid?Math.round(c.usd).toLocaleString('cs')+' USD':(c.error||'');
opts($('face'),s.faces||[],s.face,1);
const fi=s.face_info||[];[['wface',s.weather_face],['bface',s.btc_face]].forEach(([id,cur])=>{$(id).innerHTML='';fi.forEach((f,i)=>{if(!f.symbols)return;const o=document.createElement('option');o.value=i+1;o.textContent=(i+1)+'  '+f.name;o.selected=(i+1)==cur;$(id).appendChild(o);});});
const r=s.rotation||{};$('en').checked=r.enabled;$('sec').value=r.seconds;$('secv').textContent=r.seconds;$('secw').value=r.seconds_weather;$('secwv').textContent=r.seconds_weather;$('secb').value=r.seconds_btc;$('secbv').textContent=r.seconds_btc;$('wxen').checked=r.weather;$('btcen').checked=r.btc;
const t=s.settings||{},l=t.led||{};$('don').checked=t.display_on;$('br').value=t.brightness;$('brv').textContent=Math.round(t.brightness/2.55);
$('h24').checked=!t.twelve_hour;$('nosec').checked=t.hide_seconds;$('wcol').checked=t.white_colon;$('lon').checked=l.power;opts($('lpat'),l.patterns||[],l.pattern,0);
$('lrgb').value=(l.color||'#ffffff').toLowerCase();$('li').value=l.intensity;$('liv').textContent=l.intensity;
$('otainfo').textContent=s.ota?'Aktualizace přes Wi-Fi je dostupná.':'Tato verze běží bez druhého prostoru pro program – nejdřív nahrajte firmware s OTA přes USB.';
$('upbtn').disabled=!s.ota;$('pinrow').style.display=s.pin_set?'':'none';}
async function load(){try{s=await (await fetch('/api/status')).json();render();}catch(e){}}
async function restartClock(){if(!confirm('Restartovat hodiny?'))return;$('diagmsg').textContent='Restartuji…';try{await fetch('/api/restart',{method:'POST'});}catch(e){}
setTimeout(()=>{$('diagmsg').textContent='Čekám, až hodiny naběhnou…';const t=setInterval(async()=>{try{const r=await fetch('/api/status');if(r.ok){clearInterval(t);location.reload();}}catch(e){}},2000);},4000);}
async function fsCheck(){$('diagmsg').textContent='Čtu všechny soubory… (pár sekund)';try{const r=await fetch('/api/fs/check');const j=await r.json();$('diagmsg').textContent=(j.ok?'V pořádku: ':'CHYBY: ')+j.files+' souborů, '+Math.round(j.bytes/1024)+' kB, vadných '+j.bad+(j.errors&&j.errors.length?' – '+j.errors.map(e=>e.file+(e.error?' ('+e.error+')':' ('+e.read+'/'+e.size+' B)')).join(', '):'')+', '+j.ms+' ms';}catch(e){$('diagmsg').textContent='Chyba: '+e;}}
async function reinitDisp(){$('diagmsg').textContent='Nastavuji displeje…';try{const r=await fetch('/api/displays/reinit',{method:'POST'});const j=await r.json();$('diagmsg').textContent=j.pins_ok?'Hotovo – vývody displejů v pořádku.':'Hotovo – vývody byly špatně: '+j.pins;}catch(e){$('diagmsg').textContent='Chyba: '+e;}}
async function post(u,d){const r=await fetch(u,{method:'POST',body:new URLSearchParams(d)});if(r.ok){s=await r.json();render();}}
async function find(){const q=$('q').value.trim();if(q.length<2)return;$('res').textContent='Hledám…';
try{const r=await (await fetch('https://geocoding-api.open-meteo.com/v1/search?count=8&language=cs&name='+encodeURIComponent(q))).json();$('res').innerHTML='';
(r.results||[]).forEach(c=>{const d=document.createElement('div');d.textContent=[c.name,c.admin1,c.country].filter(x=>x).join(', ');
d.onclick=()=>{post('/api/location',{lat:c.latitude,lon:c.longitude,name:c.name});$('res').innerHTML='';$('q').value='';};$('res').appendChild(d);});
if(!(r.results||[]).length)$('res').textContent='Nic nenalezeno.';}catch(e){$('res').textContent='Vyhledávání vyžaduje internet v prohlížeči.';}}
function binKind(b,size){if(b[0]==0xE9)return'app';if(String.fromCharCode(...b.slice(8,16))=='littlefs')return'fs';if(b[0]==0xFF&&size>4e6)return'full';return'?';}
async function upload(){const f=$('file').files[0];if(!f){$('upmsg').textContent='Vyberte soubor .bin';return;}
const k=binKind(new Uint8Array(await f.slice(0,16).arrayBuffer()),f.size);$('upmsg').className='msg err';
if(k=='full'){$('upmsg').textContent='Tento soubor ('+f.name+') je celý obraz paměti pro nahrání kabelem. Přes Wi-Fi nahrajte ipstube-app.bin (program) nebo ipstube-fs.bin (ciferníky).';return;}
if(k=='?'){$('upmsg').textContent='Soubor '+f.name+' není program ani ciferníky hodin.';return;}
if(k!=$('target').value){$('target').value=k;}
$('upmsg').className='msg';$('upmsg').textContent='Nahrávám '+(k=='app'?'program':'ciferníky')+'…';
const p=pinv();try{if(p)localStorage.setItem('pin',p)}catch(e){}
const fd=new FormData();fd.append('file',f);const x=new XMLHttpRequest();
x.open('POST','/api/update?target='+$('target').value+'&pin='+encodeURIComponent(p));
x.upload.onprogress=e=>{if(e.lengthComputable)$('prog').style.width=(e.loaded/e.total*100)+'%';};
x.onload=()=>{let j={};try{j=JSON.parse(x.responseText)}catch(e){}
if(x.status==200){$('upmsg').className='msg ok';$('upmsg').textContent='Hotovo, hodiny se restartují…';setTimeout(()=>location.reload(),15000);}
else{$('upmsg').className='msg err';$('upmsg').textContent='Chyba: '+(j.error||x.status);$('upbtn').disabled=false;}};
x.onerror=()=>{$('upmsg').className='msg err';$('upmsg').textContent='Spojení přerušeno';$('upbtn').disabled=false;};
$('upbtn').disabled=true;$('upmsg').className='msg';$('upmsg').textContent='Nahrávám…';x.send(fd);}
async function setPin(){const r=await fetch('/api/pin',{method:'POST',body:new URLSearchParams({pin:pinv(),new_pin:$('newpin').value})});
$('pinmsg').className='msg '+(r.ok?'ok':'err');$('pinmsg').textContent=r.ok?'PIN uložen.':'Špatný současný PIN (zadejte ho v sekci Aktualizace).';
if(r.ok){try{localStorage.setItem('pin',$('newpin').value)}catch(e){}$('newpin').value='';s=await r.json();render();}}
load();setInterval(load,30000);
</script></body></html>)HTML";

static void sendJson(int code, JsonDocument &doc)
{
  String out;
  serializeJson(doc, out);
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(code, "application/json", out);
}

// One log line per settings request (PINs are never logged).
static void logApi()
{
  String line = server.uri();
  for (int i = 0; i < server.args() && line.length() < 140; i++)
  {
    const String name = server.argName(i);
    if (name == "plain")
      continue;
    line += ' ';
    line += name;
    if (name.indexOf("pin") >= 0)
      continue;
    line += '=';
    line += server.arg(i).substring(0, 24);
  }
  diagLog("api %s", line.c_str());
}

static void handleStatus()
{
  JsonDocument doc;
  doc["device"] = UniqueDeviceName;
  doc["firmware"] = FIRMWARE_VERSION;
  doc["rotation_api"] = 1;
  doc["build"] = ROTATION_BUILD;
  diagStatus(doc["diag"].to<JsonObject>());
  doc["diag"]["image_failures"] = tfts.imageFailTotal;
  doc["diag"]["image_retries_ok"] = tfts.imageRetryOk;
  doc["ota"] = esp_ota_get_running_partition() != nullptr &&
               esp_ota_get_running_partition()->subtype != ESP_PARTITION_SUBTYPE_APP_FACTORY;
  doc["pin_set"] = settings.pin[0] != 0;
  JsonObject rot = doc["rotation"].to<JsonObject>();
  rot["enabled"] = settings.enabled;
  rot["seconds"] = settings.seconds; // time screen
  rot["seconds_time"] = settings.seconds;
  rot["seconds_weather"] = settings.secWeather;
  rot["seconds_btc"] = settings.secBtc;
  rot["weather"] = settings.showWeather;
  rot["btc"] = settings.showBtc;
  doc["face"] = tfts.current_graphic;
  doc["info_face"] = infoFaceToUse(settings.weatherFace); // apps before 0.10
  doc["weather_face"] = infoFaceToUse(settings.weatherFace);
  doc["btc_face"] = infoFaceToUse(settings.btcFace);
  JsonObject set = doc["settings"].to<JsonObject>();
  set["brightness"] = tfts.dimming;
  set["display_on"] = tfts.isEnabled();
  set["twelve_hour"] = uclock.getTwelveHour();
  set["hide_seconds"] = settings.hideSeconds;
  set["white_colon"] = settings.whiteColon;
  JsonObject led = set["led"].to<JsonObject>();
  led["power"] = backlights.getPower();
  led["pattern"] = (int)backlights.getPattern();
  JsonArray pats = led["patterns"].to<JsonArray>();
  for (uint8_t i = 0; i < Backlights::num_patterns; i++)
    pats.add(Backlights::patterns_str[i]);
  led["hue"] = (int)lroundf(backlights.phaseToHue(backlights.getColorPhase()));
  char rgbHex[8];
  snprintf(rgbHex, sizeof(rgbHex), "#%06lX", (unsigned long)(backlights.currentColor() & 0xFFFFFFUL));
  led["color"] = rgbHex;                                                     // color shown by constant/pulse/breath
  led["custom"] = backlights.getCustomColor() != Backlights::NO_CUSTOM_COLOR; // picked RGB color (else the hue)
  led["intensity"] = backlights.getIntensity();
  led["max_intensity"] = 7;
  led["pulse_bpm"] = backlights.getPulseRate();
  led["breath_per_min"] = backlights.getBreathRate();
  led["rainbow_sec"] = backlights.getRainbowDuration();
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  led["night_dimming"] = hax.night_enabled;
  led["night_intensity"] = hax.night_backlight_level;
#endif
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  {
    JsonObject nj = doc["night"].to<JsonObject>();
    int start, end, sunrise, sunset;
    bool sunOk;
    nightWindowToday(start, end, sunrise, sunset, sunOk);
    nj["enabled"] = hax.night_enabled;
    nj["mode"] = settings.nightMode == 1 ? "sun" : "fixed";
    nj["start"] = settings.nightStart;
    nj["end"] = settings.nightEnd;
    nj["sunset_offset"] = settings.sunsetOffset;
    nj["morning"] = settings.morningMode == 0 ? "fixed" : (settings.morningMode == 1 ? "sunrise" : "sunrise_not_before");
    nj["sunrise_offset"] = settings.sunriseOffset;
    nj["screen_level"] = hax.night_screen_level;
    nj["day_screen_level"] = hax.day_screen_level;
    nj["led_level"] = hax.night_backlight_level;
    nj["sunrise"] = sunrise; // local minutes after midnight, -1 = none today
    nj["sunset"] = sunset;
    nj["today_start"] = start;
    nj["today_end"] = end;
    nj["active"] = infoRotation.isNightNow();
    nj["now"] = uclock.getHour24() * 60 + uclock.getMinute();
  }
#endif
  JsonArray faces = doc["faces"].to<JsonArray>();
  JsonArray faceInfo = doc["face_info"].to<JsonArray>();
  for (uint8_t i = 1; i <= tfts.NumberOfClockFaces; i++)
  {
    faces.add(tfts.clockFaceToName(i));
    JsonObject fi = faceInfo.add<JsonObject>();
    fi["name"] = tfts.clockFaceToName(i);
    fi["symbols"] = faceHasSymbols(i); // usable for weather/BTC, protected from deletion
  }
  doc["face_slots"] = MAX_CLOCK_FACES;
  JsonObject fsj = doc["fs"].to<JsonObject>();
  fsj["total"] = LittleFS.totalBytes();
  fsj["used"] = LittleFS.usedBytes();
  JsonObject loc = doc["location"].to<JsonObject>();
  loc["city"] = settings.city;
  loc["lat"] = settings.lat;
  loc["lon"] = settings.lon;

  WeatherData w;
  BtcData b;
  portENTER_CRITICAL(&dataMux);
  w = weather;
  b = btc;
  portEXIT_CRITICAL(&dataMux);
  JsonObject wj = doc["weather"].to<JsonObject>();
  wj["valid"] = w.valid;
  if (w.valid)
  {
    wj["temperature"] = w.temperature;
    wj["humidity"] = w.humidity;
    wj["precipitation"] = w.precipitation;
    wj["code"] = w.code;
    wj["age_s"] = (millis() - w.fetchedMs) / 1000;
  }
  char err[48];
  getFetchError(lastWeatherError, err, sizeof(err));
  if (err[0])
    wj["error"] = err;
  JsonObject bj = doc["btc"].to<JsonObject>();
  bj["valid"] = b.valid;
  if (b.valid)
  {
    bj["usd"] = b.usd;
    bj["age_s"] = (millis() - b.fetchedMs) / 1000;
  }
  getFetchError(lastBtcError, err, sizeof(err));
  if (err[0])
    bj["error"] = err;
  sendJson(200, doc);
}

static bool argBool(const char *name, bool current)
{
  if (!server.hasArg(name))
    return current;
  const String v = server.arg(name);
  return v == "1" || v.equalsIgnoreCase("true") || v.equalsIgnoreCase("on");
}

static void handleRotation()
{
  logApi();
  // Clock face checks read the file system -> must happen outside the critical section
  // (flash access with interrupts disabled crashed the clock when the style was changed).
  long wf = -1, bf = -1;
  if (server.hasArg("info_face")) // both screens (apps before 0.10)
    wf = bf = server.arg("info_face").toInt();
  if (server.hasArg("weather_face"))
    wf = server.arg("weather_face").toInt();
  if (server.hasArg("btc_face"))
    bf = server.arg("btc_face").toInt();
  const bool wfOk = wf >= 0 && validInfoFace(wf);
  const bool bfOk = bf >= 0 && validInfoFace(bf);

  const bool en = argBool("enabled", settings.enabled);
  const bool wx = argBool("weather", settings.showWeather);
  const bool bt = argBool("btc", settings.showBtc);
  auto secArg = [](const char *name, uint16_t cur) -> uint16_t
  { return server.hasArg(name) ? constrain(server.arg(name).toInt(), ROT_MIN_SECONDS, ROT_MAX_SECONDS) : cur; };
  // "seconds" = all screens (apps before 0.12), the others per screen
  const uint16_t all = secArg("seconds", 0);
  const uint16_t secT = secArg("seconds_time", all ? all : settings.seconds);
  const uint16_t secW = secArg("seconds_weather", all ? all : settings.secWeather);
  const uint16_t secB = secArg("seconds_btc", all ? all : settings.secBtc);

  portENTER_CRITICAL(&dataMux);
  settings.enabled = en;
  settings.showWeather = wx;
  settings.showBtc = bt;
  settings.seconds = secT;
  settings.secWeather = secW;
  settings.secBtc = secB;
  if (wfOk)
    settings.weatherFace = (uint8_t)wf;
  if (bfOk)
    settings.btcFace = (uint8_t)bf;
  portEXIT_CRITICAL(&dataMux);
  saveSettings();
  infoRotation.redraw();
  handleStatus();
}

static void handleLocation()
{
  logApi();
  if (!server.hasArg("lat") || !server.hasArg("lon"))
  {
    JsonDocument err;
    err["error"] = "lat and lon required";
    sendJson(400, err);
    return;
  }
  const float lat = server.arg("lat").toFloat();
  const float lon = server.arg("lon").toFloat();
  if (lat < -90 || lat > 90 || lon < -180 || lon > 180)
  {
    JsonDocument err;
    err["error"] = "lat/lon out of range";
    sendJson(400, err);
    return;
  }
  portENTER_CRITICAL(&dataMux);
  settings.lat = lat;
  settings.lon = lon;
  weather.valid = false; // old city's weather must not be shown
  portEXIT_CRITICAL(&dataMux);
  String name = server.hasArg("name") ? server.arg("name") : String("");
  name.trim();
  strlcpy(settings.city, name.length() ? name.c_str() : "?", sizeof(settings.city));
  saveSettings();
  weatherRefreshRequested = true;
  handleStatus();
}

static void handleFace()
{
  logApi();
  const long idx = server.hasArg("index") ? server.arg("index").toInt() : 0;
  if (idx < 1 || idx > tfts.NumberOfClockFaces)
  {
    JsonDocument err;
    err["error"] = "index out of range";
    sendJson(400, err);
    return;
  }
  faceRequested = (int8_t)idx;
  handleStatus(); // reports the old face; the change is applied in the next main loop
}

static void handleSettings()
{
  logApi();
  bool configChanged = false;
  if (server.hasArg("brightness"))
  {
    const uint8_t v = constrain(server.arg("brightness").toInt(), 0, 255);
    tfts.dimming = v;
    tfts.ProcessUpdatedDimming();
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
    if (isNightTime(uclock.getHour24()))
      hax.night_screen_level = v;
    else
      hax.day_screen_level = v;
    hax.markDirty();
#endif
  }
  if (server.hasArg("display"))
  {
    const bool on = argBool("display", true);
    if (on && !tfts.isEnabled())
    {
      tfts.enableAllDisplays();
      infoRotation.redraw();
    }
    else if (!on && tfts.isEnabled())
    {
      tfts.chip_select.setAll();
      tfts.fillScreen(TFT_BLACK);
      tfts.disableAllDisplays();
    }
  }
  if (server.hasArg("twelve_hour"))
  {
    uclock.setTwelveHour(argBool("twelve_hour", false));
    configChanged = true;
    infoRotation.redraw();
  }
  if (server.hasArg("white_colon"))
  {
    settings.whiteColon = argBool("white_colon", false);
    saveSettings();
    infoRotation.redraw();
  }
  if (server.hasArg("hide_seconds"))
  {
    settings.hideSeconds = argBool("hide_seconds", false);
    saveSettings();
    infoRotation.redraw();
  }
  if (server.hasArg("led_power"))
  {
    if (argBool("led_power", true))
      backlights.PowerOn();
    else
      backlights.PowerOff();
  }
  if (server.hasArg("led_pattern"))
  {
    const long p = server.arg("led_pattern").toInt();
    if (p >= 0 && p < Backlights::num_patterns)
    {
      backlights.setPattern(Backlights::patterns(p));
      configChanged = true;
    }
  }
  if (server.hasArg("led_hue"))
  {
    const float hue = constrain(server.arg("led_hue").toFloat(), 0.0f, 360.0f);
    backlights.setColorPhase(backlights.hueToPhase(hue));
    configChanged = true;
  }
  if (server.hasArg("led_rgb")) // RRGGBB or #RRGGBB
  {
    String v = server.arg("led_rgb");
    v.trim();
    if (v.startsWith("#"))
      v.remove(0, 1);
    if (v.length() == 6)
    {
      char *end = nullptr;
      const unsigned long rgb = strtoul(v.c_str(), &end, 16);
      if (end && *end == 0)
      {
        backlights.setCustomColor(rgb);
        settings.ledRgb = backlights.getCustomColor();
        saveSettings();
      }
    }
  }
  if (server.hasArg("led_intensity"))
  {
    backlights.setIntensity(constrain(server.arg("led_intensity").toInt(), 0, 7));
    configChanged = true;
  }
  if (server.hasArg("led_pulse_bpm"))
  {
    backlights.setPulseRate(constrain(server.arg("led_pulse_bpm").toInt(), 10, 200));
    configChanged = true;
  }
  if (server.hasArg("led_breath_per_min"))
  {
    backlights.setBreathRate(constrain(server.arg("led_breath_per_min").toInt(), 2, 60));
    configChanged = true;
  }
  if (server.hasArg("led_rainbow_sec"))
  {
    backlights.setRainbowDuration(constrain(server.arg("led_rainbow_sec").toFloat(), 1.0f, 600.0f));
    configChanged = true;
  }
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  if (server.hasArg("led_night_intensity"))
  {
    hax.night_backlight_level = constrain(server.arg("led_night_intensity").toInt(), 0, 7);
    hax.markDirty();
    dimmingSettingsChanged();
  }
#endif
  if (configChanged)
    stored_config.save();
  handleStatus();
}

//----------------------------------------------------------------------------
// Clock faces from the online library: 10 BMP digits uploaded into the next free slot
//----------------------------------------------------------------------------

#define FACE_NAMES_FILE "/clockfaces.txt"
#define FACE_MIN_FREE_BYTES (48UL * 1024UL)

static std::vector<String> readFaceNames()
{
  std::vector<String> names;
  File f = LittleFS.open(FACE_NAMES_FILE, "r");
  while (f && f.available())
  {
    String line = f.readStringUntil('\n');
    line.trim();
    names.push_back(line);
  }
  if (f)
    f.close();
  return names;
}

static void writeFaceNames(const std::vector<String> &names, size_t count)
{
  File f = LittleFS.open(FACE_NAMES_FILE, "w");
  for (size_t i = 0; i < count; i++)
  {
    if (i)
      f.print('\n');
    f.print(i < names.size() && names[i].length() ? names[i] : String(i + 1));
  }
  f.close();
}

static void reloadFaces()
{
  tfts.ReloadClockFaces();
}

static void faceFilePath(char *buf, size_t len, uint8_t face, uint8_t digit)
{
  snprintf(buf, len, "/%u.bmp", (unsigned)(face * 10 + digit));
}

static void removeFaceFiles(uint8_t face)
{
  char p[16];
  for (uint8_t d = 0; d < 10; d++)
  {
    faceFilePath(p, sizeof(p), face, d);
    if (LittleFS.exists(p))
      LittleFS.remove(p);
  }
}

static void sendError(int code, const char *msg)
{
  JsonDocument err;
  err["error"] = msg;
  sendJson(code, err);
}

static File faceUploadFile;
static String faceUploadError;

// POST /api/face/upload?slot=N&digit=D (multipart "file", BMP). N must be the next free slot.
static void handleFaceUploadData()
{
  HTTPUpload &up = server.upload();
  if (up.status == UPLOAD_FILE_START)
  {
    faceUploadError = "";
    const long slot = server.arg("slot").toInt();
    const long digit = server.arg("digit").toInt();
    if (slot != tfts.NumberOfClockFaces + 1 || slot > MAX_CLOCK_FACES)
    {
      faceUploadError = "slot must be the next free clock face";
      return;
    }
    if (digit < 0 || digit > 9)
    {
      faceUploadError = "digit must be 0..9";
      return;
    }
    if (LittleFS.totalBytes() - LittleFS.usedBytes() < FACE_MIN_FREE_BYTES)
    {
      faceUploadError = "not enough space";
      return;
    }
    char p[16];
    faceFilePath(p, sizeof(p), slot, digit);
    faceUploadFile = LittleFS.open(p, "w");
    if (!faceUploadFile)
      faceUploadError = "cannot create file";
  }
  else if (up.status == UPLOAD_FILE_WRITE)
  {
    diagWatchdogFeed();
    if (faceUploadFile && faceUploadFile.write(up.buf, up.currentSize) != up.currentSize)
      faceUploadError = "write failed (storage full?)";
  }
  else if (up.status == UPLOAD_FILE_END || up.status == UPLOAD_FILE_ABORTED)
  {
    if (faceUploadFile)
      faceUploadFile.close();
    if (up.status == UPLOAD_FILE_ABORTED)
      faceUploadError = "upload aborted";
  }
}

static void handleFaceUploadDone()
{
  if (faceUploadError.length())
  {
    sendError(400, faceUploadError.c_str());
    return;
  }
  JsonDocument doc;
  doc["ok"] = true;
  doc["free"] = LittleFS.totalBytes() - LittleFS.usedBytes();
  sendJson(200, doc);
}

// POST /api/face/commit?slot=N&name=X: all 10 digits present -> register the face and show it.
static void handleFaceCommit()
{
  logApi();
  const long slot = server.arg("slot").toInt();
  if (slot != tfts.NumberOfClockFaces + 1 || slot > MAX_CLOCK_FACES)
  {
    sendError(400, "slot must be the next free clock face");
    return;
  }
  char p[16];
  for (uint8_t d = 0; d < 10; d++)
  {
    faceFilePath(p, sizeof(p), slot, d);
    if (!LittleFS.exists(p))
    {
      sendError(400, "missing digit image");
      return;
    }
  }
  String name = server.arg("name");
  name.replace("\n", " ");
  name.replace("\r", " ");
  name.trim();
  if (name.length() > 30)
    name = name.substring(0, 30);
  std::vector<String> names = readFaceNames();
  while (names.size() < (size_t)slot)
    names.push_back(String(names.size() + 1));
  names[slot - 1] = name.length() ? name : String("Knihovna ") + String(slot);
  writeFaceNames(names, slot);
  reloadFaces();
  faceRequested = (int8_t)slot; // switch the time display to the new face
  handleStatus();
}

// POST /api/face/abort?slot=N: remove the files of an unfinished upload.
static void handleFaceAbort()
{
  const long slot = server.arg("slot").toInt();
  if (slot > tfts.NumberOfClockFaces && slot <= MAX_CLOCK_FACES)
    removeFaceFiles(slot);
  handleStatus();
}

// POST /api/face/delete?index=K: delete a library face (faces with BTC/weather symbols are protected).
static void handleFaceDelete()
{
  logApi();
  const long k = server.arg("index").toInt();
  const uint8_t n = tfts.NumberOfClockFaces;
  if (k < 1 || k > n)
  {
    sendError(400, "index out of range");
    return;
  }
  if (faceHasSymbols(k))
  {
    sendError(400, "this clock face is protected");
    return;
  }
  removeFaceFiles(k);
  // move the following faces one slot down so the numbering stays without gaps
  char from[24], to[24];
  for (uint8_t j = k + 1; j <= n; j++)
  {
    for (uint8_t d = 0; d < 10; d++)
    {
      faceFilePath(from, sizeof(from), j, d);
      faceFilePath(to, sizeof(to), j - 1, d);
      LittleFS.rename(from, to);
    }
    static const char *syms[] = {"dol", "dot", "k", "degc", "min", "col", "col0"};
    for (const char *sym : syms)
    {
      snprintf(from, sizeof(from), "/%u%s.bmp", (unsigned)j, sym);
      snprintf(to, sizeof(to), "/%u%s.bmp", (unsigned)(j - 1), sym);
      if (LittleFS.exists(from))
        LittleFS.rename(from, to);
    }
  }
  std::vector<String> names = readFaceNames();
  if ((size_t)(k - 1) < names.size())
    names.erase(names.begin() + (k - 1));
  writeFaceNames(names, n - 1);
  reloadFaces();
  // keep the time display on a valid face
  uint8_t cur = tfts.current_graphic;
  if (cur == k)
    cur = 1;
  else if (cur > k)
    cur--;
  faceRequested = (int8_t)cur;
  bool changed = false;
  if (settings.weatherFace > k && settings.weatherFace != 255)
  {
    settings.weatherFace--;
    changed = true;
  }
  if (settings.btcFace > k && settings.btcFace != 255)
  {
    settings.btcFace--;
    changed = true;
  }
  if (changed)
    saveSettings();
  handleStatus();
}

#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
static void handleNight()
{
  logApi();
  if (server.hasArg("enabled"))
    hax.night_enabled = argBool("enabled", hax.night_enabled);
  if (server.hasArg("mode"))
    settings.nightMode = server.arg("mode") == "sun" ? 1 : 0;
  bool timesChanged = false;
  if (server.hasArg("start"))
  {
    settings.nightStart = constrain(server.arg("start").toInt(), 0, 1439);
    timesChanged = true;
  }
  if (server.hasArg("end"))
  {
    settings.nightEnd = constrain(server.arg("end").toInt(), 0, 1439);
    timesChanged = true;
  }
  if (server.hasArg("sunset_offset"))
    settings.sunsetOffset = constrain(server.arg("sunset_offset").toInt(), -180, 240);
  if (server.hasArg("morning"))
  {
    const String m = server.arg("morning");
    settings.morningMode = m == "fixed" ? 0 : (m == "sunrise" ? 1 : 2);
  }
  if (server.hasArg("sunrise_offset"))
    settings.sunriseOffset = constrain(server.arg("sunrise_offset").toInt(), -180, 240);
  if (server.hasArg("screen_level"))
    hax.night_screen_level = constrain(server.arg("screen_level").toInt(), 0, 255);
  if (server.hasArg("led_level"))
    hax.night_backlight_level = constrain(server.arg("led_level").toInt(), 0, 7);
  saveSettings();
  if (timesChanged)
    syncNightHoursToHax(); // Home Assistant shows whole hours
  hax.markDirty();
  dimmingSettingsChanged(); // re-evaluate night/day now and apply the levels
  handleStatus();
}
#endif

static bool pinOk()
{
  return settings.pin[0] == 0 || server.arg("pin") == settings.pin;
}

static void handlePin()
{
  logApi();
  if (!pinOk())
  {
    JsonDocument err;
    err["error"] = "wrong PIN";
    sendJson(403, err);
    return;
  }
  String np = server.hasArg("new_pin") ? server.arg("new_pin") : String("");
  np.trim();
  strlcpy(settings.pin, np.c_str(), sizeof(settings.pin));
  saveSettings();
  handleStatus();
}

// Firmware / filesystem update: POST /api/update?target=app|fs&pin=XXXX, multipart field "file".
static String otaError;
static bool otaRunning = false;
static bool otaFs = false;
static size_t otaWritten = 0;
static size_t otaExpected = 0;
static uint8_t otaShownPercent = 255;

static void otaProgress()
{
  uint8_t pct = otaExpected ? (uint8_t)min<size_t>(100, otaWritten * 100 / otaExpected) : 0;
  if (pct == otaShownPercent)
    return;
  otaShownPercent = pct;
  char buf[8];
  snprintf(buf, sizeof(buf), "%u%%", pct);
  beginDraw(2);
  tfts.setTextFont(4);
  tfts.setTextDatum(MC_DATUM);
  tfts.setTextColor(COL_ICON);
  tfts.drawString(otaFs ? "FACES" : "UPDATE", CX, 70);
  drawBigText(buf, COL_TEXT, 1, 140);
  tfts.fillRect(10, 190, (TFT_WIDTH - 20) * pct / 100, 12, COL_ICON);
  tfts.drawRect(10, 190, TFT_WIDTH - 20, 12, COL_TEXT);
  endDraw();
}

static void handleUpdateUpload()
{
  HTTPUpload &up = server.upload();
  if (up.status == UPLOAD_FILE_START)
  {
    otaError = "";
    otaWritten = 0;
    otaShownPercent = 255;
    if (!pinOk())
    {
      otaError = "wrong PIN";
      return;
    }
    otaFs = server.arg("target") == "fs";
    otaExpected = server.header("Content-Length").toInt();
    Serial.printf("OTA: start %s, ~%u bytes\n", otaFs ? "filesystem" : "firmware", (unsigned)otaExpected);
    diagLogImportant("update: start %s, %u B", otaFs ? "clock faces" : "program", (unsigned)otaExpected);
    if (!otaFs)
      diagFlushNow(); // the faces upload replaces the file system, the RTC copy survives the restart anyway
    if (otaFs)
      LittleFS.end(); // nothing may read the clock faces while they are rewritten
    tfts.chip_select.setAll();
    tfts.fillScreen(TFT_BLACK);
    if (!Update.begin(UPDATE_SIZE_UNKNOWN, otaFs ? U_SPIFFS : U_FLASH))
    {
      otaError = Update.errorString();
      return;
    }
    otaRunning = true;
    otaProgress();
  }
  else if (up.status == UPLOAD_FILE_WRITE)
  {
    if (!otaRunning || otaError.length())
      return;
    diagWatchdogFeed(); // the whole upload runs inside one loop() pass
    if (otaWritten == 0 && up.currentSize >= 16)
    {
      // check the file type before anything is written (clear message instead of "Wrong Magic Byte");
      // the messages are shown to the user by the web page and the app
      const bool isApp = up.buf[0] == 0xE9;
      const bool isFs = memcmp(up.buf + 8, "littlefs", 8) == 0;
      const char *wrong = nullptr;
      if (!otaFs && !isApp)
        wrong = up.buf[0] == 0xFF ? "toto je celý obraz paměti pro nahrání kabelem (FW_*.bin) – přes Wi-Fi nahrajte ipstube-app.bin"
                                  : "tento soubor není program hodin – nahrajte ipstube-app.bin";
      else if (otaFs && !isFs)
        wrong = isApp ? "tohle je program, ne ciferníky – nahrajte ipstube-fs.bin"
                      : "tento soubor nejsou ciferníky hodin – nahrajte ipstube-fs.bin";
      if (wrong)
      {
        otaError = wrong;
        Update.abort();
        return;
      }
    }
    if (Update.write(up.buf, up.currentSize) != up.currentSize)
      otaError = Update.errorString();
    else
    {
      otaWritten += up.currentSize;
      otaProgress();
    }
  }
  else if (up.status == UPLOAD_FILE_END)
  {
    if (otaRunning && !otaError.length() && !Update.end(true))
      otaError = Update.errorString();
  }
  else if (up.status == UPLOAD_FILE_ABORTED)
  {
    otaError = "upload aborted";
    if (otaRunning)
      Update.abort();
  }
}

static void handleUpdateDone()
{
  const bool ok = otaRunning && !otaError.length() && Update.isFinished();
  otaRunning = false;
  JsonDocument doc;
  doc["ok"] = ok;
  doc["written"] = otaWritten;
  if (!ok)
  {
    doc["error"] = otaError.length() ? otaError : String("no file received");
    diagLogImportant("update: ERROR %s", doc["error"].as<const char *>());
    if (otaFs)
      LittleFS.begin();
    infoRotation.redraw();
    sendJson(otaError == "wrong PIN" ? 403 : 400, doc);
    return;
  }
  doc["restarting"] = true;
  sendJson(200, doc);
  Serial.println("OTA: done, restarting");
  diagLog("update: OK (%u B), restarting", (unsigned)otaWritten);
  delay(800);
  tfts.chip_select.holdForRestart(); // displays must not see the pin toggling during the reset
  ESP.restart();
}

static void handleRefresh()
{
  logApi();
  weatherRefreshRequested = true;
  btcRefreshRequested = true;
  handleStatus();
}

void InfoRotation::startServerIfPossible()
{
  if (serverStarted || serverStopped || WiFi.status() != WL_CONNECTED)
    return;
  server.on("/", HTTP_GET, []()
            { server.send_P(200, "text/html", ROT_PAGE); });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/rotation", HTTP_POST, handleRotation);
  server.on("/api/location", HTTP_POST, handleLocation);
  server.on("/api/refresh", HTTP_POST, handleRefresh);
  server.on("/api/face", HTTP_POST, handleFace);
  server.on("/api/face/upload", HTTP_POST, handleFaceUploadDone, handleFaceUploadData);
  server.on("/api/face/commit", HTTP_POST, handleFaceCommit);
  server.on("/api/face/abort", HTTP_POST, handleFaceAbort);
  server.on("/api/face/delete", HTTP_POST, handleFaceDelete);
  server.on("/api/settings", HTTP_POST, handleSettings);
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  server.on("/api/night", HTTP_POST, handleNight);
#endif
  server.on("/api/pin", HTTP_POST, handlePin);
  server.on("/api/log", HTTP_GET, []()
            {
              String head = "IPSTube " + String(UniqueDeviceName) + ", build " + String(ROTATION_BUILD) + ", up " +
                            String(millis() / 1000UL) + " s, last reset: " + diagResetReason() + "\n----\n";
              server.send(200, "text/plain; charset=utf-8", head + diagLogText()); });
  server.on("/api/events", HTTP_GET, []()
            {
              String head = "IPSTube " + String(UniqueDeviceName) + ", build " + String(ROTATION_BUILD) +
                            " - important events (starts, crashes, stalls, errors), oldest first\n----\n";
              server.send(200, "text/plain; charset=utf-8", head + diagEventsText()); });
  server.on("/api/diag", HTTP_GET, []()
            {
              JsonDocument doc;
              diagStatus(doc.to<JsonObject>());
              doc["device"] = UniqueDeviceName;
              doc["build"] = ROTATION_BUILD;
              sendJson(200, doc); });
  server.on("/api/restart", HTTP_POST, []()
            {
              logApi();
              diagLogImportant("restart requested over the web");
              diagFlushNow();
              JsonDocument doc;
              doc["ok"] = true;
              sendJson(200, doc);
              delay(300);
              tfts.chip_select.holdForRestart();
              ESP.restart(); });
  server.on("/api/displays/reinit", HTTP_POST, []()
            {
              logApi();
              char report[120];
              const bool ok = tfts.chip_select.checkPins(report, sizeof(report));
              diagLogImportant("displays re-initialised on request (CS pins %s%s)", ok ? "OK" : "WRONG: ", report);
              tfts.hardReinit();
              infoRotation.redraw();
              JsonDocument doc;
              doc["ok"] = true;
              doc["pins_ok"] = ok;
              if (!ok)
                doc["pins"] = report;
              sendJson(200, doc); });
  server.on("/api/fs/check", HTTP_GET, handleFsCheck);
  server.on("/api/coredump", HTTP_GET, []()
            {
              size_t addr, size;
              if (!diagCoreDumpInfo(addr, size))
              {
                server.send(404, "text/plain", "no crash dump stored");
                return;
              }
              server.sendHeader("Content-Disposition", "attachment; filename=ipstube-coredump.elf");
              server.setContentLength(size);
              server.send(200, "application/octet-stream", "");
              uint8_t *buf = (uint8_t *)malloc(2048);
              if (!buf)
                return;
              for (size_t off = 0; off < size; off += 2048)
              {
                const size_t n = (size - off) < 2048 ? (size - off) : 2048;
                if (spi_flash_read(addr + off, buf, n) != ESP_OK)
                  break;
                server.sendContent((const char *)buf, n);
                diagWatchdogFeed();
              }
              free(buf); });
  server.on("/api/log/clear", HTTP_POST, []()
            {
              diagClear();
              diagFlushNow();
              JsonDocument doc;
              doc["ok"] = true;
              sendJson(200, doc); });
  server.on("/api/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  {
    static const char *headerKeys[] = {"Content-Length"};
    server.collectHeaders(headerKeys, 1);
  }
  server.onNotFound([]()
                    { server.send(404, "text/plain", "Not found"); });
  server.begin();
  if (MDNS.begin(UniqueDeviceName))
  {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("ipstube", "tcp", 80);
  }
  serverStarted = true;
  Serial.printf("Rotation: API at http://%s/ (mDNS %s.local)\n", WiFi.localIP().toString().c_str(), UniqueDeviceName);
}

void InfoRotation::stopServer()
{
  if (serverStarted)
  {
    server.stop();
    MDNS.end();
  }
  serverStarted = false;
  serverStopped = true;
}

static void holdDisplaysBeforeRestart() { tfts.chip_select.holdForRestart(); }

void InfoRotation::begin()
{
  diagSetBeforeRestart(holdDisplaysBeforeRestart); // used by the loop guard's reset
  loadSettings();
  backlights.setCustomColor(settings.ledRgb);
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
  seenHaxStart = hax.night_start_hour;
  seenHaxEnd = hax.day_start_hour;
  dimmingSettingsChanged(); // night/day may have been evaluated with the defaults before the settings were loaded
#endif
  // the selected clock face may no longer exist (e.g. after a clock face update) -> fall back to face 1
  if (uclock.getActiveGraphicIdx() < 1 || uclock.getActiveGraphicIdx() > tfts.NumberOfClockFaces)
  {
    uclock.setClockGraphicsIdx(1);
    tfts.current_graphic = uclock.getActiveGraphicIdx();
    stored_config.save();
    timeRedrawPending = true;
  }
  if (!validInfoFace(settings.weatherFace) || !validInfoFace(settings.btcFace))
  {
    if (!validInfoFace(settings.weatherFace))
      settings.weatherFace = defaultInfoFace();
    if (!validInfoFace(settings.btcFace))
      settings.btcFace = defaultInfoFace();
    saveSettings();
  }
  current = SCREEN_TIME;
  screenStartMs = millis();
  // no download task any more: fetchOne() runs in the main loop (see there)
  Serial.printf("Rotation: %s, %u s, weather %d, btc %d, city %s\n", settings.enabled ? "on" : "off",
                settings.seconds, settings.showWeather, settings.showBtc, settings.city);
}

#endif // INFO_ROTATION
