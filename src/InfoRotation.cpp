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
#include <math.h>
#include <LittleFS.h>
#include "TFTs.h"
#include "Backlights.h"
#include "Clock.h"
#include "StoredConfig.h"
#include "SetupPortal.h"

extern TFTs tfts;
extern StoredConfig stored_config;
#if defined(DIMMING) && defined(WEB_SETUP_PORTAL)
bool isNightTime(uint8_t current_hour); // main.cpp
#endif
extern char UniqueDeviceName[32];

InfoRotation infoRotation;

//----------------------------------------------------------------------------
// Settings (NVS namespace "hax_rot")
//----------------------------------------------------------------------------

#define ROT_NAMESPACE "hax_rot"
#define ROT_MIN_SECONDS 3
#define ROT_MAX_SECONDS 600
#define WEATHER_REFRESH_MS (10UL * 60UL * 1000UL) // 10 minutes
#define BTC_REFRESH_MS (60UL * 1000UL)            // 1 minute
#define RETRY_MS (30UL * 1000UL)                  // after a failed request
#define DATA_MAX_AGE_MS (60UL * 60UL * 1000UL)    // older data is not shown

struct RotationSettings
{
  bool enabled = true;
  uint16_t seconds = 10;   // how long each screen is shown
  bool showWeather = true; // the time screen is always part of the rotation
  bool showBtc = true;
  float lat = 50.0755f; // Praha
  float lon = 14.4378f;
  char city[48] = "Praha";
  uint8_t infoFace = 255; // clock face used for the weather/BTC digits+symbols; 0 = same as the time, 255 = not set yet
};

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
static String lastWeatherError;
static String lastBtcError;

static WebServer server(80);

static void loadSettings()
{
  Preferences p;
  if (!p.begin(ROT_NAMESPACE, true))
    return; // nothing stored yet -> defaults
  settings.enabled = p.getBool("en", settings.enabled);
  settings.seconds = constrain(p.getUShort("sec", settings.seconds), ROT_MIN_SECONDS, ROT_MAX_SECONDS);
  settings.showWeather = p.getBool("wx", settings.showWeather);
  settings.showBtc = p.getBool("btc", settings.showBtc);
  settings.lat = p.getFloat("lat", settings.lat);
  settings.lon = p.getFloat("lon", settings.lon);
  if (p.isKey("city"))
    p.getString("city", settings.city, sizeof(settings.city));
  settings.infoFace = p.getUChar("iface", settings.infoFace);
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
  p.putBool("wx", settings.showWeather);
  p.putBool("btc", settings.showBtc);
  p.putFloat("lat", settings.lat);
  p.putFloat("lon", settings.lon);
  p.putString("city", settings.city);
  p.putUChar("iface", settings.infoFace);
  p.end();
  Serial.println("Rotation: settings saved.");
}

//----------------------------------------------------------------------------
// Data fetching (background task on core 0)
//----------------------------------------------------------------------------

static bool httpsGet(const String &url, String &body, String &error)
{
  WiFiClientSecure client;
  client.setInsecure(); // public, read-only data; no certificate bundle on the clock
  HTTPClient http;
  http.setConnectTimeout(8000);
  http.setTimeout(10000);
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
  body = http.getString();
  http.end();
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
    lastWeatherError = error;
    Serial.printf("Rotation: weather fetch failed (%s)\n", error.c_str());
    return;
  }
  JsonDocument doc;
  if (deserializeJson(doc, body))
  {
    lastWeatherError = "bad JSON";
    return;
  }
  JsonObject cur = doc["current"];
  if (cur.isNull() || cur["temperature_2m"].isNull())
  {
    lastWeatherError = "no current data";
    return;
  }
  portENTER_CRITICAL(&dataMux);
  weather.temperature = cur["temperature_2m"].as<float>();
  weather.humidity = cur["relative_humidity_2m"] | 0;
  weather.precipitation = cur["precipitation"] | 0.0f;
  weather.code = cur["weather_code"] | 0;
  weather.isDay = (cur["is_day"] | 1) != 0;
  weather.valid = true;
  weather.fetchedMs = millis();
  weather.version++;
  portEXIT_CRITICAL(&dataMux);
  lastWeatherError = "";
  Serial.printf("Rotation: weather %.1f C, %d %%, %.1f mm, code %d\n",
                weather.temperature, weather.humidity, weather.precipitation, weather.code);
}

static void fetchBtc()
{
  String body, error;
  if (!httpsGet("https://api.coinbase.com/v2/prices/BTC-USD/spot", body, error))
  {
    lastBtcError = error;
    Serial.printf("Rotation: BTC fetch failed (%s)\n", error.c_str());
    return;
  }
  JsonDocument doc;
  if (deserializeJson(doc, body))
  {
    lastBtcError = "bad JSON";
    return;
  }
  const char *amount = doc["data"]["amount"];
  if (amount == nullptr)
  {
    lastBtcError = "no amount";
    return;
  }
  const double usd = atof(amount);
  if (usd <= 0)
  {
    lastBtcError = "invalid amount";
    return;
  }
  portENTER_CRITICAL(&dataMux);
  btc.usd = usd;
  btc.valid = true;
  btc.fetchedMs = millis();
  btc.version++;
  portEXIT_CRITICAL(&dataMux);
  lastBtcError = "";
  Serial.printf("Rotation: BTC %.0f USD\n", usd);
}

static void fetchTask(void *)
{
  uint32_t lastWeatherTry = 0, lastBtcTry = 0;
  bool weatherTried = false, btcTried = false;
  for (;;)
  {
    if (WiFi.status() == WL_CONNECTED && settings.enabled)
    {
      const uint32_t now = millis();
      if (settings.showWeather)
      {
        const uint32_t wait = weather.valid ? WEATHER_REFRESH_MS : RETRY_MS;
        if (weatherRefreshRequested || !weatherTried || now - lastWeatherTry > wait)
        {
          weatherRefreshRequested = false;
          weatherTried = true;
          lastWeatherTry = now;
          fetchWeather();
        }
      }
      if (settings.showBtc)
      {
        const uint32_t wait = btc.valid ? BTC_REFRESH_MS : RETRY_MS;
        if (btcRefreshRequested || !btcTried || millis() - lastBtcTry > wait)
        {
          btcRefreshRequested = false;
          btcTried = true;
          lastBtcTry = millis();
          fetchBtc();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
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
// Screens
//----------------------------------------------------------------------------

// Clock face for the info screens: the chosen one, or the time face (0 / invalid).
static uint8_t infoFaceToUse()
{
  const uint8_t f = settings.infoFace;
  if (f >= 1 && f <= tfts.NumberOfClockFaces)
    return f;
  return tfts.current_graphic;
}

// Temporarily switches tfts.current_graphic so clock face digits/symbols come from the info face.
struct FaceSwitch
{
  uint8_t saved;
  FaceSwitch() : saved(tfts.current_graphic) { tfts.current_graphic = infoFaceToUse(); }
  ~FaceSwitch() { tfts.current_graphic = saved; }
};

void InfoRotation::drawWeather()
{
  FaceSwitch faceSwitch;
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
  FaceSwitch faceSwitch;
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

bool InfoRotation::consumeTimeRedraw()
{
  const bool r = timeRedrawPending;
  timeRedrawPending = false;
  return r;
}

void InfoRotation::loop(bool menuIdle, bool displaysOn)
{
  startServerIfPossible();
  if (serverStarted)
    server.handleClient();

  if (!settings.enabled || !menuIdle || !displaysOn)
  {
    if (current != SCREEN_TIME)
      showScreen(SCREEN_TIME);
    screenStartMs = millis(); // restart the time screen period when rotation resumes
    return;
  }

  if (millis() - screenStartMs >= (uint32_t)settings.seconds * 1000UL)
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

static const char ROT_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>IPSTube</title>
<style>body{font-family:sans-serif;max-width:420px;margin:16px auto;padding:0 12px;background:#111;color:#eee}
input,button{font-size:16px;padding:6px;margin:4px 0}label{display:block;margin:6px 0}
fieldset{border:1px solid #444;border-radius:8px;margin:12px 0}#res div{cursor:pointer;padding:4px;border-bottom:1px solid #333}</style>
</head><body><h2>IPSTube – rotace</h2><pre id="st"></pre>
<fieldset><legend>Ciferník</legend><select id="face" onchange="post('/api/face',{index:face.value})"></select></fieldset>
<fieldset><legend>Rotace</legend>
<label><input type="checkbox" id="en"> Zapnuto</label>
<label>Sekund na obrazovku <input type="number" id="sec" min="3" max="600" style="width:80px"></label>
<label><input type="checkbox" id="wx"> Počasí</label><label><input type="checkbox" id="btc"> Bitcoin</label>
<button onclick="saveRot()">Uložit</button></fieldset>
<fieldset><legend>Město pro počasí</legend><div id="city"></div>
<input id="q" placeholder="Hledat město"><button onclick="find()">Hledat</button><div id="res"></div></fieldset>
<script>
let s={};
async function load(){s=await (await fetch('/api/status')).json();
face.innerHTML='';s.faces.forEach((n,i)=>{const o=document.createElement('option');o.value=i+1;o.textContent=(i+1)+' '+n;o.selected=(i+1)==s.face;face.appendChild(o);});
en.checked=s.rotation.enabled;sec.value=s.rotation.seconds;wx.checked=s.rotation.weather;btc.checked=s.rotation.btc;
city.textContent=s.location.city+' ('+s.location.lat.toFixed(3)+', '+s.location.lon.toFixed(3)+')';
st.textContent=JSON.stringify({weather:s.weather,btc:s.btc},null,1);}
async function post(u,d){await fetch(u,{method:'POST',body:new URLSearchParams(d)});load();}
function saveRot(){post('/api/rotation',{enabled:en.checked?1:0,seconds:sec.value,weather:wx.checked?1:0,btc:btc.checked?1:0});}
async function find(){const r=await (await fetch('https://geocoding-api.open-meteo.com/v1/search?count=8&language=cs&name='+encodeURIComponent(q.value))).json();
res.innerHTML='';(r.results||[]).forEach(c=>{const d=document.createElement('div');d.textContent=c.name+', '+(c.admin1||'')+', '+(c.country||'');
d.onclick=()=>{post('/api/location',{lat:c.latitude,lon:c.longitude,name:c.name});res.innerHTML='';};res.appendChild(d);});}
load();
</script></body></html>)HTML";

static void sendJson(int code, JsonDocument &doc)
{
  String out;
  serializeJson(doc, out);
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(code, "application/json", out);
}

static void handleStatus()
{
  JsonDocument doc;
  doc["device"] = UniqueDeviceName;
  doc["firmware"] = FIRMWARE_VERSION;
  doc["rotation_api"] = 1;
  JsonObject rot = doc["rotation"].to<JsonObject>();
  rot["enabled"] = settings.enabled;
  rot["seconds"] = settings.seconds;
  rot["weather"] = settings.showWeather;
  rot["btc"] = settings.showBtc;
  doc["face"] = tfts.current_graphic;
  doc["info_face"] = infoFaceToUse();
  JsonObject set = doc["settings"].to<JsonObject>();
  set["brightness"] = tfts.dimming;
  set["display_on"] = tfts.isEnabled();
  set["twelve_hour"] = uclock.getTwelveHour();
  JsonObject led = set["led"].to<JsonObject>();
  led["power"] = backlights.getPower();
  led["pattern"] = (int)backlights.getPattern();
  JsonArray pats = led["patterns"].to<JsonArray>();
  for (uint8_t i = 0; i < Backlights::num_patterns; i++)
    pats.add(Backlights::patterns_str[i]);
  led["hue"] = (int)lroundf(backlights.phaseToHue(backlights.getColorPhase()));
  led["intensity"] = backlights.getIntensity();
  led["max_intensity"] = 7;
  JsonArray faces = doc["faces"].to<JsonArray>();
  for (uint8_t i = 1; i <= tfts.NumberOfClockFaces; i++)
    faces.add(tfts.clockFaceToName(i));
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
  if (lastWeatherError.length())
    wj["error"] = lastWeatherError;
  JsonObject bj = doc["btc"].to<JsonObject>();
  bj["valid"] = b.valid;
  if (b.valid)
  {
    bj["usd"] = b.usd;
    bj["age_s"] = (millis() - b.fetchedMs) / 1000;
  }
  if (lastBtcError.length())
    bj["error"] = lastBtcError;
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
  portENTER_CRITICAL(&dataMux);
  settings.enabled = argBool("enabled", settings.enabled);
  settings.showWeather = argBool("weather", settings.showWeather);
  settings.showBtc = argBool("btc", settings.showBtc);
  if (server.hasArg("seconds"))
    settings.seconds = constrain(server.arg("seconds").toInt(), ROT_MIN_SECONDS, ROT_MAX_SECONDS);
  if (server.hasArg("info_face"))
    settings.infoFace = (uint8_t)constrain(server.arg("info_face").toInt(), 0, MAX_CLOCK_FACES);
  portEXIT_CRITICAL(&dataMux);
  saveSettings();
  infoRotation.redraw();
  handleStatus();
}

static void handleLocation()
{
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
  if (server.hasArg("led_intensity"))
  {
    backlights.setIntensity(constrain(server.arg("led_intensity").toInt(), 0, 7));
    configChanged = true;
  }
  if (configChanged)
    stored_config.save();
  handleStatus();
}

static void handleRefresh()
{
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
  server.on("/api/settings", HTTP_POST, handleSettings);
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

void InfoRotation::begin()
{
  loadSettings();
  if (settings.infoFace == 255)
    settings.infoFace = (tfts.NumberOfClockFaces >= 10) ? 10 : 0;
  current = SCREEN_TIME;
  screenStartMs = millis();
  xTaskCreatePinnedToCore(fetchTask, "rotFetch", 8192, nullptr, 1, nullptr, 0);
  Serial.printf("Rotation: %s, %u s, weather %d, btc %d, city %s\n", settings.enabled ? "on" : "off",
                settings.seconds, settings.showWeather, settings.showBtc, settings.city);
}

#endif // INFO_ROTATION
