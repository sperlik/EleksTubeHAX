#ifndef INFO_ROTATION_H
#define INFO_ROTATION_H

/*
 * Info rotation mode (IPSTube only):
 * the six displays cycle between TIME -> WEATHER -> BTC price every N seconds.
 *
 * - Weather: Open-Meteo (no API key), current temperature, humidity, precipitation, weather code.
 * - BTC: Coinbase spot price BTC-USD (no API key), shown as thousands of USD with one decimal ($59.5K).
 * - Data is fetched in a background FreeRTOS task, so the clock keeps ticking during HTTPS requests.
 * - Settings are stored in NVS namespace "hax_rot" and changed via a small HTTP API on port 80
 *   (used by the companion Android app) or the page at http://<clock-ip>/.
 *
 * Display layout (D1 = leftmost display):
 *   WEATHER: D1 icon | D2-D3 temperature (clock face digits) | D4 °C | D5 humidity | D6 precipitation
 *   BTC:     D1 hundreds or "$" | D2-D3 digits | D4 "." | D5 tenths | D6 "K"
 */

#include "GLOBAL_DEFINES.h"

#if defined(HARDWARE_IPSTUBE_CLOCK)
#define INFO_ROTATION
#endif

#ifdef INFO_ROTATION

#include <Arduino.h>

class InfoRotation
{
public:
  enum Screen : uint8_t
  {
    SCREEN_TIME = 0,
    SCREEN_WEATHER = 1,
    SCREEN_BTC = 2,
    SCREEN_COUNT = 3
  };

  // Call once at the end of setup() (after WiFi and the displays are initialised).
  void begin();

  // Call every main loop iteration. menuIdle: the clock menu is not active. displaysOn: TFTs enabled.
  void loop(bool menuIdle, bool displaysOn);

  // True while the time screen is shown (main loop then draws the clock digits as usual).
  bool showingTime() const { return current == SCREEN_TIME; }

  // True when the time screen is drawn by this module (seconds hidden: HH : MM + weather icon).
  // The main loop must then NOT call updateClockDisplay().
  bool drawsTime() const;

  // True once after switching back to the time screen -> main loop must redraw all digits (force).
  bool consumeTimeRedraw();

  // The setup portal also uses port 80: stop our web server before the portal starts.
  void stopServer();

  // Clock face change requested via the HTTP API (1..n), 0 = none. Main loop applies it.
  int8_t takeFaceRequest();

  // Redraw the current screen (e.g. after the clock face changed).
  void redraw();

  // Called at the start of updateClockDisplay(): returns true when this module draws the displays right now
  // (info screen, or time without seconds) - then the normal 6-digit clock must not be drawn over it.
  bool interceptClockDraw(bool force);

  // Night dimming decision with minute precision: fixed times, or after sunset / until sunrise
  // at the weather location (computed locally from latitude/longitude, no internet needed).
  bool isNightNow();

private:
  Screen current = SCREEN_TIME;
  uint32_t screenStartMs = 0;
  bool timeRedrawPending = false;
  uint32_t drawnWeatherVersion = 0;
  uint32_t drawnBtcVersion = 0;
  bool serverStarted = false;
  bool serverStopped = false;
  bool lastMenuIdle = true;
  bool lastDisplaysOn = true;
  bool colonOn = false;
  int8_t colonSecond = -1;
  uint32_t timeIconVersion = 0;

  Screen nextScreen() const;
  void showScreen(Screen s);
  void drawWeather();
  void drawBtc();
  void drawTimeNoSeconds(bool force);
  void startServerIfPossible();
};

extern InfoRotation infoRotation;

#endif // INFO_ROTATION
#endif // INFO_ROTATION_H
