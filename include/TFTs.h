#ifndef TFTS_H
#define TFTS_H

#define FS_NO_GLOBALS
#include <FS.h>
#include <LittleFS.h>
#include "GLOBAL_DEFINES.h"
#include <TFT_eSPI.h>
#include "ChipSelect.h"

// Maximum number of clock faces (image sets 10.bmp..19.bmp, 20.bmp.., ...). File index = face * 10 + digit must fit uint8_t.
#define MAX_CLOCK_FACES 12

class TFTs : public TFT_eSPI
{
public:
  TFTs() : TFT_eSPI(), chip_select(), TFTsEnabled(false)
  {
#ifndef HARDWARE_IPSTUBE_CLOCK
    for (uint8_t digit = 0; digit < NUM_DIGITS; digit++)
      digits[digit] = 0;
#endif
  }

  // no == Do not send to TFT. yes == Send to TFT if changed. force == Send to TFT.
  enum show_t
  {
    no,
    yes,
    force
  };
  // A digit of 0xFF means blank the screen.
  const static uint8_t blanked = 255;

  uint8_t dimming = 255; // amount of dimming graphics
  uint8_t current_graphic = 1;

  void begin();
  void reinit();
  // Full re-initialisation of all displays (reset pulse + init commands to every display),
  // also when they are on. Used after a crash/watchdog start and on request (diagnostics).
  void hardReinit();
  void clear();
  void showNoWifiStatus();
  void showNoMqttStatus();

  void setDigit(uint8_t digit, uint8_t value, show_t show = yes);
  uint8_t getDigit(uint8_t digit) { return digits[digit]; }

  void showAllDigits()
  {
    for (uint8_t digit = 0; digit < NUM_DIGITS; digit++)
      showDigit(digit);
  }
  void showDigit(uint8_t digit);

  // Controls the power to all displays
  void enableAllDisplays();
  void disableAllDisplays();
  void toggleAllDisplays();
  bool isEnabled() { return TFTsEnabled; }

  // Unified display controller (type selected at compile time via #ifdef inside ChipSelect).
  ChipSelect chip_select;

  uint8_t NumberOfClockFaces = 0;
  void LoadNextImage();
  void InvalidateImageInBuffer(); // force reload from Flash with new dimming settings

  // Diagnostics of failing image loads (clock face BMPs from LittleFS), read by the rotation module.
  uint16_t imageFailStreak = 0; // failed loads in a row (0 after a good one)
  uint32_t imageFailTotal = 0;
  char imageFailFile[24] = "";
  char imageFailReason[32] = "";
  uint32_t imageRetryOk = 0; // loads that failed once and worked on the retry
  char imageRetryFile[24] = "";
  char imageRetryReason[32] = "";
  void ProcessUpdatedDimming();

  String clockFaceToName(uint8_t clockFace);
  uint8_t nameToClockFace(String name);

  // Draw a BMP file from LittleFS on the selected display; false if missing or unsupported (CLK builds).
  bool DrawImageFile(const char *path);

  // Re-scan the clock faces after files were added/removed at runtime (online library).
  void ReloadClockFaces()
  {
    NumberOfClockFaces = CountNumberOfClockFaces();
    loadClockFacesNames();
    FileInBuffer = 255; // the buffered image may belong to a renumbered face
  }

private:
  uint8_t digits[NUM_DIGITS];
  bool TFTsEnabled = false;

  bool FileExists(const char *path);
  int8_t CountNumberOfClockFaces();
  bool LoadImageIntoBuffer(uint8_t file_index);
  bool LoadImageFileIntoBuffer(const char *filename);     // one retry on failure
  bool LoadImageFileIntoBufferOnce(const char *filename);
  bool imageError(const char *reason) { pendingImageError = reason; return false; }
  const char *pendingImageError = "";
  bool noteImageFail(const char *filename, const char *reason); // always returns false
  void DrawImage(uint8_t file_index);
  uint16_t read16(fs::File &f);
  uint32_t read32(fs::File &f);

  static uint16_t UnpackedImageBuffer[TFT_HEIGHT][TFT_WIDTH];
  uint8_t FileInBuffer = 255; // invalid, always load first image
  uint8_t NextFileRequired = 0;

  String patterns_str[MAX_CLOCK_FACES] = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12"};
  void loadClockFacesNames();
};

extern TFTs tfts;

#endif // TFTS_H
