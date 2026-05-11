#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Arduino_GFX_Library.h>
#include <EEPROM.h>
#include <pico/bootrom.h>
#include <ctype.h>
#include <string.h>
#include <math.h>
#include <QMI8658.h>

#include "CST816D.h"

// -----------------------------
// Hardware pin configuration
// -----------------------------
// Adjust these pins to match your RP2350 board wiring.
// SpotPear RP2350-Touch-LCD-1.28 pin definitions
static constexpr int PIN_TFT_CS  =  9;
static constexpr int PIN_TFT_DC  =  8;
static constexpr int PIN_TFT_RST = 13;
static constexpr int PIN_TFT_SCK = 10;
static constexpr int PIN_TFT_MOSI = 11;
static constexpr int PIN_TFT_BL  = 25;

static constexpr int PIN_TOUCH_SDA =  6;
static constexpr int PIN_TOUCH_SCL =  7;
static constexpr int PIN_TOUCH_RST = 22;
static constexpr int PIN_TOUCH_INT = 21;

static constexpr int PIN_BAT_ADC = 29;

// ADC reference and divider values for battery measurement.
// If your board uses a different divider, update these values.
static constexpr float ADC_REF_VOLTAGE = 3.3f;
static constexpr int ADC_MAX = 4095;
static constexpr float BATTERY_DIVIDER_RATIO = 2.0f;
static constexpr float BATTERY_EMPTY_VOLTAGE = 3.20f;
static constexpr float BATTERY_LOW_VOLTAGE = 3.55f;
static constexpr float BATTERY_NOMINAL_VOLTAGE = 3.70f;
static constexpr float BATTERY_FULL_VOLTAGE = 4.20f;
static constexpr int BATTERY_LOW_PERCENT = 15;
static constexpr int BATTERY_CRITICAL_PERCENT = 5;
static constexpr uint32_t HEALTH_LOG_INTERVAL_MS = 10000;
static constexpr uint32_t UI_INTERVAL_CLOCK_MS = 100;
static constexpr uint32_t UI_INTERVAL_BATTERY_MS = 140;
static constexpr uint32_t UI_INTERVAL_TOUCH_MS = 25;
static constexpr uint32_t UI_INTERVAL_GYRO_MS = 25;
static constexpr size_t EEPROM_SIZE_BYTES = 64;
static constexpr uint32_t CLOCK_SAVE_MAGIC = 0x54494D45;

static constexpr int SCREEN_W = 240;
static constexpr int SCREEN_H = 240;
static constexpr int DISPLAY_CENTER_X = SCREEN_W / 2;
static constexpr int DISPLAY_CENTER_Y = SCREEN_H / 2;
static constexpr int DISPLAY_RADIUS = 119;
static constexpr uint8_t DISPLAY_ROTATION = 0;
// GC9A01 panel memory alignment offsets. Tune if image is shifted.
static constexpr uint8_t DISPLAY_COL_OFFSET = 0; // add to x coordinates when drawing
static constexpr uint8_t DISPLAY_ROW_OFFSET = 0; // add to y coordinates when drawing
static constexpr int UI_SHIFT_X = 0;
static constexpr int VISUAL_CENTER_X = DISPLAY_CENTER_X + UI_SHIFT_X;
static constexpr int SAFE_INSET = 30;
static constexpr int CONTENT_X = 26;
static constexpr int CONTENT_Y = 68;
static constexpr int CONTENT_W = 164;
static constexpr int CONTENT_H = 130;

static constexpr uint16_t COLOR_BLACK = 0x0000;
static constexpr uint16_t COLOR_WHITE = 0xFFFF;
static constexpr uint16_t COLOR_RED = 0xF800;
static constexpr uint16_t COLOR_GREEN = 0x07E0;
static constexpr uint16_t COLOR_YELLOW = 0xFFE0;
static constexpr uint16_t COLOR_CYAN = 0x07FF;
static constexpr uint16_t COLOR_MIDBLUE = 0x04FF;
static constexpr uint16_t COLOR_ORANGE_MID_DARK = 0xFA40;
static constexpr uint16_t COLOR_DARKGREY = 0x7BEF;
static constexpr uint16_t COLOR_LIGHTGREY = 0xC618;

// -----------------------------
// Touch calibration + orientation
// -----------------------------
// These raw limits are typical CST816 values. Adjust to your panel if needed.
static constexpr int TOUCH_RAW_X_MIN = 0;
static constexpr int TOUCH_RAW_X_MAX = 239;
static constexpr int TOUCH_RAW_Y_MIN = 0;
static constexpr int TOUCH_RAW_Y_MAX = 239;
static constexpr bool TOUCH_SWAP_XY = false;
static constexpr bool TOUCH_INVERT_X = false;
static constexpr bool TOUCH_INVERT_Y = false;

enum UiPage : uint8_t {
  PageClock = 0,
  PageBattery = 1,
  PageTouch = 2,
  PageGyro = 3,
  PageStopwatch = 4,
  PageCount = 5
};

enum SettingsMenuOption : uint8_t {
  SettingsNone = 0,
  SettingsClockAdjust = 1,
  SettingsCount = 2
};

Arduino_DataBus *bus = nullptr;
Arduino_GFX *gfx = nullptr;

CST816D touch(PIN_TOUCH_SDA, PIN_TOUCH_SCL, PIN_TOUCH_RST, PIN_TOUCH_INT, &Wire1);
QMI8658 imu;
bool imuReady = false;

static uint32_t lastUiUpdateMs = 0;
static uint32_t lastSwipeMs = 0;
static uint32_t lastSerialStatusMs = 0;
static int lastSavedClockMinute = -1;
static uint32_t clockBaseMillis = 0;
static int32_t clockBaseSeconds = 12 * 3600;
static char serialCmdBuf[32] = {0};
static size_t serialCmdLen = 0;
static UiPage activePage = PageClock;
static UiPage lastDrawnPage = PageCount;
static bool controlPanelVisible = false;
static int settingsMenuSelected = SettingsNone;
static int clockMode = 0;
static int dragStartY = -1;
static int currentDragY = -1;
static uint32_t dragStartTime = 0;
static bool dropdownPreviewVisible = false;
static int dropdownPreviewHeight = 0;
static int dropdownPreviewTargetHeight = 0;
static uint32_t lastDropdownAnimMs = 0;
static int dropdownLastDrawnHeight = 0;
static bool touchDownActive = false;
static int touchStartX = -1;
static int touchStartY = -1;
static int touchLastRawX = -1;
static int touchLastRawY = -1;
static bool touchMoved = false;

// Cached UI values to avoid full-screen redraw flicker.
static int lastClockMinute = -1;
static int lastClockSecond = -1;
static int lastClockPct = -1;
static int lastBatteryPct = -1;
static int lastBatteryCentivolts = -1;
static int lastBatteryWarnLevel = -1;
static int lastTouchRawX = -1;
static int lastTouchRawY = -1;
static int lastTouchMapX = -1;
static int lastTouchMapY = -1;
static int lastTouchGesture = -1;
static int lastTouchState = -1;
static int lastTouchDotX = -1;
static int lastTouchDotY = -1;
static int lastGyroAx10 = 32767;
static int lastGyroAy10 = 32767;
static int lastGyroAz10 = 32767;
static int lastGyroGx10 = 32767;
static int lastGyroGy10 = 32767;
static int lastGyroGz10 = 32767;
static int lastGyroTemp10 = 32767;
static bool gyroFilterInitialized = false;
static float filtAccelX = 0.0f;
static float filtAccelY = 0.0f;
static float filtAccelZ = 0.0f;
static float filtGyroX = 0.0f;
static float filtGyroY = 0.0f;
static float filtGyroZ = 0.0f;
static float filtTemp = 0.0f;
static int settingsEditHour = 12;
static int settingsEditMinute = 0;
static bool settingsTouchLatch = false;
static int settingsClockAdjustMode = 0;
static bool batteryFilterInitialized = false;
static float filteredBatteryVoltage = BATTERY_NOMINAL_VOLTAGE;
static bool analogFaceDrawn = false;
static bool stopwatchRunning = false;
static uint32_t stopwatchAccumulatedMs = 0;
static uint32_t stopwatchStartMs = 0;
static constexpr int STOPWATCH_MAX_LAPS = 32;
static constexpr int STOPWATCH_VISIBLE_LAPS = 4;
static uint32_t stopwatchLapsMs[STOPWATCH_MAX_LAPS] = {0};
static int stopwatchLapCount = 0;
static int stopwatchLapScrollOffset = 0;
static bool stopwatchLapDragging = false;
static int stopwatchLapDragStartY = -1;
static int stopwatchLapDragStartScroll = 0;
static int lastStopwatchCentisecond = -1;

struct SavedClockState {
  uint32_t magic;
  uint32_t savedSeconds;
};

uint32_t currentClockSeconds();
void setClockTime(int hour, int minute, int second);
void updateClockPage();
uint32_t currentStopwatchMs();
void drawStopwatchMainTime(uint32_t ms);
void drawStopwatchLapLines();
void drawStopwatchButtons();
void handleStopwatchLapScroll(uint16_t rawX, uint16_t rawY, bool touched);

float lowPass(float prev, float current, float alpha) {
  return (prev * (1.0f - alpha)) + (current * alpha);
}

void resetUiCaches() {
  lastClockMinute = -1;
  lastClockSecond = -1;
  lastClockPct = -1;
  lastBatteryPct = -1;
  lastBatteryCentivolts = -1;
  lastBatteryWarnLevel = -1;
  lastTouchRawX = -1;
  lastTouchRawY = -1;
  lastTouchMapX = -1;
  lastTouchMapY = -1;
  lastTouchGesture = -1;
  lastTouchState = -1;
  lastTouchDotX = -1;
  lastTouchDotY = -1;
  lastGyroAx10 = 32767;
  lastGyroAy10 = 32767;
  lastGyroAz10 = 32767;
  lastGyroGx10 = 32767;
  lastGyroGy10 = 32767;
  lastGyroGz10 = 32767;
  lastGyroTemp10 = 32767;
  gyroFilterInitialized = false;
  filtAccelX = 0.0f;
  filtAccelY = 0.0f;
  filtAccelZ = 0.0f;
  filtGyroX = 0.0f;
  filtGyroY = 0.0f;
  filtGyroZ = 0.0f;
  filtTemp = 0.0f;
  analogFaceDrawn = false;
  lastStopwatchCentisecond = -1;
  stopwatchLapDragging = false;
  stopwatchLapDragStartY = -1;
  stopwatchLapDragStartScroll = 0;
}

bool saveClockStateToEeprom() {
  SavedClockState state = {CLOCK_SAVE_MAGIC, currentClockSeconds()};
  EEPROM.put(0, state);
  return EEPROM.commit();
}

bool loadClockStateFromEeprom() {
  SavedClockState state = {0, 0};
  EEPROM.get(0, state);
  if (state.magic != CLOCK_SAVE_MAGIC || state.savedSeconds >= 86400UL) {
    return false;
  }

  setClockTime(
      static_cast<int>((state.savedSeconds / 3600UL) % 24UL),
      static_cast<int>((state.savedSeconds / 60UL) % 60UL),
      static_cast<int>(state.savedSeconds % 60UL));
  lastSavedClockMinute = static_cast<int>((state.savedSeconds / 60UL) % 1440UL);
  return true;
}

uint32_t currentClockSeconds() {
  uint32_t elapsedSeconds = (millis() - clockBaseMillis) / 1000;
  int32_t totalSeconds = (clockBaseSeconds + static_cast<int32_t>(elapsedSeconds)) % 86400;
  if (totalSeconds < 0) {
    totalSeconds += 86400;
  }
  return static_cast<uint32_t>(totalSeconds);
}

void setClockTime(int hour, int minute, int second) {
  hour = (hour % 24 + 24) % 24;
  minute = (minute % 60 + 60) % 60;
  second = (second % 60 + 60) % 60;
  clockBaseSeconds = hour * 3600 + minute * 60 + second;
  clockBaseMillis = millis();
  lastClockMinute = -1;
  lastClockSecond = -1;
  lastSavedClockMinute = -1;
}

void syncSettingsEditTimeFromClock() {
  uint32_t seconds = currentClockSeconds();
  settingsEditHour = static_cast<int>((seconds / 3600) % 24);
  settingsEditMinute = static_cast<int>((seconds / 60) % 60);
}

int centeredXForText(const char *text, uint8_t textSize) {
  int16_t x1 = 0, y1 = 0;
  uint16_t w = 0, h = 0;
  gfx->setTextSize(textSize);
  gfx->getTextBounds(text, 0, 0, &x1, &y1, &w, &h);
  int x = VISUAL_CENTER_X - (static_cast<int>(w) / 2);
  if (x < 0) {
    x = 0;
  }
  return x;
}

void drawCenteredText(int y, const char *text, uint8_t textSize, uint16_t color) {
  int x = centeredXForText(text, textSize);
  gfx->setTextSize(textSize);
  gfx->setTextColor(color);
  gfx->setCursor(x, y);
  gfx->print(text);
}

void processSerialCommand(const char *cmd) {
  if (strcmp(cmd, "bootsel") == 0 || strcmp(cmd, "uf2") == 0) {
    Serial.println("Entering BOOTSEL...");
    Serial.flush();
    delay(50);
    reset_usb_boot(0, 0);
    return;
  }

  if (strcmp(cmd, "help") == 0) {
    Serial.println("Commands: help, bootsel, uf2");
    return;
  }

  Serial.print("Unknown cmd: ");
  Serial.println(cmd);
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      if (serialCmdLen > 0) {
        serialCmdBuf[serialCmdLen] = '\0';
        processSerialCommand(serialCmdBuf);
        serialCmdLen = 0;
      }
      continue;
    }

    if (serialCmdLen < (sizeof(serialCmdBuf) - 1)) {
      serialCmdBuf[serialCmdLen++] = static_cast<char>(tolower(static_cast<unsigned char>(ch)));
    }
  }
}

int mapRawToScreen(int raw, int inMin, int inMax, int outMax) {
  if (inMax <= inMin) {
    return 0;
  }

  int clamped = constrain(raw, inMin, inMax);
  return map(clamped, inMin, inMax, 0, outMax);
}

void mapTouchRawToScreen(uint16_t rawX, uint16_t rawY, int &sx, int &sy) {
  int x = mapRawToScreen(rawX, TOUCH_RAW_X_MIN, TOUCH_RAW_X_MAX, SCREEN_W - 1);
  int y = mapRawToScreen(rawY, TOUCH_RAW_Y_MIN, TOUCH_RAW_Y_MAX, SCREEN_H - 1);

  if (TOUCH_SWAP_XY) {
    int t = x;
    x = y;
    y = t;
  }
  if (TOUCH_INVERT_X) {
    x = (SCREEN_W - 1) - x;
  }
  if (TOUCH_INVERT_Y) {
    y = (SCREEN_H - 1) - y;
  }

  sx = constrain(x, 0, SCREEN_W - 1);
  sy = constrain(y, 0, SCREEN_H - 1);
}

float readBatteryVoltage() {
  constexpr int BATTERY_SAMPLE_COUNT = 8;
  uint32_t rawTotal = 0;
  for (int sample = 0; sample < BATTERY_SAMPLE_COUNT; ++sample) {
    rawTotal += static_cast<uint32_t>(analogRead(PIN_BAT_ADC));
  }

  float rawAverage = static_cast<float>(rawTotal) / BATTERY_SAMPLE_COUNT;
  float adcVoltage = (rawAverage / ADC_MAX) * ADC_REF_VOLTAGE;
  float measuredVoltage = adcVoltage * BATTERY_DIVIDER_RATIO;

  if (!batteryFilterInitialized) {
    filteredBatteryVoltage = measuredVoltage;
    batteryFilterInitialized = true;
  } else {
    filteredBatteryVoltage = lowPass(filteredBatteryVoltage, measuredVoltage, 0.18f);
  }

  return filteredBatteryVoltage;
}

int batteryPercentFromVoltage(float vbat) {
  // Piecewise Li-ion approximation for more realistic percentage behavior.
  if (vbat <= BATTERY_EMPTY_VOLTAGE) return 0;
  if (vbat <= 3.50f) return static_cast<int>((vbat - BATTERY_EMPTY_VOLTAGE) / 0.30f * 10.0f);
  if (vbat <= 3.70f) return 10 + static_cast<int>((vbat - 3.50f) / 0.20f * 20.0f);
  if (vbat <= 3.85f) return 30 + static_cast<int>((vbat - 3.70f) / 0.15f * 30.0f);
  if (vbat <= 4.00f) return 60 + static_cast<int>((vbat - 3.85f) / 0.15f * 20.0f);
  if (vbat <= BATTERY_FULL_VOLTAGE) return 80 + static_cast<int>((vbat - 4.00f) / 0.20f * 20.0f);
  return 100;
}

int batteryWarningLevel(float vbat, int pct) {
  if (pct <= BATTERY_CRITICAL_PERCENT || vbat <= 3.35f) {
    return 2;
  }
  if (pct <= BATTERY_LOW_PERCENT || vbat <= BATTERY_LOW_VOLTAGE) {
    return 1;
  }
  return 0;
}

void drawPageDots(UiPage page) {
  int baseX = VISUAL_CENTER_X - 24;
  for (int i = 0; i < PageCount; i++) {
    uint16_t c = (i == page) ? COLOR_CYAN : COLOR_DARKGREY;
    gfx->fillCircle(baseX + i * 16, 215, 4, c);
  }
}

void drawHeader(const char *title, UiPage page) {
  gfx->fillScreen(COLOR_BLACK);
  drawCenteredText(22, title, 2, COLOR_WHITE);
  drawPageDots(page);
}

void drawBatteryIcon(int x, int y, int w, int h, int pct) {
  int bodyW = w - 4;
  gfx->fillRect(x, y, bodyW, h, COLOR_DARKGREY);
  gfx->fillRect(x + bodyW, y + (h / 3), 4, h / 3, COLOR_DARKGREY);

  int fillW = map(pct, 0, 100, 0, bodyW - 4);
  uint16_t fillColor = (pct > 35) ? COLOR_GREEN : ((pct > 15) ? COLOR_YELLOW : COLOR_RED);
  if (fillW > 0) {
    gfx->fillRect(x + 2, y + 2, fillW, h - 4, fillColor);
  }

  char pctStr[5];
  snprintf(pctStr, sizeof(pctStr), "%d%%", pct);
  gfx->setTextSize(0);
  gfx->setTextColor(COLOR_BLACK);
  gfx->setCursor(x + 6, y + 2);
  gfx->print(pctStr);
}

void drawAnalogClock() {
  const float PI_F = 3.1415926f;
  int cx = VISUAL_CENTER_X;
  int cy = DISPLAY_CENTER_Y;
  int radius = 112;

  if (!analogFaceDrawn) {
    gfx->fillScreen(COLOR_BLACK);
    // Solid orange frame ring.
    gfx->fillCircle(cx, cy, radius, COLOR_ORANGE_MID_DARK);
    gfx->fillCircle(cx, cy, radius - 23, COLOR_BLACK);

    for (int h = 1; h <= 12; ++h) {
      float a = (h * 30.0f - 90.0f) * PI_F / 180.0f;
      char hourBuf[3];
      snprintf(hourBuf, sizeof(hourBuf), "%d", h);
      int16_t x1 = 0, y1 = 0;
      uint16_t w = 0, hTxt = 0;
      gfx->setTextSize(2);
      gfx->getTextBounds(hourBuf, 0, 0, &x1, &y1, &w, &hTxt);
      // Hour numbers sit inside the orange frame itself.
      int tx = cx + static_cast<int>((radius - 12) * cosf(a)) - static_cast<int>(w) / 2;
      int ty = cy + static_cast<int>((radius - 12) * sinf(a)) - static_cast<int>(hTxt) / 2;
      gfx->setTextColor(COLOR_WHITE);
      gfx->setCursor(tx, ty);
      gfx->print(hourBuf);
    }

    for (int h = 1; h <= 12; ++h) {
      float a = (h * 30.0f - 90.0f) * PI_F / 180.0f;
      int minuteLabel = h * 5;
      char numBuf[4];
      snprintf(numBuf, sizeof(numBuf), "%d", minuteLabel);
      int16_t x1 = 0, y1 = 0;
      uint16_t w = 0, hTxt = 0;
      gfx->setTextSize(1);
      gfx->getTextBounds(numBuf, 0, 0, &x1, &y1, &w, &hTxt);
      // Minute numbers are just inside the frame, under the hour ring.
      int tx = cx + static_cast<int>((radius - 30) * cosf(a)) - static_cast<int>(w) / 2;
      int ty = cy + static_cast<int>((radius - 30) * sinf(a)) - static_cast<int>(hTxt) / 2;
      gfx->setTextColor(COLOR_LIGHTGREY);
      gfx->setCursor(tx, ty);
      gfx->print(numBuf);
    }
    analogFaceDrawn = true;
  }

  // Keep redraw area inside minute ring so frame numerals remain intact.
  gfx->fillCircle(cx, cy, 72, COLOR_BLACK);

  uint32_t totalSeconds = currentClockSeconds();
  uint8_t hh = (totalSeconds / 3600) % 24;
  uint8_t mm = (totalSeconds / 60) % 60;
  uint8_t ss = totalSeconds % 60;

  auto drawOutlinedHand = [&](float angleRad, float lengthScale, uint16_t coreColor, uint16_t outlineColor, int corePx, int outlinePx, bool spikeTip) {
    int endX = cx + static_cast<int>(radius * lengthScale * cosf(angleRad));
    int endY = cy + static_cast<int>(radius * lengthScale * sinf(angleRad));

    // Perpendicular unit vector for simple thick-line emulation.
    float nx = -sinf(angleRad);
    float ny = cosf(angleRad);
    // Draw a thin border around the core: outer width = core + outline.
    int outerPx = corePx + outlinePx;
    for (int i = -outerPx; i <= outerPx; ++i) {
      int ox = static_cast<int>(roundf(nx * i));
      int oy = static_cast<int>(roundf(ny * i));
      gfx->drawLine(cx + ox, cy + oy, endX + ox, endY + oy, outlineColor);
    }

    for (int i = -corePx; i <= corePx; ++i) {
      int ox = static_cast<int>(roundf(nx * i));
      int oy = static_cast<int>(roundf(ny * i));
      gfx->drawLine(cx + ox, cy + oy, endX + ox, endY + oy, coreColor);
    }

    if (spikeTip) {
      // Triangle/pyramid-like hand tip.
      int outerPx = corePx + outlinePx;
      int outerBaseLX = endX + static_cast<int>(roundf(nx * outerPx));
      int outerBaseLY = endY + static_cast<int>(roundf(ny * outerPx));
      int outerBaseRX = endX - static_cast<int>(roundf(nx * outerPx));
      int outerBaseRY = endY - static_cast<int>(roundf(ny * outerPx));
      int outerTipX = endX + static_cast<int>(roundf(cosf(angleRad) * (outerPx + 3)));
      int outerTipY = endY + static_cast<int>(roundf(sinf(angleRad) * (outerPx + 3)));
      gfx->fillTriangle(outerBaseLX, outerBaseLY, outerBaseRX, outerBaseRY, outerTipX, outerTipY, outlineColor);

      int coreBaseLX = endX + static_cast<int>(roundf(nx * corePx));
      int coreBaseLY = endY + static_cast<int>(roundf(ny * corePx));
      int coreBaseRX = endX - static_cast<int>(roundf(nx * corePx));
      int coreBaseRY = endY - static_cast<int>(roundf(ny * corePx));
      int coreTipX = endX + static_cast<int>(roundf(cosf(angleRad) * (corePx + 2)));
      int coreTipY = endY + static_cast<int>(roundf(sinf(angleRad) * (corePx + 2)));
      gfx->fillTriangle(coreBaseLX, coreBaseLY, coreBaseRX, coreBaseRY, coreTipX, coreTipY, coreColor);
    }
  };

  // Tick once per second for a crisp second-hand movement.
  float secAngle = (ss * 6.0f - 90.0f) * PI_F / 180.0f;
  int secX = cx + static_cast<int>(radius * 0.64f * cosf(secAngle));
  int secY = cy + static_cast<int>(radius * 0.64f * sinf(secAngle));
  gfx->drawLine(cx, cy, secX, secY, COLOR_RED);

  float minAngle = ((mm + ss / 60.0f) * 6.0f - 90.0f) * PI_F / 180.0f;
  drawOutlinedHand(minAngle, 0.56f, COLOR_ORANGE_MID_DARK, COLOR_WHITE, 1, 1, true);

  float hourAngle = (((hh % 12) + mm / 60.0f) * 30.0f - 90.0f) * PI_F / 180.0f;
  drawOutlinedHand(hourAngle, 0.38f, COLOR_ORANGE_MID_DARK, COLOR_WHITE, 2, 1, true);

  gfx->fillCircle(cx, cy, 6, COLOR_WHITE);
  gfx->fillCircle(cx, cy, 3, COLOR_BLACK);
}

void drawTallClock(uint8_t hh, uint8_t mm, uint8_t ss) {
  (void)ss;
  char timeBuf[8];
  snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u", hh, mm);

  gfx->fillScreen(COLOR_BLACK);

  int16_t x1 = 0, y1 = 0;
  uint16_t w = 0, h = 0;
  constexpr uint8_t tallSize = 7;
  gfx->setTextSize(tallSize);
  gfx->getTextBounds("88:88", 0, 0, &x1, &y1, &w, &h);

  int tx = VISUAL_CENTER_X - static_cast<int>(w) / 2 - x1;
  int ty = DISPLAY_CENTER_Y - static_cast<int>(h) / 2 - y1;

  gfx->setTextColor(COLOR_MIDBLUE);
  gfx->setCursor(tx, ty);
  gfx->print(timeBuf);
}

void drawClockPageStatic() {
  gfx->fillScreen(COLOR_BLACK);
  if (clockMode == 0) {
    drawCenteredText(44, "Na baba ti chasovnika v2", 1, COLOR_WHITE);
  }
  if (clockMode == 0) {
    drawCenteredText(146, "Plashtam s karta", 2, COLOR_LIGHTGREY);
    drawCenteredText(170, "ALWAYS", 2, COLOR_LIGHTGREY);
  }
  if (clockMode == 0) {
    drawPageDots(PageClock);
  }
}

void drawDropdownPreview(int previewHeight) {
  int h = constrain(previewHeight, 8, 130);
  gfx->fillRect(0, 0, SCREEN_W, h, COLOR_LIGHTGREY);
  gfx->drawRoundRect(8, 8, SCREEN_W - 16, h - 10, 12, COLOR_DARKGREY);
  if (h > 36) {
    gfx->setTextSize(1);
    gfx->setTextColor(COLOR_BLACK);
    drawCenteredText(18, "Control Panel", 1, COLOR_BLACK);
    drawCenteredText(34, "release to open", 1, COLOR_DARKGREY);
  }
}

void updateDropdownPreviewAnimation() {
  if (!dropdownPreviewVisible) {
    return;
  }

  uint32_t now = millis();
  if (now - lastDropdownAnimMs < 4) {
    return;
  }
  lastDropdownAnimMs = now;

  int diff = dropdownPreviewTargetHeight - dropdownPreviewHeight;
  if (diff == 0) {
    return;
  }

  int step = (abs(diff) > 32) ? 18 : 10;
  if (diff > 0) {
    dropdownPreviewHeight = min(dropdownPreviewHeight + step, dropdownPreviewTargetHeight);
  } else {
    dropdownPreviewHeight = max(dropdownPreviewHeight - step, dropdownPreviewTargetHeight);
  }

  // Draw only dropdown overlay to avoid full-screen redraw flicker.
  if (dropdownPreviewHeight > dropdownLastDrawnHeight) {
    gfx->fillRect(0, dropdownLastDrawnHeight, SCREEN_W, dropdownPreviewHeight - dropdownLastDrawnHeight, COLOR_LIGHTGREY);
  }
  drawDropdownPreview(dropdownPreviewHeight);
  dropdownLastDrawnHeight = dropdownPreviewHeight;
}

void drawBatteryPageStatic() {
  drawHeader("BATTERY", PageBattery);
  drawCenteredText(48, "1S LiPo status", 1, COLOR_LIGHTGREY);
}

void drawTouchPageStatic() {
  drawHeader("TOUCH", PageTouch);
  drawCenteredText(48, "Touch diagnostics", 1, COLOR_LIGHTGREY);
}

void drawGyroPageStatic() {
  drawHeader("GYRO", PageGyro);
  drawCenteredText(48, imuReady ? "QMI8658 live" : "QMI8658 offline", 1, COLOR_LIGHTGREY);
}

void drawStopwatchPageStatic() {
  drawHeader("STOPWATCH", PageStopwatch);
  drawStopwatchMainTime(currentStopwatchMs());
  drawStopwatchButtons();
  drawStopwatchLapLines();
}

void drawSettingsButton(int x, int y, int w, int h, const char *label, uint16_t color) {
  gfx->drawRoundRect(x, y, w, h, 8, color);
  gfx->drawRoundRect(x + 1, y + 1, w - 2, h - 2, 8, color);
  int16_t x1 = 0, y1 = 0;
  uint16_t textW = 0, textH = 0;
  gfx->setTextSize(2);
  gfx->getTextBounds(label, 0, 0, &x1, &y1, &textW, &textH);
  int textX = x + (w - static_cast<int>(textW)) / 2;
  int textY = y + (h - static_cast<int>(textH)) / 2 + 2;
  gfx->setTextColor(color);
  gfx->setCursor(textX, textY);
  gfx->print(label);
}

void drawSettingsPageStatic() {
  // Placeholder for settings menu
}

void drawPageStatic(UiPage page) {
  if (page == PageClock) {
    drawClockPageStatic();
  } else if (page == PageBattery) {
    drawBatteryPageStatic();
  } else if (page == PageTouch) {
    drawTouchPageStatic();
  } else if (page == PageGyro) {
    drawGyroPageStatic();
  } else if (page == PageStopwatch) {
    drawStopwatchPageStatic();
  }
}

void drawRoundedIcon(int cx, int cy, int r, const char *label, uint16_t color, bool selected) {
  uint16_t borderColor = selected ? COLOR_CYAN : color;
  gfx->drawCircle(cx, cy, r, borderColor);
  if (selected) {
    gfx->drawCircle(cx, cy, r - 1, borderColor);
  }
  gfx->setTextSize(1);
  gfx->setTextColor(borderColor);
  int16_t x1 = 0, y1 = 0;
  uint16_t w = 0, h = 0;
  gfx->getTextBounds(label, 0, 0, &x1, &y1, &w, &h);
  gfx->setCursor(cx - (w / 2), cy - (h / 2));
  gfx->print(label);
}

uint32_t currentStopwatchMs() {
  if (stopwatchRunning) {
    return stopwatchAccumulatedMs + (millis() - stopwatchStartMs);
  }
  return stopwatchAccumulatedMs;
}

void formatStopwatchTime(uint32_t ms, char *out, size_t outSize) {
  uint32_t totalCs = ms / 10UL;
  uint32_t cs = totalCs % 100UL;
  uint32_t totalSec = totalCs / 100UL;
  uint32_t sec = totalSec % 60UL;
  uint32_t min = totalSec / 60UL;
  snprintf(out, outSize, "%02lu:%02lu.%02lu", static_cast<unsigned long>(min),
           static_cast<unsigned long>(sec), static_cast<unsigned long>(cs));
}

void drawStopwatchMainTime(uint32_t ms) {
  char timeBuf[16];
  formatStopwatchTime(ms, timeBuf, sizeof(timeBuf));
  gfx->fillRect(24, 54, 192, 40, COLOR_BLACK);
  drawCenteredText(64, timeBuf, 3, COLOR_WHITE);
}

void drawStopwatchLapLines() {
  gfx->fillRect(24, 150, 192, 58, COLOR_BLACK);
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_LIGHTGREY);

  int maxScroll = max(0, stopwatchLapCount - STOPWATCH_VISIBLE_LAPS);
  stopwatchLapScrollOffset = constrain(stopwatchLapScrollOffset, 0, maxScroll);

  int y = 154;
  int startIndex = stopwatchLapScrollOffset;
  for (int row = 0; row < STOPWATCH_VISIBLE_LAPS; ++row) {
    int i = startIndex + row;
    if (i >= stopwatchLapCount) {
      break;
    }
    char lapBuf[24];
    char tBuf[16];
    formatStopwatchTime(stopwatchLapsMs[i], tBuf, sizeof(tBuf));
    snprintf(lapBuf, sizeof(lapBuf), "Lap %d %s", i + 1, tBuf);
    drawCenteredText(y, lapBuf, 1, COLOR_LIGHTGREY);
    y += 13;
  }

  // Scroll indicators when some laps are outside the visible window.
  const int arrowCx = 190;
  const int arrowHalfW = 3;
  const int arrowHalfH = 3;
  if (stopwatchLapScrollOffset > 0) {
    int cy = 156;
    gfx->drawLine(arrowCx - arrowHalfW, cy + arrowHalfH, arrowCx, cy - arrowHalfH, COLOR_LIGHTGREY);
    gfx->drawLine(arrowCx, cy - arrowHalfH, arrowCx + arrowHalfW, cy + arrowHalfH, COLOR_LIGHTGREY);
  }
  if (stopwatchLapScrollOffset < maxScroll) {
    int cy = 194;
    gfx->drawLine(arrowCx - arrowHalfW, cy - arrowHalfH, arrowCx, cy + arrowHalfH, COLOR_LIGHTGREY);
    gfx->drawLine(arrowCx, cy + arrowHalfH, arrowCx + arrowHalfW, cy - arrowHalfH, COLOR_LIGHTGREY);
  }
}

void drawStopwatchButtons() {
  // Filled action buttons with white centered labels.
  uint32_t elapsedMs = currentStopwatchMs();
  bool hasElapsed = elapsedMs > 0;
  bool rightEnabled = stopwatchRunning || hasElapsed;

  const char *leftLabel = stopwatchRunning ? "STOP" : (hasElapsed ? "RESUME" : "START");
  const char *rightLabel = stopwatchRunning ? "LAP" : (hasElapsed ? "RESET" : "LAP");

  gfx->fillRoundRect(24, 106, 84, 34, 8, COLOR_MIDBLUE);
  gfx->fillRoundRect(132, 106, 84, 34, 8, rightEnabled ? COLOR_ORANGE_MID_DARK : COLOR_DARKGREY);

  int16_t x1 = 0, y1 = 0;
  uint16_t w = 0, h = 0;

  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_WHITE);

  gfx->getTextBounds(leftLabel, 0, 0, &x1, &y1, &w, &h);
  gfx->setCursor(24 + (84 - static_cast<int>(w)) / 2, 106 + (34 - static_cast<int>(h)) / 2 + 2);
  gfx->print(leftLabel);

  gfx->setTextColor(rightEnabled ? COLOR_WHITE : COLOR_LIGHTGREY);
  gfx->getTextBounds(rightLabel, 0, 0, &x1, &y1, &w, &h);
  gfx->setCursor(132 + (84 - static_cast<int>(w)) / 2, 106 + (34 - static_cast<int>(h)) / 2 + 2);
  gfx->print(rightLabel);
}

void updateControlPanelStopwatchLive() {
  if (!controlPanelVisible || settingsMenuSelected != SettingsNone) {
    return;
  }

  uint32_t ms = currentStopwatchMs();
  int csKey = static_cast<int>(ms / 10UL);
  if (csKey != lastStopwatchCentisecond) {
    drawStopwatchMainTime(ms);
    lastStopwatchCentisecond = csKey;
  }
}

void drawControlPanel() {
  gfx->fillScreen(COLOR_BLACK);
  drawCenteredText(34, "Control Panel", 2, COLOR_WHITE);
  
  drawRoundedIcon(48, 100, 20, "SET", COLOR_CYAN, settingsMenuSelected == SettingsClockAdjust);
  drawRoundedIcon(120, 100, 20, "SW", COLOR_ORANGE_MID_DARK, false);
  drawRoundedIcon(192, 100, 20, "THM", COLOR_GREEN, false);
  
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_LIGHTGREY);
  gfx->setCursor(26, 126);
  gfx->print("Settings");
  gfx->setCursor(104, 126);
  gfx->print("Stopwatch");
  gfx->setCursor(176, 126);
  gfx->print("Theme");

  const char *themeName = (clockMode == 0) ? "Digital" : ((clockMode == 1) ? "Analog" : "Tall");
  char themeLine[24];
  snprintf(themeLine, sizeof(themeLine), "Mode: %s", themeName);
  drawCenteredText(162, themeLine, 1, COLOR_CYAN);
  
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_LIGHTGREY);
  gfx->setCursor(86, 210);
  gfx->print("v Close");
}

void drawSettingsMenu() {
  gfx->fillScreen(COLOR_BLACK);
  drawCenteredText(20, "Settings", 2, COLOR_WHITE);
  
  gfx->fillRect(30, 70, 180, 40, settingsMenuSelected == SettingsClockAdjust ? COLOR_CYAN : COLOR_DARKGREY);
  gfx->setTextSize(1);
  gfx->setTextColor(settingsMenuSelected == SettingsClockAdjust ? COLOR_BLACK : COLOR_WHITE);
  gfx->setCursor(50, 85);
  gfx->print("Adjust Clock");
  
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_LIGHTGREY);
  gfx->setCursor(30, 180);
  gfx->print("Swipe up to go back");
}

void drawClockAdjustPage() {
  gfx->fillScreen(COLOR_BLACK);
  drawCenteredText(20, "Adjust Clock", 2, COLOR_WHITE);
  
  uint32_t seconds = currentClockSeconds();
  int hh = (seconds / 3600) % 24;
  int mm = (seconds / 60) % 60;
  int ss = seconds % 60;
  
  char timeBuf[16];
  snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", hh, mm, ss);
  gfx->fillRoundRect(40, 64, 160, 42, 10, COLOR_DARKGREY);
  drawCenteredText(78, timeBuf, 3, COLOR_CYAN);
  
  gfx->drawRoundRect(24, 122, 60, 34, 8, COLOR_CYAN);
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_CYAN);
  gfx->setCursor(38, 136);
  gfx->print("-hour");
  
  gfx->drawRoundRect(156, 122, 60, 34, 8, COLOR_CYAN);
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_CYAN);
  gfx->setCursor(170, 136);
  gfx->print("+hour");
  
  gfx->drawRoundRect(24, 164, 60, 34, 8, COLOR_GREEN);
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_GREEN);
  gfx->setCursor(32, 178);
  gfx->print("-minute");
  
  gfx->drawRoundRect(156, 164, 60, 34, 8, COLOR_GREEN);
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_GREEN);
  gfx->setCursor(164, 178);
  gfx->print("+minute");

  gfx->fillRoundRect(84, 206, 72, 24, 8, COLOR_CYAN);
  drawCenteredText(213, "SAVE", 1, COLOR_BLACK);
}

void updateGyroPage() {
  if (!imuReady) {
    gfx->setTextSize(1);
    gfx->setTextColor(COLOR_RED);
    gfx->fillRect(CONTENT_X, 72, CONTENT_W, 14, COLOR_BLACK);
    gfx->setCursor(CONTENT_X, 74);
    gfx->print("IMU not responding");
    return;
  }

  QMI8658_Data d;
  if (!imu.readSensorData(d)) {
    gfx->setTextSize(1);
    gfx->setTextColor(COLOR_RED);
    gfx->fillRect(CONTENT_X, 72, CONTENT_W, 14, COLOR_BLACK);
    gfx->setCursor(CONTENT_X, 74);
    gfx->print("Read failed");
    return;
  }

  if (!gyroFilterInitialized) {
    filtAccelX = d.accelX;
    filtAccelY = d.accelY;
    filtAccelZ = d.accelZ;
    filtGyroX = d.gyroX;
    filtGyroY = d.gyroY;
    filtGyroZ = d.gyroZ;
    filtTemp = d.temperature;
    gyroFilterInitialized = true;
  } else {
    constexpr float SMOOTH_ALPHA = 0.08f;
    constexpr float TEMP_ALPHA = 0.05f;
    filtAccelX = lowPass(filtAccelX, d.accelX, SMOOTH_ALPHA);
    filtAccelY = lowPass(filtAccelY, d.accelY, SMOOTH_ALPHA);
    filtAccelZ = lowPass(filtAccelZ, d.accelZ, SMOOTH_ALPHA);
    filtGyroX = lowPass(filtGyroX, d.gyroX, SMOOTH_ALPHA);
    filtGyroY = lowPass(filtGyroY, d.gyroY, SMOOTH_ALPHA);
    filtGyroZ = lowPass(filtGyroZ, d.gyroZ, SMOOTH_ALPHA);
    filtTemp = lowPass(filtTemp, d.temperature, TEMP_ALPHA);
  }

  int ax10 = static_cast<int>(filtAccelX * 10.0f);
  int ay10 = static_cast<int>(filtAccelY * 10.0f);
  int az10 = static_cast<int>(filtAccelZ * 10.0f);
  int gx10 = static_cast<int>(filtGyroX * 10.0f);
  int gy10 = static_cast<int>(filtGyroY * 10.0f);
  int gz10 = static_cast<int>(filtGyroZ * 10.0f);
  int t10 = static_cast<int>(filtTemp * 10.0f);

  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_WHITE);

  if (ax10 != lastGyroAx10 || ay10 != lastGyroAy10 || az10 != lastGyroAz10) {
    gfx->fillRect(CONTENT_X, 76, CONTENT_W, 40, COLOR_BLACK);
    char line[32];
    snprintf(line, sizeof(line), "A X:%6.1f", filtAccelX);
    drawCenteredText(78, line, 1, COLOR_WHITE);
    snprintf(line, sizeof(line), "A Y:%6.1f", filtAccelY);
    drawCenteredText(90, line, 1, COLOR_WHITE);
    snprintf(line, sizeof(line), "A Z:%6.1f", filtAccelZ);
    drawCenteredText(102, line, 1, COLOR_WHITE);
    lastGyroAx10 = ax10;
    lastGyroAy10 = ay10;
    lastGyroAz10 = az10;
  }

  if (gx10 != lastGyroGx10 || gy10 != lastGyroGy10 || gz10 != lastGyroGz10) {
    gfx->fillRect(CONTENT_X, 120, CONTENT_W, 40, COLOR_BLACK);
    char line[32];
    snprintf(line, sizeof(line), "G X:%6.1f", filtGyroX);
    drawCenteredText(122, line, 1, COLOR_WHITE);
    snprintf(line, sizeof(line), "G Y:%6.1f", filtGyroY);
    drawCenteredText(134, line, 1, COLOR_WHITE);
    snprintf(line, sizeof(line), "G Z:%6.1f", filtGyroZ);
    drawCenteredText(146, line, 1, COLOR_WHITE);
    lastGyroGx10 = gx10;
    lastGyroGy10 = gy10;
    lastGyroGz10 = gz10;
  }

  if (t10 != lastGyroTemp10) {
    gfx->fillRect(CONTENT_X, 176, 92, 12, COLOR_BLACK);
    char line[24];
    snprintf(line, sizeof(line), "T:%4.1fC", filtTemp);
    drawCenteredText(178, line, 1, COLOR_CYAN);
    lastGyroTemp10 = t10;
  }
}

void updateClockPage() {
  uint32_t totalSeconds = currentClockSeconds();
  uint8_t hh = static_cast<uint8_t>((totalSeconds / 3600) % 24);
  uint8_t mm = static_cast<uint8_t>((totalSeconds / 60) % 60);
  uint8_t ss = static_cast<uint8_t>(totalSeconds % 60);

  float vbat = readBatteryVoltage();
  int pct = batteryPercentFromVoltage(vbat);
  int warnLevel = batteryWarningLevel(vbat, pct);

  if (clockMode == 0) {
    if (pct != lastClockPct) {
      gfx->fillRect(108, 6, 24, 10, COLOR_BLACK);
      drawBatteryIcon(108, 6, 24, 10, pct);
      lastClockPct = pct;
    }

    int timeKey = static_cast<int>(hh) * 3600 + static_cast<int>(mm) * 60 + static_cast<int>(ss);
    if (timeKey != lastClockSecond) {
      gfx->fillRect(CONTENT_X, 84, CONTENT_W, 38, COLOR_BLACK);
      char timeBuf[16];
      snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u:%02u", hh, mm, ss);
      drawCenteredText(95, timeBuf, 3, COLOR_CYAN);
      lastClockSecond = timeKey;
    }
  } else if (clockMode == 1) {
    drawAnalogClock();
  } else {
    int minuteKey = static_cast<int>(hh) * 60 + static_cast<int>(mm);
    if (minuteKey != lastClockMinute) {
      drawTallClock(hh, mm, ss);
      lastClockMinute = minuteKey;
    }
  }
}

void updateBatteryPage() {
  float vbat = readBatteryVoltage();
  int pct = batteryPercentFromVoltage(vbat);
  int centivolts = static_cast<int>(vbat * 100.0f + 0.5f);
  int warnLevel = batteryWarningLevel(vbat, pct);

  if (pct != lastBatteryPct) {
    gfx->fillRect(76, 74, 88, 42, COLOR_BLACK);
    drawBatteryIcon(76, 74, 88, 42, pct);
    lastBatteryPct = pct;
  }

  if (centivolts != lastBatteryCentivolts) {
    gfx->fillRect(100, 130, 60, 12, COLOR_BLACK);
    char voltBuf[16];
    snprintf(voltBuf, sizeof(voltBuf), "%.2fV", vbat);
    gfx->setCursor(100, 133);
    gfx->setTextColor(COLOR_CYAN);
    gfx->setTextSize(1);
    gfx->print(voltBuf);
    if (warnLevel == 2) {
      drawCenteredText(180, "Critical: recharge now", 1, COLOR_RED);
    } else if (warnLevel == 1) {
      drawCenteredText(180, "Low: recharge soon", 1, COLOR_YELLOW);
    } else {
      drawCenteredText(180, "3.2V empty  4.2V full", 1, COLOR_LIGHTGREY);
    }
    drawCenteredText(194, "3.7V nominal  200mAh pack", 1, COLOR_LIGHTGREY);
    lastBatteryCentivolts = centivolts;
  }
}

void updateTouchPage(uint16_t rawX, uint16_t rawY, uint8_t gesture, bool touched) {
  int sx = -1;
  int sy = -1;
  if (touched) {
    mapTouchRawToScreen(rawX, rawY, sx, sy);
  }

  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_WHITE);

  if (static_cast<int>(rawX) != lastTouchRawX) {
    gfx->fillRect(CONTENT_X, 74, CONTENT_W, 10, COLOR_BLACK);
    char line[24];
    snprintf(line, sizeof(line), "Raw X:%3u", rawX);
    drawCenteredText(75, line, 1, COLOR_WHITE);
    lastTouchRawX = static_cast<int>(rawX);
  }
  if (static_cast<int>(rawY) != lastTouchRawY) {
    gfx->fillRect(CONTENT_X, 90, CONTENT_W, 10, COLOR_BLACK);
    char line[24];
    snprintf(line, sizeof(line), "Raw Y:%3u", rawY);
    drawCenteredText(91, line, 1, COLOR_WHITE);
    lastTouchRawY = static_cast<int>(rawY);
  }
  if (sx != lastTouchMapX) {
    gfx->fillRect(CONTENT_X, 112, CONTENT_W, 10, COLOR_BLACK);
    char line[24];
    snprintf(line, sizeof(line), "Map X:%3d", sx);
    drawCenteredText(113, line, 1, COLOR_WHITE);
    lastTouchMapX = sx;
  }
  if (sy != lastTouchMapY) {
    gfx->fillRect(CONTENT_X, 128, CONTENT_W, 10, COLOR_BLACK);
    char line[24];
    snprintf(line, sizeof(line), "Map Y:%3d", sy);
    drawCenteredText(129, line, 1, COLOR_WHITE);
    lastTouchMapY = sy;
  }
  if (static_cast<int>(gesture) != lastTouchGesture) {
    gfx->fillRect(CONTENT_X, 146, 92, 10, COLOR_BLACK);
    char line[16];
    snprintf(line, sizeof(line), "Gst:%u", gesture);
    drawCenteredText(147, line, 1, COLOR_WHITE);
    lastTouchGesture = static_cast<int>(gesture);
  }

  if (lastTouchDotX >= 0 && lastTouchDotY >= 0 && (lastTouchDotX != sx || lastTouchDotY != sy || !touched)) {
    gfx->fillCircle(lastTouchDotX, lastTouchDotY, 4, COLOR_BLACK);
    lastTouchDotX = -1;
    lastTouchDotY = -1;
  }

  if (touched && sx >= 0 && sy >= 0) {
    gfx->fillCircle(sx, sy, 4, COLOR_CYAN);
    lastTouchDotX = sx;
    lastTouchDotY = sy;
  }

  if ((touched ? 1 : 0) != lastTouchState) {
    gfx->fillRect(VISUAL_CENTER_X + 18, 146, 72, 10, COLOR_BLACK);
    drawCenteredText(147, touched ? "Touch" : "No touch", 1, COLOR_LIGHTGREY);
    lastTouchState = touched ? 1 : 0;
  }
}

void showPage(UiPage page) {
  activePage = page;
  settingsTouchLatch = false;
  resetUiCaches();
  drawPageStatic(activePage);
  lastDrawnPage = activePage;
}

void handleSettingsTouch(uint16_t rawX, uint16_t rawY, bool touched) {
  // Settings now handled via control panel
  return;
}

void handleControlPanelTouch(uint16_t rawX, uint16_t rawY, bool touched) {
  if (!controlPanelVisible || !touched) {
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);
  
  if (sx >= 28 && sx <= 68 && sy >= 80 && sy <= 120) {
    settingsMenuSelected = SettingsClockAdjust;
    drawSettingsMenu();
  } else if (sx >= 100 && sx <= 140 && sy >= 80 && sy <= 120) {
    controlPanelVisible = false;
    settingsMenuSelected = SettingsNone;
    showPage(PageStopwatch);
  } else if (sx >= 172 && sx <= 212 && sy >= 80 && sy <= 120) {
    clockMode = (clockMode + 1) % 3;
    drawControlPanel();
  }
}

void handleStopwatchPageTouch(uint16_t rawX, uint16_t rawY, bool touched) {
  if (activePage != PageStopwatch || !touched) {
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);

  if (sx >= 24 && sx <= 108 && sy >= 106 && sy <= 140) {
    if (stopwatchRunning) {
      stopwatchAccumulatedMs = currentStopwatchMs();
      stopwatchRunning = false;
      stopwatchStartMs = 0;
    } else {
      stopwatchRunning = true;
      stopwatchStartMs = millis();
    }
    drawStopwatchMainTime(currentStopwatchMs());
    drawStopwatchButtons();
  } else if (sx >= 132 && sx <= 216 && sy >= 106 && sy <= 140) {
    uint32_t elapsedMs = currentStopwatchMs();
    if (stopwatchRunning) {
      uint32_t lapMs = elapsedMs;
      if (stopwatchLapCount < STOPWATCH_MAX_LAPS) {
        stopwatchLapsMs[stopwatchLapCount++] = lapMs;
      } else {
        for (int i = 0; i < STOPWATCH_MAX_LAPS - 1; ++i) {
          stopwatchLapsMs[i] = stopwatchLapsMs[i + 1];
        }
        stopwatchLapsMs[STOPWATCH_MAX_LAPS - 1] = lapMs;
      }
      stopwatchLapScrollOffset = 0;
      drawStopwatchLapLines();
      drawStopwatchButtons();
    } else if (elapsedMs > 0) {
      stopwatchRunning = false;
      stopwatchAccumulatedMs = 0;
      stopwatchStartMs = 0;
      stopwatchLapCount = 0;
      stopwatchLapScrollOffset = 0;
      lastStopwatchCentisecond = -1;
      drawStopwatchPageStatic();
    }
  }
}

void handleStopwatchLapScroll(uint16_t rawX, uint16_t rawY, bool touched) {
  if (activePage != PageStopwatch) {
    stopwatchLapDragging = false;
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);

  bool inLapArea = (sx >= 24 && sx <= 216 && sy >= 150 && sy <= 208);
  if (touched && inLapArea) {
    if (!stopwatchLapDragging) {
      stopwatchLapDragging = true;
      stopwatchLapDragStartY = sy;
      stopwatchLapDragStartScroll = stopwatchLapScrollOffset;
    } else {
      int maxScroll = max(0, stopwatchLapCount - STOPWATCH_VISIBLE_LAPS);
      int dragSteps = (sy - stopwatchLapDragStartY) / 10;
      int newOffset = constrain(stopwatchLapDragStartScroll - dragSteps, 0, maxScroll);
      if (newOffset != stopwatchLapScrollOffset) {
        stopwatchLapScrollOffset = newOffset;
        drawStopwatchLapLines();
      }
    }
  } else {
    stopwatchLapDragging = false;
  }
}

void updateStopwatchPage() {
  uint32_t ms = currentStopwatchMs();
  int csKey = static_cast<int>(ms / 10UL);
  if (csKey != lastStopwatchCentisecond) {
    drawStopwatchMainTime(ms);
    lastStopwatchCentisecond = csKey;
  }
}

void handleSettingsMenuTouch(uint16_t rawX, uint16_t rawY, bool touched) {
  if (settingsMenuSelected == SettingsNone || !touched) {
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);
  
  if (sx >= 30 && sx <= 210 && sy >= 70 && sy <= 110) {
    if (settingsMenuSelected == SettingsClockAdjust) {
      drawClockAdjustPage();
    }
  }
}

void handleClockAdjustTouch(uint16_t rawX, uint16_t rawY, bool touched) {
  if (settingsMenuSelected != SettingsClockAdjust || !touched) {
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);
  
  uint32_t seconds = currentClockSeconds();
  int hh = (seconds / 3600) % 24;
  int mm = (seconds / 60) % 60;
  
  if (sx >= 24 && sx <= 84 && sy >= 122 && sy <= 156) {
    hh = (hh + 23) % 24;
    setClockTime(hh, mm, 0);
    drawClockAdjustPage();
  } else if (sx >= 156 && sx <= 216 && sy >= 122 && sy <= 156) {
    hh = (hh + 1) % 24;
    setClockTime(hh, mm, 0);
    drawClockAdjustPage();
  } else if (sx >= 24 && sx <= 84 && sy >= 164 && sy <= 198) {
    mm = (mm + 59) % 60;
    setClockTime(hh, mm, 0);
    drawClockAdjustPage();
  } else if (sx >= 156 && sx <= 216 && sy >= 164 && sy <= 198) {
    mm = (mm + 1) % 60;
    setClockTime(hh, mm, 0);
    drawClockAdjustPage();
  } else if (sx >= 84 && sx <= 156 && sy >= 206 && sy <= 230) {
    settingsMenuSelected = SettingsNone;
    controlPanelVisible = false;
    showPage(PageClock);
  }
}

void handleSwipe(uint8_t gesture, uint16_t rawY) {
  if (gesture == GestureNone) {
    return;
  }

  // Ignore vertical swipe gestures while interacting with stopwatch controls/lap list.
  // This prevents lap scrolling from accidentally triggering Home.
  if (activePage == PageStopwatch &&
      (gesture == GestureSlideDown || gesture == GestureSlideUp) &&
      touchDownActive && touchStartY >= 146) {
    return;
  }

  uint32_t now = millis();
  if (now - lastSwipeMs < 250) {
    return;
  }

  // CST816D gesture direction is inverted on this panel orientation.
  // Use SlideDown so physical bottom-to-top performs Home.
  bool homeSwipe = (gesture == GestureSlideDown);
  if (activePage == PageStopwatch) {
    // On stopwatch page, keep SlideDown free for control panel pull-down behavior.
    homeSwipe = false;
  }

  if (homeSwipe) {
    dropdownPreviewVisible = false;
    dropdownPreviewHeight = 0;
    dropdownPreviewTargetHeight = 0;
    dropdownLastDrawnHeight = 0;
    controlPanelVisible = false;
    settingsMenuSelected = SettingsNone;
    activePage = PageClock;
    showPage(activePage);
    lastSwipeMs = now;
  } else if (gesture == GestureSlideLeft) {
    if (!controlPanelVisible && settingsMenuSelected == SettingsNone) {
      activePage = static_cast<UiPage>((activePage + 1) % PageCount);
      showPage(activePage);
      lastSwipeMs = now;
    }
  } else if (gesture == GestureSlideRight) {
    if (!controlPanelVisible && settingsMenuSelected == SettingsNone) {
      activePage = static_cast<UiPage>((activePage + PageCount - 1) % PageCount);
      showPage(activePage);
      lastSwipeMs = now;
    }
  }
}

void updatePageData(uint16_t rawX, uint16_t rawY, uint8_t gesture, bool touched) {
  // Tap handling: trigger click only on release and ignore if movement indicates swipe.
  bool tapRelease = false;
  uint16_t tapRawX = 0;
  uint16_t tapRawY = 0;

  int sx = 0;
  int sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);

  if (touched) {
    if (!touchDownActive) {
      touchDownActive = true;
      touchStartX = sx;
      touchStartY = sy;
      touchMoved = false;
    } else {
      int dx = abs(sx - touchStartX);
      int dy = abs(sy - touchStartY);
      if (dx > 10 || dy > 10 || gesture == GestureSlideDown || gesture == GestureSlideUp ||
          gesture == GestureSlideLeft || gesture == GestureSlideRight) {
        touchMoved = true;
      }
    }
    touchLastRawX = rawX;
    touchLastRawY = rawY;
  } else if (touchDownActive) {
    tapRelease = !touchMoved;
    tapRawX = static_cast<uint16_t>(touchLastRawX < 0 ? 0 : touchLastRawX);
    tapRawY = static_cast<uint16_t>(touchLastRawY < 0 ? 0 : touchLastRawY);
    touchDownActive = false;
    touchMoved = false;
    touchStartX = -1;
    touchStartY = -1;
    touchLastRawX = -1;
    touchLastRawY = -1;
  }

  if (!controlPanelVisible && settingsMenuSelected == SettingsNone) {
    bool dragFromTopEdge = touchDownActive && touchStartY >= 0 && touchStartY <= 26;
    bool draggingDown = touchDownActive && (sy - touchStartY) > 8 && abs(sx - touchStartX) < 50;
    bool slideDownGesture = (gesture == GestureSlideDown);

    if (touched && dragFromTopEdge && (draggingDown || slideDownGesture)) {
      dropdownPreviewVisible = true;
      dropdownPreviewTargetHeight = constrain((sy - touchStartY) + 24, 10, 130);
      if (dropdownPreviewTargetHeight < dropdownPreviewHeight) {
        dropdownPreviewTargetHeight = dropdownPreviewHeight;
      }
    } else if (!touched && dropdownPreviewVisible) {
      bool openPanel = dropdownPreviewHeight >= 72;
      dropdownPreviewVisible = false;
      dropdownPreviewHeight = 0;
      dropdownPreviewTargetHeight = 0;
      dropdownLastDrawnHeight = 0;
      if (openPanel) {
        controlPanelVisible = true;
        drawControlPanel();
      } else {
        showPage(activePage);
      }
    }
  }

  updateDropdownPreviewAnimation();

  // Keep dropdown motion smooth and consistent by pausing page redraw underneath.
  if (dropdownPreviewVisible) {
    return;
  }
  
  handleControlPanelTouch(tapRawX, tapRawY, tapRelease);
  handleSettingsMenuTouch(tapRawX, tapRawY, tapRelease);
  handleClockAdjustTouch(tapRawX, tapRawY, tapRelease);
  handleStopwatchPageTouch(tapRawX, tapRawY, tapRelease);
  
  if (controlPanelVisible || settingsMenuSelected != SettingsNone) {
    return;
  }

  if (activePage == PageStopwatch) {
    handleStopwatchLapScroll(rawX, rawY, touched);
  }
  
  if (lastDrawnPage != activePage) {
    showPage(activePage);
  }

  if (activePage == PageClock) {
    updateClockPage();
  } else if (activePage == PageBattery) {
    updateBatteryPage();
  } else if (activePage == PageTouch) {
    updateTouchPage(rawX, rawY, gesture, touched);
  } else if (activePage == PageGyro) {
    updateGyroPage();
  } else if (activePage == PageStopwatch) {
    updateStopwatchPage();
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println("\nRP2350 Watch Boot");

  EEPROM.begin(EEPROM_SIZE_BYTES);

  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, HIGH);

  analogReadResolution(12);
  pinMode(PIN_BAT_ADC, INPUT);
  // Hardware SPI1 is much faster and gives smoother redraw on 240x240.
  SPI1.setSCK(PIN_TFT_SCK);
  SPI1.setTX(PIN_TFT_MOSI);
  bus = new Arduino_HWSPI(PIN_TFT_DC, PIN_TFT_CS, &SPI1, true);
  gfx = new Arduino_GC9A01(
      bus, PIN_TFT_RST, 0, true, SCREEN_W, SCREEN_H,
      DISPLAY_COL_OFFSET, DISPLAY_ROW_OFFSET,
      DISPLAY_COL_OFFSET, DISPLAY_ROW_OFFSET);
  if (!gfx->begin()) {
    Serial.println("Display init failed");
    while (true) {
      delay(1000);
    }
  }

  gfx->setRotation(DISPLAY_ROTATION);
  gfx->fillScreen(COLOR_BLACK);

  const uint32_t bootAnimDurationMs = 5000;
  const uint32_t bootMessageSwitchMs = 2500;
  const int barX = 22;
  const int barY = 108;
  const int barW = 196;
  const int barH = 22;
  const int pctTextY = 84;
  const int pctClearY = 72;
  const int pctClearH = 28;
  const int msgTextY = 146;
  const int msgClearY = 136;
  const int msgClearH = 34;

  // Draw static boot UI once to avoid full-screen flashing during progress updates.
  gfx->fillScreen(COLOR_BLACK);
  gfx->fillRoundRect(barX, barY, barW, barH, 10, COLOR_DARKGREY);
  gfx->drawRoundRect(barX, barY, barW, barH, 10, COLOR_WHITE);
  gfx->drawRoundRect(barX + 1, barY + 1, barW - 2, barH - 2, 10, COLOR_CYAN);

  uint32_t bootStartMs = millis();
  int lastPct = -1;
  bool lastFirstPhase = false;
  while (true) {
    uint32_t elapsed = millis() - bootStartMs;
    if (elapsed > bootAnimDurationMs) {
      elapsed = bootAnimDurationMs;
    }

    int pct = static_cast<int>((elapsed * 100UL) / bootAnimDurationMs);
    bool firstPhase = (elapsed < bootMessageSwitchMs);
    if (pct != lastPct) {
      // Update only the inner bar area to keep border and rest of screen stable.
      int innerX = barX + 3;
      int innerY = barY + 3;
      int innerW = barW - 6;
      int innerH = barH - 6;
      gfx->fillRect(innerX, innerY, innerW, innerH, COLOR_BLACK);
      int fillW = innerW * pct / 100;
      if (fillW > 0) {
        gfx->fillRect(innerX, innerY, fillW, innerH, COLOR_CYAN);
        // Thin bright highlight makes progress easier to see.
        if (innerH > 4) {
          gfx->fillRect(innerX, innerY, fillW, 2, COLOR_WHITE);
        }
      }

      // Clear just the percentage text band before redrawing.
      gfx->fillRect(0, pctClearY, SCREEN_W, pctClearH, COLOR_BLACK);
      char pctBuf[8];
      snprintf(pctBuf, sizeof(pctBuf), "%d%%", pct);
      drawCenteredText(pctTextY, pctBuf, 2, COLOR_WHITE);

      lastPct = pct;
    }

    if (firstPhase != lastFirstPhase || lastPct < 0) {
      const char *bootMsg = firstPhase
          ? "Planting bomb on B"
          : "If defuse you gay";
      // Clear only the message band, preventing text ghosting and flash.
      gfx->fillRect(0, msgClearY, SCREEN_W, msgClearH, COLOR_BLACK);
      drawCenteredText(msgTextY, bootMsg, 2, COLOR_LIGHTGREY);

      lastFirstPhase = firstPhase;
    }

    if (elapsed >= bootAnimDurationMs) {
      break;
    }
    delay(16);
  }

  showPage(PageClock);

  touch.begin();
  Serial.printf("Touch I2C addr 0x15: %s\n", touch.isConnected() ? "OK" : "NOT FOUND");

  imu.begin(PIN_TOUCH_SDA, PIN_TOUCH_SCL);
  imu.setAccelRange(QMI8658_ACCEL_RANGE_8G);
  imu.setAccelODR(QMI8658_ACCEL_ODR_1000HZ);
  imu.setGyroRange(QMI8658_GYRO_RANGE_512DPS);
  imu.setGyroODR(QMI8658_GYRO_ODR_1000HZ);
  imu.enableSensors(QMI8658_ENABLE_ACCEL | QMI8658_ENABLE_GYRO);
  QMI8658_Data imuProbe;
  imuReady = imu.readSensorData(imuProbe);
  Serial.printf("IMU QMI8658: %s\n", imuReady ? "OK" : "NOT FOUND");
  clockBaseMillis = millis();
  if (loadClockStateFromEeprom()) {
    Serial.println("Clock restored from flash");
  } else {
    Serial.println("Clock flash empty, using default time");
  }

  Serial.println("Watch ready");
}

void loop() {
  handleSerialCommands();

  uint16_t rawX = 0;
  uint16_t rawY = 0;
  uint8_t gesture = GestureNone;
  bool touched = touch.getTouch(&rawX, &rawY, &gesture);

  // Handle swipe gestures immediately so home swipe is responsive.
  if (gesture != GestureNone) {
    handleSwipe(gesture, rawY);
  }

  uint32_t now = millis();
  uint32_t uiInterval = UI_INTERVAL_CLOCK_MS;
  if (activePage == PageBattery) {
    uiInterval = UI_INTERVAL_BATTERY_MS;
  } else if (activePage == PageTouch) {
    uiInterval = UI_INTERVAL_TOUCH_MS;
  } else if (activePage == PageGyro) {
    uiInterval = UI_INTERVAL_GYRO_MS;
  }
  if (now - lastUiUpdateMs >= uiInterval) {
    lastUiUpdateMs = now;
    updatePageData(rawX, rawY, gesture, touched);
  }

  int currentMinuteOfDay = static_cast<int>((currentClockSeconds() / 60UL) % 1440UL);
  if (currentMinuteOfDay != lastSavedClockMinute) {
    if (saveClockStateToEeprom()) {
      lastSavedClockMinute = currentMinuteOfDay;
    }
  }

  if (now - lastSerialStatusMs >= HEALTH_LOG_INTERVAL_MS) {
    lastSerialStatusMs = now;
    float vbat = readBatteryVoltage();
    int pct = batteryPercentFromVoltage(vbat);
    Serial.printf("health page=%u vbat=%.2fV pct=%d\n", static_cast<unsigned>(activePage), vbat, pct);
  }
}