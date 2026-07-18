#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Arduino_GFX_Library.h>
#include <EEPROM.h>
#include <USB.h>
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

// Battery voltage sense input on Waveshare RP2350-LCD-1.28.
// GPIO29 is ADC3 and reads VBAT through the onboard divider.
static constexpr int PIN_BAT_ADC = 29;

// ADC reference and divider values for battery measurement.
// If your board uses a different divider, update these values.
static constexpr float ADC_REF_VOLTAGE = 3.3f;
static constexpr int ADC_MAX = 4095;
static constexpr float BATTERY_DIVIDER_RATIO = 3.04f;
static constexpr uint32_t BATTERY_RATE_SAMPLE_MS = 5000;
static constexpr float BATTERY_EMPTY_VOLTAGE = 2.50f;
static constexpr float BATTERY_LOW_VOLTAGE = 3.10f;
static constexpr float BATTERY_NOMINAL_VOLTAGE = 3.70f;
static constexpr float BATTERY_FULL_VOLTAGE = 4.20f;
static constexpr int BATTERY_LOW_PERCENT = 20;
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
  SettingsRoot = 1,
  SettingsClockAdjust = 2,
  SettingsThemeColor = 3,
  SettingsBrightness = 4,
  SettingsCount = 5
};

enum ValuePickerTarget : uint8_t {
  PickerNone = 0,
  PickerClockHour = 1,
  PickerClockMinute = 2,
  PickerClockSecond = 3,
  PickerThemeR = 4,
  PickerThemeG = 5,
  PickerThemeB = 6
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
static bool lastBatteryUsbConnected = false;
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
static int settingsEditSecond = 0;
static bool settingsTouchLatch = false;
static int settingsClockAdjustMode = 0;
static int brightnessLevel = 255;
static int clockThemeR = 0;
static int clockThemeG = 255;
static int clockThemeB = 255;
static int themeSliderActive = 0;
static int pickerTarget = PickerNone;
static int pickerStartValue = 0;
static int pickerMaxValue = 0;
static bool pickerDragging = false;
static int pickerDragStartY = -1;
static int pickerDragStartValue = 0;
static uint32_t pickerDragStartMs = 0;
static bool pickerAutoScrollActive = false;
static int pickerAutoScrollDir = 0;
static uint32_t pickerAutoScrollLastStepMs = 0;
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
void applyBrightness();
float batteryPercentFromVoltageFloat(float vbat);
float readBatteryVoltage();
int batteryPercentFromVoltage(float vbat);
bool usbPowerConnected();
int stableBatteryPercent(float vbat);

uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

uint16_t currentClockTextColor() {
  return rgb565(static_cast<uint8_t>(clockThemeR), static_cast<uint8_t>(clockThemeG),
                static_cast<uint8_t>(clockThemeB));
}

float lowPass(float prev, float current, float alpha) {
  return (prev * (1.0f - alpha)) + (current * alpha);
}

bool usbPowerConnected() {
  return tud_mounted();
}

void applyBrightness() {
  analogWrite(PIN_TFT_BL, brightnessLevel);
}

int stableBatteryPercent(float vbat) {
  return batteryPercentFromVoltage(vbat);
}

void resetUiCaches() {
  lastClockMinute = -1;
  lastClockSecond = -1;
  lastClockPct = -1;
  lastBatteryPct = -1;
  lastBatteryCentivolts = -1;
  lastBatteryWarnLevel = -1;
  lastBatteryUsbConnected = false;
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
    Serial.println("Commands: help, bootsel, uf2, bat, bat_raw, bat_curve, bat_test <voltage>");
    return;
  }

  if (strcmp(cmd, "bat") == 0) {
    float vbat = readBatteryVoltage();
    int pct = stableBatteryPercent(vbat);
    Serial.printf("Battery: %.3fV (%d%%)\n", vbat, pct);
    return;
  }

  if (strcmp(cmd, "bat_raw") == 0) {
    constexpr int BATTERY_SAMPLE_COUNT = 8;
    uint32_t rawTotal = 0;
    for (int sample = 0; sample < BATTERY_SAMPLE_COUNT; ++sample) {
      rawTotal += static_cast<uint32_t>(analogRead(PIN_BAT_ADC));
    }
    float rawAverage = static_cast<float>(rawTotal) / BATTERY_SAMPLE_COUNT;
    float adcVoltage = (rawAverage / ADC_MAX) * ADC_REF_VOLTAGE;
    float measuredVoltage = adcVoltage * BATTERY_DIVIDER_RATIO;
    Serial.printf("Battery raw: avg=%.1f adc=%.3fV vbat=%.3fV\n", rawAverage, adcVoltage, measuredVoltage);
    return;
  }

  if (strcmp(cmd, "bat_curve") == 0) {
    const float points[] = {3.20f, 3.30f, 3.40f, 3.50f, 3.60f, 3.70f, 3.80f, 3.90f, 4.00f, 4.10f, 4.20f};
    for (float voltage : points) {
      Serial.printf("curve %.2fV -> %d%%\n", voltage, batteryPercentFromVoltage(voltage));
    }
    return;
  }

  if (strncmp(cmd, "bat_test ", 9) == 0) {
    // Parse voltage from "bat_test 3.7" format
    float testVoltage = atof(cmd + 9);
    if (testVoltage >= 3.0f && testVoltage <= 4.3f) {
      int pct = batteryPercentFromVoltage(testVoltage);
      Serial.printf("Test: %.3fV -> %d%%\n", testVoltage, pct);
    } else {
      Serial.println("Invalid voltage (range 3.0-4.3V)");
    }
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

float batteryPercentFromVoltageFloat(float vbat) {
  struct BatteryPoint {
    float voltage;
    float percent;
  };

  static constexpr BatteryPoint BATTERY_CURVE[] = {
      {2.50f, 0.0f},
      {2.66f, 5.0f},
      {2.90f, 12.0f},
      {3.05f, 18.0f},
      {3.20f, 28.0f},
      {3.35f, 40.0f},
      {3.50f, 55.0f},
      {3.60f, 66.0f},
      {3.70f, 76.0f},
      {3.85f, 88.0f},
      {4.00f, 95.0f},
        {4.10f, 99.0f},
        {4.12f, 100.0f},
      {4.20f, 100.0f},
  };

  constexpr size_t curveCount = sizeof(BATTERY_CURVE) / sizeof(BATTERY_CURVE[0]);
  if (vbat <= BATTERY_CURVE[0].voltage) {
    return 0.0f;
  }
  if (vbat >= BATTERY_CURVE[curveCount - 1].voltage) {
    return 100.0f;
  }

  for (size_t i = 1; i < curveCount; ++i) {
    const BatteryPoint &prev = BATTERY_CURVE[i - 1];
    const BatteryPoint &next = BATTERY_CURVE[i];
    if (vbat <= next.voltage) {
      float span = next.voltage - prev.voltage;
      if (span <= 0.0f) {
        return next.percent;
      }
      float ratio = (vbat - prev.voltage) / span;
      return prev.percent + (ratio * (next.percent - prev.percent));
    }
  }

  return 100.0f;
}

int batteryPercentFromVoltage(float vbat) {
  float pct = batteryPercentFromVoltageFloat(vbat);
  int roundedPct = static_cast<int>(lroundf(pct));
  return constrain(roundedPct, 0, 100);
}

int batteryWarningLevel(float vbat, int pct) {
  if (pct <= BATTERY_CRITICAL_PERCENT || vbat <= 2.70f) {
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

  gfx->setTextColor(currentClockTextColor());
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
  drawCenteredText(48, "Voltage checker", 1, COLOR_LIGHTGREY);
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

void drawPickerOverlay() {
  if (pickerTarget == PickerNone) {
    return;
  }

  const int px = 44;
  const int py = 88;
  const int pw = 152;
  const int ph = 108;
  const int rowY = py + 24;
  const int rowH = 14;
  const int visibleRows = 5;

  gfx->fillRoundRect(px, py, pw, ph, 10, COLOR_DARKGREY);
  gfx->drawRoundRect(px, py, pw, ph, 10, COLOR_CYAN);

  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_WHITE);
  drawCenteredText(py + 8, "Select value", 1, COLOR_WHITE);

  gfx->setCursor(px + 12, py + 8);
  gfx->print("<");
  gfx->setCursor(px + pw - 16, py + 8);
  gfx->print(">");

  for (int i = 0; i < visibleRows; ++i) {
    int value = pickerStartValue + i;
    if (value > pickerMaxValue) {
      break;
    }
    int y = rowY + i * rowH;

    bool active = false;
    if (pickerTarget == PickerClockHour && value == settingsEditHour) {
      active = true;
    } else if (pickerTarget == PickerClockMinute && value == settingsEditMinute) {
      active = true;
    } else if (pickerTarget == PickerClockSecond && value == settingsEditSecond) {
      active = true;
    } else if (pickerTarget == PickerThemeR && value == clockThemeR) {
      active = true;
    } else if (pickerTarget == PickerThemeG && value == clockThemeG) {
      active = true;
    } else if (pickerTarget == PickerThemeB && value == clockThemeB) {
      active = true;
    }

    if (active) {
      gfx->fillRoundRect(px + 10, y - 1, pw - 20, rowH - 1, 6, COLOR_CYAN);
      gfx->setTextColor(COLOR_BLACK);
    } else {
      gfx->setTextColor(COLOR_WHITE);
    }

    char vBuf[8];
    snprintf(vBuf, sizeof(vBuf), "%d", value);
    drawCenteredText(y, vBuf, 1, active ? COLOR_BLACK : COLOR_WHITE);
  }
}

void openPicker(int target, int currentValue, int maxValue) {
  pickerTarget = target;
  pickerMaxValue = maxValue;
  pickerStartValue = constrain(currentValue - 2, 0, max(0, maxValue - 4));
}

void closePicker() {
  pickerTarget = PickerNone;
  pickerStartValue = 0;
  pickerMaxValue = 0;
  pickerDragging = false;
  pickerDragStartY = -1;
  pickerDragStartValue = 0;
  pickerDragStartMs = 0;
  pickerAutoScrollActive = false;
  pickerAutoScrollDir = 0;
  pickerAutoScrollLastStepMs = 0;
}

void handlePickerDrag(uint16_t rawX, uint16_t rawY, bool touched) {
  if (pickerTarget == PickerNone) {
    pickerDragging = false;
    pickerAutoScrollActive = false;
    pickerAutoScrollDir = 0;
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);

  const bool rgbPicker = (pickerTarget == PickerThemeR || pickerTarget == PickerThemeG ||
                          pickerTarget == PickerThemeB);
  constexpr uint32_t PICKER_HOLD_AUTOSCROLL_MS = 1500;
  constexpr uint32_t PICKER_AUTOSCROLL_STEP_MS = 80;

  const int px = 44;
  const int py = 88;
  const int pw = 152;
  const int ph = 108;

  bool insidePicker = (sx >= px && sx <= px + pw && sy >= py && sy <= py + ph);
  if (touched && insidePicker) {
    if (!pickerDragging) {
      pickerDragging = true;
      pickerDragStartY = sy;
      pickerDragStartValue = pickerStartValue;
      pickerDragStartMs = millis();
      pickerAutoScrollActive = false;
      pickerAutoScrollDir = 0;
      pickerAutoScrollLastStepMs = 0;
    } else {
      // Match stopwatch drag sensitivity for consistent feel.
      int dragSteps = (sy - pickerDragStartY) / 10;
      int newStart = constrain(pickerDragStartValue - dragSteps, 0, max(0, pickerMaxValue - 4));
      if (newStart != pickerStartValue) {
        pickerStartValue = newStart;
        // Redraw only picker overlay to prevent full-screen flicker.
        drawPickerOverlay();
      }

      int dragDy = sy - pickerDragStartY;
      if (dragDy <= -8) {
        pickerAutoScrollDir = 1;
      } else if (dragDy >= 8) {
        pickerAutoScrollDir = -1;
      }

      uint32_t now = millis();
      if (rgbPicker && !pickerAutoScrollActive && pickerAutoScrollDir != 0 &&
          (now - pickerDragStartMs >= PICKER_HOLD_AUTOSCROLL_MS)) {
        pickerAutoScrollActive = true;
        pickerAutoScrollLastStepMs = now;
      }

      if (pickerAutoScrollActive && pickerAutoScrollDir != 0 &&
          (now - pickerAutoScrollLastStepMs >= PICKER_AUTOSCROLL_STEP_MS)) {
        pickerAutoScrollLastStepMs = now;
        int autoStart = constrain(pickerStartValue + pickerAutoScrollDir, 0, max(0, pickerMaxValue - 4));
        if (autoStart != pickerStartValue) {
          pickerStartValue = autoStart;
          drawPickerOverlay();
        }
      }
    }
  } else {
    pickerDragging = false;
    pickerAutoScrollActive = false;
    pickerAutoScrollDir = 0;
  }
}

void drawSettingsValueRow(int y, const char *label, int value) {
  gfx->drawRoundRect(24, y, 192, 30, 8, COLOR_CYAN);
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_WHITE);
  gfx->setCursor(34, y + 11);
  gfx->print(label);
  char valueBuf[12];
  snprintf(valueBuf, sizeof(valueBuf), "%02d v", value);
  gfx->setCursor(158, y + 11);
  gfx->print(valueBuf);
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

void drawSunIcon(int cx, int cy, int r, uint16_t color, bool selected) {
  uint16_t borderColor = selected ? COLOR_CYAN : color;
  gfx->drawCircle(cx, cy, r, borderColor);
  if (selected) {
    gfx->drawCircle(cx, cy, r - 1, borderColor);
  }

  // Simple sun glyph: center disk + short rays.
  gfx->drawCircle(cx, cy, 6, borderColor);
  gfx->fillCircle(cx, cy, 3, borderColor);
  gfx->drawLine(cx, cy - 11, cx, cy - 8, borderColor);
  gfx->drawLine(cx, cy + 8, cx, cy + 11, borderColor);
  gfx->drawLine(cx - 11, cy, cx - 8, cy, borderColor);
  gfx->drawLine(cx + 8, cy, cx + 11, cy, borderColor);
  gfx->drawLine(cx - 8, cy - 8, cx - 6, cy - 6, borderColor);
  gfx->drawLine(cx + 6, cy + 6, cx + 8, cy + 8, borderColor);
  gfx->drawLine(cx + 6, cy - 6, cx + 8, cy - 8, borderColor);
  gfx->drawLine(cx - 8, cy + 8, cx - 6, cy + 6, borderColor);
}

void drawCogIcon(int cx, int cy, int r, uint16_t color, bool selected) {
  uint16_t borderColor = selected ? COLOR_CYAN : color;
  gfx->drawCircle(cx, cy, r, borderColor);
  if (selected) {
    gfx->drawCircle(cx, cy, r - 1, borderColor);
  }

  gfx->drawCircle(cx, cy, 7, borderColor);
  gfx->fillCircle(cx, cy, 2, borderColor);
  gfx->drawLine(cx, cy - 11, cx, cy - 8, borderColor);
  gfx->drawLine(cx, cy + 8, cx, cy + 11, borderColor);
  gfx->drawLine(cx - 11, cy, cx - 8, cy, borderColor);
  gfx->drawLine(cx + 8, cy, cx + 11, cy, borderColor);
  gfx->drawLine(cx - 8, cy - 8, cx - 6, cy - 6, borderColor);
  gfx->drawLine(cx + 6, cy + 6, cx + 8, cy + 8, borderColor);
  gfx->drawLine(cx + 6, cy - 6, cx + 8, cy - 8, borderColor);
  gfx->drawLine(cx - 8, cy + 8, cx - 6, cy + 6, borderColor);
}

void drawClockIcon(int cx, int cy, int r, uint16_t color, bool selected) {
  uint16_t borderColor = selected ? COLOR_CYAN : color;
  gfx->drawCircle(cx, cy, r, borderColor);
  if (selected) {
    gfx->drawCircle(cx, cy, r - 1, borderColor);
  }

  gfx->drawCircle(cx, cy, 8, borderColor);
  gfx->drawLine(cx, cy, cx, cy - 5, borderColor);
  gfx->drawLine(cx, cy, cx + 4, cy + 2, borderColor);
  gfx->fillCircle(cx, cy, 1, borderColor);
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

  bool settingsActive = (settingsMenuSelected == SettingsRoot ||
                         settingsMenuSelected == SettingsClockAdjust ||
                         settingsMenuSelected == SettingsThemeColor);
  
  drawCogIcon(38, 100, 18, COLOR_CYAN, settingsActive);
  drawClockIcon(88, 100, 18, COLOR_ORANGE_MID_DARK, false);
  drawRoundedIcon(138, 100, 18, "THM", COLOR_GREEN, false);
  drawSunIcon(188, 100, 18, COLOR_YELLOW, settingsMenuSelected == SettingsBrightness);

  const char *themeName = (clockMode == 0) ? "Digital" : ((clockMode == 1) ? "Analog" : "Tall");
  char themeLine[24];
  snprintf(themeLine, sizeof(themeLine), "Mode: %s", themeName);
  drawCenteredText(162, themeLine, 1, COLOR_CYAN);

  char blLine[24];
  snprintf(blLine, sizeof(blLine), "BL: %d%%", (brightnessLevel * 100) / 255);
  drawCenteredText(176, blLine, 1, COLOR_YELLOW);
  
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_LIGHTGREY);
  gfx->setCursor(86, 210);
  gfx->print("v Close");
}

void drawSettingsMenu() {
  gfx->fillScreen(COLOR_BLACK);
  drawCenteredText(20, "Settings", 2, COLOR_WHITE);

  gfx->fillRoundRect(24, 74, 192, 38, 10, COLOR_DARKGREY);
  gfx->drawRoundRect(24, 74, 192, 38, 10, COLOR_CYAN);
  drawCenteredText(88, "Clock Adjust", 1, COLOR_WHITE);

  gfx->fillRoundRect(24, 122, 192, 38, 10, COLOR_DARKGREY);
  gfx->drawRoundRect(24, 122, 192, 38, 10, COLOR_GREEN);
  drawCenteredText(136, "Clock Color", 1, COLOR_WHITE);

  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_LIGHTGREY);
  drawCenteredText(186, "Tap option to open", 1, COLOR_LIGHTGREY);
}

void drawClockAdjustPage() {
  gfx->fillScreen(COLOR_BLACK);
  drawCenteredText(20, "Adjust Clock", 2, COLOR_WHITE);
  char timeBuf[16];
  snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", settingsEditHour, settingsEditMinute,
           settingsEditSecond);
  gfx->fillRoundRect(40, 56, 160, 34, 10, COLOR_DARKGREY);
  drawCenteredText(78, timeBuf, 3, COLOR_CYAN);

  drawSettingsValueRow(100, "Hour", settingsEditHour);
  drawSettingsValueRow(136, "Minute", settingsEditMinute);
  drawSettingsValueRow(172, "Second", settingsEditSecond);

  gfx->fillRoundRect(84, 206, 72, 24, 8, COLOR_CYAN);
  drawCenteredText(213, "SAVE", 1, COLOR_BLACK);

  drawPickerOverlay();
}

void drawThemeColorPage() {
  auto drawColorSliderRow = [&](int topY, const char *label, int value, uint16_t frameColor,
                                bool clearRow) {
    const int rowX = 24;
    const int rowW = 192;
    const int rowH = 34;
    const int sliderX = 52;
    const int sliderW = 136;
    const int sliderH = 10;
    const int sliderY = topY + 16;

    if (clearRow) {
      gfx->fillRect(rowX - 1, topY - 1, rowW + 2, rowH + 2, COLOR_BLACK);
    }

    gfx->drawRoundRect(rowX, topY, rowW, rowH, 8, frameColor);
    gfx->setTextSize(1);
    gfx->setTextColor(frameColor);
    gfx->setCursor(34, topY + 12);
    gfx->print(label);

    gfx->fillRoundRect(sliderX, sliderY, sliderW, sliderH, 5, COLOR_DARKGREY);
    int fillW = map(value, 0, 255, 0, sliderW);
    fillW = constrain(fillW, 0, sliderW);
    if (fillW > 0) {
      gfx->fillRoundRect(sliderX, sliderY, fillW, sliderH, 5, frameColor);
    }

    int knobX = sliderX + fillW;
    knobX = constrain(knobX, sliderX + 5, sliderX + sliderW - 5);
    gfx->fillCircle(knobX, sliderY + (sliderH / 2), 9, COLOR_WHITE);
    gfx->drawCircle(knobX, sliderY + (sliderH / 2), 9, frameColor);

    char vBuf[8];
    snprintf(vBuf, sizeof(vBuf), "%3d", value);
    gfx->setTextColor(COLOR_WHITE);
    gfx->setCursor(194, topY + 12);
    gfx->print(vBuf);
  };

  auto drawThemePreview = [&]() {
    uint16_t preview = currentClockTextColor();
    gfx->fillRoundRect(24, 184, 52, 18, 6, preview);
    gfx->drawRoundRect(24, 184, 52, 18, 6, COLOR_WHITE);
  };

  gfx->fillScreen(COLOR_BLACK);
  drawCenteredText(20, "Clock Color", 2, COLOR_WHITE);

  drawColorSliderRow(68, "R", clockThemeR, COLOR_RED, false);
  drawColorSliderRow(108, "G", clockThemeG, COLOR_GREEN, false);
  drawColorSliderRow(148, "B", clockThemeB, COLOR_MIDBLUE, false);
  drawThemePreview();

  gfx->fillRoundRect(84, 206, 72, 24, 8, COLOR_CYAN);
  drawCenteredText(213, "SAVE", 1, COLOR_BLACK);
}

void drawBrightnessPage() {
  gfx->fillScreen(COLOR_BLACK);
  drawCenteredText(20, "Brightness", 2, COLOR_WHITE);

  char levelBuf[24];
  snprintf(levelBuf, sizeof(levelBuf), "%d%%", (brightnessLevel * 100) / 255);
  gfx->fillRoundRect(70, 56, 100, 42, 10, COLOR_DARKGREY);
  drawCenteredText(78, levelBuf, 3, COLOR_YELLOW);

  const int sliderX = 24;
  const int sliderY = 132;
  const int sliderW = 192;
  const int sliderH = 14;
  const int minBrightness = 16;
  const int maxBrightness = 255;

  gfx->fillRoundRect(sliderX, sliderY, sliderW, sliderH, 7, COLOR_DARKGREY);
  int fillW = map(brightnessLevel, minBrightness, maxBrightness, 0, sliderW);
  fillW = constrain(fillW, 0, sliderW);
  if (fillW > 0) {
    gfx->fillRoundRect(sliderX, sliderY, fillW, sliderH, 7, COLOR_YELLOW);
  }

  int knobX = sliderX + fillW;
  knobX = constrain(knobX, sliderX + 7, sliderX + sliderW - 7);
  int knobY = sliderY + (sliderH / 2);
  gfx->fillCircle(knobX, knobY, 9, COLOR_WHITE);
  gfx->drawCircle(knobX, knobY, 9, COLOR_CYAN);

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
  int pct = stableBatteryPercent(vbat);
  int warnLevel = batteryWarningLevel(vbat, pct);
  uint16_t clockColor = currentClockTextColor();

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
      drawCenteredText(95, timeBuf, 3, clockColor);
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
  int pct = stableBatteryPercent(vbat);
  int centivolts = static_cast<int>(vbat * 100.0f + 0.5f);
  int warnLevel = batteryWarningLevel(vbat, pct);
  bool usbConnected = usbPowerConnected();

  if (pct != lastBatteryPct) {
    gfx->fillRect(76, 74, 88, 42, COLOR_BLACK);
    drawBatteryIcon(76, 74, 88, 42, pct);
    lastBatteryPct = pct;
  }

  if (centivolts != lastBatteryCentivolts || warnLevel != lastBatteryWarnLevel || usbConnected != lastBatteryUsbConnected) {
    gfx->fillRect(0, 126, SCREEN_W, 13, COLOR_BLACK);
    gfx->fillRect(0, 144, SCREEN_W, 13, COLOR_BLACK);
    gfx->fillRect(0, 162, SCREEN_W, 13, COLOR_BLACK);
    gfx->fillRect(0, 180, SCREEN_W, 13, COLOR_BLACK);
    gfx->fillRect(0, 198, SCREEN_W, 13, COLOR_BLACK);

    char line[40];
    snprintf(line, sizeof(line), "Voltage: %.2fV", vbat);
    gfx->setCursor(12, 130);
    gfx->setTextColor(COLOR_CYAN);
    gfx->setTextSize(1);
    gfx->print(line);

    snprintf(line, sizeof(line), "Battery: %d%%", pct);
    gfx->setCursor(12, 148);
    gfx->setTextColor(COLOR_WHITE);
    gfx->print(line);

    snprintf(line, sizeof(line), usbConnected ? "USB power: connected" : "USB power: disconnected");
    gfx->setCursor(12, 166);
    gfx->setTextColor(usbConnected ? COLOR_YELLOW : COLOR_LIGHTGREY);
    gfx->print(line);

    snprintf(line, sizeof(line), usbConnected ? "Status: charging" : "Status: battery only");
    gfx->setCursor(12, 184);
    gfx->setTextColor(usbConnected ? COLOR_YELLOW : COLOR_LIGHTGREY);
    gfx->print(line);

    snprintf(line, sizeof(line), "Voltage checker");
    gfx->setCursor(12, 202);
    gfx->setTextColor(COLOR_LIGHTGREY);
    gfx->print(line);

    lastBatteryCentivolts = centivolts;
    lastBatteryWarnLevel = warnLevel;
    lastBatteryUsbConnected = usbConnected;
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
  if (!controlPanelVisible || !touched || settingsMenuSelected != SettingsNone) {
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);
  
  if (sx >= 20 && sx <= 56 && sy >= 82 && sy <= 118) {
    settingsMenuSelected = SettingsRoot;
    settingsTouchLatch = true;
    closePicker();
    drawSettingsMenu();
  } else if (sx >= 70 && sx <= 106 && sy >= 82 && sy <= 118) {
    controlPanelVisible = false;
    settingsMenuSelected = SettingsNone;
    showPage(PageStopwatch);
  } else if (sx >= 120 && sx <= 156 && sy >= 82 && sy <= 118) {
    clockMode = (clockMode + 1) % 3;
    drawControlPanel();
  } else if (sx >= 170 && sx <= 206 && sy >= 82 && sy <= 118) {
    settingsMenuSelected = SettingsBrightness;
    drawBrightnessPage();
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
  if (settingsMenuSelected != SettingsRoot || !touched) {
    return;
  }

  // Require finger release + next tap after opening Settings from control panel.
  if (settingsTouchLatch) {
    settingsTouchLatch = false;
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);

  if (sx >= 24 && sx <= 216 && sy >= 74 && sy <= 112) {
    uint32_t seconds = currentClockSeconds();
    settingsEditHour = static_cast<int>((seconds / 3600UL) % 24UL);
    settingsEditMinute = static_cast<int>((seconds / 60UL) % 60UL);
    settingsEditSecond = static_cast<int>(seconds % 60UL);
    closePicker();
    settingsMenuSelected = SettingsClockAdjust;
    drawClockAdjustPage();
  } else if (sx >= 24 && sx <= 216 && sy >= 122 && sy <= 160) {
    closePicker();
    settingsMenuSelected = SettingsThemeColor;
    drawThemeColorPage();
  }
}

void handleClockAdjustTouch(uint16_t rawX, uint16_t rawY, bool touched) {
  if (settingsMenuSelected != SettingsClockAdjust || !touched) {
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);

  if (pickerTarget != PickerNone) {
    const int px = 44;
    const int py = 88;
    const int pw = 152;
    const int ph = 108;
    const int rowY = py + 24;
    const int rowH = 14;

    if (sx >= px + 6 && sx <= px + 24 && sy >= py + 4 && sy <= py + 20) {
      pickerStartValue = max(0, pickerStartValue - 1);
      drawClockAdjustPage();
      return;
    }
    if (sx >= px + pw - 24 && sx <= px + pw - 6 && sy >= py + 4 && sy <= py + 20) {
      pickerStartValue = min(max(0, pickerMaxValue - 4), pickerStartValue + 1);
      drawClockAdjustPage();
      return;
    }
    if (sx >= px + 10 && sx <= px + pw - 10 && sy >= rowY && sy <= rowY + rowH * 5) {
      int row = (sy - rowY) / rowH;
      int selectedValue = pickerStartValue + row;
      if (selectedValue >= 0 && selectedValue <= pickerMaxValue) {
        if (pickerTarget == PickerClockHour) {
          settingsEditHour = selectedValue;
        } else if (pickerTarget == PickerClockMinute) {
          settingsEditMinute = selectedValue;
        } else if (pickerTarget == PickerClockSecond) {
          settingsEditSecond = selectedValue;
        }
      }
      closePicker();
      drawClockAdjustPage();
      return;
    }

    closePicker();
    drawClockAdjustPage();
    return;
  }

  if (sx >= 24 && sx <= 216 && sy >= 100 && sy <= 130) {
    openPicker(PickerClockHour, settingsEditHour, 23);
    drawClockAdjustPage();
  } else if (sx >= 24 && sx <= 216 && sy >= 136 && sy <= 166) {
    openPicker(PickerClockMinute, settingsEditMinute, 59);
    drawClockAdjustPage();
  } else if (sx >= 24 && sx <= 216 && sy >= 172 && sy <= 202) {
    openPicker(PickerClockSecond, settingsEditSecond, 59);
    drawClockAdjustPage();
  } else if (sx >= 84 && sx <= 156 && sy >= 206 && sy <= 230) {
    setClockTime(settingsEditHour, settingsEditMinute, settingsEditSecond);
    closePicker();
    settingsMenuSelected = SettingsRoot;
    drawSettingsMenu();
  }
}

void handleThemeColorTouch(uint16_t rawX, uint16_t rawY, bool touched) {
  if (settingsMenuSelected != SettingsThemeColor) {
    themeSliderActive = 0;
    return;
  }

  // Save is tap-on-release only; slider dragging is continuous while finger is down.
  if (!touched) {
    if (themeSliderActive == 0) {
      int releaseX = 0, releaseY = 0;
      mapTouchRawToScreen(rawX, rawY, releaseX, releaseY);
      if (releaseX >= 84 && releaseX <= 156 && releaseY >= 206 && releaseY <= 230) {
        closePicker();
        settingsMenuSelected = SettingsRoot;
        drawSettingsMenu();
      }
    }
    themeSliderActive = 0;
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);

  // R/G/B slider hit areas (x from 52..188 maps to 0..255).
  auto mapSliderValue = [&](int x) {
    int v = map(x, 52, 188, 0, 255);
    return constrain(v, 0, 255);
  };

  bool changed = false;

  // Latch active row while dragging so horizontal movement stays smooth.
  if (themeSliderActive == 0) {
    if (sy >= 68 && sy <= 102) {
      themeSliderActive = 1;
    } else if (sy >= 108 && sy <= 142) {
      themeSliderActive = 2;
    } else if (sy >= 148 && sy <= 182) {
      themeSliderActive = 3;
    }
  }

  int clampedX = constrain(sx, 52, 188);
  if (themeSliderActive == 1) {
    int v = mapSliderValue(clampedX);
    if (v != clockThemeR) {
      clockThemeR = v;
      changed = true;
    }
  } else if (themeSliderActive == 2) {
    int v = mapSliderValue(clampedX);
    if (v != clockThemeG) {
      clockThemeG = v;
      changed = true;
    }
  } else if (themeSliderActive == 3) {
    int v = mapSliderValue(clampedX);
    if (v != clockThemeB) {
      clockThemeB = v;
      changed = true;
    }
  }

  if (changed) {
    if (themeSliderActive == 1) {
      gfx->fillRect(23, 67, 194, 36, COLOR_BLACK);
      gfx->drawRoundRect(24, 68, 192, 34, 8, COLOR_RED);
      gfx->setTextSize(1);
      gfx->setTextColor(COLOR_RED);
      gfx->setCursor(34, 80);
      gfx->print("R");
      gfx->fillRoundRect(52, 84, 136, 10, 5, COLOR_DARKGREY);
      int fillW = map(clockThemeR, 0, 255, 0, 136);
      fillW = constrain(fillW, 0, 136);
      if (fillW > 0) {
        gfx->fillRoundRect(52, 84, fillW, 10, 5, COLOR_RED);
      }
      int knobX = constrain(52 + fillW, 57, 183);
      gfx->fillCircle(knobX, 89, 9, COLOR_WHITE);
      gfx->drawCircle(knobX, 89, 9, COLOR_RED);
      char vBuf[8];
      snprintf(vBuf, sizeof(vBuf), "%3d", clockThemeR);
      gfx->setTextColor(COLOR_WHITE);
      gfx->setCursor(194, 80);
      gfx->print(vBuf);
    } else if (themeSliderActive == 2) {
      gfx->fillRect(23, 107, 194, 36, COLOR_BLACK);
      gfx->drawRoundRect(24, 108, 192, 34, 8, COLOR_GREEN);
      gfx->setTextSize(1);
      gfx->setTextColor(COLOR_GREEN);
      gfx->setCursor(34, 120);
      gfx->print("G");
      gfx->fillRoundRect(52, 124, 136, 10, 5, COLOR_DARKGREY);
      int fillW = map(clockThemeG, 0, 255, 0, 136);
      fillW = constrain(fillW, 0, 136);
      if (fillW > 0) {
        gfx->fillRoundRect(52, 124, fillW, 10, 5, COLOR_GREEN);
      }
      int knobX = constrain(52 + fillW, 57, 183);
      gfx->fillCircle(knobX, 129, 9, COLOR_WHITE);
      gfx->drawCircle(knobX, 129, 9, COLOR_GREEN);
      char vBuf[8];
      snprintf(vBuf, sizeof(vBuf), "%3d", clockThemeG);
      gfx->setTextColor(COLOR_WHITE);
      gfx->setCursor(194, 120);
      gfx->print(vBuf);
    } else if (themeSliderActive == 3) {
      gfx->fillRect(23, 147, 194, 36, COLOR_BLACK);
      gfx->drawRoundRect(24, 148, 192, 34, 8, COLOR_MIDBLUE);
      gfx->setTextSize(1);
      gfx->setTextColor(COLOR_MIDBLUE);
      gfx->setCursor(34, 160);
      gfx->print("B");
      gfx->fillRoundRect(52, 164, 136, 10, 5, COLOR_DARKGREY);
      int fillW = map(clockThemeB, 0, 255, 0, 136);
      fillW = constrain(fillW, 0, 136);
      if (fillW > 0) {
        gfx->fillRoundRect(52, 164, fillW, 10, 5, COLOR_MIDBLUE);
      }
      int knobX = constrain(52 + fillW, 57, 183);
      gfx->fillCircle(knobX, 169, 9, COLOR_WHITE);
      gfx->drawCircle(knobX, 169, 9, COLOR_MIDBLUE);
      char vBuf[8];
      snprintf(vBuf, sizeof(vBuf), "%3d", clockThemeB);
      gfx->setTextColor(COLOR_WHITE);
      gfx->setCursor(194, 160);
      gfx->print(vBuf);
    }

    uint16_t preview = currentClockTextColor();
    gfx->fillRoundRect(24, 184, 52, 18, 6, preview);
    gfx->drawRoundRect(24, 184, 52, 18, 6, COLOR_WHITE);
  }
}

void handleBrightnessTouch(uint16_t rawX, uint16_t rawY, bool touched) {
  if (settingsMenuSelected != SettingsBrightness || !touched) {
    return;
  }

  int sx = 0, sy = 0;
  mapTouchRawToScreen(rawX, rawY, sx, sy);

  if (sx >= 24 && sx <= 216 && sy >= 124 && sy <= 156) {
    int newBrightness = map(sx, 24, 216, 16, 255);
    newBrightness = constrain(newBrightness, 16, 255);
    if (newBrightness != brightnessLevel) {
      brightnessLevel = newBrightness;
      applyBrightness();
      drawBrightnessPage();
    }
  } else if (sx >= 84 && sx <= 156 && sy >= 206 && sy <= 230) {
    settingsMenuSelected = SettingsNone;
    drawControlPanel();
  }
}

void handleSwipe(uint8_t gesture, uint16_t rawY) {
  if (gesture == GestureNone) {
    return;
  }

  // Block page/home swipes while picker is open; picker movement is touch-drag handled.
  if (pickerTarget != PickerNone) {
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

  // Picker drag is continuous and independent of tap-release click routing.
  if (pickerTarget != PickerNone) {
    handlePickerDrag(rawX, rawY, touched);
  }
  
  // Route input only to the active UI layer.
  if (settingsMenuSelected == SettingsRoot) {
    handleSettingsMenuTouch(tapRawX, tapRawY, tapRelease);
    return;
  }
  if (settingsMenuSelected == SettingsClockAdjust) {
    handleClockAdjustTouch(tapRawX, tapRawY, tapRelease);
    return;
  }
  if (settingsMenuSelected == SettingsThemeColor) {
    uint16_t themeRawX = tapRelease ? tapRawX : rawX;
    uint16_t themeRawY = tapRelease ? tapRawY : rawY;
    handleThemeColorTouch(themeRawX, themeRawY, touched);
    return;
  }
  if (settingsMenuSelected == SettingsBrightness) {
    handleBrightnessTouch(rawX, rawY, touched);
    return;
  }

  if (controlPanelVisible) {
    handleControlPanelTouch(tapRawX, tapRawY, tapRelease);
    return;
  }

  handleStopwatchPageTouch(tapRawX, tapRawY, tapRelease);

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
  analogWriteRange(255);
  applyBrightness();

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
    int pct = stableBatteryPercent(vbat);
    Serial.printf("health page=%u vbat=%.3fV pct=%d usb=%d\n", static_cast<unsigned>(activePage), vbat, pct, usbPowerConnected() ? 1 : 0);
  }
}