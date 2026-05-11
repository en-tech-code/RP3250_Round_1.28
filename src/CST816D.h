#ifndef CST816D_H
#define CST816D_H

#include <Arduino.h>
#include <Wire.h>

#define I2C_ADDR_CST816D 0x15

enum Gesture {
  GestureNone = 0x00,
  GestureSlideDown = 0x01,
  GestureSlideUp = 0x02,
  GestureSlideLeft = 0x03,
  GestureSlideRight = 0x04,
  GestureSingleTap = 0x05,
  GestureDoubleTap = 0x0B,
  GestureLongPress = 0x0C
};

class CST816D {
public:
  CST816D(int8_t sdaPin = -1, int8_t sclPin = -1, int8_t rstPin = -1, int8_t intPin = -1,
          TwoWire *wire = &Wire);

  void begin();
  bool getTouch(uint16_t *x, uint16_t *y, uint8_t *gesture);
  bool isConnected();

private:
  int8_t _sda;
  int8_t _scl;
  int8_t _rst;
  int8_t _int;
  TwoWire *_wire;

  uint8_t i2cRead(uint8_t addr);
  uint8_t i2cReadContinuous(uint8_t addr, uint8_t *data, uint32_t length);
  void i2cWrite(uint8_t addr, uint8_t data);
};

#endif