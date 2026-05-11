#include "CST816D.h"

CST816D::CST816D(int8_t sdaPin, int8_t sclPin, int8_t rstPin, int8_t intPin, TwoWire *wire)
  : _sda(sdaPin), _scl(sclPin), _rst(rstPin), _int(intPin), _wire(wire) {}

void CST816D::begin() {
  if (_wire == nullptr) {
    _wire = &Wire;
  }

  if (_sda >= 0 && _scl >= 0) {
    _wire->setSDA(_sda);
    _wire->setSCL(_scl);
  }
  _wire->begin();
  _wire->setClock(400000);

  if (_rst >= 0) {
    pinMode(_rst, OUTPUT);
    digitalWrite(_rst, LOW);
    delay(10);
    digitalWrite(_rst, HIGH);
    delay(300);
  }

  if (_int >= 0) {
    pinMode(_int, INPUT_PULLUP);
  }

  // Disable automatic low-power mode.
  i2cWrite(0xFE, 0xFF);
}

bool CST816D::isConnected() {
  if (_wire == nullptr) {
    return false;
  }
  _wire->beginTransmission(I2C_ADDR_CST816D);
  return _wire->endTransmission() == 0;
}

bool CST816D::getTouch(uint16_t *x, uint16_t *y, uint8_t *gesture) {
  bool touching = i2cRead(0x02) > 0;

  *gesture = i2cRead(0x01);
  if (!(*gesture == GestureSlideUp || *gesture == GestureSlideDown || *gesture == GestureSlideLeft ||
        *gesture == GestureSlideRight || *gesture == GestureSingleTap || *gesture == GestureDoubleTap ||
        *gesture == GestureLongPress)) {
    *gesture = GestureNone;
  }

  uint8_t data[4] = {0};
  if (i2cReadContinuous(0x03, data, 4) != 0) {
    return false;
  }

  *x = static_cast<uint16_t>(((data[0] & 0x0F) << 8) | data[1]);
  *y = static_cast<uint16_t>(((data[2] & 0x0F) << 8) | data[3]);

  return touching;
}

uint8_t CST816D::i2cRead(uint8_t addr) {
  _wire->beginTransmission(I2C_ADDR_CST816D);
  _wire->write(addr);
  if (_wire->endTransmission(false) != 0) {
    return 0;
  }

  uint8_t count = _wire->requestFrom(I2C_ADDR_CST816D, static_cast<uint8_t>(1));
  if (count != 1 || !_wire->available()) {
    return 0;
  }

  return _wire->read();
}

uint8_t CST816D::i2cReadContinuous(uint8_t addr, uint8_t *data, uint32_t length) {
  _wire->beginTransmission(I2C_ADDR_CST816D);
  _wire->write(addr);
  if (_wire->endTransmission(false) != 0) {
    return 1;
  }

  uint8_t got = _wire->requestFrom(I2C_ADDR_CST816D, static_cast<uint8_t>(length));
  if (got != length) {
    return 2;
  }

  for (uint32_t i = 0; i < length; i++) {
    if (!_wire->available()) {
      return 3;
    }
    data[i] = _wire->read();
  }

  return 0;
}

void CST816D::i2cWrite(uint8_t addr, uint8_t data) {
  _wire->beginTransmission(I2C_ADDR_CST816D);
  _wire->write(addr);
  _wire->write(data);
  _wire->endTransmission();
}
