#include "AGR12_Array.h"

AGR12_Array::AGR12_Array(uint8_t tcaAddr, uint8_t sensorAddr)
    : _tcaAddr(tcaAddr), _sensorAddr(sensorAddr) {}

bool AGR12_Array::begin(int sda, int scl, uint32_t clockHz) {
  // ESP32 Arduino Core支持在begin中指定引脚和频率。
  Wire.begin(sda, scl, clockHz);
  return multiplexerOnline();
}

bool AGR12_Array::multiplexerOnline() {
  Wire.beginTransmission(_tcaAddr);
  return Wire.endTransmission() == 0;
}

bool AGR12_Array::selectChannel(uint8_t channel) {
  if (channel >= SENSOR_COUNT) return false;

  Wire.beginTransmission(_tcaAddr);
  Wire.write(static_cast<uint8_t>(1U << channel));
  return Wire.endTransmission() == 0;
}

void AGR12_Array::closeChannels() {
  Wire.beginTransmission(_tcaAddr);
  Wire.write(0x00);
  Wire.endTransmission();
}

bool AGR12_Array::triggerMeasurement() {
  Wire.beginTransmission(_sensorAddr);
  Wire.write(0xAC);
  Wire.write(0x12);
  return Wire.endTransmission() == 0;
}

bool AGR12_Array::readMeasurement(float& pressureKPa) {
  const uint8_t received =
      Wire.requestFrom(_sensorAddr, static_cast<uint8_t>(3));
  if (received != 3 || Wire.available() < 3) return false;

  const uint8_t data0 = Wire.read();
  const uint8_t data1 = Wire.read();
  const uint8_t crc = Wire.read();
  if (crc != static_cast<uint8_t>(data0 ^ data1)) return false;

  const uint16_t combined =
      (static_cast<uint16_t>(data0) << 8) | data1;
  const int16_t raw = static_cast<int16_t>(combined);
  pressureKPa = static_cast<float>(raw) / 10.0f;
  return true;
}

bool AGR12_Array::readPressure(uint8_t channel, float& pressureKPa) {
  if (!selectChannel(channel) || !triggerMeasurement()) {
    closeChannels();
    return false;
  }

  delay(85);  // AGR12手册要求等待至少80ms。
  const bool ok = selectChannel(channel) && readMeasurement(pressureKPa);
  closeChannels();
  return ok;
}

void AGR12_Array::readAll(float pressureKPa[SENSOR_COUNT],
                          bool valid[SENSOR_COUNT]) {
  bool triggered[SENSOR_COUNT] = {};

  // 各路传感器可在被触发后并行完成内部测量。
  for (uint8_t channel = 0; channel < SENSOR_COUNT; ++channel) {
    triggered[channel] =
        selectChannel(channel) && triggerMeasurement();
  }
  closeChannels();

  delay(85);

  for (uint8_t channel = 0; channel < SENSOR_COUNT; ++channel) {
    valid[channel] = triggered[channel] && selectChannel(channel) &&
                     readMeasurement(pressureKPa[channel]);
  }
  closeChannels();
}
