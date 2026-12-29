#ifndef AGR12_ARRAY_H
#define AGR12_ARRAY_H

#include <Arduino.h>
#include <Wire.h>

class AGR12_Array {
 public:
  static constexpr uint8_t SENSOR_COUNT = 8;

  AGR12_Array(uint8_t tcaAddr = 0x70, uint8_t sensorAddr = 0x50);

  // ADM_MainBoard v2应传入SDA=4、SCL=5；AGR12最高只允许30kHz。
  bool begin(int sda, int scl, uint32_t clockHz = 25000);

  bool multiplexerOnline();
  bool readPressure(uint8_t channel, float& pressureKPa);

  // 先触发8路、等待一次85ms，再依次读取，避免8x85ms的阻塞。
  void readAll(float pressureKPa[SENSOR_COUNT],
               bool valid[SENSOR_COUNT]);

 private:
  uint8_t _tcaAddr;
  uint8_t _sensorAddr;

  bool selectChannel(uint8_t channel);
  void closeChannels();
  bool triggerMeasurement();
  bool readMeasurement(float& pressureKPa);
};

#endif
