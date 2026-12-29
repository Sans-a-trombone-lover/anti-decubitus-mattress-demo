/*
 * 防压疮床垫8区压力闭环控制
 * 硬件：ADM_MainBoard v2 / ESP32-S3
 *
 * 原理图对应：
 *   SDA=GPIO4，SCL=GPIO5，I2C=25kHz
 *   TCA9548A=0x70，AGR12=0x50
 *   阀0~7=GPIO10~17（HIGH=开阀）
 *   绿灯=GPIO6，黄灯=GPIO7
 *
 * 气泵不由主板控制，因此开阀前必须明确外部气路方向：
 *   F/f：充气模式（人工先打开气泵）
 *   V/v：放气模式（人工先关闭气泵，并确认开阀能够排气）
 *   H/h：保压模式（全部关阀）
 *   R/r：清除执行故障，同时返回保压模式
 *   S/s：立即打印状态
 * 串口波特率：115200
 *
 * 下面的压力值仅是课程实验初值，表示气囊内部表压，不等同于
 * 人体界面压力。正式使用前必须结合气囊和界面压力测试重新标定。
 */

#include <Arduino.h>
#include <math.h>
#include "AGR12_Array.h"

constexpr uint8_t PIN_LED_RUN = 6;
constexpr uint8_t PIN_LED_ERR = 7;
constexpr uint8_t VALVE_COUNT = 8;
constexpr uint8_t VALVE_PIN[VALVE_COUNT] = {
    10, 11, 12, 13, 14, 15, 16, 17};

constexpr float P_LOW_KPA = 2.0f;
constexpr float P_TARGET_KPA = 3.0f;
constexpr float P_HIGH_KPA = 4.0f;
constexpr float P_ALARM_KPA = 8.0f;

constexpr uint32_t SAMPLE_INTERVAL_MS = 1000;
constexpr uint32_t REPORT_INTERVAL_MS = 2000;
constexpr uint32_t MAX_VALVE_OPEN_MS = 15000;
constexpr uint32_t DIRECTION_CHECK_DELAY_MS = 1500;
constexpr float WRONG_DIRECTION_MARGIN_KPA = 0.30f;
constexpr float FILTER_ALPHA = 0.35f;
constexpr uint8_t SENSOR_FAULT_LIMIT = 3;

enum class WorkMode : uint8_t {
  HOLD,
  FILL,
  VENT
};

struct Zone {
  float pressureKPa = NAN;
  bool filterReady = false;
  bool sampleValid = false;
  bool sensorFault = false;
  bool actuatorFault = false;
  bool pressureAlarm = false;
  bool valveOpen = false;
  uint8_t failureStreak = 0;
  uint32_t valveOpenMs = 0;
  float actionStartPressureKPa = NAN;
};

AGR12_Array sensors;
Zone zones[VALVE_COUNT];
WorkMode workMode = WorkMode::HOLD;

uint32_t lastSampleMs = 0;
uint32_t lastReportMs = 0;
bool tcaFault = false;

const char* modeName(WorkMode mode) {
  switch (mode) {
    case WorkMode::FILL: return "FILL";
    case WorkMode::VENT: return "VENT";
    default: return "HOLD";
  }
}

void setValve(uint8_t channel, bool open) {
  if (channel >= VALVE_COUNT) return;
  Zone& zone = zones[channel];
  if (zone.valveOpen == open) return;

  zone.valveOpen = open;
  digitalWrite(VALVE_PIN[channel], open ? HIGH : LOW);

  if (open) {
    zone.valveOpenMs = millis();
    zone.actionStartPressureKPa = zone.pressureKPa;
  } else {
    zone.valveOpenMs = 0;
    zone.actionStartPressureKPa = NAN;
  }
}

void closeAllValves() {
  for (uint8_t i = 0; i < VALVE_COUNT; ++i) setValve(i, false);
}

void setMode(WorkMode newMode) {
  // 切换外部泵/气路状态时先关阀，避免瞬间反向动作。
  closeAllValves();
  workMode = newMode;
  Serial.printf("[MODE] %s\n", modeName(workMode));
}

void registerFailure(uint8_t channel) {
  Zone& zone = zones[channel];
  zone.sampleValid = false;
  if (zone.failureStreak < 255) ++zone.failureStreak;
  if (zone.failureStreak >= SENSOR_FAULT_LIMIT) zone.sensorFault = true;

  // 任何一次采样失败都立即关阀，禁止使用旧读数继续控制。
  setValve(channel, false);
}

void registerSample(uint8_t channel, float pressureKPa) {
  Zone& zone = zones[channel];
  zone.sampleValid = true;
  zone.sensorFault = false;
  zone.failureStreak = 0;

  if (!zone.filterReady) {
    zone.pressureKPa = pressureKPa;
    zone.filterReady = true;
  } else {
    zone.pressureKPa +=
        FILTER_ALPHA * (pressureKPa - zone.pressureKPa);
  }

  zone.pressureAlarm = zone.pressureKPa >= P_ALARM_KPA;
}

void sampleSensors() {
  float pressure[VALVE_COUNT] = {};
  bool valid[VALVE_COUNT] = {};
  sensors.readAll(pressure, valid);

  uint8_t validCount = 0;
  for (uint8_t i = 0; i < VALVE_COUNT; ++i) {
    if (valid[i]) {
      ++validCount;
      registerSample(i, pressure[i]);
    } else {
      registerFailure(i);
    }
  }
  tcaFault = validCount == 0 && !sensors.multiplexerOnline();
}

void latchActuatorFault(uint8_t channel, const char* reason) {
  setValve(channel, false);
  zones[channel].actuatorFault = true;
  Serial.printf("[FAULT] Z%u %s\n", channel, reason);
}

void controlZone(uint8_t channel) {
  Zone& zone = zones[channel];

  if (!zone.sampleValid || zone.sensorFault || zone.actuatorFault ||
      workMode == WorkMode::HOLD) {
    setValve(channel, false);
    return;
  }

  // 充气模式检测到过压时只能关闭阀，不能继续从泵端进气。
  if (workMode == WorkMode::FILL && zone.pressureAlarm) {
    setValve(channel, false);
    return;
  }

  // 双阈值+目标停止点形成滞回，避免阀在阈值附近频繁抖动。
  if (workMode == WorkMode::FILL) {
    if (!zone.valveOpen && zone.pressureKPa < P_LOW_KPA) {
      setValve(channel, true);
    } else if (zone.valveOpen && zone.pressureKPa >= P_TARGET_KPA) {
      setValve(channel, false);
    }
  } else if (workMode == WorkMode::VENT) {
    if (!zone.valveOpen && zone.pressureKPa > P_HIGH_KPA) {
      setValve(channel, true);
    } else if (zone.valveOpen && zone.pressureKPa <= P_TARGET_KPA) {
      setValve(channel, false);
    }
  }

  if (!zone.valveOpen) return;

  const uint32_t openDuration = millis() - zone.valveOpenMs;
  if (openDuration >= MAX_VALVE_OPEN_MS) {
    latchActuatorFault(channel, "valve timeout");
    return;
  }

  // 开阀后压力反向变化，通常说明外部泵状态或气路方向错误。
  if (openDuration >= DIRECTION_CHECK_DELAY_MS &&
      !isnan(zone.actionStartPressureKPa)) {
    if (workMode == WorkMode::FILL &&
        zone.pressureKPa <
            zone.actionStartPressureKPa - WRONG_DIRECTION_MARGIN_KPA) {
      latchActuatorFault(channel, "pressure fell while filling");
    } else if (workMode == WorkMode::VENT &&
               zone.pressureKPa >
                   zone.actionStartPressureKPa +
                       WRONG_DIRECTION_MARGIN_KPA) {
      latchActuatorFault(channel, "pressure rose while venting");
    }
  }
}

void updateControl() {
  for (uint8_t i = 0; i < VALVE_COUNT; ++i) controlZone(i);
}

bool hasFaultOrAlarm() {
  if (tcaFault) return true;
  for (uint8_t i = 0; i < VALVE_COUNT; ++i) {
    if (zones[i].sensorFault || zones[i].actuatorFault ||
        zones[i].pressureAlarm) {
      return true;
    }
  }
  return false;
}

void updateLEDs() {
  static uint32_t lastBlinkMs = 0;
  static bool blinkState = false;

  const bool fault = hasFaultOrAlarm();
  digitalWrite(PIN_LED_RUN, fault ? LOW : HIGH);

  if (!fault) {
    blinkState = false;
    digitalWrite(PIN_LED_ERR, LOW);
  } else if (millis() - lastBlinkMs >= 300) {
    lastBlinkMs = millis();
    blinkState = !blinkState;
    digitalWrite(PIN_LED_ERR, blinkState ? HIGH : LOW);
  }
}

void printStatus() {
  Serial.printf("\n[STATUS] mode=%s TCA=%s\n",
                modeName(workMode), tcaFault ? "FAULT" : "OK");
  for (uint8_t i = 0; i < VALVE_COUNT; ++i) {
    const Zone& zone = zones[i];
    Serial.printf("Z%u P=", i);
    if (zone.filterReady) {
      Serial.printf("%6.2f", zone.pressureKPa);
    } else {
      Serial.print("---");
    }
    Serial.printf("kPa valve=%s sample=%s sensor=%s actuator=%s alarm=%s\n",
                  zone.valveOpen ? "OPEN" : "CLOSED",
                  zone.sampleValid ? "OK" : "BAD",
                  zone.sensorFault ? "FAULT" : "OK",
                  zone.actuatorFault ? "FAULT" : "OK",
                  zone.pressureAlarm ? "HIGH" : "OK");
  }
}

void clearActuatorFaults() {
  setMode(WorkMode::HOLD);
  for (uint8_t i = 0; i < VALVE_COUNT; ++i) {
    zones[i].actuatorFault = false;
  }
  Serial.println("[RESET] actuator faults cleared; mode=HOLD");
}

void handleSerial() {
  while (Serial.available() > 0) {
    const char command = Serial.read();
    switch (command) {
      case 'F':
      case 'f':
        setMode(WorkMode::FILL);
        Serial.println("[NOTICE] confirm external pump is ON");
        break;
      case 'V':
      case 'v':
        setMode(WorkMode::VENT);
        Serial.println(
            "[NOTICE] confirm pump is OFF and valve path can vent");
        break;
      case 'H':
      case 'h':
        setMode(WorkMode::HOLD);
        break;
      case 'R':
      case 'r':
        clearActuatorFaults();
        break;
      case 'S':
      case 's':
        printStatus();
        break;
      default:
        break;  // 忽略回车、换行等字符。
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_LED_RUN, OUTPUT);
  pinMode(PIN_LED_ERR, OUTPUT);
  digitalWrite(PIN_LED_RUN, LOW);
  digitalWrite(PIN_LED_ERR, LOW);

  for (uint8_t i = 0; i < VALVE_COUNT; ++i) {
    pinMode(VALVE_PIN[i], OUTPUT);
    digitalWrite(VALVE_PIN[i], LOW);
  }

  tcaFault = !sensors.begin(4, 5, 25000);

  Serial.println("\n=== ADM anti-decubitus mattress controller ===");
  Serial.println("I2C: SDA=GPIO4 SCL=GPIO5 25kHz");
  Serial.println("Commands: F=fill V=vent H=hold R=reset S=status");
  Serial.println("Startup: HOLD, all valves closed");

  sampleSensors();
  updateControl();
  updateLEDs();
  printStatus();
  lastSampleMs = millis();
  lastReportMs = millis();
}

void loop() {
  handleSerial();

  const uint32_t now = millis();
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;
    sampleSensors();
    updateControl();
  }

  if (now - lastReportMs >= REPORT_INTERVAL_MS) {
    lastReportMs = now;
    printStatus();
  }

  updateLEDs();
  delay(2);
}
