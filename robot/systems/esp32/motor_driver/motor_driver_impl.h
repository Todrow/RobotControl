#pragma once

/* ESP32-C3: two bidirectional ESCs. Sensors are enabled independently at build time.
 * UART1 RX20/TX21, 115200 8N1; commands R:<-100..100>%|L:<-100..100>% + LF.
 * LIGHT:<raw 0..4095>|MV:<millivolts> is sent every 100 ms.
<<<<<<< HEAD
 * MPU6500 relative heading: G:<centidegrees>, a separate line.
=======
 * MPU6500 + QMC5883P through MPU bypass: G:<centidegrees>, a separate line.
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
 * Missing/stale IMU emits no G. No wheel encoders are fitted.
 * Light sensor documentation: https://wiki.amperka.ru/продукты:troyka-light-sensor
 * ADC API: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html
 */
#include <Arduino.h>
#include <esp_arduino_version.h>
<<<<<<< HEAD
#ifdef ROBOT_ENABLE_MPU
#include "mpu_imu.h"
#endif
#if defined(ROBOT_ENABLE_GYRO_STEERING) && !defined(ROBOT_ENABLE_MPU)
#error "ROBOT_ENABLE_GYRO_STEERING requires ROBOT_ENABLE_MPU"
#endif
=======
#include "imu_compass.h"
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
const int UART_RX_PIN = 20;
const int UART_TX_PIN = 21;
const uint32_t UART_BAUD = 115200;

// Проверено на стенде: сигнал GPIO3 идёт на ПРАВОЕ колесо, GPIO4 — на ЛЕВОЕ.
const int ESC_RIGHT_PIN = 3;
const int ESC_LEFT_PIN = 4;

// Право и лево у робота физически перепутаны (где-то скрещены провода к ESC),
// перепаивать не стали — вместо этого разворачиваем R/L прямо на входе
// команды, в receiveByte(). Калибровку ниже (TRIM/GAIN/DIRECTION) это не
// трогает: она привязана к конкретному GPIO/ESC, а не к тому, какая команда
// на него в итоге пришла. Если провода всё же перепаяют — верни false.
const bool SWAP_RIGHT_LEFT = true;

// Обе связки "ESC + мотор" оказались инвертированы относительно знака команды.
const int RIGHT_DIRECTION = -1;
const int LEFT_DIRECTION = -1;

// Границы, объявленные при attach(); фактический выход всегда внутри
// PWM_NEUTRAL +- PWM_MAX_OFFSET.
const int PWM_MIN = 1000;
const int PWM_NEUTRAL = 1500;
const int PWM_MAX = 2000;

// Ход на 100% от нейтрали, в микросекундах. Сжатая шкала (150 вместо 400)
// повышает разрешение команды: 1% = 1.5 мкс, рабочие проценты уходят из
// самого низа диапазона ESC.
const int PWM_MAX_OFFSET = 150;

// Минимальное отклонение, с которого колесо вообще страгивается.
// На текущем железе порог ниже 5%, поэтому компенсация не нужна.
const int PWM_DEADBAND_US = 0;

// Индивидуальная добавка к отклонению, мкс. Плюс — если это колесо
// трогается позже второго.
const int RIGHT_TRIM_US = 0;
const int LEFT_TRIM_US = 2;

// Масштаб скорости по каналам, 1000 = без изменений.
const int RIGHT_GAIN_PERMILLE = 1000;
const int LEFT_GAIN_PERMILLE = 900;


#ifdef ROBOT_ENABLE_LIGHT
const int LIGHT_PIN = 0;
#endif
const uint32_t COMMAND_TIMEOUT_MS = 500;
uint32_t lastCommandMs = 0, lastByteMs = 0;
#if defined(ROBOT_ENABLE_LIGHT) || defined(ROBOT_ENABLE_MPU)
uint32_t lastReportMs = 0;
#endif
int lastRightPercent = 0, lastLeftPercent = 0;
char rxLine[32];
size_t rxLength = 0;
bool commandActive = false, discardLine = false;
constexpr int PWM_BITS = 14;
constexpr int RIGHT_CHANNEL = 0, LEFT_CHANNEL = 1;
<<<<<<< HEAD
#ifdef ROBOT_ENABLE_MPU
robot_imu::MpuImu imu;
bool diagnostics = false;
uint32_t lastDiagnosticMs = 0;
#endif
#ifdef ROBOT_ENABLE_GYRO_STEERING
robot_imu::YawControl yawControl;
// Motor-channel correction sign; independent of the sensor axis mapping.
constexpr int YAW_SIGN = 1;
#endif
=======
robot_imu::ImuCompass imu;
robot_imu::YawControl yawControl;
// Motor-channel correction sign; independent of the sensor axis mapping.
constexpr int YAW_SIGN = 1;
bool calibrationLock = false, diagnostics = false;
uint32_t lastDiagnosticMs = 0;
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f

int pulseFor(int percent, int direction, int trim, int gain, int correctionUs) {
  if (percent == 0) return PWM_NEUTRAL;
  const int magnitudePercent = (percent > 0) ? percent : -percent;
  const int span = PWM_MAX_OFFSET - PWM_DEADBAND_US;
  int magnitude = PWM_DEADBAND_US + (magnitudePercent * span) / 100;
  magnitude = magnitude * gain / 1000 + trim + correctionUs;
  if (magnitude > PWM_MAX_OFFSET) magnitude = PWM_MAX_OFFSET;
  if (magnitude < 0) magnitude = 0;
  const int offset = (percent > 0) ? magnitude : -magnitude;
  return PWM_NEUTRAL + direction * offset;
}
void writePulse(int channel, int micros) {
  const uint32_t duty = static_cast<uint32_t>(micros) * ((1u << PWM_BITS)-1u) / 20000u;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(channel, duty);
#else
  ledcWrite(channel, duty);
#endif
}
void applyPulses() {
<<<<<<< HEAD
#ifdef ROBOT_ENABLE_GYRO_STEERING
  const int s = lastRightPercent >= 0 ? 1 : -1;
  const int half = yawControl.correction / 2 * s * YAW_SIGN;
#else
  constexpr int half = 0;
#endif
=======
  const int s = lastRightPercent >= 0 ? 1 : -1;
  const int half = yawControl.correction / 2 * s * YAW_SIGN;
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
  writePulse(RIGHT_CHANNEL, pulseFor(lastRightPercent, RIGHT_DIRECTION, RIGHT_TRIM_US, RIGHT_GAIN_PERMILLE, -half));
  writePulse(LEFT_CHANNEL, pulseFor(lastLeftPercent, LEFT_DIRECTION, LEFT_TRIM_US, LEFT_GAIN_PERMILLE, half));
}
void stopMotors() {
  lastRightPercent = lastLeftPercent = 0;
<<<<<<< HEAD
#ifdef ROBOT_ENABLE_GYRO_STEERING
  yawControl.command(0, 0);
#endif
=======
  yawControl.command(0, 0);
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
  applyPulses();
}
bool parsePercent(const char *&cursor, int &percent) {
  int sign = 1;
  if (*cursor == '-' || *cursor == '+') {
    if (*cursor == '-') sign = -1;
    ++cursor;
  }
  if (*cursor < '0' || *cursor > '9') return false;
  int value = 0;
  while (*cursor >= '0' && *cursor <= '9') {
    value = value * 10 + (*cursor - '0');
    if (value > 100) return false;
    ++cursor;
  }
  if (*cursor != '%') return false;
  ++cursor;
  percent = sign * value;
  return true;
}

bool parseCommand(const char *line, int &right, int &left) {
  const char *cursor = line;
  if (*cursor++ != 'R' || *cursor++ != ':') return false;
  if (!parsePercent(cursor, right)) return false;
  if (*cursor++ != '|' || *cursor++ != 'L' || *cursor++ != ':') return false;
  if (!parsePercent(cursor, left)) return false;
  if (*cursor == '\r') ++cursor;
  return *cursor == '\0';
}

void receiveByte(char ch) {
  lastByteMs = millis();
  if (ch == '\n') {
    if (!discardLine && rxLength > 0) {
      rxLine[rxLength] = '\0';
      int right = 0;
      int left = 0;
      // Оба двигателя меняются только после проверки всей строки.
      if (!calibrationLock && parseCommand(rxLine, right, left)) {
        lastRightPercent = SWAP_RIGHT_LEFT ? left : right;
        lastLeftPercent = SWAP_RIGHT_LEFT ? right : left;
        lastCommandMs = millis();
        commandActive = true;
<<<<<<< HEAD
#ifdef ROBOT_ENABLE_GYRO_STEERING
        yawControl.command(lastRightPercent, lastLeftPercent);
#endif
=======
        yawControl.command(lastRightPercent, lastLeftPercent);
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
        applyPulses();
      }
    }
    rxLength = 0;
    discardLine = false;
    return;
  }
  if (discardLine) return;
  // Переполненную/повреждённую строку отбрасываем целиком до LF.
  if (rxLength >= sizeof(rxLine) - 1 ||
      (ch != '\r' && (ch < ' ' || ch > '~'))) {
    rxLength = 0;
    discardLine = true;
    return;
  }
  rxLine[rxLength++] = ch;
}


void setup() {
  Serial.begin(115200);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  const bool rightOk = ledcAttachChannel(ESC_RIGHT_PIN, 50, PWM_BITS, RIGHT_CHANNEL);
  const bool leftOk = ledcAttachChannel(ESC_LEFT_PIN, 50, PWM_BITS, LEFT_CHANNEL);
  if (!rightOk || !leftOk) { while (true) delay(1000); }
#else
  ledcSetup(RIGHT_CHANNEL, 50, PWM_BITS);
  ledcSetup(LEFT_CHANNEL, 50, PWM_BITS);
  ledcAttachPin(ESC_RIGHT_PIN, RIGHT_CHANNEL);
  ledcAttachPin(ESC_LEFT_PIN, LEFT_CHANNEL);
#endif
  stopMotors();
#ifdef ROBOT_ENABLE_LIGHT
  pinMode(LIGHT_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(LIGHT_PIN, ADC_11db);
#endif
  delay(3000); // ESC arming in neutral; commands are not buffered during arming.
<<<<<<< HEAD
#ifdef ROBOT_ENABLE_MPU
  imu.begin(); // stationary calibration, motors still neutral, UART not yet open
#endif
=======
  imu.begin(); // stationary calibration, motors still neutral, UART not yet open
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
  Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
}
void checkCommandTimeout() {
  if (commandActive && static_cast<uint32_t>(millis()-lastCommandMs) >= COMMAND_TIMEOUT_MS) {
    stopMotors(); commandActive = false;
  }
}
void loop() {
  const uint32_t now = millis();
  checkCommandTimeout();
<<<<<<< HEAD
#ifdef ROBOT_ENABLE_MPU
  for (int i = 0; i < 16 && Serial.available() > 0; ++i) {
    if (Serial.read() == 'm') diagnostics = !diagnostics;
=======
  for (int i = 0; i < 16 && Serial.available() > 0; ++i) {
    const int ch = Serial.read();
    if (ch == 'c') {
      stopMotors(); commandActive = false; calibrationLock = true;
      rxLength = 0; discardLine = true;
      imu.startCalibration();
      Serial.println("Motors locked until USB 'a' AFTER calibration");
    } else if (ch == 'a' && calibrationLock && !imu.calibrating()) {
      // Discard the partial command that may have arrived during calibration.
      rxLength = 0; discardLine = true;
      calibrationLock = false;
      Serial.println("Motor lock released; waiting for fresh UART command");
    } else if (ch == 'm') diagnostics = !diagnostics;
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
  }
#endif
  if (rxLength && static_cast<uint32_t>(now-lastByteMs) >= COMMAND_TIMEOUT_MS) {
    rxLength = 0; discardLine = true;
  }
  for (size_t i = 0; i < 64 && Serial1.available() > 0; ++i) {
    const int ch = Serial1.read();
    if (ch >= 0) receiveByte(static_cast<char>(ch));
  }
<<<<<<< HEAD
#ifdef ROBOT_ENABLE_MPU
  const bool driveNeutral = lastRightPercent == 0 && lastLeftPercent == 0;
#ifdef ROBOT_ENABLE_GYRO_STEERING
  const bool sampled = imu.update(driveNeutral);
#else
  imu.update(driveNeutral);
#endif
  checkCommandTimeout(); // I2C failure must not extend an expired motor command
#ifdef ROBOT_ENABLE_GYRO_STEERING
  if (!imu.fresh() || !commandActive) {
=======
  const bool sampled = imu.update();
  checkCommandTimeout(); // I2C failure must not extend an expired motor command
  if (!imu.fresh() || !commandActive || calibrationLock) {
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
    yawControl.reset();
    if (commandActive) applyPulses();
  } else if (sampled) {
    yawControl.update(imu.filter.rate, imu.dt);
    applyPulses();
  }
<<<<<<< HEAD
#endif
#endif
#if defined(ROBOT_ENABLE_LIGHT) || defined(ROBOT_ENABLE_MPU)
=======
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
  if (static_cast<uint32_t>(now-lastReportMs) >= 100) {
    lastReportMs = now;
    char line[40];
#ifdef ROBOT_ENABLE_LIGHT
    uint32_t raw = 0, mv = 0;
    for (int i = 0; i < 8; ++i) { raw += analogRead(LIGHT_PIN); mv += analogReadMilliVolts(LIGHT_PIN); }
    const int n = snprintf(line, sizeof line, "LIGHT:%lu|MV:%lu\n",
        static_cast<unsigned long>(raw/8), static_cast<unsigned long>(mv/8));
    if (n > 0 && n < static_cast<int>(sizeof line) && Serial1.availableForWrite() >= n)
      Serial1.write(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
<<<<<<< HEAD
#endif
#ifdef ROBOT_ENABLE_MPU
    // Keep LIGHT intact: the Pi light parser requires a complete standalone line.
    if (imu.fresh()) {
=======
    // Keep LIGHT intact: the Pi light parser requires a complete standalone line.
    if (imu.fresh() && !calibrationLock) {
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
      const int g = snprintf(line, sizeof(line), "G:%.0f\n", static_cast<double>(imu.filter.heading)*100);
      if (g > 0 && g < static_cast<int>(sizeof(line)) && Serial1.availableForWrite() >= g)
        Serial1.write(reinterpret_cast<const uint8_t*>(line), g);
    }
<<<<<<< HEAD
#endif
=======
  }
  if (diagnostics && static_cast<uint32_t>(now-lastDiagnosticMs) >= 200) {
    lastDiagnosticMs = now;
    imu.printDiagnostics();
>>>>>>> 83e0f508e420d5c74ee1934e438311970873de7f
  }
#endif
#ifdef ROBOT_ENABLE_MPU
  if (diagnostics && static_cast<uint32_t>(now-lastDiagnosticMs) >= 200) {
    lastDiagnosticMs = now;
    imu.printDiagnostics();
  }
#endif
  delay(1);
}
