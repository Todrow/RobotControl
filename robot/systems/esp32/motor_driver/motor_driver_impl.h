#pragma once

/* ESP32-C3: two bidirectional ESCs and Amperka Troyka light sensor on GPIO0.
 * UART1 RX20/TX21, 115200 8N1; commands R:<-100..100>%|L:<-100..100>% + LF.
 * LIGHT:<raw 0..4095>|MV:<millivolts> is sent every 100 ms.
 * No IMU or wheel encoders are fitted. No fabricated heading is transmitted.
 * Light sensor documentation: https://wiki.amperka.ru/продукты:troyka-light-sensor
 * ADC API: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html
 */
#include <Arduino.h>
#include <esp_arduino_version.h>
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


const int LIGHT_PIN = 0;
const uint32_t COMMAND_TIMEOUT_MS = 500;
uint32_t lastCommandMs = 0, lastByteMs = 0, lastReportMs = 0;
int lastRightPercent = 0, lastLeftPercent = 0;
char rxLine[32];
size_t rxLength = 0;
bool commandActive = false, discardLine = false;
constexpr int PWM_BITS = 14;
constexpr int RIGHT_CHANNEL = 0, LEFT_CHANNEL = 1;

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
  writePulse(RIGHT_CHANNEL, pulseFor(lastRightPercent, RIGHT_DIRECTION, RIGHT_TRIM_US, RIGHT_GAIN_PERMILLE, 0));
  writePulse(LEFT_CHANNEL, pulseFor(lastLeftPercent, LEFT_DIRECTION, LEFT_TRIM_US, LEFT_GAIN_PERMILLE, 0));
}
void stopMotors() { lastRightPercent = lastLeftPercent = 0; applyPulses(); }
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
      if (parseCommand(rxLine, right, left)) {
        lastRightPercent = SWAP_RIGHT_LEFT ? left : right;
        lastLeftPercent = SWAP_RIGHT_LEFT ? right : left;
        lastCommandMs = millis();
        commandActive = true;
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
  pinMode(LIGHT_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(LIGHT_PIN, ADC_11db);
  delay(3000); // ESC arming in neutral; commands are not buffered during arming.
  Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
}
void loop() {
  const uint32_t now = millis();
  if (commandActive && static_cast<uint32_t>(now-lastCommandMs) >= COMMAND_TIMEOUT_MS) {
    stopMotors(); commandActive = false;
  }
  if (rxLength && static_cast<uint32_t>(now-lastByteMs) >= COMMAND_TIMEOUT_MS) {
    rxLength = 0; discardLine = true;
  }
  for (size_t i = 0; i < 64 && Serial1.available() > 0; ++i) {
    const int ch = Serial1.read();
    if (ch >= 0) receiveByte(static_cast<char>(ch));
  }
  if (static_cast<uint32_t>(now-lastReportMs) >= 100) {
    lastReportMs = now;
    uint32_t raw = 0, mv = 0;
    for (int i = 0; i < 8; ++i) { raw += analogRead(LIGHT_PIN); mv += analogReadMilliVolts(LIGHT_PIN); }
    char line[40];
    const int n = snprintf(line, sizeof line, "LIGHT:%lu|MV:%lu\n",
        static_cast<unsigned long>(raw/8), static_cast<unsigned long>(mv/8));
    if (n > 0 && n < static_cast<int>(sizeof line) && Serial1.availableForWrite() >= n)
      Serial1.write(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
  }
  delay(1);
}
