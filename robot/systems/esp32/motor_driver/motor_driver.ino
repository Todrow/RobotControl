/*
 * ESP32-C3 Super Mini, Arduino IDE, библиотека ESP32Servo.
 * UART1: RX = GPIO20, TX = GPIO21, 115200 бод, 8N1.
 * Подключение: TX отправителя -> GPIO20, общая GND, уровни 3.3 В.
 * Отладочные сообщения через USB при USB CDC On Boot = Enabled.
 *
 * Команда: R:100%|L:50%\n (LF обязателен; CRLF тоже допустим).
 * Целые проценты: -100..100; плюс = вперёд, минус = назад, 0 = стоп.
 * Повторяйте команду, например, каждые 50 мс: через 500 мс без
 * корректной полной команды оба двигателя останавливаются.
 *
 * Телеметрия: раз в 100 мс в ту же линию UART уходит строка
 *   S:<0|1>|N:<счётчик>|G:<centidegrees>\n
 * S — текущее состояние компаратора датчика звука (1 = звук выше порога),
 * N — число его срабатываний с момента включения, 0..65535 с переполнением.
 * G — курс (yaw) с момента включения ESP32, в сотых долях градуса, не
 * ограниченный и не обнулённый на 360°; знак — против часовой стрелки
 * положительный, если смотреть на робота сверху (см. YAW_SIGN ниже). Это
 * курс платы, а не абсолютный угол в системе координат SLAM — расба сама
 * берёт разницу между двумя показаниями. При отсутствии гироскопа G всегда 0.
 * Линия полнодуплексная: приём команд это не задерживает.
 *
 * Гироскоп (I2C, GPIO8=SDA, GPIO9=SCL) используется дважды:
 * 1) коррекция руления — пока команда едет строго прямо (проценты на оба
 *    колеса равны и не нулевые, вперёд или назад), прошивка держит угловую
 *    скорость рыскания около нуля, подмешивая небольшую разницу в импульсы
 *    ESC; на поворотах коррекция выключена, команда идёт как есть;
 * 2) курс в телеметрии (G, выше) — копится всегда, вне зависимости от того,
 *    едет робот прямо или крутится, потому что на поворотах курс нужнее
 *    всего SLAM.
 *
 * На стенде датчик оказался не подлинным MPU6050 (WHO_AM_I=0x68), а
 * MPU6500 (WHO_AM_I=0x70, см. systems/esp32/test/test.ino) — обычная история
 * для дешёвых плат "GY-521": маркировка на плате не гарантирует, какой чип
 * реально распаян. Библиотека Adafruit_MPU6050 в таком случае жёстко
 * отбрасывает datchik как "не найден", хотя он совершенно рабочий — она
 * сверяет WHO_AM_I и требует ровно 0x68. Поэтому здесь свой минимальный
 * драйвер поверх Wire (mpuInit/mpuReadRegisters/mpuRead ниже): регистры
 * PWR_MGMT_1/CONFIG/GYRO_CONFIG/ACCEL_CONFIG/ACCEL_XOUT_H и далее у
 * MPU6050/6500/9250 совпадают по адресам (Invensense сохраняет карту
 * регистров между поколениями), поэтому один и тот же код работает со всем
 * семейством — WHO_AM_I читается только для лога, а не как условие отказа.
 */
#include <Arduino.h>
#include <ESP32Servo.h>
#include <Wire.h>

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

// --- Датчик звука ---------------------------------------------------------
// Цифровой выход DO модуля (компаратор LM393). GPIO10 не имеет АЦП, поэтому
// уровень громкости отсюда не читается — только "громче/тише порога",
// который задаётся подстроечным резистором на плате датчика.
const int SOUND_PIN = 10;
// Большинство модулей тянут DO в LOW при звуке. Если у твоего наоборот —
// поставь false.
const bool SOUND_ACTIVE_LOW = true;
// Подавление дребезга и многократных срабатываний на одном хлопке.
const uint32_t SOUND_DEBOUNCE_MS = 30;
// Период отправки строки телеметрии.
const uint32_t SOUND_REPORT_PERIOD_MS = 100;

// --- Гироскоп / коррекция курса -------------------------------------------
const int IMU_SDA_PIN = 8;
const int IMU_SCL_PIN = 9;

// Регистры общие для MPU6050/6500/9250 -- см. пояснение в шапке файла.
const uint8_t MPU_REG_SMPLRT_DIV = 0x19;
const uint8_t MPU_REG_CONFIG = 0x1A;         // DLPF
const uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
const uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
const uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;   // дальше подряд: accel, temp, gyro -- 14 байт
const uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
const uint8_t MPU_REG_WHO_AM_I = 0x75;

// GYRO_CONFIG=0x08 -> ±500 °/с (65.5 LSB/(°/с)); ACCEL_CONFIG=0x08 -> ±4g;
// CONFIG=0x04 -> DLPF ~20 Гц гиро/21 Гц акселерометр -- те же диапазоны и
// полоса, что раньше задавались через Adafruit_MPU6050. Акселерометр эта
// прошивка не читает (нужен только Z гироскопа), но диапазон всё равно
// задаём -- иначе он остаётся на заводских ±2g, что не документировано нигде.
const uint8_t MPU_GYRO_RANGE_500DPS = 0x08;
const uint8_t MPU_ACCEL_RANGE_4G = 0x08;
const uint8_t MPU_DLPF_21HZ = 0x04;
const float MPU_GYRO_LSB_PER_DEG_S = 65.5f;

// AD0 на плате притянут к GND (см. README) -- основной адрес 0x68; 0x69
// пробуем на случай, если AD0 когда-нибудь перепаяют на VCC.
uint8_t mpuAddress = 0x68;

// Как часто пересчитывать коррекцию и переписывать импульсы ESC.
const uint32_t YAW_CONTROL_PERIOD_MS = 20;
// Пропорциональная и интегральная составляющие: мкс коррекции на 1°/с
// угловой скорости и на 1° накопленного отклонения курса.
const float YAW_KP_US_PER_DEG_S = 6.0f;
const float YAW_KI_US_PER_DEG = 0.15f;
// Потолок суммарной коррекции — не даём гироскопу увести импульс дальше,
// чем на эту величину от штатного значения.
const int YAW_CORRECTION_MAX_US = 40;
// Если после сборки коррекция усиливает снос вместо того, чтобы его
// гасить — поменяй на -1. Проверяется на стенде так же, как
// RIGHT_DIRECTION/LEFT_DIRECTION выше.
const int YAW_SIGN = 1;

const uint32_t COMMAND_TIMEOUT_MS = 500;

Servo escRight, escLeft;
char rxLine[32];
size_t rxLength = 0;
bool discardLine = false;
bool commandActive = false;
uint32_t lastCommandMs = 0;
uint32_t lastByteMs = 0;

int soundState = 0;
uint16_t soundEvents = 0;
uint32_t lastSoundEdgeMs = 0;
uint32_t lastSoundReportMs = 0;

bool imuReady = false;
float yawRateBiasDegS = 0.0f;

uint32_t lastImuSampleMs = 0;
float yawHeadingDeg = 0.0f;

float yawErrorIntegralDeg = 0.0f;
int yawCorrectionUs = 0;

struct ImuSample {
  float yawRateDegS = 0.0f;
  float dt = 0.0f;
};

int lastRightPercent = 0;
int lastLeftPercent = 0;

// Процент -> длительность импульса с учётом мёртвой зоны, поканальной
// добавки, масштаба, направления и коррекции курса. Ноль всегда даёт
// ровную нейтраль. correctionUs — положительная добавка ускоряет это
// колесо в ту сторону, куда оно и так едет (вперёд быстрее вперёд,
// назад быстрее назад); знак под конкретное колесо выбирает вызывающий
// код в applyPulses().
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

void stopMotors() {
  escRight.writeMicroseconds(PWM_NEUTRAL);
  escLeft.writeMicroseconds(PWM_NEUTRAL);
}

// Прямая линия — это когда обе команды равны и не нулевые (вперёд или
// назад одинаковым процентом). На поворотах разница желаема, коррекцию
// там не трогаем.
bool isStraightDriving(int right, int left) {
  return right == left && right != 0;
}

void resetYawControl() {
  yawErrorIntegralDeg = 0.0f;
  yawCorrectionUs = 0;
}

// Пишет в ESC текущие lastRightPercent/lastLeftPercent с поправкой
// yawCorrectionUs. Вызывается и сразу при приёме команды, и из цикла
// коррекции, когда меняется только сама поправка.
void applyPulses() {
  int rightCorrectionUs = 0;
  int leftCorrectionUs = 0;
  if (yawCorrectionUs != 0) {
    // s учитывает, что при движении назад прибавка к "магнитуде"
    // тормозит колесо, а не ускоряет (offset в pulseFor меняет знак).
    const int s = (lastRightPercent >= 0) ? 1 : -1;
    const int half = yawCorrectionUs / 2;
    rightCorrectionUs = -half * s * YAW_SIGN;
    leftCorrectionUs = half * s * YAW_SIGN;
  }
  escRight.writeMicroseconds(pulseFor(lastRightPercent, RIGHT_DIRECTION, RIGHT_TRIM_US,
                                       RIGHT_GAIN_PERMILLE, rightCorrectionUs));
  escLeft.writeMicroseconds(pulseFor(lastLeftPercent, LEFT_DIRECTION, LEFT_TRIM_US,
                                      LEFT_GAIN_PERMILLE, leftCorrectionUs));
}

// Пишет один регистр (например, включить датчик или задать диапазон).
bool mpuWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Пакетное чтение len байт подряд начиная с reg -- false и endTransmission(),
// и итоговое количество байт держим на строгом контроле, потому что при сбое
// на линии (наводка, дребезг контакта) I2C-библиотека иногда отдаёт меньше
// байт, чем попросили, без явной ошибки в endTransmission().
bool mpuReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t len) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;  // repeated start, шину не отпускаем
  const uint8_t received = Wire.requestFrom(static_cast<int>(mpuAddress), static_cast<int>(len));
  if (received != len) return false;
  for (uint8_t i = 0; i < len; ++i) buffer[i] = Wire.read();
  return true;
}

// Пробует адрес 0x68, затем 0x69 (см. mpuAddress выше). WHO_AM_I читается
// только для отладочного лога -- см. шапку файла про то, почему его значение
// не решает, работать с датчиком или нет.
bool mpuInit() {
  for (const uint8_t candidate : {static_cast<uint8_t>(0x68), static_cast<uint8_t>(0x69)}) {
    mpuAddress = candidate;
    uint8_t whoAmI = 0;
    if (!mpuReadRegisters(MPU_REG_WHO_AM_I, &whoAmI, 1)) continue;
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("IMU на 0x%02X, WHO_AM_I=0x%02X\n", mpuAddress, whoAmI);
#endif
    // Выйти из sleep (сброс по умолчанию его включает), тактирование от
    // гироскопа X -- рекомендация Invensense вместо внутреннего RC.
    if (!mpuWriteReg(MPU_REG_PWR_MGMT_1, 0x01)) continue;
    delay(50);  // датчику нужно время устояться после смены источника такта
    mpuWriteReg(MPU_REG_SMPLRT_DIV, 0x00);
    mpuWriteReg(MPU_REG_CONFIG, MPU_DLPF_21HZ);
    mpuWriteReg(MPU_REG_GYRO_CONFIG, MPU_GYRO_RANGE_500DPS);
    mpuWriteReg(MPU_REG_ACCEL_CONFIG, MPU_ACCEL_RANGE_4G);
    return true;
  }
  return false;
}

// Один пакет ACCEL_XOUT_H..GYRO_ZOUT_L (14 байт) -- у MPU6050/6500/9250 эти
// регистры идут подряд в одном и том же порядке. false оставляет все выходы
// нулями, чтобы вызывающий код (sampleImu) не подмешал мусор в интеграл.
bool mpuRead(float &gyroZDegS) {
  uint8_t raw[14];
  if (!mpuReadRegisters(MPU_REG_ACCEL_XOUT_H, raw, sizeof(raw))) {
    gyroZDegS = 0.0f;
    return false;
  }
  const int16_t rawGyroZ = static_cast<int16_t>((static_cast<uint16_t>(raw[12]) << 8) | raw[13]);
  gyroZDegS = rawGyroZ / MPU_GYRO_LSB_PER_DEG_S;
  return true;
}

// Читает гироскоп не чаще, чем раз в YAW_CONTROL_PERIOD_MS, и копит курс
// (yawHeadingDeg) вне зависимости от того, что сейчас делают колёса — курс
// на поворотах нужен телеметрии SLAM даже больше, чем на прямой. Возвращает
// false, если рейт-лимит ещё не истёк, датчика нет или чтение не удалось;
// тогда sample не трогается.
bool sampleImu(ImuSample &sample) {
  if (!imuReady) return false;
  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - lastImuSampleMs) < YAW_CONTROL_PERIOD_MS) return false;

  float rawGyroZDegS = 0.0f;
  if (!mpuRead(rawGyroZDegS)) return false;

  sample.dt = (lastImuSampleMs == 0) ? (YAW_CONTROL_PERIOD_MS / 1000.0f)
                                     : (now - lastImuSampleMs) / 1000.0f;
  lastImuSampleMs = now;
  sample.yawRateDegS = rawGyroZDegS - yawRateBiasDegS;
  yawHeadingDeg += sample.yawRateDegS * sample.dt;
  return true;
}

// ПИ-регулятор по угловой скорости рыскания, на входе — уже снятый sampleImu()
// образец. Вызывается только пока едем строго прямо и команда живая; на
// поворотах и на стоянке коррекция и интеграл обнуляются через
// resetYawControl(), чтобы не копить ошибку впрок.
void updateYawCorrection(const ImuSample &sample) {
  yawErrorIntegralDeg += sample.yawRateDegS * sample.dt;
  const float maxIntegralDeg = YAW_CORRECTION_MAX_US / YAW_KI_US_PER_DEG;
  if (yawErrorIntegralDeg > maxIntegralDeg) yawErrorIntegralDeg = maxIntegralDeg;
  if (yawErrorIntegralDeg < -maxIntegralDeg) yawErrorIntegralDeg = -maxIntegralDeg;

  float correction =
      YAW_KP_US_PER_DEG_S * sample.yawRateDegS + YAW_KI_US_PER_DEG * yawErrorIntegralDeg;
  if (correction > YAW_CORRECTION_MAX_US) correction = YAW_CORRECTION_MAX_US;
  if (correction < -YAW_CORRECTION_MAX_US) correction = -YAW_CORRECTION_MAX_US;
  yawCorrectionUs = static_cast<int>(correction);
}

// Усредняем нулевое смещение гироскопа, пока робот стоит неподвижно
// (в первые секунды после подачи питания, пока ESC ещё в нейтрали).
void calibrateGyroBias() {
  const int samples = 200;
  double sum = 0;
  int ok = 0;
  for (int i = 0; i < samples; ++i) {
    float gyroZDegS = 0.0f;
    if (mpuRead(gyroZDegS)) {
      sum += gyroZDegS;
      ++ok;
    }
    delay(5);
  }
  // Редкий сбой чтения посреди калибровки не должен смещать среднее -- делим
  // на число реально удавшихся выборок, а не на весь план.
  yawRateBiasDegS = (ok > 0) ? static_cast<float>(sum / ok) : 0.0f;
}

// Опрос датчика без блокировки. Смена состояния принимается не чаще
// SOUND_DEBOUNCE_MS, счётчик растёт только по фронту "тишина -> звук".
void pollSound() {
  const uint32_t now = millis();
  const int raw = digitalRead(SOUND_PIN);
  const int active = SOUND_ACTIVE_LOW ? (raw == LOW ? 1 : 0) : (raw == HIGH ? 1 : 0);
  if (active == soundState) return;
  if (static_cast<uint32_t>(now - lastSoundEdgeMs) < SOUND_DEBOUNCE_MS) return;
  lastSoundEdgeMs = now;
  soundState = active;
  if (active) ++soundEvents;
}

// Отправка телеметрии в ту же линию UART. Строка короткая, буфер TX при
// 115200 бод не переполняется, приём команд не задерживается.
void reportTelemetry() {
  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - lastSoundReportMs) < SOUND_REPORT_PERIOD_MS) return;
  lastSoundReportMs = now;
  // Округление до сотых градуса вручную, чтобы не тащить lround()/<cmath>
  // ради одной строки.
  const long headingCentideg = static_cast<long>(
      yawHeadingDeg * 100.0f + (yawHeadingDeg >= 0.0f ? 0.5f : -0.5f));
  char line[40];
  const int written = snprintf(line, sizeof(line), "S:%d|N:%u|G:%ld\n", soundState,
                               static_cast<unsigned>(soundEvents), headingCentideg);
  if (written > 0) {
    Serial1.write(reinterpret_cast<const uint8_t *>(line),
                  static_cast<size_t>(written));
  }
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
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  escRight.setPeriodHertz(50);
  escLeft.setPeriodHertz(50);
  escRight.attach(ESC_RIGHT_PIN, PWM_MIN, PWM_MAX);
  escLeft.attach(ESC_LEFT_PIN, PWM_MIN, PWM_MAX);
  stopMotors();
  // Подтяжка нужна модулям с выходом "открытый коллектор"; на push-pull
  // выходе она безвредна.
  pinMode(SOUND_PIN, SOUND_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
  // Без USB CDC объект Serial использует UART0 на тех же GPIO20/21.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.begin(115200);
  Serial.println("Инициализация ESC в нейтрали, жду 3 секунды...");
#endif
  delay(3000);

  // Гироскоп калибруется здесь же: робот в эти секунды и так должен
  // стоять неподвижно из-за паузы на арминг ESC выше.
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  imuReady = mpuInit();
  if (imuReady) calibrateGyroBias();
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  if (imuReady) {
    Serial.print("Гироскоп найден, смещение рысканья °/с: ");
    Serial.println(yawRateBiasDegS);
  } else {
    Serial.println("Гироскоп не найден на I2C (SDA=8, SCL=9) - коррекция курса выключена");
  }
#endif

  // Начинаем приём после инициализации ESC, без накопления старых команд.
  Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  lastSoundReportMs = millis();
  lastSoundEdgeMs = millis();
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.println("Готов: UART RX=20, TX=21. Формат: R:90%|L:90% + LF");
  Serial.println("Телеметрия: S:<0|1>|N:<счётчик>|G:<centidegrees> раз в 100 мс");
#endif
}

void loop() {
  const uint32_t now = millis();
  if (commandActive && static_cast<uint32_t>(now - lastCommandMs) >= COMMAND_TIMEOUT_MS) {
    stopMotors();
    commandActive = false;
    resetYawControl();
  }
  // Не соединяем старую незавершённую команду с байтами после паузы.
  if (rxLength > 0 && static_cast<uint32_t>(now - lastByteMs) >= COMMAND_TIMEOUT_MS) {
    rxLength = 0;
    discardLine = true;
  }
  // Ограничиваем работу за проход, чтобы поток мусора не задерживал таймаут.
  for (size_t count = 0; count < 64 && Serial1.available() > 0; ++count) {
    const int value = Serial1.read();
    if (value < 0) break;
    receiveByte(static_cast<char>(value));
  }
  pollSound();
  reportTelemetry();

  ImuSample sample;
  if (sampleImu(sample) && commandActive) {
    if (isStraightDriving(lastRightPercent, lastLeftPercent)) {
      updateYawCorrection(sample);
    } else {
      resetYawControl();
    }
    // Перезаписываем ESC только пока команда живая: иначе на её последних
    // lastRightPercent/lastLeftPercent можно снова тронуть моторы уже после
    // того, как таймаут выше поставил их в нейтраль.
    applyPulses();
  }
  delay(1);
}
