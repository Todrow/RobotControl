/*
 * Проверка гироскопа/акселерометра на ESP32-C3 Super Mini: отдельный скетч,
 * отдельный от motor_driver.ino -- без ESC, без UART1 к расбе, только I2C и
 * вывод в Serial Monitor по USB. Безопасно заливать и гонять, даже если
 * моторы подключены: этот скетч их не трогает вообще.
 *
 * Подключение то же, что и в motor_driver.ino:
 *   SDA -> GPIO8, SCL -> GPIO9, VCC -> 3.3В (не 5В!), GND -> GND,
 *   AD0 -> GND (адрес 0x68).
 * Плата в Arduino IDE: ESP32-C3 Super Mini, USB CDC On Boot = Enabled
 * (без этого Serial Monitor будет пустым).
 * Никаких библиотек ставить не надо -- только Wire, он идёт с ядром ESP32.
 *
 * На стенде датчик оказался MPU6500 (WHO_AM_I=0x70), а не подлинным MPU6050
 * (0x68) -- обычная история для дешёвых плат "GY-521": маркировка платы не
 * гарантирует, какой чип реально распаян. Библиотека Adafruit_MPU6050 в
 * таком случае жёстко отбрасывает датчик как "не найден", хотя он совершенно
 * рабочий -- она сверяет WHO_AM_I и требует ровно 0x68. Поэтому здесь и в
 * motor_driver.ino свой минимальный драйвер поверх Wire: регистры
 * PWR_MGMT_1/CONFIG/GYRO_CONFIG/ACCEL_CONFIG/ACCEL_XOUT_H и далее у
 * MPU6050/6500/9250 совпадают по адресам (Invensense сохраняет карту
 * регистров между поколениями), поэтому один и тот же код работает со всем
 * семейством -- WHO_AM_I читается только для лога, а не как условие отказа.
 *
 * Как проверять, открыв Serial Monitor на 115200 бод:
 *
 * 1. "найден" -- I2C и регистровый обмен в порядке. "НЕ НАЙДЕН" -- смотри
 *    сканирование шины чуть выше в выводе (см. пункт про сканирование ниже)
 *    прежде чем смотреть дальше на числа.
 *
 * 2. Положи плату неподвижно на 2-3 секунды и смотри на строки:
 *      - gyro x/y/z должны стоять около нуля (шум ±0.5..1 °/с -- нормально,
 *        это не смещение, а джиттер датчика);
 *      - accel: одна ось (та, что смотрит вверх) должна показывать
 *        примерно ±9.8 м/с², две другие -- около нуля.
 *    Если числа скачут сильно сильнее этого или вообще не про то -- плохой
 *    контакт либо плата не закреплена (вибрирует сама по себе).
 *
 * 3. Медленно, от руки, поверни плату вокруг вертикальной оси -- как
 *    робот поворачивается на месте. Смотри на gyro z: должен явно
 *    отклониться от нуля на время поворота и вернуться к нулю, когда
 *    остановишь. Поверни в другую сторону -- знак должен смениться.
 *    Это именно то, что потом крутит YAW_SIGN в motor_driver.ino и
 *    kImuYawSign в drive_controller.cpp -- запомни, в какую сторону
 *    поворота (по часовой/против, если смотреть сверху) знак получается
 *    положительным, пригодится при калибровке на роботе.
 *
 * 4. Слегка стукни или встряхни плату -- gyro x/y должны кратковременно
 *    дёрнуться и вернуться к нулю. Если какая-то ось вообще не реагирует
 *    ни на повороты, ни на тряску -- вероятно, обрыв на этой линии I2C
 *    смысла не имеет (I2C либо работает целиком, либо нет), скорее это
 *    сигнал, что датчик отвечает поддельными/залипшими данными -- проверь
 *    пайку/крепление платы к корпусу.
 *
 * Если "НЕ НАЙДЕН": перед setup() выше скетч сам сканирует шину I2C
 * (0x03..0x77) и печатает всё, что ответило, плюс WHO_AM_I для адресов
 * 0x68/0x69 -- это проверка ДО попытки настроить датчик, чтобы отличить
 * "линия I2C молчит вообще" от "линия работает, просто не то устройство".
 * Если сканирование пустое:
 *   - на ESP32-C3 Super Mini GPIO8 у многих плат уже занят адресным
 *     RGB-светодиодом (WS2812) -- I2C по нему может не заработать вообще,
 *     даже при правильной пайке. Попробуй пересадить SDA/SCL на другую пару
 *     (например GPIO0/GPIO1), поменяв IMU_SDA_PIN/IMU_SCL_PIN ниже -- и,
 *     если это лечит, то же самое поменять в motor_driver.ino;
 *   - на голом модуле (не GY-521) может не быть подтяжек SDA/SCL к 3.3В --
 *     внутренние подтяжки ESP32 (~45 кОм) слабые, добавь внешние 4.7 кОм.
 * Если сканирование НЕ пустое, но нет 0x68/0x69 -- значит I2C работает, но
 * это не 6-осевой датчик этого семейства на обычном адресе.
 */
#include <Wire.h>

const int IMU_SDA_PIN = 8;
const int IMU_SCL_PIN = 9;
const uint32_t PRINT_PERIOD_MS = 200;

// Регистры общие для MPU6050/6500/9250 -- см. пояснение в шапке файла.
const uint8_t MPU_REG_SMPLRT_DIV = 0x19;
const uint8_t MPU_REG_CONFIG = 0x1A;         // DLPF
const uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
const uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
const uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;   // дальше подряд: accel, temp, gyro -- 14 байт
const uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
const uint8_t MPU_REG_WHO_AM_I = 0x75;

// ±500 °/с (65.5 LSB/(°/с)), ±4g (8192 LSB/g), DLPF ~20 Гц гиро/21 Гц
// акселерометр -- те же диапазоны, что и в motor_driver.ino, чтобы числа
// здесь напрямую сверялись с тем, что видит боевая прошивка.
const uint8_t MPU_GYRO_RANGE_500DPS = 0x08;
const uint8_t MPU_ACCEL_RANGE_4G = 0x08;
const uint8_t MPU_DLPF_21HZ = 0x04;
const float MPU_GYRO_LSB_PER_DEG_S = 65.5f;
const float MPU_ACCEL_LSB_PER_G = 8192.0f;
const float MPU_G_TO_MS2 = 9.80665f;

bool imuReady = false;
uint8_t imuAddress = 0;
uint32_t lastPrintMs = 0;

// Сырой опрос I2C: ACK на beginTransmission() значит "что-то на этом адресе
// есть и слушает", независимо от того, что это за устройство. Это самый
// первый вопрос при диагностике -- работает ли линия вообще.
void scanI2CBus() {
  Serial.println("Сканирую I2C (0x03..0x77)...");
  int found = 0;
  for (uint8_t address = 0x03; address <= 0x77; ++address) {
    Wire.beginTransmission(address);
    const uint8_t error = Wire.endTransmission();
    if (error != 0) continue;
    ++found;
    const bool looksLikeMpu = (address == 0x68 || address == 0x69);
    Serial.printf("  0x%02X отвечает%s\n", address,
                 looksLikeMpu ? "  <- похоже на MPU6050/6500/9250 (AD0 решает, какой из двух)" : "");
    if (looksLikeMpu) reportWhoAmI(address);
  }
  if (found == 0) {
    Serial.println("  тишина -- ни один адрес не ответил, линия I2C не работает вообще");
    Serial.println("  (дело не в адресе датчика, смотри шапку файла)");
  }
}

// Читает регистр WHO_AM_I (0x75) напрямую. false-подобный результат -- 0xFF:
// либо адрес не отвечает на регистровый обмен (в отличие от голого ACK в
// scanI2CBus), либо шина отвалилась между вызовами.
uint8_t readWhoAmI(uint8_t address) {
  Wire.beginTransmission(address);
  Wire.write(MPU_REG_WHO_AM_I);
  if (Wire.endTransmission(false) != 0) return 0xFF;  // repeated start, не отпускаем шину
  const uint8_t received = Wire.requestFrom(static_cast<int>(address), 1);
  if (received != 1 || !Wire.available()) return 0xFF;
  return Wire.read();
}

void reportWhoAmI(uint8_t address) {
  const uint8_t whoAmI = readWhoAmI(address);
  Serial.printf("  WHO_AM_I на 0x%02X = 0x%02X", address, whoAmI);
  switch (whoAmI) {
    case 0x68:
      Serial.println("  -- подлинный MPU6050/MPU6000");
      break;
    case 0x70:
      Serial.println("  -- это MPU6500 (наш случай на стенде)");
      break;
    case 0x71:
    case 0x73:
      Serial.println("  -- это MPU9250 (со встроенным магнитометром)");
      break;
    case 0x98:
      Serial.println("  -- это ICM-20689");
      break;
    case 0xFF:
      Serial.println("  -- сам регистровый обмен не прошёл (голый ACK по адресу ещё не значит,"
                     " что работает запись регистра + повторный старт + чтение байта)");
      break;
    default:
      Serial.println("  -- незнакомое значение, вероятно другой чип/клон под тем же адресом");
      break;
  }
}

// Пишет один регистр.
bool mpuWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Пакетное чтение len байт подряд начиная с reg.
bool mpuReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t len) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;  // repeated start, шину не отпускаем
  const uint8_t received = Wire.requestFrom(static_cast<int>(imuAddress), static_cast<int>(len));
  if (received != len) return false;
  for (uint8_t i = 0; i < len; ++i) buffer[i] = Wire.read();
  return true;
}

// Пробует адрес candidate: если WHO_AM_I читается, настраивает датчик
// (выход из sleep, диапазоны, DLPF) и возвращает true. WHO_AM_I -- только
// для лога, не условие отказа (см. шапку файла).
bool mpuInitAt(uint8_t candidate) {
  imuAddress = candidate;
  uint8_t whoAmI = 0;
  if (!mpuReadRegisters(MPU_REG_WHO_AM_I, &whoAmI, 1)) return false;
  if (!mpuWriteReg(MPU_REG_PWR_MGMT_1, 0x01)) return false;  // выйти из sleep, такт от гироскопа X
  delay(50);  // датчику нужно время устояться после смены источника такта
  mpuWriteReg(MPU_REG_SMPLRT_DIV, 0x00);
  mpuWriteReg(MPU_REG_CONFIG, MPU_DLPF_21HZ);
  mpuWriteReg(MPU_REG_GYRO_CONFIG, MPU_GYRO_RANGE_500DPS);
  mpuWriteReg(MPU_REG_ACCEL_CONFIG, MPU_ACCEL_RANGE_4G);
  return true;
}

bool mpuInit() { return mpuInitAt(0x68) || mpuInitAt(0x69); }

// Один пакет ACCEL_XOUT_H..GYRO_ZOUT_L (14 байт).
bool mpuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz, float &tempC) {
  uint8_t raw[14];
  if (!mpuReadRegisters(MPU_REG_ACCEL_XOUT_H, raw, sizeof(raw))) return false;
  const auto toInt16 = [](uint8_t hi, uint8_t lo) -> int16_t {
    return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
  };
  ax = toInt16(raw[0], raw[1]) / MPU_ACCEL_LSB_PER_G * MPU_G_TO_MS2;
  ay = toInt16(raw[2], raw[3]) / MPU_ACCEL_LSB_PER_G * MPU_G_TO_MS2;
  az = toInt16(raw[4], raw[5]) / MPU_ACCEL_LSB_PER_G * MPU_G_TO_MS2;
  tempC = toInt16(raw[6], raw[7]) / 340.0f + 36.53f;
  gx = toInt16(raw[8], raw[9]) / MPU_GYRO_LSB_PER_DEG_S;
  gy = toInt16(raw[10], raw[11]) / MPU_GYRO_LSB_PER_DEG_S;
  gz = toInt16(raw[12], raw[13]) / MPU_GYRO_LSB_PER_DEG_S;
  return true;
}

void setup() {
  delay(3000);
  Serial.begin(115200);
  const uint32_t waitStart = millis();
  // Ждём хоста недолго и не блокируемся навечно, если Serial Monitor ещё не
  // открыт -- вывод всё равно появится, как только его откроют.
  while (!Serial && millis() - waitStart < 3000) {
    delay(10);
  }

  Serial.println();
  Serial.println("=== Тест гироскопа/акселерометра ===");

  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  scanI2CBus();

  imuReady = mpuInit();
  if (!imuReady) {
    Serial.println("НЕ НАЙДЕН ни на 0x68, ни на 0x69.");
    Serial.println("Проверь: VCC на 3.3В (не 5В), общий GND, SDA/SCL не перепутаны с чем-то ещё.");
    Serial.println("Смотри также результат сканирования выше и комментарий в шапке файла.");
    return;
  }

  Serial.printf("Найден, адрес 0x%02X.\n", imuAddress);
  Serial.println("accel в м/с^2, gyro в град/с, temp в °C. Положи плату неподвижно и смотри ниже.");
}

void loop() {
  if (!imuReady) {
    delay(1000);
    Serial.println("...по-прежнему не найден");
    imuReady = mpuInit();  // вдруг просто раскачался разъём и уже отвечает
    return;
  }

  const uint32_t now = millis();
  if (now - lastPrintMs < PRINT_PERIOD_MS) return;
  lastPrintMs = now;

  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, tempC = 0;
  if (!mpuRead(ax, ay, az, gx, gy, gz, tempC)) {
    Serial.println("чтение не удалось -- разъём/пайка? (см. п.4 в шапке файла)");
    return;
  }

  Serial.printf(
      "accel x=%+6.2f y=%+6.2f z=%+6.2f | gyro x=%+7.2f y=%+7.2f z=%+7.2f | temp=%.1f\n", ax, ay,
      az, gx, gy, gz, tempC);
}
