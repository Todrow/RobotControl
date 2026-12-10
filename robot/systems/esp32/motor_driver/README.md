# Реализация привода ESP32-C3

| Файл | Назначение |
|---|---|
| [motor_driver.ino](motor_driver.ino) | Входной скетч проекта PlatformIO для моторной платы |
| [motor_driver_impl.h](motor_driver_impl.h) | Приём UART-команд, ESC, нейтраль при тайм-ауте, диагностический USB и опциональные датчики |
| [mpu_imu.h](mpu_imu.h) | Опрос MPU6500, калибровка и преобразование осей |
| [heading_filter.h](heading_filter.h) | Оценка курса и опциональная коррекция прямого хода |
| [imu_compass.h](imu_compass.h) | Реализация варианта с MPU и QMC5883P |

Общий код подключает также [корневой скетч](../../../../transmitter.ino). Чтобы проверить UART и настройки платы, начните с [README родительской папки](../README.md). Параметры сборки определяет [platformio.ini](../platformio.ini).

В текущих исходниках `motor_driver_impl.h` и `heading_filter.h` есть маркеры конфликта слияния. Перед сборкой выберите и сведите соответствующий вариант IMU. Проверки на ПК используют [заглушки Arduino](../../../../tests/esp32_fakes/README.md).
