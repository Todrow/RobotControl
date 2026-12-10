# Подсистемы Raspberry Pi

| Модуль | Платформенный интерфейс |
|---|---|
| [camera](camera/README.md) | Захват камеры и H.264 через GStreamer |
| [drive](drive/README.md) | GPIO UART и команды приводов ESP32 |
| [health](health/README.md) | Температура CPU и доступные показатели питания |
| [imu](imu/README.md) | Преобразование телеметрии IMU в историю ориентации |
| [lidar](lidar/README.md) | Подключение STL-19P, обработка полного скана и секторов |
| [link](link/README.md) | TCP-сервисы обмена с пультом |
| [logging](logging/README.md) | Логи сеанса и настройка флешки |
| [servos](servos/README.md) | Аппаратный PWM наклона и поворота камеры |

Входные устройства открываются согласно [параметрам сервера](../../options.h). Результаты поступают в [RobotState](../../state.h). Сервер использует часть подсистем и на Windows для имитации. На реальном Raspberry Pi пути к устройствам и параметры сервера передаются через [конфигурацию systemd](../../../deploy/pi/README.md).
