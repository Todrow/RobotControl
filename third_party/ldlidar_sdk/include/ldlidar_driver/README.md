# Интерфейсы драйвера LDLiDAR

| Группа | Заголовки |
|---|---|
| Типы сканов и интерфейс устройства | `ldlidar_datatype.h`, `ldlidar_driver.h` |
| Подключение устройства на Linux и Windows | `ldlidar_driver_linux.h`, `ldlidar_driver_win.h` |
| Обработка пакетов и данных измерений | `ldlidar_protocol.h`, `ldlidar_dataprocess.h` |
| Последовательное соединение | `serial_interface_linux.h`, `serial_interface_win.h` |
| Сетевой транспорт Linux | `network_socket_interface_linux.h` |
| Преобразования, фильтры и журнал | `sl_transform.h`, `slbf.h`, `tofbf.h`, `log_module.h` |

Реализации находятся в [src](../../src/README.md). Для работы с устройством из RobotControl смотрите [адаптер лидара](../../../../robot/systems/rpi/lidar/README.md). Для отдельного подключения сенсора по SDK используйте [примеры](../../sample/README.md).
