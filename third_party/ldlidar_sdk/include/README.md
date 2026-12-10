# Заголовки LDLiDAR SDK

В [ldlidar_driver](ldlidar_driver/README.md) находятся публичные типы, классы линейных и платформенных интерфейсов, объявления фильтров и протокола устройства. Каталог `include` — корень путей подключения заголовков SDK.

[Реализация](../src/README.md) работает с аппаратными интерфейсами. Код RobotControl использует API SDK через [lidar_reader.cpp](../../../robot/systems/rpi/lidar/lidar_reader.cpp), а дальше передаёт сканы в типах проекта. Для примеров использования на отдельных платформах см. [sample](../sample/README.md).
