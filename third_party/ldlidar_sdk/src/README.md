# Реализация LDLiDAR SDK

Файлы `ldlidar_driver*.cpp` реализуют драйвер и платформенное подключение. `ldlidar_protocol.cpp` разбирает протокол устройства, `ldlidar_dataprocess.cpp` подготавливает данные скана. Файлы `serial_interface_*.cpp` и `network_socket_interface_linux.cpp` обслуживают транспорт. `sl_transform.cpp`, `slbf.cpp` и `tofbf.cpp` реализуют преобразование и фильтрацию, `log_module.cpp` — журнал SDK.

Объявления лежат в [include/ldlidar_driver](../include/ldlidar_driver/README.md). [CMake сервера RobotControl](../../../robot/CMakeLists.txt) подбирает файлы по платформе. [CMake SDK](../CMakeLists.txt) используется отдельно. Для изолированной проверки устройства см. [примеры](../sample/README.md) и [test](../test/README.md).
