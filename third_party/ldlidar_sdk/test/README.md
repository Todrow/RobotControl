# Аппаратная проверка LDLiDAR SDK

[test.cpp](test.cpp) подключается к указанной модели лидара и последовательному порту. [CMakeLists.txt](CMakeLists.txt) собирает `test_node` и варианты библиотеки SDK. [auto_build_test.sh](auto_build_test.sh) настраивает Debug-сборку в локальной папке `build`.

Запуск из этой папки в Linux с уже подключённым лидаром:

```bash
bash auto_build_test.sh
./build/test_node LD19 /dev/ttyUSB0
```

Замените путь к порту на устройство лидара. Выберите модель, которую принимает программа. Для использования оборудования в составе RobotControl см. [модуль лидара](../../../robot/systems/rpi/lidar/README.md).
