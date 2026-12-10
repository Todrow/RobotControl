# Внешние зависимости

[ldlidar_sdk](ldlidar_sdk/README.md) содержит поставляемую вместе с проектом копию LDLiDAR SDK для работы со сканером. Лицензия находится в [ldlidar_sdk/LICENSE](ldlidar_sdk/LICENSE).

[robot/CMakeLists.txt](../robot/CMakeLists.txt) собирает нужные исходники SDK в статическую библиотеку `ldlidar_sdk`. Платформенные файлы выбираются для Windows или Linux. Модуль [robot/systems/rpi/lidar](../robot/systems/rpi/lidar/README.md) адаптирует сканы SDK к собственным типам сервера.

В SDK есть отдельные [демонстрационные примеры](ldlidar_sdk/sample/README.md), [заголовки](ldlidar_sdk/include/README.md), [исходники](ldlidar_sdk/src/README.md) и [аппаратная программа проверки](ldlidar_sdk/test/README.md). При обновлении копии сверяйте выбранные исходники, интерфейс драйвера, платформенный транспорт и лицензию.
