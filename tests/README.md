# Тесты RobotControl

[CMakeLists.txt](CMakeLists.txt) регистрирует C++-тесты в CTest. В большинстве тестов используются текущие заголовки и исходники из [robot](../robot/README.md).

| Область | Тесты |
|---|---|
| Проверка движения и данные лидара | `test_drive_gate`, `test_obstacle_check`, `test_safety_state`, `test_lidar_processing` |
| Картография и навигация | `test_slam`, `test_imu`, `test_planner`, `test_explore`, `test_missions`, `test_stop_and_scan` |
| Прошивка и обработка курса | `test_heading_filter` и `test_esp32_imu` с [эмуляцией Arduino](esp32_fakes/README.md) |
| Парсер, журнал и метрики | `test_options`, `test_logger`, `test_system_telemetry` на Linux |
| Интеграция | `test_server.py` с локальным сервером и виртуальным лидаром. `test_drive_uart.py` и [drive_uart_harness.cpp](drive_uart_harness.cpp) используют PTY на Linux |

## Запуск

Из корня репозитория после подготовки зависимостей:

```bash
cmake -S . -B build-tests -DBUILD_CONTROL=OFF -DBUILD_TESTING=ON
cmake --build build-tests --parallel 2
ctest --test-dir build-tests --output-on-failure
```

Для отдельного теста используйте `ctest --test-dir build-tests -R '^test_planner$' --output-on-failure`. Сетевой сценарий можно вызвать напрямую командой `python3 tests/test_server.py ./build-tests/robot`. CTest регистрирует интеграционные сценарии при наличии Python и нужной платформы или цели.

Сейчас в `tests/CMakeLists.txt`, части тестов ESP32 и заглушек есть маркеры конфликта слияния. Перед запуском полного набора их требуется разрешить. Сборку сервера без набора тестов описывает [robot](../robot/README.md).
