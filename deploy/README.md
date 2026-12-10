# Развёртывание

В [deploy/pi](pi/README.md) находятся установщик Raspberry Pi, конфигурация systemd, обновление из Git и служба выдачи статуса. Сборка происходит на Raspberry Pi. Рабочие версии хранятся в `/var/lib/robotcontrol`.

Пульт распространяется отдельно. Скрипты [build_windows.ps1](../build_windows.ps1) и [run_control.bat](../run_control.bat) находятся в корне. Для ESP32 предусмотрен отдельный [порядок сборки прошивки](../robot/systems/esp32/README.md).
