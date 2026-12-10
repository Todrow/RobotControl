# Журнал робота

[logger.h](logger.h) и [logger.cpp](logger.cpp) записывают сегменты журнала, добавляют контрольную сумму к записям, выполняют сброс на диск и удаляют старые сегменты в пределах заданного лимита. Сервер записывает режим, разрешённое движение, препятствия, качество карты, свет, видеорежим и системную телеметрию.

Путь выбирается по `--log-dir`. При наличии смонтированной флешки используется `/mnt/blackbox/RobotControl`. Резервный выбор находится в [main.cpp](../../../main.cpp). `--log-max-mb` задаёт ограничение общего объёма. Хвост журнала передаёт [log_link.cpp](../link/log_link.cpp). [LoggingFileDownloader](logging_file_downloader.h) содержит отдельный код загрузки файлов. Пульт с кнопкой «Журналы» использует [LogDialog](../../../../control/ui/log_dialog.cpp).

[setup_blackbox.sh](setup_blackbox.sh) настраивает монтирование существующей файловой системы по UUID. Запускайте его на Pi с подтверждённым UUID нужного накопителя и именем пользователя службы:

```bash
lsblk -o NAME,SIZE,FSTYPE,LABEL,UUID,MOUNTPOINT
sudo bash robot/systems/rpi/logging/setup_blackbox.sh ACTUAL_USB_UUID ROBOT_USER
```

Проверьте фактическое монтирование и путь, который основной сервер напечатал в строке `Log:`. Запись, ротацию и проверку CRC покрывает [test_logger.cpp](../../../../tests/test_logger.cpp).
