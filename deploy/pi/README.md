# Raspberry Pi и systemd

| Файл | Назначение |
|---|---|
| [install.sh](install.sh) | Установка проверенного бинарника для первого запуска, копирование скрипта и unit-файлов, включение автозагрузки |
| [robotcontrol.conf](robotcontrol.conf) | Шаблон `/etc/robotcontrol/robotcontrol.conf` с веткой, Git-адресом, флагом обновления, числом задач сборки и аргументами сервера |
| [update.sh](update.sh) | Получение коммита, сборка в отдельном каталоге, переключение активного бинарника |
| [robotcontrol-update.service](robotcontrol-update.service) | Одноразовый запуск обновления перед сервером |
| [robotcontrol.service](robotcontrol.service) | Запуск `current/robot`, перезапуск после ошибки |
| [robotcontrol-status.socket](robotcontrol-status.socket) и [robotcontrol-status@.service](robotcontrol-status@.service) | Ответ со статусом обновления на TCP 5006 |

## Установка и конфигурация

Сначала соберите рабочий бинарник для Raspberry Pi по инструкции в [robot](../../robot/README.md). Затем из корня репозитория на Pi:

```bash
sudo bash deploy/pi/install.sh pipipi ./build-pi/robot
sudoedit /etc/robotcontrol/robotcontrol.conf
sudo systemctl start robotcontrol-status.socket
sudo systemctl restart robotcontrol.service
```

Укажите существующего непривилегированного пользователя вместо `pipipi`, если используется другое имя. В конфиге задаются `ROBOT_BRANCH=lastest`, `ROBOT_UPDATE=1` и параметры оборудования в `ROBOT_ARGS`. Проверьте путь к USB-лидару и UART привода. Установщик сохраняет ранее установленный конфиг, поэтому существующие параметры редактируются в `/etc/robotcontrol`.

## Как обновляется версия

При запуске обновление под блокировкой забирает указанный Git-реф, распаковывает снимок и собирает цель `robot`. Если коммит уже установлен, этот запуск использует готовый бинарник. После успешной сборки и проверки `robot --help` новый бинарник записывается в свободный слот `release-a` или `release-b`. Ссылка `current` переключается одной операцией. Ошибка получения кода или сборки сохраняет ссылку на прежний слот.

Проверка `--help` подтверждает запуск исполняемого файла. Аргументы `ROBOT_ARGS` проверяются уже при старте основной службы. Неверные аргументы могут привести к перезапускам уже собранного сервера, даже если статус обновления содержит `current`.

## Проверка на Raspberry Pi

```bash
systemctl is-enabled robotcontrol.service
systemctl is-active robotcontrol.service
sudo cat /var/lib/robotcontrol/update-status
sudo cat /var/lib/robotcontrol/current/commit
sudo journalctl -b -u robotcontrol-update.service -u robotcontrol.service -n 80 --no-pager
```

В журнале обновления ищите выбранную ветку и хеш. `current` означает успешную последнюю проверку, `fetch-failed` — ошибку получения кода, `build-failed` — ошибку сборки или установки. `disabled` соответствует `ROBOT_UPDATE=0`. Для первой локальной версии из установщика рядом с бинарником может ещё отсутствовать файл `commit`.
