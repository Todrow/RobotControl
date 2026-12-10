# Вспомогательные модули CMake

[GStreamer.cmake](GStreamer.cmake) определяет цель `gstreamer` типа `INTERFACE`. Она передаёт потребителям заголовки и библиотеки GStreamer. Сервер использует ядро GStreamer, а пульт дополнительно использует `gstreamer-video-1.0` для вывода в окно Qt.

1. Модуль ищет зависимости через `pkg-config` и создаёт импортированную цель `PkgConfig::ROBOT_GST`.
2. Если поиск через `pkg-config` не дал результата, модуль ищет заголовки и библиотеки отдельно. В Windows он учитывает `GSTREAMER_ROOT` и переменные окружения установщика.
3. Для пульта модуль передаёт путь к установленному GStreamer. При запуске он нужен для поиска плагинов из той же установки.

Основные цели и параметры `BUILD_CONTROL`, `BUILD_ROBOT` и `BUILD_TESTING` объявлены в [корневом CMakeLists.txt](../CMakeLists.txt). Список исходников робота, SDK лидара и системных библиотек находится в [robot/CMakeLists.txt](../robot/CMakeLists.txt).

Диагностику запуска Windows-пульта и ошибок видеоконвейера см. в [control/video](../control/video/README.md).
