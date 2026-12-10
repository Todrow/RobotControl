# Видеопоток с робота

[camera_stream.cpp](camera_stream.cpp) запускает камеру или тестовый источник, строит RTP/H.264-поток и отправляет его на UDP-порт пульта. [camera_stream.h](camera_stream.h) объявляет функцию видеопотока. `VideoTarget` в [state.h](../../../state.h) хранит адрес назначения.

| Режим | Источник |
|---|---|
| `--video-source camera` на Raspberry Pi | `rpicam-vid` выдаёт H.264, поток читается из его stdout |
| `--video-source camera` на Windows | Видеоисточник `ksvideosrc` и доступный энкодер GStreamer |
| `--video-source test` | Тестовое изображение и энкодер GStreamer |
| `--video-source none` | Видеоканал выключен |

Конвейер выполняет `h264parse`, затем `rtph264pay` с типом полезной нагрузки 96 и отправку через `udpsink`. Адрес берётся из `--video-host` или из активного командного соединения. `--video-port` должен совпадать с портом приёмника. Качество может переключаться по результатам измерений сетевой связи.

`--camera`, `--width`, `--height`, `--fps` и `--bitrate` задаются в [options.cpp](../../../options.cpp) и [tuning.h](../../../tuning.h). При пустой картинке проверьте сообщения `[video]` и `rpicam-vid` в журнале службы, адрес и порт назначения, затем [приёмный конвейер пульта](../../../../control/video/README.md).
