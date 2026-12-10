# Состояние исходящей команды пульта

[desired_state_slot.h](desired_state_slot.h) и [desired_state_slot.cpp](desired_state_slot.cpp) реализуют `DesiredStateSlot`. Интерфейс обновляет в нём состояние привода и камеры, а [CommandSender](../net/command_sender.cpp) берёт согласованный снимок для очередной отправки.

Слот хранит последнее состояние. Сетевой поток периодически передаёт его в формате `proto::DesiredState`. Обновления разных частей команды и чтение общего снимка синхронизируются внутри слота.

Для смены формата пакета см. [common/protocol.h](../../common/protocol.h). Для изменения реакции на клавиатуру или мышь см. [input](../input/README.md). Частоту отправки и поведение подключения задаёт [net](../net/README.md).
