# Контроллеры Webots

[maze_robot](maze_robot/README.md) — контроллер узла PhotoRobot в мире RobotControl. Webots ищет контроллер по полю `controller`, определённому в [PhotoRobot.proto](../protos/PhotoRobot.proto). Исполняемый файл располагается рядом с исходником контроллера после сборки.

Запуск и пересборка описаны в [README Webots](../README.md). Контроллер использует C++-модули локализации и управления из [бортового сервера](../../robot/README.md) вместе с виртуальными устройствами Webots.
