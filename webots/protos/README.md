# Шаблоны моделей Webots

| PROTO | Назначение |
|---|---|
| [PhotoRobot.proto](PhotoRobot.proto) | Корпус, четыре колеса, лидар, камера, IMU, модель сонара и света, панель робота |
| [MazeWall.proto](MazeWall.proto) | Видимая стена и геометрия коллизий |
| [WallMarker.proto](WallMarker.proto) | Текстурированная табличка на стене |

Мир загружает эти шаблоны через `EXTERNPROTO`. Параметры `translation` и `rotation` задают начальное положение модели. `controllerArgs` передаёт параметры сценарию. При изменении имени устройства синхронизируйте обращения к нему в [maze_robot.cpp](../controllers/maze_robot/maze_robot.cpp).

Примеры начальных положений и проверки смотрите в [README Webots](../README.md). Текстуры табличек находятся в [textures](../textures/README.md).
