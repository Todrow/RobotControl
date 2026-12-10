# Миры Webots

[robot_maze.wbt](robot_maze.wbt) описывает пол, стены, таблички и начальное положение робота. Модели подключаются из [protos](../protos/README.md), управление выполняет [maze_robot](../controllers/maze_robot/README.md).

Откройте мир в Webots или запустите `run_webots.bat` из корня проекта. Для тестовых сценариев используйте `controllerArgs` и начальные положения из [README Webots](../README.md).

Если нужно изменить схему лабиринта и набор слов согласованно, правьте `CORRIDORS` и `MARKERS` в [make_maze.py](../make_maze.py). Повторная генерация обновляет геометрию мира и текстуры слов.
