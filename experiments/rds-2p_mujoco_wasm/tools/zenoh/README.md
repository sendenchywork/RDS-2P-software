# Нативный ROS 2 / Zenoh клиент

Актуальная подготовка, разработка, release и HTTPS/WSS: [docker/WEB.md](../../../../docker/WEB.md).

`native.js` и `native.webpack.cjs` собирают общий клиент, CDR-кодеки и Worker. Схемы и manifest целевого ROS готовятся командой `node docker/web.mjs setup` из корня проекта. Изменения JS подхватывает `node docker/web.mjs watch`; после успешной сборки нужно обновить страницу.

MotorCommands, JointState и CompressedImage используют штатные ROS2DDS и Remote API. Серверный Python/JSON-конвертер не запускается. Namespace задаётся конфигурацией или параметром URL `namespace`; случайного owner нет. Для каждого namespace допускается одна активная симуляция.

Старые `bridge.py`, `receiver.js` и `worker.js` сохранены как исторические исходники. Они не подключаются приложением и исключены из release-контекста; прежние команды запуска к новому пути неприменимы.

Приёмка: [инструкция тестов](../../../../tools/ros2-client-tests/README.md). Подробности моторной обработки: [motor-tests](../motor-tests/README.md).
