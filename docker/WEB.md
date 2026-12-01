# Сборка и запуск браузерной Панды с ROS 2

Все команды ниже выполняются на Docker-хосте из корня репозитория. Команды `node` одинаковы для PowerShell, Bash и терминала WSL с доступом к Docker Engine. Требуются Node.js 22+, npm и Docker с Linux-контейнерами. Транспортный профиль проверяется на linux/amd64. ROS на хосте не требуется.

Браузер исполняет MuJoCo, кодеки и прикладной JS. Web-контейнер раздаёт файлы. ROS работает в отдельном контейнере. Штатные ROS2DDS и Remote API передают бинарный ROS CDR; Python/JSON-адаптер не используется. Инструкция аппаратного робота остаётся в [README](README.md).

## Чистая подготовка

```text
node docker/web.mjs setup
node docker/web.mjs dev
```

Открыть на том же компьютере `http://127.0.0.1:8080/`. В панели Zenoh включить внешнее управление. Namespace по умолчанию `/sim/panda`. Для одного namespace допускается ровно одна активная вкладка симуляции.

`setup` собирает ROS runtime из закреплённой базы и отдельный прикладной `rds2p/ros-sim:humble` с неизменёнными сообщениями ftservo_ros. Аппаратные драйверы в этот образ не включаются. Из установленных в нём интерфейсов извлекается manifest; затем генерируются браузерные схемы, выполняется preflight и собираются JS/Worker/WASM. npm-зависимости устанавливаются через package-lock. Запускаются три сервиса нативного транспорта. При несовместимом manifest подготовка завершается ошибкой до запуска приложения.

`dev` запускает файловый сервер с bind mount репозитория в `/app`. Зависимости, WASM, геометрия и модели находятся по тем же относительным путям, что и в release. Пустые отдельные каталоги поверх node_modules не монтируются.

`install` выполняет подготовку образа/manifest/браузерных ресурсов без запуска транспортных сервисов. Этот режим используется CI для подготовки web-контекста; он не требует запуска Remote API на ARM runner. Полный транспортный профиль пока предназначен для amd64.

CI готовит manifest поддерживаемого ROS-окружения командой `install --platform linux/amd64`, в том числе на ARM runner с QEMU. Полученные статические JS-схемы платформонезависимы; сам web-образ собирается для целевой архитектуры. Это не заявляет приёмку ARM-версии ROS-транспорта.

## ROS-команды

На Docker-хосте, из корня проекта:

```text
docker compose -f docker/zenoh-native.compose.yaml -p rds2p-native exec ros bash /ros-sim-entrypoint.sh ros2 topic list
docker compose -f docker/zenoh-native.compose.yaml -p rds2p-native exec ros bash /ros-sim-entrypoint.sh ros2 topic pub --once /sim/panda/motors/commands ftservo_ros/msg/MotorCommands "{commands: [{motor_id: 1, target_position: 0.1, target_velocity: 0.0, target_acceleration: 0.0, ignore_limits: false}]}"
docker compose -f docker/zenoh-native.compose.yaml -p rds2p-native exec ros bash /ros-sim-entrypoint.sh ros2 topic echo /sim/panda/joint_states sensor_msgs/msg/JointState --qos-reliability best_effort
```

В `docker compose exec` entrypoint не вызывается автоматически, поэтому он указан явно. Следует использовать реальные поля установленного сообщения; их можно вывести `ros2 interface show ftservo_ros/msg/MotorCommand`. MotorCommands принимает положения в радианах; неподдерживаемые режимы явно отклоняются обработчиком.

## Изменения при разработке

Для изменения прикладного обработчика или JS-реестра:

```text
node docker/web.mjs watch
```

Оставить watch в отдельном терминале. После изменения дождаться успешной сборки и обновить страницу. Прямо загружаемые модули `src/` обновляются при перезагрузке страницы; модули, включённые в native bundle, пересобирает watch. Перезапуск ROS, ROS2DDS, Remote API и web-контейнера не требуется. Изменение зависимостей требует `npm --prefix experiments/rds-2p_mujoco_wasm ci` и повторной сборки JS. Изменение ROS-типов требует генерации новых схем и manifest целевого ROS-образа; `setup` выполняет весь процесс для стандартного образа.

Для одноразовой полной генерации и сборки JS:

```text
node docker/web.mjs assets
```

При нестандартном `--project` передать его во все команды, использующие соответствующий manifest/config. Исходные JS, Worker и схемы отдаются с `no-cache`. Старый `.gz`, созданный до изменения исходника, игнорируется сервером. Изменение серверного Python-кода требует перезапуска только dev web-контейнера. Изменение release Dockerfile требует пересборки образа.

## Release

```text
node docker/web.mjs build --with-models 0
node docker/web.mjs up
```

`build` повторно генерирует/проверяет схемы и собирает SDK, создаёт `build/web-context`, затем собирает `rds2p/web:native`. Он не обновляет работающий контейнер. `up` заменяет web-сервис на release-образ; ROS-транспорт продолжает работать. Чтобы вернуться к исходникам, выполнить `dev`.

`--with-models 0` исключает только крупные необязательные Laya/Vosk-модели; MuJoCo и ONNX-политика ходьбы включены. Для полного прежнего набора локальных голосовых функций используется `--with-models 1` (значение по умолчанию); необходим доступ к источникам этих моделей. Это дополнительные модели приложения, не ROS-зависимости.

Подготовка контекста отдельно:

```text
node docker/web.mjs prepare
docker build -f docker/web.Dockerfile -t rds2p/web:native --build-arg WITH_MODELS=0 build/web-context
```

В Bash сохранён совместимый wrapper `docker/build_web.sh --prepare-only`; без флага он готовит контекст и собирает образ. В PowerShell использовать `node`. Образ хранится у Docker; `build/web-context` — только набор входных файлов. Каталог `build/`, node_modules, generated ROS assets и bundle исключены из Git.

## Параметры

| Параметр | По умолчанию | Назначение |
| --- | --- | --- |
| `--project` | `rds2p-native` | Compose-проект; то же значение использовать при остановке |
| `--domain` | `37` | DDS-домен ROS и моста |
| `--namespace` | `/sim/panda` | Прикладной namespace одной симуляции |
| `--port` | `8080` | HTTP-порт хоста |
| `--ws-port` | `10000` | Порт Remote API на хосте |
| `--bind` | `127.0.0.1` | Интерфейс публикации портов; для LAN задаётся явно |
| `--browser-host` | `127.0.0.1` | Адрес Docker-хоста с точки зрения браузера |
| `--image` | `rds2p/web:native` | Собираемый/запускаемый web-образ |
| `--ros-image` | `rds2p/ros-sim:humble` | Прикладная ROS-среда |
| `--ros-share` | `/ws/install/ftservo_ros/share` | Установленные custom interface shares внутри ROS-образа; повторяемый |
| `--ros-manifest` | `build/web/<project>/installed-ros/manifest.json` | Принятый manifest установленной ROS-среды |
| `--config` | `build/web/<project>/browser-config.json` | Явная конфигурация браузера |
| `--schemas` | Полная генерация | Явный ранее сгенерированный bundle для подготовки |
| `--no-build` | Выключен | Для setup/install: использовать уже подготовленные служебные образы |

`ROS_RUNTIME_IMAGE` и `NATIVE_REMOTE_IMAGE` выбирают внешние совместимые образы; они должны существовать заранее. Пользовательские ROS-теги не пересобираются командой setup. Для внешнего workspace укажите правильные установленные shares; manifest из произвольного source checkout вместо установленной среды не принимается как доказательство развёртывания.

Браузерный config монтируется отдельным read-only файлом поверх dev/release. Поэтому endpoint и namespace меняются без пересборки образа. Произвольные новые топики известного типа добавляются в прикладной JS-реестр; серверных списков топиков нет. Новый тип требует ROS-интерфейса, схемы и JS-сборки, без пересборки транспорта. Подробности: [схемы](../tools/ros2-schema/README.md), [общий клиент](../experiments/rds-2p_mujoco_wasm/src/ros/README.md).

## LAN и защищённый контекст

Поддерживаемая топология: ROS и ROS2DDS находятся на одном Docker-хосте и разделяют network namespace; браузер может находиться на другом физическом компьютере. Межхостовой DDS данным профилем не поддерживается. Открытые порты сервера и доверие к сертификату должны разрешаться в используемой локальной сети.

На один изолированный Zenoh fabric допускается один ROS2DDS bridge и один DDS-домен. Проверка готовности использует штатный liveliness-токен моста и не различает несколько разных мостов в одной fabric. Такая совместная топология не поддерживается.

HTTP по адресу LAN не обеспечивает secure context для WASM threads. Для LAN включены HTTPS и WSS через закреплённый Caddy. На Docker-хосте из корня проекта, заменив `<server-address>` реальным DNS-именем или IPv4, доступным клиентскому компьютеру:

```text
node docker/web.mjs setup --lan --browser-host <server-address> --bind 0.0.0.0
node docker/web.mjs dev --lan --browser-host <server-address> --bind 0.0.0.0
```

Для release заменить `dev` на `up` после сборки образа. HTTPS публикуется на 8443, WSS на 8444; можно задать `--https-port`/`--wss-port`. Нативный WS остаётся опубликован на выбранном bind; в закрытой сети можно ограничить его firewall, браузер LAN-профиля использует WSS. Порты и сертификаты не дают аутентификацию пользователей; публичный доступ этим профилем не предусмотрен.

Caddy выдаёт сертификат на точный `--browser-host` от собственной CA. CLI копирует её публичный сертификат в `build/web/<project>/root.crt`. Перед первым открытием страницы CA должна быть добавлена в доверенные корневые центры на **компьютере браузера**. Закрытый ключ CA остаётся в Docker volume; передавать его не требуется. После изменения адреса повторить LAN-запуск с тем же Compose-проектом, чтобы сохранить CA.

На Windows-клиенте после проверки fingerprint сертификата команда PowerShell от имени соответствующего пользователя:

```text
certutil -user -addstore Root "<copied-root.crt>"
```

Либо использовать штатный менеджер сертификатов ОС/браузера. После установки доверия открыть `https://<server-address>:8443/`; `isSecureContext` и `crossOriginIsolated` должны быть true. Не отключать проверку TLS или браузерную безопасность. Реальное двухкомпьютерное испытание LAN остаётся отдельной приёмкой; запуск двух контейнеров на одном хосте его не заменяет.

Настройки TLS и прозрачного WebSocket proxy соответствуют [документации tls](https://caddyserver.com/docs/caddyfile/directives/tls) и [reverse_proxy](https://caddyserver.com/docs/caddyfile/directives/reverse_proxy).

## Остановка

```text
node docker/web.mjs down
```

Останавливается только указанный Compose-проект, включая его web/TLS-сервисы. Пользовательские образы и volumes не удаляются. Для нестандартного имени добавить тот же `--project`. Предыдущий Python/JSON Dockerfile удалён; `docker/zenoh.compose.yaml` сохранён как include нативного профиля, без старого bridge-сервиса.
