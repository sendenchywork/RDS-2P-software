# Нативный транспорт ROS 2 и Zenoh

Профиль этапа 4: `ROS 2 DDS ↔ zenoh-bridge-ros2dds ↔ штатный Remote API ↔ браузерный клиент`. Прикладного конвертера ROS/JSON, фильтров топиков и регистрации типов на сервере нет. Мост использует namespace `/`; полный namespace приложения задаётся в браузерной конфигурации.

Основное браузерное приложение использует этот транспорт. Полный запуск с прикладными ROS-интерфейсами, dev/release web и HTTPS/WSS: [WEB.md](../WEB.md). `docker/zenoh.compose.yaml` теперь включает этот профиль и не запускает старый адаптер. Ниже описан низкоуровневый запуск только инфраструктуры.

## Запуск

Требуются Node.js ≥22 и Docker Engine с Linux-контейнерами. Проверенная платформа — linux/amd64; закреплённый архив Remote API предназначен для x86_64. Из корня проекта:

```text
node docker/zenoh-native/run.mjs up
```

Команда проверяет SHA-256 официального архива Remote API, собирает два служебных образа из закреплённых источников, запускает Compose и сохраняет `build/zenoh-native/browser-config.json`. Повторный запуск с уже собранными образами:

```text
node docker/zenoh-native/run.mjs up --no-build
node docker/zenoh-native/run.mjs down
```

Изменение параметров выполняется без правки транспорта:

```text
node docker/zenoh-native/run.mjs up --project rds2p-native --domain 58 --ws-port 10001 --namespace /sim/panda
node docker/zenoh-native/run.mjs config --domain 58 --ws-port 10001 --namespace /sim/panda
```

`config` только записывает браузерную конфигурацию; `up` запускает инфраструктуру; `down` закрывает указанный Compose-проект без удаления образов и volumes. Для остановки нестандартного проекта передать то же `--project`.

| Параметр | По умолчанию | Значение |
| --- | --- | --- |
| `--project` | `rds2p-native` | Имя Compose-проекта |
| `--domain` / `ROS_DOMAIN_ID` | `37` | DDS-домен обоих ROS/DDS-процессов |
| `--ws-port` / `ZENOH_WS_PORT` | `10000` | WebSocket-порт хоста |
| `--bind` / `ZENOH_BIND` | `127.0.0.1` | Интерфейс хоста, на котором опубликован WS-порт |
| `--browser-host` / `ZENOH_BROWSER_HOST` | `127.0.0.1` | Адрес сервера с точки зрения браузера |
| `--namespace` / `SIM_NAMESPACE` | `/sim/panda` | Стабильный namespace одной симуляции |
| `--output` | `build/zenoh-native` | Каталог браузерной конфигурации |

CLI-параметры имеют приоритет над переменными среды. Сгенерированный JSON передаётся при создании общего клиента; он содержит endpoint, namespace, DDS-домен и имя проекта. Полный web CLI монтирует соответствующий config в dev/release приложение.

`ROS_RUNTIME_IMAGE` позволяет использовать собственный совместимый ROS Humble/CycloneDDS-образ с установленным workspace. `NATIVE_REMOTE_IMAGE` позволяет выбрать заранее подготовленный совместимый Remote API. Команда сборки не перезаписывает пользовательские имена образов: она собирает только собственные теги по умолчанию. Внешние образы должны уже существовать; версии и определения ROS-интерфейсов проверяются перед развёртыванием.

## Сервисы и сеть

| Сервис | Назначение | Адреса |
| --- | --- | --- |
| `ros` | ROS-среда и общий DDS network namespace | Loopback внутри ROS-контейнера; по умолчанию без прикладных узлов |
| `ros2dds` | Штатный универсальный мост | Разделяет сеть с `ros`; Zenoh connect `tcp/remote-api:7447` |
| `remote-api` | Штатный браузерный доступ к Zenoh | TCP 7447 внутри Compose; WS 10000 внутри контейнера, опубликован на заданном порту хоста |

Docker Desktop поддерживается через общий network namespace `ros`/`ros2dds`, localhost unicast discovery и отключённый multicast. ROS-узлы этого профиля запускаются в ROS-контейнере или в той же сетевой области. ROS на другом компьютере или в произвольном отдельном контейнере автоматически в этот DDS-домен не включается; такой сценарий требует отдельной топологии и LAN-приёмки этапа 7.

Образ `ros` по умолчанию содержит ROS Humble/CycloneDDS и стандартные интерфейсы. Он не собирает аппаратные драйверы и сообщения проекта. Для прикладных ROS-команд нужен выбранный образ/workspace с установленными пакетами и пройденный [preflight схем](../../tools/ros2-schema/README.md).

При `docker compose exec` entrypoint автоматически не выполняется. Пример команды в стандартной ROS-среде:

```text
docker compose -f docker/zenoh-native.compose.yaml -p rds2p-native exec ros /ros_entrypoint.sh ros2 topic list
```

Для доступа с другого браузерного компьютера `--bind` задаёт интерфейс публикации на сервере, а `--browser-host` — его доступный этому браузеру адрес. Имена `ros`/`remote-api` относятся к Docker-сети. Доступ между физическими компьютерами, TLS/WSS и итоговый web-профиль принимаются последующими этапами.

## Реальные правила доставки

Браузерные профили задают настройки Zenoh и ограниченные очереди. ROS QoS берётся из нативных ROS-издателей и подписчиков, обнаруженных штатным мостом. Совпадение названий настроек разных middleware не является доказательством одинакового DDS QoS.

| Профиль | Нативный ROS-издатель → мост | Zenoh и браузер | Мост → нативный ROS-подписчик |
| --- | --- | --- | --- |
| `test_reliable` | Reliable, volatile, keep_last 1024 | Reliable/block, FIFO 1024 | Reliable writer → reliable reader; volatile |
| `control` | Reliable, volatile, keep_last 1 | Reliable/block, FIFO-вход 1024, одна валидная группа целей перед физикой, без запроса истории | Reliable writer → reliable reader; volatile, keep_last 1 |
| `telemetry` | Best effort, volatile, keep_last 1 | Best effort/drop, latest 1 | Reliable writer → best-effort reader; volatile, keep_last 1 |
| `image` | Best effort, volatile, keep_last 1 | Best effort/drop, latest 1 | Reliable writer → best-effort reader; volatile, keep_last 1 |
| `retained` | Reliable, transient_local, keep_last 1 | Reliable/block, latest 1, штатный latest-cache query | На этом этапе принят сценарий ROS → поздний браузерный подписчик |

**Особенность штатного ROS2DDS 1.10.2:** DDS-издатель моста предлагает RELIABLE также подписчику BEST_EFFORT. Это совместимая offered/requested-пара. Браузерный BEST_EFFORT не принуждает DDS-издателя стать BEST_EFFORT; надёжность всего пути не повышается до reliable, поскольку upstream Zenoh остаётся best-effort/drop. Поведение подтверждено графом DDS и [исходным кодом закреплённой версии](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/blob/1.10.2/zenoh-plugin-ros2dds/src/route_subscriber.rs#L128).

Флаги профиля не изменяют настройки произвольного ROS-узла. Источник control обязан использовать reliable/volatile, а ROS-потребитель телеметрии — соответствующий sensor-data профиль. Зарегистрированная SDK-подписка означает готовность локального клиента, а не наличие совместимого ROS-издателя. В диагностике клиента эти состояния разделены.

`retained` получает значение, опубликованное до регистрации браузера, пока ROS transient_local-издатель остаётся активным. Работают DDS durability и штатный запрос Zenoh `<key>/@adv/**?_max=1`; отдельный сервер хранения не создаётся. Автоматический запрос выполняется при каждой новой регистрации после reconnect. Доставка из истории может прийти как через восстановленный DDS-маршрут, так и ответом кэша; отсутствие дублей между этими источниками не обещается. Значение проверяется по содержимому. Профиль не обещает сохранение после смерти исходного ROS-издателя или retained-публикацию браузера через обычный SDK publisher.

`control` не запрашивает историю. В приёмке старый MotorCommands не доставлялся ни позднему подписчику, ни после перезапуска Remote API. Новая команда доставлялась. На этапе 5 вход control переведён в ограниченный FIFO, а coalescing валидных частичных групп выполняется у физического шага: [моторный путь](../../experiments/rds-2p_mujoco_wasm/tools/motor-tests/README.md).

BEST_EFFORT-издатель ROS и RELIABLE-подписчик ROS несовместимы по RELIABILITY. Проверка сначала подтверждает отсутствие доставки и диагностическую причину, затем явно пересоздаёт издателя как RELIABLE и подтверждает доставку. Автоматической смены профиля нет.

## Воспроизводимость и приёмка

ROS base и ROS2DDS закреплены digest; пакеты CycloneDDS — точными версиями. Remote API собран из официального архива 1.10.2 с проверкой SHA-256 на хосте и в Dockerfile; его базовый образ закреплён digest. SDK и кодеки закреплены package-lock. Определения MotorCommands не включаются в транспортный образ.

Интеграционная приёмка использует этот же Compose-профиль и меняет только ROS-образ/volumes для тестовых узлов. Общие клиент, Worker, кодеки и серверные конфигурации остаются производственными:

```text
node tools/ros2-client-tests/run.mjs --suite qos --chrome "<chromium-executable>"
```

Для уже собранных тестовых образов доступен `--no-build`. Критерии: `TOP-01`–`TOP-04`, `QOS-01`–`QOS-04`. Отчёты, реальные DDS endpoints/QoS, конфигурация запуска и принятые сообщения сохраняются в игнорируемом `build/ros2-qos-tests/<RUN_ID>/`.
