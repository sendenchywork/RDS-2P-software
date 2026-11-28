# Стенд проверки ROS2DDS и браузерного Remote API

Назначение: контрольная точка этапа 1 [технического задания](../../docs/ros2-zenoh-refactoring-spec.md). Стенд не загружает MuJoCo, не изменяет моторные контроллеры и не использует существующий Python/JSON-адаптер.

## Компоненты

| Компонент | Версия и назначение |
| --- | --- |
| ROS | Humble, официальный ros-base; базовый образ закреплён digest |
| RMW | `rmw_cyclonedds_cpp` |
| ROS2DDS | Штатный `eclipse/zenoh-bridge-ros2dds:1.10.2`, закреплён digest |
| Remote API | Штатный standalone binary 1.10.2; архив проверяется по SHA-256 |
| Браузерный SDK | `@eclipse-zenoh/zenoh-ts` 1.10.2 |
| Парсер ROS-схем | `@foxglove/rosmsg` 5.0.5 |
| CDR | `@foxglove/rosmsg2-serialization` 3.1.2 |
| Сборка браузера | webpack 5.102.1; все npm-зависимости закреплены в package-lock.json |

Точные ссылки и контрольные суммы находятся в `versions.json` и Dockerfile. Текущий бинарный профиль предназначен для Linux/amd64 внутри Docker. Он не подтверждает приёмку ARM64 или LAN.

## Топология

`ROS-узлы ↔ DDS ↔ ROS2DDS ↔ TCP Zenoh ↔ Remote API ↔ WebSocket ↔ настоящий Chromium/Chrome`.

Три Compose-сервиса:

- `ros`: тестовые rclpy-издатели/подписчики и неизменённые интерфейсы MotorCommand/MotorCommands.
- `ros2dds`: штатный универсальный мост без прикладных фильтров. Использует сетевой namespace `ros`.
- `remote-api`: отдельный штатный процесс в явно заданном peer-режиме. Принимает Zenoh TCP на 7447 и WS на 10000 внутри сети стенда. Это прямое соединение двух Zenoh peers; наличие дополнительного zenohd/router для этой топологии не требуется.

DDS-домен по умолчанию 37. DDS ограничен loopback общего сетевого namespace ROS и моста. `cyclonedds.xml` задаёт localhost unicast-discovery и автоматические participant indices для обоих процессов: наличие multicast на loopback не требуется. Публикуемый на хост WS-порт, HTTP-порт и CDP-порт выбираются runner из свободных loopback-портов. TCP Zenoh не публикуется на хост.

Имя каждого Compose-проекта и ROS-prefix содержат уникальный RUN_ID. Используются только тестовые `/integration/<RUN_ID>/...` топики. Значения получаются из настоящих ROS-сообщений; JSON-файлы являются тестовыми эталонами и отчётами, а не промежуточным форматом транспорта.

## Предварительные требования

1. Node.js ≥22, npm и Docker Compose v2.
2. Работоспособный Docker Engine с Linux-контейнерами и доступ к официальным реестрам при первой сборке.
3. Установленный Chromium/Chrome; его executable передаётся параметром `--chrome`.
4. Интернет-доступ к npm, GitHub Releases, Docker Hub и репозиториям Ubuntu/ROS для первой подготовки.

Если среда требует прокси, настроить его для процессов npm/Node/Docker. Node/npm не обязаны автоматически наследовать системный прокси Windows. В проверенной среде Node 26 поддерживает `NODE_USE_ENV_PROXY=1` совместно с `HTTPS_PROXY`; для локальных соединений задать `NO_PROXY=localhost,127.0.0.1,::1`. Для других версий Node требуется поддерживаемый ими способ настройки HTTP-клиента либо предварительная загрузка архива в `build/ros2-zenoh-spike-downloads/`. SHA-256 проверяется и для предварительно загруженного архива. TLS-проверки сохраняются; proxy URL и credentials не записывать в исходники или отчёты.

ROS на хосте не требуется. Сборка интерфейсов в `Dockerfile.ros` предназначена только для тестовых ROS-узлов и CDR-образца. Она не собирает FTServoLibrary или аппаратный драйвер и не является зависимостью транспортного образа.

## Подготовка и запуск

Рабочий каталог: `tools/ros2-zenoh-spike` относительно корня проекта. Команды выполняются на хосте.

```text
npm ci
npm run build
node run.mjs --chrome <chromium-executable>
```

Runner проверяет или получает официальный Remote API archive, проверяет SHA-256, собирает тестовые образы, запускает Compose, генерирует ROS-образцы, запускает браузер и выполняет assertions. Существующий `rds2p/web` для этого стенда не нужен.

Повторная проверка с уже собранными образами:

```text
node run.mjs --chrome <chromium-executable> --no-build
```

Параметр `--keep` сохраняет контейнеры конкретного тестового проекта для диагностики. По умолчанию они и их сеть удаляются после проверки. Образы и результаты сохраняются. Чужие проекты, volumes и контейнеры не удаляются.

Для ручного Compose-запуска обязательна `SPIKE_RESULTS`, указывающая абсолютный каталог результатов. Runner задаёт её автоматически. Дополнительно поддерживаются `SPIKE_ROS_BASE`, `SPIKE_ROS_DOMAIN`, `SPIKE_WS_PORT`. Обычный запуск через runner не требует ручного выбора портов.

## Живая демонстрация

После подготовки зависимостей и образов:

```text
npm run build
node run.mjs --chrome <chromium-executable> --no-build --demo
```

Runner сначала проверяет живые String и MotorCommands в браузере, затем отправляет текст через настоящую кнопку страницы и проверяет его приём в ROS и ответный ROS acknowledgement. После трёх PASS выводится `DEMO READY` с localhost URL, путями к report и снимку страницы.

Открыть выведенный URL в браузере. ROS публикует новые String и MotorCommands каждые 3 секунды. Страница показывает исходные поля, полученные поля и реальные CDR-байты. Поле ввода и кнопка отправляют новый String непосредственно через SDK в ROS; ROS-подписчик публикует тот же текст в ack-топик, который страница читает через тот же транспорт.

Левая панель является контрольным журналом ROS-узла, читаемым по HTTP из диагностического файла. Правая панель получает сообщения только из Zenoh/WebSocket и декодирует CDR. HTTP не используется для транспортировки команд из браузера в ROS. Значения MotorCommands в демонстрации не применяются к физике.

Для побайтовой проверки ROS-узел создаёт штатные `raw=True` подписки на свои исходящие топики. Их DDS payload должен полностью совпасть с payload браузерного подписчика. У `rclpy.serialize_message()` размер может быть меньше DDS payload на 0–3 нулевых байта концевого выравнивания; эти байты отображаются, а не скрываются. Обратное направление проверяет точное совпадение исходного CDR-префикса и допускает только такое концевое DDS-выравнивание.

Демо работает 900 секунд, затем закрывает браузер проверки и удаляет собственные сервисы. Досрочная остановка — кнопкой «Остановить стенд». Параметр `--demo-seconds` допускает 30–3600 секунд. Закрытие пользовательской вкладки само по себе стенд не останавливает. Проверенный headless-браузер и сервер остаются активными до остановки/тайм-аута.

В каталоге конкретного запуска дополнительно создаются `demo.png`, `demo-observed.json`, `demo-ros.json` и реальный stdout ROS-узла `demo-ros.log`. В report активного стенда статус `DEMO READY`; после штатного завершения — PASS. Режим demo имеет собственные проверки `DEMO-01`–`DEMO-03` и не заменяет матрицу NET/CDR обычного прогона.

## Проверки

| ID | Assertions |
| --- | --- |
| NET-01 | ROS публикует 100 String; настоящий браузер декодирует точную серию, включая пустую строку, кириллицу и Unicode |
| NET-02 | Браузер сериализует и публикует 100 String; настоящий ROS-подписчик читает точную серию |
| NET-03 | NET-01/02 выполняются в изолированном Compose без `bridge.py`; список runtime-процессов проверяется |
| CDR-00 | Настоящий ROS сериализует MotorCommands с Header и двумя MotorCommand; браузерный CDR-кодек сверяет все поля с ROS-эталоном |
| NET-04 | ROS transient_local-издатель публикует один раз и остаётся активным; поздний браузерный подписчик получает значение; отдельно проверяется стандартный advanced-cache query |
| NET-05 | Тестовый TCP-прокси прекращает передачу байтов в обе стороны, сохраняя открытые sockets; deadline `Session.info()` обнаруживает отсутствие ответа ≤15 секунд |

Прокси NET-05 является исключительно инжектором сетевого отказа теста. Он не разбирает WebSocket/ROS payload и не входит в целевую архитектуру.

Кодек берёт определения MotorCommands из исходных ROS `.msg`, а Header/Time — из установленного ROS-пакета. `ros_probe.py` собирает текстовый bundle зависимостей только для этого контрольного опыта. Это не реализация итогового генератора manifest и preflight этапа 2.

В Zenoh 1.10.2 сохранённые данные штатного advanced publisher доступны через `<key>/@adv/**?_max=1` с разрешением ответа на отличающийся ключ (`ReplyKeyExpr.ANY`). Соответствующий источник: [advanced_subscriber.rs](https://github.com/eclipse-zenoh/zenoh/blob/1.10.2/zenoh-ext/src/advanced_subscriber.rs). Эти правила требуется инкапсулировать в общем клиенте при реализации retained-профиля.

`Session.info()` выполняет запрос к существующему Remote API. Config задаёт 2000 мс ожидания ответа; тест дополнительно ограничивает операцию deadline 2500 мс и повторяет её через 500 мс после успешного ответа. ROS heartbeat-топик или новый сервис для этой проверки не создаются.

## Результаты

Каждый запуск создаёт `build/ros2-zenoh-spike/<RUN_ID>/` в корне проекта:

- `report.json`: итоговый статус, отдельные test ID, версии, реальные ROS/RMW, образы, Zenoh-key и измерения.
- `diagnostics.json`: exit code и вывод команд, логи Compose и исключения браузера.
- `motor.cdr`, `motor.schema.json`, `motor.expected.json`: ROS-образец и схема.
- `strings.json`, `published.json`, `received.json`, `retained.json`: исходные серии и ROS-результаты.
- `browser.png`: снимок тестовой страницы.

Нулевой exit code разрешён только при PASS всего этапа. Самостоятельные JS encode/decode и успешная Docker-сборка не заменяют эти проверки. Результаты конкретного прогона фиксируются в [журнале разработки](../../docs/ros2-zenoh-progress.md).

## Источники решений

- [ROS2DDS 1.10.2](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/tree/1.10.2) и [RoutePublisher](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/blob/1.10.2/zenoh-plugin-ros2dds/src/route_publisher.rs).
- [Remote API 1.10.2](https://github.com/eclipse-zenoh/zenoh-ts/tree/1.10.2/zenoh-plugin-remote-api).
- [Config zenoh-ts 1.10.2](https://github.com/eclipse-zenoh/zenoh-ts/blob/1.10.2/zenoh-ts/src/config.ts) и [Session](https://github.com/eclipse-zenoh/zenoh-ts/blob/1.10.2/zenoh-ts/src/session.ts).
- [Issue 697](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/issues/697): проблема зарегистрирована для 1.9.0; данный стенд проверяет собственный путь на закреплённых версиях.
- [Foxglove ROS TypeScript](https://github.com/foxglove/ros-typescript/tree/main/packages/rosmsg2-serialization).
