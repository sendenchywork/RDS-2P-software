# Docker-образы RDS-2P

Два самодостаточных образа на базе `ros:humble-ros-base`: весь ROS2-стек RDS-2P живёт внутри контейнера, на хостах ROS2 не нужен.

| Образ | Арх | Сборка | Запуск | Назначение |
|---|---|---|---|---|
| `rds2p/robot:humble` | arm64 | `docker/build_robot.sh` **на роботе** | `docker/run_robot.sh` | всё железо робота |
| `rds2p/desktop:humble` | amd64 | `docker/build_desktop.sh` (WSL) | `docker/run_desktop.sh` | twin-симуляция MuJoCo GUI |
| `rds2p/web:latest` | amd64/arm64 | `docker/build_web.sh` | `docker/run_web.sh` | веб-мастер-класс «Панда» (симулятор в браузере, без ROS) |

Контекст сборки — корень репозитория. `.dockerignore` лежит в `docker/` (build-скрипты копируют его в корень на время сборки).

## Web с ROS 2 и Zenoh

Актуальная точка запуска и полная инструкция: [WEB.md](WEB.md). На Docker-хосте из корня проекта, в PowerShell или Bash:

```text
node docker/web.mjs setup
node docker/web.mjs dev
```

Открыть `http://127.0.0.1:8080/`. ROS Humble, неизменённые сообщения проекта и штатный ROS2DDS/Remote API подготавливаются автоматически. Разработка использует bind mount без пересборки образов. Release, manifest/preflight, отдельные порты и HTTPS/WSS для LAN описаны в WEB.md. Старый ROS/JSON Dockerfile удалён.

## Историческая сборка web до нативного ROS-профиля

Следующий раздел сохранён для сведений о локальных голосовых моделях и оптимизациях. Актуальные команды и значения по умолчанию приведены в WEB.md; старые сведения о размерах и прунинге не являются гарантией новой сборки.

Самодостаточный образ без ROS: MuJoCo-WASM, ONNX-политика ходьбы, классификатор
фраз Laya (646 МБ) и офлайн-голос Vosk качаются на этапе сборки; `serve.py`
раздаёт статику с COOP/COEP (потоки WASM). Работает на любой машине с Docker —
клиенту нужен только браузер (Chrome/Edge).

```bash
docker/build_web.sh            # готовит контекст build/web-context и собирает; WITH_MODELS=0 — без моделей
docker/run_web.sh              # http://localhost:8080  (PORT=9000 — другой порт)
NLU_UPSTREAM_URL=http://192.168.1.40:8000/v1/systemone docker/run_web.sh   # внешний NLU-прокси
```

Микрофон в браузере требует защищённого контекста: на `localhost` он есть; при
доступе по сети — TLS (`serve.py --https` внутри образа или reverse-proxy).

Устройство образа (оптимизации):

- **Стейдж `models`** — Laya/Vosk качаются отдельной стадией, входы которой — только
  URL-ы и `tools/download_vosk_model.sh`: правки кода приложения не сбрасывают
  кэш 692 МБ моделей (`curl`/`unzip` в рантайм-образ не попадают).
- **Прунинг node_modules** в `build_web.sh`: браузер грузит только файлы из
  `index.html`/importmap/`src` (проверено по графу ссылок) — вырезаются карты
  исходников, неиспользуемые ORT-варианты wasm (jsep/jspi), `three/src+examples`,
  blockly-генераторы/языки, jsdom/undici. Контекст: ~287 → ~124 МБ.
- **Предсжатие** (`tools/precompress_assets.py`, запускается на сборке): рядом с
  текстовой статикой появляются `.gz` (704 файла: 112.6 → 27.5 МБ на передаче;
  mujoco_wasm.js 11 → 2.9 МБ). `serve.py` отдаёт `.gz` при `Accept-Encoding: gzip`,
  иначе — исходник (dev без `.gz` работает как раньше).
- **serve.py**: HTTP/1.1 keep-alive (сотни файлов node_modules — без пересоздания
  соединений), `Range`-докачка (важно для Laya 646 МБ), HEAD без тела,
  `Vary: Accept-Encoding`.
- Контейнер работает non-root (`USER panda`) и умеет `HEALTHCHECK`.
- Smoke CI проверяет не только маршруты, но и restore-файлы после прунинга
  (OrbitControls, msg/ru.js), COOP/COEP, gzip-отдачу и 206 на Range.

CI: `test-web` в Deploy (amd64+arm64; собирается **без моделей** — быстрый тест
сборки + smoke-проверка раздачи приложения и маршрутов), `:prerelease` — как у
остальных образов (dev + `[prerelease]` в коммите или dispatch с флажком; здесь
модели уже качаются в образ), `:main` — через publish.yml после зелёного Deploy
на main. Тег: `ghcr.io/<owner>/rds-2p-software-web`.
Контекст для CI готовится так же: `PREPARE_ONLY=1 ./docker/build_web.sh`
(ставит node_modules через npm ci и стейджит build/web-context).

## Desktop (WSL2 + WSLg)

### Подготовка хоста (один раз)
```bash
sudo apt-get install -y docker.io
sudo usermod -aG docker $USER   # перезапустить сессию
docker info                     # daemon должен отвечать
```
Если проксированная сеть — drop-in для daemon'а (pull образов/пакетов из контейнера идёт через него):
```bash
sudo mkdir -p /etc/systemd/system/docker.service.d
sudo tee /etc/systemd/system/docker.service.d/http-proxy.conf >/dev/null <<'EOF'
[Service]
Environment="HTTP_PROXY=http://10.192.32.118:8080"
Environment="HTTPS_PROXY=http://10.192.32.118:8080"
Environment="NO_PROXY=localhost,127.0.0.1"
EOF
sudo systemctl daemon-reload && sudo systemctl restart docker
```
При корпоративном MITM — добавить CA сервиса в образ или в `/etc/docker/certs.d`.

### Сборка и запуск
```bash
docker/build_desktop.sh    # чинит контекст (vendored subset + obj-меши из urdf_src, vosk-модель) + docker build
docker/run_desktop.sh      # окно MuJoCo через WSLg (DISPLAY/Wayland монтируются)
```
Переменные: `IMAGE=...` (тег), `LAUNCH_OVERRIDE="ros2 launch ..."` (любая команда вместо CMD).

### Проверка (live-верификация twin)
1. **Импорт playground внутри образа:**
   ```bash
   docker run --rm rds2p/desktop:humble "python3 -c 'import mujoco, mujoco_playground; print(\"deps OK\", mujoco.__version__)'"
   ```
2. **GUI + темп joint_states** (в двух терминалах):
   ```bash
   docker/run_desktop.sh                       # окно MuJoCo видно через WSLg
   docker exec <ctn> bash -c 'source /opt/rds2p/install/setup.bash; timeout 10 ros2 topic hz /joint_states'
   ```
   Подтверждено: 50 Hz, 12 суставов.
3. **Хождение** (политика ходит не по `/cmd_vel` напрямую — её выполняет `inference_node`: cmd_vel → ONNX-политика → `/joint_commands` → twin):
   ```bash
   # в twin-контейнере:
   docker exec -d <ctn> bash -c 'for d in /opt/rds2p/install/*/lib; do export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$d; done; source /opt/rds2p/install/setup.bash; exec ros2 launch rds_2p_inference inference_node.launch.py'
   # затем publisher /cmd_vel linear.x=0.25 на ~6 c — суставы дают циклическую походку (hip до ~0.18 рад)
   ```
   (Через штатный entrypoint `docker run rds2p/desktop:humble "ros2 launch ..."` LD уже проставлен, exec-обёртку выше повторять не нужно.)

### Отладка
- Нет окна / X-ошибка: проверить `echo $DISPLAY` в WSL (WSLg даёт `:0`), на хосте Windows `xhost +local:` не нужен в WSLg по умолчанию; для Wayland — `WAYLAND_DISPLAY=wayland-0`.
- `libsoxr.so.0 not found` при импорте playground — в образе должен стоять `libsoxr0` (пересобрать).
- ROS-CLI на хосте не обязателен: `docker exec -it <ctn> bash` даёт готовый окруженный shell (entrypoint source'ит `/opt/ros/humble` и `/opt/rds2p/install`).
- DDS: контейнер в `--network host`. Run-скрипты по умолчанию используют штатные дефолты ROS 2 (domain 0, rmw по умолчанию образа — в образах стоит Fast DDS; discovery по Wi-Fi между стендами проверен). Если в окружении хоста заданы `ROS_DOMAIN_ID`/`RMW_IMPLEMENTATION`, они пробрасываются в контейнер. Сетевой xml-профиль: `DDS_PROFILES_FILE=/path/to.xml ./docker/run_robot.sh` — монтируется в контейнер и подключается к активному rmw: `FASTRTPS_DEFAULT_PROFILES_FILE` для fastdds-`<profiles>` (пример: `learning/export_inference/configs/fastdds_network.xml`) или `CYCLONEDDS_URI=file://` для cyclone-`<CycloneDDS>` (пример: `configs/cyclonedds_network.xml`).

## Robot (arm64)

Любая arm64-платформа; NPU-ноды (rkllm/rknn, `/dev/rga`, `/dev/mpp_service`) рассчитаны на **RK3588**. Образ собирается **нативно на роботе** — там же и vendor RK-рантайм, и железо. ROS2 на хосте не нужен (jammy-контейнер самодостаточен, версия хост-Ubuntu любая).

### Предварительно на роботе
1. Docker: `sudo apt-get install -y docker.io && sudo usermod -aG docker $USER` (перелогин).
2. `git pull` в `RDS-2P-software`.
3. Vendor RK: положить в `ros_packages/src/rkllm_ros/vendor/`
   `lib/librkllmrt.so`, `lib/librknnrt.so`, `include/rkllm.h`, `include/rknn_api.h`
   (см. `ros_packages/src/rkllm_ros/vendor/README.md`). Без них образ соберётся **без rkllm_ros** (LLM-экшенов не будет), сборка не упадёт.
4. Модели (не в git) — в каталог, который смонтируется в `/models`:
   `.rkllm`/`.rknn` для rkllm, onnx-политика уже в образе (`rds_2p_inference`).

### Сборка
```bash
docker/build_robot.sh
```
Скрипт: проверяет aarch64 и docker; предупреждает о неполном vendor; докачивает отсутствующие клоны (FTServoLibrary, mpu6500, OrbbecSDK_ROS2, audio_common, vosk_ros + модель Vosk); затем `docker build`. `ros-humble-orbbec-camera` ставится из apt, если доступен для arm64; если нет — илиbbec-нода добирается сборкой из исходников (с предупреждением при неудаче), сообщения — всегда из workspace-клона.

### Запуск
```bash
MODELS_DIR=$HOME/RDS-2P-models docker/run_robot.sh
# rkllm (имена файлов внутри MODELS_DIR):
RKLLM_MODEL=qwen3-vl.rkllm RKNN_ENCODER_MODEL=encoder.rknn \
LAUNCH_OVERRIDE="ros2 launch rkllm_ros rkllm.launch.py llm_model_path:=/models/qwen3-vl.rkllm encoder_model_path:=/models/encoder.rknn" \
docker/run_robot.sh
```
`--privileged --network host --shm-size=4g --group-add audio` — сознательно (разработка): разом открывает `ttyS7`, SocketCAN, NPU (`/dev/rga`, `/dev/dri`, `/dev/mpp_service`), SPI/GPIO дисплея, `/dev/snd`, USB-камеры. Точечные `--device/--cap-add` — закомментированный блок в `run_robot.sh` для будущего харденинга.

### Чек-лист железа в контейнере
```bash
LAUNCH="bash" docker/run_robot.sh
# ros2 topic list / ros2 node list
ros2 topic hz /joint_states            # моторы через /dev/ttyS7 (ftservo в is_sim=false)
ros2 topic pub -r 10 geometry_msgs/msg/Twist '{linear: {x: 0.1}}' /cmd_vel   # ходьба (через inference_node: cmd_vel→ONNX→joint_commands)
# в том же контейнере отдельным запуском:
ros2 launch rds_2p_inference inference_node.launch.py
aplay -l                               # /dev/snd виден
# дисплей-морда:
ros2 launch rds_2p display.launch.py
# голос:
ros2 launch rds_2p voice_system.launch.py
ros2 launch rds_2p voice_system.launch.py stt:=gigaam   # GigaAM (RKNN NPU)
# камера Astra Mini (если orbbec в образе):
ros2 launch rds_2p astra_mini.launch.py
```
По умолчанию стартует `rds_2p_complete.launch.py` (моторы + bridges joints<->motors).

### Wireless PS4 джойстик (Bluetooth)

Подключение — **на хосте** (не в контейнере); контейнеру нужен `/dev/input/js0` (пробрасывается `--privileged`) и — для тачпада на ядрах без HIDP — UDP `127.0.0.1:26760` (DSU-сервер `ds4drv --udp`; `run_robot.sh` идёт с `--network host`). `joy_node`/`teleop_twist_joy` уже в образе. Два сценария по типу ядра:

- **Ядро с рабочим HIDP** (OrangePi 5 Pro и большинство SBC): `ps4_bt_reconnect.sh <MAC>` — сопряжение штатным bluez, ядро само поднимает HID → `/dev/input/js0`.
- **Ядро без HIDP-сокетов** (RepkaPi/Allwinner H6: `socket(AF_BLUETOOTH,HIDP)` → `ESOCKTNOSUPPORT`): kernel-HID не поднимается, его заменяет userspace-демон `ds4drv` (L2CAP + uinput → js0; DSU UDP `--udp` → тачпад). Один раз — `ps4_ds4drv_setup.sh` (ставит PyBluez+ds4drv, патчи, bluez drop-in `-P input` (выключает input-плагин), `AutoEnable=true`, systemd-юнит `docker/host/ds4drv.service` с `--udp`); затем на каждое подключение — `ps4_bt_reconnect.sh <MAC>`.

```bash
# одноразово (только для ядер без HIDP):
sudo ros_packages/scripts/ps4_ds4drv_setup.sh
# каждое подключение (держать PS+Share на надписи «Сканируем»):
sudo ros_packages/scripts/ps4_bt_reconnect.sh 48:18:8D:65:1A:F5
# затем в контейнере:
ros2 launch rds_2p_joystick ps4_joystick.launch.py
```

Оба скрипта идемпотентны и пригодны для вызова из программы: root без интерактива, вывод в `/var/log/ps4_bt_reconnect.log`, коды `0/1/2/3`, `flock`. MAC-список ds4drv живёт в `/etc/default/ds4drv` (`DS4_MACS=...`), скрипт дописывает туда MAC сам.

**Надёжность:** DS4 (`054C:09CC`) после disconnect/ребута сам стабильно не переподключается — известный баг bluez ([#488](https://github.com/bluez/bluez/issues/488): «security block» → «Authentication Failure»). Рабочий ритуал — перепара через `ps4_bt_reconnect.sh` + PS+Share, а не авто-реконнект; config-воркараунды (`FastConnectable`/`JustWorksRepairing`) нестабильны. Подробности — в `ros_packages/src/rds_2p_joystick/README.md`.

## Известные грабли
- `libonnxruntime.so.1`: CMake пакета ставит в install только `libonnxruntime.so` и `.so.1.19.2`, а бинарь линкуется на SONAME `.so.1` — Dockerfile досоздаёт этот симлинк (слои `ln -sf` после colcon). При нативной сборке на хосте это тоже актуально.
- ROS-CLI хоста в WSL может не видеть топики контейнера (DDS multicast через WSL NAT) — отлаживай внутри: `docker exec <ctn> bash -c 'source /opt/rds2p/install/setup.bash; ros2 topic list'`.
- Ходьба = `inference_node` (cmd_vel→ONNX→joint_commands) + twin; один `run_desktop.sh` даёт стоящего и дышащего симом робота.
- `arm64` apt может не иметь `ros-humble-orbbec-camera` — сборка robot это переживает (см. выше).
- `rkllm` хочет большой `/dev/shm` — 4g в `run_robot.sh`, не уменьшать.
- NumPy 2.x и cv_bridge Humble / rknn-toolkit2: пин `numpy<=1.26.4` задан в `ros_packages/constraints.txt` и применяется ко всем pip-установкам (включая внешний клон vosk_ros) — не ослаблять.
- udev-правила ds4drv из `build_for_robot.sh` внутрь образа не переносятся: при `--privileged` hidraw/uinput доступны всем; для точечных прав правила создавать на хосте.
- Хостам робота/desktop ROS2 не нужен; сборочные скрипты хоста (`ros_packages/scripts/build_for_*`) остаются для нативной разработки — docker-путь от них независим.
