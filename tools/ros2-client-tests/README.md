# Native ROS browser acceptance

The default `client` suite checks `API-01`–`API-06`, `EXT-01`, `EXT-02` from the [specification](../../docs/ros2-zenoh-refactoring-spec.md), using the production [ROS browser client](../../experiments/rds-2p_mujoco_wasm/src/ros/README.md). This README also documents `qos`, `motors`, `feedback` and `faults`, followed by the repository-wide sequential wrapper. The initial integration and cleanup descriptions below refer specifically to the default client suite.

## Run

Requirements: Node.js >=22, Docker Engine with Linux containers, Docker Compose v2, and an installed Chromium/Chrome executable. Install locked dependencies from the repository root:

```text
npm --prefix experiments/rds-2p_mujoco_wasm ci
npm --prefix tools/ros2-zenoh-spike ci
node tools/ros2-client-tests/run.mjs --chrome "<chromium-executable>"
```

The runner uses the same pinned native infrastructure and official Remote API archive as stage 1. Its normal mode downloads/checks that archive and builds the existing images if needed. For already built images, `--no-build` skips infrastructure builds; it still bundles the current browser code and runs every assertion. Initial package/image downloads require network access. Proxy configuration follows the [stage 1 instructions](../ros2-zenoh-spike/README.md); local loopback addresses must bypass external proxies.

The SDK runs in a module Worker. The test webpack configuration handles `new Worker(new URL(...))`, asynchronous WASM and the generated worker/vendor assets. All assets are served as static files with the corresponding JS/WASM content type. ROS schema generation precedes browser bundling; generated schemas/manifests are static test-build assets.

Run the lifecycle race tests separately:

```text
node --test tools/ros2-client-tests/lifecycle.test.mjs
```

These nine tests use a controlled transport to force late registrations/results, unfinished declarations, disconnects and local RPC pressure. They also verify reentrant close from a state listener. They verify lifecycle behavior rather than substituting for ROS/network acceptance.

## Real integration

The runner creates an isolated Compose project using the unchanged stage 1 Compose services and a test-only ROS volume override. It selects free loopback HTTP, WebSocket and CDP ports. All ROS test topics are inside `/integration/<RUN_ID>/...`; namespace is nested and remains fixed across reconnect. The test server serves static browser/build artifacts. It never converts or routes ROS data.

1. Generate the baseline schema closure from the installed ROS interfaces in the real ROS container. The baseline excludes `browser_test_interfaces/msg/Envelope`.
2. Start the production client, three String subscriptions and two String publishers through one SDK session. Check 30 ROS-to-browser and 10 browser-to-ROS messages exactly, including UTF-8 and resolved names.
3. Create/close a subscription 100 times, repeat close and publish after a publisher is closed. Check actual Worker resource count returns to five; a later native ROS publication produces no closed-subscription callback.
4. Deliver the same binary payload to two raw subscribers. Transfer/detach the first consumer's buffer through MessageChannel and check both complete byte sequences.
5. Send malformed CDR and force a callback exception alongside a valid subscription. Check isolation and invalid names/types rejected before SDK registration. Fill latest/FIFO queues while a consumer is deliberately blocked; assert one pending latest sample, FIFO capacity 1024, coalescing counters and explicit overflow.
6. Add String-topic/ack bindings after infrastructure startup. Start the native ROS publisher afterward and verify both directions.
7. Compile the new test-only Envelope interface inside the running ROS test container, generate an extended bundle from its installed overlay, and start browser bindings with that static bundle. The message contains Header, nested Vector3, uint64, byte and uint64 arrays. Verify browser-to-ROS acknowledgement preserves all fields and increments an exact uint64 to `18446744073709551615`.
8. Inject a TCP blackhole without sending a close notification. Verify detection within 15 seconds, offline publish rejection, automatic recovery within 15 seconds, unchanged namespace and exactly one restoration per handle. Repeat the real ROS extension exchange. Also cancel an actual unsuccessful SDK connection attempt and close twice.

Server container IDs, image IDs, start times and restart counts are compared before and after extensions and faults. Hashes of production transport/client code, server configuration and test sources are checked unchanged through extension acceptance. Only test ROS compilation and generated output are introduced during the new-type scenario. Restarting the browser client with its newly generated static bundle is the normal new-type deployment operation; the native server processes remain running.

## Reports and cleanup

Artifacts: ignored `build/ros2-client-tests/<RUN_ID>/` with `report.json`, `diagnostics.json`, baseline/extended generated schemas/manifests, real ROS received messages, browser version, source hashes, image/container identities, fault timings and screenshot. The report includes the nine lifecycle test results and all eight required integration gates.

Cleanup closes the production client and Chrome, stops the local test proxy/server, and removes only the runner's isolated Compose project. User images/volumes are retained. The report's final snapshot must have `CLOSED`, zero handles and zero concurrent attempts. The main simulation, motor physics, motor interface definitions and production deployment files are unchanged. Full QoS/history acceptance follows in stage 4; motor and telemetry integration follow in stages 5 and 6.

## Stage 4 QoS and dynamic topics

```text
node tools/ros2-client-tests/run.mjs --suite qos --chrome "<chromium-executable>"
```

This suite uses the deployable [native profile](../../docker/zenoh-native/README.md), with only a ROS image/volume override for test interfaces. It generates browser configuration through the same launch CLI, uses DDS domain 58, and runs the production client/codecs/Worker. `--no-build` reuses previously built test images and the native Remote API image; normal mode prepares both.

Gates: `TOP-01`–`TOP-04`, `QOS-01`–`QOS-04`. New/recreated native publishers, a late native subscriber and raw UInt64 without a browser schema are verified without server restarts. Twenty messages per direction are sent for each of String/reliable, MotorCommands/control, JointState/telemetry and CompressedImage/image. Graph evidence includes all offered/requested DDS endpoint policies. JointState/image samples are transport fixtures; simulation measurements and real JPEG generation are accepted in stage 6.

The suite publishes a transient_local String once before the browser subscribes, then verifies reception before and after an intentional Remote API stop/start. It also verifies that an old volatile MotorCommands is not replayed in either case, while a new command is delivered. Retained data may arrive from DDS durability and the cache query; callback uniqueness across those sources is not guaranteed.

The negative test uses BEST_EFFORT ROS publisher / RELIABLE ROS subscriber. The raw browser observer proves the publication exists, the incompatible native reader receives none, and Humble's compatibility checker reports the reliability reason. The publisher is then explicitly recreated as RELIABLE: compatibility becomes OK and delivery is observed. Test profiles use explicit AUTOMATIC liveliness, avoiding an inconclusive system_default warning.

The file-controlled ROS daemon is test-only and introduces no runtime network service. Commands use atomic replacement with bounded retries for temporary Windows bind-mount file locks. Artifacts go to ignored `build/ros2-qos-tests/<RUN_ID>/`, including resolved Compose config, generated browser config, native graph/QoS, messages, source hashes and cleanup state. The earlier client suite remains available with `--suite client` (default).

## Stage 5 motor physics

Use `--suite motors` for PHY-01–PHY-08 and BASE-01. It starts the real application via its Python static server, builds its production native bundle using installed-interface preflight, and publishes unchanged MotorCommands from actual ROS. Native UI/buttons, motor registry, pending state, ramps and mj_step are exercised. It compares all 12 moving drives, coupled partial groups and reordered batches against frozen pre-integration MuJoCo fixtures. Invalid/unsupported groups, local source isolation, pause/reset, blackhole/rearm and UI connection cancellation are included. The daemon's motor-message operation is test-only; it does not convert production transport traffic.

The reference source/data, tolerances and preparation commands are documented in [motor-tests](../../experiments/rds-2p_mujoco_wasm/tools/motor-tests/README.md). Artifacts are stored under ignored `build/ros2-motor-tests/<RUN_ID>/`. Per-run source hashes cover simulation/controller/UI, frozen references and the installed dependency lock. Existing browser configuration is restored during cleanup. Live camera and telemetry acceptance follow in stage 6.

## Feedback, camera, namespace and local fault acceptance

Run these commands in a host terminal from the repository root. Docker uses Linux containers; ROS runs inside the test container. Install the locked dependencies listed above first.

```text
node tools/ros2-client-tests/run.mjs --suite feedback --chrome "<chromium-executable>"
node tools/ros2-client-tests/run.mjs --suite faults --chrome "<chromium-executable>"
```

Add `--no-build` only when the required test images have already been built from the current inputs. Both commands still generate installed-interface schemas and bundle the current application. Run suites sequentially: the native integration suites use DDS domain 58 and temporarily write the application's ignored browser configuration.

`feedback` checks `FB-01`–`FB-04`, `CAM-01`–`CAM-02`, `NS-01` and `E2E-01`. It compares ROS JointState with qpos/qvel captured for the same publication, checks model time, pause/reset and scheduling, decodes actual camera JPEGs on the ROS host, constrains the network and suspends the ROS consumer, and opens two real application pages with distinct namespaces. Pillow is a test-only pinned wheel with SHA verification; the helper extracts it with Python's standard library, without pip or a production-image dependency.

`faults` checks `REC-01`–`REC-05`, local `E2E-01` and the local portions of `LOAD-01`/`LOAD-02`. It uses actual transport-service restarts, a 30-second packet blackhole, repeated reconnects and application reopen/local transitions. The load scenarios run for 300 seconds with camera disabled and 60 seconds with camera enabled, including the specified warmup. Raw ROS timing data, counters and percentiles are retained. The load browser is visible and active; leave it in the foreground throughout measurement.

Raw machine-readable evidence goes to ignored `build/ros2-feedback-tests/<RUN_ID>/` and `build/ros2-fault-tests/<RUN_ID>/`: `report.json`, `diagnostics.json`, ROS data, JPEGs and available scenario-specific evidence. Functional checks are executed through these runners; their per-run JSON is authoritative. This instruction is not a completion report.

**LAN acceptance is deferred by the user's instruction.** A local PASS does not replace `LAN-01`, the applicable `LAN-02`, or the LAN portions of both load tests. Two containers or two pages on one computer do not represent two physical computers. Complete acceptance remains pending those checks; LAN-02 is N/A only for the documented topology with ROS and ROS2DDS on the same host.

## Sequential local acceptance entry point

To reproduce only the camera load scenario with its full 60-second duration and unchanged thresholds:

```text
node tools/ros2-client-tests/run.mjs --suite faults --camera-only --chrome "<chromium-executable>" --no-build
```

This diagnostic selection reports only `LOAD-02`; it does not replace the complete fault/load suite. Browser stderr, recent CDP evaluations and the latest load sample are retained for failures. The visible benchmark requests a temporary [screen wake lock](https://developer.chrome.com/docs/capabilities/web-apis/wake-lock) and releases it afterwards; OS power settings are not changed.

The repository-level [acceptance wrapper](../ros2-acceptance.mjs) runs the existing suites sequentially and saves a separate JSON summary. It creates a unique baseline output directory and preserves the frozen reference fixtures.

```text
node tools/ros2-acceptance.mjs --chrome "<chromium-executable>"
node tools/ros2-acceptance.mjs --suites schema,client,qos,motors,feedback,faults,delivery,baseline --chrome "<chromium-executable>" --no-build
node tools/ros2-acceptance.mjs --suites feedback,baseline --chrome "<chromium-executable>" --no-build
node tools/ros2-acceptance.mjs --help
```

The default selection is all eight suites. `--no-build` applies to schema and ROS-client suites; `delivery` deliberately verifies a clean build and does not support skipping it. The baseline suite has no Docker-build flag. Delivery uses [the delivery runner](../delivery-tests/run.mjs); schemas use [the independent schema runner](../ros2-schema/tests/run.mjs).

Summary and command logs are saved under ignored `build/ros2-acceptance/<RUN_ID>/`. `localStatus` describes only the selected local suites. A zero exit code means all selected local suites passed; the summary's full acceptance status remains `BLOCKED` while the deferred LAN checks have not been performed. Child reports are linked by their actual paths, including failures. No stage Markdown report is generated.
