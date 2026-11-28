# Stage 3 client acceptance

Checks `API-01`–`API-06`, `EXT-01`, `EXT-02` from the [specification](../../docs/ros2-zenoh-refactoring-spec.md). Uses the production [ROS browser client](../../experiments/rds-2p_mujoco_wasm/src/ros/README.md).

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
