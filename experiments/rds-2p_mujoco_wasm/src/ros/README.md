# ROS browser client

The client implements stage 3 of the [refactoring specification](../../../../docs/ros2-zenoh-refactoring-spec.md). The application connects its motor and measurement handlers in later stages. The existing simulation entry point continues to use its previous transport during this staged migration.

## Modules

| Module | Responsibility |
| --- | --- |
| `rosCodecs.js` | Generated schemas, deployment preflight and checked ROS CDR serialization; implemented in stage 2 |
| `rosClient.js` | Expanded ROS names, profiles, handles, connection states, reconnect, generation checks and handler isolation |
| `zenohTransport.js` | Bounded Worker RPC, deadlines, cancellation and independent binary ownership |
| `zenohWorker.js` | One official zenoh-ts SDK session, raw Zenoh operations and bounded subscription delivery |
| `topicBindings.js` | Declarative JS binding lists, named handles and cleanup of a failed binding group |

SDK code is isolated in a module Worker because zenoh-ts 1.10.2 has its own connection retry loop. Terminating a Worker cancels that attempt's SDK timers and sockets. The Worker announces readiness after SDK/WASM initialization; `open` is sent after this handshake. Requests have deadlines. No global SDK/WebSocket patching or vendor modifications are used.

The transport accepts keys, binary payloads and generic delivery options. It has no ROS type list, DOM or MuJoCo dependency. ROS names are resolved once in `rosClient.js`; full `/a/b` maps to Zenoh `a/b`, verified against the unchanged ROS2DDS bridge.

## Initialization and binding

The schema generator must run before the browser build. Deliver its generated bundle and the accepted manifest from the installed ROS environment as build/deployment artifacts. See the [schema workflow](../../../../tools/ros2-schema/README.md). No runtime schema service is required.

```javascript
import { createRosCodecs } from './rosCodecs.js';
import { createRosClient } from './rosClient.js';
import { bindRosTopics } from './topicBindings.js';

const codecs = await createRosCodecs(generatedBundle, { rosManifest: installedRosManifest });
const client = createRosClient({ endpoint, namespace, codecs, onError });
const bindings = await bindRosTopics(client, [
  {
    name: 'input', direction: 'subscribe', topic: 'input',
    type: 'std_msgs/msg/String', profile: 'test_reliable',
    handler: message => consumeText(message.data),
  },
  {
    name: 'output', direction: 'publish', topic: 'output',
    type: 'std_msgs/msg/String', profile: 'test_reliable',
  },
]);
await client.connect();
await bindings.get('output').publish({ data: 'Панда 🐼' });

// During application teardown:
await bindings.close();
await client.close();
```

`endpoint` accepts `ws/host:port`, `wss/host:port`, or ws/wss URL syntax. `namespace` is absolute and immutable for the lifetime of the client. Relative topics resolve below it; absolute topics remain absolute. Only expanded ROS names are accepted: ASCII letter/underscore tokens, followed by letters/digits/underscores, separated by single slashes. Empty names, trailing/repeated slashes, wildcards and unexpanded `~`/`{...}` substitutions are rejected before any SDK registration.

An additional known-type topic is another JS entry and handler. New types additionally require adding their authoritative ROS interface to schema generation and delivering the regenerated browser resources. Schema/preflight failures are explicit. The transport source and server images contain no per-type registration logic.

`bindRosTopics` returns `get(name)` and idempotent `close()`. It validates binding names, direction, ROS names, profiles and handlers before registration, and closes already created handles if later creation fails. Separate binding groups share the same client/session. It introduces no plugin loader or dependency container.

## Direct operations

| Operation | Contract |
| --- | --- |
| `client.connect()` | Starts at most one connection/reconnect loop; resolves after the initial session and registration pass; remains pending through unsuccessful attempts until connection or explicit close |
| `client.subscribe({topic, type, profile, onMessage, onError?, validate?})` | Returns a handle; callback receives `(message, metadata)` after complete CDR decode |
| `client.subscribeRaw({topic, profile, onMessage, onError?})` | Callback receives `(Uint8Array, metadata)`; no schema required |
| `client.publisher({topic, type, profile})` | Returns a publisher handle with `publish(message)` |
| `client.publisherRaw({topic, profile})` | Returns a publisher handle with `publish(Uint8Array)` |
| `handle.snapshot()` | Registration status, last message/error, registration generation and counters |
| `handle.close()` | Idempotent; suppresses new callbacks immediately and releases its SDK resource; an already running callback may finish |
| `client.snapshot()` | Connection state, immutable namespace, session generation, handles and counters |
| `client.diagnostics()` | Adds actual Worker resource/queue counts; requires a connected session |
| `client.onState(callback)` | Registers a state listener; returns an unsubscribe function; read initial state through `snapshot()` |
| `client.close()` | Closes all handles, stops retries/probes and terminates its SDK Worker |

Handles may be created while disconnected; their status is `PENDING` until a session registers them. Await creation while connected to await that registration. Connection state and registration status are separate. Registration states are `PENDING`, `REGISTERING`, `REGISTERED`, `ERROR`, `CLOSED`.

Publication is accepted only with a connected, registered, open handle. Disconnected publication is rejected before encoding/transport dispatch. A successful result `{accepted: true, sessionGeneration}` confirms local SDK acceptance. ROS delivery and application/physics execution require their own consumer-side checks. Publications are never queued for reconnect or automatically replayed.

Typed/raw callback errors, codec errors and synchronous validator failures are isolated and reported through handle/client error callbacks. A validator returns `false` or throws to reject a message; asynchronous validators are rejected. A valid message from another subscription continues processing. Metadata includes full ROS topic, Zenoh key, encoding, source (`live`/`history`), receive time and session/registration generations. `lastMessageAt` records reception, not proof of a current ROS publisher. The SDK session and registration state do not establish publisher presence or DDS QoS compatibility.

## Connection lifecycle

States: `DISCONNECTED`, `CONNECTING`, `CONNECTED`, `RECONNECTING`, `CLOSED`. Defaults: a 3000 ms connection/startup deadline, 2000 ms transport response deadline, 500 ms probe interval. `Session.info()` is the standard request/reply probe, using the existing Remote API; there is no ROS heartbeat topic or extra responder service. This SDK release does not expose a public WebSocket-close notification to the client, so lost connectivity is detected through this bounded probe or failed SDK operations.

After failure, retries wait 0.5, 1, 2, then 5 seconds between attempts; subsequent waits remain 5 seconds. One Worker/open attempt is active at a time. Explicit close cancels even SDK initialization or an unfinished declaration. Default deadlines were verified by a real network blackhole and recovery test.

Each accepted SDK session increments the session generation. Each registration increments the handle generation. Old callbacks, late declarations and results from previous registrations/sessions are ignored or rejected. Every active handle is registered once in a new session. Its namespace stays unchanged. Closing a subscription and creating another at the same topic does not reuse the old callback registration. Local `TRANSPORT_BUSY` pressure on a probe is counted separately and does not mark the SDK connection lost. Reentrant close from a state listener shares the original close completion.

## Queues and ownership

The Worker posts one sample per subscription and waits for an ACK after the application's callback settles. The SDK is used with a callback handler, avoiding its implicit subscriber channel. Worker queues have explicit bounds:

| Profile | Pending queue | Zenoh options |
| --- | --- | --- |
| `control` | FIFO 1024 at transport ingress; one validated motor target state before physics | reliable, block |
| `retained` | Latest one | reliable, block |
| `telemetry`, `image` | Latest one | best effort, drop |
| `test_reliable` | FIFO 1024 | reliable, block |

There is at most one delivered sample being processed per subscription. Latest-mode replacement increments `coalesced`; it is not reported as network loss. FIFO overflow increments `overflows`, reports `QUEUE_OVERFLOW` and drops the incoming sample. Diagnostics report both current and peak queue size. Worker subscription-error notifications are throttled while the previous sample remains in flight.

The generic queue holds transport payloads. Application validation and the motor module's one pending valid command group are separate; motor control and partial-target preservation are integrated at stage 5. Stage 4 verifies the full offered/requested [DDS/QoS/history mapping](../../../../docker/zenoh-native/README.md). Profile options are Zenoh settings plus browser queue policy, not direct DDS configuration. In particular the stock bridge offers a RELIABLE DDS writer to a BEST_EFFORT native reader. `retained` includes the official latest-cache query and is verified before/after reconnect with a single native ROS publication. DDS durability and the cache query can both deliver the saved value; callback uniqueness between them is not guaranteed.

Each subscriber gets a private binary copy before Worker transfer. Transferring one consumer's ArrayBuffer leaves other subscribers' bytes intact. Publishing also transfers a private copy, preserving the caller's buffer. Typed subscription limits come from the codec; raw subscriptions do not inherit those typed limits. Generic resource limits: 128 active handles, 32 state listeners, 128 in-flight transport RPC requests. Excess operations return an explicit resource/busy error rather than entering an unbounded queue.

The global ordering of different subscriptions is unspecified. Within a subscription callbacks are processed sequentially; coalescing intentionally replaces pending transport samples. Error callbacks and state listeners must return promptly. The client catches their synchronous exceptions and counts them.

## Verification

[Stage 3 test harness](../../../../tools/ros2-client-tests/README.md) runs the production modules in a real Chrome Worker, through the native ROS2DDS/Remote API path, with actual ROS nodes. It also contains deterministic lifecycle race tests for late results, cancellation and generation isolation. No simulation motor/geometry file is changed by this stage.
