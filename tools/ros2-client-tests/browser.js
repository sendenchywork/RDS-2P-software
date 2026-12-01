import { createRosCodecs } from '../../experiments/rds-2p_mujoco_wasm/src/ros/rosCodecs.js';
import { createRosClient } from '../../experiments/rds-2p_mujoco_wasm/src/ros/rosClient.js';
import { bindRosTopics } from '../../experiments/rds-2p_mujoco_wasm/src/ros/topicBindings.js';
import { baseBindings, stringExtension, typeExtension } from './bindings.js';
import './qos-browser.js';

const assert = (condition, message) => { if (!condition) throw new Error(message); };
const pause = ms => new Promise(resolve => setTimeout(resolve, ms));
async function poll(predicate, timeout = 20000) { const end = performance.now() + timeout; while (!await predicate()) { assert(performance.now() < end, 'Browser condition timed out'); await pause(25); } }
async function rejects(code, action) {
  try { await action(); } catch (error) { assert(error.code === code, `Expected ${code}, got ${error.code}: ${error.message}`); return error.code; }
  throw new Error(`Expected ${code}; operation succeeded`);
}
async function json(name) { const result = await fetch('/fixtures/' + name); assert(result.ok, `Cannot read ${name}`); return result.json(); }
const state = { received: [[], [], []], errors: [], states: [], cycleCallbacks: 0, stringExtension: [], typeExtension: [] };
let client, codecs, base, extension, configuration;
function create(codecs) {
  const instance = createRosClient({ endpoint: configuration.endpoint, namespace: configuration.namespace, codecs,
    onError(error, detail) { state.errors.push({ code: error.code, message: error.message, ...detail }); assert(state.errors.length < 100, 'Unbounded test errors'); } });
  instance.onState(snapshot => { state.states.push({ state: snapshot.state, generation: snapshot.generation, at: performance.now() }); });
  return instance;
}
window.clientTest = {
  state,
  snapshot: () => client.snapshot(),
  diagnostics: () => client.diagnostics(),
  async init(config) {
    configuration = config;
    const bundle = await json('base/schemas.json');
    codecs = await createRosCodecs(bundle, { rosManifest: await json('base/manifest.json') });
    assert(!codecs.has('browser_test_interfaces/msg/Envelope'), 'Extension type unexpectedly present in baseline');
    client = create(codecs);
    base = await bindRosTopics(client, baseBindings(config.namespace, state));
    await rejects('NOT_CONNECTED', () => base.get('output0').publish({ data: 'must-not-be-queued' }));
    await client.connect();
    return client.diagnostics();
  },
  async publishBase() {
    for (let i = 0; i < 5; i++) {
      for (let j = 0; j < 2; j++) await base.get('output' + j).publish({ data: `browser:${j}:${i}:Панда 🐼` });
      await pause(25);
    }
  },
  async cycle() {
    const before = await client.diagnostics();
    for (let i = 0; i < 100; i++) {
      const handle = await client.subscribe({ topic: 'cycle', type: 'std_msgs/msg/String', onMessage: () => state.cycleCallbacks++ });
      await handle.close(); await handle.close();
    }
    const pub = await client.publisher({ topic: 'closed_publisher', type: 'std_msgs/msg/String' });
    await pub.close(); await pub.close();
    await rejects('HANDLE_CLOSED', () => pub.publish({ data: 'closed' }));
    const after = await client.diagnostics();
    assert(after.transport.resources === before.transport.resources && after.transport.resources === 5, 'Worker resources leaked');
    assert(after.activeSubscriptions === 3 && after.activePublishers === 2, 'Client resources leaked');
    assert(after.metrics.sessionsOpened === 1, 'Multiple SDK sessions');
    return { iterations: 100, before: before.transport.resources, after: after.transport.resources };
  },
  async binaryFanout() {
    let detached = false, first, second;
    const a = await client.subscribeRaw({ topic: 'binary_fanout', onMessage: async bytes => {
      const channel = new MessageChannel();
      const transferred = new Promise(resolve => { channel.port2.onmessage = event => resolve(Array.from(new Uint8Array(event.data))); });
      channel.port1.postMessage(bytes.buffer, [bytes.buffer]);
      detached = bytes.byteLength === 0;
      first = await transferred;
      channel.port1.close(); channel.port2.close();
    } });
    const b = await client.subscribeRaw({ topic: 'binary_fanout', onMessage: bytes => { second = Array.from(bytes); } });
    const pub = await client.publisherRaw({ topic: 'binary_fanout' });
    const expected = [0, 1, 127, 128, 254, 255];
    try {
      await pub.publish(new Uint8Array(expected));
      await poll(() => first && second);
      assert(detached && JSON.stringify(first) === JSON.stringify(expected) && JSON.stringify(second) === JSON.stringify(expected), 'Binary ownership failure');
      return { detachedFirstBuffer: detached, first, second };
    } finally { await Promise.all([a.close(), b.close(), pub.close()]); }
  },
  async errorsAndNames() {
    const before = client.snapshot();
    for (const topic of ['', '/', 'a//b', 'a/', '1bad', 'a/*', '~private', 'with space', 'a/{id}']) {
      await rejects('INVALID_ROS_NAME', () => client.subscribe({ topic, type: 'std_msgs/msg/String', onMessage() {} }));
    }
    await rejects('MISSING_SCHEMA', () => client.publisher({ topic: 'unknown_type', type: 'browser_test_interfaces/msg/Envelope' }));
    assert(client.snapshot().metrics.registrationAttempts === before.metrics.registrationAttempts, 'Invalid name/type reached SDK');
    let good = 0, decodedErrors = 0, handlerErrors = 0;
    const bad = await client.subscribe({ topic: 'bad', type: 'std_msgs/msg/String', onMessage() { throw new Error('bad CDR reached callback'); }, onError(error) { if (error.code === 'INVALID_LENGTH') decodedErrors++; } });
    const valid = await client.subscribe({ topic: 'good', type: 'std_msgs/msg/String', onMessage(message) { if (message.data === 'valid') good++; } });
    const throwing = await client.subscribe({ topic: 'throws', type: 'std_msgs/msg/String', onMessage() { throw Object.assign(new Error('Expected handler error'), { code: 'HANDLER_ERROR' }); }, onError(error) { if (error.code === 'HANDLER_ERROR') handlerErrors++; } });
    const pubs = await Promise.all(['bad', 'good', 'throws'].map(topic => client.publisherRaw({ topic })));
    try {
      const forged = new Uint8Array([0, 1, 0, 0, 255, 255, 255, 255]);
      await pubs[0].publish(forged);
      await pubs[2].publish(codecs.encode('std_msgs/msg/String', { data: 'valid' }));
      await pubs[1].publish(codecs.encode('std_msgs/msg/String', { data: 'valid' }));
      await poll(() => good === 1 && decodedErrors === 1 && handlerErrors === 1);
      assert(client.snapshot().state === 'CONNECTED', 'Message error broke connection');
      return { good, decodedErrors, handlerErrors, invalidNamesBeforeSDK: true };
    } finally { await Promise.all([bad, valid, throwing, ...pubs].map(handle => handle.close())); }
  },
  async queues() {
    const results = [];
    for (const [profile, count, capacity] of [['image', 100, 1], ['test_reliable', 1026, 1024]]) {
      let release, started = false, delivered = 0;
      const gate = new Promise(resolve => { release = resolve; });
      const topic = 'queue_' + profile;
      const sub = await client.subscribeRaw({ topic, profile, async onMessage() { if (!started) { started = true; await gate; } delivered++; } });
      const pub = await client.publisherRaw({ topic });
      try {
        for (let i = 0; i < count; i++) await pub.publish(new Uint8Array([i % 256]));
        await poll(async () => (await client.diagnostics()).transport.subscriptions.find(item => item.key.endsWith(topic))?.received === count);
        const queue = (await client.diagnostics()).transport.subscriptions.find(item => item.key.endsWith(topic));
        assert(queue.pending === capacity && queue.peakPending <= capacity && queue.inFlight, 'Unbounded queue');
        if (profile === 'image') assert(queue.coalesced === 98, 'Wrong latest-only coalescing counter');
        else assert(queue.overflows === 1, 'FIFO overflow not diagnosed');
        release();
        await poll(() => delivered === (profile === 'image' ? 2 : 1025));
        results.push({ profile, ...queue, delivered });
      } finally { release(); await Promise.all([sub.close(), pub.close()]); }
    }
    return results;
  },
  async addString() {
    extension = await bindRosTopics(client, stringExtension(() => extension.get('ack'), state.stringExtension));
    return client.snapshot();
  },
  async addType() {
    await extension.close(); await base.close(); await client.close();
    assert(client.snapshot().state === 'CLOSED' && client.snapshot().activeSubscriptions === 0, 'Old client did not close');
    const bundle = await json('extended/schemas.json');
    codecs = await createRosCodecs(bundle, { rosManifest: await json('extended/manifest.json') });
    assert(codecs.has('browser_test_interfaces/msg/Envelope'), 'New type not generated');
    client = create(codecs);
    extension = await bindRosTopics(client, typeExtension(() => extension.get('ack'), state.typeExtension));
    await client.connect();
    return client.diagnostics();
  },
  async offlinePublish() { return rejects('NOT_CONNECTED', () => extension.get('ack').publish({})); },
  async cancelConnect(endpoint) {
    const isolated = createRosClient({ endpoint, namespace: configuration.namespace, codecs });
    const connecting = isolated.connect(); connecting.catch(() => {});
    await pause(400);
    const at = performance.now();
    await isolated.close(); await isolated.close();
    await rejects('CLIENT_CLOSED', () => connecting);
    assert(performance.now() - at < 1000, 'SDK connection attempt was not cancelled promptly');
    return { closeMs: performance.now() - at, snapshot: isolated.snapshot() };
  },
  async close() { await client?.close(); return client?.snapshot(); },
};
