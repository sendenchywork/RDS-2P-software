import test from 'node:test';
import assert from 'node:assert/strict';
import { createRosClient, resolveRosName, rosNameToKey } from '../../experiments/rds-2p_mujoco_wasm/src/ros/rosClient.js';
import { bindRosTopics } from '../../experiments/rds-2p_mujoco_wasm/src/ros/topicBindings.js';

const pause = ms => new Promise(resolve => setTimeout(resolve, ms));
const failure = code => Object.assign(new Error(code), { code });
function deferred() { let resolve, reject; const promise = new Promise((yes, no) => { resolve = yes; reject = no; }); promise.catch(() => {}); return { promise, resolve, reject }; }
async function poll(predicate, timeout = 2500) { const until = Date.now() + timeout; while (!predicate()) { assert(Date.now() < until, 'condition timed out'); await pause(5); } }
const codecs = { has: type => type === 'test/msg/Value', maxBytes: () => 1024,
  encode: (type, value) => new TextEncoder().encode(value.data),
  decode: (type, bytes) => { if (bytes[0] === 255) throw failure('INVALID_LENGTH'); return { data: new TextDecoder().decode(bytes) }; } };
class Hub {
  sessions = []; blockRegistration = false; blackhole = false; busy = false; blockPut = false; putGate = deferred();
  open = async ({ signal }) => {
    const context = { subscriptions: [], publishers: [], closed: false, sent: [] };
    this.sessions.push(context);
    const gates = [];
    const close = async () => { context.closed = true; for (const gate of gates) gate.reject(failure('NOT_CONNECTED')); };
    signal.addEventListener('abort', close, { once: true });
    if (signal.aborted) await close();
    return {
      info: async () => { if (this.busy) throw failure('TRANSPORT_BUSY'); if (this.blackhole || context.closed) throw failure('TRANSPORT_TIMEOUT'); },
      subscribe: async (key, options, callback) => {
        const record = { key, callback, closed: false };
        context.subscriptions.push(record);
        if (this.blockRegistration) { const gate = deferred(); gates.push(gate); await gate.promise; }
        return { close: async () => { record.closed = true; }, history: async () => {} };
      },
      declarePublisher: async key => {
        const record = { key, closed: false };
        context.publishers.push(record);
        return { close: async () => { record.closed = true; }, put: async bytes => {
          context.sent.push({ key, bytes: bytes.slice() });
          if (this.blockPut) await this.putGate.promise;
        } };
      }, close,
    };
  };
  emit(record, text) { return record.callback(typeof text === 'string' ? new TextEncoder().encode(text) : text, { key: record.key }); }
}
function setup(t, hub = new Hub()) {
  const client = createRosClient({ endpoint: 'ws/localhost:10000', namespace: '/sim/nested/robot', codecs,
    openTransport: hub.open, probeIntervalMs: 10 });
  t.after(() => client.close());
  return { client, hub };
}
const subscribe = (client, topic, onMessage = () => {}, extras = {}) => client.subscribe({ topic, type: 'test/msg/Value', onMessage, ...extras });

test('expanded ROS names map once; invalid names never reach the transport', async t => {
  const { client, hub } = setup(t);
  assert.equal(resolveRosName('commands', '/sim/nested/robot'), '/sim/nested/robot/commands');
  assert.equal(resolveRosName('/absolute/a', '/sim/nested/robot'), '/absolute/a');
  assert.equal(rosNameToKey('/sim/nested/robot/commands'), 'sim/nested/robot/commands');
  for (const topic of ['', '/', 'a//b', 'a/', '1bad', 'a/*', '~private', 'with space', 'a/{id}']) await assert.rejects(subscribe(client, topic), { code: 'INVALID_ROS_NAME' });
  assert.equal(hub.sessions.length, 0);
  assert.equal(client.snapshot().activeSubscriptions, 0);
  assert.throws(() => createRosClient({ endpoint: 'http://localhost' }), { code: 'INVALID_ENDPOINT' });
  const urlClient = createRosClient({ endpoint: 'ws://localhost:10000', openTransport: hub.open });
  await urlClient.close();
});
test('offline publication and closed handles fail without queuing; close is idempotent', async t => {
  const { client, hub } = setup(t);
  const pub = await client.publisher({ topic: 'out', type: 'test/msg/Value' });
  await assert.rejects(pub.publish({ data: 'offline' }), { code: 'NOT_CONNECTED' });
  await client.connect();
  await pub.publish({ data: 'accepted' });
  assert.equal(hub.sessions[0].sent.length, 1);
  assert.equal(new TextDecoder().decode(hub.sessions[0].sent[0].bytes), 'accepted');
  await Promise.all([pub.close(), pub.close()]);
  await assert.rejects(pub.publish({ data: 'closed' }), { code: 'HANDLE_CLOSED' });
  await client.close(); await client.close();
  await assert.rejects(subscribe(client, 'new'), { code: 'CLIENT_CLOSED' });
  assert.equal(client.snapshot().activePublishers, 0);
});
test('a failed first registration preserves the original connection waiter across reconnect', { timeout: 5000 }, async t => {
  const { client, hub } = setup(t);
  hub.blockRegistration = true;
  await subscribe(client, 'in');
  const connected = client.connect();
  await poll(() => hub.sessions[0]?.subscriptions.length === 1);
  hub.blackhole = true;
  await poll(() => client.snapshot().state === 'RECONNECTING');
  hub.blackhole = false; hub.blockRegistration = false;
  await connected;
  assert.equal(client.snapshot().generation, 2);
  assert.equal(client.snapshot().registered, 1);
  assert.equal(client.snapshot().metrics.maxConcurrentAttempts, 1);
});
test('session and handle generations suppress stale callbacks and restore each active handle once', { timeout: 5000 }, async t => {
  const { client, hub } = setup(t);
  const received = [];
  const sub = await subscribe(client, 'in', message => received.push(message.data));
  const raw = await client.subscribeRaw({ topic: 'raw', onMessage: () => {} });
  const pub = await client.publisher({ topic: 'out', type: 'test/msg/Value' });
  await client.connect();
  const old = hub.sessions[0].subscriptions[0];
  await hub.emit(old, 'first');
  hub.blackhole = true; await poll(() => client.snapshot().state === 'RECONNECTING');
  await assert.rejects(pub.publish({ data: 'offline' }), { code: 'NOT_CONNECTED' });
  hub.blackhole = false; await client.connect();
  const second = hub.sessions[1];
  assert.equal(second.subscriptions.length, 2); assert.equal(second.publishers.length, 1);
  await hub.emit(old, 'stale session');
  await hub.emit(second.subscriptions[0], 'second');
  await sub.close(); await sub.close();
  const replacement = await subscribe(client, 'in', message => received.push(message.data));
  await hub.emit(second.subscriptions[0], 'stale registration');
  await hub.emit(second.subscriptions.at(-1), 'replacement');
  assert.deepEqual(received, ['first', 'second', 'replacement']);
  assert.equal(raw.snapshot().metrics.registrations, 2);
  assert.equal(pub.snapshot().metrics.registrations, 2);
  await replacement.close();
});
test('client close cancels an unfinished SDK declaration and prevents late callbacks', { timeout: 2000 }, async t => {
  const { client, hub } = setup(t);
  hub.blockRegistration = true;
  let callbacks = 0;
  await subscribe(client, 'in', () => callbacks++);
  const connected = client.connect();
  await poll(() => hub.sessions[0]?.subscriptions.length);
  const before = performance.now();
  await client.close();
  assert(performance.now() - before < 500);
  await assert.rejects(connected, { code: 'CLIENT_CLOSED' });
  await hub.emit(hub.sessions[0].subscriptions[0], 'late');
  assert.equal(callbacks, 0);
  assert.equal(client.snapshot().state, 'CLOSED');
});
test('decode, validation and callback errors are isolated; asynchronous validators are rejected', async t => {
  const { client, hub } = setup(t);
  const errors = [], good = [];
  await subscribe(client, 'bad', () => { throw new Error('handler failed'); }, { onError: e => errors.push(e.code ?? e.message) });
  await subscribe(client, 'good', value => good.push(value.data));
  await subscribe(client, 'validate', () => assert.fail('validator bypassed'), { validate: async () => { throw new Error('async invalid'); }, onError: e => errors.push(e.code) });
  await client.connect();
  const [bad, valid, invalid] = hub.sessions[0].subscriptions;
  await hub.emit(bad, new Uint8Array([255]));
  await hub.emit(bad, 'valid but handler fails');
  await hub.emit(invalid, 'bad validator');
  await hub.emit(valid, 'still alive');
  assert.deepEqual(errors, ['INVALID_LENGTH', 'handler failed', 'INVALID_VALIDATOR']);
  assert.deepEqual(good, ['still alive']);
  assert.equal(client.snapshot().state, 'CONNECTED');
});
test('a late publication result is fenced and is never replayed into a new session', { timeout: 5000 }, async t => {
  const { client, hub } = setup(t);
  const pub = await client.publisher({ topic: 'out', type: 'test/msg/Value' });
  await client.connect();
  hub.blockPut = true;
  const sending = pub.publish({ data: 'old generation' }); sending.catch(() => {});
  await poll(() => hub.sessions[0].sent.length === 1);
  hub.blackhole = true; await poll(() => client.snapshot().state === 'RECONNECTING');
  hub.blackhole = false; await client.connect();
  hub.putGate.resolve();
  await assert.rejects(sending, { code: 'STALE_OPERATION' });
  assert.equal(hub.sessions[1].sent.length, 0);
  hub.blockPut = false;
  await pub.publish({ data: 'new explicit publication' });
  assert.equal(hub.sessions[1].sent.length, 1);
});
test('binding groups prevalidate and roll back partially registered resources', async t => {
  const { client } = setup(t);
  await client.connect();
  await assert.rejects(bindRosTopics(client, [
    { name: 'first', topic: 'first', direction: 'subscribe', type: 'test/msg/Value', handler: () => {} },
    { name: 'second', topic: 'second', direction: 'publish', type: 'missing/msg/Type' },
  ]), { code: 'MISSING_SCHEMA' });
  assert.equal(client.snapshot().activeSubscriptions, 0);
  assert.equal(client.snapshot().registered, 0);
  const group = await bindRosTopics(client, [{ name: 'only', direction: 'publish', topic: 'only', type: 'test/msg/Value' }]);
  await group.get('only').publish({ data: 'bound' });
  await group.close(); await group.close();
  assert.equal(client.snapshot().activePublishers, 0);
});
test('local RPC pressure is not a disconnect; reentrant close uses the same completion', async t => {
  const { client, hub } = setup(t);
  await client.connect();
  hub.busy = true;
  await poll(() => client.snapshot().metrics.probeBusy >= 3);
  assert.equal(client.snapshot().state, 'CONNECTED');
  assert.equal(client.snapshot().generation, 1);
  assert.equal(hub.sessions.length, 1);
  let reentrant;
  client.onState(snapshot => { if (snapshot.state === 'CLOSED') reentrant = client.close(); });
  const closing = client.close();
  assert.equal(closing, reentrant);
  await closing;
});
