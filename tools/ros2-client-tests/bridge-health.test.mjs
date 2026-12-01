import test from 'node:test';
import assert from 'node:assert/strict';
import { createBridgeHealth } from '../../experiments/rds-2p_mujoco_wasm/src/ros/bridgeHealth.js';

function mock() {
  let state = 'CONNECTED', listener, watch, closed = 0;
  const client = { snapshot: () => ({ state }), onState(callback) { listener = callback; return () => { listener = null; }; },
    async watchLiveliness(options) { watch = options; return { async close() { closed++; } }; } };
  return { client, get watch() { return watch; }, get closed() { return closed; },
    state(value) { state = value; listener?.({ state }); },
    token(kind, key = '@/bridge/@ros2_lv') { return watch.onMessage(new Uint8Array(), { kind, key }); } };
}

test('stock bridge tokens expose availability; removal and reconnect invalidate it', async () => {
  const peer = mock(); const changes = [];
  const health = await createBridgeHealth(peer.client, { onChange: value => changes.push(value) });
  assert.equal(peer.watch.key, '@/*/@ros2_lv'); assert.equal(peer.watch.history, true);
  assert(!health.snapshot().available);
  peer.token('put'); assert(health.snapshot().available);
  peer.token('delete'); assert(!health.snapshot().available);
  peer.token('put'); peer.state('RECONNECTING'); assert(!health.snapshot().available); assert.equal(health.snapshot().tokens.length, 0);
  peer.state('CONNECTED'); assert(!health.snapshot().available);
  peer.token('put', '@/new_bridge/@ros2_lv'); assert(health.snapshot().available);
  await health.waitAvailable(1);
  await health.close(); await health.close(); assert.equal(peer.closed, 1);
  const count = changes.length; peer.token('put'); assert.equal(changes.length, count); assert(!health.snapshot().available);
});

test('closed monitor cancels wait; token overflow and registration errors remain explicit', async () => {
  const peer = mock(); const health = await createBridgeHealth(peer.client);
  for (let i = 0; i < 128; i++) peer.token('put', `@/bridge${i}/@ros2_lv`);
  assert.throws(() => peer.token('put', '@/overflow/@ros2_lv'), /limit/);
  await health.close(); await assert.rejects(health.waitAvailable(1), /unavailable/);
  const broken = mock(); broken.client.watchLiveliness = async () => { throw new Error('registration refused'); };
  await assert.rejects(createBridgeHealth(broken.client), /registration refused/);
});
