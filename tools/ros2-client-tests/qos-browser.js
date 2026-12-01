import { createRosCodecs } from '../../experiments/rds-2p_mujoco_wasm/src/ros/rosCodecs.js';
import { createRosClient } from '../../experiments/rds-2p_mujoco_wasm/src/ros/rosClient.js';

const state = { received: {}, errors: [], states: [] };
const handles = new Map();
function serial(value) {
  if (typeof value === 'bigint') return value.toString();
  if (ArrayBuffer.isView(value) || Array.isArray(value)) return Array.from(value, serial);
  if (value && typeof value === 'object') return Object.fromEntries(Object.entries(value).map(([key, item]) => [key, serial(item)]));
  return value;
}
let client, codecs;
async function json(name) { const result = await fetch('/fixtures/base/' + name); if (!result.ok) throw new Error(name); return result.json(); }
window.qosTest = {
  state,
  async init(config) {
    codecs = await createRosCodecs(await json('schemas.json'), { rosManifest: await json('manifest.json') });
    client = createRosClient({ ...config, codecs, onError(error, detail) { state.errors.push(detail); if (state.errors.length > 100) throw new Error('Test error buffer full'); } });
    client.onState(snapshot => state.states.push({ state: snapshot.state, generation: snapshot.generation }));
    await client.connect();
    return client.snapshot();
  },
  async subscribe(name, topic, type, profile, raw = false) {
    state.received[name] = [];
    const options = { topic, type, profile, onMessage(message, metadata) {
      if (state.received[name].length >= 2048) throw new Error('Test receive buffer full');
      state.received[name].push({ message: serial(message), metadata });
    } };
    const handle = await client[raw ? 'subscribeRaw' : 'subscribe'](options);
    handles.set(name, handle);
    return handle.snapshot();
  },
  async publisher(name, topic, type, profile) {
    const handle = await client.publisher({ topic, type, profile }); handles.set(name, handle); return handle.snapshot();
  },
  async publish(name, message) { return handles.get(name).publish(message); },
  clear(name) { state.received[name].length = 0; },
  hasSchema: type => codecs.has(type),
  async missing(type) {
    try { await client.subscribe({ topic: 'missing', type, onMessage() {} }); }
    catch (error) { return error.code; }
    throw new Error('Missing schema was accepted');
  },
  snapshot: () => client.snapshot(),
  diagnostics: () => client.diagnostics(),
  async close() { await client?.close(); return client?.snapshot(); },
};
