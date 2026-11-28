import { resolveRosName, ROS_PROFILES, RosClientError } from './rosClient.js';

/** Bind a declarative JS list to one existing client. No network or serialization logic here. */
export async function bindRosTopics(client, entries) {
  const names = new Set();
  for (const entry of entries) {
    if (!entry.name || names.has(entry.name)) throw new RosClientError('INVALID_BINDING', `Duplicate or missing binding name: ${entry.name}`);
    names.add(entry.name);
    if (!['subscribe', 'publish', 'rawSubscribe', 'rawPublish'].includes(entry.direction)) throw new RosClientError('INVALID_BINDING', `Invalid direction: ${entry.direction}`);
    resolveRosName(entry.topic, client.snapshot().namespace);
    if (!Object.hasOwn(ROS_PROFILES, entry.profile ?? 'test_reliable')) throw new RosClientError('INVALID_PROFILE', String(entry.profile));
    if (entry.direction.endsWith('Subscribe') || entry.direction === 'subscribe') {
      if (typeof entry.handler !== 'function') throw new RosClientError('INVALID_CALLBACK', `Missing handler for ${entry.name}`);
    }
  }
  const handles = new Map();
  try {
    for (const entry of entries) {
      const options = { ...entry, onMessage: entry.handler };
      const method = { subscribe: 'subscribe', publish: 'publisher', rawSubscribe: 'subscribeRaw', rawPublish: 'publisherRaw' }[entry.direction];
      handles.set(entry.name, await client[method](options));
    }
  } catch (failure) { await Promise.all([...handles.values()].map(handle => handle.close())); throw failure; }
  let closing;
  return Object.freeze({
    get(name) {
      if (!handles.has(name)) throw new RosClientError('MISSING_BINDING', `Unknown binding ${name}`);
      return handles.get(name);
    },
    close() { closing ??= Promise.all([...handles.values()].map(handle => handle.close())).then(() => {}); return closing; },
  });
}
