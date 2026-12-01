import { openZenohTransport } from './zenohTransport.js';

export class RosClientError extends Error {
  constructor(code, message, cause) { super(message, { cause }); this.name = 'RosClientError'; this.code = code; }
}
const error = (code, message, cause) => new RosClientError(code, message, cause);
const NAME = /^(?:[A-Za-z_][A-Za-z0-9_]*)(?:\/[A-Za-z_][A-Za-z0-9_]*)*$/;
export function validateNamespace(namespace) {
  if (namespace !== '/' && (typeof namespace !== 'string' || !namespace.startsWith('/') || !NAME.test(namespace.slice(1)))) throw error('INVALID_ROS_NAME', `Invalid absolute namespace: ${namespace}`);
  return namespace;
}
export function resolveRosName(topic, namespace = '/') {
  validateNamespace(namespace);
  if (typeof topic !== 'string' || !NAME.test(topic.startsWith('/') ? topic.slice(1) : topic)) throw error('INVALID_ROS_NAME', `Invalid expanded ROS topic name: ${topic}`);
  return topic.startsWith('/') ? topic : `${namespace === '/' ? '' : namespace}/${topic}`;
}
export function rosNameToKey(fullName) {
  if (!fullName?.startsWith('/')) throw error('INVALID_ROS_NAME', `Expected absolute ROS topic: ${fullName}`);
  return resolveRosName(fullName).slice(1);
}

// These select Zenoh delivery and bounded browser queues. DDS QoS is verified separately in stage 4.
export const ROS_PROFILES = Object.freeze({
  control: Object.freeze({ reliability: 'reliable', congestionControl: 'block', mode: 'fifo', capacity: 1024 }),
  telemetry: Object.freeze({ reliability: 'best_effort', congestionControl: 'drop', mode: 'latest', capacity: 1 }),
  image: Object.freeze({ reliability: 'best_effort', congestionControl: 'drop', mode: 'latest', capacity: 1 }),
  retained: Object.freeze({ reliability: 'reliable', congestionControl: 'block', mode: 'latest', capacity: 1, history: true }),
  test_reliable: Object.freeze({ reliability: 'reliable', congestionControl: 'block', mode: 'fifo', capacity: 1024 }),
});
function deferred() {
  let resolve, reject;
  const promise = new Promise((yes, no) => { resolve = yes; reject = no; });
  promise.catch(() => {});
  const result = { promise, settled: false,
    resolve(value) { result.settled = true; resolve(value); },
    reject(failure) { result.settled = true; reject(failure); } };
  return result;
}
function sleep(milliseconds, signal) {
  return new Promise(resolve => {
    const finish = () => { clearTimeout(timer); signal?.removeEventListener('abort', finish); resolve(); };
    const timer = setTimeout(finish, milliseconds);
    signal?.addEventListener('abort', finish, { once: true });
    if (signal?.aborted) finish();
  });
}

/** Generic ROS pub/sub client. The only default dependency on Zenoh is the byte transport factory. */
export function createRosClient({ endpoint, namespace = '/', codecs, onError,
  openTransport = openZenohTransport, probeIntervalMs = 500, responseTimeoutMs = 2000,
  connectTimeoutMs = 3000 } = {}) {
  if (typeof endpoint !== 'string' || !/^(?:ws|wss)(?::\/\/|\/)[^\s]+$/.test(endpoint)) throw error('INVALID_ENDPOINT', 'Expected a ws/wss Remote API locator');
  validateNamespace(namespace);
  for (const [name, value] of Object.entries({ probeIntervalMs, responseTimeoutMs, connectTimeoutMs })) {
    if (!Number.isFinite(value) || value < 1 || value > 5000) throw error('INVALID_CONFIGURATION', `${name} must be 1..5000 ms`);
  }
  const handles = new Set(), listeners = new Set(), stop = new AbortController();
  const metrics = { sessionsOpened: 0, sessionsClosed: 0, connectAttempts: 0, concurrentAttempts: 0,
    maxConcurrentAttempts: 0, registrationAttempts: 0, staleEvents: 0, listenerErrors: 0, probeBusy: 0 };
  let state = 'DISCONNECTED', generation = 0, current, attempt, loop, closing, readiness, lastError = null;
  const valid = (context, handle, token) => state === 'CONNECTED' && current === context && context?.alive &&
    (!handle || (!handle.closed && handle.generation === token));
  function notify() {
    for (const listener of listeners) { try { listener(snapshot()); } catch { metrics.listenerErrors++; } }
  }
  function transition(next) { if (state !== next) { state = next; notify(); } }
  function report(failure, handle, phase) {
    const detail = { code: failure.code ?? 'CLIENT_ERROR', message: failure.message ?? String(failure),
      topic: handle?.topic ?? null, phase, at: Date.now() };
    lastError = detail;
    if (handle) handle.lastError = detail;
    for (const callback of [handle?.onError, onError]) {
      try { callback?.(failure, detail); } catch { metrics.listenerErrors++; }
    }
  }
  function snapshot() {
    const active = [...handles];
    return { state, namespace, generation, lastError: lastError && { ...lastError },
      activeSubscriptions: active.filter(handle => handle.kind !== 'publisher').length,
      activePublishers: active.filter(handle => handle.kind === 'publisher').length,
      registered: active.filter(handle => handle.status === 'REGISTERED').length,
      metrics: { ...metrics }, handles: active.map(handleSnapshot) };
  }
  function handleSnapshot(handle) {
    return { topic: handle.topic, key: handle.key, type: handle.type, raw: handle.raw,
      profile: handle.profile, kind: handle.kind, status: handle.status, closed: handle.closed,
      registrationGeneration: handle.generation, lastMessageAt: handle.lastMessageAt,
      lastError: handle.lastError && { ...handle.lastError }, metrics: { ...handle.metrics } };
  }
  function lose(context, failure) {
    if (current !== context || !context.alive || state === 'CLOSED') return;
    context.alive = false;
    current = undefined;
    for (const handle of handles) {
      handle.generation++;
      handle.resource = undefined;
      handle.status = 'PENDING';
    }
    report(failure, undefined, 'connection');
    if (!readiness || readiness.settled) readiness = deferred();
    transition('RECONNECTING');
    context.abort.abort(); // Also destroys pending SDK retries, sockets and publications.
  }
  async function monitor(context) {
    while (valid(context)) {
      await sleep(probeIntervalMs, context.abort.signal);
      if (!valid(context)) break;
      try { await context.transport.info(); }
      catch (failure) {
        if (failure.code === 'TRANSPORT_BUSY') metrics.probeBusy++;
        else lose(context, failure);
      }
    }
  }
  async function receive(handle, context, token, bytes, metadata, stats) {
    if (!valid(context, handle, token)) { metrics.staleEvents++; return; }
    if (stats) Object.assign(handle.metrics, stats);
    handle.lastMessageAt = Date.now();
    const details = Object.freeze({ ...metadata, topic: handle.topic,
      sessionGeneration: context.generation, registrationGeneration: token });
    let message;
    try {
      message = handle.raw ? bytes : codecs.decode(handle.type, bytes);
      handle.metrics.decoded++;
    } catch (failure) { handle.metrics.decodeErrors++; report(failure, handle, 'decode'); return; }
    if (handle.validate) {
      try {
        const accepted = handle.validate(message, details);
        if (accepted && typeof accepted.then === 'function') {
          Promise.resolve(accepted).catch(() => {});
          throw error('INVALID_VALIDATOR', 'Message validation must be synchronous');
        }
        if (accepted === false) throw error('MESSAGE_REJECTED', 'Application validator rejected message');
      } catch (failure) { handle.metrics.rejected++; report(failure, handle, 'validation'); return; }
    }
    if (!valid(context, handle, token)) { metrics.staleEvents++; return; }
    try {
      await handle.onMessage(message, details);
      if (valid(context, handle, token)) handle.metrics.delivered++; else metrics.staleEvents++;
    }
    catch (failure) { if (valid(context, handle, token)) { handle.metrics.callbackErrors++; report(failure, handle, 'callback'); } }
  }
  async function register(handle, context) {
    if (!valid(context) || handle.closed) return;
    if (handle.registration?.context === context) return handle.registration.promise;
    const token = ++handle.generation;
    const registration = { context };
    handle.registration = registration;
    handle.status = 'REGISTERING';
    metrics.registrationAttempts++;
    registration.promise = (async () => {
      let resource;
      try {
        if (handle.kind !== 'publisher') resource = await context.transport.subscribe(handle.key,
          { ...ROS_PROFILES[handle.profile], history: handle.history, maxPayloadBytes: handle.raw ? Infinity : codecs.maxBytes(handle.type) },
          (bytes, metadata, stats) => receive(handle, context, token, bytes, metadata, stats),
          (failure, stats) => { if (valid(context, handle, token)) { if (stats) Object.assign(handle.metrics, stats); report(failure, handle, 'subscription'); } }, handle.kind === 'liveliness' ? 'liveliness' : 'subscribe');
        else resource = await context.transport.declarePublisher(handle.key, ROS_PROFILES[handle.profile]);
        if (!valid(context, handle, token)) { await resource.close().catch(() => {}); return; }
        handle.resource = resource;
        handle.status = 'REGISTERED';
        handle.metrics.registrations++;
        if (ROS_PROFILES[handle.profile].history && handle.kind === 'subscribe') {
          resource.history().catch(failure => { if (valid(context, handle, token)) report(failure, handle, 'history'); });
        }
      } catch (failure) {
        if (valid(context, handle, token)) {
          handle.status = 'ERROR';
          report(failure, handle, 'registration');
          if (failure.code !== 'TRANSPORT_BUSY') lose(context, failure);
          throw failure;
        }
      }
    })();
    return registration.promise;
  }
  async function run() {
    let retry = 0;
    while (state !== 'CLOSED') {
      const context = { abort: new AbortController(), alive: true };
      attempt = context;
      transition(generation ? 'RECONNECTING' : 'CONNECTING');
      try {
        metrics.connectAttempts++; metrics.concurrentAttempts++;
        metrics.maxConcurrentAttempts = Math.max(metrics.maxConcurrentAttempts, metrics.concurrentAttempts);
        try {
          context.transport = await openTransport({ endpoint, signal: context.abort.signal,
            responseTimeoutMs, connectTimeoutMs, onDisconnect: failure => lose(context, failure) });
        } finally { metrics.concurrentAttempts--; }
        if (state === 'CLOSED') { await context.transport.close(); break; }
        context.generation = ++generation;
        current = context;
        metrics.sessionsOpened++;
        retry = 0;
        transition('CONNECTED');
        const monitoring = monitor(context);
        await Promise.allSettled([...handles].map(handle => register(handle, context)));
        if (valid(context)) readiness?.resolve(api);
        await monitoring;
      } catch (failure) {
        if (state !== 'CLOSED') {
          report(failure, undefined, 'connect');
          transition(generation ? 'RECONNECTING' : 'CONNECTING');
        }
      } finally {
        context.alive = false;
        if (context.transport) { await context.transport.close().catch(() => {}); metrics.sessionsClosed++; }
        context.abort.abort();
        if (current === context) current = undefined;
        if (attempt === context) attempt = undefined;
      }
      if (state !== 'CLOSED') await sleep([500, 1000, 2000, 5000][Math.min(retry++, 3)], stop.signal);
    }
  }
  async function makeHandle(kind, options) {
    if (state === 'CLOSED') throw error('CLIENT_CLOSED', 'Client is closed');
    const liveliness = kind === 'liveliness';
    if (liveliness && (typeof options.key !== 'string' || !options.key || options.key.length > 1024)) throw error('INVALID_KEY', 'Expected a bounded liveliness key expression');
    const topic = liveliness ? options.key : resolveRosName(options.topic, namespace);
    const raw = options.raw === true, profile = options.profile ?? 'test_reliable';
    if (!Object.hasOwn(ROS_PROFILES, profile)) throw error('INVALID_PROFILE', `Unknown profile ${profile}`);
    if (!raw && (!codecs || !codecs.has(options.type))) throw error('MISSING_SCHEMA', `No generated schema for ${options.type}`);
    if (kind !== 'publisher' && typeof options.onMessage !== 'function') throw error('INVALID_CALLBACK', 'Subscription requires onMessage');
    if (options.validate !== undefined && typeof options.validate !== 'function') throw error('INVALID_VALIDATOR', 'validate must be a synchronous function');
    if (handles.size >= 128) throw error('RESOURCE_LIMIT', 'At most 128 active handles per client');
    const handle = { kind, topic, key: liveliness ? topic : rosNameToKey(topic), raw, type: raw ? null : options.type, history: options.history,
      profile, onMessage: options.onMessage, onError: options.onError, validate: options.validate,
      closed: false, generation: 0, status: 'PENDING', lastMessageAt: null, lastError: null,
      metrics: { received: 0, decoded: 0, delivered: 0, decodeErrors: 0, rejected: 0, callbackErrors: 0,
        coalesced: 0, overflows: 0, pending: 0, registrations: 0, published: 0 } };
    handles.add(handle);
    let closePromise;
    const close = () => {
      if (!closePromise) {
        handle.closed = true; handle.generation++; handle.status = 'CLOSED'; handles.delete(handle);
        const resource = handle.resource;
        handle.resource = undefined;
        closePromise = (async () => {
          if (resource && state !== 'CLOSED') await resource.close().catch(failure => report(failure, handle, 'close'));
          await handle.registration?.promise.catch(() => {});
        })();
      }
      return closePromise;
    };
    handle.close = close;
    const publicHandle = { close, snapshot: () => handleSnapshot(handle) };
    if (kind === 'publisher') publicHandle.publish = async message => {
      if (handle.closed) throw error('HANDLE_CLOSED', 'Publisher is closed');
      if (state === 'CLOSED') throw error('CLIENT_CLOSED', 'Client is closed');
      if (!valid(current) || handle.status !== 'REGISTERED' || !handle.resource) throw error('NOT_CONNECTED', 'Publisher has no connected registration');
      const context = current, token = handle.generation, resource = handle.resource;
      let bytes;
      if (raw) {
        if (!(message instanceof Uint8Array)) throw error('INVALID_VALUE', 'Raw publish requires Uint8Array');
        bytes = message;
      } else bytes = codecs.encode(handle.type, message);
      try { await resource.put(bytes); }
      catch (failure) { if (valid(context, handle, token) && failure.code !== 'TRANSPORT_BUSY') lose(context, failure); throw failure; }
      if (!valid(context, handle, token)) throw error('STALE_OPERATION', 'Publication completed after its registration closed');
      handle.metrics.published++;
      return { accepted: true, sessionGeneration: context.generation };
    };
    try { if (current) await register(handle, current); }
    catch (failure) { await close(); throw failure; }
    return Object.freeze(publicHandle);
  }
  const api = Object.freeze({
    connect() {
      if (state === 'CLOSED') return Promise.reject(error('CLIENT_CLOSED', 'Client is closed'));
      if (state === 'CONNECTED') return Promise.resolve(api);
      readiness ??= deferred();
      if (!loop) loop = run().catch(failure => { report(failure, undefined, 'client'); readiness.reject(failure); });
      return readiness.promise;
    },
    subscribe: options => makeHandle('subscribe', options),
    subscribeRaw: options => makeHandle('subscribe', { ...options, raw: true }),
    watchLiveliness: options => makeHandle('liveliness', { ...options, raw: true, profile: 'test_reliable' }),
    publisher: options => makeHandle('publisher', options),
    publisherRaw: options => makeHandle('publisher', { ...options, raw: true }),
    snapshot,
    async diagnostics() {
      const context = current;
      if (!valid(context)) throw error('NOT_CONNECTED', 'Diagnostics require a connected session');
      const transport = await context.transport.diagnostics();
      if (!valid(context)) throw error('STALE_OPERATION', 'Diagnostics belong to an old session');
      return { ...snapshot(), transport };
    },
    onState(callback) {
      if (state === 'CLOSED') throw error('CLIENT_CLOSED', 'Client is closed');
      if (typeof callback !== 'function') throw error('INVALID_CALLBACK', 'State listener must be a function');
      if (listeners.size >= 32) throw error('RESOURCE_LIMIT', 'At most 32 state listeners');
      listeners.add(callback);
      return () => listeners.delete(callback);
    },
    close() {
      if (!closing) {
        const completion = deferred();
        closing = completion.promise; // State listeners may reenter close() during transition.
        transition('CLOSED'); stop.abort(); readiness?.reject(error('CLIENT_CLOSED', 'Client closed before connection completed'));
        attempt?.abort.abort();
        (async () => {
          await Promise.all([...handles].map(handle => handle.close()));
          if (attempt?.transport) await attempt.transport.close().catch(() => {});
          attempt?.abort.abort();
          await loop;
          listeners.clear();
        })().then(completion.resolve, completion.reject);
      }
      return closing;
    },
  });
  return api;
}
