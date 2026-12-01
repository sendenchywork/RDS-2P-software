import { Config, Session, Sample, QueryTarget, ConsolidationMode, ReplyKeyExpr,
  CongestionControl, Reliability, SampleKind } from '@eclipse-zenoh/zenoh-ts';
import { Duration } from 'typed-duration';

// SDK-only worker. ROS names, schemas and application handlers live outside this module.
let session;
const resources = new Map();
const text = error => error?.message ?? String(error);
function failure(code, message) { throw Object.assign(new Error(message), { code }); }
function qos(options) {
  return { reliability: options.reliability === 'best_effort' ? Reliability.BEST_EFFORT : Reliability.RELIABLE,
    congestionControl: options.congestionControl === 'block' ? CongestionControl.BLOCK : CongestionControl.DROP,
    express: options.express ?? false };
}
function stats(record) { return { received: record.received, coalesced: record.coalesced, overflows: record.overflows, pending: record.queue.length }; }
function report(record, code, message) {
  if (record.reported || record.closed) return;
  record.reported = true;
  self.postMessage({ event: 'subscriptionError', resource: record.id, error: { code, message }, stats: stats(record) });
}
function pump(record) {
  if (record.closed || record.inFlight || !record.queue.length) return;
  record.inFlight = true;
  const sample = record.queue.shift();
  self.postMessage({ event: 'sample', resource: record.id, ...sample, stats: stats(record) }, [sample.bytes.buffer]);
}
function enqueue(record, sample, source = 'live') {
  if (record.closed || (record.kind !== 'liveliness' && sample.kind() !== SampleKind.PUT)) return;
  record.received++;
  const payload = sample.payload().toBytes();
  if (payload.byteLength > record.options.maxPayloadBytes) {
    report(record, 'MESSAGE_LIMIT', `Payload exceeds ${record.options.maxPayloadBytes} bytes`);
    return;
  }
  if (record.queue.length >= record.options.capacity) {
    if (record.options.mode === 'latest') { record.queue.length = 0; record.coalesced++; }
    else { record.overflows++; report(record, 'QUEUE_OVERFLOW', 'Subscription FIFO capacity exceeded'); return; }
  }
  // Transfer a private copy: neither SDK storage nor another consumer loses its buffer.
  record.queue.push({ bytes: payload.slice(), metadata: { key: sample.keyexpr().toString(),
    encoding: sample.encoding().toString(), kind: sample.kind() === SampleKind.PUT ? 'put' : 'delete', source, receivedAt: Date.now(),
    timestamp: sample.timestamp()?.toString() ?? null } });
  record.peakPending = Math.max(record.peakPending, record.queue.length);
  pump(record);
}
async function release(id) {
  const record = resources.get(id);
  if (!record) return;
  record.closed = true; record.queue.length = 0;
  resources.delete(id);
  await record.declaration?.catch(() => {});
  await record.handle?.undeclare();
}
async function execute(operation, args) {
  if (operation === 'open') {
    if (session) failure('ALREADY_CONNECTED', 'Worker already owns a session');
    session = await Session.open(new Config(args.endpoint, args.responseTimeoutMs));
    await session.info();
    return;
  }
  if (!session) failure('NOT_CONNECTED', 'No SDK session');
  if (operation === 'info') { await session.info(); return; }
  if (operation === 'diagnostics') return { sdkSessions: 1, resources: resources.size,
    subscriptions: [...resources.values()].filter(record => record.kind === 'subscribe').map(record => ({ key: record.key,
      ...stats(record), inFlight: record.inFlight, capacity: record.options.capacity, peakPending: record.peakPending })) };
  if (operation === 'subscribe' || operation === 'publisher' || operation === 'liveliness') {
    if (resources.has(args.id)) failure('DUPLICATE_RESOURCE', 'Duplicate resource identifier');
    const record = { id: args.id, kind: operation, key: args.key, options: args.options, queue: [], inFlight: false,
      closed: false, reported: false, received: 0, coalesced: 0, overflows: 0, peakPending: 0 };
    resources.set(record.id, record);
    record.declaration = operation === 'liveliness'
      ? session.liveliness().declareSubscriber(args.key, { history: args.options.history !== false, handler: sample => enqueue(record, sample) })
      : operation === 'subscribe'
      ? session.declareSubscriber(args.key, { handler: sample => enqueue(record, sample) })
      : session.declarePublisher(args.key, qos(args.options));
    try { record.handle = await record.declaration; }
    catch (error) { resources.delete(record.id); throw error; }
    return;
  }
  if (operation === 'release') return release(args.id);
  if (operation === 'close') {
    for (const record of resources.values()) { record.closed = true; record.queue.length = 0; }
    resources.clear();
    await session.close();
    return;
  }
  const record = resources.get(args.id);
  if (!record || record.closed) failure('HANDLE_CLOSED', 'SDK resource is closed');
  if (operation === 'put') {
    await record.handle.put(args.bytes);
    // A latest-profile publication stays in flight until the ordered Remote API
    // stream has been processed. SDK send alone only enqueues WebSocket bytes.
    // This bounds the application backlog without accessing SDK internals.
    if (record.options.mode === 'latest') await session.info();
    return;
  }
  if (operation === 'history') {
    // Official advanced-publisher cache query, verified in stage 1; independent of topic/type.
    await new Promise((resolve, reject) => {
      session.get(`${record.key}/@adv/**?_max=1`, { target: QueryTarget.ALL,
        consolidation: ConsolidationMode.NONE, acceptReplies: ReplyKeyExpr.ANY,
        timeout: Duration.milliseconds.of(args.timeoutMs),
        handler: [reply => {
          const sample = reply.result();
          if (sample instanceof Sample) enqueue(record, sample, 'history');
          else report(record, 'HISTORY_ERROR', text(sample));
        }, resolve],
      }).catch(reject);
    });
    return;
  }
  failure('INVALID_OPERATION', operation);
}
self.onmessage = async ({ data }) => {
  if (data.operation === 'ack') {
    const record = resources.get(data.resource);
    if (record) { record.inFlight = false; record.reported = false; pump(record); }
    return;
  }
  try {
    const result = await execute(data.operation, data.args);
    self.postMessage({ id: data.id, result });
  } catch (error) {
    self.postMessage({ id: data.id, error: { code: error.code ?? 'TRANSPORT_ERROR', message: text(error) } });
  }
};
self.postMessage({ event: 'ready' });
