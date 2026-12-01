export class ZenohTransportError extends Error {
  constructor(code, message) { super(message); this.name = 'ZenohTransportError'; this.code = code; }
}

/** One isolated SDK worker per connection attempt; termination cancels SDK retries and sockets. */
export async function openZenohTransport({ endpoint, signal, onDisconnect,
  connectTimeoutMs = 3000, responseTimeoutMs = 2000, maxPendingRequests = 128 }) {
  const worker = new Worker(new URL('./zenohWorker.js', import.meta.url), { type: 'module' });
  const pending = new Map(), subscriptions = new Map();
  let readyResolve, readyReject;
  const ready = new Promise((resolve, reject) => { readyResolve = resolve; readyReject = reject; });
  ready.catch(() => {});
  let closed = false, nextId = 0, nextResource = 0;
  function terminate(reason) {
    if (closed) return;
    closed = true;
    readyReject(reason);
    signal?.removeEventListener('abort', abort);
    worker.terminate();
    subscriptions.clear();
    for (const item of pending.values()) { clearTimeout(item.timer); item.reject(reason); }
    pending.clear();
  }
  const abort = () => terminate(new ZenohTransportError('CONNECTION_CANCELLED', 'Connection cancelled'));
  function request(operation, args = {}, timeout = responseTimeoutMs, transfers = []) {
    if (closed) return Promise.reject(new ZenohTransportError('NOT_CONNECTED', 'SDK worker is closed'));
    if (pending.size >= maxPendingRequests) return Promise.reject(new ZenohTransportError('TRANSPORT_BUSY', 'Too many in-flight transport requests'));
    return new Promise((resolve, reject) => {
      const id = ++nextId;
      const timer = setTimeout(() => {
        pending.delete(id);
        reject(new ZenohTransportError('TRANSPORT_TIMEOUT', `${operation} deadline exceeded`));
      }, timeout);
      pending.set(id, { resolve, reject, timer });
      try { worker.postMessage({ id, operation, args }, transfers); }
      catch (error) { clearTimeout(timer); pending.delete(id); reject(error); }
    });
  }
  worker.onmessage = ({ data }) => {
    if (closed) return;
    if (data.id) {
      const item = pending.get(data.id);
      if (!item) return;
      clearTimeout(item.timer); pending.delete(data.id);
      if (data.error) item.reject(new ZenohTransportError(data.error.code, data.error.message));
      else item.resolve(data.result);
    } else if (data.event === 'ready') readyResolve();
    else if (data.event) {
      const callback = subscriptions.get(data.resource);
      if (data.event === 'subscriptionError') callback?.onError(new ZenohTransportError(data.error.code, data.error.message), data.stats);
      else if (data.event === 'sample') {
        // ACK after processing: at most one in-flight payload plus the bounded worker queue.
        Promise.resolve().then(() => callback?.onSample(data.bytes, data.metadata, data.stats)).catch(error => {
          try { callback?.onError(error); } catch {}
        }).finally(() => { if (!closed) worker.postMessage({ operation: 'ack', resource: data.resource }); });
      }
    }
  };
  worker.onerror = event => {
    event.preventDefault();
    const error = new ZenohTransportError('WORKER_ERROR', event.message);
    terminate(error);
    try { onDisconnect?.(error); } catch {}
  };
  signal?.addEventListener('abort', abort, { once: true });
  if (signal?.aborted) abort();
  const startupDeadline = setTimeout(() => terminate(new ZenohTransportError('TRANSPORT_TIMEOUT', 'Worker startup/connection deadline exceeded')), connectTimeoutMs);
  try { await ready; await request('open', { endpoint, responseTimeoutMs }, connectTimeoutMs); }
  catch (error) { terminate(error); throw error; }
  finally { clearTimeout(startupDeadline); }
  return Object.freeze({
    info: () => request('info'),
    diagnostics: () => request('diagnostics'),
    async subscribe(key, options, onSample, onError, operation = 'subscribe') {
      const id = ++nextResource;
      subscriptions.set(id, { onSample, onError });
      try { await request(operation, { id, key, options }); }
      catch (error) { subscriptions.delete(id); throw error; }
      let closing;
      return Object.freeze({
        close() {
          if (!closing) { subscriptions.delete(id); closing = request('release', { id }); }
          return closing;
        },
        history: (timeoutMs = 3000) => request('history', { id, timeoutMs }, timeoutMs + responseTimeoutMs),
      });
    },
    async declarePublisher(key, options) {
      const id = ++nextResource;
      await request('publisher', { id, key, options });
      let closing;
      return Object.freeze({
        put(bytes) {
          if (closing) return Promise.reject(new ZenohTransportError('HANDLE_CLOSED', 'Publisher is closed'));
          const owned = bytes.slice();
          return request('put', { id, bytes: owned }, responseTimeoutMs, [owned.buffer]);
        },
        close() { closing ??= request('release', { id }); return closing; },
      });
    },
    async close() {
      if (closed) return;
      try { await request('close', {}, Math.min(responseTimeoutMs, 250)); } catch {}
      finally { terminate(new ZenohTransportError('NOT_CONNECTED', 'SDK session closed')); }
    },
  });
}
