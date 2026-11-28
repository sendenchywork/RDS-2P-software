import { Config, Session, Sample, ReplyKeyExpr, QueryTarget, ConsolidationMode } from '@eclipse-zenoh/zenoh-ts';
import { Duration } from 'typed-duration';
import { parse, fixupTypes } from '@foxglove/rosmsg';
import { MessageReader, MessageWriter } from '@foxglove/rosmsg2-serialization';

// Integration spike only. Application bindings and the production client are later stages.
const definition = parse('string data', { ros2: true });
const reader = new MessageReader(definition);
const writer = new MessageWriter(definition);
const subscriptions = [];
let session;
let pingTimer;
let stopping = false;
const state = { connected: false, received: {}, errors: [], linkFailure: null, successfulPings: 0 };
const pause = ms => new Promise(resolve => setTimeout(resolve, ms));

async function checkLink() {
  if (stopping || !session) return;
  let timeout;
  try {
    await Promise.race([
      session.info(), // Real request/reply to the existing Remote API, not a ROS heartbeat.
      new Promise((_, reject) => { timeout = setTimeout(() => reject(new Error('Remote API info deadline exceeded')), 2500); }),
    ]);
    state.successfulPings++;
    if (!stopping) pingTimer = setTimeout(checkLink, 500);
  } catch (error) {
    if (!stopping) state.linkFailure = { at: performance.now(), reason: String(error) };
  } finally {
    clearTimeout(timeout);
  }
}

window.spike = {
  state,
  async open(endpoint) {
    session = await Session.open(new Config(endpoint, 2000));
    await session.info();
    state.connected = true;
    pingTimer = setTimeout(checkLink, 500);
    document.getElementById('status').textContent = 'Connected to the official Remote API';
  },
  async subscribe(topic, label) {
    state.received[label] = [];
    const handle = await session.declareSubscriber(topic, { handler(sample) {
      try {
        state.received[label].push(reader.readMessage(sample.payload().toBytes()).data);
      } catch (error) {
        state.errors.push({ label, error: String(error) });
      }
    } });
    subscriptions.push(handle);
  },
  async publish(topic, values) {
    const publisher = await session.declarePublisher(topic);
    try {
      // Allow the existing DDS subscriber route to observe the publisher declaration.
      await pause(1500);
      for (const value of values) {
        await publisher.put(writer.writeMessage({ data: value }));
        await pause(25);
      }
    } finally {
      await publisher.undeclare();
    }
  },
  async readMotorFixture() {
    const bundle = await (await fetch('/fixtures/motor.schema.json')).json();
    const bytes = new Uint8Array(await (await fetch('/fixtures/motor.cdr')).arrayBuffer());
    const definitions = parse(bundle.definition, { ros2: true, skipTypeFixup: true });
    definitions[0].name = bundle.type;
    fixupTypes(definitions);
    return { message: new MessageReader(definitions).readMessage(bytes), header: Array.from(bytes.subarray(0, 4)), bytes: bytes.length };
  },
  async queryHistory(topic) {
    const values = [];
    // The official Zenoh 1.10 advanced-publisher cache protocol.
    const receiver = await session.get(`${topic}/@adv/**?_max=1`, {
      target: QueryTarget.ALL,
      consolidation: ConsolidationMode.NONE,
      acceptReplies: ReplyKeyExpr.ANY,
      timeout: Duration.milliseconds.of(3000),
    });
    if (!receiver) throw new Error('No history query receiver');
    for await (const reply of receiver) {
      const result = reply.result();
      if (result instanceof Sample) values.push(reader.readMessage(result.payload().toBytes()).data);
      else throw new Error('History query returned an error');
    }
    return values;
  },
  async close() {
    stopping = true;
    clearTimeout(pingTimer);
    for (const subscription of subscriptions) await subscription.undeclare();
    await session?.close();
    state.connected = false;
  },
};
