import assert from 'node:assert/strict';
import { writeFile, rename } from 'node:fs/promises';
import path from 'node:path';

export async function runQosAcceptance({ evaluate, ros, compose, output, namespace, report, pass,
  poll, pause, jsonFile, infrastructure, config, setCurrent }) {
  let id = 0;
  const native = ros(['python3', '/client-tests/qos_probe.py'], { background: true });
  await poll(() => jsonFile('qos-ready.json'), value => value.rmw === 'rmw_cyclonedds_cpp');
  async function command(op, args = {}) {
    const commandId = ++id;
    await writeFile(path.join(output, 'qos-command.tmp'), JSON.stringify({ id: commandId, op, ...args }));
    // A Docker bind mount on Windows may briefly hold the destination open while Python reads it.
    const renameDeadline = Date.now() + 5000;
    while (true) {
      try { await rename(path.join(output, 'qos-command.tmp'), path.join(output, 'qos-command.json')); break; }
      catch (error) { if (!['EPERM', 'EACCES', 'EBUSY'].includes(error.code) || Date.now() > renameDeadline) throw error; await pause(25); }
    }
    const result = await poll(() => jsonFile('qos-result.json'), value => value.id === commandId, 15000);
    assert(!result.error, result.error); return result.result;
  }
  const call = (method, ...args) => evaluate(`qosTest.${method}(${args.map(value => JSON.stringify(value)).join(',')})`);
  const read = name => evaluate(`qosTest.state.received[${JSON.stringify(name)}]`);
  const full = topic => namespace + '/' + topic;
  const pub = (name, topic, type = 'std_msgs/msg/String', profile = 'test_reliable') => command('publisher', { name, topic: full(topic), type, profile });
  const sub = (name, topic, type = 'std_msgs/msg/String', profile = 'test_reliable') => command('subscriber', { name, topic: full(topic), type, profile });
  async function matches(name) { await poll(() => command('status'), status => status[name]?.matches > 0); }
  async function waitReceived(name, predicate = items => items.length > 0) { return poll(() => read(name), predicate); }
  report.rosEnvironment = await jsonFile('qos-ready.json');
  await call('init', config);
  assert.equal(config.rosDomainId, 58);
  assert.equal(String(report.resolvedCompose.services.ros.environment.ROS_DOMAIN_ID), '58');
  assert.equal(String(report.resolvedCompose.services.ros2dds.environment.ROS_DOMAIN_ID), '58');

  setCurrent('TOP-01');
  await call('subscribe', 'dynamic', 'dynamic', 'std_msgs/msg/String', 'test_reliable');
  await pub('dynamic', 'dynamic'); await matches('dynamic');
  await command('publish', { name: 'dynamic', value: 'created-after-start' });
  let values = await waitReceived('dynamic'); assert.equal(values.at(-1).message.data, 'created-after-start');
  pass('TOP-01', { value: values.at(-1), domain: config.rosDomainId, publisherCreatedAfterBrowser: true });

  setCurrent('TOP-02');
  await command('close', { name: 'dynamic' }); await pause(500);
  await pub('dynamic', 'dynamic'); await matches('dynamic');
  await command('publish', { name: 'dynamic', value: 'recreated-publisher' });
  values = await waitReceived('dynamic', items => items.some(item => item.message.data === 'recreated-publisher'));
  pass('TOP-02', { value: values.at(-1), browserRegistrations: (await call('snapshot')).handles.find(h => h.topic.endsWith('/dynamic')).metrics.registrations });

  setCurrent('TOP-03');
  await call('publisher', 'late_sub', 'late_sub', 'std_msgs/msg/String', 'test_reliable');
  await sub('late_sub', 'late_sub'); await matches('late_sub');
  await call('publish', 'late_sub', { data: 'browser-publisher-before-ROS-subscriber' });
  let received = await poll(() => command('status'), state => state.late_sub.received.length > 0);
  assert.equal(received.late_sub.received[0].data, 'browser-publisher-before-ROS-subscriber');
  pass('TOP-03', received.late_sub);

  setCurrent('TOP-04');
  assert.equal(await call('hasSchema', 'std_msgs/msg/UInt64'), false);
  assert.equal(await call('missing', 'std_msgs/msg/UInt64'), 'MISSING_SCHEMA');
  await call('subscribe', 'raw_unknown', 'raw_unknown', null, 'test_reliable', true);
  await pub('raw_unknown', 'raw_unknown', 'std_msgs/msg/UInt64'); await matches('raw_unknown');
  const raw = await command('publish', { name: 'raw_unknown', value: '18446744073709551615' });
  values = await waitReceived('raw_unknown');
  assert.deepEqual(values[0].message, Array.from(Buffer.from(raw.hex, 'hex')));
  pass('TOP-04', { type: 'std_msgs/msg/UInt64', bytes: values[0].message, expectedHex: raw.hex, typedError: 'MISSING_SCHEMA' });
  assert.deepEqual(await infrastructure(), report.infrastructureBefore, 'Dynamic topics restarted infrastructure');

  setCurrent('QOS-01');
  const profiles = [ ['test_reliable', 'std_msgs/msg/String'], ['control', 'ftservo_ros/msg/MotorCommands'],
    ['telemetry', 'sensor_msgs/msg/JointState'], ['image', 'sensor_msgs/msg/CompressedImage'] ];
  const summaries = [];
  function message(type, i) {
    if (type === 'std_msgs/msg/String') return { data: 'value-' + i };
    const header = { stamp: { sec: i, nanosec: 0 }, frame_id: '' };
    if (type === 'ftservo_ros/msg/MotorCommands') return { header, commands: [{ motor_id: 1, target_position: 0.37, target_velocity: 0, target_acceleration: 0, ignore_limits: false }] };
    if (type === 'sensor_msgs/msg/JointState') return { header, name: ['hip'], position: [0.37], velocity: [-0.125], effort: [] };
    return { header, format: 'jpeg', data: [255, 216, i, 255, 217] };
  }
  for (const [profile, type] of profiles) {
    const from = 'from_' + profile, to = 'to_' + profile;
    await call('subscribe', from, from, type, profile); await pub(from, from, type, profile); await matches(from);
    await call('publisher', to, to, type, profile); await sub(to, to, type, profile); await matches(to);
    await command('series', { name: from, values: Array.from({ length: 20 }, (_, i) => type === 'std_msgs/msg/String' ? 'value-' + i : i) });
    for (let i = 0; i < 20; i++) { await call('publish', to, message(type, i)); await pause(50); }
    values = await waitReceived(from, items => items.length > 0 && (type === 'std_msgs/msg/String' ? items.at(-1).message.data === 'value-19' : items.at(-1).message.header.stamp.sec === 19));
    received = await poll(() => command('status'), state => state[to].received.length > 0 && (type === 'std_msgs/msg/String' ? state[to].received.at(-1).data === 'value-19' : state[to].received.at(-1).sequence === 19));
    if (profile === 'test_reliable') {
      assert.deepEqual(values.map(item => item.message.data), Array.from({ length: 20 }, (_, i) => 'value-' + i));
      assert.deepEqual(received[to].received.map(item => item.data), Array.from({ length: 20 }, (_, i) => 'value-' + i));
    }
    const fromGraph = await command('graph', { topic: full(from) }), toGraph = await command('graph', { topic: full(to) });
    const expected = ['image', 'telemetry'].includes(profile) ? 'BEST_EFFORT' : 'RELIABLE';
    assert(fromGraph.publishers.length && fromGraph.subscribers.length && toGraph.publishers.length && toGraph.subscribers.length, 'Missing DDS graph endpoints');
    for (const [side, endpoints] of [['fromWriter', fromGraph.publishers], ['fromReader', fromGraph.subscribers], ['toWriter', toGraph.publishers], ['toReader', toGraph.subscribers]]) {
      for (const endpoint of endpoints) {
        // Stock 1.10.2 offers RELIABLE from its DDS writer even to BEST_EFFORT readers.
        // Assert the actual offered/requested mapping; do not equate the SDK flag with DDS QoS.
        assert.equal(endpoint.qos.reliability, side === 'toWriter' ? 'RELIABLE' : expected, JSON.stringify(endpoint));
        assert.equal(endpoint.qos.durability, 'VOLATILE', JSON.stringify(endpoint));
        assert.equal(endpoint.qos.history, 'KEEP_LAST', JSON.stringify(endpoint));
        if (profile !== 'test_reliable') assert.equal(endpoint.qos.depth, 1, JSON.stringify(endpoint));
      }
    }
    summaries.push({ profile, type, rosToBrowser: values.length, browserToRos: received[to].received.length, fromGraph, toGraph });
  }
  pass('QOS-01', { profiles: summaries, sensorDataDoesNotPromiseLosslessDelivery: true });

  // Prepare both durability cases before restarting the common Remote API.
  setCurrent('QOS-03');
  await pub('volatile', 'volatile', 'ftservo_ros/msg/MotorCommands', 'control');
  await command('publish', { name: 'volatile', value: 1 });
  await call('subscribe', 'volatile', 'volatile', 'ftservo_ros/msg/MotorCommands', 'control'); await matches('volatile');
  await pause(1800); assert.deepEqual(await read('volatile'), []);
  await command('publish', { name: 'volatile', value: 2 });
  values = await waitReceived('volatile'); assert(values.every(item => item.message.header.stamp.sec === 2));

  setCurrent('QOS-02');
  await pub('retained', 'retained', 'std_msgs/msg/String', 'retained');
  await command('publish', { name: 'retained', value: 'saved-once' });
  await pause(300);
  await call('subscribe', 'retained', 'retained', 'std_msgs/msg/String', 'retained');
  values = await waitReceived('retained'); assert(values.every(item => item.message.data === 'saved-once'));
  const beforeRestart = await call('snapshot');
  await call('clear', 'retained'); await call('clear', 'volatile');
  await compose('stop', '-t', '1', 'remote-api');
  await poll(() => call('snapshot'), snapshot => snapshot.state === 'RECONNECTING', 15000);
  await compose('start', 'remote-api');
  await poll(() => call('snapshot'), snapshot => snapshot.state === 'CONNECTED' && snapshot.registered === beforeRestart.registered && snapshot.generation > beforeRestart.generation, 15000);
  values = await waitReceived('retained'); assert(values.every(item => item.message.data === 'saved-once'));
  await pause(1800); assert.deepEqual(await read('volatile'), [], 'Old control command replayed after reconnect');
  received = await command('status'); assert.equal(received.retained.published.length, 1);
  const retainedGraph = await command('graph', { topic: full('retained') });
  assert(retainedGraph.publishers.some(item => item.qos.durability === 'TRANSIENT_LOCAL' && item.qos.depth === 1));
  pass('QOS-02', { initialAndReconnected: true, published: received.retained.published.length, receivedAfterReconnect: values.length, graph: retainedGraph });
  await command('publish', { name: 'volatile', value: 3 });
  values = await waitReceived('volatile'); assert(values.every(item => item.message.header.stamp.sec === 3));
  pass('QOS-03', { oldMessageBeforeSubscribe: false, oldMessageAfterReconnect: false, newMessage: values.at(-1).message.header.stamp.sec });

  setCurrent('QOS-04');
  await call('subscribe', 'incompatible_watch', 'incompatible', null, 'telemetry', true);
  await pub('incompatible_pub', 'incompatible', 'std_msgs/msg/String', 'telemetry');
  await sub('incompatible_sub', 'incompatible', 'std_msgs/msg/String', 'control');
  const incompatible = await command('compatibility', { publisher: 'incompatible_pub', subscriber: 'incompatible_sub' });
  assert.equal(incompatible.compatibility, 'ERROR'); assert(/Best effort publisher and reliable subscription/i.test(incompatible.reason));
  await matches('incompatible_pub');
  await command('publish', { name: 'incompatible_pub', value: 'best-effort-not-reliable' });
  await waitReceived('incompatible_watch'); await pause(1800);
  received = await command('status'); assert.equal(received.incompatible_sub.received.length, 0);
  const incompatibleGraph = await command('graph', { topic: full('incompatible') });
  await command('close', { name: 'incompatible_pub' });
  await pub('incompatible_pub', 'incompatible', 'std_msgs/msg/String', 'control'); await matches('incompatible_pub');
  const compatible = await command('compatibility', { publisher: 'incompatible_pub', subscriber: 'incompatible_sub' });
  assert.equal(compatible.compatibility, 'OK');
  await command('publish', { name: 'incompatible_pub', value: 'reliable-delivery-confirmed' });
  received = await poll(() => command('status'), state => state.incompatible_sub.received.length > 0);
  assert.equal(received.incompatible_sub.received[0].data, 'reliable-delivery-confirmed');
  pass('QOS-04', { incompatible, compatible, incompatibleGraph, receivedAfterCorrection: received.incompatible_sub.received });

  report.infrastructureAfter = await infrastructure();
  report.finalState = await evaluate('qosTest.state');
  assert(report.finalState.errors.every(error => ['TRANSPORT_TIMEOUT', 'TRANSPORT_ERROR'].includes(error.code)), JSON.stringify(report.finalState.errors));
  report.closed = await call('close'); assert.equal(report.closed.state, 'CLOSED');
  // The daemon is stopped by the runner's isolated Compose cleanup.
  native.done.catch(() => {});
}
