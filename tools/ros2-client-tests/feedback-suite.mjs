import assert from 'node:assert/strict';
import { readFile, rename, writeFile } from 'node:fs/promises';
import { createHash } from 'node:crypto';
import path from 'node:path';
import { prepareJpegDecoder } from './jpeg-decoder.mjs';

const stampKey = header => `${header.stamp.sec}:${header.stamp.nanosec}`;
const seconds = header => header.stamp.sec + header.stamp.nanosec / 1e9;
const sha = bytes => createHash('sha256').update(Buffer.from(bytes)).digest('hex');

/** Native ROS consumers + actual main application. Does not replace the physics or JPEG renderer. */
export async function runFeedbackAcceptance({ evaluate, ros, output, namespace, report, pass, poll, pause, jsonFile, setCurrent, fault, throttle, newPage }) {
  // Test-only dependency, isolated from ROS/transport images and from the production app.
  report.jpegDecoder = await prepareJpegDecoder({ ros, output });
  const actor = ros(['python3', '/client-tests/feedback_probe.py'], { background: true }); actor.done.catch(() => {});
  report.rosFeedbackHost = await poll(() => jsonFile('feedback-ready.json'), value => value.rmw === 'rmw_cyclonedds_cpp');
  let id = 0;
  async function command(op, args = {}) {
    const request = ++id;
    await writeFile(path.join(output, 'feedback-command.tmp'), JSON.stringify({ id: request, op, ...args }));
    const deadline = Date.now() + 5000;
    while (true) {
      try { await rename(path.join(output, 'feedback-command.tmp'), path.join(output, 'feedback-command.json')); break; }
      catch (error) { if (!['EPERM', 'EACCES', 'EBUSY'].includes(error.code) || Date.now() > deadline) throw error; await pause(25); }
    }
    const response = await poll(() => jsonFile('feedback-result.json'), result => result.id === request);
    assert(!response.error, response.error); return response.result;
  }
  const source = (await readFile(new URL('./feedback-browser.js', import.meta.url), 'utf8')).replace('export async function', 'async function');
  const install = ev => ev(`(async () => { ${source}\n return installFeedbackTests(); })()`);
  const callWith = (ev, method, ...args) => ev(`feedbackTest.${method}(${args.map(value => JSON.stringify(value)).join(',')})`);
  const call = (method, ...args) => callWith(evaluate, method, ...args);
  const snapshot = () => call('snapshot');
  const setup = await install(evaluate);
  await evaluate('document.getElementById("zenoh-toggle").click()');
  await poll(snapshot, value => value.motor.state === 'WAITING_COMMAND' && value.motor.subscription && value.feedback, 30000);
  await call('observe'); await call('resetFixture');
  await command('add', { name: 'a', namespace });
  await poll(() => command('status'), value => value.a.motorMatches > 0 && value.a.jointPublishers > 0);
  const fixture = await evaluate('feedbackTest.fixture');
  async function send(name, message, ev = evaluate) {
    const before = await callWith(ev, 'snapshot');
    await command('motor', { name, message });
    return poll(() => callWith(ev, 'snapshot'), value => value.motor.metrics.accepted > before.motor.metrics.accepted);
  }
  async function drained(ev = evaluate) {
    return poll(() => callWith(ev, 'snapshot'), value => !value.feedback.telemetry.inFlight && !value.feedback.telemetry.pending && !value.feedback.image.inFlight && !value.feedback.image.pending);
  }
  function bounded(state) {
    for (const kind of ['telemetry', 'image']) {
      const queue = state.feedback[kind];
      assert(Number(queue.inFlight) <= 1 && Number(queue.pending) <= 1, `${kind}: unbounded queue`);
    }
  }
  function compareJoint(actual, observed) {
    const expected = observed.message, measure = observed.measurement;
    assert.deepEqual(actual.header, expected.header); assert.equal(actual.header.frame_id, '');
    assert.deepEqual(actual.name, fixture.mapping.map(entry => entry.joint));
    assert.deepEqual(actual.effort, []);
    assert.equal(actual.position.length, 12); assert.equal(actual.velocity.length, 12);
    const differences = [];
    for (let i = 0; i < 12; i++) {
      differences.push(Math.abs(actual.position[i] - measure.qpos[fixture.mapping[i].pos]),
        Math.abs(actual.velocity[i] - measure.qvel[fixture.mapping[i].vel]));
    }
    const maxError = Math.max(...differences); assert(maxError <= 1e-9, String(maxError));
    assert(Math.abs(seconds(actual.header) - measure.time) <= 1.1e-9);
    assert(actual.header.stamp.nanosec >= 0 && actual.header.stamp.nanosec < 1e9);
    return maxError;
  }

  setCurrent('FB-01');
  await send('a', fixture.individual[0].message);
  // Slow batches allow actual independent DDS consumption of each measurement.
  for (let i = 0; i < 5; i++) { await call('advance', Math.ceil(0.05 / setup.timestep)); await drained(); await pause(80); }
  let received = await poll(() => command('status'), value => value.a.joint_states.length >= 3);
  let observed = await call('records');
  const byStamp = new Map(observed.filter(item => item.kind === 'joint_states').map(item => [stampKey(item.message.header), item]));
  let maxError = 0;
  for (const message of received.a.joint_states) {
    assert(byStamp.has(stampKey(message.header)), 'ROS measurement has no same-publication browser snapshot');
    maxError = Math.max(maxError, compareJoint(message, byStamp.get(stampKey(message.header))));
  }
  pass('FB-01', { samples: received.a.joint_states.length, jointCount: 12, maxError, effortEmpty: true });

  setCurrent('FB-02');
  const first = received.a.joint_states[0], firstObserved = byStamp.get(stampKey(first.header));
  const moving = fixture.mapping[0];
  const target = fixture.individual[0].expected.target[moving.act];
  assert(Math.abs(first.position[0] - target) > 1e-4);
  assert(Math.abs(first.position[0] - firstObserved.measurement.ctrl[moving.act]) > 1e-6);
  pass('FB-02', { measured: first.position[0], target, appliedCtrl: firstObserved.measurement.ctrl[moving.act], source: 'qpos/qvel' });

  setCurrent('FB-03');
  await drained(); await pause(150); const beforePause = await command('status');
  const pauseState = await call('pause'); await call('advance', 300); await pause(300);
  const whilePaused = await command('status');
  assert.equal(whilePaused.a.counts.joint_states, beforePause.a.counts.joint_states);
  assert.equal((await snapshot()).time, pauseState.time);
  await call('resetHome'); const reset = await snapshot(); assert(reset.time < setup.timestep);
  await call('resume');
  await poll(snapshot, value => value.motor.state === 'WAITING_COMMAND' && value.motor.subscription);
  await command('clear'); await call('clear');
  await call('advance', Math.ceil(0.06 / setup.timestep)); await drained();
  received = await poll(() => command('status'), value => value.a.joint_states.length > 0);
  const resetFirst = received.a.joint_states[0]; assert(seconds(resetFirst.header) < 0.061);
  assert(resetFirst.header.stamp.nanosec >= 0 && resetFirst.header.stamp.nanosec < 1e9);
  pass('FB-03', { pauseStopsTelemetry: true, resetTime: reset.time, firstAfterReset: resetFirst.header.stamp });

  setCurrent('FB-04');
  await call('resetFixture'); await call('clear'); await command('clear');
  for (let i = 0; i < 20; i++) { await call('advance', Math.round(0.05 / setup.timestep)); await drained(); await pause(60); }
  observed = (await call('records')).filter(item => item.kind === 'joint_states');
  assert(observed.length >= 19 && observed.length <= 21, `Measurements over 1 model second: ${observed.length}`);
  const intervals = observed.slice(1).map((item, index) => seconds(item.message.header) - seconds(observed[index].message.header));
  assert(intervals.every(value => value >= 0.05 - setup.timestep - 1e-8 && value <= 0.05 + setup.timestep + 1e-8));
  const beforeSkip = (await snapshot()).observed;
  await call('skipTime', 0.5); await drained();
  assert.equal((await snapshot()).observed - beforeSkip, 1, 'Skipped model intervals were replayed');
  const graph = await command('graph'); assert.equal(graph.use_sim_time, false);
  assert(!graph.topics.some(([topic]) => topic === '/clock'));
  pass('FB-04', { publicationsPerModelSecond: observed.length, minInterval: Math.min(...intervals), maxInterval: Math.max(...intervals), skippedIntervalsNotReplayed: true, useSimTime: false, clockAbsent: true });

  setCurrent('CAM-01');
  await call('camera', true); await call('advance', 30); await call('capture');
  received = await poll(() => command('status'), value => value.a.image.length > 0, 30000);
  observed = await call('records');
  let image = received.a.image.at(-1);
  const imageObserved = observed.find(item => item.kind === 'image' && stampKey(item.message.header) === stampKey(image.header) && sha(item.message.data) === image.sha256);
  assert(imageObserved, 'ROS-decoded JPEG differs from actual captured frame');
  assert.equal(image.format, 'jpeg'); assert.equal(image.image_format, 'JPEG'); assert.equal(image.header.frame_id, 'camera');
  assert(image.width > 0 && image.height > 0); assert(Math.abs(seconds(image.header) - imageObserved.measurement.time) <= 1.1e-9);
  assert.deepEqual(received.a.errors, []);
  const imagesBeforeReset = received.a.counts.image;
  await call('resetHome'); await call('advance', 30); await pause(550); await call('capture');
  const afterResetImages = await poll(() => command('status'), value => value.a.counts.image > imagesBeforeReset);
  const captureState = await call('visionSnapshot');
  assert.equal(captureState.paused, false, 'Reset paused an active ROS camera');
  assert.equal(captureState.leases, 1);
  assert(seconds(afterResetImages.a.image.at(-1).header) < 0.1);
  pass('CAM-01', { ...image, sameCaptureSha256: image.sha256, decodedOnRosHost: true, cameraSurvivesReset: true });

  setCurrent('CAM-02');
  await drained(); await command('clear'); await call('clear');
  const suspended = command('suspend', { seconds: 8 });
  const queueSamples = [];
  assert.equal(typeof throttle, 'function', 'Runner must supply a real bandwidth-limited proxy');
  await throttle(128 * 1024);
  try {
    fault(true); await pause(300); fault(false);
    for (let i = 0; i < 5; i++) {
      await call('advance', 250); await call('render');
      const value = await snapshot(); bounded(value); queueSamples.push(value.feedback);
      await pause(510);
    }
    await suspended;
  } finally {
    fault(false); await throttle(0);
  }
  await poll(snapshot, value => value.client.state === 'CONNECTED' && value.bridge.available, 15000);
  const suspendedResults = await command('status');
  assert(suspendedResults.a.counts.image <= 2, 'ROS DDS queue replayed the suspended camera history');
  await pause(550); await call('advance', 500); await call('capture');
  const afterCapture = (await call('records')).filter(item => item.kind === 'image').at(-1);
  received = await poll(() => command('status'), value => value.a.image.some(item => stampKey(item.header) === stampKey(afterCapture.message.header) && item.sha256 === sha(afterCapture.message.data)), 15000);
  image = received.a.image.find(item => stampKey(item.header) === stampKey(afterCapture.message.header) && item.sha256 === sha(afterCapture.message.data));
  bounded(await snapshot()); assert.deepEqual(received.a.errors, []);
  await drained(); await pause(100); await call('pause');
  await drained(); await pause(200);
  const pausedImages = (await command('status')).a.counts.image;
  await pause(600); await call('capture'); await pause(150);
  assert.equal((await command('status')).a.counts.image, pausedImages);
  await call('camera', false); await call('resume');
  assert.equal((await call('visionSnapshot')).leases, 0, 'Disabled ROS camera retained its capture request');
  pass('CAM-02', { executorSuspendedSeconds: 8, bandwidthBytesPerSecond: 128 * 1024, networkBlackholeMs: 300, queueSamples, receivedAfterSuspend: suspendedResults.a.counts.image, recoveredCurrentFrame: image.header, pauseStopsCamera: true });

  setCurrent('NS-01');
  assert.equal(typeof newPage, 'function', 'Runner must supply a real second page');
  const namespaceB = namespace + '_second';
  const page = await newPage({ namespace: namespaceB, autoConnect: true });
  try {
    await install(page.evaluate);
    await poll(() => callWith(page.evaluate, 'snapshot'), value => value.motor.state === 'WAITING_COMMAND' && value.motor.subscription && value.feedback, 30000);
    await callWith(page.evaluate, 'observe'); await call('resetFixture'); await callWith(page.evaluate, 'resetFixture');
    await command('add', { name: 'b', namespace: namespaceB });
    await poll(() => command('status'), value => value.b.motorMatches > 0 && value.b.jointPublishers > 0);
    const beforeA = await snapshot(), beforeB = await callWith(page.evaluate, 'snapshot');
    await send('a', fixture.individual[0].message); await call('advance', 150);
    assert.deepEqual((await callWith(page.evaluate, 'snapshot')).targets, beforeB.targets);
    const afterA = await snapshot();
    await send('b', fixture.individual[3].message, page.evaluate); await callWith(page.evaluate, 'advance', 180);
    assert.deepEqual((await snapshot()).targets, afterA.targets);
    assert.notDeepEqual((await snapshot()).targets, beforeA.targets);
    assert.notDeepEqual((await callWith(page.evaluate, 'snapshot')).targets, beforeB.targets);
    await call('tint', '#ed1616'); await callWith(page.evaluate, 'tint', '#1616ed');
    // A put now includes the stock Remote API peer barrier, but DDS consumption
    // is independent. Wait for both final old measurements on the real ROS node
    // before discarding either side's diagnostic history.
    await Promise.all([drained(), drained(page.evaluate)]);
    const oldA = (await call('records')).filter(item => item.kind === 'joint_states').at(-1);
    const oldB = (await callWith(page.evaluate, 'records')).filter(item => item.kind === 'joint_states').at(-1);
    const sameJoint = (actual, expected) => stampKey(actual.header) === stampKey(expected.header) && JSON.stringify(actual.position) === JSON.stringify(expected.position);
    await poll(() => command('status'), value => [['a', oldA], ['b', oldB]].every(([name, old]) => !old || value[name].joint_states.some(message => sameJoint(message, old.message))));
    await pause(200);
    await command('clear'); await call('clear'); await callWith(page.evaluate, 'clear');
    await call('camera', true); await callWith(page.evaluate, 'camera', true);
    await call('advance', 100); await callWith(page.evaluate, 'advance', 100);
    await pause(550); await call('capture'); await callWith(page.evaluate, 'capture');
    const pair = await poll(() => command('status'), value => value.a.image.length && value.b.image.length && value.a.joint_states.length && value.b.joint_states.length, 30000);
    const recordsA = await call('records'), recordsB = await callWith(page.evaluate, 'records');
    await writeFile(path.join(output, 'namespace-samples.json'), JSON.stringify({ ros: pair,
      browser: { a: recordsA.map(item => item.kind === 'image' ? { ...item, message: { ...item.message, data: undefined, sha256: sha(item.message.data) } } : item),
        b: recordsB.map(item => item.kind === 'image' ? { ...item, message: { ...item.message, data: undefined, sha256: sha(item.message.data) } } : item) } }, null, 2));
    for (const [name, records] of [['a', recordsA], ['b', recordsB]]) {
      for (const msg of pair[name].joint_states) assert(records.some(item => item.kind === 'joint_states' && stampKey(item.message.header) === stampKey(msg.header) && JSON.stringify(item.message.position) === JSON.stringify(msg.position)));
      for (const msg of pair[name].image) assert(records.some(item => item.kind === 'image' && stampKey(item.message.header) === stampKey(msg.header) && sha(item.message.data) === msg.sha256));
      assert.deepEqual(pair[name].errors, []);
    }
    const movementA = Math.max(...pair.a.joint_states.map(message => Math.abs(message.position[0] - fixture.initial.qpos[fixture.mapping[0].pos])));
    const movementB = Math.max(...pair.b.joint_states.map(message => Math.abs(message.position[3] - fixture.initial.qpos[fixture.mapping[3].pos])));
    assert(movementA >= 0.01 && movementB >= 0.01, `Actual ROS-measured motion missing: A=${movementA}, B=${movementB}`);
    assert.notEqual(pair.a.image.at(-1).sha256, pair.b.image.at(-1).sha256, 'Independent rendered scenes must produce distinct JPEGs');
    fault(true); await poll(snapshot, value => value.motor.state === 'LINK_LOST', 15000); fault(false);
    await poll(snapshot, value => value.client.state === 'CONNECTED', 15000);
    await poll(() => callWith(page.evaluate, 'snapshot'), value => value.client.state === 'CONNECTED', 15000);
    assert.equal((await snapshot()).client.namespace, namespace);
    assert.equal((await callWith(page.evaluate, 'snapshot')).client.namespace, namespaceB);
    assert.equal((await snapshot()).motor.state, 'LINK_LOST');
    assert.equal((await callWith(page.evaluate, 'snapshot')).motor.state, 'LINK_LOST');
    pass('NS-01', { namespaces: [namespace, namespaceB], independentTargets: true, independentRosMeasurementsAndRealJpegs: true, namespaceStableAfterReconnect: true });
    pass('E2E-01', { nativeRosToMotorToMuJoCoToRos: true, measuredMotionRadians: { a: movementA, b: movementB }, jointSamples: pair.a.joint_states.length + pair.b.joint_states.length, imagesDecodedByRos: pair.a.image.length + pair.b.image.length, legacyAdapterUsed: false });
  } finally {
    try { await callWith(page.evaluate, 'close'); } finally { await page.close(); }
  }
  await call('camera', false); await drained();
  report.closed = await evaluate('feedbackTest.close()');
}
