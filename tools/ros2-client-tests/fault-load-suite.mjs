import assert from 'node:assert/strict';
import { writeFile, rename } from 'node:fs/promises';
import path from 'node:path';
import os from 'node:os';
import { prepareJpegDecoder } from './jpeg-decoder.mjs';

export const FAULT_LOAD_GATES = ['REC-01', 'REC-02', 'REC-03', 'REC-04', 'REC-05', 'E2E-01', 'LOAD-01', 'LOAD-02'];

export async function runFaultLoadAcceptance({ evaluate, ros, compose, output, namespace, report, pass, poll, pause, jsonFile, setCurrent, fault, reload, focus, cameraOnly = false }) {
  report.jpegDecoder = await prepareJpegDecoder({ ros, output });
  const actor = ros(['env', 'ACCEPTANCE_NAMESPACE=' + namespace, 'python3', '/client-tests/acceptance_probe.py'], { background: true });
  actor.done.catch(() => {});
  await poll(() => jsonFile('acceptance-ready.json'), value => value.rmw === 'rmw_cyclonedds_cpp');
  let request = 0;
  async function command(op, args = {}) {
    const id = ++request;
    await writeFile(path.join(output, 'acceptance-command.tmp'), JSON.stringify({ id, op, ...args }));
    const deadline = Date.now() + 5000;
    while (true) {
      try { await rename(path.join(output, 'acceptance-command.tmp'), path.join(output, 'acceptance-command.json')); break; }
      catch (error) { if (!['EPERM', 'EACCES', 'EBUSY'].includes(error.code) || Date.now() > deadline) throw error; await pause(25); }
    }
    const value = await poll(() => jsonFile('acceptance-result.json'), value => value.id === id);
    assert(!value.error, value.error); return value.result;
  }
  const call = (method, ...args) => evaluate(`faultTest.${method}(${args.map(arg => JSON.stringify(arg)).join(',')})`);
  const snap = () => call('snapshot');
  async function install() { await evaluate(`(async()=>{const m=await import('./tools/motor-tests/fault-browser.js');return m.installFaultTests()})()`); }
  async function connected() {
    return poll(snap, value => value.client?.state === 'CONNECTED' && value.bridge?.available && value.client.handles.every(handle => handle.status === 'REGISTERED'), 15000);
  }
  async function arm() { await evaluate('__panda.sim.rosControl.arm()'); await poll(snap, value => value.motor.state === 'WAITING_COMMAND' && value.motor.subscription); }
  async function send(message) {
    const before = await snap();
    await poll(() => command('status'), value => value.motorMatches > 0);
    await command('motor', { message });
    return poll(snap, value => value.motor.metrics.accepted > before.motor.metrics.accepted);
  }
  async function echoOnce() {
    await poll(() => command('status'), value => value.roundtripMatches > 0);
    const value = await command('roundtrip');
    await poll(snap, state => state.echo.received.includes(value.sequence));
    await poll(() => command('status'), state => !state.missing.includes(value.sequence));
    const received = (await snap()).echo.received.filter(item => item === value.sequence);
    assert.equal(received.length, 1); return value.sequence;
  }
  await install();
  await evaluate('document.getElementById("zenoh-toggle").click()');
  await connected(); await poll(snap, value => value.motor.subscription);
  await call('installEcho');
  const fixtures = await evaluate('motorTest.fixture');
  await evaluate('motorTest.resetFixture()');
  const message = fixtures.individual[0].message;
  await command('start', { duration: 300, auto: false, message, file: 'fault-ros-raw.jsonl' });
  await poll(() => command('status'), value => value.motorMatches > 0 && value.roundtripMatches > 0);
  await pause(1500); await echoOnce();

  if (!cameraOnly) {
  setCurrent('REC-01');
  const restarts = [];
  for (const service of ['remote-api', 'ros2dds']) {
    await send(message); await evaluate('motorTest.advance(10)');
    await send(fixtures.individual[1].message); // Deliberately leave a valid group pending.
    const before = await snap();
    const began = performance.now(); await compose('stop', '--timeout', '2', service);
    await poll(snap, value => value.motor.state === 'LINK_LOST' && !value.motor.pending, 15000);
    const detectionMs = performance.now() - began;
    await compose('start', service);
    const recoveryStart = performance.now(); const recovered = await connected();
    const recoveryMs = performance.now() - recoveryStart;
    assert.equal(recovered.motor.state, 'LINK_LOST');
    assert(!recovered.motor.pending);
    await command('motor', { message }); await pause(350);
    const ignored = await snap(); assert.equal(ignored.motor.metrics.accepted, before.motor.metrics.accepted);
    assert.deepEqual(ignored.motor.ctrl, before.motor.ctrl);
    await arm(); await send(message); await evaluate('motorTest.advance(10)');
    const sequence = await echoOnce();
    restarts.push({ service, detectionMs, recoveryMs, explicitRearm: true, sequence,
      networkGenerationBefore: before.client.generation, networkGenerationAfter: recovered.client.generation });
  }
  pass('REC-01', { restarts });

  setCurrent('REC-02');
  await send(fixtures.individual[1].message);
  const atCut = await snap(); const cutAt = performance.now(); fault(true);
  await poll(snap, value => value.motor.state === 'LINK_LOST', 15000);
  const detectionMs = performance.now() - cutAt;
  assert(detectionMs <= 15000); assert(!(await snap()).motor.pending);
  setCurrent('REC-04'); const offlineCode = await call('offlinePublish'); assert.equal(offlineCode, 'NOT_CONNECTED');
  // Keep the actual packet blackhole for the full normative 30 seconds.
  while (performance.now() - cutAt < 30000) await pause(Math.min(1000, 30000 - (performance.now() - cutAt)));
  const blackholeMs = performance.now() - cutAt;
  fault(false); const recoveredAt = performance.now(); await connected();
  assert.equal((await snap()).motor.state, 'LINK_LOST');
  const post = await evaluate('motorTest.advance(100)');
  assert.deepEqual(post.ctrl, atCut.motor.ctrl); assert(!post.pending);
  assert(!(await snap()).echo.received.includes('must-not-replay'));
  pass('REC-02', { blackholeMs, detectionMs, recoveryMs: performance.now() - recoveredAt, heldControl: true });
  pass('REC-04', { offlineCode, pendingBeforeCut: atCut.motor.pending, pendingAfterRecovery: post.pending, noReplay: true });

  setCurrent('REC-03'); await arm();
  const baseline = await call('diagnostics');
  const cycles = [];
  for (let i = 0; i < 10; i++) {
    const before = await snap(); fault(true);
    await poll(snap, value => value.client.state === 'RECONNECTING', 15000);
    fault(false); await connected(); await arm();
    const sequence = await echoOnce(); const after = await call('diagnostics');
    assert.equal(after.activeSubscriptions, baseline.activeSubscriptions);
    assert.equal(after.activePublishers, baseline.activePublishers);
    assert.equal(after.transport.resources, baseline.transport.resources);
    assert.equal(after.metrics.sessionsOpened - after.metrics.sessionsClosed, 1);
    assert.equal(after.metrics.maxConcurrentAttempts, 1);
    assert(after.generation > before.client.generation);
    cycles.push({ cycle: i + 1, generation: after.generation, resources: after.transport.resources, sequence });
    console.log(JSON.stringify({ reconnect: i + 1, status: 'PASS' }));
  }
  const creation = await call('resourceCycles', 100);
  assert.equal(creation.before.transport.resources, creation.after.transport.resources);
  assert.equal(creation.before.activeSubscriptions, creation.after.activeSubscriptions);
  const echoed = (await snap()).echo;
  assert.equal(new Set(echoed.received).size, echoed.received.length); assert.deepEqual(echoed.errors, []);
  pass('REC-03', { cycles, subscriptionCycles: 100, resourcesBefore: baseline.transport.resources, resourcesAfter: creation.after.transport.resources });

  setCurrent('REC-05');
  await command('stop'); await call('closeEcho');
  await evaluate('__panda.sim.rosControl.local()');
  const closed = await evaluate('__panda.sim.rosControl.clientSnapshot()');
  assert.equal(closed.state, 'CLOSED'); assert.equal(closed.registered, 0);
  assert.equal(closed.metrics.sessionsOpened, closed.metrics.sessionsClosed);
  await evaluate('document.getElementById("zenoh-toggle").click()'); await connected();
  await poll(snap, value => value.motor.subscription); await send(message);
  const beforeReload = await snap(); assert(beforeReload.motor.pending);
  // Reload an active application, including a valid pending group. The browser
  // destroys its former workers; the new page must start without their state.
  await reload(); await install();
  assert.equal((await snap()).motor.state, 'LOCAL');
  await evaluate('document.getElementById("zenoh-toggle").click()');
  await connected(); await poll(snap, value => value.motor.subscription);
  const reopened = await snap(); assert(!reopened.motor.pending); assert.equal(reopened.motor.metrics.accepted, 0);
  await call('installEcho');
  await evaluate('motorTest.resetFixture()');
  pass('REC-05', { oldClient: closed, activePageReloaded: true, pendingBeforeReload: beforeReload.motor.pending,
    newGeneration: reopened.client.generation, newAccepted: reopened.motor.metrics.accepted, pending: false });
  }

  // The actual physical model, production render loop and production telemetry
  // stay active. No timer-driven fake telemetry or control acknowledgements.
  for (const [gate, duration, camera] of [['LOAD-01', 300, false], ['LOAD-02', 60, true]]) {
    if (cameraOnly && !camera) continue;
    setCurrent(gate); await focus(); await call('resetEcho'); await call('camera', camera);
    const physicalEnvironment = await call('normalEnvironment');
    await call('startRendering');
    const environment = await snap();
    assert.equal(environment.visible, 'visible', 'Load requires a visible active tab');
    assert.equal(environment.focused, true, 'Load requires an active focused tab');
    assert(environment.secure && environment.isolated);
    await poll(() => command('status'), value => value.motorMatches > 0 && value.roundtripMatches > 0);
    await call('beginFrequency', duration);
    await command('start', { duration, message, file: gate.toLowerCase() + '-ros-raw.jsonl' });
    const samples = []; let warm, end;
    while (true) {
      await pause(1000); const status = await command('status'); const browser = await snap();
      const diagnostics = await call('diagnostics');
      const sample = { elapsed: status.elapsed, browserAccepted: browser.motor.metrics.accepted,
        modelTime: browser.motor.time, feedback: browser.feedback,
        queues: diagnostics.handles.map(handle => ({ topic: handle.topic, kind: handle.kind, metrics: handle.metrics })),
        worker: diagnostics.transport };
      samples.push(sample);
      await writeFile(path.join(output, gate.toLowerCase() + '-latest.json'), JSON.stringify({ ...sample, vision: await evaluate('({running:window.__visionPipeline?.running,paused:window.__visionPipeline?.paused,backend:window.__visionPipeline?.backend,error:window.__visionPipeline?.lastError,metrics:window.__visionPipeline?.metrics})') }));
      for (const handle of diagnostics.handles) {
        assert.equal(handle.metrics.overflows, 0, 'Worker FIFO overflow');
        assert.equal(handle.metrics.decodeErrors, 0, 'Decode error during load');
        assert(handle.metrics.pending <= (['telemetry', 'image', 'retained'].includes(handle.profile) ? 1 : 1024));
      }
      for (const queue of diagnostics.transport.subscriptions) assert(queue.pending <= queue.capacity && queue.peakPending <= queue.capacity, 'Worker queue capacity exceeded');
      assert(browser.feedback, 'Missing production feedback metrics');
      for (const profile of ['telemetry', 'image']) {
        const queue = browser.feedback[profile];
        assert(queue.maxPending <= 1 && queue.maxInFlight <= 1, profile + ' queue exceeded');
        assert.equal(queue.errors, 0, profile + ' publication errors');
      }
      if (!warm && status.elapsed >= 10) warm = sample;
      if (!end && status.elapsed >= duration) end = sample;
      if (status.done) break;
      if (samples.length % 30 === 0) console.log(JSON.stringify({ gate, elapsed: Math.round(status.elapsed), motorAccepted: browser.motor.metrics.accepted, jointCount: status.jointCount }));
    }
    const summary = await command('stop'); await call('stopRendering');
    await writeFile(path.join(output, gate.toLowerCase() + '-browser-samples.json'), JSON.stringify(samples, null, 2));
    const measured = await call('frequency'); assert(measured.warm && measured.end);
    const motorHz = (measured.end.accepted - measured.warm.accepted) * 1000 / (measured.end.time - measured.warm.time);
    assert(motorHz >= 49 && motorHz <= 51, `Motor receive ${motorHz} Hz`);
    assert(summary.jointHz >= 18 && summary.jointHz <= 22, `JointState ${summary.jointHz} Hz`);
    assert(summary.modelRatio >= .9 && summary.modelRatio <= 1.1, `Model ratio ${summary.modelRatio}`);
    assert(summary.p95Ms !== null && summary.p95Ms <= 250, `RTT p95 ${summary.p95Ms}`);
    assert(summary.p99Ms !== null && summary.p99Ms <= 500, `RTT p99 ${summary.p99Ms}`);
    assert.deepEqual(summary.missing, []); assert.deepEqual(summary.duplicates, []); assert.deepEqual(summary.unexpected, []); assert.deepEqual(summary.errors, []);
    assert.deepEqual((await snap()).echo.errors, []);
    assert(summary.maxJointMotion >= .001, 'No measured physical joint motion during load');
    if (camera) assert(summary.cameraHz >= 1.8 && summary.cameraHz <= 2, `Camera ${summary.cameraHz} Hz`);
    pass(gate, { duration, camera, motorHz, ...summary,
      environment: { visibility: environment.visible, focused: environment.focused, secure: environment.secure,
        crossOriginIsolated: environment.isolated, wakeLockHeld: environment.wakeLockHeld, wakeLockError: environment.wakeLockError, ...physicalEnvironment,
        host: { platform: os.platform(), release: os.release(), arch: os.arch(), cpu: os.cpus()[0]?.model,
          logicalCpus: os.cpus().length, memoryBytes: os.totalmem() } }, frequencyWindow: measured,
      sampleFile: gate.toLowerCase() + '-browser-samples.json', rawFile: gate.toLowerCase() + '-ros-raw.jsonl' });
    if (gate === 'LOAD-01') pass('E2E-01', { motorPublished: summary.motorPublished, measuredStates: summary.jointCount, standardRosMessages: true, productionPhysics: true });
  }
  await call('closeEcho'); await evaluate('__panda.sim.rosControl.local()');
  report.closed = await evaluate('__panda.sim.rosControl.clientSnapshot()');
}
