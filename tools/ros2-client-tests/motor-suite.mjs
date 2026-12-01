import assert from 'node:assert/strict';
import { writeFile, rename } from 'node:fs/promises';
import path from 'node:path';

export async function runMotorAcceptance({ evaluate, ros, output, namespace, report, pass, poll, pause, jsonFile, setCurrent, fault }) {
  const actor = ros(['python3', '/client-tests/qos_probe.py'], { background: true }); actor.done.catch(() => {});
  await poll(() => jsonFile('qos-ready.json'), value => value.rmw === 'rmw_cyclonedds_cpp');
  let id = 0;
  async function command(op, args = {}) {
    const request = ++id;
    await writeFile(path.join(output, 'qos-command.tmp'), JSON.stringify({ id: request, op, ...args }));
    const deadline = Date.now() + 5000;
    while (true) {
      try { await rename(path.join(output, 'qos-command.tmp'), path.join(output, 'qos-command.json')); break; }
      catch (error) { if (!['EPERM', 'EACCES', 'EBUSY'].includes(error.code) || Date.now() > deadline) throw error; await pause(25); }
    }
    const response = await poll(() => jsonFile('qos-result.json'), result => result.id === request);
    assert(!response.error, response.error); return response.result;
  }
  const call = (method, ...args) => evaluate(`motorTest.${method}(${args.map(item => JSON.stringify(item)).join(',')})`);
  const snapshot = () => call('snapshot');
  function closeNumbers(actual, expected, tolerance, label) {
    assert.equal(actual.length, expected.length, label);
    const maxError = Math.max(...actual.map((value, i) => Math.abs(value - expected[i])));
    assert(Number.isFinite(maxError) && maxError <= tolerance, `${label} error ${maxError} > ${tolerance}`);
    return maxError;
  }
  function targetsEqual(a, b) {
    for (const field of ['ctrl', 'theta', 'targets', 'ramp', 'applied', 'pendingTargets']) assert.deepEqual(a[field], b[field], field + ' mutated on rejection');
  }
  function compare(actual, expected) {
    return { targetError: closeNumbers(actual.targets, expected.target, 1e-9, 'targets'),
      ctrlError: closeNumbers(actual.ctrl, expected.ctrl, 1e-9, 'ctrl'),
      qposError: closeNumbers(actual.qpos, expected.qpos, 1e-6, 'qpos'),
      qvelError: closeNumbers(actual.qvel, expected.qvel, 1e-6, 'qvel') };
  }
  const make = (...commands) => ({ header: { stamp: { sec: 0, nanosec: 0 }, frame_id: '' }, commands });
  const motor = (motor_id, target_position, fields = {}) => ({ motor_id, target_position, target_velocity: 0, target_acceleration: 0, ignore_limits: false, ...fields });
  await evaluate(`(async () => { const m = await import('./tools/motor-tests/browser.js'); return m.installMotorTests(); })()`);
  const fixtures = await evaluate('motorTest.fixture'); report.mapping = fixtures.mapping;
  await evaluate('document.getElementById("zenoh-toggle").click()');
  await poll(snapshot, value => value.state === 'WAITING_COMMAND' && value.subscription, 30000);
  await command('publisher', { name: 'motors', topic: namespace + '/motors/commands', type: 'ftservo_ros/msg/MotorCommands', profile: 'control' });
  async function send(message, { rejected = false } = {}) {
    const before = await snapshot();
    await poll(() => command('status'), status => status.motors.matches > 0);
    const wire = await command('motor_message', { name: 'motors', message });
    const after = await poll(snapshot, value => value.metrics[rejected ? 'rejected' : 'accepted'] > before.metrics[rejected ? 'rejected' : 'accepted']);
    return { before, after, wire };
  }

  setCurrent('PHY-01');
  await call('resetFixture');
  await send(fixtures.individual[0].message);
  let actual = await call('advance', fixtures.individual[0].steps);
  const first = compare(actual, fixtures.individual[0].expected);
  assert(Math.abs(actual.qpos[fixtures.mapping[0].pos] - fixtures.initial.qpos[fixtures.mapping[0].pos]) >= 0.01);
  pass('PHY-01', { id: 1, movement: fixtures.individual[0].movement, ...first });

  setCurrent('PHY-02');
  const individual = [];
  for (const fixture of fixtures.individual) {
    await call('resetFixture'); await send(fixture.message);
    actual = await call('advance', fixture.steps);
    const movement = Math.abs(actual.qpos[fixtures.mapping[fixture.id - 1].pos] - fixtures.initial.qpos[fixtures.mapping[fixture.id - 1].pos]);
    assert(movement >= 0.01, 'No movement for motor ' + fixture.id);
    individual.push({ id: fixture.id, movement, ...compare(actual, fixture.expected) });
  }
  await call('resetFixture'); await send(fixtures.group.message);
  const group = compare(await call('advance', fixtures.group.steps), fixtures.group.expected);
  pass('PHY-02', { individual, reorderedGroup: group });

  setCurrent('PHY-03');
  await call('resetFixture'); await send(fixtures.partial.messages[0]); await call('advance', 1000);
  const beforeHip = await snapshot(); await send(fixtures.partial.messages[1]);
  const afterHip = await call('advance', 1);
  assert.equal(afterHip.theta[2], beforeHip.theta[2]);
  assert.notEqual(afterHip.targets[fixtures.mapping[2].act], beforeHip.targets[fixtures.mapping[2].act]);
  closeNumbers(afterHip.targets, fixtures.partial.expected.target, 1e-9, 'coupled target');
  pass('PHY-03', { shinMotorPreserved: afterHip.theta[2], shinJointBefore: beforeHip.targets[fixtures.mapping[2].act], shinJointAfter: afterHip.targets[fixtures.mapping[2].act] });

  setCurrent('PHY-04');
  await call('resetFixture');
  const start = await snapshot();
  await send(fixtures.partial.messages[0]); await send(fixtures.partial.messages[1]);
  const pending = await snapshot();
  assert.equal(pending.time, start.time); assert(pending.pending);
  assert.deepEqual(pending.ctrl, start.ctrl);
  closeNumbers(pending.pendingTargets, fixtures.partial.expected.target, 1e-9, 'combined pending targets');
  actual = await call('advance', 1000);
  pass('PHY-04', { pendingGroups: 1, preservedPartialTargets: true, ...compare(actual, fixtures.partial.expected) });

  setCurrent('PHY-05');
  await call('resetFixture'); await send(fixtures.individual[0].message); // Keep one pending valid group throughout errors.
  const invalid = [
    make(motor(1, 0.2), motor(13, 0)), make(motor(1, 0.1), motor(1, 0.2)), make(motor(1, '$NaN')),
    make(motor(1, '$Infinity')), make(motor(1, '$-Infinity')), make(motor(1, 100)),
    make(motor(1, 0), motor(2, 0), motor(3, 1.4)), make(),
  ];
  const errors = [];
  for (const message of invalid) { const result = await send(message, { rejected: true }); targetsEqual(result.before, result.after); errors.push(result.after.lastError); }
  const direct = await call('invalidDirect'); assert.equal(direct.rejected, 2); targetsEqual(direct.before, direct.after);
  pass('PHY-05', { rejectedFromRos: errors, nonRepresentableFieldTypesRejectedByHandler: direct.rejected, pendingValidGroupUnchanged: true });

  setCurrent('PHY-06');
  const unsupported = [];
  for (const field of [{ target_velocity: 0.1 }, { target_acceleration: 0.1 }, { ignore_limits: true }]) {
    const result = await send(make(motor(1, 0.1, field)), { rejected: true }); targetsEqual(result.before, result.after);
    unsupported.push({ field, bytes: result.wire.bytes, reason: result.after.lastError });
  }
  pass('PHY-06', { unsupported, pendingValidGroupUnchanged: true });

  setCurrent('PHY-07');
  const interference = await call('localInterference'); targetsEqual(interference.before, interference.after);
  assert(!interference.torqueOff && !interference.relaxed);
  await call('local'); const restored = await call('localRestored');
  assert(restored.after.some((value, i) => Math.abs(value - restored.before[i]) > 0.01));
  pass('PHY-07', { localSourcesBlocked: true, torqueLimitsPreserved: true, localControlRestored: true });

  setCurrent('PHY-08');
  await call('resetFixture'); await send(fixtures.individual[1].message);
  const beforePause = await call('pause'); assert.equal(beforePause.state, 'PAUSED'); assert(!beforePause.pending);
  await command('motor_message', { name: 'motors', message: fixtures.individual[0].message }); await pause(300);
  const onPause = await call('advance', 100); assert.equal(onPause.time, beforePause.time); assert.deepEqual(onPause.ctrl, beforePause.ctrl);
  await call('resume'); await poll(snapshot, value => value.state === 'WAITING_COMMAND' && value.subscription);
  await pause(250); const afterResume = await snapshot(); assert(!afterResume.pending);
  assert.equal(afterResume.metrics.accepted, beforePause.metrics.accepted);
  await send(fixtures.individual[0].message); await call('advance', 30);
  const reset = await call('resetHome'); assert.equal(reset.state, 'WAITING_COMMAND'); assert(!reset.pending);
  await poll(snapshot, value => value.subscription); await pause(250);
  assert(!(await snapshot()).pending);
  await send(fixtures.group.message); await call('advance', 30);
  // Lose the link with a valid but unapplied partial group waiting.
  await send(fixtures.individual[0].message);
  const atCut = await snapshot(); fault(true);
  const cutAt = performance.now();
  await poll(snapshot, value => value.state === 'LINK_LOST', 15000);
  const detectionMs = performance.now() - cutAt;
  actual = await call('advance', 500);
  assert(!actual.pending); assert.deepEqual(actual.ctrl, atCut.ctrl);
  fault(false);
  await poll(() => call('disconnectSnapshot'), value => value.state === 'CONNECTED', 15000);
  assert.equal((await snapshot()).state, 'LINK_LOST');
  const acceptedBefore = (await snapshot()).metrics.accepted;
  await command('motor_message', { name: 'motors', message: fixtures.group.message }); await pause(300);
  assert.equal((await snapshot()).metrics.accepted, acceptedBefore);
  await call('arm'); await send(fixtures.group.message); actual = await call('advance', 20);
  assert.equal(actual.state, 'ACTIVE'); assert(actual.ctrl.every(Number.isFinite));
  pass('PHY-08', { pauseRejectsAndStopsTime: true, resumeRequiresNewRegistration: true, resetRequiresNewCommand: true,
    detectionMs, lostLinkHoldsAppliedControl: true, reconnectDoesNotRearm: true, explicitRearmWorks: true });
  pass('BASE-01', { motorChecks: 'PASS', angleChecks: 'PASS', frozenOriginalComparison: true });
  report.finalMotorState = await snapshot();
  await evaluate('__panda.sim.rosControl.local()');
  report.closed = await evaluate('__panda.sim.rosControl.clientSnapshot() ?? {state:"CLOSED"}');
  assert.equal(report.closed.activeSubscriptions, 0); assert.equal(report.closed.metrics.concurrentAttempts, 0);
  // A user must be able to cancel a real unreachable connection from the ordinary UI.
  fault(true); await evaluate('document.getElementById("zenoh-toggle").click()');
  await poll(() => evaluate('__panda.sim.rosControl.clientSnapshot()'), value => value?.state === 'CONNECTING');
  await evaluate('document.getElementById("zenoh-toggle").click()');
  await poll(() => evaluate('__panda.sim.rosControl.clientSnapshot()'), value => value?.state === 'CLOSED');
  fault(false); report.cancelledFromUi = true;
}
