import { bindRosTopics } from '../ros/topicBindings.js';
import { motorBindings } from './rosBindings.js';

export function createRosMotorControl(sim, client, { onChange, onError, canArm = () => true } = {}) {
  if (sim.onExternalStep) throw new Error('External controller already attached');
  let state = 'LOCAL', enabled = false, closed = false, epoch = 0, binding, pending, linkLost = false, lastError = null;
  const metrics = { accepted: 0, rejected: 0, coalesced: 0, applied: 0, ignored: 0 };
  const closingBindings = new Set();
  function snapshot() { return { state, enabled, connected: client.snapshot().state === 'CONNECTED', epoch,
    pending: Boolean(pending), pendingTargets: pending ? Array.from(pending.ctrl) : null,
    subscription: Boolean(binding), lastError, metrics: { ...metrics } }; }
  function notify() { try { onChange?.(snapshot()); } catch {} }
  function report(error) { lastError = error.message; try { onError?.(error); } catch {} }
  function discard() {
    epoch++; pending = undefined;
    const old = binding; binding = undefined;
    if (old) {
      const task = old.close().catch(report); closingBindings.add(task);
      task.finally(() => closingBindings.delete(task));
    }
    sim.externalMotors?.capture(sim.data.ctrl);
  }
  async function waiting() {
    discard();
    const token = epoch;
    if (!enabled || closed) return;
    if (sim.paused) { state = 'PAUSED'; notify(); return; }
    if (client.snapshot().state !== 'CONNECTED' || linkLost) { state = 'LINK_LOST'; notify(); return; }
    state = 'WAITING_COMMAND'; notify();
    try {
      const next = await bindRosTopics(client, motorBindings(message => {
        if (token !== epoch || closed) { metrics.ignored++; return; }
        accept(message);
      }, error => { metrics.rejected++; report(error); notify(); }));
      if (token !== epoch || closed) await next.close();
      else { binding = next; notify(); }
    } catch (error) {
      if (token === epoch && !closed) { discard(); linkLost = true; state = 'LINK_LOST'; report(error); notify(); }
    }
  }
  function accept(message) {
    if (!enabled || closed || sim.paused || !['WAITING_COMMAND', 'ACTIVE'].includes(state) || client.snapshot().state !== 'CONNECTED') {
      throw new Error('Motor control is not armed');
    }
    // Only one validated pending target state. Partial groups accumulate against this state.
    const prepared = sim.externalMotors.prepare(message, pending ?? sim.externalMotors);
    if (pending) metrics.coalesced++;
    pending = prepared;
    metrics.accepted++; lastError = null; state = 'ACTIVE'; notify();
  }
  function step(dt) {
    if (closed || sim.paused || state !== 'ACTIVE') return;
    if (pending) { sim.externalMotors.applyPrepared(pending); pending = undefined; metrics.applied++; }
    sim.externalMotors.step(dt, sim.data.ctrl);
  }
  function lifecycle(event) {
    if (!enabled) return;
    if (event === 'local') { enabled = false; discard(); linkLost = false; state = 'LOCAL'; notify(); }
    else if (event === 'pause') { discard(); state = 'PAUSED'; notify(); }
    else if (event === 'resume' || event === 'reset') void waiting();
  }
  sim.onExternalStep = step;
  sim.onExternalCommand = accept;
  sim.onExternalLifecycle = lifecycle;
  const removeListener = client.onState(connection => {
    if (!enabled || closed) return;
    if (connection.state !== 'CONNECTED') {
      discard(); linkLost = true; state = sim.paused ? 'PAUSED' : 'LINK_LOST'; notify();
    } else notify(); // Recovery never rearms motion automatically.
  });
  return Object.freeze({
    snapshot,
    accept,
    linkLost(reason = 'ROS2DDS bridge is unavailable') {
      if (!enabled || closed) return;
      discard(); linkLost = true; state = sim.paused ? 'PAUSED' : 'LINK_LOST';
      report(new Error(reason)); notify();
    },
    async arm() {
      if (closed) throw new Error('Motor controller is closed');
      if (client.snapshot().state !== 'CONNECTED') throw new Error('Connect before arming motor control');
      if (!canArm()) throw new Error('ROS2DDS bridge is unavailable');
      if (!enabled) { sim.setExternalControl(true); enabled = true; }
      linkLost = false; await waiting();
    },
    async local() {
      enabled = false; discard(); sim.setExternalControl(false); linkLost = false; state = 'LOCAL'; notify();
      await Promise.all([...closingBindings]);
    },
    async close() {
      if (closed) return;
      enabled = false; discard(); closed = true; removeListener(); sim.setExternalControl(false);
      sim.onExternalStep = null; sim.onExternalCommand = null; sim.onExternalLifecycle = null;
      state = 'LOCAL'; await Promise.all([...closingBindings]);
    },
  });
}
