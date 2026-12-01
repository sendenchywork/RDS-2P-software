import { installMotorTests } from './browser.js';

export async function installFaultTests() {
  await installMotorTests();
  const sim = window.__panda.sim;
  const originalGravity = Array.from(sim.model.opt.gravity);
  const echo = { received: [], errors: [], publisher: null, subscriber: null };
  let frequency, wakeLock, wakeLockError;
  const client = () => sim.rosControl.client();
  window.faultTest = {
    async installEcho() {
      await this.closeEcho();
      echo.publisher = await client().publisher({ topic: 'acceptance/ack', type: 'std_msgs/msg/String', profile: 'test_reliable' });
      echo.subscriber = await client().subscribe({ topic: 'acceptance/roundtrip', type: 'std_msgs/msg/String', profile: 'test_reliable',
        async onMessage(message) {
          if (echo.received.length >= 8192) throw new Error('Test echo buffer overflow');
          echo.received.push(message.data);
          await echo.publisher.publish(message);
        }, onError(error) { echo.errors.push({ code: error.code, message: error.message }); } });
      return this.snapshot();
    },
    async closeEcho() { await echo.subscriber?.close(); await echo.publisher?.close(); echo.subscriber = echo.publisher = null; },
    resetEcho() { echo.received.length = 0; echo.errors.length = 0; },
    snapshot() { return { motor: sim.rosControl.controller() ? motorTest.snapshot() : { ...sim.rosControl.snapshot(), ctrl: Array.from(sim.data.ctrl), time: sim.data.time }, client: sim.rosControl.clientSnapshot(),
      feedback: sim.rosControl.feedbackSnapshot(), bridge: sim.rosControl.bridgeSnapshot?.(),
      echo: { received: [...echo.received], errors: [...echo.errors] },
      visible: document.visibilityState, focused: document.hasFocus(), isolated: crossOriginIsolated, secure: isSecureContext,
      wakeLockHeld: Boolean(wakeLock && !wakeLock.released), wakeLockError }; },
    async offlinePublish() { try { await echo.publisher.publish({ data: 'must-not-replay' }); return 'ACCEPTED'; } catch (error) { return error.code; } },
    async resourceCycles(count = 100) {
      const before = await client().diagnostics();
      for (let i = 0; i < count; i++) {
        const item = await client().subscribe({ topic: 'acceptance/cycle', type: 'std_msgs/msg/String', profile: 'test_reliable', onMessage() {} });
        await item.close(); await item.close();
      }
      return { before, after: await client().diagnostics() };
    },
    async diagnostics() { return client().diagnostics(); },
    async normalEnvironment() {
      sim.renderer.setAnimationLoop(null);
      sim.model.opt.gravity.set(originalGravity);
      sim.resetToHome();
      sim.setPaused(false);
      await sim.rosControl.arm();
      return { gravity: Array.from(sim.model.opt.gravity), timestep: sim.model.opt.timestep,
        initialQpos: Array.from(sim.data.qpos), initialQvel: Array.from(sim.data.qvel), initialCtrl: Array.from(sim.data.ctrl) };
    },
    beginFrequency(duration) {
      const token = frequency = { warm: null, end: null };
      const point = () => ({ time: performance.now(), accepted: sim.rosControl.snapshot().metrics.accepted });
      setTimeout(() => { if (frequency === token) token.warm = point(); }, 10000);
      setTimeout(() => { if (frequency === token) token.end = point(); }, duration * 1000);
    },
    frequency: () => frequency,
    async startRendering() {
      // Keep the visible benchmark screen active without changing OS power settings.
      // https://developer.chrome.com/docs/capabilities/web-apis/wake-lock
      if (navigator.wakeLock) {
        try { wakeLock = await navigator.wakeLock.request('screen'); } catch (error) { wakeLockError = error.message; }
      }
      sim.simClockMs = performance.now(); sim.setPaused(false); sim.renderer.setAnimationLoop(time => sim.render(time));
    },
    async stopRendering() { sim.renderer.setAnimationLoop(null); await wakeLock?.release(); wakeLock = null; },
    camera(enabled) { const item = document.getElementById('zenoh-camera'); if (item.checked !== enabled) item.click(); return item.checked; },
  };
  return faultTest.snapshot();
}
