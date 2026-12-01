// This module is injected only by the acceptance runner; no production imports it.
export async function installFeedbackTests() {
  const sim = window.__panda.sim;
  const fixture = await (await fetch('./tools/motor-tests/fixtures.json')).json();
  const { restore } = await import('./tools/motor-tests/fixtures-browser.js');
  sim.renderer.setAnimationLoop(null);
  let records = [], count = 0;
  const feedback = () => sim.rosControl.feedback();
  function observe() {
    feedback().onPublication = (kind, message, measurement) => {
      records.push({ kind, message: { ...message, ...(kind === 'image' ? { data: Array.from(message.data) } : {}) }, measurement: structuredClone(measurement) });
      if (records.length > 128) records.shift();
      count++;
    };
  }
  function snapshot() {
    return { time: sim.data.time, qpos: Array.from(sim.data.qpos), qvel: Array.from(sim.data.qvel), ctrl: Array.from(sim.data.ctrl),
      targets: Array.from(sim.externalMotors?.ctrl ?? []), motor: sim.rosControl.snapshot(), feedback: feedback()?.snapshot(),
      client: sim.rosControl.clientSnapshot(), bridge: sim.rosControl.bridgeSnapshot(), paused: sim.paused, observed: count };
  }
  window.feedbackTest = {
    fixture, snapshot, observe,
    records: () => records,
    clear() { records = []; count = 0; },
    async resetFixture() {
      await sim.rosControl.controller().local();
      restore(sim, fixture.initial); sim.onSimulationReset?.(); sim.setPaused(false);
      await sim.rosControl.controller().arm();
      return snapshot();
    },
    advance(count) { for (let i = 0; i < count; i++) sim.stepPhysics(); return snapshot(); },
    skipTime(seconds) { sim.data.time += seconds; sim.stepPhysics(); return snapshot(); },
    pause() { sim.setPaused(true); return snapshot(); },
    resume() { sim.setPaused(false); return snapshot(); },
    resetHome() { document.getElementById('btn-reset').click(); return snapshot(); },
    async camera(enabled) {
      await feedback().setCameraEnabled(enabled);
      return snapshot();
    },
    visionSnapshot() { const p = window.__visionPipeline; return { paused: p?.paused, leases: p?.captureUsers.size }; },
    async capture() {
      // Render the actual scene with no extra physical step, then use its robot camera.
      sim.simClockMs = performance.now(); sim.render(sim.simClockMs);
      await window.__vision.ensureStarted();
      if (!sim.paused && feedback().snapshot().cameraEnabled) {
        const previous = records.filter(item => item.kind === 'image').length;
        const deadline = performance.now() + 10000;
        while (records.filter(item => item.kind === 'image').length === previous) {
          if (performance.now() > deadline) throw new Error('Actual camera did not publish a frame');
          await new Promise(resolve => setTimeout(resolve, 20));
        }
      }
      return snapshot();
    },
    tint(color) {
      sim.scene.traverse(object => {
        for (const material of [object.material].flat().filter(Boolean)) material.color?.set(color);
      });
      sim.scene.background?.set?.(color);
    },
    render() { sim.simClockMs = performance.now(); sim.render(sim.simClockMs); return snapshot(); },
    async close() { await window.__visionPipeline?.dispose(); return sim.rosControl.local(); },
  };
  return { mapping: fixture.mapping, timestep: fixture.timestep };
}
