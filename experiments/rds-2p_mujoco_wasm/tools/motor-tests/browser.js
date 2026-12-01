import { restore, message } from './fixtures-browser.js';
export async function installMotorTests() {
  const sim = window.__panda.sim;
  const fixture = await (await fetch('./tools/motor-tests/fixtures.json')).json();
  sim.renderer.setAnimationLoop(null);
  const control = () => sim.rosControl.controller();
  const snapshot = () => ({ ...control().snapshot(), ctrl: Array.from(sim.data.ctrl),
    theta: Array.from(sim.externalMotors?.theta ?? []), targets: Array.from(sim.externalMotors?.ctrl ?? []),
    ramp: Array.from(sim.externalMotors?.ramp ?? []), applied: Array.from(sim.externalMotors?.applied ?? []),
    qpos: Array.from(sim.data.qpos), qvel: Array.from(sim.data.qvel), time: sim.data.time });
  window.motorTest = {
    fixture, snapshot,
    async resetFixture() {
      await control().local(); restore(sim, fixture.initial); sim.setPaused(false);
      await control().arm(); return snapshot();
    },
    advance(count) { for (let i = 0; i < count; i++) sim.stepPhysics(); return snapshot(); },
    async arm() { await control().arm(); return snapshot(); },
    pause() { sim.setPaused(true); return snapshot(); },
    resume() { sim.setPaused(false); return snapshot(); },
    resetHome() { document.getElementById('btn-reset').click(); return snapshot(); },
    async local() { await control().local(); return sim.rosControl.snapshot(); },
    localInterference() {
      const before = snapshot();
      document.getElementById('btn-pose-center').click();
      sim.setLiveAngles(Array(12).fill(0));
      sim.player.play([{ type: 'pose', name: 'position_1', blend: 0, hold: 1 }]);
      sim.player.startPolicy({ vx: 0.1 });
      sim.player.disableTorque(); sim.player.relaxLimits(true); sim.player.tick(0.1);
      return { before, after: snapshot(), torqueOff: sim.player.isTorqueOff(), relaxed: sim.player.limitRelaxed };
    },
    localRestored() {
      const before = Array.from(sim.data.ctrl);
      sim.setLiveAngles(Array(12).fill(0.1));
      for (let i = 0; i < 300; i++) sim.stepPhysics();
      return { before, after: Array.from(sim.data.ctrl) };
    },
    invalidDirect() {
      const before = snapshot(); let rejected = 0;
      for (const invalid of [message([{ motor_id: '1', target_position: 0 }]), message([{ motor_id: 1, target_position: '0.1' }])]) {
        try { sim.acceptMotorCommands(invalid); } catch { rejected++; }
      }
      return { rejected, before, after: snapshot() };
    },
    disconnectSnapshot: () => sim.rosControl.clientSnapshot(),
  };
  return { fixtureCount: fixture.individual.length };
}
