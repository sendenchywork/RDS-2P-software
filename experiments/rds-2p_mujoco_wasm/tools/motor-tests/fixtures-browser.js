import { ExternalMotors } from './baseline/externalMotors.js';
import { MOTORS, motorRadiansToJointAngles, thetaFromUnits } from './baseline/motorAngles.js';

const command = (motor_id, target_position) => ({ motor_id, target_position, target_velocity: 0, target_acceleration: 0, ignore_limits: false });
export const message = commands => ({ header: { stamp: { sec: 0, nanosec: 0 }, frame_id: '' }, commands });
export function restore(sim, fixture) {
  const { mujoco: mj, model, data } = sim;
  mj.mj_resetData(model, data);
  model.opt.gravity.set(fixture.gravity);
  data.qpos.set(fixture.qpos); data.qvel.set(fixture.qvel); data.ctrl.set(fixture.ctrl);
  data.qfrc_applied.fill(0); data.xfrc_applied.fill(0);
  mj.mj_forward(model, data);
}
export function baselineRun(sim, initial, messages, steps = 1000) {
  const data = new sim.mujoco.MjData(sim.model);
  const temporary = { mujoco: sim.mujoco, model: sim.model, data };
  restore(temporary, initial);
  const motors = new ExternalMotors(sim.mujoco, sim.model);
  motors.capture(data.ctrl);
  for (const msg of messages) motors.accept(msg);
  const target = Array.from(motors.ctrl), theta = Array.from(motors.theta);
  for (let i = 0; i < steps; i++) { motors.step(sim.model.opt.timestep, data.ctrl); sim.mujoco.mj_step(sim.model, data); }
  const result = { target, theta, ctrl: Array.from(data.ctrl), qpos: Array.from(data.qpos), qvel: Array.from(data.qvel) };
  data.delete?.();
  return result;
}
export function generateFixtures(sim) {
  sim.renderer.setAnimationLoop(null); sim.setPaused(true); sim.player.stop(); sim.player.enableTorque();
  const { mujoco: mj, model, data } = sim;
  mj.mj_resetData(model, data); data.qpos.set(model.qpos0); data.qvel.fill(0);
  data.qpos[2] += 1; // Hovering initial test pose; no floor/contact disturbance on the robot.
  model.opt.gravity.fill(0);
  const original = new ExternalMotors(mj, model);
  const nominal = MOTORS.map(motor => thetaFromUnits((motor.min + motor.max) / 2, motor));
  const q = motorRadiansToJointAngles(nominal);
  for (let i = 0; i < 12; i++) {
    const { act, pos, lo, hi } = original.bindings[i];
    if (!(q[i] >= lo && q[i] <= hi)) throw new Error('Initial pose out of range: ' + i);
    data.ctrl[act] = q[i]; data.qpos[pos] = q[i];
  }
  mj.mj_forward(model, data);
  const initial = { gravity: [0, 0, 0], qpos: Array.from(data.qpos), qvel: Array.from(data.qvel), ctrl: Array.from(data.ctrl) };
  original.capture(data.ctrl);
  const mapping = MOTORS.map((motor, i) => ({ id: motor.id, joint: motor.name + '_joint', ...original.bindings[i],
    motorRange: motor.limits.map(value => thetaFromUnits(value, motor)).sort((a, b) => a - b) }));
  const individual = [];
  for (let i = 0; i < 12; i++) {
    const [lo, hi] = mapping[i].motorRange, margin = (hi - lo) * 0.1;
    let fixture;
    for (const delta of [0.2, -0.2, 0.35, -0.35, 0.5, -0.5]) {
      const target = original.theta[i] + delta;
      if (!(target >= lo + margin && target <= hi - margin)) continue;
      try {
        const msg = message([command(i + 1, target)]);
        const expected = baselineRun(sim, initial, [msg]);
        const movement = Math.abs(expected.qpos[mapping[i].pos] - initial.qpos[mapping[i].pos]);
        if (movement >= 0.01) { fixture = { id: i + 1, message: msg, steps: 1000, movement, expected }; break; }
      } catch { /* Try another target inside the same frozen physical calibration. */ }
    }
    if (!fixture) throw new Error('No moving baseline fixture for motor ' + (i + 1));
    individual.push(fixture);
  }
  const group = message([0.2, 0.65, 0.1, -0.2, 0.65, 0.1, 0.2, 0.65, 0.1, -0.2, 0.65, 0.1].map((value, i) => command(i + 1, value)).reverse());
  const partial = [message([command(3, 0.1)]), message([command(2, 0.65)])];
  return { formatVersion: 1, reference: 'f9f6967 original motor implementation', timestep: model.opt.timestep,
    initial, mapping, individual, group: { message: group, steps: 1000, expected: baselineRun(sim, initial, [group]) },
    partial: { messages: partial, expected: baselineRun(sim, initial, partial) } };
}
