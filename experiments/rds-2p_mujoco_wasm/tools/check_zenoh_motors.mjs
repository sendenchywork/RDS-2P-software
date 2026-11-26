#!/usr/bin/env node
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { ExternalMotors } from "../src/sim/externalMotors.js";
import { MOTORS, motorRadiansToJointAngles, thetaFromUnits } from "../src/sim/motorAngles.js";

const read = path => readFileSync(new URL(path, import.meta.url), "utf8");
const xml = read("../assets/scenes/rds-2p_feetonly.mjcf");
const config = read("../../../ros_packages/src/ftservo_ros/config/config_example.yaml");
const actuators = [...xml.matchAll(/<position name="([^"]+)" joint="([^"]+)"[^>]+ctrlrange="([^"]+)"/g)].reverse();
const joints = [...xml.matchAll(/<joint name="([^"]+)" type="hinge"[^>]+range="([^"]+)"/g)];
assert.equal(actuators.length, 12);
assert.equal(joints.length, 12);

// Exercise independent actuator, joint, position and velocity indices.
const model = {
  actuator_trnid: actuators.flatMap(a => [joints.findIndex(j => j[1] === a[2]), -1]),
  actuator_ctrlrange: actuators.flatMap(a => a[3].split(" ").map(Number)),
  jnt_range: joints.flatMap(j => j[2].split(" ").map(Number)),
  jnt_type: joints.map(() => 3),
  jnt_qposadr: joints.map((_, i) => 7 + i),
  jnt_dofadr: joints.map((_, i) => 6 + i),
};
const mj = {
  mjtObj: { mjOBJ_JOINT: { value: 3 }, mjOBJ_ACTUATOR: { value: 19 } },
  mjtJoint: { mjJNT_HINGE: { value: 3 } },
  mj_name2id: (_, kind, name) => (kind === 3 ? joints : actuators).findIndex(row => row[1] === name),
};
const motors = new ExternalMotors(mj, model);
motors.capture(new Float64Array(12));
const inMotorOrder = () => motors.bindings.map(b => motors.ctrl[b.act]);
const command = (motor_id, target_position, fields = {}) => ({ motor_id, target_position, ...fields });
const send = (...commands) => motors.accept({ commands });
for (const m of MOTORS) {
  const section = config.split("\n  " + m.name + ":")[1].split(/\n  \w+:/)[0];
  const number = key => Number(section.match(new RegExp(key + ": (\\d+)"))[1]);
  assert.equal(number("id"), m.id);
  assert.equal(number("zero_offset_units"), m.zero);
  assert.deepEqual([number("min_position_units"), number("max_position_units")], m.limits);
  assert.equal(section.match(/reversed: (true|false)/)[1] === "true", m.reversed);
}

send(command(1, 0.37));
assert.deepEqual(inMotorOrder(), [-0.37, ...Array(11).fill(0)]);
const output = new Float64Array(12);
const axis = motors.bindings[0].act;
const dt = 0.002;
for (let n = 0; n < 100; n++) {
  const before = output[axis];
  motors.step(dt, output);
  assert.ok(output[axis] < before && before - output[axis] <= 0.9 * dt + 1e-12);
}
assert.ok(output[axis] > -0.37);
console.log("ID 1 ctrl at 0.2 s:", output[axis].toFixed(4));
send(command(1, -0.15));
for (let n = 0; n < 1500; n++) {
  const before = output[axis];
  motors.step(dt, output);
  assert.ok(Math.abs(output[axis] - before) <= 0.9 * dt + 1e-6);
}
assert.equal(output[axis], 0.15);
assert.ok(output.every((v, i) => i === axis || v === 0));
motors.capture(new Float64Array(12));
motors.step(dt, output);
assert.ok(output.every(v => v === 0));
send(command(1, 0.37));
const shinBefore = motors.theta[2];
send(command(2, 0.65));
assert.equal(motors.theta[2], shinBefore);
assert.notEqual(inMotorOrder()[2], 0);
send(command(3, 0.10), command(4, -0.2));
assert.equal(inMotorOrder()[0], -0.37);
assert.equal(inMotorOrder()[3], -0.2);
const positions = [0.2, 0.65, 0.1, -0.2, 0.65, 0.1, 0.2, 0.65, 0.1, -0.2, 0.65, 0.1];
send(...positions.map((target, i) => command(i + 1, target)).reverse());
assert.deepEqual(inMotorOrder(), Array.from(motorRadiansToJointAngles(positions)));

const prev = motors.ctrl.slice(), prevTheta = motors.theta.slice();
for (const invalid of [
  null, {}, { commands: [] }, { commands: [command(2, 0.7), command(13, 0)] },
  { commands: [command(2, 0.7), command(2, 0.8)] }, { commands: [command("1", 0)] },
  { commands: [{ motor_id: 1 }] }, { commands: [command(1, NaN)] }, { commands: [command(1, Infinity)] },
  { commands: [command(1, "0.1")] }, { commands: [command(1, 0, { mode: "velocity" })] },
  { commands: [command(1, 0, { target_velocity: 0.1 })] },
  { commands: [command(1, 0, { target_acceleration: 1 })] },
  { commands: [command(1, 0, { ignore_limits: true })] },
  { commands: [command(1, 0, { ignore_limits: 0 })] },
  { commands: [command(4, thetaFromUnits(MOTORS[3].limits[1] + 1, MOTORS[3]))] },
  { commands: [command(1, 0), command(2, 0), command(3, 1.4)] }, // linked knee exceeds MJCF
  { header: { stamp: { sec: 0, nanosec: 1e9 }, frame_id: "" }, commands: [command(1, 0)] },
]) {
  assert.throws(() => motors.accept(invalid));
  assert.deepEqual(motors.ctrl, prev);
  assert.deepEqual(motors.theta, prevTheta);
}
motors.capture(motors.ctrl);
send(command(2, 0.7));
assert.ok(Math.abs(motors.theta[2] - 0.1) < 1e-7);
const state = motors.jointState({ time: 1.25, qpos: Array.from({ length: 19 }, (_, i) => i),
  qvel: Array.from({ length: 18 }, (_, i) => -i) });
assert.equal(state.time, 1.25);
assert.deepEqual(state.position, model.jnt_qposadr);
assert.deepEqual(state.velocity, model.jnt_dofadr.map(v => -v));
assert.deepEqual(state.name, MOTORS.map(m => m.name + "_joint"));
console.log("OK: ROS mapping, 12 motors, coupled partial updates, atomic rejection, qpos/qvel addresses");
