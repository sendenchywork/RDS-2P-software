import {
  AXIS_ROTATE, MOTORS, REVERSED_AXIS, motorRadiansToJointAngles,
  shinJointAngle, thetaFromUnits,
} from "./motorAngles.js";

const EPS = 1e-8;
// Joint-space reference speed (rad/s) and smoothing time (simulation seconds).
const REFERENCE_SPEED = 0.9;
const SMOOTHING_TIME = 0.12;
const JOINT_NAMES = MOTORS.map(m => m.name + "_joint");
const BY_ID = new Map(MOTORS.map((m, i) => [m.id, i]));
const MOTOR_RANGES = MOTORS.map(m =>
  m.limits.map(u => thetaFromUnits(u, m)).sort((a, b) => a - b));

function fields(object, allowed, label) {
  if (!object || typeof object !== "object" || Array.isArray(object)) {
    throw new Error(label + " должен быть объектом");
  }
  for (const key of Object.keys(object)) {
    if (!allowed.includes(key)) throw new Error(label + ": неизвестное поле " + key);
  }
}

function validateHeader(header) {
  fields(header, ["stamp", "frame_id"], "header");
  if (typeof header.frame_id !== "string") throw new Error("Некорректный header.frame_id");
  fields(header.stamp, ["sec", "nanosec"], "header.stamp");
  const { sec, nanosec } = header.stamp;
  if (!Number.isInteger(sec) || sec < -2147483648 || sec > 2147483647 ||
      !Number.isInteger(nanosec) || nanosec < 0 || nanosec >= 1e9) {
    throw new Error("Некорректное время header.stamp");
  }
}

// A local animation can leave the knee outside the calibrated slider interval.
// Find a root on the physical motor interval, preferring the normal working pose.
// An unreachable local knee remains unknown until its motor is explicitly set.
function inferShin(i, hip, joint) {
  const [lo, hi] = MOTOR_RANGES[i];
  const motor = MOTORS[i];
  const neutral = thetaFromUnits((motor.min + motor.max) / 2, motor);
  const error = angle => shinJointAngle(i, hip, angle, true) - joint;
  let best = NaN;
  let left = lo, fl = error(lo);
  for (let n = 1; n <= 64; n++) {
    const right = lo + (hi - lo) * n / 64;
    const fr = error(right);
    if (fl * fr <= 0) {
      let a = left, b = right;
      for (let k = 0; k < 32; k++) {
        const mid = (a + b) / 2;
        if (fl * error(mid) <= 0) b = mid;
        else a = mid;
      }
      const root = (a + b) / 2;
      if (Math.abs(error(root)) <= EPS &&
          (!Number.isFinite(best) || Math.abs(root - neutral) < Math.abs(best - neutral))) best = root;
    }
    left = right;
    fl = fr;
  }
  return best;
}

export class ExternalMotors {
  constructor(mj, model) {
    this.bindings = JOINT_NAMES.map(name => {
      const joint = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT.value, name);
      const act = mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR.value, name + "_ctrl");
      if (act < 0 || joint < 0 || model.actuator_trnid[2 * act] !== joint ||
          model.jnt_type[joint] !== mj.mjtJoint.mjJNT_HINGE.value) {
        throw new Error("В модели отсутствует привод сустава " + name);
      }
      const lo = Math.max(model.actuator_ctrlrange[2 * act], model.jnt_range[2 * joint]);
      const hi = Math.min(model.actuator_ctrlrange[2 * act + 1], model.jnt_range[2 * joint + 1]);
      return { act, lo, hi, pos: model.jnt_qposadr[joint], vel: model.jnt_dofadr[joint] };
    });
  }

  capture(ctrl) {
    this.ctrl = Float64Array.from(ctrl);
    this.theta = new Float64Array(MOTORS.length);
    this.bindings.forEach(({ act, lo, hi }, i) => {
      const q = Math.min(hi, Math.max(lo, ctrl[act]));
      this.ctrl[act] = q;
      this.theta[i] = i % 3 === 2 ? inferShin(i, this.theta[i - 1], q)
        : (q - AXIS_ROTATE[i]) * (REVERSED_AXIS[i] ? -1 : 1);
    });
    this.ramp = this.ctrl.slice();
    this.applied = this.ctrl.slice();
  }

  // The rate-limited reference stays inside the validated joint range.
  // Filtering the ramp rounds both ends and preserves velocity on retargeting.
  step(dt, output) {
    const maxStep = REFERENCE_SPEED * dt;
    const blend = -Math.expm1(-dt / SMOOTHING_TIME);
    for (const { act } of this.bindings) {
      const target = this.ctrl[act];
      const delta = target - this.ramp[act];
      this.ramp[act] = Math.abs(delta) <= maxStep ? target
        : this.ramp[act] + Math.sign(delta) * maxStep;
      this.applied[act] += blend * (this.ramp[act] - this.applied[act]);
      if (this.ramp[act] === target && Math.abs(target - this.applied[act]) < 1e-6) {
        this.applied[act] = target;
      }
      output[act] = this.applied[act];
    }
  }

  accept(message) {
    this.applyPrepared(this.prepare(message));
  }

  // Validate against the latest accepted goals without advancing or changing the ramp.
  prepare(message, state = this) {
    fields(message, ["header", "commands"], "MotorCommands");
    if (message.header !== undefined) validateHeader(message.header);
    const batch = message.commands;
    if (!Array.isArray(batch) || batch.length === 0 || batch.length > MOTORS.length) {
      throw new Error("Ожидается массив commands из 1–12 элементов");
    }

    const theta = state.theta.slice();
    const seen = new Set();
    const affected = new Set();
    for (const command of batch) {
      fields(command, ["motor_id", "target_position", "target_velocity", "target_acceleration", "ignore_limits"], "MotorCommand");
      const { motor_id: id, target_position: target, target_velocity = 0,
        target_acceleration = 0, ignore_limits = false } = command;
      const i = BY_ID.get(id);
      if (i === undefined) throw new Error("Неизвестный motor_id: " + id);
      if (seen.has(id)) throw new Error("Повтор motor_id: " + id);
      if (!Number.isFinite(target)) throw new Error("Мотор " + id + ": требуется конечный target_position");
      if (target_velocity !== 0 || target_acceleration !== 0 || ignore_limits !== false) {
        throw new Error("Мотор " + id + ": поддерживаются только target_velocity=0, target_acceleration=0, ignore_limits=false");
      }
      const [lo, hi] = MOTOR_RANGES[i];
      if (target < lo - EPS || target > hi + EPS) {
        throw new Error(`Мотор ${id}: ${target} вне [${lo.toFixed(4)}, ${hi.toFixed(4)}] рад`);
      }
      theta[i] = target;
      seen.add(id);
      affected.add(i);
      if (i % 3 === 1) affected.add(i + 1);
    }

    const q = motorRadiansToJointAngles(theta, { strict: true });
    const nextCtrl = state.ctrl.slice();
    for (const i of affected) {
      const { act, lo, hi } = this.bindings[i];
      if (!Number.isFinite(theta[i])) {
        throw new Error("Для этой исходной позы задайте также мотор голени " + MOTORS[i].id);
      }
      if (!Number.isFinite(q[i])) throw new Error("Нет решения кинематики для " + JOINT_NAMES[i]);
      if (q[i] < lo - EPS || q[i] > hi + EPS) {
        throw new Error(`${JOINT_NAMES[i]}: угол ${q[i].toFixed(4)} вне [${lo}, ${hi}] рад`);
      }
      nextCtrl[act] = Math.min(hi, Math.max(lo, q[i]));
    }
    return { theta, ctrl: nextCtrl };
  }

  applyPrepared(prepared) {
    this.theta = prepared.theta;
    this.ctrl = prepared.ctrl;
  }

  jointState(data) {
    return {
      time: data.time,
      name: JOINT_NAMES,
      position: this.bindings.map(({ pos }) => data.qpos[pos]),
      velocity: this.bindings.map(({ vel }) => data.qvel[vel]),
    };
  }
}
