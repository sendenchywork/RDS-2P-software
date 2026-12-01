import { ExternalMotors } from './externalMotors.js';
import { bindRosTopics } from '../ros/topicBindings.js';
import { feedbackBindings } from './rosBindings.js';

export function simulationStamp(time) {
  if (!Number.isFinite(time) || time < 0) throw new Error('Invalid simulation time');
  const sec = Math.floor(time);
  return { sec, nanosec: Math.max(0, Math.min(999999999, Math.floor((time - sec) * 1e9))) };
}

// Application scheduling and bounded latest queues; the common client only transports ROS messages.
export async function createRosFeedback(sim, client, { onError } = {}) {
  const mapping = new ExternalMotors(sim.mujoco, sim.model);
  const bindings = await bindRosTopics(client, feedbackBindings());
  let closed = false, generation = 0, nextStateTime = 0, lastTime = -1, cameraEnabled = false, lastFrameAt = -Infinity;
  let releaseCapture, cameraOperation = 0;
  const jobs = new Set();
  const api = { onPublication: null };
  function queue(name) {
    return { name, pending: null, inFlight: false, published: 0, coalesced: 0, errors: 0, maxPending: 0, maxInFlight: 0 };
  }
  const telemetry = queue('joint_states'), image = queue('image');
  function notifyError(error) { try { onError?.(error); } catch {} }
  function available() { return !closed && !sim.paused && client.snapshot().state === 'CONNECTED'; }
  function clear() { generation++; telemetry.pending = null; image.pending = null; }
  async function drain(q) {
    if (q.inFlight) return;
    q.inFlight = true; q.maxInFlight = 1;
    try {
      while (q.pending && available()) {
        const item = q.pending; q.pending = null;
        if (item.generation !== generation) continue;
        try {
          const message = q === image ? await encodeFrame(item.value) : item.value;
          if (item.generation !== generation || !available()) continue;
          try { api.onPublication?.(q.name, message, item.measurement); } catch (error) { notifyError(error); }
          await bindings.get(q.name).publish(message);
          q.published++;
        } catch (error) { q.errors++; notifyError(error); }
      }
    } finally { q.inFlight = false; }
  }
  function enqueue(q, value, measurement) {
    if (!available()) return;
    if (q.pending) q.coalesced++;
    q.pending = { value, measurement, generation }; q.maxPending = 1;
    const job = drain(q); jobs.add(job); job.finally(() => jobs.delete(job));
  }
  function measurement() {
    return { time: sim.data.time, qpos: Array.from(sim.data.qpos), qvel: Array.from(sim.data.qvel), ctrl: Array.from(sim.data.ctrl) };
  }
  function step() {
    const time = sim.data.time;
    if (time < lastTime) nextStateTime = 0;
    lastTime = time;
    if (!available() || time + 1e-12 < nextStateTime) return;
    // Advance to the next model-time interval; never replay missed samples.
    nextStateTime = (Math.floor((time + 1e-12) / 0.05) + 1) * 0.05;
    const state = mapping.jointState(sim.data);
    enqueue(telemetry, { header: { stamp: simulationStamp(time), frame_id: '' },
      name: [...state.name], position: state.position, velocity: state.velocity, effort: [] }, measurement());
  }
  let canvas;
  async function encodeFrame(frame) {
    if (!canvas || canvas.width !== frame.width || canvas.height !== frame.height) canvas = new OffscreenCanvas(frame.width, frame.height);
    canvas.getContext('2d').putImageData(new ImageData(frame.pixels, frame.width, frame.height), 0, 0);
    const jpeg = await canvas.convertToBlob({ type: 'image/jpeg', quality: 0.8 });
    return { header: { stamp: simulationStamp(frame.time), frame_id: 'camera' }, format: 'jpeg', data: new Uint8Array(await jpeg.arrayBuffer()) };
  }
  function frame(pixels, width, height, time) {
    const now = performance.now();
    if (!cameraEnabled || !available() || now - lastFrameAt < 500) return;
    lastFrameAt = now;
    enqueue(image, { pixels: new Uint8ClampedArray(pixels), width, height, time }, measurement());
  }
  const oldStep = sim.onPhysicsStep, oldReset = sim.onSimulationReset, oldPause = sim.onSimulationPause;
  sim.onPhysicsStep = () => { oldStep?.(); step(); };
  sim.onSimulationReset = () => { oldReset?.(); clear(); nextStateTime = 0; lastTime = -1; lastFrameAt = -Infinity; };
  sim.onSimulationPause = () => { oldPause?.(); clear(); };
  sim.onExternalCameraFrame = frame;
  const removeState = client.onState(state => { if (state.state !== 'CONNECTED') clear(); });
  Object.assign(api, {
    snapshot() {
      const stats = q => ({ ...q, pending: Boolean(q.pending) });
      return { telemetry: stats(telemetry), image: stats(image), nextStateTime, generation, cameraEnabled, closed };
    },
    async setCameraEnabled(value) {
      if (closed) throw new Error('ROS feedback is closed');
      const token = ++cameraOperation;
      releaseCapture?.(); releaseCapture = undefined;
      cameraEnabled = Boolean(value); image.pending = null; lastFrameAt = -Infinity;
      if (cameraEnabled) {
        const pipeline = await window.__vision.ensureStarted();
        if (closed || !cameraEnabled || token !== cameraOperation) return;
        releaseCapture = pipeline.acquireCapture();
        if (document.getElementById('tab-cv')?.classList.contains('hidden')) pipeline.pause();
      }
    },
    async close() {
      if (closed) return;
      closed = true; cameraOperation++; cameraEnabled = false; releaseCapture?.(); releaseCapture = undefined;
      clear(); removeState();
      sim.onPhysicsStep = oldStep; sim.onSimulationReset = oldReset; sim.onSimulationPause = oldPause;
      if (sim.onExternalCameraFrame === frame) sim.onExternalCameraFrame = null;
      await bindings.close(); await Promise.allSettled([...jobs]);
    },
  });
  return api;
}
