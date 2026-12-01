import assert from 'node:assert/strict';
import { spawn, execFileSync } from 'node:child_process';
import { createServer } from 'node:net';
import { mkdir, writeFile } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';

const { values } = parseArgs({ options: {
  chrome: { type: 'string' }, python: { type: 'string', default: process.platform === 'win32' ? 'python' : 'python3' },
  out: { type: 'string' }, project: { type: 'string' },
  'motor-fixtures': { type: 'boolean' },
} });
assert(typeof WebSocket === 'function', 'This audit requires Node.js 22 or newer');
assert(values.chrome, 'Pass --chrome with an installed Chromium/Chrome executable');
const project = values.project ? path.resolve(values.project) : fileURLToPath(new URL('../../../', import.meta.url));
const app = path.join(project, 'experiments/rds-2p_mujoco_wasm');
const out = values.out ? path.resolve(values.out) : path.join(project, 'build/ros2-zenoh-baseline');
await mkdir(out, { recursive: true });
const delay = ms => new Promise(resolve => setTimeout(resolve, ms));
async function freePort() {
  const server = createServer();
  await new Promise((resolve, reject) => {
    server.once('error', reject);
    server.listen(0, '127.0.0.1', resolve);
  });
  const port = server.address().port;
  await new Promise(resolve => server.close(resolve));
  return port;
}
const webPort = await freePort();
const debugPort = await freePort();
const logs = { server: '', browser: '', exceptions: [], failedRequests: [] };
const report = { generatedAt: new Date().toISOString(), headless: true, tests: [] };
report.revision = execFileSync('git', ['-C', project, 'rev-parse', 'HEAD'], { encoding: 'utf8', windowsHide: true }).trim();
report.poseStepping = 'Original MotionPlayer.tick and actual MuJoCo mj_step, 150 fixed steps per pose; not a frame-rate benchmark';
let server, chrome, ws;
let nextId = 0;
const pending = new Map();
async function cdp(method, params = {}) {
  const id = ++nextId;
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => { pending.delete(id); reject(new Error(`CDP timeout: ${method}`)); }, 120000);
    pending.set(id, { resolve, reject, timer });
    ws.send(JSON.stringify({ id, method, params }));
  });
}
async function evaluate(expression) {
  const result = await cdp('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true, timeout: 40000 });
  if (result.exceptionDetails) throw new Error(JSON.stringify(result.exceptionDetails));
  return result.result.value;
}
async function pollJson(url, milliseconds) {
  const until = Date.now() + milliseconds;
  while (Date.now() < until) {
    try {
      const response = await fetch(url, { signal: AbortSignal.timeout(1000) });
      if (response.ok) return await response.json();
    } catch {}
    await delay(300);
  }
  throw new Error(`Endpoint did not become ready: ${url}`);
}
function record(name, details) {
  report.tests.push({ name, status: 'PASS', details });
  console.log(JSON.stringify({ name, status: 'PASS', details }));
}
try {
  server = spawn(values.python,
    ['-u', 'tools/serve.py', '--host', '127.0.0.1', '--port', String(webPort)],
    { cwd: app, env: { ...process.env, PYTHONIOENCODING: 'utf-8' }, windowsHide: true });
  server.on('error', error => { logs.server += error.stack; });
  server.stdout.on('data', data => { logs.server += data; });
  server.stderr.on('data', data => { logs.server += data; });
  chrome = spawn(values.chrome, [
    '--headless=new', '--no-first-run', '--no-default-browser-check',
    `--user-data-dir=${path.join(out, 'chrome-profile-' + Date.now())}`,
    `--remote-debugging-port=${debugPort}`, '--remote-debugging-address=127.0.0.1',
    '--use-angle=swiftshader', '--enable-unsafe-swiftshader',
    '--window-size=1365,900', 'about:blank',
  ], { windowsHide: true });
  chrome.on('error', error => { logs.browser += error.stack; });
  report.renderer = 'SwiftShader (functional headless audit, not a performance benchmark)';
  console.log(JSON.stringify({ state: 'browser-started', pid: chrome.pid, webPort, debugPort }));
  chrome.stderr.on('data', data => { logs.browser += data; });
  const targets = await pollJson(`http://127.0.0.1:${debugPort}/json/list`, 20000);
  const target = targets.find(item => item.type === 'page');
  assert(target?.webSocketDebuggerUrl);
  ws = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((resolve, reject) => { ws.addEventListener('open', resolve, { once: true }); ws.addEventListener('error', reject, { once: true }); });
  ws.addEventListener('message', event => {
    const message = JSON.parse(event.data);
    if (message.id) {
      const entry = pending.get(message.id);
      if (!entry) return;
      pending.delete(message.id);
      clearTimeout(entry.timer);
      if (message.error) entry.reject(new Error(JSON.stringify(message.error)));
      else entry.resolve(message.result);
    } else if (message.method === 'Runtime.exceptionThrown') logs.exceptions.push(message.params.exceptionDetails);
    else if (message.method === 'Network.loadingFailed') logs.failedRequests.push(message.params);
  });
  report.browser = await cdp('Browser.getVersion');
  await cdp('Runtime.enable');
  await cdp('Page.enable');
  await cdp('Network.enable');
  // Audit motor/pose/policy behaviour only; do not download unrelated speech/LLM weights.
  await cdp('Network.setBlockedURLs', { urls: ['*/models/laya/*', '*/models/stt/*', '*huggingface.co/*'] });
  report.excluded = ['speech recognition and LLM weights'];
  await cdp('Page.navigate', { url: `http://127.0.0.1:${webPort}/` });
  console.log(JSON.stringify({ state: 'loading-scene' }));
  const readyUntil = Date.now() + 90000;
  let snapshot;
  while (Date.now() < readyUntil) {
    snapshot = await evaluate(`(() => { const s = window.__panda?.sim; return { title: document.title, model: !!s?.model, player: !!s?.player, policy: s?.policy?.status, isolated: crossOriginIsolated, errors: document.querySelector('#hud-status')?.textContent }; })()`);
    if (snapshot?.model && snapshot?.player && await evaluate(`!!document.getElementById('btn-pause')?.onclick`)) break;
    await delay(500);
  }
  assert(snapshot?.model && snapshot?.player, `Scene failed to load: ${JSON.stringify(snapshot)}`);
  if (values['motor-fixtures']) {
    const fixtures = await evaluate(`(async () => { const m = await import('./tools/motor-tests/fixtures-browser.js'); return m.generateFixtures(__panda.sim); })()`);
    await writeFile(path.join(out, 'motor-fixtures.json'), JSON.stringify(fixtures, null, 2));
    record('motor-fixtures', { movingMotors: fixtures.individual.length, movements: fixtures.individual.map(f => f.movement) });
    report.status = 'PASS';
  } else {
  record('scene-load', snapshot);
  const finite = await evaluate(`(() => { const s = __panda.sim; s.setPaused(true); return { nq: s.model.nq, nv: s.model.nv, nu: s.model.nu, allFinite: Array.from(s.data.qpos).every(Number.isFinite), modelTime: s.data.time }; })()`);
  assert.equal(finite.nu, 12);
  assert(finite.allFinite);
  record('model-and-qpos', finite);
  const mapping = await evaluate(`(async () => { const { ExternalMotors } = await import('./src/sim/externalMotors.js'); const { MOTORS, AXIS_ROTATE, REVERSED_AXIS, thetaFromUnits } = await import('./src/sim/motorAngles.js'); const s = __panda.sim; const external = new ExternalMotors(s.mujoco, s.model); return MOTORS.map((motor, i) => ({ id: motor.id, name: motor.name, reversedAxis: REVERSED_AXIS[i], axisRotate: AXIS_ROTATE[i], motorRange: motor.limits.map(u => thetaFromUnits(u, motor)).sort((a,b) => a-b), ...external.bindings[i] })); })()`);
  assert.equal(mapping.length, 12);
  report.motorMapping = mapping;
  record('actual-model-addresses', mapping);
  await evaluate(`window.__auditAdvance = (count = 150) => { const s = __panda.sim; const dt = s.model.opt.timestep; for (let n = 0; n < count; n++) { s.player.tick(dt); s.mujoco.mj_step(s.model, s.data); } };`);
  const sliders = await evaluate(`(() => { const button = document.querySelector('#btn-poses'); button.click(); const slider = document.querySelector('#pose-sliders input[type=range]'); if (!slider) throw Error('Pose slider not found'); const s = __panda.sim; const before = Array.from(s.data.ctrl); const values = [slider.min, slider.max].map(Number); const next = Math.abs(Number(slider.value)-values[0]) > 0.01 ? values[0] : values[1]; slider.value = String(next); slider.dispatchEvent(new Event('input', { bubbles: true })); __auditAdvance(); return { before, after: Array.from(s.data.ctrl), finiteQpos: Array.from(s.data.qpos).every(Number.isFinite), slider: { min: slider.min, max: slider.max, value: slider.value } }; })()`);
  assert(sliders.after.some((value, i) => Math.abs(value - sliders.before[i]) > 1e-6), 'Slider did not affect control');
  record('local-pose-slider', sliders);
  const preset = await evaluate(`(async () => { const s = __panda.sim; const table = await (await fetch('./assets/pose_angles.json')).json(); const pose = table.poses.position_1; if (!Array.isArray(pose)) throw Error('Unexpected pose fixture shape'); const before = Array.from(s.data.ctrl); s.setLiveAngles(pose); __auditAdvance(); const after = Array.from(s.data.ctrl); return { before, after, finite: after.every(Number.isFinite), finiteQpos: Array.from(s.data.qpos).every(Number.isFinite) }; })()`);
  console.log(JSON.stringify({ state: 'preset-result', preset }));
  assert(preset.finite && preset.after.some((value, i) => Math.abs(value - preset.before[i]) > 1e-6));
  record('local-preset-pose', preset);
  await evaluate(`__panda.sim.resetToHome(); __panda.sim.setPaused(false);`);
  const policyUntil = Date.now() + 40000;
  let policy;
  while (Date.now() < policyUntil) {
    policy = await evaluate(`({ available: __panda.sim.policy.available, status: __panda.sim.policy.status })`);
    if (policy.available || policy.status?.state === 'error') break;
    await delay(500);
  }
  report.policy = policy;
  if (policy.available) {
    const start = await evaluate(`(() => { const s = __panda.sim; s.player.startPolicy({ vx: 0.1 }); return { policyOn: s.player.policyOn, t: s.data.time, ctrl: Array.from(s.data.ctrl) }; })()`);
    // First inference is asynchronous and may compile kernels on a cold browser.
    // Wait for actual actuation rather than assuming a fixed two-second startup.
    let end;
    const actionUntil = Date.now() + 15000;
    do {
      await delay(200);
      end = await evaluate(`(() => { const s = __panda.sim; return { policyOn: s.player.policyOn, t: s.data.time, ctrl: Array.from(s.data.ctrl), finite: Array.from(s.data.qpos).every(Number.isFinite) }; })()`);
      if (!end.policyOn || !end.finite || end.ctrl.some((value, i) => Math.abs(value - start.ctrl[i]) > 1e-6)) break;
    } while (Date.now() < actionUntil);
    await evaluate('__panda.sim.player.stopPolicy(); __panda.sim.resetToHome();');
    assert(start.policyOn && end.policyOn && end.t > start.t && end.finite);
    assert(end.ctrl.some((value, i) => Math.abs(value - start.ctrl[i]) > 1e-6), 'Policy did not change actuator control');
    record('local-walking-policy', { start, end });
  } else {
    report.tests.push({ name: 'local-walking-policy', status: 'BLOCKED', details: policy });
  }
  const shot = await cdp('Page.captureScreenshot', { format: 'png' });
  await writeFile(path.join(out, 'scene.png'), Buffer.from(shot.data, 'base64'));
  report.status = report.tests.some(test => test.status !== 'PASS') ? 'BLOCKED' : 'PASS';
  }
} catch (error) {
  report.status = 'FAIL';
  report.error = error.stack;
  console.error(error.stack);
} finally {
  if (ws?.readyState === WebSocket.OPEN) {
    try { await cdp('Browser.close'); } catch {}
    ws.close();
  }
  chrome?.kill();
  server?.kill();
  for (const { timer, reject } of pending.values()) { clearTimeout(timer); reject(new Error('Audit cleanup')); }
  await writeFile(path.join(out, 'report.json'), JSON.stringify({ ...report, logs }, null, 2));
  await writeFile(path.join(out, 'server.log'), logs.server);
  console.log(JSON.stringify({ status: report.status, report: path.join(out, 'report.json') }));
  if (report.status !== 'PASS') process.exitCode = 1;
}
