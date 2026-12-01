import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { mkdir, readFile, writeFile, copyFile } from 'node:fs/promises';
import { createHash, randomUUID } from 'node:crypto';
import { createServer } from 'node:net';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { parseArgs } from 'node:util';

const root = fileURLToPath(new URL('../../', import.meta.url));
const { values } = parseArgs({ options: { workspace: { type: 'string' }, chrome: { type: 'string' } } });
assert(values.workspace && values.chrome, 'Supply --workspace from a completed delivery snapshot and --chrome');
const workspace = path.resolve(values.workspace);
assert(workspace.startsWith(path.join(root, 'build/delivery-tests') + path.sep), 'Workspace must be a delivery-test snapshot');
const prior = JSON.parse(await readFile(path.join(workspace, '../report.json')));
for (const [rel, expected] of Object.entries(prior.sourceHashes)) {
  if (!rel.startsWith('experiments/rds-2p_mujoco_wasm/src/')) continue;
  const bytes = await readFile(path.join(root, rel));
  assert.equal(createHash('sha256').update(bytes).digest('hex'), expected, `Final runtime differs from the DOC/DEV snapshot: ${rel}`);
}
const id = 'release-' + randomUUID().replaceAll('-', ''), project = 'rds2p-delivery-' + id.slice(-10);
const output = path.join(root, 'build/delivery-tests', id);
const report = { id, started: new Date().toISOString(), prior: prior.id, sourceHashes: prior.sourceHashes, status: 'RUNNING', commands: [], tests: [] };
// Bring delivery tooling and documentation to their final version; app runtime
// was required to match the previously accepted clean-install snapshot above.
for (const rel of [...Object.keys(prior.sourceHashes),
  'experiments/rds-2p_mujoco_wasm/tools/zenoh/native.js',
  'experiments/rds-2p_mujoco_wasm/tools/zenoh/native.webpack.cjs',
  'experiments/rds-2p_mujoco_wasm/tools/zenoh/package.json',
  'experiments/rds-2p_mujoco_wasm/tools/zenoh/README.md']) {
  const bytes = await readFile(path.join(root, rel));
  await copyFile(path.join(root, rel), path.join(workspace, rel));
  report.sourceHashes[rel] = createHash('sha256').update(bytes).digest('hex');
}
const wait = ms => new Promise(resolve => setTimeout(resolve, ms));
async function port() { const s = createServer(); await new Promise(resolve => s.listen(0, '127.0.0.1', resolve)); const p = s.address().port; await new Promise(resolve => s.close(resolve)); return p; }
const webPort = await port(), wsPort = await port(), debugPort = await port();
const namespace = '/sim/delivery_release', image = 'rds2p/web:delivery-review';
const options = ['--project', project, '--domain', '62', '--namespace', namespace, '--port', String(webPort), '--ws-port', String(wsPort)];
let chrome, ws, serial = 0; const pending = new Map();
async function command(bin, args) {
  return new Promise((resolve, reject) => { let stdout = '', stderr = ''; const c = spawn(bin, args, { cwd: workspace, windowsHide: true }); c.stdout.on('data', b => stdout += b); c.stderr.on('data', b => stderr += b); c.once('error', reject); c.once('close', code => { report.commands.push({ bin, args, code, stdout, stderr }); code === 0 ? resolve(stdout) : reject(Error(`${bin} ${code}: ${stdout.slice(-500)} ${stderr.slice(-1500)}`)); }); });
}
const cli = (operation, ...extra) => command(process.execPath, ['docker/web.mjs', operation, ...options, ...extra]);
async function poll(fn, predicate, timeout = 90000) { const end = Date.now() + timeout; let last; while (Date.now() < end) { try { last = await fn(); if (predicate(last)) return last; } catch (e) { last = e.message; } await wait(150); } throw Error('Timed out: ' + JSON.stringify(last)); }
async function cdp(method, params = {}) { const n = ++serial; return new Promise((resolve, reject) => { const timer = setTimeout(() => { pending.delete(n); reject(Error('CDP timeout')); }, 90000); pending.set(n, { resolve, reject, timer }); ws.send(JSON.stringify({ id: n, method, params })); }); }
async function evaluate(expression) { const r = await cdp('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true }); assert(!r.exceptionDetails, JSON.stringify(r.exceptionDetails)); return r.result.value; }
try {
  await mkdir(output, { recursive: true });
  await cli('setup', '--no-build', '--platform', 'linux/amd64');
  await cli('build', '--with-models', '0', '--image', image, '--platform', 'linux/amd64');
  await cli('up', '--image', image);
  const head = await poll(() => fetch(`http://127.0.0.1:${webPort}/`), r => r.ok);
  assert.equal(head.headers.get('cross-origin-opener-policy'), 'same-origin');
  assert.equal(head.headers.get('cross-origin-embedder-policy'), 'require-corp');
  chrome = spawn(values.chrome, ['--headless=new', '--no-first-run', '--no-default-browser-check', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', `--user-data-dir=${path.join(output, 'chrome')}`, `--remote-debugging-port=${debugPort}`, 'about:blank'], { windowsHide: true });
  const tabs = await poll(async () => (await fetch(`http://127.0.0.1:${debugPort}/json`)).json(), t => t.some(x => x.type === 'page'));
  ws = new WebSocket(tabs.find(t => t.type === 'page').webSocketDebuggerUrl); await new Promise(resolve => ws.addEventListener('open', resolve, { once: true }));
  ws.addEventListener('message', e => { const r = JSON.parse(e.data), p = pending.get(r.id); if (!p) return; pending.delete(r.id); clearTimeout(p.timer); r.error ? p.reject(Error(JSON.stringify(r.error))) : p.resolve(r.result); });
  await cdp('Page.enable'); await cdp('Runtime.enable'); await cdp('Page.navigate', { url: `http://127.0.0.1:${webPort}/` });
  await poll(() => evaluate('!!window.__panda?.sim?.player && !!__panda.sim.rosControl'), Boolean);
  await evaluate("document.getElementById('zenoh-toggle').click()");
  await poll(() => evaluate('__panda.sim.rosControl.snapshot().state'), s => s === 'WAITING_COMMAND');
  const fixture = JSON.parse(await readFile(path.join(workspace, 'experiments/rds-2p_mujoco_wasm/tools/motor-tests/fixtures.json')));
  report.beforeMotor = await evaluate('({paused:__panda.sim.paused,time:__panda.sim.data.time,feedback:__panda.sim.rosControl.feedbackSnapshot(),client:__panda.sim.rosControl.clientSnapshot(),motor:__panda.sim.rosControl.snapshot()})');
  const initial = await evaluate(`__panda.sim.data.qpos[${fixture.mapping[0].pos}]`);
  const py = `import json,time,rclpy\nfrom ftservo_ros.msg import MotorCommand,MotorCommands\nfrom sensor_msgs.msg import JointState\nfrom rclpy.qos import qos_profile_sensor_data\nrclpy.init();n=rclpy.create_node('release_delivery_check');p=n.create_publisher(MotorCommands,'${namespace}/motors/commands',1);received=[]\ns=n.create_subscription(JointState,'${namespace}/joint_states',lambda m:received.append(list(m.position)),qos_profile_sensor_data)\nend=time.monotonic()+15\nwhile p.get_subscription_count()==0 and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)\nc=MotorCommand();c.motor_id=1;c.target_position=${fixture.individual[0].message.commands[0].target_position};m=MotorCommands();m.commands=[c];p.publish(m)\nend=time.monotonic()+15\nwhile not received and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)\nprint(json.dumps({'motorSubscribers':p.get_subscription_count(),'topicNames':n.get_topic_names_and_types(),'jointStates':len(received),'last':received[-1] if received else None}));n.destroy_node();rclpy.shutdown()`;
  const rosResult = JSON.parse((await command('docker', ['compose', '-f', 'docker/zenoh-native.compose.yaml', '-p', project, 'exec', '-T', 'ros', 'bash', '/ros-sim-entrypoint.sh', 'python3', '-c', py])).trim());
  report.rosResult = rosResult;
  report.afterMotor = await evaluate('({paused:__panda.sim.paused,time:__panda.sim.data.time,feedback:__panda.sim.rosControl.feedbackSnapshot(),client:__panda.sim.rosControl.clientSnapshot(),motor:__panda.sim.rosControl.snapshot()})');
  assert(rosResult.jointStates > 0 && rosResult.last.length === 12, 'Release ROS consumer did not receive JointState');
  const state = await poll(() => evaluate('__panda.sim.rosControl.snapshot()'), s => s.metrics.accepted > 0);
  const measured = await evaluate(`__panda.sim.data.qpos[${fixture.mapping[0].pos}]`); assert(Math.abs(measured - initial) > 1e-4);
  const processes = await command('docker', ['ps', '--filter', `label=com.docker.compose.project=${project}`, '--format', '{{.Image}} {{.Command}}']);
  assert(!/bridge\.py|sim-bridge|receiver\.js/.test(processes));
  const inspect = JSON.parse(await command('docker', ['image', 'inspect', image]))[0];
  report.tests.push({ id: 'CLEAN-01', status: 'PASS', details: { image, imageId: inspect.Id, processes, motor: state, movement: Math.abs(measured - initial), rosJointState: rosResult, secureContext: await evaluate('isSecureContext && crossOriginIsolated') } });
  report.status = 'PASS';
} catch (e) { report.status = 'FAIL'; report.error = e.stack; console.error(e.stack); process.exitCode = 1; }
finally {
  try { if (ws?.readyState === 1) await evaluate('__panda.sim.rosControl.local()'); } catch {} ws?.close(); chrome?.kill();
  try { await cli('down'); report.cleanup = 'PASS'; } catch (e) { report.cleanup = e.message; report.status = 'FAIL'; process.exitCode = 1; }
  report.finished = new Date().toISOString(); await mkdir(output, { recursive: true }); await writeFile(path.join(output, 'report.json'), JSON.stringify(report, null, 2)); console.log(JSON.stringify({ status: report.status, report: path.join(output, 'report.json') }));
}
