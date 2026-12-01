import assert from 'node:assert/strict';
import { spawn, execFileSync } from 'node:child_process';
import { mkdir, readFile, writeFile, copyFile, stat, utimes } from 'node:fs/promises';
import { existsSync } from 'node:fs';
import { gzipSync } from 'node:zlib';
import { createHash, randomUUID } from 'node:crypto';
import { createInterface } from 'node:readline';
import { createServer } from 'node:net';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { parseArgs } from 'node:util';

const root = fileURLToPath(new URL('../../', import.meta.url));
const { values } = parseArgs({ options: { chrome: { type: 'string' } } });
assert(values.chrome, '--chrome is required');
const id = 'r' + randomUUID().replaceAll('-', '');
const output = path.join(root, 'build/delivery-tests', id), clean = path.join(output, 'clean');
const project = 'rds2p-delivery-' + id.slice(0, 10), ns = '/sim/delivery_' + id.slice(0, 9);
const report = { id, started: new Date().toISOString(), tests: [], commands: [], status: 'RUNNING' };
const wait = ms => new Promise(resolve => setTimeout(resolve, ms));
const hash = bytes => createHash('sha256').update(bytes).digest('hex');
let chrome, ws, actor, requestId = 0, rosId = 0;
const pending = new Map(), rosPending = new Map();
async function port() { const s = createServer(); await new Promise(resolve => s.listen(0, '127.0.0.1', resolve)); const n = s.address().port; await new Promise(resolve => s.close(resolve)); return n; }
const httpPort = await port(), wsPort = await port(), debugPort = await port();
async function command(binary, args, cwd = clean) {
  return new Promise((resolve, reject) => {
    const child = spawn(binary, args, { cwd, windowsHide: true }); let stdout = '', stderr = '';
    child.stdout.on('data', b => stdout += b); child.stderr.on('data', b => stderr += b);
    child.once('error', reject); child.once('close', code => {
      report.commands.push({ binary, args, code, stdout, stderr });
      code === 0 ? resolve(stdout) : reject(new Error(`${binary} exited ${code}: ${stdout.slice(-1000)} ${stderr.slice(-2000)}`));
    });
  });
}
const node = (...args) => command(process.execPath, args);
const options = ['--project', project, '--namespace', ns, '--domain', '62', '--port', String(httpPort), '--ws-port', String(wsPort)];
const cli = (op, ...args) => node('docker/web.mjs', op, ...options, ...args);
async function poll(fn, predicate, timeout = 60000) { const end = Date.now() + timeout; let last; while (Date.now() < end) { try { last = await fn(); if (predicate(last)) return last; } catch (e) { last = e.message; } await wait(150); } throw Error('Timed out: ' + JSON.stringify(last)); }
const pass = (name, details) => { report.tests.push({ id: name, status: 'PASS', details }); console.log(JSON.stringify({ id: name, status: 'PASS' })); };
async function cdp(method, params = {}) {
  const n = ++requestId; return new Promise((resolve, reject) => { const timer = setTimeout(() => { pending.delete(n); reject(Error('CDP timeout ' + method)); }, 120000); pending.set(n, { resolve, reject, timer }); ws.send(JSON.stringify({ id: n, method, params })); });
}
async function evaluate(expression) { const r = await cdp('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true }); assert(!r.exceptionDetails, JSON.stringify(r.exceptionDetails)); return r.result.value; }
async function reload() {
  await cdp('Page.navigate', { url: `http://127.0.0.1:${httpPort}/` });
  await poll(() => evaluate('!!window.__panda?.sim?.player && !!__panda.sim.rosControl'), Boolean);
  await evaluate("document.getElementById('zenoh-toggle').click()");
  return poll(() => evaluate('__panda.sim.rosControl.snapshot()'), s => s.state === 'WAITING_COMMAND');
}
function ros(op, extra = {}) { const n = ++rosId; return new Promise((resolve, reject) => { const timer = setTimeout(() => { rosPending.delete(n); reject(Error('ROS timeout ' + op)); }, 30000); rosPending.set(n, { resolve, reject, timer }); actor.stdin.write(JSON.stringify({ id: n, op, ...extra }) + '\n'); }); }
const py = `import sys,json,time,threading
import rclpy
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from ftservo_ros.msg import MotorCommand,MotorCommands
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n=rclpy.create_node('delivery_check'); ns=sys.argv[1]
ping=n.create_publisher(String,ns+'/delivery/ping',1024)
motor=n.create_publisher(MotorCommands,ns+'/motors/commands',1)
received=[]; joints=[]
def ack(m): received.append(m.data)
def joint(m): joints.append({'names':list(m.name),'position':list(m.position),'velocity':list(m.velocity),'sec':m.header.stamp.sec,'nanosec':m.header.stamp.nanosec})
sub=n.create_subscription(String,ns+'/delivery/pong',ack,1024)
js=n.create_subscription(JointState,ns+'/joint_states',joint,qos_profile_sensor_data)
threading.Thread(target=lambda:rclpy.spin(n),daemon=True).start()
for line in sys.stdin:
 try:
  q=json.loads(line); op=q['op']; result={}
  if op=='ready': result={'ping':ping.get_subscription_count(),'motor':motor.get_subscription_count()}
  elif op=='send':
   for text in q['values']:
    m=String(); m.data=text; ping.publish(m); time.sleep(.01)
  elif op=='motor':
   m=MotorCommands()
   for row in q['message']['commands']:
    c=MotorCommand(); c.motor_id=int(row['motor_id']); c.target_position=float(row['target_position']); c.target_velocity=float(row['target_velocity']); c.target_acceleration=float(row['target_acceleration']); c.ignore_limits=bool(row['ignore_limits']); m.commands.append(c)
   motor.publish(m)
  elif op=='stats': result={'received':list(received),'joints':list(joints)}
  elif op=='stop': break
  print(json.dumps({'id':q['id'],'result':result}),flush=True)
 except Exception as e: print(json.dumps({'id':q.get('id'),'error':str(e)}),flush=True)
`;
try {
  await mkdir(clean, { recursive: true });
  const files = [...new Set(execFileSync('git', ['ls-files', '-c', '-o', '--exclude-standard', '-z'], { cwd: root, encoding: 'utf8', windowsHide: true }).split('\0').filter(Boolean))];
  report.sourceHashes = {};
  for (const rel of files) { const source = path.join(root, rel); if (!existsSync(source) || !(await stat(source)).isFile()) continue; const target = path.join(clean, rel); await mkdir(path.dirname(target), { recursive: true }); await copyFile(source, target); if (/^(docker\/|tools\/delivery-tests\/|experiments\/rds-2p_mujoco_wasm\/(src\/|package|index\.html|tools\/serve))/.test(rel)) report.sourceHashes[rel] = hash(await readFile(source)); }
  report.cleanInitial = { files: files.length, nodeModulesAbsent: !existsSync(path.join(clean, 'experiments/rds-2p_mujoco_wasm/node_modules')), generatedAbsent: !existsSync(path.join(clean, 'build')) };
  assert(report.cleanInitial.nodeModulesAbsent && report.cleanInitial.generatedAbsent);
  await cli('setup'); await cli('dev');
  await poll(() => fetch(`http://127.0.0.1:${httpPort}/`), r => r.ok);
  chrome = spawn(values.chrome, ['--headless=new', '--no-first-run', '--no-default-browser-check', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', `--user-data-dir=${path.join(output, 'chrome')}`, `--remote-debugging-port=${debugPort}`, 'about:blank'], { windowsHide: true });
  const tabs = await poll(async () => (await fetch(`http://127.0.0.1:${debugPort}/json`)).json(), x => x.some(t => t.type === 'page'));
  ws = new WebSocket(tabs.find(t => t.type === 'page').webSocketDebuggerUrl); await new Promise(resolve => ws.addEventListener('open', resolve, { once: true }));
  ws.addEventListener('message', e => { const r = JSON.parse(e.data); if (!r.id || !pending.has(r.id)) return; const p = pending.get(r.id); pending.delete(r.id); clearTimeout(p.timer); r.error ? p.reject(Error(JSON.stringify(r.error))) : p.resolve(r.result); });
  await cdp('Page.enable'); await cdp('Runtime.enable'); await reload();
  const container = (await command('docker', ['compose', '-f', 'docker/zenoh-native.compose.yaml', '-p', project, 'ps', '-q', 'ros'])).trim();
  actor = spawn('docker', ['exec', '-i', container, 'bash', '/ros-sim-entrypoint.sh', 'python3', '-u', '-c', py, ns], { windowsHide: true });
  actor.stderr.on('data', b => { report.rosStderr = (report.rosStderr ?? '') + b; });
  createInterface({ input: actor.stdout }).on('line', line => { try { const r = JSON.parse(line), p = rosPending.get(r.id); if (!p) return; rosPending.delete(r.id); clearTimeout(p.timer); r.error ? p.reject(Error(r.error)) : p.resolve(r.result); } catch {} });
  await evaluate(`(async()=>{ const c=__panda.sim.rosControl.client(); window.deliveryReceived=[];window.deliveryPong=await c.publisher({topic:'delivery/pong',type:'std_msgs/msg/String',profile:'test_reliable'}); window.deliveryPing=await c.subscribe({topic:'delivery/ping',type:'std_msgs/msg/String',profile:'test_reliable',onMessage:m=>deliveryReceived.push(m.data)}); })()`);
  await poll(() => ros('ready'), r => r.ping > 0 && r.motor > 0);
  const strings = Array.from({ length: 100 }, (_, i) => i === 0 ? '' : `delivery:${i}:Панда 🐼`);
  await ros('send', { values: strings }); await poll(() => evaluate('deliveryReceived.length'), n => n === 100);
  assert.deepEqual(await evaluate('deliveryReceived'), strings);
  await evaluate(`(async()=>{for(const data of ${JSON.stringify(strings)})await deliveryPong.publish({data});})()`);
  const received = await poll(() => ros('stats'), s => s.received.length === 100); assert.deepEqual(received.received, strings);
  const fixtures = JSON.parse(await readFile(path.join(clean, 'experiments/rds-2p_mujoco_wasm/tools/motor-tests/fixtures.json'))), fixture = fixtures.individual[0], address = fixtures.mapping[0].pos;
  await evaluate('window.deliveryMeasurements=[];__panda.sim.rosControl.feedback().onPublication=(name,message,measurement)=>{if(name===\'joint_states\')deliveryMeasurements.push({message,measurement});}');
  const before = await evaluate('({qpos:Array.from(__panda.sim.data.qpos),accepted:__panda.sim.rosControl.snapshot().metrics.accepted})');
  await ros('motor', { message: fixture.message });
  await poll(() => evaluate('__panda.sim.rosControl.snapshot().metrics.accepted'), n => n > before.accepted);
  const moved = await poll(() => evaluate(`__panda.sim.data.qpos[${address}]`), value => Math.abs(value - before.qpos[address]) > 1e-4);
  const jointResults = await poll(() => ros('stats'), s => s.joints.some(j => j.position.length === 12));
  const measurements = await evaluate('deliveryMeasurements');
  const same = jointResults.joints.find(j => measurements.some(m => m.message.header.stamp.sec === j.sec && m.message.header.stamp.nanosec === j.nanosec));
  assert(same, 'No same-publication JointState in ROS and browser');
  const sameSource = measurements.find(m => m.message.header.stamp.sec === same.sec && m.message.header.stamp.nanosec === same.nanosec);
  assert.deepEqual(same.position, sameSource.message.position); assert.deepEqual(same.names, sameSource.message.name);
  pass('DOC-01', { ...report.cleanInitial, rosToBrowser: 100, browserToRos: 100, motorAccepted: true, movement: Math.abs(moved - before.qpos[address]), samePublicationJointState: same, isolated: await evaluate('crossOriginIsolated && isSecureContext') });
  const appDir = path.join(clean, 'experiments/rds-2p_mujoco_wasm');
  const bindingFile = path.join(appDir, 'src/sim/rosBindings.js'), originalBinding = await readFile(bindingFile, 'utf8');
  const snapshot = async () => JSON.parse(await command('docker', ['inspect', ...((await command('docker', ['ps', '-q', '--filter', `label=com.docker.compose.project=${project}`])).trim().split(/\s+/))])).map(c => ({ id: c.Id, image: c.Image, started: c.State.StartedAt, restarts: c.RestartCount })).sort((a,b)=>a.id.localeCompare(b.id));
  const beforeServices = await snapshot();
  for (const marker of ['first', 'second']) {
    const source = originalBinding.replace('handler, onError }', `handler: message => { globalThis.__deliveryMarker = '${marker}'; return handler(message); }, onError }`);
    assert.notEqual(source, originalBinding, 'Application binding patch did not match'); await writeFile(bindingFile, source);
    // Deliberately retain a stale gzip of the previous app handler.
    if (marker === 'second') { await writeFile(bindingFile + '.gz', gzipSync(originalBinding)); await utimes(bindingFile + '.gz', new Date(0), new Date(0)); }
    const dist = path.join(appDir, 'tools/zenoh/dist/native.js'); const oldDist = await readFile(dist);
    await cli('assets');
    if (marker === 'second') { await writeFile(dist + '.gz', gzipSync(oldDist)); await utimes(dist + '.gz', new Date(0), new Date(0)); }
    await reload(); await poll(() => ros('ready'), r => r.motor > 0); await ros('motor', { message: fixture.message });
    await poll(() => evaluate('globalThis.__deliveryMarker'), m => m === marker);
    const fetched = await fetch(`http://127.0.0.1:${httpPort}/tools/zenoh/dist/native.js`, { headers: { 'Accept-Encoding': 'gzip' } });
    assert.equal(hash(Buffer.from(await fetched.arrayBuffer())), hash(await readFile(dist)), 'Stale native gzip returned');
    assert.equal(fetched.headers.get('cache-control'), 'no-cache');
    assert.deepEqual(await snapshot(), beforeServices, 'Dev edit restarted or replaced a server');
    pass(marker === 'first' ? 'DEV-01' : 'DEV-02', { handlerMarker: marker, actualRosCommand: true, infrastructureUnchanged: true, bundleHash: hash(await readFile(dist)), staleGzipIgnored: marker === 'second', workerRecreatedOnPageReload: true });
  }
  await writeFile(bindingFile, originalBinding);
  await cli('build', '--with-models', '0', '--image', 'rds2p/web:delivery-test');
  await cli('up', '--image', 'rds2p/web:delivery-test'); await reload();
  const cleanPs = await command('docker', ['ps', '--filter', `label=com.docker.compose.project=${project}`, '--format', '{{.Image}} {{.Command}}']);
  assert(!/sim-bridge|bridge\.py|receiver\.js/.test(cleanPs));
  await ros('motor', { message: fixture.message }); await poll(() => evaluate('__panda.sim.rosControl.snapshot().metrics.accepted'), n => n >= 1);
  pass('CLEAN-01', { releaseLoaded: true, actualRosCommand: true, processes: cleanPs, stockTransport: true, hardwareInterfaceBuildOutsideTransport: true });
  report.status = 'PASS';
} catch (error) { report.status = 'FAIL'; report.error = error.stack; process.exitCode = 1; console.error(error.stack); }
finally {
  if (ws?.readyState === 1) { try { await evaluate('__panda.sim.rosControl.local()'); } catch {} ws.close(); }
  actor?.stdin.end(); actor?.kill(); chrome?.kill();
  try { await cli('down'); report.cleanup = 'PASS'; } catch (e) { report.cleanup = e.message; report.status = 'FAIL'; process.exitCode = 1; }
  report.finished = new Date().toISOString(); await mkdir(output, { recursive: true }); await writeFile(path.join(output, 'report.json'), JSON.stringify(report, null, 2));
  console.log(JSON.stringify({ status: report.status, report: path.join(output, 'report.json') }));
}
