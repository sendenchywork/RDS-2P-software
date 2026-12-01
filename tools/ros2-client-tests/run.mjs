import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { createServer as httpServer } from 'node:http';
import { createServer as tcpServer, connect as tcpConnect } from 'node:net';
import { mkdir, readFile, writeFile, readdir, unlink } from 'node:fs/promises';
import { createHash, randomUUID } from 'node:crypto';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { parseArgs } from 'node:util';
import { runQosAcceptance } from './qos-suite.mjs';
import { runMotorAcceptance } from './motor-suite.mjs';
import { runFeedbackAcceptance } from './feedback-suite.mjs';

const { values } = parseArgs({ options: { chrome: { type: 'string' }, 'no-build': { type: 'boolean' }, 'camera-only': { type: 'boolean' }, suite: { type: 'string', default: 'client' } } });
assert(['client', 'qos', 'motors', 'feedback', 'faults'].includes(values.suite), 'Unknown suite');
const qosSuite = values.suite === 'qos';
const motorSuite = values.suite === 'motors';
const feedbackSuite = values.suite === 'feedback', faultsSuite = values.suite === 'faults';
assert(!values['camera-only'] || faultsSuite, '--camera-only requires --suite faults');
const appSuite = motorSuite || feedbackSuite || faultsSuite;
const nativeSuite = qosSuite || appSuite;
assert(values.chrome, 'Pass --chrome <Chromium executable>');
const root = fileURLToPath(new URL('../../', import.meta.url));
const folder = path.join(root, 'tools/ros2-client-tests');
const runId = 'r' + randomUUID().replaceAll('-', '');
const output = path.join(root, 'build', feedbackSuite ? 'ros2-feedback-tests' : faultsSuite ? 'ros2-fault-tests' : motorSuite ? 'ros2-motor-tests' : qosSuite ? 'ros2-qos-tests' : 'ros2-client-tests', runId);
await mkdir(output, { recursive: true });
const project = 'rds2p-client-' + runId.slice(0, 12);
const namespace = '/integration/' + runId + '/nested/sim';
const versions = JSON.parse(await readFile(path.join(root, 'tools/ros2-zenoh-spike/versions.json')));
const report = { runId, namespace, versions, started: new Date().toISOString(), status: 'RUNNING', tests:
  (feedbackSuite ? ['FB-01','FB-02','FB-03','FB-04','CAM-01','CAM-02','NS-01','E2E-01'] : faultsSuite ? (values['camera-only'] ? ['LOAD-02'] : ['REC-01','REC-02','REC-03','REC-04','REC-05','E2E-01','LOAD-01','LOAD-02']) : motorSuite ? ['PHY-01', 'PHY-02', 'PHY-03', 'PHY-04', 'PHY-05', 'PHY-06', 'PHY-07', 'PHY-08', 'BASE-01'] : qosSuite ? ['TOP-01', 'TOP-02', 'TOP-03', 'TOP-04', 'QOS-01', 'QOS-02', 'QOS-03', 'QOS-04'] :
    ['API-01', 'API-02', 'API-03', 'API-04', 'API-05', 'API-06', 'EXT-01', 'EXT-02']).map(id => ({ id, status: 'NOT RUN' })) };
const diagnostics = { commands: [], exceptions: [], console: [] };
const sockets = new Set(), children = new Set(), pending = new Map();
const pause = ms => new Promise(resolve => setTimeout(resolve, ms));
let web, proxy, chrome, ws, requestId = 0, composeStarted = false, blackhole = false, droppedBytes = 0, bandwidth = 0, currentTest = 'setup';
const app = path.join(root, 'experiments/rds-2p_mujoco_wasm');
const testConfigPath = path.join(app, 'assets/ros/browser-config.json');
let previousBrowserConfig, configWritten = false;
async function port() { const server = tcpServer(); await new Promise(resolve => server.listen(0, '127.0.0.1', resolve)); const number = server.address().port; await new Promise(resolve => server.close(resolve)); return number; }
const wsPort = await port(), debugPort = await port(), appPort = appSuite ? await port() : null;
const environment = { ...process.env, SPIKE_RESULTS: output.replaceAll('\\', '/'), SPIKE_WS_PORT: String(wsPort),
  SPIKE_ROS_BASE: versions.rosBase, CLIENT_TEST_TOOLS: folder.replaceAll('\\', '/'),
  CLIENT_SCHEMA_TOOLS: path.join(root, 'tools/ros2-schema').replaceAll('\\', '/') };
if (nativeSuite) Object.assign(environment, { ROS_DOMAIN_ID: '58', ZENOH_WS_PORT: String(wsPort), ZENOH_BIND: '127.0.0.1',
  NATIVE_REMOTE_IMAGE: 'rds2p/zenoh-remote-api:1.10.2' });
const composeArgs = ['compose', '-f', path.join(root, nativeSuite ? 'docker/zenoh-native.compose.yaml' : 'tools/ros2-zenoh-spike/compose.yaml'),
  '-f', path.join(folder, nativeSuite ? 'compose.qos.yaml' : 'compose.test.yaml'), '-p', project];
function command(binary, args, { background = false, cwd = root } = {}) {
  const child = spawn(binary, args, { cwd, env: { ...environment, PYTHONIOENCODING: 'utf-8' }, windowsHide: true });
  children.add(child);
  let stdout = '', stderr = '';
  child.stdout.on('data', data => { stdout += data; }); child.stderr.on('data', data => { stderr += data; });
  const done = new Promise((resolve, reject) => {
    child.once('error', reject);
    child.once('close', code => {
      children.delete(child); diagnostics.commands.push({ binary, args, code, stdout, stderr });
      if (code === 0) resolve(stdout); else reject(new Error(`${binary} exited ${code}\n${stdout}\n${stderr}`));
    });
  });
  if (background) { done.catch(() => {}); return { child, done }; }
  return done;
}
const compose = (...args) => command('docker', [...composeArgs, ...args]);
function ros(args, options = {}) {
  return command('docker', [...composeArgs, 'exec', '-T', 'ros', '/spike/ros-entrypoint.sh', ...args], options);
}
function probe(mode, file, options = {}) {
  const args = ['python3', '/client-tests/probe.py', mode, '--namespace', namespace, '--output', '/results/' + file, ...options.args ?? []];
  return ros(options.extension ? ['bash', '/client-tests/with-extension.sh', ...args] : args, { background: options.background });
}
async function jsonFile(name) { return JSON.parse(await readFile(path.join(output, name))); }
async function poll(action, predicate, timeout = 30000) {
  const deadline = performance.now() + timeout; let last;
  while (performance.now() < deadline) {
    try { last = await action(); if (predicate(last)) return last; } catch (error) { last = String(error); }
    await pause(100);
  }
  throw new Error('Condition timed out: ' + JSON.stringify(last));
}
async function cdp(method, params = {}) {
  const id = ++requestId;
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => { pending.delete(id); reject(new Error(`CDP timeout ${method}`)); }, 60000);
    pending.set(id, { resolve, reject, timer }); ws.send(JSON.stringify({ id, method, params }));
  });
}
async function evaluate(expression) {
  const trace = { expression: expression.slice(0, 1600), started: new Date().toISOString() };
  (diagnostics.evaluations ??= []).push(trace);
  if (diagnostics.evaluations.length > 30) diagnostics.evaluations.shift();
  const result = await cdp('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true, timeout: 55000 });
  trace.finished = new Date().toISOString();
  if (result.exceptionDetails) throw new Error(JSON.stringify(result.exceptionDetails));
  return result.result.value;
}
function pass(id, details) { Object.assign(report.tests.find(test => test.id === id), { status: 'PASS', details }); console.log(JSON.stringify({ id, status: 'PASS' })); }
async function sourceHashes() {
  const files = [
    ...['rosClient.js', 'zenohTransport.js', 'zenohWorker.js', 'topicBindings.js', 'rosCodecs.js'].map(name => 'experiments/rds-2p_mujoco_wasm/src/ros/' + name),
    'experiments/rds-2p_mujoco_wasm/package.json', 'experiments/rds-2p_mujoco_wasm/package-lock.json',
    'tools/ros2-zenoh-spike/compose.yaml', 'tools/ros2-zenoh-spike/remote-api.json5', 'tools/ros2-zenoh-spike/cyclonedds.xml',
  ];
  if (nativeSuite) files.push('docker/zenoh-native.compose.yaml', ...['ros.Dockerfile', 'remote-api.Dockerfile', 'ros2dds.json5', 'remote-api.json5', 'cyclonedds.xml', 'run.mjs'].map(name => 'docker/zenoh-native/' + name));
  if (faultsSuite) files.push('experiments/rds-2p_mujoco_wasm/tools/motor-tests/fault-browser.js');
  if (appSuite) files.push('experiments/rds-2p_mujoco_wasm/src/vision/vision.js', 'experiments/rds-2p_mujoco_wasm/tools/motor-tests/vision-capture.test.mjs');
  if (appSuite) files.push(...['src/ros/bridgeHealth.js', 'src/sim/rosFeedback.js', 'src/sim/externalMotors.js', 'src/sim/motorAngles.js', 'src/sim/rosMotorControl.js', 'src/sim/rosBindings.js', 'src/sim/sim.js', 'src/sim/motionPlayer.js', 'src/ui/zenohControl.js', 'index.html', 'tools/zenoh/native.js', 'tools/zenoh/native.webpack.cjs', 'tools/prepare_ros_web.mjs', 'tools/motor-tests/fixtures.json', 'tools/motor-tests/provenance.json', 'tools/motor-tests/browser.js', 'tools/motor-tests/fixtures-browser.js', 'tools/motor-tests/baseline/externalMotors.js', 'tools/motor-tests/baseline/motorAngles.js'].map(name => 'experiments/rds-2p_mujoco_wasm/' + name));
  for (const name of await readdir(folder, { recursive: true })) if (/\.(?:mjs|js|cjs|py|sh|msg|xml|yaml)$/.test(name)) files.push('tools/ros2-client-tests/' + name.replaceAll('\\', '/'));
  return Object.fromEntries(await Promise.all(files.sort().map(async name => [name, createHash('sha256').update(await readFile(path.join(root, name))).digest('hex')])));
}
async function infrastructure() {
  const lines = (await compose('ps', '--format', 'json')).trim();
  const services = (lines.startsWith('[') ? JSON.parse(lines) : lines.split(/\r?\n/).filter(Boolean).map(line => JSON.parse(line)))
    .sort((a, b) => a.Service.localeCompare(b.Service));
  const result = [];
  for (const service of services) {
    const inspect = JSON.parse(await command('docker', ['inspect', service.ID]));
    result.push({ service: service.Service, id: inspect[0].Id, image: inspect[0].Image, startedAt: inspect[0].State.StartedAt, restartCount: inspect[0].RestartCount });
  }
  return result;
}
try {
  report.revision = (await command('git', ['rev-parse', 'HEAD'])).trim();
  report.sourceHashes = await sourceHashes();
  console.log('Running lifecycle race tests');
  report.lifecycleTests = await command(process.execPath, ['--test', 'tools/ros2-client-tests/lifecycle.test.mjs']);
  if (!values['no-build']) {
    const downloads = path.join(root, 'build/ros2-zenoh-spike-downloads'); await mkdir(downloads, { recursive: true });
    const archive = path.join(downloads, path.basename(new URL(versions.remoteApiArchive).pathname));
    let bytes; try { bytes = await readFile(archive); } catch {}
    if (!bytes) { const response = await fetch(versions.remoteApiArchive, { signal: AbortSignal.timeout(180000) }); assert(response.ok); bytes = Buffer.from(await response.arrayBuffer()); }
    assert.equal(createHash('sha256').update(bytes).digest('hex'), versions.remoteApiSha256);
    await writeFile(archive, bytes);
    if (nativeSuite) await command('docker', ['build', '-f', 'docker/zenoh-native/remote-api.Dockerfile', '-t', environment.NATIVE_REMOTE_IMAGE, downloads]);
    await compose('build');
  }
  console.log('Starting unchanged native infrastructure and generating installed ROS schemas');
  composeStarted = true; await compose('up', '-d', '--no-build');
  await ros(['python3', '/schema-tools/generate.py', 'generate', '--types-file', '/schema-tools/types.json',
    '--search-path', '/opt/ros/humble/share', '--search-path', '/ws/install', '--output', '/results/base']);
  report.infrastructureBefore = await infrastructure();
  if (nativeSuite) report.resolvedCompose = JSON.parse(await compose('config', '--format', 'json'));
  if (appSuite) {
    const provenance = JSON.parse(await readFile(path.join(app, 'tools/motor-tests/provenance.json')));
    for (const [file, expected] of Object.entries(provenance.files)) assert.equal(createHash('sha256').update((await readFile(path.join(app, 'tools/motor-tests', file), 'utf8')).replace(/\r\n?/g, '\n')).digest('hex'), expected);
    report.fixtureProvenance = provenance;
    await command(process.execPath, ['experiments/rds-2p_mujoco_wasm/tools/prepare_ros_web.mjs', '--schemas', path.join(output, 'base/schemas.json'), '--ros-manifest', path.join(output, 'base/manifest.json')]);
    report.motorUnitChecks = await command(process.execPath, ['tools/check_zenoh_motors.mjs'], { cwd: app });
    report.cameraOwnershipTests = await command(process.execPath, ['--test', 'tools/motor-tests/vision-capture.test.mjs'], { cwd: app });
    report.motorAngleChecks = await command(process.execPath, ['tools/check_motor_angles.mjs'], { cwd: app });
    command('python', ['-u', 'tools/serve.py', '--host', '127.0.0.1', '--port', String(appPort)], { background: true, cwd: app });
    await poll(async () => (await fetch(`http://127.0.0.1:${appPort}/`)).ok, Boolean);
  }
  await command(process.execPath, ['tools/ros2-zenoh-spike/node_modules/webpack-cli/bin/cli.js', '--config', 'tools/ros2-client-tests/webpack.config.cjs']);
  web = httpServer(async (req, res) => {
    try {
      const pathname = new URL(req.url, 'http://localhost').pathname;
      if (pathname === '/') { res.setHeader('Content-Type', 'text/html; charset=utf-8'); res.end('<!doctype html><meta charset="utf-8"><title>ROS client acceptance</title><pre>Stage 3 client tests</pre><script type="module" src="/dist/browser.js"></script>'); return; }
      let filename;
      if (pathname.startsWith('/dist/')) filename = path.join(root, 'build/ros2-client-tests-bundle', path.basename(pathname));
      else if (/^\/fixtures\/(?:base|extended)\/(?:manifest|schemas)\.json$/.test(pathname)) filename = path.join(output, pathname.slice('/fixtures/'.length));
      else throw new Error('Unknown resource');
      res.setHeader('Content-Type', filename.endsWith('.js') ? 'text/javascript' : filename.endsWith('.wasm') ? 'application/wasm' : 'application/json');
      res.setHeader('Cache-Control', 'no-store'); res.end(await readFile(filename));
    } catch { res.statusCode = 404; res.end('Not found'); }
  });
  await new Promise(resolve => web.listen(0, '127.0.0.1', resolve));
  proxy = tcpServer(client => {
    const upstream = tcpConnect(wsPort, '127.0.0.1'); sockets.add(client); sockets.add(upstream);
    function forward(source, destination, data) {
      if (blackhole) { droppedBytes += data.length; return; }
      destination.write(data);
      if (bandwidth > 0) {
        source.pause();
        const timer = setTimeout(() => { if (!source.destroyed) source.resume(); }, Math.ceil(data.length * 1000 / bandwidth));
        timer.unref();
      }
    }
    client.on('data', data => forward(client, upstream, data));
    upstream.on('data', data => forward(upstream, client, data));
    for (const socket of [client, upstream]) { socket.on('error', () => {}); socket.on('close', () => sockets.delete(socket)); }
    client.on('end', () => upstream.end()); upstream.on('end', () => client.end());
  });
  await new Promise(resolve => proxy.listen(0, '127.0.0.1', resolve));
  if (appSuite) {
    try { previousBrowserConfig = await readFile(testConfigPath); } catch {}
    await writeFile(testConfigPath, JSON.stringify({ endpoint: 'ws/127.0.0.1:' + proxy.address().port, namespace })); configWritten = true;
  }
  chrome = spawn(values.chrome, [...faultsSuite ? [] : ['--headless=new'], '--no-first-run', '--no-default-browser-check',
    `--user-data-dir=${path.join(output, 'chrome-profile')}`, `--remote-debugging-port=${debugPort}`, '--remote-debugging-address=127.0.0.1',
    '--disable-background-timer-throttling', '--disable-renderer-backgrounding', '--disable-backgrounding-occluded-windows',
    ...appSuite && !faultsSuite ? ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] : [], 'about:blank'], { windowsHide: true });
  chrome.on('error', error => { diagnostics.browserError = String(error); });
  // Drain pipes even during long runs; otherwise a full stderr pipe can block Chrome.
  for (const stream of ['stdout', 'stderr']) chrome[stream].on('data', chunk => {
    diagnostics['chrome' + stream] = ((diagnostics['chrome' + stream] ?? '') + chunk.toString()).slice(-262144);
  });
  chrome.on('exit', (code, signal) => { diagnostics.chromeExit = { code, signal }; });
  const tabs = await poll(async () => (await fetch(`http://127.0.0.1:${debugPort}/json/list`)).json(), tabs => tabs.some(tab => tab.type === 'page'));
  ws = new WebSocket(tabs.find(tab => tab.type === 'page').webSocketDebuggerUrl);
  await new Promise((resolve, reject) => { ws.addEventListener('open', resolve, { once: true }); ws.addEventListener('error', reject, { once: true }); });
  ws.addEventListener('message', ({ data }) => {
    const message = JSON.parse(data);
    if (message.id) { const entry = pending.get(message.id); if (!entry) return; clearTimeout(entry.timer); pending.delete(message.id);
      if (message.error) entry.reject(new Error(JSON.stringify(message.error))); else entry.resolve(message.result); }
    else if (message.method === 'Runtime.exceptionThrown') diagnostics.exceptions.push(message.params);
    else if (message.method === 'Runtime.consoleAPICalled') diagnostics.console.push(message.params.args.map(arg => arg.value ?? arg.description));
  });
  await cdp('Runtime.enable'); await cdp('Page.enable'); report.browser = await cdp('Browser.getVersion');
  if (appSuite) {
    await cdp('Network.enable'); await cdp('Network.setBlockedURLs', { urls: ['*/models/laya/*', '*/models/stt/*', '*huggingface.co/*'] });
    await cdp('Page.navigate', { url: `http://127.0.0.1:${appPort}/?namespace=${encodeURIComponent(namespace)}` });
    await poll(() => evaluate('!!window.__panda?.sim?.player && !!document.getElementById("zenoh-toggle")?.onclick'), Boolean, 90000);
    const appURL = `http://127.0.0.1:${appPort}/`;
    const runFaultLoadAcceptance = faultsSuite ? (await import('./fault-load-suite.mjs')).runFaultLoadAcceptance : null;
    const reload = async () => {
      await cdp('Page.navigate', { url: appURL + '?namespace=' + encodeURIComponent(namespace) });
      await poll(() => evaluate('!!window.__panda?.sim?.player && !!document.getElementById("zenoh-toggle")?.onclick'), Boolean, 90000);
    };
    const newPage = async ({namespace: otherNamespace, autoConnect = false}) => {
      const tab = await (await fetch(`http://127.0.0.1:${debugPort}/json/new?about:blank`, {method:'PUT'})).json();
      const socket = new WebSocket(tab.webSocketDebuggerUrl); let seq = 0; const calls = new Map();
      await new Promise((resolve,reject) => {socket.addEventListener('open',resolve,{once:true});socket.addEventListener('error',reject,{once:true});});
      socket.addEventListener('message',({data}) => {const msg=JSON.parse(data);const c=calls.get(msg.id);if(c){calls.delete(msg.id);clearTimeout(c.timer);msg.error?c.reject(new Error(JSON.stringify(msg.error))):c.resolve(msg.result);}});
      const send=(method,params={})=>new Promise((resolve,reject)=>{const id=++seq;const timer=setTimeout(()=>{calls.delete(id);reject(new Error('Secondary CDP timeout'));},60000);calls.set(id,{resolve,reject,timer});socket.send(JSON.stringify({id,method,params}));});
      const ev=async expression=>{const r=await send('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true,timeout:55000});if(r.exceptionDetails)throw new Error(JSON.stringify(r.exceptionDetails));return r.result.value;};
      await send('Network.enable'); await send('Network.setBlockedURLs',{urls:['*/models/laya/*','*/models/stt/*','*huggingface.co/*']});
      await send('Page.navigate',{url:appURL+'?namespace='+encodeURIComponent(otherNamespace)+(autoConnect?'&zenoh':'')});
      await poll(()=>ev('!!window.__panda?.sim?.player && !!document.getElementById("zenoh-toggle")?.onclick'),Boolean,90000);
      return {evaluate:ev,close:async()=>{await ev('window.__panda.sim.rosControl.local()');await send('Page.close');socket.close();}};
    };
    await (feedbackSuite ? runFeedbackAcceptance : faultsSuite ? runFaultLoadAcceptance : runMotorAcceptance)({ evaluate, ros, compose, output, namespace, report, pass, poll, pause, jsonFile, newPage, appURL, reload, cameraOnly: values['camera-only'], focus: () => cdp('Page.bringToFront'),
      setCurrent: id => { currentTest = id; }, fault: value => { blackhole = value; }, throttle: value => { bandwidth = value; } });
  } else {
  await cdp('Page.navigate', { url: `http://127.0.0.1:${web.address().port}/` });
  await poll(() => evaluate('!!window.clientTest'), Boolean);
  if (qosSuite) {
    await command(process.execPath, ['docker/zenoh-native/run.mjs', 'config', '--project', project, '--domain', '58', '--ws-port', String(wsPort), '--namespace', namespace, '--output', output]);
    await runQosAcceptance({ evaluate, ros, compose, output, namespace, report, pass, poll, pause, jsonFile, infrastructure,
      config: await jsonFile('browser-config.json'), setCurrent: id => { currentTest = id; } });
  } else {
  console.log('Connecting the production SDK worker and registering five handles');
  currentTest = 'API-01';
  const initial = await evaluate(`clientTest.init(${JSON.stringify({ endpoint: 'ws/127.0.0.1:' + proxy.address().port, namespace })})`);
  assert.equal(initial.transport.sdkSessions, 1); assert.equal(initial.transport.resources, 5);
  const baseProbe = probe('base', 'base-ros.json', { background: true });
  await poll(() => jsonFile('base-ros.json'), value => value.ready);
  await pause(1800); await evaluate('clientTest.publishBase()');
  const baseReceived = await poll(() => evaluate('clientTest.state.received'), value => value.every(items => items.length === 10));
  await baseProbe.done;
  const baseRos = await jsonFile('base-ros.json');
  for (let topic = 0; topic < 3; topic++) assert.deepEqual(baseReceived[topic].map(message => message.data), Array.from({ length: 10 }, (_, index) => `ROS:${topic}:${index}:Панда 🐼`));
  for (let topic = 0; topic < 2; topic++) assert.deepEqual(baseRos.received[namespace + ['/to_ros/one', '/to_ros/two'][topic]], Array.from({ length: 5 }, (_, index) => `browser:${topic}:${index}:Панда 🐼`));
  pass('API-01', { sdkSessions: initial.transport.sdkSessions, subscriptions: 3, publishers: 2, rosToBrowser: 30, browserToRos: 10 });
  currentTest = 'API-02'; const cycles = await evaluate('clientTest.cycle()');
  await probe('publish', 'after-close.json', { args: ['--topic', namespace + '/cycle'] });
  await pause(300); assert.equal(await evaluate('clientTest.state.cycleCallbacks'), 0); pass('API-02', { ...cycles, callbacksAfterClose: 0 });
  currentTest = 'API-03'; pass('API-03', await evaluate('clientTest.binaryFanout()'));
  currentTest = 'API-05'; const isolation = await evaluate('clientTest.errorsAndNames()');
  const queues = await evaluate('clientTest.queues()'); pass('API-05', { ...isolation, queues });
  currentTest = 'API-06';
  const expectedNames = [namespace + '/from_ros/one', namespace + '/from_ros/two', namespace.replace(/\/nested\/sim$/, '') + '/absolute'];
  for (let index = 0; index < 3; index++) { assert.equal(baseReceived[index][0].topic, expectedNames[index]); assert.equal(baseReceived[index][0].key, expectedNames[index].slice(1)); }
  pass('API-06', { expectedNames, invalidNamesBeforeSDK: isolation.invalidNamesBeforeSDK });
  currentTest = 'EXT-01'; await evaluate('clientTest.addString()');
  await probe('string', 'extension-string.json');
  assert((await evaluate('clientTest.state.stringExtension')).length >= 1);
  assert.deepEqual(await infrastructure(), report.infrastructureBefore);
  pass('EXT-01', { ros: await jsonFile('extension-string.json'), infrastructureUnchanged: true });
  currentTest = 'EXT-02'; console.log('Compiling a new test-only ROS interface after infrastructure startup');
  await ros(['bash', '/client-tests/prepare_interfaces.sh']);
  await ros(['bash', '/client-tests/with-extension.sh', 'python3', '/schema-tools/generate.py', 'generate',
    '--types-file', '/schema-tools/types.json', '--type', 'browser_test_interfaces/msg/Envelope',
    '--search-path', '/opt/ros/humble/share', '--search-path', '/ws/install', '--search-path', '/tmp/client-interfaces/install', '--output', '/results/extended']);
  await evaluate('clientTest.addType()');
  await probe('extension', 'extension-type.json', { extension: true });
  assert((await evaluate('clientTest.state.typeExtension')).length >= 1);
  assert.deepEqual(await infrastructure(), report.infrastructureBefore);
  assert.deepEqual(await sourceHashes(), report.sourceHashes);
  pass('EXT-02', { ros: await jsonFile('extension-type.json'), baselineSchemaAbsent: true, transportAndInfrastructureUnchanged: true });
  currentTest = 'API-04';
  const generationBefore = await evaluate('clientTest.snapshot().generation');
  const cutAt = performance.now(); blackhole = true;
  await poll(() => evaluate('clientTest.snapshot().state'), value => value === 'RECONNECTING', 15000);
  const detectionMs = performance.now() - cutAt; assert(droppedBytes > 0); assert(detectionMs <= 15000);
  assert.equal(await evaluate('clientTest.offlinePublish()'), 'NOT_CONNECTED');
  await pause(700); blackhole = false;
  const restoredAt = performance.now();
  const restored = await poll(() => evaluate('clientTest.snapshot()'), value => value.state === 'CONNECTED' && value.registered === 2, 15000);
  const recoveryMs = performance.now() - restoredAt;
  assert.equal(restored.generation, generationBefore + 1); assert.equal(restored.metrics.maxConcurrentAttempts, 1);
  assert(restored.handles.every(handle => handle.metrics.registrations === 2));
  await probe('extension', 'extension-reconnected.json', { extension: true });
  report.connectionFault = { detectionMs, recoveryMs, droppedBytes, generationBefore, generationAfter: restored.generation,
    registrationCounts: restored.handles.map(handle => handle.metrics.registrations) };
  const cancelled = await evaluate(`clientTest.cancelConnect(${JSON.stringify('ws/127.0.0.1:' + await port())})`);
  pass('API-04', { offlineBeforeConnect: 'NOT_CONNECTED', closedHandle: 'HANDLE_CLOSED', duringReconnect: 'NOT_CONNECTED', noReplay: 'lifecycle test', ...report.connectionFault, cancelled });
  report.infrastructureAfter = await infrastructure(); assert.deepEqual(report.infrastructureAfter, report.infrastructureBefore);
  report.finalState = await evaluate('clientTest.state');
  assert.deepEqual(diagnostics.exceptions, []);
  const allowed = new Set(['INVALID_LENGTH', 'HANDLER_ERROR', 'QUEUE_OVERFLOW', 'TRANSPORT_TIMEOUT']);
  assert(report.finalState.errors.every(error => allowed.has(error.code)), JSON.stringify(report.finalState.errors));
  report.closed = await evaluate('clientTest.close()'); assert.equal(report.closed.state, 'CLOSED');
  }
  }
  assert.deepEqual(diagnostics.exceptions, []);
  assert.deepEqual(await sourceHashes(), report.sourceHashes, 'Sources changed during acceptance');
  const screenshot = await cdp('Page.captureScreenshot', { format: 'png' }); await writeFile(path.join(output, 'browser.png'), Buffer.from(screenshot.data, 'base64'));
  assert(report.tests.every(test => test.status === 'PASS')); report.status = 'PASS';
} catch (error) {
  report.status = 'FAIL'; report.error = error.stack; report.failedAt = currentTest;
  const test = report.tests.find(test => test.id === currentTest); if (test) Object.assign(test, { status: 'FAIL', error: String(error) });
  console.error(error.stack); process.exitCode = 1;
} finally {
  blackhole = false;
  if (ws?.readyState === WebSocket.OPEN) {
    try { report.cleanupSnapshot = await evaluate(appSuite ? '__panda.sim.rosControl.local()' : qosSuite ? 'qosTest.close()' : 'clientTest.close()'); } catch {}
    try { await cdp('Browser.close'); } catch {} ws.close();
  }
  chrome?.kill(); for (const socket of sockets) socket.destroy(); proxy?.close(); web?.close();
  if (composeStarted) {
    try { diagnostics.composeLogs = await compose('logs', '--no-color'); } catch {}
    try { await compose('down', '--timeout', '5'); } catch (error) { report.cleanupError = String(error); report.status = 'FAIL'; process.exitCode = 1; }
  }
  for (const child of children) child.kill(); for (const entry of pending.values()) clearTimeout(entry.timer);
  if (configWritten) { if (previousBrowserConfig) await writeFile(testConfigPath, previousBrowserConfig); else await unlink(testConfigPath); }
  report.finished = new Date().toISOString();
  await writeFile(path.join(output, 'report.json'), JSON.stringify(report, null, 2));
  await writeFile(path.join(output, 'diagnostics.json'), JSON.stringify(diagnostics, null, 2));
  console.log(JSON.stringify({ status: report.status, report: path.join(output, 'report.json') }));
}
