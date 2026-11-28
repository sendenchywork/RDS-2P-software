import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { createServer as tcpServer, connect as tcpConnect } from 'node:net';
import { createServer as httpServer } from 'node:http';
import { mkdir, readFile, writeFile, appendFile } from 'node:fs/promises';
import { createHash, randomUUID } from 'node:crypto';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';

const { values } = parseArgs({ options: {
  chrome: { type: 'string' }, 'no-build': { type: 'boolean' }, keep: { type: 'boolean' },
  demo: { type: 'boolean' }, 'demo-seconds': { type: 'string', default: '900' },
} });
assert(values.chrome, 'Pass --chrome with a Chromium/Chrome executable');
assert(typeof WebSocket === 'function', 'Node.js >=22 is required');
const root = fileURLToPath(new URL('./', import.meta.url));
const project = path.resolve(root, '../..');
const versions = JSON.parse(await readFile(path.join(root, 'versions.json'), 'utf8'));
const runId = 'r' + randomUUID().replaceAll('-', '');
const composeProject = 'rds2p-spike-' + runId.slice(0, 12);
const output = path.join(project, 'build/ros2-zenoh-spike', runId);
await mkdir(output, { recursive: true });
const demoSeconds = Number(values['demo-seconds']);
assert(Number.isInteger(demoSeconds) && demoSeconds >= 30 && demoSeconds <= 3600, 'demo-seconds must be 30..3600');
const demoExpiresAt = Date.now() + demoSeconds * 1000;
const demoTopics = Object.fromEntries(Object.entries({ fromRos: 'from_ros', motor: 'motor_commands', fromBrowser: 'from_browser', ack: 'ack' }).map(([name, suffix]) => [name, `integration/${runId}/${suffix}`]));
let demoStop = false;
const testIds = values.demo ? ['DEMO-01', 'DEMO-02', 'DEMO-03'] : ['NET-01', 'NET-02', 'NET-03', 'CDR-00', 'NET-04', 'NET-05'];
const report = { runId, started: new Date().toISOString(), versions, tests: testIds.map(id => ({ id, status: 'NOT RUN' })), status: 'RUNNING' };
let currentTest = 'setup';
const diagnostics = { exceptions: [], console: [], commands: [] };
const pause = ms => new Promise(resolve => setTimeout(resolve, ms));
const children = new Set();
const sockets = new Set();
let chrome, web, proxy, ws, composeStarted = false;
let blackhole = false;
let droppedBytes = 0;
let requestId = 0;
const pending = new Map();

async function freePort() {
  const server = tcpServer();
  await new Promise((resolve, reject) => { server.once('error', reject); server.listen(0, '127.0.0.1', resolve); });
  const port = server.address().port;
  await new Promise(resolve => server.close(resolve));
  return port;
}
const wsPort = await freePort();
const debugPort = await freePort();
const environment = { ...process.env, SPIKE_RESULTS: output.replaceAll('\\', '/'), SPIKE_WS_PORT: String(wsPort), SPIKE_ROS_BASE: versions.rosBase };
const composeArgs = ['compose', '-f', path.join(root, 'compose.yaml'), '-p', composeProject];

function command(binary, args, options = {}) {
  const child = spawn(binary, args, { cwd: root, env: environment, windowsHide: true });
  children.add(child);
  let stdout = '', stderr = '';
  child.stdout.on('data', data => { stdout += data; if (options.logFile) void appendFile(options.logFile, data).catch(() => {}); });
  child.stderr.on('data', data => { stderr += data; });
  const done = new Promise((resolve, reject) => {
    child.once('error', reject);
    child.once('close', code => {
      children.delete(child);
      diagnostics.commands.push({ binary, args, code, stdout, stderr });
      if (code === 0 || options.allowFailure) resolve({ code, stdout, stderr });
      else reject(new Error(`${binary} ${args.join(' ')} exited ${code}\n${stdout}\n${stderr}`));
    });
  });
  // A background probe can exit before its result is collected; retain its failure without an unhandled rejection.
  if (options.background) { done.catch(() => {}); return { child, done }; }
  return done;
}
const docker = (...args) => command('docker', args);
const compose = (...args) => docker(...composeArgs, ...args);
function ros(mode, args, options = {}) {
  return command('docker', [...composeArgs, 'exec', '-T', 'ros', '/spike/ros-entrypoint.sh', 'python3', '/spike/ros_probe.py', mode, ...args], options);
}
async function poll(action, predicate, timeout = 30000) {
  const until = performance.now() + timeout;
  let last;
  while (performance.now() < until) {
    try { last = await action(); if (predicate(last)) return last; } catch (error) { last = String(error); }
    await pause(150);
  }
  throw new Error('Condition timed out: ' + JSON.stringify(last));
}
async function jsonFile(name) { return JSON.parse(await readFile(path.join(output, name), 'utf8')); }
function pass(id, details) {
  Object.assign(report.tests.find(test => test.id === id), { status: 'PASS', details });
  console.log(JSON.stringify({ id, status: 'PASS', details }));
}
async function cdp(method, params = {}) {
  const id = ++requestId;
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => { pending.delete(id); reject(new Error(`CDP timeout: ${method}`)); }, 30000);
    pending.set(id, { resolve, reject, timer });
    ws.send(JSON.stringify({ id, method, params }));
  });
}
async function evaluate(expression) {
  const result = await cdp('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true, timeout: 25000 });
  if (result.exceptionDetails) throw new Error(JSON.stringify(result.exceptionDetails));
  return result.result.value;
}

async function runDemo() {
  report.mode = 'live-demo';
  report.keys = demoTopics;
  const probe = ros('demo', ['--topic', '/integration/' + runId, '--output', '/results/demo-ros.json', '--timeout', String(demoSeconds)],
    { background: true, logFile: path.join(output, 'demo-ros.log') });
  await poll(() => evaluate('window.demo?.state.connected'), Boolean, 20000);
  const observed = await poll(() => evaluate('demo.state'), state => state.motors.length > 0 && state.strings.length > 0 && state.ros?.sent.some(entry => entry.motorDds && entry.stringDds));
  await writeFile(path.join(output, 'demo-observed.json'), JSON.stringify(observed, null, 2));
  const rosState = await jsonFile('demo-ros.json');
  const string = observed.strings.at(-1);
  const sourceString = rosState.sent.find(item => item.data === string.message.data);
  assert(sourceString, 'ROS source string missing');
  assert.equal(string.sha256, sourceString.stringDds.sha256);
  pass('DEMO-01', { rosSent: sourceString.data, browserReceived: string.message.data, bytes: string.bytes, sha256: string.sha256 });
  const motor = observed.motors.at(-1);
  const sourceMotor = rosState.sent.find(item => item.motorDds?.sha256 === motor.sha256);
  assert(sourceMotor, 'ROS source CDR bytes differ from received bytes');
  assert.deepEqual(motor.message, sourceMotor.motor);
  pass('DEMO-02', { rosSent: sourceMotor.motor, browserReceived: motor.message, cdrHex: motor.hex, bytes: motor.bytes, rosSerializationBytes: sourceMotor.motorCdrHex.split(' ').length, sha256: motor.sha256 });
  const text = 'Браузер → ROS · демо ' + runId.slice(-6) + ' · 0.37';
  await evaluate(`document.getElementById('send-text').value=${JSON.stringify(text)}; document.getElementById('send-button').click();`);
  const returned = await poll(() => evaluate('demo.state'), state => state.ros?.received.some(item => item.data === text) && state.ros?.rawReceived.some(item => item.data === text) && state.acks.some(item => item.message.data === text));
  const sent = returned.sent.find(item => item.message.data === text);
  const received = returned.ros.received.find(item => item.data === text);
  const receivedRaw = returned.ros.rawReceived.find(item => item.data === text);
  assert.equal(sent.sha256, received.sha256);
  const sentBytes = Buffer.from(sent.hex.replaceAll(' ', ''), 'hex');
  const rawBytes = Buffer.from(receivedRaw.cdrHex.replaceAll(' ', ''), 'hex');
  assert.deepEqual(rawBytes.subarray(0, sentBytes.length), sentBytes);
  assert(rawBytes.length - sentBytes.length >= 0 && rawBytes.length - sentBytes.length <= 3 && rawBytes.subarray(sentBytes.length).every(byte => byte === 0), 'Unexpected change beyond DDS alignment');
  assert.deepEqual(returned.errors, []);
  pass('DEMO-03', { browserSent: text, rosReceived: received.data, browserAcknowledgement: text, cdrHex: sent.hex, rosRawHex: receivedRaw.cdrHex, ddsPaddingBytes: rawBytes.length - sentBytes.length, sha256: sent.sha256 });
  const metrics = await cdp('Page.getLayoutMetrics');
  const screenshot = await cdp('Page.captureScreenshot', { format: 'png', captureBeyondViewport: true,
    clip: { x: 0, y: 0, width: metrics.cssContentSize.width, height: metrics.cssContentSize.height, scale: 1 } });
  await writeFile(path.join(output, 'demo.png'), Buffer.from(screenshot.data, 'base64'));
  report.demoUrl = `http://127.0.0.1:${web.address().port}/`;
  report.demoExpiresAt = new Date(demoExpiresAt).toISOString();
  report.status = 'DEMO READY';
  await writeFile(path.join(output, 'report.json'), JSON.stringify(report, null, 2));
  console.log(JSON.stringify({ status: 'DEMO READY', url: report.demoUrl, expiresAt: report.demoExpiresAt, screenshot: path.join(output, 'demo.png'), report: path.join(output, 'report.json') }));
  // Keep the observed, verified transport available for interactive use; the page can stop it.
  while (!demoStop && Date.now() < demoExpiresAt && probe.child.exitCode === null) await pause(500);
  if (probe.child.exitCode !== null) await probe.done;
}

try {
  report.sourceHashes = Object.fromEntries(await Promise.all([
    'run.mjs', 'browser.js', 'ros_probe.py', 'ros-entrypoint.sh', 'compose.yaml', 'cyclonedds.xml',
    'remote-api.json5', 'Dockerfile.ros', 'Dockerfile.remote-api', 'Dockerfile.ros.dockerignore',
    'interfaces/CMakeLists.txt', 'interfaces/package.xml', 'package.json', 'package-lock.json', 'versions.json', 'webpack.config.cjs',
    'demo.html', 'demo-browser.js',
  ].map(async name => [name, createHash('sha256').update(await readFile(path.join(root, name))).digest('hex')])));
  report.revision = (await command('git', ['-C', project, 'rev-parse', 'HEAD'])).stdout.trim();
  if (!values['no-build']) {
    console.log('Preparing pinned official binaries and Docker images');
    const downloads = path.join(project, 'build/ros2-zenoh-spike-downloads');
    await mkdir(downloads, { recursive: true });
    const archive = path.join(downloads, path.basename(new URL(versions.remoteApiArchive).pathname));
    let bytes;
    try { bytes = await readFile(archive); } catch {}
    if (!bytes) {
      const response = await fetch(versions.remoteApiArchive, { signal: AbortSignal.timeout(180000) });
      assert(response.ok, `Release download: HTTP ${response.status}`);
      bytes = Buffer.from(await response.arrayBuffer());
    }
    assert.equal(createHash('sha256').update(bytes).digest('hex'), versions.remoteApiSha256, 'Remote API archive checksum mismatch');
    await writeFile(archive, bytes);
    await compose('build');
  }
  console.log('Starting isolated Compose project ' + composeProject);
  composeStarted = true;
  await compose('up', '-d', '--no-build');
  await ros('fixtures', ['--output', '/results']);
  report.rosEnvironment = await jsonFile('ros-environment.json');
  report.schemaBundleSha256 = createHash('sha256').update(await readFile(path.join(output, 'motor.schema.json'))).digest('hex');
  assert.equal(report.rosEnvironment.ros_distro, versions.rosDistro);
  assert.equal(report.rosEnvironment.rmw, versions.rmw);
  const images = await compose('images', '--format', 'json');
  report.images = JSON.parse(images.stdout);

  web = httpServer(async (req, res) => {
    try {
      const pathname = new URL(req.url, 'http://localhost').pathname;
      if (values.demo && req.method === 'POST' && pathname === '/demo-stop') {
        demoStop = true; res.end('Stopping'); return;
      }
      if (pathname === '/') {
        res.setHeader('Content-Type', 'text/html; charset=utf-8');
        if (values.demo) {
          const html = await readFile(path.join(root, 'demo.html'), 'utf8');
          res.end(html.replace('__DEMO_CONFIG__', JSON.stringify({ endpoint: 'ws/127.0.0.1:' + proxy.address().port, topics: demoTopics, expiresAt: demoExpiresAt, runId })));
        } else res.end('<!doctype html><meta charset="utf-8"><title>ROS2 Zenoh integration spike</title><pre id="status">Loading</pre><script type="module" src="/dist/spike.js"></script>');
        return;
      }
      const folder = pathname.startsWith('/fixtures/') ? output : pathname.startsWith('/dist/') ? path.join(root, 'dist') : null;
      assert(folder, 'Unknown resource');
      const filename = path.basename(pathname);
      const body = await readFile(path.join(folder, filename));
      res.setHeader('Content-Type', filename.endsWith('.js') ? 'text/javascript' : filename.endsWith('.wasm') ? 'application/wasm' : filename.endsWith('.json') ? 'application/json' : 'application/octet-stream');
      res.setHeader('Cache-Control', 'no-store');
      res.end(body);
    } catch { res.statusCode = 404; res.end('Not found'); }
  });
  await new Promise(resolve => web.listen(0, '127.0.0.1', resolve));
  proxy = tcpServer(client => {
    const upstream = tcpConnect(wsPort, '127.0.0.1');
    sockets.add(client); sockets.add(upstream);
    client.on('data', data => { if (blackhole) droppedBytes += data.length; else upstream.write(data); });
    upstream.on('data', data => { if (blackhole) droppedBytes += data.length; else client.write(data); });
    for (const socket of [client, upstream]) {
      socket.on('error', () => {});
      socket.on('close', () => sockets.delete(socket));
    }
    client.on('end', () => upstream.end());
    upstream.on('end', () => client.end());
  });
  await new Promise(resolve => proxy.listen(0, '127.0.0.1', resolve));
  chrome = spawn(values.chrome, ['--headless=new', '--no-first-run', '--no-default-browser-check',
    `--user-data-dir=${path.join(output, 'chrome-profile')}`, `--remote-debugging-port=${debugPort}`,
    '--remote-debugging-address=127.0.0.1', '--window-size=1365,1100', 'about:blank'], { windowsHide: true });
  chrome.on('error', error => { diagnostics.browserError = String(error); });
  chrome.stderr.on('data', data => { diagnostics.chromeStderr = (diagnostics.chromeStderr || '') + data; });
  const targets = await poll(async () => (await fetch(`http://127.0.0.1:${debugPort}/json/list`)).json(), result => result.some(item => item.type === 'page'), 20000);
  ws = new WebSocket(targets.find(item => item.type === 'page').webSocketDebuggerUrl);
  await new Promise((resolve, reject) => { ws.addEventListener('open', resolve, { once: true }); ws.addEventListener('error', reject, { once: true }); });
  ws.addEventListener('message', event => {
    const message = JSON.parse(event.data);
    if (message.id) {
      const entry = pending.get(message.id);
      if (!entry) return;
      pending.delete(message.id); clearTimeout(entry.timer);
      if (message.error) entry.reject(new Error(JSON.stringify(message.error))); else entry.resolve(message.result);
    } else if (message.method === 'Runtime.exceptionThrown') diagnostics.exceptions.push(message.params.exceptionDetails);
    else if (message.method === 'Runtime.consoleAPICalled') diagnostics.console.push(message.params.args.map(arg => arg.value ?? arg.description));
  });
  await cdp('Runtime.enable'); await cdp('Page.enable');
  report.browser = await cdp('Browser.getVersion');
  await cdp('Page.navigate', { url: `http://127.0.0.1:${web.address().port}/` });
  if (values.demo) {
    await runDemo();
  } else {
  await poll(() => evaluate('!!window.spike'), Boolean, 15000);
  await evaluate(`spike.open(${JSON.stringify('ws/127.0.0.1:' + proxy.address().port)})`);
  const namespace = 'integration/' + runId;
  report.keys = { fromRos: namespace + '/from_ros', fromBrowser: namespace + '/from_browser', retained: namespace + '/retained' };
  const series = await jsonFile('strings.json');
  currentTest = 'NET-01';
  await evaluate(`spike.subscribe(${JSON.stringify(report.keys.fromRos)}, 'fromRos')`);
  await ros('publish', ['--topic', '/' + report.keys.fromRos, '--output', '/results/published.json']);
  const received = await poll(() => evaluate('spike.state'), state => state.received.fromRos.length >= series.length);
  assert.deepEqual(received.received.fromRos, series); assert.deepEqual(received.errors, []);
  pass('NET-01', { received: received.received.fromRos.length, empty: received.received.fromRos[0], unicode: received.received.fromRos[1] });

  currentTest = 'NET-02';
  const receiving = ros('receive', ['--topic', '/' + report.keys.fromBrowser, '--output', '/results/received.json'], { background: true });
  await poll(() => jsonFile('receiver-ready.json'), result => result.ready);
  await evaluate(`spike.publish(${JSON.stringify(report.keys.fromBrowser)}, ${JSON.stringify(series)})`);
  await receiving.done;
  const fromBrowser = await jsonFile('received.json');
  assert.deepEqual(fromBrowser.received, series);
  pass('NET-02', { received: fromBrowser.received.length });
  currentTest = 'NET-03';
  const runtime = await compose('top');
  assert(!runtime.stdout.includes('bridge.py'), 'Legacy adapter unexpectedly running');
  pass('NET-03', { services: ['ros', 'ros2dds', 'remote-api'], legacyAdapterPresent: false });

  currentTest = 'CDR-00';
  const motor = await evaluate('spike.readMotorFixture()');
  assert.deepEqual(motor.message, await jsonFile('motor.expected.json'));
  assert.deepEqual(motor.header, [0, 1, 0, 0]);
  pass('CDR-00', { commands: motor.message.commands.length, bytes: motor.bytes, encapsulation: motor.header, message: motor.message });

  currentTest = 'NET-04';
  const retained = ros('retain', ['--topic', '/' + report.keys.retained, '--output', '/results/retained.json', '--timeout', '35'], { background: true });
  const saved = await poll(() => jsonFile('retained.json'), result => result.count === 1);
  await pause(1500);
  await evaluate(`spike.subscribe(${JSON.stringify(report.keys.retained)}, 'retained')`);
  const late = await poll(() => evaluate('spike.state.received.retained'), result => result.length >= 1);
  assert.equal(late[0], saved.published[0]);
  const cached = await evaluate(`spike.queryHistory(${JSON.stringify(report.keys.retained)})`);
  assert(cached.includes(saved.published[0]), 'Official advanced cache query did not return retained value');
  pass('NET-04', { rosPublications: saved.count, lateReceived: late[0], cacheQueryValues: cached });
  retained.child.kill();

  currentTest = 'NET-05';
  await poll(() => evaluate('spike.state.successfulPings'), count => count >= 2);
  blackhole = true;
  const cutAt = performance.now();
  const failed = await poll(() => evaluate('spike.state.linkFailure'), Boolean, 15000);
  const detectionMs = performance.now() - cutAt;
  assert(detectionMs <= 15000); assert(droppedBytes > 0); assert.equal(sockets.size, 2, 'Fault injection closed a transport socket');
  pass('NET-05', { detectionMs, droppedBytes, openProxySockets: sockets.size, mechanism: 'Remote API Session.info deadline', failure: failed.reason });
  currentTest = 'postconditions';
  blackhole = false;
  report.state = await evaluate('spike.state');
  assert.deepEqual(report.state.errors, []);
  assert.deepEqual(diagnostics.exceptions, [], 'Uncaught browser exceptions');
  const screenshot = await cdp('Page.captureScreenshot', { format: 'png' });
  await writeFile(path.join(output, 'browser.png'), Buffer.from(screenshot.data, 'base64'));
  }
  report.status = 'PASS';
} catch (error) {
  report.status = 'FAIL'; report.error = error.stack; console.error(error.stack);
  report.failedAt = currentTest;
  const failedTest = report.tests.find(test => test.id === currentTest);
  if (failedTest) Object.assign(failedTest, { status: 'FAIL', error: String(error) });
} finally {
  blackhole = false;
  if (ws?.readyState === WebSocket.OPEN) {
    try { await evaluate(values.demo ? 'window.demo?.close?.()' : 'spike.close()'); } catch {}
    try { await cdp('Browser.close'); } catch {}
    ws.close();
  }
  chrome?.kill();
  for (const socket of sockets) socket.destroy();
  proxy?.close(); web?.close();
  if (composeStarted) {
    try { diagnostics.composeLogs = (await compose('logs', '--no-color')).stdout; } catch (error) { diagnostics.cleanupError = String(error); report.status = 'FAIL'; }
    if (!values.keep) { try { await compose('down', '--timeout', '5'); } catch (error) { diagnostics.cleanupError = String(error); report.status = 'FAIL'; } }
  }
  for (const child of children) child.kill();
  for (const entry of pending.values()) clearTimeout(entry.timer);
  report.finished = new Date().toISOString();
  await writeFile(path.join(output, 'report.json'), JSON.stringify(report, null, 2));
  await writeFile(path.join(output, 'diagnostics.json'), JSON.stringify(diagnostics, null, 2));
  console.log(JSON.stringify({ status: report.status, report: path.join(output, 'report.json') }));
  if (report.status !== 'PASS') process.exitCode = 1;
}
