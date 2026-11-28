import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { createServer } from 'node:http';
import { createServer as tcpServer } from 'node:net';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { createHash, randomUUID } from 'node:crypto';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { parseArgs } from 'node:util';

const { values } = parseArgs({ options: { chrome: { type: 'string' }, 'no-build': { type: 'boolean' } } });
assert(values.chrome, 'Pass --chrome <Chromium executable>');
const root = fileURLToPath(new URL('../../../', import.meta.url));
const runId = 'r' + randomUUID().replaceAll('-', '');
const output = path.join(root, 'build/ros2-schema-tests', runId);
await mkdir(output, { recursive: true });
const image = 'rds2p/ros2-schema-tests:humble';
const report = { runId, started: new Date().toISOString(), status: 'RUNNING', tests: [] };
const diagnostics = { commands: [], exceptions: [] };
let chrome, web, ws, requestId = 0;
const pending = new Map();
const pause = ms => new Promise(resolve => setTimeout(resolve, ms));
async function command(binary, args, options = {}) {
  return new Promise((resolve, reject) => {
    const child = spawn(binary, args, { cwd: root, windowsHide: true });
    let stdout = '', stderr = '';
    child.stdout.on('data', chunk => { stdout += chunk; });
    child.stderr.on('data', chunk => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', code => {
      diagnostics.commands.push({ binary, args, code, stdout, stderr });
      if (code === 0) resolve(stdout);
      else reject(new Error(`${binary} exited ${code}\n${stdout}\n${stderr}`));
    });
  });
}
async function docker(...args) { return command('docker', args); }
async function ros(...args) { return docker('run', '--rm', '--mount', `type=bind,source=${output},target=/results`, image, 'python3', ...args); }
async function poll(action, predicate, timeout = 30000) {
  const deadline = performance.now() + timeout;
  let last;
  while (performance.now() < deadline) {
    try { last = await action(); if (predicate(last)) return last; } catch (error) { last = String(error); }
    await pause(150);
  }
  throw new Error(`Timeout: ${JSON.stringify(last)}`);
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
  const result = await cdp('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true });
  assert(!result.exceptionDetails, JSON.stringify(result.exceptionDetails));
  return result.result.value;
}
try {
  report.revision = (await command('git', ['rev-parse', 'HEAD'])).trim();
  const sources = ['tools/ros2-schema/generate.py', 'tools/ros2-schema/types.json',
    'tools/ros2-schema/tests/run.mjs', 'tools/ros2-schema/tests/browser.js',
    'tools/ros2-schema/tests/test_generator.py', 'tools/ros2-schema/tests/ros_fixtures.py',
    'tools/ros2-schema/tests/Dockerfile', 'experiments/rds-2p_mujoco_wasm/src/ros/rosCodecs.js',
    'experiments/rds-2p_mujoco_wasm/package-lock.json'];
  report.sourceHashes = Object.fromEntries(await Promise.all(sources.map(async name => [name, createHash('sha256').update(await readFile(path.join(root, name))).digest('hex')])));
  if (!values['no-build']) {
    console.log('Building ROS fixture image');
    await docker('build', '-f', 'tools/ros2-schema/tests/Dockerfile', '-t', image, '.');
  }
  report.image = JSON.parse(await docker('image', 'inspect', image, '--format', '{{json .Id}}'));
  console.log('Running generator gates TYPE-01..06');
  await ros('/tests/test_generator.py', '/results');
  report.tests = JSON.parse(await readFile(path.join(output, 'generator-tests.json')));
  await ros('/tests/ros_fixtures.py', 'encode', '/results');
  report.rosEnvironment = JSON.parse(await readFile(path.join(output, 'ros-environment.json')));
  console.log('Building and launching actual Chrome codec tests');
  await command(process.execPath, ['tools/ros2-zenoh-spike/node_modules/webpack-cli/bin/cli.js', '--config', 'tools/ros2-schema/tests/webpack.config.cjs']);
  web = createServer(async (req, res) => {
    try {
      const pathname = new URL(req.url, 'http://localhost').pathname;
      if (pathname === '/') {
        res.setHeader('Content-Type', 'text/html; charset=utf-8');
        res.end('<!doctype html><meta charset="utf-8"><title>ROS schema and CDR gates</title><pre>Running</pre><script src="/browser.js"></script>');
      } else if (pathname === '/browser.js') {
        res.setHeader('Content-Type', 'text/javascript');
        res.end(await readFile(path.join(root, 'build/ros2-schema-tests-bundle/browser.js')));
      } else if (pathname.startsWith('/fixtures/') && req.method === 'GET') {
        const relative = pathname.slice('/fixtures/'.length);
        assert(/^(?:(?:source|installed|changed)\/(?:schemas|manifest)\.json|fixtures\.json|\d{2}\.cdr)$/.test(relative));
        res.end(await readFile(path.join(output, relative)));
      } else if (/^\/browser\/\d{2}\.cdr$/.test(pathname) && req.method === 'POST') {
        const chunks = []; let total = 0;
        for await (const chunk of req) { total += chunk.length; assert(total <= 8 * 1024 * 1024); chunks.push(chunk); }
        await writeFile(path.join(output, 'browser-' + path.basename(pathname)), Buffer.concat(chunks));
        res.end('ok');
      } else { res.statusCode = 404; res.end(); }
    } catch (error) { res.statusCode = 500; res.end(String(error)); }
  });
  await new Promise(resolve => web.listen(0, '127.0.0.1', resolve));
  const portServer = tcpServer();
  await new Promise(resolve => portServer.listen(0, '127.0.0.1', resolve));
  const debugPort = portServer.address().port;
  await new Promise(resolve => portServer.close(resolve));
  chrome = spawn(values.chrome, ['--headless=new', '--no-first-run', '--no-default-browser-check',
    `--user-data-dir=${path.join(output, 'chrome-profile')}`, `--remote-debugging-port=${debugPort}`,
    '--remote-debugging-address=127.0.0.1', 'about:blank'], { windowsHide: true });
  chrome.on('error', error => { diagnostics.browserError = String(error); });
  const tabs = await poll(async () => (await fetch(`http://127.0.0.1:${debugPort}/json/list`)).json(), result => result.some(tab => tab.type === 'page'));
  ws = new WebSocket(tabs.find(tab => tab.type === 'page').webSocketDebuggerUrl);
  await new Promise((resolve, reject) => { ws.addEventListener('open', resolve, { once: true }); ws.addEventListener('error', reject, { once: true }); });
  ws.addEventListener('message', event => {
    const message = JSON.parse(event.data);
    if (message.id) {
      const entry = pending.get(message.id);
      if (!entry) return;
      clearTimeout(entry.timer); pending.delete(message.id);
      if (message.error) entry.reject(new Error(JSON.stringify(message.error))); else entry.resolve(message.result);
    } else if (message.method === 'Runtime.exceptionThrown') diagnostics.exceptions.push(message.params);
  });
  await cdp('Runtime.enable'); await cdp('Page.enable');
  report.browser = await cdp('Browser.getVersion');
  await cdp('Page.navigate', { url: `http://127.0.0.1:${web.address().port}/` });
  const browser = await poll(() => evaluate('window.schemaTest'), result => result?.status && result.status !== 'RUNNING', 60000);
  await writeFile(path.join(output, 'browser-tests.json'), JSON.stringify(browser, null, 2));
  assert.equal(browser.status, 'PASS', JSON.stringify(browser.errors));
  for (const test of browser.tests) {
    const existing = report.tests.find(item => item.id === test.id);
    if (existing) existing.details.browser = test.details; else report.tests.push(test);
  }
  console.log('Deserializing all browser-produced messages with rclpy');
  await ros('/tests/ros_fixtures.py', 'decode', '/results');
  const decoded = JSON.parse(await readFile(path.join(output, 'ros-decode.json')));
  report.tests.push({ id: 'CDR-02', status: 'PASS', details: { fixtures: decoded } });
  assert.equal(report.tests.length, 11);
  assert(report.tests.every(test => test.status === 'PASS'));
  assert.deepEqual(diagnostics.exceptions, []);
  const screenshot = await cdp('Page.captureScreenshot', { format: 'png' });
  await writeFile(path.join(output, 'browser.png'), Buffer.from(screenshot.data, 'base64'));
  report.status = 'PASS';
} catch (error) {
  report.status = 'FAIL'; report.error = error.stack; console.error(error.stack); process.exitCode = 1;
} finally {
  if (ws?.readyState === WebSocket.OPEN) { try { await cdp('Browser.close'); } catch {} ws.close(); }
  chrome?.kill(); web?.close();
  for (const entry of pending.values()) clearTimeout(entry.timer);
  report.finished = new Date().toISOString();
  await writeFile(path.join(output, 'report.json'), JSON.stringify(report, null, 2));
  await writeFile(path.join(output, 'diagnostics.json'), JSON.stringify(diagnostics, null, 2));
  console.log(JSON.stringify({ status: report.status, report: path.join(output, 'report.json') }));
}
