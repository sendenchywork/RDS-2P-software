import { spawn } from 'node:child_process';
import { createWriteStream } from 'node:fs';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { randomUUID } from 'node:crypto';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { parseArgs } from 'node:util';

const suiteNames = ['schema', 'client', 'qos', 'motors', 'feedback', 'faults', 'delivery', 'baseline'];
const { values } = parseArgs({ options: {
  suites: { type: 'string', default: suiteNames.join(',') },
  chrome: { type: 'string' }, 'no-build': { type: 'boolean' }, help: { type: 'boolean' },
} });
if (values.help) {
  console.log(`Usage: node tools/ros2-acceptance.mjs --chrome "<Chromium executable>" [--suites ${suiteNames.join(',')}] [--no-build]

Runs selected LOCAL suites sequentially in the supplied order; the default is all.
Prerequisites: Node >=22, Docker Linux containers, Compose v2, Python, locked npm dependencies.
--no-build is forwarded to schema/client/qos/motors/feedback/faults only.
Delivery intentionally tests a clean build; baseline has no image-build option.
JSON summary and command logs: build/ros2-acceptance/<unique run ID>/.
Baseline output receives its own unique directory, preserving frozen references.
LAN tests require two physical computers and are deferred by the user.
Local success does not constitute complete LAN or final acceptance.`);
  process.exit(0);
}
if (!values.chrome) throw new Error('--chrome is required; use --help for usage');
const selected = values.suites.split(',').map(item => item.trim());
if (!selected.length || selected.some(name => !suiteNames.includes(name)) || new Set(selected).size !== selected.length) {
  throw new Error('--suites must contain unique names from: ' + suiteNames.join(','));
}
const root = fileURLToPath(new URL('../', import.meta.url));
const runId = 'r' + randomUUID().replaceAll('-', '');
const output = path.join(root, 'build', 'ros2-acceptance', runId);
await mkdir(output, { recursive: true });
const reportPath = path.join(output, 'report.json');
const report = {
  runId, started: new Date().toISOString(), status: 'RUNNING', localStatus: 'RUNNING', selected,
  suites: selected.map(name => ({ name, status: 'NOT RUN' })),
  finalAcceptance: { status: 'BLOCKED', reason: 'LAN acceptance is deferred by the user; local tests cannot replace two physical computers.',
    checks: [{ id: 'LAN-01', status: 'NOT RUN' }, { id: 'LAN-02', status: 'NOT RUN', note: 'N/A requires the documented supported topology to co-locate ROS and ROS2DDS.' },
      { id: 'LOAD-01/LAN', status: 'NOT RUN' }, { id: 'LOAD-02/LAN', status: 'NOT RUN' }] },
};
const save = () => writeFile(reportPath, JSON.stringify(report, null, 2));
await save();
function invocation(name) {
  let args;
  if (name === 'schema') args = ['tools/ros2-schema/tests/run.mjs'];
  else if (name === 'delivery') args = ['tools/delivery-tests/run.mjs'];
  else if (name === 'baseline') args = ['experiments/rds-2p_mujoco_wasm/tools/check_browser_baseline.mjs', '--out', path.join(output, 'baseline')];
  else args = ['tools/ros2-client-tests/run.mjs', '--suite', name];
  args.push('--chrome', values.chrome);
  if (values['no-build'] && !['delivery', 'baseline'].includes(name)) args.push('--no-build');
  return args;
}
async function run(name, args) {
  const logPath = path.join(output, name + '.log');
  const log = createWriteStream(logPath);
  let lineBuffer = '', childReport;
  function inspectLines(chunk, final = false) {
    lineBuffer += chunk;
    const lines = lineBuffer.split(/\r?\n/);
    lineBuffer = final ? '' : lines.pop();
    for (const line of lines) {
      try { const item = JSON.parse(line); if (typeof item.report === 'string') childReport = path.resolve(root, item.report); } catch {}
    }
  }
  const child = spawn(process.execPath, args, { cwd: root, env: process.env, windowsHide: true });
  child.stdout.on('data', chunk => { log.write(chunk); process.stdout.write(chunk); inspectLines(chunk.toString()); });
  child.stderr.on('data', chunk => { log.write(chunk); process.stderr.write(chunk); });
  const result = await new Promise(resolve => {
    child.once('error', error => resolve({ exitCode: null, error: error.message }));
    child.once('close', (exitCode, signal) => resolve({ exitCode, signal }));
  });
  inspectLines('\n', true);
  await new Promise(resolve => log.end(resolve));
  let evidence;
  if (childReport) {
    try { evidence = JSON.parse(await readFile(childReport, 'utf8')); }
    catch (error) { result.error = 'Cannot read child report: ' + error.message; }
  }
  const declared = evidence?.status;
  const status = !evidence || !['PASS', 'FAIL', 'BLOCKED'].includes(declared) || (declared === 'PASS' && result.exitCode !== 0) ? 'FAIL' : declared;
  return { name, status, ...result, report: childReport ?? null, log: logPath,
    gates: (evidence?.tests ?? []).map(test => ({ id: test.id ?? test.name, status: test.status })),
    localResultsOnly: name === 'faults' };
}
try {
  for (const name of selected) {
    const item = report.suites.find(suite => suite.name === name);
    item.started = new Date().toISOString(); item.status = 'RUNNING'; item.command = [process.execPath, ...invocation(name)];
    await save();
    console.log(JSON.stringify({ suite: name, status: 'RUNNING' }));
    Object.assign(item, await run(name, invocation(name)), { finished: new Date().toISOString() });
    await save();
  }
  report.localStatus = report.suites.some(item => item.status === 'FAIL') ? 'FAIL' : report.suites.some(item => item.status !== 'PASS') ? 'BLOCKED' : 'PASS';
  // Full acceptance remains incomplete even when every selected local suite passes.
  report.status = report.localStatus === 'FAIL' ? 'FAIL' : 'BLOCKED';
  if (report.localStatus !== 'PASS') process.exitCode = 1;
} catch (error) {
  report.status = report.localStatus = 'FAIL'; report.error = error.stack; process.exitCode = 1;
} finally {
  report.finished = new Date().toISOString(); await save();
  console.log(JSON.stringify({ status: report.status, localStatus: report.localStatus, report: reportPath }));
}
