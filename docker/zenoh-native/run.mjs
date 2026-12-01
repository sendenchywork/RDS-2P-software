import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { readFile, writeFile, mkdir } from 'node:fs/promises';
import { createHash } from 'node:crypto';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { parseArgs } from 'node:util';
import { validateNamespace } from '../../experiments/rds-2p_mujoco_wasm/src/ros/rosClient.js';

const root = fileURLToPath(new URL('../../', import.meta.url));
const { values, positionals } = parseArgs({ allowPositionals: true, options: {
  project: { type: 'string', default: 'rds2p-native' }, domain: { type: 'string', default: process.env.ROS_DOMAIN_ID ?? '37' },
  'ws-port': { type: 'string', default: process.env.ZENOH_WS_PORT ?? '10000' },
  bind: { type: 'string', default: process.env.ZENOH_BIND ?? '127.0.0.1' },
  'browser-host': { type: 'string', default: process.env.ZENOH_BROWSER_HOST ?? '127.0.0.1' },
  namespace: { type: 'string', default: process.env.SIM_NAMESPACE ?? '/sim/panda' },
  output: { type: 'string', default: 'build/zenoh-native' }, 'no-build': { type: 'boolean' },
} });
const operation = positionals[0] ?? 'config';
assert(positionals.length <= 1 && ['config', 'up', 'down'].includes(operation), 'Use config, up or down');
assert(/^[a-z0-9][a-z0-9_-]*$/.test(values.project), 'Invalid Compose project');
assert(/^\d+$/.test(values.domain) && Number(values.domain) <= 232, 'domain must be 0..232');
assert(/^\d+$/.test(values['ws-port']) && Number(values['ws-port']) >= 1 && Number(values['ws-port']) <= 65535, 'ws-port must be 1..65535');
assert(/^[A-Za-z0-9.-]+$/.test(values.bind) && /^[A-Za-z0-9.-]+$/.test(values['browser-host']), 'Use IPv4 or a hostname');
assert(values['browser-host'] !== '0.0.0.0', 'browser-host must be a reachable address');
validateNamespace(values.namespace);
const environment = { ...process.env, ROS_DOMAIN_ID: values.domain, ZENOH_WS_PORT: values['ws-port'], ZENOH_BIND: values.bind };
const compose = ['compose', '-f', path.join(root, 'docker/zenoh-native.compose.yaml'), '-p', values.project];
async function docker(args) {
  return new Promise((resolve, reject) => {
    const child = spawn('docker', args, { cwd: root, env: environment, windowsHide: true, stdio: 'inherit' });
    child.once('error', reject); child.once('close', code => code === 0 ? resolve() : reject(new Error(`Docker exited ${code}`)));
  });
}
try {
  if (operation === 'down') await docker([...compose, 'down']);
  else {
    const output = path.resolve(values.output); await mkdir(output, { recursive: true });
    const config = { endpoint: `ws/${values['browser-host']}:${values['ws-port']}`, namespace: values.namespace,
      rosDomainId: Number(values.domain), composeProject: values.project };
    await writeFile(path.join(output, 'browser-config.json'), JSON.stringify(config, null, 2) + '\n');
    console.log(JSON.stringify({ configFile: path.join(output, 'browser-config.json'), ...config }));
    if (operation === 'up') {
      if (!values['no-build']) {
        // Build only our default tags. User-supplied image names must never be overwritten.
        if (!process.env.ROS_RUNTIME_IMAGE) await docker(['build', '-f', 'docker/zenoh-native/ros.Dockerfile', '-t', 'rds2p/ros-runtime:humble', '.']);
        if (!process.env.NATIVE_REMOTE_IMAGE) {
        const versions = JSON.parse(await readFile(path.join(root, 'tools/ros2-zenoh-spike/versions.json')));
        const downloads = path.join(root, 'build/ros2-zenoh-spike-downloads'); await mkdir(downloads, { recursive: true });
        const archive = path.join(downloads, path.basename(new URL(versions.remoteApiArchive).pathname));
        let bytes; try { bytes = await readFile(archive); } catch {}
        if (!bytes) { const response = await fetch(versions.remoteApiArchive, { signal: AbortSignal.timeout(180000) }); assert(response.ok); bytes = Buffer.from(await response.arrayBuffer()); }
        assert.equal(createHash('sha256').update(bytes).digest('hex'), versions.remoteApiSha256, 'Remote API checksum mismatch');
        await writeFile(archive, bytes);
        await docker(['build', '-f', path.join(root, 'docker/zenoh-native/remote-api.Dockerfile'), '-t', 'rds2p/zenoh-remote-api:1.10.2', downloads]);
        }
      }
      await docker([...compose, 'up', '-d', '--no-build']);
    }
  }
} catch (error) { console.error(error.message); process.exitCode = 1; }
