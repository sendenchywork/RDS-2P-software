import assert from 'node:assert/strict';
import { readFile, writeFile, mkdir } from 'node:fs/promises';
import { spawn } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { verifyRosManifest } from '../src/ros/rosCodecs.js';
const app = fileURLToPath(new URL('../', import.meta.url));
const root = path.resolve(app, '../..');
const { values } = parseArgs({ options: { schemas: { type: 'string' }, 'ros-manifest': { type: 'string' }, config: { type: 'string' } } });
assert(values['ros-manifest'], 'Supply --ros-manifest from the installed target ROS environment');
async function run(args) {
  await new Promise((resolve, reject) => {
    const child = spawn(process.execPath, args, { cwd: root, stdio: 'inherit', windowsHide: true });
    child.on('error', reject); child.on('close', code => code === 0 ? resolve() : reject(new Error(`Preparation exited ${code}`)));
  });
}
const bundlePath = values.schemas ? path.resolve(values.schemas) : path.join(root, 'build/ros2-schemas/schemas.json');
const manifest = JSON.parse(await readFile(path.resolve(values['ros-manifest']), 'utf8'));
if (!values.schemas) await run(['tools/ros2-schema/run.mjs', '--output', 'build/ros2-schemas']);
const bundle = JSON.parse(await readFile(bundlePath, 'utf8'));
await verifyRosManifest(bundle.manifest, manifest);
const destination = path.join(app, 'assets/ros'); await mkdir(destination, { recursive: true });
await run(['experiments/rds-2p_mujoco_wasm/node_modules/webpack-cli/bin/cli.js', '--config', 'experiments/rds-2p_mujoco_wasm/tools/zenoh/native.webpack.cjs']);
await writeFile(path.join(destination, 'schemas.json'), JSON.stringify(bundle));
await writeFile(path.join(destination, 'ros-manifest.json'), JSON.stringify(manifest));
if (values.config) await writeFile(path.join(destination, 'browser-config.json'), await readFile(path.resolve(values.config)));
console.log('Prepared native ROS browser assets with verified installed manifest');
