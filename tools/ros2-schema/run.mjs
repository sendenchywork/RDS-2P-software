import { spawn } from 'node:child_process';
import { mkdir, stat } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';

const root = fileURLToPath(new URL('../../', import.meta.url));
const { values } = parseArgs({ options: {
  output: { type: 'string', default: 'build/ros2-schemas' },
  type: { type: 'string', multiple: true }, 'types-file': { type: 'string' },
  'search-path': { type: 'string', multiple: true }, check: { type: 'boolean' },
  against: { type: 'string' }, 'no-build': { type: 'boolean' },
  'browser-manifest': { type: 'string' }, 'ros-manifest': { type: 'string' },
} });
const image = 'rds2p/ros2-schemas:humble';
async function docker(args) {
  await new Promise((resolve, reject) => {
    const child = spawn('docker', args, { cwd: root, stdio: 'inherit', windowsHide: true });
    child.on('error', reject);
    child.on('close', code => code === 0 ? resolve() : reject(new Error(`docker exited ${code}`)));
  });
}
const mounts = [], args = [];
async function input(filename, target, directory = false) {
  const source = path.resolve(filename);
  const info = await stat(source);
  if (directory ? !info.isDirectory() : !info.isFile()) throw new Error(`Invalid input: ${source}`);
  mounts.push('--mount', `type=bind,source=${source},target=${target},readonly`);
  return target;
}
try {
  if (!values['no-build']) await docker(['build', '-f', 'tools/ros2-schema/Dockerfile', '-t', image, '.']);
  if (values['browser-manifest'] || values['ros-manifest']) {
    if (!values['browser-manifest'] || !values['ros-manifest']) throw new Error('Supply both --browser-manifest and --ros-manifest');
    args.push('compare', '--browser', await input(values['browser-manifest'], '/browser.json'), '--ros', await input(values['ros-manifest'], '/ros.json'));
  } else {
    args.push('generate', '--search-path', '/opt/ros/humble/share');
    const inputs = values['search-path'] ?? [path.join(root, 'ros_packages/src')];
    for (let i = 0; i < inputs.length; i++) args.push('--search-path', await input(inputs[i], `/inputs/${i}`, true));
    if (values.type) for (const name of values.type) args.push('--type', name);
    if (values['types-file'] || !values.type) args.push('--types-file', await input(values['types-file'] ?? path.join(root, 'tools/ros2-schema/types.json'), '/types.json'));
    if (values.against) args.push('--against', await input(values.against, '/against.json'));
    const output = path.resolve(values.output);
    if (!values.check) await mkdir(output, { recursive: true });
    mounts.push('--mount', `type=bind,source=${output},target=/output${values.check ? ',readonly' : ''}`);
    args.push('--output', '/output');
    if (values.check) args.push('--check');
  }
  await docker(['run', '--rm', ...mounts, image, ...args]);
} catch (error) { console.error(error.message); process.exitCode = 1; }
