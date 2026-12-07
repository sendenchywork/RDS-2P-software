import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { cp, mkdir, realpath, rm, stat, writeFile } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { validateNamespace } from '../experiments/rds-2p_mujoco_wasm/src/ros/rosClient.js';
import { createAccessFile, defaultAccessFile, readPassword, validateAccessFile, outsideRepository } from './web-auth.mjs';

// No shell-built paths: this entry point is identical in PowerShell and Bash.
const root = fileURLToPath(new URL('../', import.meta.url));
const app = path.join(root, 'experiments/rds-2p_mujoco_wasm');
const { values: v, positionals } = parseArgs({ allowPositionals: true, options: {
  project: { type: 'string', default: 'rds2p-native' },
  domain: { type: 'string', default: process.env.ROS_DOMAIN_ID ?? '37' },
  namespace: { type: 'string', default: process.env.SIM_NAMESPACE ?? '/sim/panda' },
  port: { type: 'string', default: process.env.PORT ?? '8080' },
  'ws-port': { type: 'string', default: process.env.ZENOH_WS_PORT ?? '10000' },
  'browser-host': { type: 'string', default: '127.0.0.1' },
  bind: { type: 'string', default: '127.0.0.1' },
  image: { type: 'string', default: process.env.IMAGE ?? 'rds2p/web:native' },
  'ros-image': { type: 'string', default: process.env.ROS_RUNTIME_IMAGE ?? 'rds2p/ros-sim:humble' },
  'ros-manifest': { type: 'string', default: process.env.ROS_MANIFEST },
  'ros-share': { type: 'string', multiple: true },
  config: { type: 'string' }, schemas: { type: 'string' },
  'with-models': { type: 'string', default: process.env.WITH_MODELS ?? '1' },
  'no-build': { type: 'boolean' }, dev: { type: 'boolean' },
  platform: { type: 'string' },
  lan: { type: 'boolean' }, 'https-port': { type: 'string', default: '8443' },
  'auth-file': { type: 'string' }, user: { type: 'string', default: 'panda' },
  replace: { type: 'boolean' }, 'tls-cert': { type: 'string' }, 'tls-key': { type: 'string' },
} });
const operation = positionals[0] ?? 'help';
assert(positionals.length <= 1, 'Supply one operation');
assert(/^[a-z0-9][a-z0-9_-]*$/.test(v.project), 'Invalid Compose project');
assert(/^[A-Za-z0-9.-]+$/.test(v['browser-host']) && v['browser-host'] !== '0.0.0.0', 'Invalid browser-host');
assert(/^[A-Za-z0-9.-]+$/.test(v.bind), 'Invalid bind address');
for (const field of ['port', 'ws-port', 'https-port'])
  assert(/^\d+$/.test(v[field]) && Number(v[field]) > 0 && Number(v[field]) <= 65535, `${field} must be 1..65535`);
assert(/^\d+$/.test(v.domain) && Number(v.domain) <= 232, 'domain must be 0..232');
assert(['0', '1'].includes(v['with-models']), 'with-models must be 0 or 1');
assert(!v.platform || ['linux/amd64', 'linux/arm64'].includes(v.platform), 'Unsupported build platform');
validateNamespace(v.namespace);
const out = path.join(root, 'build/web', v.project);
const manifestFile = path.join(out, 'installed-ros/manifest.json');
const configFile = v.config ? path.resolve(v.config) : path.join(out, 'browser-config.json');
const accessFile = path.resolve(v['auth-file'] ?? defaultAccessFile(v.project));
const internalBind = v.lan ? '127.0.0.1' : v.bind;
assert(Boolean(v['tls-cert']) === Boolean(v['tls-key']), 'Supply both --tls-cert and --tls-key');
const environment = { ...process.env, PROJECT_ROOT: root, WEB_IMAGE: v.image,
  ROS_RUNTIME_IMAGE: v['ros-image'], ROS_DOMAIN_ID: v.domain, ZENOH_WS_PORT: v['ws-port'],
  WEB_PORT: v.port, WEB_BIND: internalBind, ZENOH_BIND: internalBind, LAN_BIND: v.bind,
  LAN_HOST: v['browser-host'], HTTPS_PORT: v['https-port'], BROWSER_CONFIG_FILE: configFile,
  PANDA_ACCESS_FILE: accessFile, PUBLIC_ORIGIN: new URL(`https://${v['browser-host']}:${v['https-port']}`).origin,
  ...(v['tls-cert'] ? { PANDA_TLS_CERT: path.resolve(v['tls-cert']), PANDA_TLS_KEY: path.resolve(v['tls-key']) } : {}) };

async function run(command, args, cwd = root, env = environment) {
  await new Promise((resolve, reject) => {
    const child = spawn(command, args, { cwd, env, windowsHide: true, stdio: 'inherit' });
    child.once('error', reject);
    child.once('close', code => code === 0 ? resolve() : reject(new Error(`${command} exited ${code}`)));
  });
}
const node = (...args) => run(process.execPath, args);
const docker = (...args) => run('docker', args);
function composeFiles(dev = v.dev, lan = v.lan) {
  return ['compose', '-f', path.join(root, 'docker/zenoh-native.compose.yaml'),
    '-f', path.join(root, 'docker/web.compose.yaml'),
    ...(dev ? ['-f', path.join(root, 'docker/web.dev.compose.yaml')] : []),
    ...(lan ? ['-f', path.join(root, 'docker/web.lan.compose.yaml')] : []),
    ...(lan && v['tls-cert'] ? ['-f', path.join(root, 'docker/web.cert.compose.yaml')] : []), '-p', v.project];
}
async function config() {
  await mkdir(out, { recursive: true });
  if (!v.config) await writeFile(configFile, JSON.stringify({
    endpoint: `${v.lan ? 'wss' : 'ws'}/${v['browser-host']}:${v.lan ? v['https-port'] : v['ws-port']}`,
    ...(v.lan ? { authRequired: true } : {}),
    namespace: v.namespace, rosDomainId: Number(v.domain), composeProject: v.project,
  }, null, 2) + '\n');
}
async function dependencies() {
  try { await stat(path.join(app, 'node_modules/webpack-cli/bin/cli.js')); }
  catch {
    if (process.platform === 'win32') await run(process.env.ComSpec ?? 'cmd.exe', ['/d', '/s', '/c', 'npm ci'], app);
    else await run('npm', ['ci'], app);
  }
}
async function assets() {
  await dependencies(); await config();
  const acceptedManifest = v['ros-manifest'] ?? manifestFile;
  await stat(acceptedManifest).catch(() => { throw new Error('Installed ROS manifest missing. Run setup, or supply --ros-manifest from the target ROS environment.'); });
  await node('experiments/rds-2p_mujoco_wasm/tools/prepare_ros_web.mjs',
    '--ros-manifest', acceptedManifest, '--config', configFile, ...(v.schemas ? ['--schemas', v.schemas] : []));
}
async function stage() {
  await assets();
  const target = path.join(root, 'build/web-context');
  // The only recursive removal is the literal generated context under build/.
  assert.equal(path.dirname(target), path.join(root, 'build'));
  await rm(target, { recursive: true, force: true }); await mkdir(target, { recursive: true });
  await cp(app, path.join(target, 'experiments/rds-2p_mujoco_wasm'), { recursive: true, filter: src => {
    const rel = path.relative(app, src).split(path.sep);
    return !rel.some(p => ['.git', '.certs', '.test', '.venv', '__pycache__', '.playwright-mcp'].includes(p))
      && !rel.includes('training') && !src.endsWith('.gz') && !src.endsWith('.map')
      && !(rel[0] === 'models' && ['laya', 'stt'].includes(rel[1]))
      && !(rel[0] === 'tools' && rel.includes('node_modules'))
      && !(rel[0] === 'tools' && rel[1] === 'zenoh' && ['bridge.py', 'receiver.js', 'worker.js'].includes(rel[2]));
  } });
  for (const rel of ['urdf_src/export/rds-2p/meshes/obj', 'ros_packages/src/rds_2p_inference/models', 'ros_packages/src/rds_2p_vision/models'])
    await cp(path.join(root, rel), path.join(target, rel), { recursive: true });
  // Legacy JS/Worker bundles are not delivery dependencies.
  const dist = path.join(target, 'experiments/rds-2p_mujoco_wasm/tools/zenoh/dist');
  for (const name of ['receiver.js', 'worker.js']) await rm(path.join(dist, name), { force: true });
  console.log(`Prepared Docker context: ${target}`); return target;
}
async function install() {
  if (!v['no-build']) {
    await docker('build', ...(v.platform ? ['--platform', v.platform] : []), '-f', 'docker/zenoh-native/ros.Dockerfile', '-t', 'rds2p/ros-runtime:humble', '.');
    if (v['ros-image'] === 'rds2p/ros-sim:humble') await docker('build', ...(v.platform ? ['--platform', v.platform] : []), '-f', 'docker/zenoh-native/ros-sim.Dockerfile', '-t', v['ros-image'], '.');
  }
  await node('tools/ros2-schema/run.mjs', '--output', 'build/ros2-schemas', ...(v['no-build'] ? ['--no-build'] : []));
  const installed = path.join(out, 'installed-ros'); await mkdir(installed, { recursive: true });
  // This command reads installed shares inside the selected application ROS image.
  await docker('run', '--rm', ...(v.platform ? ['--platform', v.platform] : []), '--mount', `type=bind,source=${path.join(root, 'tools/ros2-schema')},target=/schema-tools,readonly`,
    '--mount', `type=bind,source=${path.join(root, 'build/ros2-schemas')},target=/browser-schemas,readonly`,
    '--mount', `type=bind,source=${installed},target=/out`, v['ros-image'],
    'python3', '/schema-tools/generate.py', 'generate', '--types-file', '/schema-tools/types.json',
    '--search-path', '/opt/ros/humble/share', ...(v['ros-share'] ?? ['/ws/install/ftservo_ros/share']).flatMap(share => ['--search-path', share]),
    '--output', '/out', '--against', '/browser-schemas/manifest.json');
  await assets();
}
async function setup() {
  await install();
  await node('docker/zenoh-native/run.mjs', 'up', '--project', v.project, '--domain', v.domain,
    '--ws-port', v['ws-port'], '--bind', internalBind, '--browser-host', v['browser-host'], '--namespace', v.namespace,
    ...(v['no-build'] ? ['--no-build'] : []));
}
try {
  assert(v.lan || !['setup', 'dev', 'up'].includes(operation) || v.bind === '127.0.0.1', 'Network access requires --lan (TLS and password). Local development uses --bind 127.0.0.1');
  if (v.lan && ['setup', 'dev', 'up'].includes(operation)) {
    await validateAccessFile(root, accessFile).catch(() => { throw new Error('Create access credentials first: node docker/web.mjs auth-init [--project NAME] [--auth-file FILE]'); });
    if (v['tls-cert']) {
      outsideRepository(await realpath(root), await realpath(v['tls-key']));
      await stat(path.resolve(v['tls-cert'])); await stat(path.resolve(v['tls-key']));
    }
  }
  switch (operation) {
    case 'auth-init': {
      const password = await readPassword('Password (8..72 bytes, input hidden): ');
      assert.equal(await readPassword('Repeat password: '), password, 'Passwords do not match');
      await createAccessFile({ root, file: accessFile, user: v.user, password, replace: v.replace });
      console.log(`Access configured for ${v.user}. Hash file: ${accessFile}`); break;
    }
    case 'setup': await setup(); break;
    case 'install': await install(); break;
    case 'assets': await assets(); break;
    case 'watch': await dependencies(); await node('experiments/rds-2p_mujoco_wasm/node_modules/webpack-cli/bin/cli.js',
      '--config', 'experiments/rds-2p_mujoco_wasm/tools/zenoh/native.webpack.cjs', '--watch'); break;
    case 'prepare': await stage(); break;
    case 'build': {
      const target = await stage();
      await docker('build', ...(v.platform ? ['--platform', v.platform] : []), '-f', 'docker/web.Dockerfile', '-t', v.image, '--build-arg', `WITH_MODELS=${v['with-models']}`, target); break;
    }
    case 'dev': case 'up': {
      await config();
      assert((await stat(path.join(app, 'assets/ros/schemas.json'))).isFile(), 'Run setup/assets before web launch');
      await docker(...composeFiles(operation === 'dev' || v.dev), 'up', '-d', '--no-build', 'web', ...(v.lan ? ['remote-api'] : []));
      // Re-read changed credentials/certificates and close old authenticated sockets.
      if (v.lan) await docker(...composeFiles(operation === 'dev' || v.dev), 'up', '-d', '--no-build', '--force-recreate', 'tls');
      if (v.lan && !v['tls-cert']) {
        let copied = false;
        for (let attempt = 0; attempt < 15 && !copied; attempt++) {
          try { await docker(...composeFiles(operation === 'dev' || v.dev), 'cp', 'tls:/data/caddy/pki/authorities/local/root.crt', path.join(out, 'root.crt')); copied = true; }
          catch (error) { if (attempt === 14) throw error; await new Promise(resolve => setTimeout(resolve, 1000)); }
        }
        console.log(`Trust ${path.join(out, 'root.crt')} on the browser computer before opening HTTPS/WSS.`);
      }
      console.log(`${v.lan ? 'https' : 'http'}://${v['browser-host']}:${v.lan ? v['https-port'] : v.port}/`); break;
    }
    case 'down': await docker(...composeFiles(false, false), 'down', '--remove-orphans'); break;
    case 'help': console.log('node docker/web.mjs auth-init|setup|install|assets|watch|prepare|build|dev|up|down [--project NAME] [--namespace /sim/panda] [--ros-manifest FILE] [--lan --browser-host HOST --bind 0.0.0.0] [--auth-file FILE] [--tls-cert FILE --tls-key FILE]\nFor auth-init: [--user panda] [--replace]. LAN requires credentials; HTTPS and WSS share --https-port (8443).'); break;
    default: throw new Error('Unknown operation; use help');
  }
} catch (error) { console.error(error.message); process.exitCode = 1; }
