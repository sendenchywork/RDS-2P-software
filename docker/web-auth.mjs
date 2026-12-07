import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { mkdir, readFile, realpath, writeFile } from 'node:fs/promises';
import { homedir } from 'node:os';
import path from 'node:path';

export const CADDY_IMAGE = 'caddy:2.10.2-alpine@sha256:4c6e91c6ed0e2fa03efd5b44747b625fec79bc9cd06ac5235a779726618e530d';
export const defaultAccessFile = project => path.join(homedir(), '.rds2p-access', project + '.caddy');
export function outsideRepository(root, file) {
  const relative = path.relative(root, path.resolve(file));
  assert(relative.startsWith('..' + path.sep) || path.isAbsolute(relative), 'Keep credentials and private keys outside the repository');
}
export async function validateAccessFile(root, file) {
  outsideRepository(await realpath(root), await realpath(file));
  const text = await readFile(file, 'utf8');
  assert(/^basic_auth bcrypt Panda \{\n  [A-Za-z0-9_-]{1,64} \$2[aby]\$\d{2}\$[./A-Za-z0-9]{53}\n\}\n$/.test(text), 'Invalid access file. Use: node docker/web.mjs auth-init');
}
export async function createAccessFile({ root, file, user = 'panda', password, replace = false }) {
  assert(/^[A-Za-z0-9_-]{1,64}$/.test(user), 'Username must contain 1..64 ASCII letters, digits, _ or -');
  assert(typeof password === 'string' && Buffer.byteLength(password) >= 8 && Buffer.byteLength(password) <= 72 && !/[\r\n\0]/.test(password), 'Password must be 8..72 UTF-8 bytes without line breaks');
  outsideRepository(root, file);
  await mkdir(path.dirname(file), { recursive: true, mode: 0o700 });
  outsideRepository(await realpath(root), path.join(await realpath(path.dirname(file)), path.basename(file)));
  const hash = await new Promise((resolve, reject) => {
    const child = spawn('docker', ['run', '--rm', '-i', CADDY_IMAGE, 'caddy', 'hash-password'], { windowsHide: true, stdio: ['pipe', 'pipe', 'pipe'] });
    let output = '', errors = '';
    child.stdout.on('data', data => output += data);
    child.stderr.on('data', data => errors += data);
    child.once('error', reject);
    child.stdin.on('error', () => {});
    child.once('close', code => code === 0 ? resolve(output.trim()) : reject(new Error('Cannot hash password with Caddy: ' + errors.slice(-1000))));
    // The password never appears in command arguments, configuration, or logs.
    child.stdin.end(password + '\n');
  });
  assert(/^\$2[aby]\$\d{2}\$[./A-Za-z0-9]{53}$/.test(hash), 'Invalid bcrypt output');
  // Do not follow an existing symlink when replacing credentials.
  if (replace) {
    const resolved = await realpath(file).catch(error => { if (error.code !== 'ENOENT') throw error; });
    if (resolved) { outsideRepository(await realpath(root), resolved); assert.equal(path.resolve(file), resolved, 'Refusing to replace a symlink'); }
  }
  await writeFile(file, `basic_auth bcrypt Panda {\n  ${user} ${hash}\n}\n`, { flag: replace ? 'w' : 'wx', mode: 0o600 });
}

export function readPassword(prompt) {
  assert(process.stdin.isTTY && process.stdin.setRawMode, 'Run auth-init in an interactive terminal');
  return new Promise((resolve, reject) => {
    let value = '';
    process.stdout.write(prompt);
    process.stdin.setRawMode(true); process.stdin.resume(); process.stdin.setEncoding('utf8');
    const finish = (error) => {
      process.stdin.off('data', onData); process.stdin.setRawMode(false); process.stdin.pause(); process.stdout.write('\n');
      error ? reject(error) : resolve(value);
    };
    function onData(chunk) {
      for (const char of chunk) {
        if (char === '\u0003' || char === '\u0004') { finish(new Error('Cancelled')); return; }
        if (char === '\r' || char === '\n') { finish(); return; }
        if (char === '\u007f' || char === '\b') value = [...value].slice(0, -1).join('');
        else if (char >= ' ') value += char;
      }
    }
    process.stdin.on('data', onData);
  });
}
