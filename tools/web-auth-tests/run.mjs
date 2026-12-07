import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { mkdtemp, writeFile, readFile, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import https from 'node:https';
import tls from 'node:tls';
import { createServer } from 'node:net';
import { randomBytes } from 'node:crypto';
import { CADDY_IMAGE, createAccessFile, validateAccessFile, outsideRepository } from '../../docker/web-auth.mjs';

const root = fileURLToPath(new URL('../../', import.meta.url));
const folder = await mkdtemp(path.join(tmpdir(), 'panda-auth-test-'));
const project = 'panda-auth-test-' + randomBytes(5).toString('hex');
const password = randomBytes(20).toString('hex'), user = 'test_panda';
const file = path.join(folder, 'panda-access.caddy');
const compose = path.join(folder, 'compose.json');
const report = [];
let started = false, deploymentStarted = false, chrome, socket;
const deployment = project + '-cli';
const deploymentFolder = path.join(root,'build/web',deployment);
const pause = ms => new Promise(resolve => setTimeout(resolve, ms));
async function port() { const s = createServer(); await new Promise(resolve => s.listen(0, '127.0.0.1', resolve)); const p = s.address().port; await new Promise(resolve => s.close(resolve)); return p; }
const httpsPort = await port(), httpPort = await port(), debugPort = await port();
const origin = `https://127.0.0.1:${httpsPort}`;
const auth = 'Basic ' + Buffer.from(user + ':' + password).toString('base64');
function command(binary, args, input, env = process.env) {
  return new Promise((resolve, reject) => {
    const child = spawn(binary, args, { cwd: root, env, windowsHide: true, stdio: ['pipe', 'pipe', 'pipe'] });
    let output = '', errors = '';
    child.stdout.on('data', data => output += data); child.stderr.on('data', data => errors += data);
    child.stdin.on('error', () => {}); child.stdin.end(input);
    child.once('error', reject); child.once('close', code => code === 0 ? resolve(output) : reject(Error(binary + ' exited ' + code + ': ' + errors.slice(-1600))));
  });
}
const docker = (...args) => command('docker', args);
const dc = (...args) => docker('compose', '-f', compose, '-p', project, ...args);
function pass(id) { report.push(id); console.log('PASS ' + id); }
async function poll(fn, predicate, timeout = 25000) { const end = Date.now() + timeout; let value; while (Date.now() < end) { try { value = await fn(); if (predicate(value)) return value; } catch(error) { value=error.message; } await pause(150); } throw Error('Timed out waiting for test state: '+JSON.stringify(value)); }
let ca;
function request(headers = {}, pathname = '/', endpoint = origin, trust = ca) {
  return new Promise((resolve, reject) => {
    const req = https.get(endpoint + pathname, { ca:trust, headers }, res => { let body=''; res.on('data', data => body += data); res.on('end', () => resolve({status:res.statusCode, headers:res.headers, body})); });
    req.on('error', reject); req.setTimeout(5000, () => req.destroy(Error('HTTPS timeout')));
  });
}
function upgrade(authorization, requestOrigin = origin) {
  return new Promise((resolve, reject) => {
    const stream = tls.connect({host:'127.0.0.1', port:httpsPort, ca}, () => stream.write([
      'GET / HTTP/1.1', `Host: 127.0.0.1:${httpsPort}`, 'Connection: Upgrade', 'Upgrade: websocket',
      'Sec-WebSocket-Version: 13', `Sec-WebSocket-Key: ${randomBytes(16).toString('base64')}`, `Origin: ${requestOrigin}`,
      ...(authorization ? [`Authorization: ${authorization}`] : []), '', '',
    ].join('\r\n')));
    let text = ''; stream.setTimeout(5000, () => stream.destroy(Error('Upgrade timeout')));
    stream.on('data', data => { text += data.toString('latin1'); if (text.includes('\r\n\r\n')) { stream.destroy(); resolve(Number(text.split(' ')[1])); } });
    stream.on('error', reject);
  });
}
try {
  assert.throws(() => outsideRepository(root, path.join(root, 'build/access.caddy')));
  await createAccessFile({root, file, user, password}); await validateAccessFile(root, file);
  const credentials = await readFile(file, 'utf8'); assert(!credentials.includes(password));
  await assert.rejects(createAccessFile({root, file, user:'bad\nuser', password}));
  pass('credentials-hashed-and-kept-outside-repository');
  const productionCaddy = await readFile(path.join(root, 'docker/web.Caddyfile'), 'utf8');
  // An additional loopback-only HTTP listener tests Chromium's Basic-auth cache.
  // Production remains HTTPS-only; its TLS verification is tested separately below.
  const testCaddy = productionCaddy + `\nhttp://127.0.0.1:8081 {\n route {\n import /run/secrets/panda-access.caddy\n @websocket header Upgrade websocket\n reverse_proxy @websocket remote-api:10000 {\n header_up -Authorization\n }\n respond \"<!doctype html><title>Auth test</title>Authenticated\" 200\n }\n}\n`;
  await writeFile(path.join(folder, 'Caddyfile'), testCaddy);
  await writeFile(path.join(folder, 'web.py'), `from http.server import BaseHTTPRequestHandler,HTTPServer\nclass H(BaseHTTPRequestHandler):\n def do_GET(self):\n  self.send_response(200);self.end_headers();self.wfile.write(('auth_forwarded='+str('Authorization' in self.headers)).encode())\nHTTPServer(('0.0.0.0',8080),H).serve_forever()\n`);
  await writeFile(compose, JSON.stringify({services:{
    web:{image:'python:3.12.12-slim-bookworm@sha256:593bd06efe90efa80dc4eee3948be7c0fde4134606dd40d8dd8dbcade98e669c',command:['python3','/test/web.py'],volumes:[`${folder.replaceAll('\\','/')}:/test:ro`]},
    'remote-api':{image:'rds2p/zenoh-remote-api:1.10.2',command:['--config','/etc/zenoh/native.json5'],volumes:[`${path.join(root,'docker/zenoh-native/remote-api.json5').replaceAll('\\','/')}:/etc/zenoh/native.json5:ro`]},
    tls:{image:CADDY_IMAGE,ports:[`127.0.0.1:${httpsPort}:8443`,`127.0.0.1:${httpPort}:8081`],environment:{LAN_HOST:'127.0.0.1',PUBLIC_ORIGIN:origin},volumes:[`${folder.replaceAll('\\','/')}:/run/secrets:ro`,`${path.join(folder,'Caddyfile').replaceAll('\\','/')}:/etc/caddy/Caddyfile:ro`]},
  }}));
  started = true; await dc('up','-d');
  await poll(async () => { await dc('cp','tls:/data/caddy/pki/authorities/local/root.crt',path.join(folder,'root.crt')); return true; }, Boolean);
  ca = await readFile(path.join(folder,'root.crt'));
  assert.equal((await poll(() => request(), x => x.status===401)).status,401);
  assert.equal((await request({Authorization:'Basic '+Buffer.from(user+':wrong').toString('base64')})).status,401);
  const ok = await request({Authorization:auth}); assert.equal(ok.status,200); assert.equal(ok.body,'auth_forwarded=False');
  pass('https-valid-certificate-login-required-wrong-password-denied');
  pass('authorization-header-not-forwarded-to-application');
  await assert.rejects(new Promise((resolve,reject) => https.get(origin, resolve).on('error',reject)));
  pass('untrusted-certificate-rejected');
  assert.equal(await upgrade(),401); assert.equal(await upgrade('Basic '+Buffer.from(user+':wrong').toString('base64')),401);
  assert.equal(await upgrade(auth,'https://other-panda.invalid'),403);
  assert.equal(await upgrade(auth),101);
  pass('wss-requires-password-and-matching-origin');
  // A second instance's password must not open this Panda.
  assert.equal(await upgrade('Basic '+Buffer.from(user+':'+randomBytes(20).toString('hex')).toString('base64')),401);
  pass('neighbour-password-does-not-work');
  const chromePath = process.env.CHROME_PATH ?? 'C:/Program Files/Google/Chrome/Application/chrome.exe';
  chrome = spawn(chromePath,['--headless=new','--no-first-run','--no-default-browser-check',`--remote-debugging-port=${debugPort}`,`--user-data-dir=${path.join(folder,'chrome')}`,'about:blank'],{windowsHide:true,stdio:'ignore'});
  chrome.on('error', () => {});
  const targets = await poll(async () => (await fetch(`http://127.0.0.1:${debugPort}/json`)).json(), x => x.some(t => t.type==='page'));
  socket = new WebSocket(targets.find(t => t.type==='page').webSocketDebuggerUrl);
  await new Promise((resolve,reject) => { socket.onopen=resolve; socket.onerror=reject; });
  const pending = new Map(); let seq = 0;
  function cdp(method,params={}) { return new Promise((resolve,reject) => {const id=++seq; const timer=setTimeout(()=>{pending.delete(id);reject(Error('CDP timeout '+method));},15000);pending.set(id,{resolve,reject,timer});socket.send(JSON.stringify({id,method,params}));}); }
  socket.onmessage = ({data}) => {const m=JSON.parse(data);if(m.id){const p=pending.get(m.id);if(p){clearTimeout(p.timer);pending.delete(m.id);m.error?p.reject(Error(m.error.message)):p.resolve(m.result);}}else if(m.method==='Fetch.authRequired')void cdp('Fetch.continueWithAuth',{requestId:m.params.requestId,authChallengeResponse:{response:'ProvideCredentials',username:user,password}}).catch(()=>{});else if(m.method==='Fetch.requestPaused')void cdp('Fetch.continueRequest',{requestId:m.params.requestId}).catch(()=>{});};
  await cdp('Page.enable'); await cdp('Fetch.enable',{handleAuthRequests:true});
  await cdp('Page.navigate',{url:`http://127.0.0.1:${httpPort}/`});
  await poll(async () => (await cdp('Runtime.evaluate',{expression:'document.body?.textContent',returnByValue:true})).result.value, x => x?.includes('Authenticated'));
  // No injected Authorization header and no second credentials prompt for WebSocket.
  await cdp('Fetch.disable');
  const wsResult = await cdp('Runtime.evaluate',{expression:`new Promise(resolve=>{const s=new WebSocket('ws://127.0.0.1:${httpPort}/');s.onopen=()=>{s.close();resolve(true)};s.onerror=()=>resolve(false);setTimeout(()=>resolve(false),5000)})`,awaitPromise:true,returnByValue:true});
  assert.equal(wsResult.result.value,true);
  pass('chromium-websocket-reuses-browser-login-without-password-in-js');
  await dc('cp','tls:/data/caddy/certificates/local/127.0.0.1/127.0.0.1.crt',path.join(folder,'server.crt'));
  await dc('cp','tls:/data/caddy/certificates/local/127.0.0.1/127.0.0.1.key',path.join(folder,'server.key'));
  await dc('exec','-T','-e','TLS_CERT=/run/secrets/server.crt','-e','TLS_KEY=/run/secrets/server.key','tls','caddy','validate','--config','/etc/caddy/Caddyfile');
  pass('custom-certificate-and-separate-private-key-accepted');
  const replacementPassword = randomBytes(20).toString('hex');
  await createAccessFile({root,file,user,password:replacementPassword,replace:true});
  await dc('exec','-T','tls','caddy','reload','--config','/etc/caddy/Caddyfile');
  assert.equal((await request({Authorization:auth})).status,401);
  assert.equal((await request({Authorization:'Basic '+Buffer.from(user+':'+replacementPassword).toString('base64')})).status,200);
  pass('password-change-rejects-old-password');
  await cdp('Browser.close').catch(()=>{});
  const deploymentPort = await port(), deploymentWsPort = await port(), deploymentHttpsPort = await port();
  deploymentStarted = true;
  await command(process.execPath,['docker/web.mjs','dev','--lan','--project',deployment,'--auth-file',file,'--port',String(deploymentPort),'--ws-port',String(deploymentWsPort),'--https-port',String(deploymentHttpsPort)]);
  for(const [service,portNumber] of [['web',8080],['remote-api',10000]]) {
    const published=JSON.parse(await docker('inspect',deployment+'-'+service+'-1','--format','{{json .HostConfig.PortBindings}}'));
    assert.equal(published[portNumber+'/tcp'][0].HostIp,'127.0.0.1');
  }
  const publishedTls=JSON.parse(await docker('inspect',deployment+'-tls-1','--format','{{json .HostConfig.PortBindings}}'));
  assert.deepEqual(Object.keys(publishedTls),['8443/tcp']);
  const deploymentCa=await readFile(path.join(deploymentFolder,'root.crt'));
  const deploymentAuth='Basic '+Buffer.from(user+':'+replacementPassword).toString('base64');
  const deploymentConfig=JSON.parse((await poll(()=>request({Authorization:deploymentAuth},'/assets/ros/browser-config.json',`https://127.0.0.1:${deploymentHttpsPort}`,deploymentCa),r=>r.status===200)).body);
  assert.equal(deploymentConfig.authRequired,true); assert.equal(deploymentConfig.endpoint,`wss/127.0.0.1:${deploymentHttpsPort}`);
  pass('project-cli-starts-protected-profile-with-loopback-only-backend-ports');
  console.log(JSON.stringify({status:'PASS',tests:report}));
} catch (error) {
  if (started) console.error((await dc('logs','--tail','12','tls').catch(()=>'' )).replaceAll(password,'[redacted]'));
  throw error;
} finally {
  socket?.close(); chrome?.kill();
  if(deploymentStarted) {
    const deploymentCompose=['compose',...['zenoh-native.compose.yaml','web.compose.yaml','web.dev.compose.yaml','web.lan.compose.yaml'].flatMap(f=>['-f',path.join(root,'docker',f)]),'-p',deployment,'down','--volumes','--remove-orphans'];
    await command('docker',deploymentCompose,undefined,{...process.env,PROJECT_ROOT:root,PANDA_ACCESS_FILE:file,BROWSER_CONFIG_FILE:path.join(deploymentFolder,'browser-config.json'),LAN_HOST:'127.0.0.1',PUBLIC_ORIGIN:'https://127.0.0.1:8443'});
    assert.equal(path.dirname(deploymentFolder),path.join(root,'build/web'));
    await rm(deploymentFolder,{recursive:true,force:true});
  }
  if(started) await dc('down','--volumes','--remove-orphans').catch(error=>console.error(error.message));
  // Only the mkdtemp directory owned by this test is removed.
  assert(path.dirname(folder)===tmpdir() && path.basename(folder).startsWith('panda-auth-test-'));
  await rm(folder,{recursive:true,force:true,maxRetries:10,retryDelay:300});
}
