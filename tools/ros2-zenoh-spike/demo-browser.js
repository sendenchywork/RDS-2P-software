import { Config, Session } from '@eclipse-zenoh/zenoh-ts';
import { parse, fixupTypes } from '@foxglove/rosmsg';
import { MessageReader, MessageWriter } from '@foxglove/rosmsg2-serialization';

const config = window.DEMO_CONFIG;
const element = id => document.getElementById(id);
const stringSchema = parse('string data', { ros2: true });
const stringReader = new MessageReader(stringSchema);
const stringWriter = new MessageWriter(stringSchema);
const state = { connected: false, strings: [], motors: [], sent: [], acks: [], ros: null, errors: [] };
window.demo = { state, close };
let session, publisher, snapshotTimer;
const subscriptions = [];
let stopped = false;
const hex = bytes => Array.from(bytes, byte => byte.toString(16).padStart(2, '0')).join(' ');
async function sha(bytes) { return hex(new Uint8Array(await crypto.subtle.digest('SHA-256', bytes))).replaceAll(' ', ''); }
function status(text, good = true) { element('connection').textContent = text; element('connection').className = 'status ' + (good ? 'ok' : 'error'); }
function paint() {
  const string = state.strings.at(-1);
  const motor = state.motors.at(-1);
  const sent = state.sent.at(-1);
  const ack = state.acks.at(-1);
  const origin = state.ros?.sent?.find(item => motor && item.motorDds?.sha256 === motor.sha256) ?? state.ros?.sent?.at(-1);
  const received = state.ros?.received?.at(-1);
  if (origin) {
    element('ros-string').textContent = origin.data;
    element('ros-motor').textContent = JSON.stringify(origin.motor, null, 2);
    element('ros-hex').textContent = origin.motorDds?.cdrHex ?? 'Ожидание ROS RAW-подписчика…';
    element('dds-padding').textContent = origin.motorDds ? `Отдельная ROS-сериализация: ${origin.motorCdrHex.split(' ').length} байт. В DDS-топике: ${origin.motorDds.bytes} байт, включая выравнивание.` : '';
  }
  if (string) element('browser-string').textContent = string.message.data;
  if (motor) {
    element('browser-motor').textContent = JSON.stringify(motor.message, null, 2);
    element('browser-hex').textContent = motor.hex;
    const same = origin?.motorDds?.sha256 === motor.sha256;
    element('bytes-match').textContent = same ? `✓ Все ${motor.bytes} CDR-байт совпали с ROS (SHA-256)` : 'Ожидание соответствующей записи ROS…';
    element('bytes-match').style.color = same ? '#126441' : '#596a7d';
  }
  if (sent) { element('browser-sent').textContent = sent.message.data; element('sent-hex').textContent = sent.hex; }
  if (received) element('ros-received').textContent = received.data;
  if (ack) element('ack').textContent = ack.message.data;
  if (sent && received && ack && sent.message.data === received.data && received.data === ack.message.data) {
    const same = sent.sha256 === received.sha256;
    element('return-match').textContent = same ? '✓ ROS получил тот же текст. CDR-данные совпали; DDS может добавить нули выравнивания в конце. Подтверждение вернулось в браузер.' : 'Текст подтверждён; проверка CDR-байтов ожидается.';
    element('return-match').style.color = same ? '#126441' : '#596a7d';
  }
  const seconds = Math.max(0, Math.ceil((config.expiresAt - Date.now()) / 1000));
  element('lifetime').textContent = `Автоматическая остановка стенда через ${Math.floor(seconds / 60)} мин ${seconds % 60} с.`;
  if (seconds === 0 && !stopped) { status('Демонстрация завершена', false); void close(); }
}
async function record(sample, reader, target) {
  try {
    const bytes = sample.payload().toBytes();
    const entry = { message: reader.readMessage(bytes), bytes: bytes.length, hex: hex(bytes), sha256: await sha(bytes) };
    target.push(entry);
    if (target.length > 20) target.shift();
    paint();
  } catch (error) { state.errors.push(String(error)); status(String(error), false); }
}
async function snapshot() {
  if (stopped) return;
  try {
    const response = await fetch('/fixtures/demo-ros.json', { cache: 'no-store' });
    if (response.ok) state.ros = await response.json();
  } catch {}
  paint();
  snapshotTimer = setTimeout(snapshot, 700);
}
async function close() {
  if (stopped) return;
  stopped = true;
  clearTimeout(snapshotTimer);
  await Promise.allSettled(subscriptions.map(subscription => subscription.undeclare()));
  try { await publisher?.undeclare(); } catch {}
  await session?.close();
  state.connected = false;
  element('send-button').disabled = true;
}
element('ros-topic').textContent = 'String: /' + config.topics.fromRos;
element('browser-topic').textContent = 'MotorCommands: /' + config.topics.motor;
element('return-topic').textContent = '/' + config.topics.fromBrowser + ' → ROS → /' + config.topics.ack;
element('send-form').addEventListener('submit', async event => {
  event.preventDefault();
  element('send-button').disabled = true;
  try {
    const message = { data: element('send-text').value };
    const bytes = stringWriter.writeMessage(message);
    const entry = { message, bytes: bytes.length, hex: hex(bytes), sha256: await sha(bytes) };
    await publisher.put(bytes);
    state.sent.push(entry);
    paint();
  } catch (error) { state.errors.push(String(error)); status(String(error), false); }
  finally { element('send-button').disabled = !state.connected; }
});
element('stop').addEventListener('click', async () => {
  await close();
  await fetch('/demo-stop', { method: 'POST' });
  status('Стенд остановлен', false);
});
window.addEventListener('pagehide', () => { void close(); });

try {
  const bundle = await (await fetch('/fixtures/motor.schema.json')).json();
  const definitions = parse(bundle.definition, { ros2: true, skipTypeFixup: true });
  definitions[0].name = bundle.type;
  fixupTypes(definitions);
  const motorReader = new MessageReader(definitions);
  session = await Session.open(new Config(config.endpoint, 2000));
  await session.info();
  for (const [topic, reader, target] of [
    [config.topics.fromRos, stringReader, state.strings],
    [config.topics.motor, motorReader, state.motors],
    [config.topics.ack, stringReader, state.acks],
  ]) subscriptions.push(await session.declareSubscriber(topic, { handler: sample => { void record(sample, reader, target); } }));
  publisher = await session.declarePublisher(config.topics.fromBrowser);
  state.connected = true;
  status('Подключено · CDR');
  element('send-button').disabled = false;
  snapshot();
} catch (error) { state.errors.push(String(error)); status(String(error), false); }
