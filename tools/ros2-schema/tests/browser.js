import { createRosCodecs, createTypedReceiver, verifyRosManifest } from '../../../experiments/rds-2p_mujoco_wasm/src/ros/rosCodecs.js';

const check = (condition, message) => { if (!condition) throw new Error(message); };
function throws(code, action) {
  try { action(); } catch (error) { check(error.code === code, `Expected ${code}, got ${error.code}: ${error.message}`); return error.message; }
  throw new Error(`Expected ${code}, no error`);
}
async function rejects(code, action) {
  try { await action(); } catch (error) { check(error.code === code, `Expected ${code}, got ${error.code}: ${error.message}`); return error.message; }
  throw new Error(`Expected ${code}, no error`);
}
function revive(value) {
  if (value?.$bigint !== undefined) return BigInt(value.$bigint);
  if (value?.$float !== undefined) return { nan: NaN, inf: Infinity, '-inf': -Infinity }[value.$float];
  if (Array.isArray(value)) return value.map(revive);
  if (value && typeof value === 'object') return Object.fromEntries(Object.entries(value).map(([key, item]) => [key, revive(item)]));
  return value;
}
let fieldTypes = new Map();
function same(actual, expected, path = 'message', type = '') {
  if (Array.isArray(expected)) {
    check(actual?.length === expected.length, `${path}: length mismatch`);
    expected.forEach((item, index) => same(actual[index], item, `${path}[${index}]`, type));
  } else if (expected && typeof expected === 'object') {
    check(Object.keys(actual).sort().join() === Object.keys(expected).sort().join(), `${path}: fields mismatch`);
    for (const key of Object.keys(expected)) same(actual[key], expected[key], path + '.' + key, fieldTypes.get(type)?.get(key) ?? '');
  } else if (typeof expected === 'number' && Number.isFinite(expected) && (type.startsWith('float') || !Number.isInteger(expected))) {
    const tolerance = type === 'float32' ? 1e-6 : 1e-12;
    check(Math.abs(actual - expected) <= tolerance * Math.max(1, Math.abs(expected)), `${path}: ${actual} != ${expected}`);
  } else check(Object.is(actual, expected) || actual === expected, `${path}: ${String(actual)} != ${String(expected)}`);
}
async function json(name) {
  const response = await fetch('/fixtures/' + name);
  check(response.ok, `Cannot fetch ${name}`);
  return response.json();
}
async function post(filename, data) {
  const response = await fetch('/browser/' + filename, { method: 'POST', body: data });
  check(response.ok, `Cannot save ${filename}`);
}

window.schemaTest = { status: 'RUNNING', tests: [], errors: [] };
const state = window.schemaTest;
function passed(id, details) { state.tests.push({ id, status: 'PASS', details }); }
try {
  const bundle = await json('source/schemas.json');
  fieldTypes = new Map(bundle.definitions.map(def => [def.name, new Map(def.definitions.map(field => [field.name, field.type]))]));
  const installed = await json('installed/manifest.json');
  const changed = await json('changed/manifest.json');
  await verifyRosManifest(bundle.manifest, installed);
  await rejects('SCHEMA_MISMATCH', () => createRosCodecs(bundle, { rosManifest: changed }));
  await rejects('PREFLIGHT_REQUIRED', () => createRosCodecs(bundle));
  const damagedManifest = structuredClone(installed);
  damagedManifest.setSha256 = '0'.repeat(64);
  await rejects('MANIFEST_INTEGRITY', () => createRosCodecs(bundle, { rosManifest: damagedManifest }));
  passed('TYPE-05', { browserPreflightBlocksChangedManifest: true, preflightRequired: true, integrityChecked: true });
  const codecs = await createRosCodecs(bundle, { rosManifest: installed });
  throws('MISSING_SCHEMA', () => codecs.decode('missing_msgs/msg/Missing', new Uint8Array()));
  passed('TYPE-06', { browserAbsentSchemaCode: 'MISSING_SCHEMA' });
  const fixtures = await json('fixtures.json');
  const decoded = [];
  for (const fixture of fixtures) {
    const bytes = new Uint8Array(await (await fetch('/fixtures/' + fixture.file)).arrayBuffer());
    const expected = revive(fixture.expected);
    const message = codecs.decode(fixture.type, bytes);
    same(message, expected, fixture.type, fixture.type);
    const encoded = codecs.encode(fixture.type, expected);
    await post(fixture.file, encoded);
    decoded.push({ id: fixture.id, type: fixture.type, bytes: bytes.length, encodedBytes: encoded.length });
    // DDS can add exactly the zero padding needed for a 4-byte boundary.
    const padded = new Uint8Array(Math.ceil(bytes.length / 4) * 4);
    padded.set(bytes);
    same(codecs.decode(fixture.type, padded), expected, fixture.type, fixture.type);
  }
  passed('CDR-01', { fixtures: decoded, realRosBytesDecoded: true });
  passed('TYPE-02', { crossPackageDepth: 2, genericEncodeDecode: true });
  const boundsType = 'schema_test/msg/Bounds';
  const bounds = revive(fixtures.find(item => item.type === boundsType).expected);
  const round = codecs.decode(boundsType, codecs.encode(boundsType, bounds));
  check(typeof round.i64 === 'bigint' && round.i64 === -(1n << 63n), 'int64 precision');
  check(typeof round.u64 === 'bigint' && round.u64 === (1n << 64n) - 1n, 'uint64 precision');
  check(round.values[1] === 9007199254740993n && round.signed_values[1] === -9007199254740993n, '64-bit array precision');
  throws('INVALID_VALUE', () => codecs.encode(boundsType, { ...bounds, u64: Number(bounds.u64) }));
  throws('INVALID_VALUE', () => codecs.encode(boundsType, { ...bounds, u64: 1n << 64n }));
  throws('INVALID_VALUE', () => codecs.encode(boundsType, { ...bounds, i64: -(1n << 63n) - 1n }));
  passed('CDR-03', { int64: String(round.i64), uint64: String(round.u64), exactBigInt: true, scalarArrayBounds: true, emptyNonemptyArrays: true, unicodeAndTime: true });

  const errors = [], delivered = [];
  const bad = createTypedReceiver(codecs, 'std_msgs/msg/String', () => { throw new Error('Malformed input reached callback'); }, error => errors.push(error.code));
  const good = createTypedReceiver(codecs, 'std_msgs/msg/String', message => delivered.push(message.data), error => { throw error; });
  const string = codecs.encode('std_msgs/msg/String', { data: 'Панда 🐼' });
  const malformed = [];
  const forged = string.slice(); new DataView(forged.buffer).setUint32(4, 0xffffffff, true);
  malformed.push(['INVALID_LENGTH', forged]);
  const header = string.slice(); header[1] = 7; malformed.push(['CDR_HEADER', header]);
  const options = string.slice(); options[3] = 1; malformed.push(['CDR_HEADER', options]);
  malformed.push(['TRUNCATED_CDR', string.subarray(0, 6)]);
  malformed.push(['TRUNCATED_CDR', string.subarray(0, 3)]);
  malformed.push(['MESSAGE_LIMIT', new Uint8Array(8 * 1024 * 1024 + 1)]);
  const terminator = string.slice(); terminator[terminator.length - 1] = 99; malformed.push(['INVALID_VALUE', terminator]);
  const utf = string.slice(); utf[8] = 0xff; malformed.push(['INVALID_VALUE', utf]);
  const trailing = new Uint8Array(string.length + 4); trailing.set(string); malformed.push(['TRAILING_CDR', trailing]);
  const boolFalse = codecs.encode('schema_test/msg/Bounds', { ...bounds, enabled: false });
  const boolTrue = codecs.encode('schema_test/msg/Bounds', bounds);
  const booleanOffset = boolTrue.findIndex((byte, i) => byte !== boolFalse[i]);
  check(booleanOffset >= 4, 'Cannot locate independent boolean fixture');
  const boolBad = boolTrue.slice(); boolBad[booleanOffset] = 2;
  throws('INVALID_VALUE', () => codecs.decode(boundsType, boolBad));
  for (const [code, bytes] of malformed) {
    check(bad(bytes) === false, code);
    check(errors.at(-1) === code, `Expected ${code}, got ${errors.at(-1)}`);
    check(good(string) === true, 'Other receiver stopped after malformed input');
  }
  // Forge a sequence count at a schema-derived offset, before MessageReader can allocate an array.
  const imageType = 'sensor_msgs/msg/CompressedImage';
  const image = revive(fixtures.find(item => item.type === imageType).expected);
  const imageBytes = codecs.encode(imageType, image);
  const imageLengthOffset = imageBytes.length - image.data.length - 4;
  new DataView(imageBytes.buffer).setUint32(imageLengthOffset, 0xffffffff, true);
  throws('INVALID_LENGTH', () => codecs.decode(imageType, imageBytes));
  // A forged count in string[]/bool[] must also be rejected before new Array(count).
  const flagDifference = codecs.encode(boundsType, { ...bounds, flags: [] });
  const flagCountOffset = boolTrue.findIndex((byte, i) => byte !== flagDifference[i]);
  const badFlags = boolTrue.slice(); new DataView(badFlags.buffer).setUint32(flagCountOffset, 0xffffffff, true);
  throws('INVALID_LENGTH', () => codecs.decode(boundsType, badFlags));
  throws('MESSAGE_LIMIT', () => codecs.encode('std_msgs/msg/String', { data: 'x'.repeat(8 * 1024 * 1024) }));
  for (const [type, limit] of [['ftservo_ros/msg/MotorCommands', 16 * 1024], [imageType, 4 * 1024 * 1024]]) {
    check(codecs.maxBytes(type) === limit, `Wrong limit for ${type}`);
    throws('MESSAGE_LIMIT', () => codecs.decode(type, new Uint8Array(limit + 1)));
  }
  passed('CDR-04', { rejected: errors, validOtherSubscriptionDeliveries: delivered.length, forgedByteAndBooleanSequenceRejected: true, sizeLimitsChecked: true });

  const clone = () => structuredClone(bounds);
  const fixed = clone(); fixed.fixed.pop(); throws('BOUND_EXCEEDED', () => codecs.encode(boundsType, fixed));
  const longString = clone(); longString.label = '123456789'; throws('BOUND_EXCEEDED', () => codecs.encode(boundsType, longString));
  const unicodeBound = clone(); unicodeBound.label = '🐼'.repeat(8);
  same(codecs.decode(boundsType, codecs.encode(boundsType, unicodeBound)).label, unicodeBound.label);
  unicodeBound.label += '🐼'; throws('BOUND_EXCEEDED', () => codecs.encode(boundsType, unicodeBound));
  const longArray = clone(); longArray.values = [0n, 1n, 2n, 3n, 4n]; throws('BOUND_EXCEEDED', () => codecs.encode(boundsType, longArray));
  const bytes = clone(); bytes.data = new Uint8Array([0, 128, 255]);
  const decodedBytes = codecs.decode(boundsType, codecs.encode(boundsType, bytes));
  check(decodedBytes.data instanceof Uint8Array, 'uint8[] is not binary');
  same(decodedBytes.data, [0, 128, 255]);
  // Decoding applies declared bounds even if a payload was encoded by a less strict schema.
  const looseBundle = structuredClone(bundle);
  const looseFields = looseBundle.definitions.find(def => def.name === boundsType).definitions;
  delete looseFields.find(field => field.name === 'label').upperBound;
  delete looseFields.find(field => field.name === 'values').arrayUpperBound;
  const loose = await createRosCodecs(looseBundle, { rosManifest: installed });
  throws('BOUND_EXCEEDED', () => codecs.decode(boundsType, loose.encode(boundsType, longString)));
  throws('BOUND_EXCEEDED', () => codecs.decode(boundsType, loose.encode(boundsType, longArray)));
  passed('CDR-05', { fixedArray: true, boundedUnicodeCharacters: true, boundedSequence: true, binaryUint8: true, encodeAndDecodeBounds: true });
  state.status = 'PASS';
} catch (error) {
  state.status = 'FAIL'; state.errors.push({ message: error.message, stack: error.stack, code: error.code });
}
document.querySelector('pre').textContent = JSON.stringify(state, null, 2);
