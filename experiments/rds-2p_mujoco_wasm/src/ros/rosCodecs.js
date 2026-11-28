import { CdrReader } from '@foxglove/cdr';
import { MessageReader, MessageWriter } from '@foxglove/rosmsg2-serialization';

const DEFAULT_LIMIT = 8 * 1024 * 1024;
const TYPE_LIMITS = Object.freeze({
  'ftservo_ros/msg/MotorCommands': 16 * 1024,
  'sensor_msgs/msg/CompressedImage': 4 * 1024 * 1024,
});
const SIZES = Object.freeze({ bool: 1, int8: 1, uint8: 1, int16: 2, uint16: 2,
  int32: 4, uint32: 4, int64: 8, uint64: 8, float32: 4, float64: 8 });
const INTEGERS = Object.freeze({ int8: [-128, 127], uint8: [0, 255], int16: [-32768, 32767],
  uint16: [0, 65535], int32: [-2147483648, 2147483647], uint32: [0, 4294967295] });
const utf8 = new TextDecoder('utf-8', { fatal: true, ignoreBOM: true });

export class RosCodecError extends Error {
  constructor(code, message, cause) {
    super(message, { cause });
    this.name = 'RosCodecError';
    this.code = code;
  }
}
function reject(code, message, cause) { throw new RosCodecError(code, message, cause); }
function stable(value) {
  if (Array.isArray(value)) return value.map(stable);
  if (value && typeof value === 'object') return Object.fromEntries(Object.keys(value).sort().map(key => [key, stable(value[key])]));
  return value;
}
async function manifestIntegrity(manifest) {
  if (manifest?.formatVersion !== 1 || !Array.isArray(manifest.types)) reject('MANIFEST_FORMAT', 'Unsupported schema manifest');
  const names = new Set();
  for (const entry of manifest.types) {
    if (!/^[a-zA-Z][\w]*\/msg\/[a-zA-Z][\w]*$/.test(entry.name) ||
        !/^[0-9a-f]{64}$/.test(entry.sha256) || !Array.isArray(entry.dependencies)) reject('MANIFEST_FORMAT', 'Invalid manifest type');
    if (names.has(entry.name)) reject('SCHEMA_CONFLICT', `Duplicate manifest type ${entry.name}`);
    names.add(entry.name);
  }
  const bytes = new TextEncoder().encode(JSON.stringify(stable(manifest.types), null, 2) + '\n');
  const hash = [...new Uint8Array(await crypto.subtle.digest('SHA-256', bytes))].map(byte => byte.toString(16).padStart(2, '0')).join('');
  if (hash !== manifest.setSha256) reject('MANIFEST_INTEGRITY', 'Manifest set SHA-256 mismatch');
}

/** The deployment preflight supplies the manifest of the installed ROS interfaces. */
export async function verifyRosManifest(browser, ros) {
  await manifestIntegrity(browser);
  await manifestIntegrity(ros);
  const actual = new Map(ros.types.map(entry => [entry.name, entry]));
  for (const expected of browser.types) {
    const found = actual.get(expected.name);
    if (!found || JSON.stringify(stable(found)) !== JSON.stringify(stable(expected))) {
      reject('SCHEMA_MISMATCH', `${expected.name}: browser=${expected.sha256}; ROS=${found?.sha256 ?? 'MISSING'}`);
    }
  }
}

// Count bytes without allocating an encoded copy. Unpaired UTF-16 surrogates cannot round-trip.
function stringBytes(value, path) {
  if (typeof value !== 'string') reject('INVALID_VALUE', `${path}: expected string`);
  let bytes = 0;
  for (let i = 0; i < value.length; i++) {
    const c = value.charCodeAt(i);
    if (c === 0) reject('INVALID_VALUE', `${path}: embedded NUL is unsupported by ROS string`);
    if (c < 0x80) bytes++;
    else if (c < 0x800) bytes += 2;
    else if (c >= 0xd800 && c <= 0xdbff) {
      const next = value.charCodeAt(++i);
      if (!(next >= 0xdc00 && next <= 0xdfff)) reject('INVALID_VALUE', `${path}: unpaired UTF-16 surrogate`);
      bytes += 4;
    } else if (c >= 0xdc00 && c <= 0xdfff) reject('INVALID_VALUE', `${path}: unpaired UTF-16 surrogate`);
    else bytes += 3;
  }
  return bytes;
}
function bound(field, count, path) {
  if (field.arrayLength !== undefined && count !== field.arrayLength) reject('BOUND_EXCEEDED', `${path}: expected ${field.arrayLength} elements, got ${count}`);
  if (field.arrayUpperBound !== undefined && count > field.arrayUpperBound) reject('BOUND_EXCEEDED', `${path}: ${count} exceeds ${field.arrayUpperBound}`);
}
function stringBound(field, value, path) {
  if (field.upperBound === undefined) return;
  let characters = 0;
  for (const _ of value) if (++characters > field.upperBound) reject('BOUND_EXCEEDED', `${path}: string exceeds ${field.upperBound} Unicode characters`);
}

/** Generated schemas + standard CDR libraries; no topic-specific serializers or JSON transport. */
export async function createRosCodecs(bundle, { rosManifest } = {}) {
  if (bundle?.formatVersion !== 1 || !Array.isArray(bundle.definitions)) reject('SCHEMA_FORMAT', 'Unsupported schema bundle');
  if (!rosManifest) reject('PREFLIGHT_REQUIRED', 'Supply the installed ROS manifest after deployment preflight');
  await verifyRosManifest(bundle.manifest, rosManifest);
  // Snapshot schemas so callers cannot alter validation after preflight.
  const definitions = structuredClone(bundle.definitions);
  const byName = new Map();
  for (const definition of definitions) {
    if (byName.has(definition.name)) reject('SCHEMA_CONFLICT', `Duplicate definition ${definition.name}`);
    if (!Array.isArray(definition.definitions)) reject('SCHEMA_FORMAT', `Invalid definition ${definition.name}`);
    byName.set(definition.name, definition);
  }
  const visiting = new Set(), minima = new Map();
  function schema(name) {
    const result = byName.get(name);
    if (!result) reject('MISSING_SCHEMA', `No generated schema for ${name}`);
    return result;
  }
  function minimum(name) {
    if (visiting.has(name)) reject('UNSUPPORTED_DEFINITION', `Recursive schema ${name}`);
    if (minima.has(name)) return minima.get(name);
    visiting.add(name);
    let size = 0;
    for (const field of schema(name).definitions) {
      if (!field.isComplex && !(field.type in SIZES) && field.type !== 'string') reject('UNSUPPORTED_DEFINITION', `${name}.${field.name}: ${field.type}`);
      const item = field.isComplex ? minimum(field.type) : field.type === 'string' ? 5 : SIZES[field.type];
      size += field.isArray ? field.arrayLength === undefined ? 4 : field.arrayLength * item : item;
    }
    visiting.delete(name);
    minima.set(name, Math.max(size, 1));
    return Math.max(size, 1);
  }
  for (const entry of bundle.manifest.types) minimum(entry.name);
  if (byName.size !== bundle.manifest.types.length) reject('SCHEMA_FORMAT', 'Definitions differ from manifest closure');
  const codecs = new Map();

  function get(type) {
    schema(type);
    if (!codecs.has(type)) {
      const ordered = [schema(type), ...definitions.filter(def => def.name !== type)];
      codecs.set(type, { reader: new MessageReader(ordered), writer: new MessageWriter(ordered) });
    }
    return codecs.get(type);
  }
  function maxBytes(type) { return TYPE_LIMITS[type] ?? DEFAULT_LIMIT; }
  function limit(type, size) {
    if (size > maxBytes(type)) reject('MESSAGE_LIMIT', `${type}: ${size} bytes exceed ${maxBytes(type)}`);
  }

  function validateObject(type, message, budget) {
    let offset = 4;
    function reserve(alignment, bytes) {
      offset += (alignment - ((offset - 4) % alignment)) % alignment + bytes;
      if (offset > budget) reject('MESSAGE_LIMIT', `${type}: encoded size exceeds ${budget}`);
    }
    function scalar(field, value, path) {
      if (field.isComplex) return object(field.type, value, path);
      if (field.type === 'string') {
        const length = stringBytes(value, path);
        stringBound(field, value, path);
        reserve(4, 4 + length + 1);
        return;
      }
      if (field.type === 'bool') {
        if (typeof value !== 'boolean') reject('INVALID_VALUE', `${path}: expected boolean`);
      } else if (field.type === 'int64' || field.type === 'uint64') {
        const signed = field.type === 'int64';
        if (typeof value !== 'bigint' || value < (signed ? -(1n << 63n) : 0n) || value > (signed ? (1n << 63n) - 1n : (1n << 64n) - 1n)) reject('INVALID_VALUE', `${path}: expected exact ${field.type} BigInt`);
      } else if (field.type in INTEGERS) {
        const [low, high] = INTEGERS[field.type];
        if (!Number.isInteger(value) || value < low || value > high) reject('INVALID_VALUE', `${path}: out of ${field.type} range`);
      } else if (typeof value !== 'number') reject('INVALID_VALUE', `${path}: expected ${field.type} number`);
      else if (field.type === 'float32' && Number.isFinite(value) && !Number.isFinite(Math.fround(value))) reject('INVALID_VALUE', `${path}: float32 overflow`);
      reserve(SIZES[field.type], SIZES[field.type]);
    }
    function object(name, value, path) {
      if (!value || typeof value !== 'object' || Array.isArray(value)) reject('INVALID_VALUE', `${path}: expected message object`);
      const fields = schema(name).definitions;
      if (!fields.length) reserve(1, 1);
      for (const field of fields) {
        const item = value[field.name], child = `${path}.${field.name}`;
        if (!field.isArray) scalar(field, item, child);
        else {
          if (!Array.isArray(item) && !(ArrayBuffer.isView(item) && !(item instanceof DataView))) reject('INVALID_VALUE', `${child}: expected array or typed array`);
          if (!Number.isSafeInteger(item.length) || item.length > 0xffffffff) reject('INVALID_LENGTH', `${child}: invalid array length`);
          bound(field, item.length, child);
          if (field.arrayLength === undefined) reserve(4, 4);
          // Prove the lower bound before traversing potentially large caller-owned arrays.
          const min = field.isComplex ? minimum(field.type) : field.type === 'string' ? 5 : SIZES[field.type];
          if (item.length * min > budget - offset) reject('MESSAGE_LIMIT', `${child}: minimum array size exceeds message budget`);
          for (let i = 0; i < item.length; i++) scalar(field, item[i], child + '[' + i + ']');
        }
      }
    }
    object(type, message, type);
    return offset;
  }

  function scan(type, bytes) {
    if (!(bytes instanceof Uint8Array)) reject('INVALID_VALUE', 'CDR input must be Uint8Array');
    limit(type, bytes.byteLength);
    if (bytes.length < 4) reject('TRUNCATED_CDR', 'Missing CDR encapsulation header');
    // Only plain little-endian XCDR1 is claimed: confirmed with Humble/CycloneDDS.
    if (bytes[0] !== 0 || bytes[1] !== 1 || bytes[2] !== 0 || bytes[3] !== 0) reject('CDR_HEADER', 'Expected plain little-endian XCDR1 header 00 01 00 00');
    const reader = new CdrReader(bytes);
    const strings = [];
    function remaining() { return bytes.length - reader.offset; }
    function advance(alignment, count) {
      const padding = (alignment - ((reader.offset - 4) % alignment)) % alignment;
      if (padding + count > remaining()) reject('TRUNCATED_CDR', `${type}: truncated field at byte ${reader.offset}`);
      reader.seek(padding + count);
    }
    function scalar(field, path) {
      if (field.isComplex) return object(field.type, path);
      if (field.type === 'string') {
        const length = reader.uint32();
        if (length < 1 || length > remaining()) reject('INVALID_LENGTH', `${path}: invalid CDR string length ${length}`);
        if (field.upperBound !== undefined && length - 1 > 4 * field.upperBound) reject('BOUND_EXCEEDED', `${path}: UTF-8 length exceeds declared character bound`);
        const raw = bytes.subarray(reader.offset, reader.offset + length);
        if (raw[length - 1] !== 0 || raw.subarray(0, -1).includes(0)) reject('INVALID_VALUE', `${path}: invalid string terminator`);
        let value;
        try { value = utf8.decode(raw.subarray(0, -1)); } catch (cause) { reject('INVALID_VALUE', `${path}: invalid UTF-8`, cause); }
        stringBound(field, value, path);
        strings.push(value);
        reader.seek(length);
      } else if (field.type === 'bool') {
        if (reader.uint8() > 1) reject('INVALID_VALUE', `${path}: invalid boolean`);
      } else advance(SIZES[field.type], SIZES[field.type]);
    }
    function object(name, path) {
      const fields = schema(name).definitions;
      if (!fields.length) { if (reader.uint8() !== 0) reject('INVALID_VALUE', `${path}: invalid empty struct marker`); }
      for (const field of fields) {
        const child = `${path}.${field.name}`;
        if (!field.isArray) scalar(field, child);
        else {
          const count = field.arrayLength ?? reader.uint32();
          bound(field, count, child);
          const min = field.isComplex ? minimum(field.type) : field.type === 'string' ? 5 : SIZES[field.type];
          if (count > Math.floor(remaining() / min)) reject('INVALID_LENGTH', `${child}: array length ${count} exceeds remaining payload`);
          if (!field.isComplex && field.type !== 'string' && field.type !== 'bool') {
            if (count) advance(SIZES[field.type], count * SIZES[field.type]);
          } else for (let i = 0; i < count; i++) scalar(field, child + '[' + i + ']');
        }
      }
    }
    try { object(type, type); }
    catch (cause) {
      if (cause instanceof RosCodecError) throw cause;
      if (cause instanceof RangeError) reject('TRUNCATED_CDR', `${type}: truncated CDR at byte ${reader.offset}`, cause);
      throw cause;
    }
    const consumed = reader.offset;
    const padding = (4 - (consumed % 4)) % 4;
    if (bytes.length !== consumed && (bytes.length !== consumed + padding || bytes.subarray(consumed).some(byte => byte !== 0))) reject('TRAILING_CDR', `${type}: unexpected trailing bytes`);
    return { consumed, strings };
  }

  return Object.freeze({
    has: type => byName.has(type),
    maxBytes,
    encode(type, message) {
      const { writer } = get(type);
      const expected = validateObject(type, message, maxBytes(type));
      // Foxglove 3.1.2 overestimates alignment for empty primitive sequences.
      // Our checked traversal supplies the exact allocation; actual writing skips empty sequences.
      // This version forwards output to CdrWriter.buffer (ArrayBuffer), despite its Uint8Array annotation.
      const encoded = writer.writeMessage(message, new ArrayBuffer(expected));
      if (encoded.length !== expected) reject('CODEC_SIZE', `${type}: encoded byte count disagreement`);
      return encoded;
    },
    decode(type, bytes) {
      const { reader } = get(type);
      const { consumed, strings } = scan(type, bytes); // No sequence allocation by the decoder before this succeeds.
      const message = reader.readMessage(bytes);
      if (reader.lastReadByteLength() !== consumed) reject('CODEC_SIZE', `${type}: consumed byte count disagreement`);
      // Foxglove's TextDecoder strips a leading U+FEFF. Restore strictly validated UTF-8 strings.
      let stringIndex = 0;
      function restore(name, value) {
        for (const field of schema(name).definitions) {
          if (field.isArray) {
            if (!field.isComplex && field.type !== 'string') continue;
            const array = value[field.name];
            for (let i = 0; i < array.length; i++) {
              if (field.isComplex) restore(field.type, array[i]);
              else if (field.type === 'string') array[i] = strings[stringIndex++];
            }
          } else if (field.isComplex) restore(field.type, value[field.name]);
          else if (field.type === 'string') value[field.name] = strings[stringIndex++];
        }
      }
      restore(type, message);
      return message;
    },
  });
}

/** A malformed typed message is reported locally; other subscriptions can keep receiving. */
export function createTypedReceiver(codecs, type, onMessage, onError) {
  if (!codecs.has(type)) reject('MISSING_SCHEMA', `No generated schema for ${type}`);
  return bytes => {
    let message;
    try { message = codecs.decode(type, bytes); }
    catch (error) { onError?.(error); return false; }
    onMessage(message);
    return true;
  };
}
