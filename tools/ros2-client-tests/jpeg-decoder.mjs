import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

// Test-only CPython 3.10 / linux-amd64 wheel, matching the pinned Humble test image.
// Extracting this wheel needs only Python's standard library; production has no Pillow dependency.
const filename = 'pillow-11.3.0-cp310-cp310-manylinux2014_x86_64.manylinux_2_17_x86_64.whl';
const url = 'https://files.pythonhosted.org/packages/ca/0b/c412a9e27e1e6a829e6ab6c2dca52dd563efbedf4c9c6aa453d9a9b77359/' + filename;
const expectedSha256 = 'cc3e831b563b3114baac7ec2ee86819eb03caa1a2cef0b481a5675b59c4fe23b';

export async function prepareJpegDecoder({ ros, output }) {
  const cache = fileURLToPath(new URL('../../build/ros2-test-dependencies/', import.meta.url));
  await mkdir(cache, { recursive: true });
  let bytes;
  try { bytes = await readFile(path.join(cache, filename)); } catch {}
  if (!bytes) {
    const response = await fetch(url, { signal: AbortSignal.timeout(120000) });
    assert(response.ok, `Pillow wheel HTTP ${response.status}`);
    bytes = Buffer.from(await response.arrayBuffer());
  }
  const actualSha256 = createHash('sha256').update(bytes).digest('hex');
  assert.equal(actualSha256, expectedSha256, 'Test JPEG decoder wheel hash mismatch');
  await writeFile(path.join(cache, filename), bytes);
  await mkdir(path.join(output, 'pillow-wheel'), { recursive: true });
  await writeFile(path.join(output, 'pillow-wheel', filename), bytes);
  await ros(['python3', '-c', 'import sys,zipfile; zipfile.ZipFile(sys.argv[1]).extractall("/tmp/feedback-pillow")', '/results/pillow-wheel/' + filename]);
  return { package: 'Pillow', version: '11.3.0', wheel: filename, url, sha256: actualSha256 };
}
