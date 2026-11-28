"""Gate TYPE-01..06, executed inside the pinned ROS image."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

OUT = Path(sys.argv[1])
OUT.mkdir(parents=True, exist_ok=True)
ROOTS = json.loads(Path('/schemas/types.json').read_text()) + ['schema_test/msg/Bounds', 'schema_test/msg/Empty']
report = []


def run(*args, expected=None):
    result = subprocess.run(['python3', '/schemas/generate.py', *map(str, args)], capture_output=True, text=True)
    if expected:
        assert result.returncode != 0, result.stdout
        diagnostic = json.loads(result.stderr.strip().splitlines()[-1])
        assert diagnostic['code'] == expected, diagnostic
        return diagnostic
    assert result.returncode == 0, result.stdout + result.stderr
    return result


def generate(output, source='/ws/src', extra=(), roots=ROOTS):
    args = ['generate', '--search-path', '/opt/ros/humble/share', '--search-path', source, '--output', output]
    for name in roots:
        args += ['--type', name]
    return args + list(extra)


def passed(test_id, **details):
    report.append({'id': test_id, 'status': 'PASS', 'details': details})


with tempfile.TemporaryDirectory() as temporary:
    work = Path(temporary)
    one, two = OUT / 'source', work / 'different-location'
    run(*generate(one))
    run(*generate(two))
    for name in ('schemas.json', 'manifest.json'):
        assert (one / name).read_bytes() == (two / name).read_bytes(), name
        assert b'/ws/' not in (one / name).read_bytes()
        assert str(work).encode() not in (one / name).read_bytes()
    source_copy = work / 'inputs'
    shutil.copytree('/ws/src', source_copy)
    for filename in source_copy.rglob('*.msg'):
        filename.write_bytes(filename.read_bytes().replace(b'\r\n', b'\n').replace(b'\n', b'\r\n'))
    run(*generate(two, source_copy))
    assert (one / 'schemas.json').read_bytes() == (two / 'schemas.json').read_bytes()
    run(*generate(one, extra=['--check']))
    passed('TYPE-01', schemasSha256=hashlib.sha256((one / 'schemas.json').read_bytes()).hexdigest(), differentLocations=True, normalizedCRLF=True)
    bundle = json.loads((one / 'schemas.json').read_text())
    names = {item['name'] for item in bundle['definitions']}
    assert {'schema_test/msg/Bounds', 'schema_middle/msg/Middle', 'schema_leaf/msg/Leaf'} <= names
    passed('TYPE-02', generatedClosure=sorted(names), browserCodecRequired=True)

    leaf = source_copy / 'schema_leaf/msg/Leaf.msg'
    original = leaf.read_bytes()
    leaf.unlink()
    missing_output = work / 'missing-output'
    diagnostic = run(*generate(missing_output, source_copy), expected='MISSING_SCHEMA')
    assert 'schema_leaf/msg/Leaf' in diagnostic['message'] and not missing_output.exists()
    leaf.write_bytes(original)
    conflict = work / 'conflict/schema_leaf'
    conflict.mkdir(parents=True)
    shutil.copy2(source_copy / 'schema_leaf/package.xml', conflict)
    (conflict / 'msg').mkdir()
    (conflict / 'msg/Leaf.msg').write_text('string different\n')
    diagnostic = run(*generate(work / 'conflicting-output', source_copy, ['--search-path', conflict]), expected='SCHEMA_CONFLICT')
    assert 'schema_leaf/msg/Leaf' in diagnostic['message']
    passed('TYPE-03', missing='schema_leaf/msg/Leaf', conflict=diagnostic)

    leaf.write_bytes(original + b'int32 added_field\n')
    diagnostic = run(*generate(one, source_copy, ['--check']), expected='STALE_OUTPUT')
    assert 'schema_leaf/msg/Leaf' in diagnostic['message'] and 'browser=' in diagnostic['message'] and 'ROS=' in diagnostic['message']
    assert (one / 'schemas.json').read_bytes() == (two / 'schemas.json').read_bytes()
    passed('TYPE-04', diagnostic=diagnostic, originalOutputUnchanged=True)

    installed = OUT / 'installed'
    run(*generate(installed, '/ws/install', roots=ROOTS + ['std_msgs/msg/Bool']))
    run('compare', '--browser', one / 'manifest.json', '--ros', installed / 'manifest.json')
    run(*generate(work / 'preflight-ok', '/ws/install', ['--against', one / 'manifest.json']))
    changed = OUT / 'changed'
    run(*generate(changed, source_copy))
    diagnostic = run('compare', '--browser', one / 'manifest.json', '--ros', changed / 'manifest.json', expected='SCHEMA_MISMATCH')
    blocked = work / 'blocked'
    run(*generate(blocked, source_copy, ['--against', one / 'manifest.json']), expected='SCHEMA_MISMATCH')
    assert not blocked.exists()
    passed('TYPE-05', extraRosTypeIgnored=True, diagnostic=diagnostic, blockedBeforeOutput=True)

    unsupported = work / 'unsupported/schema_bad'
    (unsupported / 'msg').mkdir(parents=True)
    (unsupported / 'package.xml').write_text('<package><name>schema_bad</name></package>')
    (unsupported / 'msg/Union.idl').write_text('module schema_bad { union Union switch(boolean) { case true: long value; }; };')
    idl = run(*generate(work / 'bad-idl', unsupported, roots=['schema_bad/msg/Union']), expected='UNSUPPORTED_DEFINITION')
    (unsupported / 'msg/Wide.msg').write_text('wstring text\n')
    wide = run(*generate(work / 'bad-wide', unsupported, roots=['schema_bad/msg/Wide']), expected='UNSUPPORTED_DEFINITION')
    absent = run(*generate(work / 'absent', unsupported, roots=['schema_bad/msg/Absent']), expected='MISSING_SCHEMA')
    passed('TYPE-06', idl=idl, wide=wide, absent=absent, browserMissingSchemaRequired=True)

(OUT / 'generator-tests.json').write_text(json.dumps(report, indent=2))
print(json.dumps(report))
