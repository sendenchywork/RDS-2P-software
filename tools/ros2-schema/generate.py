#!/usr/bin/env python3
"""Deterministic .msg -> browser schemas, using the installed ROS parser (no ROS graph)."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import tempfile
import xml.etree.ElementTree as ET

FORMAT = 1
VERSION = '1.0.0'
PRIMITIVES = {'bool', 'byte', 'char', 'int8', 'uint8', 'int16', 'uint16',
              'int32', 'uint32', 'int64', 'uint64', 'float32', 'float64', 'string'}


class SchemaError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def fail(code, message):
    raise SchemaError(code, message)


def canonical(value):
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*/msg/[A-Za-z][A-Za-z0-9_]*', value):
        fail('INVALID_TYPE', f'Expected package/msg/Type: {value}')
    return value


def data_bytes(value):
    return (json.dumps(value, sort_keys=True, ensure_ascii=False, indent=2) + '\n').encode('utf8')


def digest(value):
    return hashlib.sha256(value).hexdigest()


def normalized(path):
    return path.read_bytes().decode('utf-8-sig').replace('\r\n', '\n').replace('\r', '\n')


def index_packages(paths):
    result = {}
    for search in paths:
        search = Path(search)
        if not search.is_dir():
            fail('MISSING_SEARCH_PATH', str(search))
        files = [search / 'package.xml'] if (search / 'package.xml').is_file() else sorted(search.rglob('package.xml'))
        for package_file in files:
            try:
                name = ET.parse(package_file).getroot().findtext('name')
            except (ET.ParseError, OSError) as error:
                fail('INVALID_PACKAGE', f'{package_file}: {error}')
            if not name:
                fail('INVALID_PACKAGE', str(package_file))
            result.setdefault(name, set()).add(package_file.parent.resolve())
    return result


def generate(roots, paths):
    from rosidl_adapter.parser import parse_message_string
    packages = index_packages(paths)
    schemas, sources, active = {}, {}, []

    def visit(name):
        canonical(name)
        if name in active:
            fail('UNSUPPORTED_DEFINITION', 'Recursive messages: ' + ' -> '.join(active + [name]))
        if name in schemas:
            return
        pkg, _, msg = name.split('/')
        candidates = sorted({folder / 'msg' / (msg + '.msg') for folder in packages.get(pkg, [])
                             if (folder / 'msg' / (msg + '.msg')).is_file()})
        if not candidates:
            if any((folder / 'msg' / (msg + '.idl')).is_file() for folder in packages.get(pkg, [])):
                fail('UNSUPPORTED_DEFINITION', f'{name}: IDL-only interfaces are unsupported; use a supported .msg source')
            fail('MISSING_SCHEMA', f'{name} required by {active[-1] if active else "declared inputs"}')
        definitions = {normalized(path) for path in candidates}
        if len(definitions) != 1:
            fail('SCHEMA_CONFLICT', f'{name}: conflicting normalized source SHA-256: ' + ', '.join(sorted(digest(x.encode('utf8')) for x in definitions)))
        text = definitions.pop()
        try:
            parsed = parse_message_string(pkg, msg, text)
        except Exception as error:
            fail('UNSUPPORTED_DEFINITION', f'{name}: {error}')
        fields, dependencies = [], set()
        active.append(name)
        for field in parsed.fields:
            ros_type = field.type
            primitive = ros_type.pkg_name is None
            if primitive and ros_type.type not in PRIMITIVES:
                fail('UNSUPPORTED_DEFINITION', f'{name}.{field.name}: unsupported {ros_type.type}')
            target = ros_type.type if primitive else f'{ros_type.pkg_name}/msg/{ros_type.type}'
            entry = {'name': field.name, 'type': {'byte': 'uint8', 'char': 'uint8'}.get(target, target)}
            if not primitive:
                entry['isComplex'] = True
                dependencies.add(target)
                visit(target)
            if ros_type.is_array:
                entry['isArray'] = True
                if ros_type.array_size is not None:
                    entry['arrayUpperBound' if ros_type.is_upper_bound else 'arrayLength'] = ros_type.array_size
            if ros_type.string_upper_bound is not None:
                entry['upperBound'] = ros_type.string_upper_bound
            fields.append(entry)
        active.pop()
        sources[name] = {'name': name, 'sha256': digest(text.encode('utf8')), 'dependencies': sorted(dependencies)}
        # Constants/defaults stay in the hashed original; only wire fields enter the codec.
        schemas[name] = {'name': name, 'definitions': fields}

    for name in roots:
        visit(name)
    entries = [sources[name] for name in sorted(sources)]
    manifest = {'formatVersion': FORMAT, 'generatorVersion': VERSION, 'roots': sorted(set(roots)),
                'types': entries, 'setSha256': digest(data_bytes(entries))}
    bundle = {'formatVersion': FORMAT, 'generatorVersion': VERSION, 'manifest': manifest,
              'definitions': [schemas[name] for name in sorted(schemas)]}
    return {'schemas.json': data_bytes(bundle), 'manifest.json': data_bytes(manifest)}


def compare(browser, ros):
    for label, manifest in [('browser', browser), ('ROS', ros)]:
        if manifest.get('formatVersion') != FORMAT:
            fail('MANIFEST_FORMAT', f'{label}: unsupported manifest format')
        if manifest.get('setSha256') != digest(data_bytes(manifest.get('types'))):
            fail('MANIFEST_INTEGRITY', f'{label}: set SHA-256 mismatch')
    actual = {item['name']: item for item in ros['types']}
    for expected in browser['types']:
        found = actual.get(expected['name'])
        if found is None or found != expected:
            fail('SCHEMA_MISMATCH', f'{expected["name"]}: browser={expected["sha256"]}; ROS={found["sha256"] if found else "MISSING"}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    build = commands.add_parser('generate')
    build.add_argument('--type', action='append', default=[])
    build.add_argument('--types-file', type=Path)
    build.add_argument('--search-path', action='append', required=True)
    build.add_argument('--output', type=Path, required=True)
    build.add_argument('--check', action='store_true')
    build.add_argument('--against', type=Path, help='Reject a different browser manifest before writing output')
    check = commands.add_parser('compare')
    check.add_argument('--browser', type=Path, required=True)
    check.add_argument('--ros', type=Path, required=True)
    args = parser.parse_args()
    if args.command == 'compare':
        compare(json.loads(args.browser.read_text()), json.loads(args.ros.read_text()))
    else:
        roots = args.type + (json.loads(args.types_file.read_text()) if args.types_file else [])
        if not roots:
            fail('INVALID_INPUT', 'Declare at least one --type or --types-file')
        files = generate(sorted(set(roots)), args.search_path)
        manifest = json.loads(files['manifest.json'])
        if args.against:
            compare(json.loads(args.against.read_text()), manifest)
        if args.check:
            old = args.output / 'manifest.json'
            if not old.is_file():
                fail('STALE_OUTPUT', f'Missing {old}')
            try:
                compare(json.loads(old.read_text()), manifest)
            except SchemaError as error:
                fail('STALE_OUTPUT', str(error))
            for name, content in files.items():
                target = args.output / name
                if not target.is_file() or target.read_bytes() != content:
                    fail('STALE_OUTPUT', f'{name}: generated bytes differ; regenerate all outputs')
        else:
            args.output.mkdir(parents=True, exist_ok=True)
            # Resolve/validate the whole closure before creating output. Replace complete files.
            for name, content in files.items():
                with tempfile.NamedTemporaryFile(dir=args.output, delete=False) as stream:
                    temporary = Path(stream.name)
                    stream.write(content)
                try:
                    os.replace(temporary, args.output / name)
                finally:
                    temporary.unlink(missing_ok=True)
    print(json.dumps({'status': 'PASS', 'command': args.command}, sort_keys=True))


if __name__ == '__main__':
    try:
        main()
    except SchemaError as error:
        print(json.dumps({'code': error.code, 'message': str(error)}), file=sys.stderr)
        sys.exit(2)
