# ROS 2 message schemas and CDR codecs

Stage 2 of [the refactoring specification](../../docs/ros2-zenoh-refactoring-spec.md). This directory supplies build tools and independent tests. The browser codec is [rosCodecs.js](../../experiments/rds-2p_mujoco_wasm/src/ros/rosCodecs.js). The main application's transport is connected to it in subsequent stages.

## Build contract

The selected mode is **full regeneration from declared inputs before a browser build**. The root list is [types.json](types.json); the authoritative custom messages remain in `ros_packages/src/ftservo_ros/msg`. Generated `schemas.json` and `manifest.json` live in ignored `build/ros2-schemas/`. Do not edit or commit generated copies. Stage 3 must consume this generated bundle in the client build; the current application entry point has not been migrated yet.

The generator uses ROS Humble's official `rosidl_adapter` parser, resolves the complete dependency closure, normalizes UTF-8 source text to LF, and sorts output deterministically. Constants and defaults remain covered by the source hash; the browser API requires explicit values for all wire fields. There are no absolute paths or timestamps in generated output. The per-type SHA-256 hashes identify normalized source definitions, not DDS/REP-2011 runtime type hashes. A comment change also requires regeneration and matching deployment manifests.

The generator image is based on a digest-pinned ROS image. ROS installation and a running ROS graph on the host are unnecessary. Requirements: Node.js 22 or newer, Docker Engine with Linux containers. First builds need access to the pinned images and package registries.

Commands below run from the repository root. File arguments resolve against the caller's working directory.

```text
node tools/ros2-schema/run.mjs --output build/ros2-schemas
node tools/ros2-schema/run.mjs --output build/ros2-schemas --check
```

The first command builds the small generator image and regenerates all outputs. The second rebuilds that image if necessary and checks existing output without changing it; stale output produces a nonzero exit code and type/hash diagnostics. `--check` is a diagnostic for this full-regeneration workflow, not a second set of version-controlled schemas. In the application directory, `npm run ros:schemas` and `npm run ros:schemas:check` invoke these operations with the repository-level output directory.

Select different roots and source directories using repeatable arguments:

```text
node tools/ros2-schema/run.mjs --type my_package/msg/MyMessage --search-path "<host-interface-directory>" --output build/my-schemas
node tools/ros2-schema/run.mjs --types-file "<root-list.json>" --search-path "<first-interface-directory>" --search-path "<second-interface-directory>" --output build/my-schemas
```

Search directories contain ROS packages with `package.xml` and `msg/*.msg`, or installed package shares. The wrapper always adds the pinned image's `/opt/ros/humble/share`. Identical definitions in multiple paths are accepted; conflicting definitions of a selected type are rejected. `--no-build` reuses an existing image and is intended for repeated runs when generator sources have not changed.

## Deployment preflight

Before integration acceptance or deployment, generate a manifest from the **installed interfaces actually used by the target ROS environment**, not from an arbitrary source checkout. Run the following inside that environment, with its ROS setup sourced. Replace the placeholders with paths in that environment. Repeat `--search-path` for each selected installed interface directory.

```text
python3 <generate.py> generate --types-file <types.json> --search-path <installed-standard-interfaces> --search-path <installed-custom-interfaces> --output <ros-manifest-directory> --against <browser-manifest.json>
```

`--against` compares the entire browser type closure before creating successful output. Extra ROS types are permitted; missing types, changed definitions or changed dependencies block preflight. Conflicting underlay/overlay definitions must be resolved by selecting the intended interface directories explicitly. The generator never silently chooses between conflicting sources.

For separate hosts, transfer the generated ROS `manifest.json` as a file and compare it on the web/build host:

```text
node tools/ros2-schema/run.mjs --browser-manifest build/ros2-schemas/manifest.json --ros-manifest "<copied-ROS-manifest.json>"
```

Keep the accepted ROS manifest with the deployment artifacts. The browser factory requires it and verifies its integrity and compatibility before enabling typed encode/decode:

```javascript
import { createRosCodecs, createTypedReceiver } from './rosCodecs.js';

const codecs = await createRosCodecs(generatedBundle, { rosManifest: installedRosManifest });
const bytes = codecs.encode('std_msgs/msg/String', { data: 'Панда 🐼' });
const message = codecs.decode('std_msgs/msg/String', bytes);
const receive = createTypedReceiver(codecs, 'std_msgs/msg/String', onMessage, onCodecError);
```

Here `bytes` is a binary `Uint8Array` containing ordinary ROS CDR. JSON is used for build metadata and test oracles; it is not the transported ROS message format. No schema delivery service or new ROS node is introduced.

Preflight checks the declared deployment interfaces. A publisher outside that contract that reuses a type name with a different definition cannot be reliably detected from CDR payload alone. A successful decode does not prove source-schema compatibility.

## Supported wire contract and limits

- Verified environment: ROS 2 Humble, `rmw_cyclonedds_cpp`, plain little-endian XCDR1, encapsulation `00 01 00 00`. Other encapsulations, big-endian data and nonzero header options are rejected explicitly.
- Supported `.msg` fields: bool, signed/unsigned integers of 8/16/32/64 bits, float32/64, UTF-8 string, nested messages, fixed arrays, bounded/unbounded sequences, `byte` and `char` mapped to unsigned octets.
- `int64`/`uint64` use BigInt, including array elements. Number input for those fields is rejected. `uint8[]` supports `Uint8Array` directly; no base64 conversion.
- String bounds count Unicode characters, matching the tested ROS Python interface; UTF-16 surrogate pairs count once. Wire lengths count UTF-8 bytes and include the terminating zero. Invalid UTF-8, unpaired UTF-16 surrogates and embedded NUL are rejected. Leading U+FEFF is preserved. Constants and a message without data fields are supported through the ROS empty-struct octet.
- Limits include the complete CDR buffer: 8 MiB by default, 16 KiB for MotorCommands and 4 MiB for CompressedImage. This browser codec does not impose those limits on raw bridge traffic. Float32 overflow from a finite Number is rejected; representable NaN/Infinity remain transport values and must be checked by application handlers where required.
- Decoding checks lengths, remaining bytes, array/string bounds and total size before allowing the library to allocate sequences. Encoding validates values and calculates the complete size before allocating its output buffer. The decoder accepts either exact consumption or the zero padding needed to reach the next 4-byte boundary; arbitrary trailing bytes are rejected.
- IDL-only interfaces, unions, wide strings, recursive messages and unspecified extensions are rejected by the typed generator. Raw transport is independent of typed schema availability.

Errors carry a stable `code`, including `MISSING_SCHEMA`, `SCHEMA_CONFLICT`, `UNSUPPORTED_DEFINITION`, `PREFLIGHT_REQUIRED`, `SCHEMA_MISMATCH`, `MANIFEST_INTEGRITY`, `CDR_HEADER`, `TRUNCATED_CDR`, `INVALID_LENGTH`, `BOUND_EXCEEDED`, `MESSAGE_LIMIT`, `INVALID_VALUE` and `TRAILING_CDR`. Generator/CLI failures return nonzero. The typed receiver reports malformed payloads without invoking the message callback; its caller supplies error reporting. Transport lifecycle, callback isolation and dispatch queues are implemented in the next client stage.

The pinned JS library has two compatibility details covered by tests: its size calculator overestimates alignment for empty primitive sequences, and its decoder strips a leading string BOM. The wrapper supplies its own validated exact buffer allocation and restores strictly validated UTF-8 strings. The pinned writer forwards its output argument to the CDR writer as an ArrayBuffer despite its Uint8Array type annotation; the wrapper passes the actual required ArrayBuffer. No vendor code is patched.

## Acceptance tests

Install locked application and test tooling dependencies, then run the gate:

```text
npm --prefix experiments/rds-2p_mujoco_wasm ci
npm --prefix tools/ros2-zenoh-spike ci
node tools/ros2-schema/tests/run.mjs --chrome "<chromium-executable>"
```

The test runner reuses webpack tooling from the stage 1 test package. The application codec resolves its own pinned production dependencies. `--no-build` can reuse the already built ROS fixture image; it does not skip browser bundling or assertions.

The runner compiles unchanged project motor interfaces and test-only packages in a pinned ROS container, then runs real Chrome through CDP. Test messages cover all mandatory standard/motor types, a two-level dependency across three packages, all integer widths, exact 64-bit scalar/array limits, floats, time boundaries, fixed and dynamic arrays, byte aliases, Unicode/BOM, bounded strings and sequences. ROS serialization supplies independent binary fixtures. Browser output is deserialized and checked by real rclpy. Float32 uses absolute/relative tolerance 1e-6; float64 uses 1e-12; integers, strings and bool are exact.

Required gates: `TYPE-01`–`TYPE-06`, `CDR-01`–`CDR-05`. Negative tests include missing/conflicting definitions, stale generated output, changed installed manifests, unsupported IDL/wstring, absent browser schemas, truncated CDR, forged string and sequence counts, invalid headers/UTF-8/bool, trailing data and all three size limits. A valid independent receiver continues after each malformed payload.

Artifacts are written under ignored `build/ros2-schema-tests/<RUN_ID>/`: generated source/installed/changed manifests, CDR fixtures, browser-produced CDR, `generator-tests.json`, `browser-tests.json`, `ros-decode.json`, environment details, screenshot, `report.json` and `diagnostics.json`. Containers use `--rm`; the test HTTP server and Chrome profile process are closed when the run finishes. This stage validates codecs and schema compatibility; it does not replace the stage 1 network tests or the later full simulation acceptance.
