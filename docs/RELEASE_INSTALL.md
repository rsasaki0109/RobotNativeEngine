# Install a 1.0 RC bundle

Robot Native Engine release bundles are native, self-contained rehearsal
artifacts for Linux x86-64 and Windows x86-64. Select the archive whose target
matches the host:

- `rne-0.4.2-x86_64-unknown-linux-gnu.tar.gz`
- `rne-0.4.2-x86_64-pc-windows-msvc.zip`

The Linux bundle and its wheel need glibc 2.35 or newer (Ubuntu 22.04 or newer);
the release workflow fails if any ELF file in either needs more. The v0.4.1 Linux
bundle itself needs glibc 2.43 and does not load on Ubuntu 22.04 or 24.04; until a
rebuilt bundle is published, use the `rne_py` wheels on PyPI (`manylinux_2_28`) there.

Extract the archive without flattening its top-level directory. Before running
anything, first verify that the archive itself has GitHub/Sigstore provenance
bound to this repository, then verify every extracted entry in `SHA256SUMS`:

```bash
gh release download v0.4.2 -R rsasaki0109/RobotNativeEngine \
  --pattern SHA256SUMS \
  --pattern 'rne-0.4.2-x86_64-unknown-linux-gnu.tar.gz'
sha256sum --ignore-missing --check SHA256SUMS
```

On Windows, download the ZIP plus the release-level `SHA256SUMS` and compare
the matching line with `Get-FileHash -Algorithm SHA256`. This release-level
manifest checks downloaded asset identity before extraction; the separate
`SHA256SUMS` inside the archive checks every extracted member.

```bash
REVISION="$(gh api repos/rsasaki0109/RobotNativeEngine/commits/v0.4.2 --jq .sha)"
gh attestation verify rne-0.4.2-x86_64-unknown-linux-gnu.tar.gz \
  -R rsasaki0109/RobotNativeEngine \
  --cert-identity https://github.com/rsasaki0109/RobotNativeEngine/.github/workflows/release.yml@refs/tags/v0.4.2 \
  --source-ref refs/tags/v0.4.2 \
  --source-digest "$REVISION" \
  --signer-digest "$REVISION" \
  --cert-oidc-issuer https://token.actions.githubusercontent.com \
  --predicate-type https://slsa.dev/provenance/v1 \
  --deny-self-hosted-runners
gh attestation verify rne_py-0.4.2-cp39-abi3-manylinux_2_*.whl \
  -R rsasaki0109/RobotNativeEngine \
  --cert-identity https://github.com/rsasaki0109/RobotNativeEngine/.github/workflows/release.yml@refs/tags/v0.4.2 \
  --source-ref refs/tags/v0.4.2 \
  --source-digest "$REVISION" \
  --signer-digest "$REVISION" \
  --cert-oidc-issuer https://token.actions.githubusercontent.com \
  --predicate-type https://slsa.dev/provenance/v1 \
  --deny-self-hosted-runners
```

Use the downloaded Windows ZIP and wheel paths in the same commands on
Windows. Verification must identify `https://token.actions.githubusercontent.com`
as issuer, this repository as source, and `.github/workflows/release.yml` as the
build workflow and the requested tag as source ref, and must reject self-hosted
builders. Replace `REVISION` with the exact 40-character commit resolved by the
verified tag. Maintainer readiness audits additionally pass the retained action
bundle through `--bundle` so the evidence pack remains independently replayable.
Each tagged release permanently publishes that platform-specific bundle as
`rne-VERSION-TARGET.attestation-bundle.json` and its attested install report as
`rne-VERSION-TARGET.archive-install-rehearsal-report.json`; they are not left
only in expiring Actions artifacts.
The committed policy is
`release/artifact-attestation.toml`; GitHub's verifier checks the signed SLSA
provenance and subject digest. Checksums remain a separate, offline integrity
layer after extraction. On Linux:

```bash
cd rne-0.4.2-x86_64-unknown-linux-gnu
sha256sum --check SHA256SUMS
./bin/rne-asset --version
```

On Windows, compare each manifest digest with `Get-FileHash -Algorithm SHA256`.
`release-report.json` records the tested commit, Rust/Cargo versions, target,
Cargo.lock digest, schema/ABI floors, supply-chain and fuzz verdicts, the twelve
`installed_workflows` verdicts, and every bundle-member digest. The
`flagship_proof` verdict is the bundled indoor mobile-manipulation success,
expected failure, browser inspector, and verified Failure Capsule workflow on
both Rapier and MuJoCo. `third-party/mujoco/runtime-manifest.json` records the
pinned official MuJoCo archive URL and SHA-256 plus byte identities for the
shipped runtime and license files.
`reproducible` is true only for a clean build whose exact
`v0.4.2` tag points to the tested commit.
The retained `Cargo.lock` also lets the installed Failure Capsule author record
the exact release graph during bundle rehearsal; when run from an external
project, the same CLI records that project's own lockfile and Git revision.
The extracted `release/rust-api-baseline.toml` records the immutable source
commit/tree and complete 31-crate manifest set used by SemVer CI; it is audit
metadata and does not require shipping either source tree in the native bundle.

## Installed workflows

The bundle includes the fixtures and validation binaries used by the release
rehearsal. From its top-level directory:

Independent operators reproducing the installed flagship should start with
`docs/EXTERNAL_FLAGSHIP_REPRODUCTION.md`. That archive-only guide separates
operator evidence collection from the maintainer-only acceptance check and
uses `release/external-flagship-submission-template.json` to prevent missing
provenance or artifact identities.

The bundle root may be an absolute path or a relative directory such as `.` or
`..`. Verification records its resolved directory name and rejects symbolic-link
roots before resolving them.

```bash
./bin/rne-flagship-proof flagship-proof --cross-backend \
  --measure-on "lab-workstation-a" --verify-installed-bundle .
./bin/rne-asset run assets/runs/mesh_diff_drive.rne.run.toml \
  --replay-out robot.rne-replay
./bin/rne-asset replay robot.rne-replay
./bin/rne-asset failure-capsule create \
  --replay tests/golden/replays/behavior-replay-v1.json \
  --evidence assets/tasks/diff_drive_goal.task.json \
  --output failure-capsule \
  --backend external-project \
  --backend-version 0.4.2
./bin/rne-asset failure-capsule verify failure-capsule
./bin/rne-asset run assets/runs/scenario_speed.rne.run.toml \
  --replay-out scenario.rne-replay
./bin/rne-asset replay scenario.rne-replay
./bin/rne-physics-conformance --output physics-conformance.json
./bin/rne-scenario-scale --output scenario-scale.json
./bin/rne-hardware-conformance \
  --adapter ./bin/rne-hardware-mock-device \
  --adapter-arg --device-id \
  --adapter-arg installed-mock-v1 \
  --adapter-arg --expected-task-id \
  --adapter-arg rne.diff_drive.sensor_goal.v1 \
  --adapter-arg --observation-width \
  --adapter-arg 9 \
  --adapter-arg --action-width \
  --adapter-arg 2 \
  --task assets/tasks/diff_drive_goal.task.json \
  --allow-hil \
  --output hardware-adapter-conformance.json
./bin/rne-simulator-conformance \
  --adapter ./bin/rne-simulator-mock-adapter \
  --runtime-manifest adapters/simulator/reference/runtime.json \
  --task assets/tasks/diff_drive_goal.task.json \
  --output simulator-adapter-conformance.json \
  --adapter-arg --simulator-id \
  --adapter-arg gazebo_sim_fixture \
  --adapter-arg --simulator-version \
  --adapter-arg 8.9.0 \
  --adapter-arg --task-id \
  --adapter-arg rne.diff_drive.sensor_goal.v1 \
  --adapter-arg --task-sha256 \
  --adapter-arg 532d2e76854cecbc09e5f8d985486c2f9548a3f39a17865a59f10d86dd08e3ca \
  --adapter-arg --observation-width \
  --adapter-arg 9 \
  --adapter-arg --action-width \
  --adapter-arg 2 \
  --adapter-arg --fixed-delta-ticks \
  --adapter-arg 16666667
./bin/rne-accelerator-conformance \
  --adapter ./bin/rne-accelerator-protocol-mock \
  --adapter-arg --transcript \
  --adapter-arg tests/golden/accelerators/protocol-transcript-v1.json \
  --subject ./bin/rne-accelerator-protocol-mock \
  --manifest adapters/mjx/accelerator.toml \
  --runtime adapters/mjx/runtime.toml \
  --task adapters/mjx/fixtures/free-fall-task-spec-v1.json \
  --output accelerator-protocol-conformance.json
./bin/rne-accelerator-conformance scaffold my_accelerator \
  --dir accelerator-authoring --schema 1
./bin/rne-asset plugin list --path lib
./bin/rne-asset plugin check \
  --library lib/librne_plugin_example_velocity_servo.so \
  --manifest lib/rne-plugin.json \
  --output controller-plugin-conformance.json
./bin/rne-compatibility --root . --output compatibility-fixture-report.json
```

The flagship command first verifies the exact internal `SHA256SUMS` member
graph, rejecting missing, extra, modified, duplicate, escaping, or symlinked
entries before creating output. It writes that result as
`flagship-proof/installed-bundle-verification.json` and binds it into the
Failure Capsule. Its `installed-proof-report.json` schema-v4 report requires
both packaged physics paths, binds the exact packaged
producer executable, and indexes the generated TaskSpec, Rapier/MuJoCo success
and failure reports, both verified failure replays, unit-bearing cross-backend
comparison, browser inspector, workflow report, and verified capsule manifest
by relative path, byte size, and SHA-256. The same command also retains compact
controller-time traces and executes three non-actuating cases under that exact
TaskSpec: 512-sample Rapier playback, 512-sample Rapier-to-MuJoCo shadow
comparison, and a sequence-128 transport disconnect. Inspect
`recorded-shadow-proof.json`; its sessions, reports, controller, calibration,
requirements, and trace hashes are part of the verified Failure Capsule.
When `--measure-on MACHINE` is present, the same command also writes
`time-to-proof-report.json`. This timing-only schema-v2 artifact records the
operator-supplied machine label, OS, architecture, elapsed milliseconds from
full installed-bundle verification through the verified capsule and bound proof report, the fixed
900,000 ms target, and SHA-256 identities for the verification plus two proof roots. Use a stable,
specific inventory label; CI labels are rehearsal diagnostics and do not count
as independent external-user measurements.

The hardware command's `--allow-hil` is safe here because the target is the
bundled deterministic process mock; do not reuse it with an unisolated physical
robot. The accelerator mock is dependency-free and exercises protocol behavior,
not GPU availability or promotion performance. Use `.exe` on Windows and
`lib/rne_plugin_example_velocity_servo.dll` as the controller library. These
commands are headless and require neither ROS2 nor a renderer. The flagship
binary loads the MuJoCo library shipped beside it (Windows) or under the
archive's `lib/` directory through its relative loader path (Linux); no system
installation or runtime download is performed. Capsule creation
refuses successful replays, existing destinations, symlinks, path escapes,
malformed known evidence, and digest mismatches.
The generated accelerator scaffold contains an initially passing fixture
responder so an author can validate JSONL framing before installing a backend.
Its `rne-scaffold.json` strictly records schema v1 and every generated file.
That fixture is explicitly nonqualifying reference material: replace its
`dispatch` implementation, model, pins, and selection record before using the
standalone command for external evidence.
The compatibility command reads only the retained registry and fixtures under
the extracted bundle, verifies their canonical JSON digests, runs the current
typed readers, and checks fail-closed future-schema and unknown-field handling.
Its historical matrix restores complete sensor-bearing snapshot-v1 and
snapshot-v2 artifacts as snapshot-v3 and verifies source and restored-state
digests. It also restores the legacy vectorized checkpoint v1 exactly and
requires typed rerun decisions for scenario replay v2/v3 rather than fabricating
v4 evidence. It additionally retains ancestor TaskSpec and Failure Capsule v1
artifacts exactly and reconstructs the ancestor dataset bundle from its embedded
binary shard before rerunning stream, gap, digest, and offline-evaluation checks.
The first committed protocol-v1 `ClientHello` golden is also retained with its
source commit/tree and must decode, re-encode, and negotiate exactly through the
installed current transport reader.
Git history is required only by source `release-check`.

The bundle includes the dependency-free authoring module at
`sdk/rust/rne_plugin_sdk.rs`. To prove the installed authoring path with no
registry dependencies (a Rust toolchain is required):

```bash
./bin/rne-asset plugin new release_controller --dir authoring --schema 1
cargo build --offline \
  --manifest-path authoring/release_controller/Cargo.toml
./bin/rne-asset plugin check \
  --library authoring/release_controller/target/debug/librelease_controller.so \
  --manifest authoring/release_controller/rne-plugin.json \
  --output authoring/release_controller/conformance.json
```

Use the corresponding `.exe` and `.dll` names on Windows. The generated
`src/rne_plugin_sdk.rs` is byte-identical to the module included in the bundle.
Its canonical `rne-scaffold.json` also verifies the exact schema-v1 file set
before the offline build, so extra, missing, symlinked, or modified author files
fail the installed rehearsal.
C and C++ controller authors can instead include `sdk/c/rne_plugin_sdk.h`; the
installed compatibility corpus verifies its registered 64-bit ABI-v3 layout
and required symbols.

## Python ABI3 wheel

The matching `rne_py` wheel is present under `wheels/` and is also attached as a
standalone release asset. Install it into a fresh Python 3.9-or-newer virtual
environment, then run the bundled smoke:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install --no-index --no-deps wheels/rne_py-*.whl
.venv/bin/python python-wheel-smoke.py
.venv/bin/python python-api-compat.py \
  --fixture sdk/python/rne_py-api-v1.json \
  --output python-api-report.json
```

On Windows the interpreter is `.venv\Scripts\python.exe`. The wheel is built
with PyO3 `abi3-py39`; no Rust toolchain is needed to install it.

## Reproduce the release rehearsal

From a clean source checkout with Rust 1.95.0, Python 3.11, maturin 1.13.3,
cargo-deny 0.20.2, cargo-audit 0.22.2, and the verified official MuJoCo 3.9.0
runtime, set `MUJOCO_RUNTIME_ROOT`, `MUJOCO_DYNAMIC_LINK_DIR`, and the platform
loader path before assembling the bundle. Set `MUJOCO_ARCHIVE_PATH` to the
downloaded official archive too; the assembler independently rehashes it:

```bash
python3 -m pip install maturin==1.13.3
maturin build --locked --release --features extension-module \
  --manifest-path crates/rne_py/Cargo.toml --out artifacts/wheels
cargo run --locked -p xtask -- release-bundle \
  --target x86_64-unknown-linux-gnu \
  --wheel artifacts/wheels/rne_py-0.4.2-*.whl
```

`release-install-smoke --archive ARCHIVE --bundle-dir PATH --output-dir
EMPTY_PATH` independently checks `SHA256SUMS`, installs the bundled wheel, and
reruns all twelve schema-v7 installed-artifact checks. Its flagship check runs
the packaged mobile-manipulation binary with `--cross-backend` and retains the
Rapier/MuJoCo success and intentional-failure reports, both verified replays,
TaskSpec, unit-bearing comparison, browser inspector, and verified Failure
Capsule.
Its accelerator check runs
both the installed reference mock and a freshly generated dependency-free
scaffold through process conformance. Separate checks cover the compatibility
corpus and the exact Python API manifest. Its schema-v2 outer report records the
exact archive, extracted release/checksum identities, and time-to-proof report
identity; tagged release CI attests that report as a separate subject.

On success, the command retains the archive-bound report, replays,
conformance reports, compatibility/Python API reports, and Failure Capsule, but
removes its tool-owned wheel virtual environment and generated controller and
accelerator scaffolds. A failed check retains those transient directories for
debugging.
Cleanup is bounded to the exact expected child directories and refuses
symlinks, regular files, or paths outside the selected output directory.

Built-in `rne_ai` scene helpers locate the release `assets/` directory at run
time by walking upward from the process working directory and executable. They
do not embed the checkout used to compile the library, so a shared Cargo target
or relocated extracted bundle cannot retain a deleted build-machine path. Run
packaged Python examples from the extracted release root (or pass an explicit
scene path when embedding RNE in another layout).
