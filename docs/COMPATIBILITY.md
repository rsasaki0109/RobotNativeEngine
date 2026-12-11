# Compatibility and migration policy

This policy applies to Robot Native Engine 0.x. Release `0.1.0` remains the
historical compatibility baseline. Release `0.2.0` was the first product-proof
minor. Release `0.3.0` retargets the Rust API baseline to absorb breaking
changes merged into `main` after the `0.2.0` freeze and promotes `rne_nav`,
`rne_slam`, and `rne_planning` to public, semver-checked crates; it must not
silently reinterpret artifacts accepted by their retained 0.2 readers. Release
`0.4.0` again retargets the baseline, absorbing 94 breaking changes merged
after the `0.3.0` freeze, and folds the ADR 033 additions registry back into
the single registry.

## Supported toolchains and platforms

- MSRV: Rust `1.88.0`.
- CI/reference Rust: `1.95.0` with the committed `Cargo.lock`.
- Tier-1 release rehearsal platforms: GitHub-hosted Linux x86_64 and Windows
  x86_64.
- Python: CPython 3.9 or newer through one ABI3 wheel per platform.
- ROS2 remains an adapter and follows the ROS distribution/toolchain declared
  by the adapter workflow; it is not required by core crates.

An MSRV increase in 0.x requires a minor release and release-note entry. The
locked graph may require a newer compiler than an individual RNE crate when an
optional backend is enabled; the full default workspace is the release MSRV
authority.

## Rust API

Public items in publishable `rne_*` crates remain pre-1.0 and may evolve with
documented migration notes.

- Patch releases may fix behavior without removing, renaming, or changing the
  type of a public item.
- Minor releases may add APIs, deprecate old APIs, or make documented breaking
  changes while the engine remains below 1.0. A deprecated API remains through
  at least the next minor release.
- Once 1.0 is declared, removing or incompatibly changing a stable API
  requires a major release.
- APIs explicitly documented as experimental are exempt until promoted, but
  must remain memory-safe and must produce actionable errors.

`release/rust-api-baseline.toml` freezes the baseline commit and tree,
`cargo-semver-checks` 0.49.0, and the exact manifest path of all 34 publishable
crates. Every CI shard compares against that revision with patch rules; it does
not retarget to the pull-request base or `HEAD^`. A missing baseline commit,
tree mismatch, package omission, or manifest move fails closed. The baseline
commit must remain reachable in repository history.

Patch releases must not retarget the baseline. A deliberate pre-1.0 baseline
change requires a minor version, migration notes, an ADR, and a final passing
comparison against the prior baseline before the registry changes. Workspace
CI rejects changes to an already-present registry relative to the pull-request
base or push parent while the release remains 0.4.1.

A pull request must not be merged while `semver` or the aggregate `workspace`
job is failing. The 0.3.0 baseline was broken 94 times precisely because it was
already red, so each new break was indistinguishable from the previous ones; a
retarget clears that debt once and is not a substitute for the gate. Rustdoc runs with warnings
denied, and public libraries deny missing documentation.

The v0.3 interchangeable-dynamics milestone extends the pre-1.0 exhaustive
`PhysicsCapability` and `PhysicsError` enums with `KinematicBody` and
`InvalidActuation`. Downstream exhaustive matches must add arms for those
variants. `KinematicBody` is appended after the frozen capability variants, so
their discriminants and derived ordering do not change. The `rne_physics`
SemVer policy reports enum additions as warnings during 0.x while continuing
to reject removals, payload changes, and variant reordering.

## C ABI and plugin compatibility

Controller ABI v3 is the current authoring ABI. The host continues to load the
frozen v2 compatibility fixture. Plugins must negotiate ABI version and
capabilities before configuration or stepping.

Rust authoring SDK v1 lives in the dependency-free `rne_plugin_sdk` crate. The
legacy `rne_plugin::cabi` type paths re-export those exact definitions. New
scaffolds vendor the same source into `src/rne_plugin_sdk.rs`, allowing an
offline build without coupling a plugin to host implementation crates. The SDK
version and controller ABI version are separate registered contracts.
Native C/C++ authors receive the matching `sdk/c/rne_plugin_sdk.h` header. The
schema-v1 64-bit layout fixture freezes all public structure sizes, alignments,
field offsets, capability values, required symbols, and normalized signatures
on Linux x86-64 and Windows x86-64.

- Unknown ABI versions are rejected before a plugin function is invoked.
- Host-owned lifecycle order remains configure, episode activation/reset,
  robot-scoped step, and shutdown.
- Struct layout, ownership, and nullability rules are part of the ABI contract.
- A future ABI version is additive unless it is assigned a new major number;
  v2 support cannot be removed without an explicit migration note.

`rne-asset plugin check` emits controller-plugin conformance report schema v1.
The six check IDs and their order are compatibility fixtures: manifest identity,
ABI symbols, capability negotiation, fixed-step schema, exact seeded reset
replay, and shutdown. New checks require a report-schema change unless they are
strictly diagnostic and preserve existing readers.

Core crates never expose adapter or backend-specific types to make an external
ABI fit.

## Frontend protocol

Runner/frontend protocol v1 is supported throughout 0.x. Negotiation rejects
incompatible major versions before simulation control. Unknown optional frame
kinds may be skipped only when the negotiated capability set allows it;
malformed lengths, limits, or required fields are errors. Slow or disconnected
frontends must not stall simulation or retain unbounded data.

Legacy line-oriented `--control-port` protocol v1 remains available during the
0.x transition. Command acknowledgement precedes the corresponding applied
status boundary.

## Assets, manifests, and reports

Each serialized format carries an explicit version where required. Readers
follow these rules:

- the same schema version is read exactly;
- additive optional fields use stable defaults;
- an unknown major/schema version is rejected with expected and actual values;
- input digests are verified before replay;
- migration never fabricates sensor frames, actions, random state, or physics
  hashes that were absent in the source artifact.

Current 0.1 formats include scene, robot, run, plugin, traffic, replay, Behavior
CI, physics-conformance, scenario-scale, determinism-contract, capability,
benchmark, and Failure Capsule artifacts. OpenSCENARIO, SDF, MJCF, URDF, SUMO,
USD (`.usda`), and PLATEAU inputs are import formats: accepted subsets are
documented, and unsupported constructs remain explicit import errors. Collision
bakes
(`.rne.collision.json`, schema v1) are native authoring artifacts produced by
`rne-asset bake-collision`; URDF mesh collision loads a sidecar when present and
otherwise keeps the historical AABB fallback.

TaskSpec schema v1 rejects unknown fields and validates fixed tensor shape,
dtype, row-major order, units, bounds, reward terms, termination, reset,
curriculum, and randomization before execution. Ordered arrays are semantic.
The flagship mobile-lift TaskSpec identity v2 is an additive task contract on
that same generic schema. It expands the controller-visible observation from
the historical 19-value v1 shape to 24 values by supplying full XYZ base
position, base yaw, and the world-frame place target. The registered flagship
controller-contract artifact schema v1 binds that exact 14-tensor order, the
four action tensors, numeric mobile-lift geometry, and explicit `0.1 m/s` and
`pi/6 rad/s` output limits. `FlagshipMobileLiftControllerV2` accepts only the
flattened TaskSpec observation; it derives end-effector and relative-target
features from the bound kinematics instead of reading simulator-private state.
The older flagship task/controller identities remain readable compatibility
artifacts but do not prove a hidden-state-free controller boundary.
Portable batch checkpoint schema v2 embeds its TaskSpec and chronological
step/partial-reset operations. The legacy `VectorizedEpisode` API and its
checkpoint remain unchanged for patch compatibility; new portable execution
uses the separately additive `PortableBatchRunner` API. The legacy action-replay
checkpoint is independently versioned by
`VECTORIZED_EPISODE_CHECKPOINT_VERSION = 1`, rejects unknown fields, and has a
provenance-bound restore fixture; it must not be relabelled as portable batch
checkpoint v2 because it does not contain TaskSpec or lane state.

Accelerator protocol v1 and accelerator capability-report v1 are frozen
contracts. Adapters reject unknown envelope fields and unsupported TaskSpecs
before stepping. Adding an operation or field requires a protocol-version
change unless the existing schema explicitly marks it optional. Runtime-private
state is not a substitute for portable batch-checkpoint v2.
Accelerator conformance-report v1 and runtime-contract v1 are versioned as
well. A report made by the dependency-free fake is explicitly `contract_test`
evidence and cannot be re-labelled as hardware evidence.
The installed corpus retains capability-report v1 and validates it through
`rne_accelerator_contract` against the selected manifest, exact runtime pins,
and bound TaskSpec. Status tampering cannot turn `test_only` or `unavailable`
evidence into an available accelerator claim.
It also retains conformance-report v1 and independently recomputes its CPU
reference, metrics, verdict, deterministic lane-zero seed, Python-canonical
content digest, TaskSpec digest, and normalized-model digest. The installed
bundle includes the exact manifest, runtime contract, TaskSpec, and MJCF needed
for that verification.
Scale-report v1 is retained through the same raw-number reader. It recomputes
transitions and throughput, binds every width to the manifest, and requires
lane-zero replay digest, episode index, and derived seed to remain identical
across widths. Only real `available` accelerator evidence covering all four
promotion widths can satisfy the accelerator promotion verdict; incomplete
dependency-free `contract_test` evidence remains test-only.

Dataset bundle schema v1 freezes the `RNEDATA1` file header, 80-byte record
header, stream/field ordering, simulation capture and availability ticks,
explicit gap records, calibration/noise declarations, payload hashes, shard
hashes, and manifest self-hash. Offline evaluation report schema v1 freezes
the depth-pair metric fields and digest construction. A report is trusted only
after metrics are recomputed from its referenced verified bundle. Unknown
fields, implicit sequence gaps, non-finite values, and unknown schemas are
rejected. Canonical shapes live under `tests/golden/datasets/`.
Dataset-native payload encodings `imu.v1`, `pose2d.v1`, `action_f64.v1`,
`task_outcome.v1`, and `ground_truth_f64.v1` use fixed little-endian metadata
and reject trailing bytes; their combined reference shard digest is frozen.
The real diff-drive reference capture additionally freezes its TaskSpec,
manifest, complete shard, per-stream counts, terminal verdict, and recomputed
RGB-D evaluation report in
`tests/golden/datasets/diff-drive-reference-summary-v3.json`. The v1 and v2
summaries remain unchanged as older compatibility fixtures. The v3 capture
uses the corrected wheel layout, includes scene obstacles in its headless
camera render, and places the wall ahead of the +X-facing camera. Each depth
frame must see finite geometry; a pair of empty far-plane images cannot qualify
solely because their added bias meets the unchanged 1 cm error tolerance. DataBus sensor sequence values are
normalized to zero-based dataset-local sequence values; stream identity,
timestamps, physical payload values, calibration, declared storage resolution,
and noise behavior remain semantic.

Hardware-gateway evidence schema v1 freezes the artifact discriminator,
TaskSpec identity, authority mode, ordered typed events, connection state,
safety latch, bounded queue counts, drop counters, and last accepted sequence
identities. Unknown fields are rejected. Host ticks describe adapter-side I/O
decisions and never replace SimClock or enter deterministic simulation-state
hashes. The canonical fail-closed live session is
`tests/golden/hardware/gateway-fail-closed-session-v1.json`.

Hardware wire protocol/trace/session-evidence schemas v1 freeze directional
frame kinds, strict JSON Lines encoding, session and request correlation,
typed commands/responses, terminal device-stop confirmation, exact trace
ordering, and correlation with gateway safety state. The default frame limit is
64 KiB; a trace that reaches its configured capacity fails instead of dropping
replay frames. The process-isolated disconnect fixture is
`tests/golden/hardware/gateway-process-disconnect-session-v1.json`.

The v1 safety-reason vocabulary includes `controller_fault`. Reference hosts
use it when an observation-driven controller returns a malformed action in an
actuating mode; the device must acknowledge the resulting zero stop.

Shadow-comparison report schema v1 freezes the TaskSpec identity and ordered
tensor tolerances, separate host/simulation timestamps, normalized observation
vectors, per-sample sum/mean/max errors, first violating tensor/element/unit,
aggregate counts, and verdict. Discrete observation tensors require exact
comparison. An untrusted report replays every vector against its TaskSpec; its
canonical failing fixture is
`tests/golden/hardware/gateway-shadow-comparison-v1.json`.

Recorded-shadow session/report schema v1 wraps that comparator without changing
its v1 bytes. The session binds exact TaskSpec, controller, requirements,
actions, source/comparison traces, and calibration SHA-256 values; it also
freezes clock source, tick scale, nominal/maximum latency, explicit sequence-gap
drop accounting, TaskSpec tensor units, bootstrap count, sample capacity, and
an optional declared disconnect sequence. The process report retains the
non-actuating gateway audit, requires every accepted action to be suppressed,
and separately classifies exact playback, numeric shadow divergence, and a
bounded transport failure. Host timestamps remain external-boundary evidence,
not simulation time. Failure Capsule replay requires exact structure, integer
counts, identities, and hashes; independently recomputed floating metrics use
an absolute `1e-12` serialization/reduction tolerance.

Hardware mock-conformance report schema v1 requires exactly six canonically
ordered cases: command deadline, disconnect, reconnect, stale command,
actuator limit, and emergency stop. Every case must prove device zero-output
confirmation and gateway zero-stop delivery; reconnect additionally proves an
explicit rearm. The canonical all-pass report is
`tests/golden/hardware/gateway-mock-conformance-v1.json`.

External hardware-adapter conformance report schema v1 is a distinct contract.
It freezes nine ordered process cases, the negotiated protocol-v1 identity,
bounded diagnostics, and SHA-256 identities for the adapter subject, normalized
arguments, and TaskSpec. It never converts a process-mock pass into physical
hardware evidence. An adapter must reject incorrect task dimensions, shadow
actuation, duplicate sequences, cross-session requests, and wrong-width
actions while preserving explicit safe-stop and clean-close behavior.
Failure Capsule validation accepts the report only beside evidence bytes
matching both embedded subject hashes and, after a successful handshake, a
TaskSpec with the negotiated identity.

LeKiwi reference-session schema v1 binds the exact reference profile and
device-bridge schema to a promoted device identity plus the complete nested
hardware session evidence. Its validator reconstructs the nested session,
checks Open dimensions against the strict profile, and requires the promoted
device identity to equal the Ready handshake. Mock and physical bridge
identities are distinct. A Completed outcome additionally requires a clean,
unlatched, disconnected gateway with no pending actuation.

Flagship-to-LeKiwi action-projection schema v1 validates both bound TaskSpec
envelopes, applies the versioned differential-drive geometry without clamping,
and preserves denied arm/lift/gripper authority plus a deterministic parent
action hash. It proves only the action boundary. Observation fusion, rate
conversion, full-file content binding, and physical execution remain separate
gates.

Flagship-to-LeKiwi rate-decision schema v1 freezes phase-zero decimation from
one `16,666,667 ns` simulation-tick action stream to one `33,333,334 ns`
physical write stream. Every source action is projection-validated, including
explicitly suppressed odd sequences. Sequence gaps, duplicates, reordering,
overflow, or invalid projections fail without advancing scheduler state.

Action-projection and rate-decision schema v2 preserve the exact transform,
physical envelope, suppression record, and phase-zero 60-to-30 Hz policy while
binding the portable TaskSpec/controller v2 identities. The v2 controller's
declared speed limits make its normal base output projectable without adapter
clamping; the projection still independently fails closed at the physical
TaskSpec bounds. Historical schema-v1 decisions retain only v1 identities.

Flagship-to-LeKiwi observation-fusion schema v1 requires five independently
identified, content-labelled, simulation-tick sources plus an explicit
three-channel morphology calibration. It emits exactly 19 values in the 12
parent TaskSpec tensors, records source ages and unused physical observations,
and hashes the result. It never fills unavailable task state with defaults.
Future/stale samples, source mutation under a reused sequence, identity changes,
sequence/tick regressions, invalid calibration, missing camera/depth, and
nonfinite values fail without advancing fuser state.

Observation-fusion schema v2 retains the same five-source freshness and
continuity rules while migrating to the complete flagship TaskSpec v2. Its
localization payload carries XYZ position plus yaw, task state carries the
world-frame place target, and the output is exactly 24 values in 14 tensors.
The v2 fuser's output is accepted directly by
`FlagshipMobileLiftControllerV2`; no simulator-private pose or goal field is
consulted. Reusing a source sequence with changed yaw or place target fails
without advancing state. Schema v1 remains readable transition evidence only.

Flagship LeKiwi shadow-manifest schema v1 binds twelve content-addressed files:
the parent TaskSpec/controller, physical profile, morphology calibration, four
source contracts, non-actuating session, and the three replayable boundary
streams. Its arm-calibration, source-contract, action-stream, rate-stream, and
observation-stream schemas are independently registered at v1. The verifier
rehashes the complete tree, replays every decision, checks exact 60-to-30 Hz
sample holding, rejects any actuator write, and keeps mock distinct from
physical-shadow evidence. `xtask flagship-lekiwi-shadow seal` creates the
self-digested index and `verify` performs the full semantic replay.

Shadow-manifest schema v2 binds the portable TaskSpec/controller v2 contract
and v2 action, rate, and observation streams. Its observation records retain
the exact controller action, so replay covers fusion, controller execution,
physical projection, and rate scheduling rather than merely proving that the
controller accepts the observation width. The typed validators retain schema-v1
readability. The filesystem seal/verify command dispatches by manifest schema,
validates the canonical v1 or v2 TaskSpec/controller artifact, replays the
matching observation type, and cross-links the v2 controller action to both
physical-boundary streams.

LeKiwi physical-evidence manifest schema v1 indexes every required v0.6 exit
artifact by explicit kind/schema, a unique canonical relative path, and a
`sha256:` digest. It binds one
physical device and upstream revision to two-person power isolation, an
independently observed host-loss stop within the 500 ms watchdog bound, clean
host reproduction, shadow/HIL/live sessions, camera data, offline evaluation,
and a Failure Capsule. Its self-excluding content digest protects the index;
`cargo run -p xtask -- lekiwi-evidence verify MANIFEST` rehashes and
semantically validates the entire tree.

Failure Capsule tooling preserves the concrete TaskSpec, hardware-session,
LeKiwi reference-session, wire-trace, shadow-report, and mock-conformance kinds
instead of flattening them to generic evidence. Creation and verification
require matching TaskSpec evidence and rerun the known validators. Hardware host ticks are never
substituted for the capsule's simulation replay timestamps; a corresponding
generic or behavior failure replay remains mandatory.

The evidence-manifest schema inventories one verified run of the capability,
physics-conformance, benchmark, and Failure Capsule gates. It is provenance,
not a claim that compiler- and platform-bearing capsule bytes match across
hosts. Canonical schema-v1 examples live under `tests/golden/evidence/`.

Flagship workflow report schema v1 binds the portable TaskSpec, imported asset
digest, deterministic event catalog, successful behavior-contract verdict, and
minimized failure provenance. The generated Failure Capsule carries that
report, the TaskSpec, both behavior reports, the minimized replay, and the
self-contained browser inspector; `xtask flagship` regenerates and verifies
the set together.

Flagship cross-backend report schema v2 retains schema v1's two successful
backend outcomes and nine named SI-unit tolerance checks, then adds the
controller identity and both intentional-failure outcomes. Rapier and MuJoCo
must execute the same minimized blackout dimensions, reproduce
`perception_stream_alive` at the same step and simulation nanosecond with zero
tolerance, and verify their own replay. Backend-private failure state digests
remain diagnostic and are never compared. Schema-v1 reports prove only the
successful cross-backend path and remain historical evidence.

Physics conformance report schema v2 embeds backend-manifest schema v3,
catalog version, tolerance-registry version, declared/runtime capabilities, and
coverage verdicts. Its canonical shape lives at
`tests/golden/physics/conformance-report-v2.json`. A backend identifier with no
registered shared vector or tolerance profile produces a failing case rather
than silently weakening coverage.
Manifest schema v2 adds `kinematic_body` as a refinement of `rigid_body`.
Analytic and Rapier prove it with the shared external-pose vector; MuJoCo
rejects it at preflight with `MissingCapabilities` before native compilation.
Catalog v7 adds `rapier.convex_hull.resting_contact` and bumps the named
tolerance registry to v5; the committed golden also tracks the live
`adapter_version`, and a default-feature test compares `run_conformance()` output
against it to prevent silent drift.

`ColliderShape` grows `ConvexHull`, `TriMesh`, `HeightField`, and `Compound`
variants and drops `Copy` (variable-size data lives behind `Arc`); dependents
clone or borrow instead of copying. Rapier converts all four with typed
`InvalidColliderShape` errors for degenerate input. MuJoCo rejects non-primitive
colliders until Mesh/hfield compilation lands, and deformable contact,
self-collision, and URDF AABB fallbacks approximate them as bounding spheres.
This is a source-breaking change for downstream `Collider`/`ColliderShape`
copies.

External physics-backend conformance report schema v1 is a separate public
authoring contract owned by the publishable `rne_physics_conformance` crate.
Its fixed nine-check order covers manifest identity and all eight capability
IDs. Unadvertised capabilities remain explicit `not_advertised` entries;
advertised GPU rigid-body or soft-body support fails until a later catalog
version defines portable vectors. Authors cannot override the catalog's named
SI-unit tolerances. The canonical schema is
`crates/rne_physics_conformance/tests/golden/external-backend-conformance-v1.json`.
Failure Capsule verification requires the exact implementation bytes whose
SHA-256 appears in the report subject.

`JointActuation` is a tagged, backend-neutral ECS command with distinct
revolute/prismatic position, velocity, and effort variants. Field names carry
their SI units. A backend rejects unknown variants, non-finite values, negative
gains/limits, and joint-kind mismatches before a physics step.

`JointPassiveDynamics` is the separate plant-loss contract. Revolute joints use
`viscous_damping_nm_s_per_rad`, `coulomb_friction_nm`, and
`coulomb_transition_velocity_rad_s`; prismatic joints use the corresponding
`_n_s_per_m`, `_n`, and `_m_s` fields. URDF `<dynamics>` imports into this
component rather than changing actuator servo gains. Because URDF has no
transition-width field, the importer explicitly records `0.01 rad/s` or
`0.01 m/s`; these values are policy, not backend defaults. Absent dynamics
means zero declared plant loss. Rapier multibodies and MuJoCo integrate viscous
damping implicitly; Rapier impulse-joint fixtures reject nonzero damping rather
than using an unstable explicit approximation.

A `.rne.robot.toml` URDF section may replace only that unrepresentable policy
value with `[[urdf.joint_passive_dynamics]]`, a joint name, and exactly one of
`coulomb_transition_velocity_rad_s` or
`coulomb_transition_velocity_m_s`. The override is content-addressed with the
robot asset, requires a matching joint kind and an existing URDF dynamics
declaration, and does not replace the URDF damping or friction magnitude.

Portable Coulomb loss is the smooth generalized effort
`-magnitude*tanh(velocity/transition_velocity)`, evaluated from the pre-step
joint velocity. It approaches the requested kinetic-friction magnitude but is
zero at rest: RNE does not call this true static friction, stiction, or a
breakaway model. Rapier applies it as equal-and-opposite joint-axis effort;
MuJoCo keeps native `frictionloss` disabled and adds the same result outside the
bounded actuator effort. The process-isolated Gazebo effort adapter exposes the
same explicit arrays and records both passive effort and the total backend
command per physics substep. A nonzero magnitude requires a finite positive
transition velocity. Backends also reject negative, non-finite, or
joint-kind-mismatched coefficients before stepping.

The OpenArm damping-envelope evidence distinguishes a supported-case failure
from an expected failure beyond the declared plant-loss envelope. A report may
be `passed` only when every supported case passes and every out-of-envelope
`expected_boundary_failure` still passes model realization, provenance, and
exact replay checks. An out-of-envelope model/hash/replay failure remains a hard
failure and cannot be relabeled as an observed performance boundary.

The machine-readable values frozen by this policy live in
`release/contracts.toml`. The release gate compares them with the compiled ABI,
transport, asset, replay, physics, determinism, task, accelerator-selection,
accelerator-protocol/scaffold, controller-scaffold, dataset, hardware, and
evidence constants; changing one side alone fails.

The installed compatibility corpus is indexed by
`release/compatibility-fixtures.toml`. Each entry fixes a reader identity,
schema, canonical forward-slash path, and SHA-256 of canonical compact JSON.
The schema-v1 `rne_compatibility_fixture_report` requires every retained
artifact to pass its current typed reader and requires deterministic mutations
of its version field and top-level object to be rejected. Canonical JSON hashing
keeps evidence independent of checkout line endings and indentation. Removing
a retained fixture or changing its meaning requires a documented compatibility
decision; adding another retained artifact changes the registry digest but not
the report shape.

For 1.0 promotion, a retained report is not accepted as an assertion by itself.
`xtask release-readiness` revalidates the registered historical Git commits,
trees, schema declarations, and golden blobs, executes the complete corpus with
the current readers, and requires the supplied report to equal the fresh report
exactly. The audit records the report, registry, and every fixture digest.

The thirty-six-fixture registry additionally freezes the accelerator and
controller scaffold schema-v1 file sets, controller-plugin conformance report
v1, the current sensor-goal TaskSpec and its process-isolated
hardware session, all ten frontend protocol-v1 message families and the
historical `ClientHello` frame, all five dataset-native
payload families, behavior replay v1, scenario replay v4, the renderer-backed
RGB-D capture report, the controller C ABI-v3 64-bit layout, three historical
mobile-manipulator migrations, one exact legacy checkpoint restore, and two
explicit old-scenario required-rerun decisions. The original zero-step schema-v1
case remains retained. Two stronger cases contain 7-tick, sensor-bearing
schema-v1 and schema-v2 snapshots emitted by ancestor revisions `47525b1` and
`2255cbe`. They bind the full source commit/tree, workspace version, scene,
generation step count, source digest, and complete normalized v3 digest at a
`1e-9` floating-point tolerance. The v2 case must preserve a populated depth
frame; both pre-v3 cases must omit grasp-retarget state. Source release checks
require both revisions and exact trees to remain reachable ancestors, while
the extracted bundle verifies the content-addressed data without requiring a
Git checkout. Binary fixtures pair semantic fields with lowercase hex bytes:
acceptance requires exact decode/re-encode identity plus rejection of
truncation and trailing bytes. Frontend validation also rejects corrupt magic,
unknown message kinds, and an incompatible negotiated major version.

The synthesized passing controller-plugin report is compatibility evidence for
the report reader only. It cannot satisfy third-party-plugin readiness: that
gate independently requires external ownership and subject-bound library and
manifest bytes whose hashes, sizes, names, and negotiated identity match the
submitted report.

The retained original `rne.diff_drive.goal.v1` artifact has five flattened
observations. The current sensor-bearing task has nine and therefore uses the
new `rne.diff_drive.sensor_goal.v1` identity instead of silently redefining the
old ID. Its hardware-session reader replays the wire trace and derives both
opening widths from the registered current TaskSpec.

The frontend frame is also retained in a provenance-bound historical decision.
Protocol v1's introducing commit/tree and the first full `ClientHello` golden
commit/tree are checked as reachable ancestors. The golden blob retained from
the original `be53f16` freeze (bound on `main` via squash `9e1ea8c`)
must equal the current blob, and the installed reader repeats the exact frame,
payload, negotiation, and fail-closed mutation checks without Git history.

Four additional same-schema historical decisions bind frontend transport v1,
TaskSpec v1, dataset bundle v1, and Failure Capsule v1 revisions. TaskSpec and
Failure Capsule must deserialize, validate, and serialize to the exact same
semantic JSON. Dataset retention embeds the original manifest and exact 736-byte shard;
the installed reader must reproduce two streams, six records, four samples,
two explicit drops, and the retained headless depth-evaluation digest. A
single-bit shard mutation must fail verification. These are same-schema
retention contracts: no v2 exists to migrate to, so changing their v1 number
would be a new compatibility decision rather than evidence of an old migration.

Installed-rehearsal report schema v2 adds the required `hardware_adapter` check
to the six schema-v1 checks. Schema-v1 reports remain historical evidence but
cannot be relabelled as v2 because they do not prove the installed external
adapter runner, fixed-binding process mock, or bundled TaskSpec. Re-run the
matching release bundle to produce v2 evidence; do not edit an old report.
Installed-rehearsal report schema v3 adds the required
`compatibility_corpus` check and bundled `rne-compatibility` binary. A v1 or v2
report remains historical evidence for the workflows it actually ran and must
not be promoted to v3 without rerunning the matching extracted bundle.
Installed-rehearsal report schema v4 appends the required `python_api` check.
It verifies the installed ABI3 wheel against the bundled strict API manifest
and emits a content-addressed schema-v1 Python API report. Older rehearsal
reports cannot be relabelled as v4 because they do not prove this call shape.

Installed-rehearsal report schema v5 appends the required
`accelerator_protocol` check. It launches the bundled dependency-free mock
through the standalone accelerator conformance binary and requires the complete
nine-exchange lifecycle, timeout boundary, checkpoint restore, and Rust
transcript binding. Older reports cannot be relabelled as v5 because they did
not execute or content-address this process boundary.

Release report schema v2 renames the schema-v1 `flagship_workflows` map to
`installed_workflows`. The entries are the ten generic installed-bundle checks;
they did not prove execution of the indoor mobile-manipulation flagship. The v2
reader accepts the old field spelling for historical inspection, but a schema-v1
report remains historical evidence and cannot qualify as a current release
report without rebuilding and rerunning the bundle.

Installed-rehearsal report schema v6 appends `flagship_proof`. The release
archive now runs the indoor mobile-manipulation TaskSpec through the bundled
Rapier and MuJoCo proof runner, verifies both successful behaviors, the same
deterministic minimized perception failure and first violation, both replays,
browser inspector, and eleven-artifact Failure Capsule. The official MuJoCo
3.9.0 runtime and licenses are archive members; their upstream archive identity
and shipped file digests are retained in a runtime manifest. Older schema-v6
reports that list only `rapier_native` remain valid evidence for the narrower
workflow but do not qualify as the current cross-backend installed proof.

Installed-rehearsal report schema v7 appends `simulator_adapter`. The installed
kit launches the process-isolated reference adapter and requires all ten
fixed-step checks to pass while hashing the TaskSpec, runtime manifest, world,
robot model, adapter configuration, subject, and normalized launch arguments.
Schema-v6 reports remain valid historical eleven-check rehearsals but do not
prove that the external simulator authoring path shipped in the archive.

Installed flagship proof report schema v3 adds a required three-case
recorded/shadow result: 512-sample exact playback, 512-sample Rapier-to-MuJoCo
shadow comparison with its first measured divergence, and a sequence-128
fail-closed disconnect. Every submitted action is suppressed and actuator
writes must remain zero. Its sessions bind the same TaskSpec/controller,
calibration, requirements, and retained compact traces by SHA-256 and replay
semantically through Failure Capsule verification. Schema v2 remains valid for
its original simulation-only installed proof but cannot qualify for the current
recorded/shadow gate.

Installed flagship proof report schema v4 additionally requires a full
extracted-bundle verification report. That report binds the canonical internal
`SHA256SUMS` and `release-report.json` after rejecting missing, extra, modified,
duplicate, escaping, or symlinked members. A fresh maintainer check recomputes
the complete member graph rather than trusting the retained `passed` value.

The installed flagship report remains the timing-free index emitted by that
runner. It fixes the task and outcome identities, binds the exact packaged
producer executable, and binds the TaskSpec,
Rapier/MuJoCo success and failure reports, both failure replays, unit-bearing
cross-backend report, browser inspector, workflow report, and capsule manifest
by byte size and SHA-256. Timing measurements remain a separate hardware-named
artifact. Schema v1 remains evidence for its original artifact set but cannot
qualify as archive-bound external reproduction because it does not identify the
executable that produced it.

Time-to-proof report schema v2 is that separate artifact. It records a bounded
operator-supplied machine label, OS and architecture, elapsed milliseconds from
full bundle verification, the 900,000 ms acceptance target, and content identities for the
bundle verification, installed proof report, and verified capsule manifest. The report is deliberately
excluded from deterministic hashes. CI-generated measurements prove the
packaged measurement path only; independent acceptance still requires an
external user and named reference hardware. Schema v1 remains historical
process-only timing evidence and cannot satisfy the current full installed path.

External flagship reproduction report schema v1 binds one independently owned
public repository revision to the exact clean tagged release archive, source
revision, release report, checksum manifest, packaged producer executable,
installed proof and timing reports,
cross-backend report, and Failure Capsule manifest. Its verifier rejects RNE
repository ownership, CI or placeholder machine labels, target/platform
mismatches, elapsed time above 900,000 ms, missing SI tolerance evidence, and
non-identical first violations. The report is reviewable evidence, not proof of
independence by itself; maintainers still verify ownership and immutable
downloads before acceptance.

The schema-v7 report remains inside the archive as the staged rehearsal. A
fresh extraction emits the separate `rne_archive_install_rehearsal` schema-v2
wrapper. It binds the exact archive digest, extracted release report and
checksum manifest, hardware-named time-to-proof report, and a second schema-v7
result. The wrapper is a distinct
signed subject; an older standalone schema-v6 or schema-v7 report cannot be presented as
archive-bound evidence.

## Replay migration

Replay artifacts are evidence, not mutable project files. Exact replay requires
the recorded engine compatibility version, schema, source assets, fixed clock,
and input digests. When an older artifact is rejected:

1. retain the original artifact unchanged;
2. install the recorded RNE version and verify it there;
3. rerun the original source manifest with the new engine to create a new
   artifact;
4. compare named diagnostics and document any expected outcome change.

There is deliberately no byte-rewriting migration that claims an old run was
produced by a new engine. Declarative scene/robot/run assets may gain a separate
lossless migration command in a future minor release.

The installed historical decision matrix makes this concrete for scenario
replay v2 and v3. Both are real 300-step artifacts emitted by their registered
ancestor serializers. V2 lacks input digests and engine identity; both versions
lack the canonical actor/action/ownership/result-digest evidence required by
v4. The current reader must return `UnsupportedVersion` with expected/actual
schema values, and merely changing their `schema_version` to 4 must still fail.
The supported operation is to preserve the old bytes, verify with the old
engine if needed, then rerun the source manifest with the current engine.

## Python API

The wheel uses `abi3-py39`. Python class, method, task, and keyword names follow
the same documented 0.x compatibility rules as public Rust APIs. The strict
`release/python-api-v1.json` contract freezes all public module exports,
constants, class constructors, methods, raw text signatures, and properties.
Source Python CI and installed release rehearsal compare the live extension
module exactly, reject unknown fixture fields and noncanonical ordering, and
emit `rne_python_api_report` schema v1. Pickled Python objects are not a stable
artifact format; use versioned RNE JSON/replay/checkpoint formats.

## Determinism compatibility

Stable hashes prove repetition under one declared engine/version/backend
contract. They do not promise identical floating-point bits across unlike
physics backends. A release that intentionally changes a deterministic result
must update its golden evidence and explain the semantic reason in the
changelog. Timing values and filesystem paths never participate in stable
simulation digests.

## Security and support

Malformed external input is supported only to the point of safe rejection.
Security reports should use GitHub's private vulnerability reporting for the
repository. P0/P1 release blockers are tracked in `release/blockers.toml`; a
release rehearsal fails while either severity is open.

The current 0.x support status and the explicit commitment required before a
1.0 promotion are defined in [the support policy](SUPPORT.md). The committed
1.0 readiness tracker must remain empty rather than imply a maintainer, period,
or published policy that has not been authorized.

### 0.4.0 Rust API baseline retarget (2026-09-26)

Release `0.4.0` retargets the immutable Rust API baseline to main commit
`aa4aa7b46bcb3486042b346be6dfdd14b7cbcf6a`, absorbing breaking changes merged
after the `0.3.0` freeze rather than reverting them. It also folds
`release/rust-api-additions-v1.toml` back into `release/rust-api-baseline.toml`,
which again covers all 36 publishable packages; see
[ADR 035](adr/035-rust-api-baseline-retarget-0-4-0.md).

The SemVer gate had been failing since about PR #290 and was red on every pull
request merged after it. Because the gate was already red, each further break
landed without a distinguishable signal. 94 breaking changes accumulated across
17 crates. They are listed in full below so that a 0.3 caller can find what it
depends on.

**Removed from the public surface (80).** 39 of these still exist as
`pub(crate)` and 41 were deleted. Both are breaking for an external caller.

*Methods and associated functions (59):*

  `ActuatorCommandBuffer::discard_stale`, `ActuatorCommandBuffer::with_max_age`, `AllowedCollisionMatrix::is_allowed`,
  `AppBuilder::schedule_mut`, `AppBuilder::with_fixed_delta`, `ArtifactRef::from_path`,
  `AssetRevision::from_paths`, `AssetRevision::has_changed`, `BodyMotion::track_index`,
  `BodyMotion::track_names`, `CameraDistortion::is_identity`, `CameraSpec::effective_band_count`,
  `CollisionPrimitive::from_shape`, `CollisionWorld::add_object`, `CollisionWorld::voxel_grids`,
  `ControllerCommand::for_joint`, `ControllerScheduler::controller_ids`, `DatasetBundleWriter::write_record`,
  `DifferentialDrive::wheel_speeds`, `DriveKind::zero_actuation`, `ElevationMap::world_to_cell`,
  `ImuAxisErrors::apply_scale_misalignment`, `Jacobian::rows_slice`, `KeyedRandom::sample_u64`,
  `KinematicModel::forward_kinematics_with_base`, `LaserScan2d::angle_at`, `LidarAtmosphere::extinction_per_m`,
  `LidarMaterial::with_retroreflective_gain`, `LidarSpec::channel_elevation_rad`, `LidarSpec::column_time_s`,
  `LidarSpec::effective_channel_count`, `MecanumDrive::wheel_speeds`, `MobileBase::applied_command`,
  `MobileBase::is_disabled`, `NavGoal::with_yaw`, `Path2d::position_at`,
  `PlanningPipeline::add_adapter`, `PlanningPipeline::planner_name`, `PlanningScene::add_chain_group`,
  `PlanningScene::collision_world_mut`, `PlanningScene::register_solver`, `ReplayRandomSnapshot::push_rng_state`,
  `RneApp::clock_mut`, `RobotState::set_positions`, `SelfCollisionChecker::allowed_collision_matrix`,
  `SelfCollisionChecker::from_robot_with_allowed_collision_matrix`, `SimClock::is_paused`, `SimulationLog::record_imu`,
  `SimulationLog::record_wheel_encoder`, `SimulationLog::set_header`, `Slam2d::into_grid`,
  `TiledOccupancyGrid::occupied_world_cells`, `TiledOccupancyGrid::probability_at`, `TiledOccupancyGrid::tile_size_cells`,
  `TrafficCoordinator::claim_count`, `TransportFrame::encoded_len`, `VoxelLayer::to_occupancy`,
  `VoxelLayer::voxel_centers`, `WorldRandom::main_stream_mut`.

*Module-level constants (13):*

  `CELL_UNKNOWN`, `CONTACT_EPSILON_M`, `DATASET_MAX_MANIFEST_BYTES`,
  `DATASET_MAX_STREAMS`, `DEFAULT_FREE_PROBABILITY`, `FLOATING_BASE_TRANSLATION_LIMIT_M`,
  `LOG_ODDS_SCALE`, `MAX_ALLAN_FACTORS`, `SUMO_IMPORT_VERSION`,
  `TRANSPORT_MAGIC`, `TRANSPORT_MAX_REJECT_MESSAGE_BYTES`, `URDF_COULOMB_TRANSITION_VELOCITY_M_S`,
  `URDF_COULOMB_TRANSITION_VELOCITY_RAD_S`.

*Free functions (8):*

  `rne_assets::spawn::spawn_diff_drive_from_asset`, `rne_assets::spawn::spawn_ground_plane`, `rne_physics::hash::entity_translation`,
  `rne_plateau::import_citygml_str`, `rne_urdf_import::geometry::collider_from_link`, `rne_urdf_import::geometry::cylinder_collider_rotation`,
  `rne_urdf_import::geometry::mesh_aabb`, `rne_urdf_import::geometry::mesh_aabb_collider`.

**Struct-literal construction broken by a new `pub` field (10).**
These structs can no longer be built with an exhaustive struct literal; add the
new field or construct from `Default`.

  `KinematicTrafficConfig.car_following`, `LongitudinalMobilityPlantSpec.longitudinal_load_transfer`, `LongitudinalMobilityPlantState.previous_chassis_acceleration_m_s2`,
  `UrdfArticulationConfig.weld_fixed_children`, `UrdfRobotAsset.weld_fixed_children`, `VehicleDynamics.cornering_stiffness_load_sensitivity`,
  `VehicleDynamics.four_wheel`, `VehicleDynamics.lateral_load_transfer`, `VehicleDynamics.wheel_saturated`,
  `VehicleDynamics.wheel_slip_rad`.

**`Copy` no longer derived (3).**
`ColliderShape` gained `HeightField`, `TriMesh`, `ConvexHull` and `Compound`,
which carry owned geometry, so it and the two types embedding it are move-only.
Call sites that relied on implicit copies need `clone()` or a borrow.

  `Collider`, `ColliderShape`, `DeformableCollider`.

**Associated const hidden (1).** `FrameId::WORLD` is now `#[doc(hidden)]` and
is no longer part of the documented surface.

### New package API registration (2026-09-22)

`rne_collision_bake` and `rne_usd` received first immutable API baselines in
`release/rust-api-additions-v1.toml`, pinned to their introducing main commit,
leaving the original registry and all existing package baselines unchanged; see
[ADR 033](adr/033-additive-package-api-baselines.md). That registry was removed
in 0.4.0: both packages exist at the 0.4.0 baseline, so the single registry
covers them and ships in native bundles.

After integrating the normalized Rapier quaternion conversion, the physics
conformance golden was regenerated from the CI runtime report at `7718c10`.
Only four snapshot hashes and one articulation error measurement (about
9.3e-8 m, still within its original tolerance) changed; no tolerance, case,
expected physical value or pass/fail gate was changed.
