# Neural Skin Studio 0.2 plan

**Proposed work.** The commands, formats and acceptance targets below describe future changes. The [roadmap](Roadmap.md) and [engine guide](Engine.md) describe the starting point. Keep the native macOS 27 SwiftUI app and `neural-skin` on one offline StudioKit implementation. Resolve each prerequisite before starting its dependent feature. P0 covers the core workflow, followed by P1 integration and any P2 calibration.

## Deform skin under external contact

The [current reference](Engine.md) uses a tetrahedral lattice and one driven hinge. `Contact.swift` treats self-contact, `Paint.swift` edits material stiffness and `Dynamics.swift` fits a recurrent approximation of coefficient lag. Begin with the procedural arm. Additional limbs and torso regions require representative rigs before reporting results for them. Keep training and response fitting local on Apple silicon.

### 0.2-P0-1 · External contact reference

**Source progress.** The first [external contact experiment](Engine.md#external-contact) supports all four collider types in the reference solver. The block force comparison exceeds the proposed error bound. Force calibration, persistent per-pose caches and the later runtime work remain open.

Extend the energy and solver in `Lattice.swift` with per-pose world-space spheres, capsules, boxes and host-supplied signed distance grids. Evaluate a frictionless, one-sided surface penalty of `½ k max(0, ε − d)²` for signed distance d. Check its gradient by finite differences. If a barrier is needed to bound penetration, identify the variant and parameters in every comparison. Store each case as `contacts/<n>.json` and derived solved displacements as `solve.<i>.contact.<n>.d.f32`.

- Press a rigid sphere into a flat block with 1 cm cells, half the current default spacing. For depth δ below 0.1 times radius R, plot force against the Hertz reference `4 E √R δ^1.5 / (3 (1 − ν²))`. Target at most 15% relative error for positive depths, and no surface vertex more than 1 mm inside a collider.
- Test opposite capsules against the arm, reject a buried collider by name and require a collider-free solve to reproduce the existing output exactly.

### 0.2-P0-2 · Real-time dents

**Source progress.** The [single-hinge experiment](Engine.md#precomputed-dents) supports precomputation, live preview, v3 export, C99 and Metal application. On the demo arm, sphere footprints bring directly contacted p95 below 3 mm in three 100-pose comparisons. The point-only method exceeds the target there. Force calibration, larger deformations and accuracy on other rigs and shapes remain open.

After the contact reference passes, extend the material workspace with a separate mask for dentable regions. Suggest upper arms, forearms, thighs, calves and torso sides where the rig supports them. Sample handles by Poisson disk at 3 cm spacing, optionally 2 cm for detailed assets. Exclude the nearest 5 cm around joints. Linearise at rest, solve a unit normal load at each handle and discard displacements below 1% of its peak.

Inverse-skin each incoming contact at the nearest surface vertex. Map its position, normal and required depth to a valid handle. Merge duplicates, count rejected contacts and solve the capacitance system for up to eight active handles. Add the weighted sparse responses alongside the corrective basis before skinning. Share vectors between Swift, `nskin_contacts_apply` in `Runtime/nskin_runtime.h` and a sparse pass in `Runtime/nskin_apply.metal`.

Specify `NSKIN_FORMAT.md` before adding an optional `contact` section. NSKN v1 is static and v2 already carries GRU data. Reserve v3 for a directory supporting both temporal and contact data. Include handle rest positions, normals, UInt32 offsets and vertex indices, Float32 displacement triples and the handle response matrix. Legacy models should report that contact responses are absent and continue to play.

- Compare 100 seeded poses with one to four contacts up to 2 cm deep against P0-1. Report mean and p95 surface distance, split by depth and joint distance. Target p95 below 3 mm. Publish the range where linearisation fails.
- Require exact zero-contact output, CPU agreement within 0.00001 m and GPU agreement within 0.0001 m. Check a two-handle case by hand, coincident handles and excluded contacts. Report added bytes per handle and microseconds per eight-contact frame on CPU and GPU.

### 0.2-P1-1 · Release dynamics and reaction forces

Build a time-integrated reference with mass and damping before fitting release curves. The existing GRU predicts coefficient lag and cannot supply reference forces. Fit one damped second-order mode per handle. Store frequency and damping in the contact section. Extend the contact API to return reaction forces from the solve, with an explicit mapping from merged handles back to input contacts.

Document in `CONTACT_INTERFACE.md` how a host detects collisions, applies forces one frame later and monitors energy growth under stiff settings. Limit this version to normal loads. For a 1 cm sudden release require rebound period within 20% of the integrated reference, decay below 0.5 mm within 1.2× its time and forces within 20% of the reference. Repeat while the joint moves. Reject settings that grow energy during a ten-minute simulated hold.

## Shared suite work

Define the three contracts first in a proposed `studio-suite` package with a C99 header, Swift utilities and conformance vectors. Pin each imported file by version and SHA-256. Test the vendored vectors here so this project can build independently. The work below is part of this tool’s 0.2 scope.

### 0.2-S1 · Local live link

Send `nskinmodel` for a validated `.nskinmodel` as presentation data. Add **Send to Game**, a channel picker, the last acknowledgement and optional send-on-save with a 500 ms debounce. Expose `neural-skin link send <asset> --channel <name>`. Use a watched `StudioLink/<channel>` folder in per-user Application Support, with no network or socket. Aim for a visible change within one second.

Specify `STUDIOLINK.md`. Flush and atomically rename the staged asset before publishing its ticket the same way. Use sorted JSON `studiolink.ticket` schema 1 with sender identity, monotonically increasing 64-bit `seq`, tool and version, `assetKind`, stable `assetId`, relative path, byte count, CRC32, format version and authority. Retain at most 32 tickets per asset, removing only sender-owned data. The single-threaded `studiolink.h` receiver has no global state and exposes `sl_open`, `sl_poll` and `sl_ack`. The host validates the asset, chooses a frame boundary and returns applied or rejected with a reason. Only the authoritative host may accept simulation changes.

Test 1,000 tickets across two senders in per-sender order and 1,000 interrupted writes with zero incomplete published assets. Require rejection acknowledgements for CRC and version errors, bounded offline retention and no allocations after warm-up. Measure rename-to-poll latency at 60 Hz against a 100 ms target and report idle polling cost.

### 0.2-S2 · Benchmark history

**Shared benchmark preview.** The [local benchmark guide](Benchmarks.md) lists the implemented metrics and the remaining noise limitations. Each CLI can generate a combined offline board. Additional metrics and long-duration gates remain proposed.

Add `neural-skin bench [--gate cpu|gpu|long] [--out file]`. Record per-region volume, elastic energy, surface errors and latency from the existing evaluation, model bytes, contact depth, force, rebound, bytes per handle and CPU and GPU cost. Document stable metric IDs in the README. Append one `studio.bench` schema 1 JSON record per metric to ignored `.bench/history.jsonl` with tool version, commit or `unknown`, dirty flag, UTC date, machine model, chip, memory, OS, gate, metric, value, unit, better direction, item, threshold and seed.

The proposed `studio-bench` command emits deterministic Markdown and standalone HTML with inline SVG trends, latest values, bounds and status. Separate machines and gates. Use the previous five clean runs per metric, median baseline and noise equal to 1.4826 times median absolute deviation with a floor of 1% of the baseline magnitude. Flag a worsening beyond three noise units, any threshold breach or any exact hash change. Show insufficient history explicitly. Let `--fail-on-regression` return a failing status.

Check every injected shift of at least four noise units on seeded histories. Target fewer than 1% false alarms across 100 noise-only series of 50 runs. Report misses and false alarms before adopting the rule. Test machine isolation, a single changed hash, absent metrics and renames via an alias map and byte-identical board regeneration.

### 0.2-S3 · Project envelope and persistent undo

The current `.nskinproject` is a flat JSON file. Keep its extension and embedded inputs. On first upgraded save, explain the change once and retain the original. Propose `version` 2 with an inline `suite` block and a project-specific companion directory for history and derived files. Define copy, rename and recovery behaviour before enabling migration. Keep export files independent of this directory.

Specify `STUDIO_PROJECT.md` with `studio.project` schema 1, project UUID, tool, tool format version, creating version and references by kind, role, relative path and SHA-256 of the file or folder manifest. Use CryptoKit for hashes. Identify stale references and offer explicit relinking.

Journal rig import, lattice rebuild, material painting, collider edits, region masking and training. Link motion sources by hash. Retain `TrainingHistory.swift` runs and omit regenerable solver caches from the journal. Store sequence, operation, parameters and before/after hashes in `history/journal.jsonl`, deduplicated bytes in `history/objects/<sha256>` and position in `history/head.json`. Integrate the window’s UndoManager and `neural-skin history list|undo|redo|verify`. Verify by replaying from the oldest retained step. Editing after undo discards redo. Prune oldest images first at a default 2 GB budget. Undo changes pointers only for training runs and never removes datasets or exports.

Run 1,000 sequences of 50 edits covering at least five real operation kinds. Require byte-exact initial and final states after undo and redo across relaunch. Warn and ignore a torn final line, detect altered content and retain exact replay within the pruned range.

## Migration and release evidence

Write format specifications before changing writers. Generate small golden fixtures with the existing project and asset writers. Load them in new readers, check equivalent results with optional sections absent and reject malformed lengths and unsupported versions. `Project.read` in [Types.swift](../Sources/Kit/Types.swift) currently requires `version == 1`. Document the old reader’s rejection of a v2 project in a migration test. Provide and reopen a v1-compatible copy for representable content. Warn before omitting unsupported features.

Run the [release checks](Release.md), app and CLI fixtures, portable runtime tests and applicable hardware gates. Publish measured comparisons including failed targets, skipped gates and exact blockers. Keep the simpler reference as default when an approximation loses. List the pinned suite revision and observed feature status alongside the benchmark results. For comparisons needing an empirical limit, measure first and then allow 20% deterioration in the relevant direction. Keep hardware observations specific to the machine tested.
