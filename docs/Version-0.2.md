# Neural Skin Studio 0.2 plan

**Proposed work.** The commands, formats and acceptance targets below describe future changes. The [roadmap](Roadmap.md) and [engine guide](Engine.md) describe the starting point. Keep the native macOS 27 SwiftUI app and `neural-skin` on one offline StudioKit implementation. Resolve each prerequisite before starting its dependent feature. P0 covers the core workflow, followed by P1 integration and any P2 calibration.

## Deform skin under external contact

The [current reference](Engine.md) uses a tetrahedral lattice and one driven hinge. `Contact.swift` treats self-contact, `Paint.swift` edits material stiffness and `Dynamics.swift` fits a recurrent approximation of coefficient lag. Begin with the procedural arm. Additional limbs and torso regions require representative rigs before reporting results for them. Keep training and response fitting local on Apple silicon.

### 0.2-P0-1 · External contact reference

**Source progress.** The [external contact experiment](Engine.md#external-contact) supports all four collider types. The uniform 10 mm tetrahedral block misses the proposed force limit. The [quadratic block diagnostic](Engine.md#force-accuracy-with-10-mm-bricks) still misses the 1 mm press on the smaller block at 0.625 mm sampling. The [local cubic study](Engine.md#local-cubic-contact-study) keeps 10 mm cells and adds displacement nodes near the probe. It met all three limits at 1, 2 and 3 mm on both blocks at all four surface densities. At eight splits it still missed the 0.25 mm press on both blocks and the 3.9 mm press on the smaller one. Select **Solve → Sphere Indentation…** to compare the methods. The `contact-cache` command [stores each case and its solved displacements per pose](Engine.md#stored-reference-solves) and reuses them on later runs. Physical calibration of character forces remains open.

Extend the energy and solver in `Lattice.swift` with per-pose world-space spheres, capsules, boxes and host-supplied signed distance grids. Evaluate a frictionless, one-sided surface penalty of `½ k max(0, ε − d)²` for signed distance d. Check its gradient by finite differences. If a barrier is needed to bound penetration, identify the variant and parameters in every comparison. Store each case as `contacts/<n>.json` and derived solved displacements as `solve.<i>.contact.<n>.d.f32`.

- Press a rigid sphere into a flat block with 1 cm cells, half the current default spacing. For depth δ below 0.1 times radius R, plot force against the Hertz reference `4 E √R δ^1.5 / (3 (1 − ν²))`. Target at most 15% relative error for positive depths, and no surface vertex more than 1 mm inside a collider.
- Test opposite capsules against the arm, reject a buried collider by name and require a collider-free solve to reproduce the existing output exactly.

### 0.2-P0-2 · Real-time dents

**Fold warning.** The posed path flags probes spanning both sides of the joint beyond the 20 mm cap. The [operator-controlled comparison](FoldStudy.md) improved 4 of 16 affected groups and worsened 12. It stays off by default. The loaded-contact target remains open.

**Posed contacts.** An opt-in [posed patch and NSKP v2 host](PosedStudy.md) use 17 unloaded lattice states from the guarded training sweep. On the two earlier seeds the number of unfiltered 11–20 mm groups with loaded-contact p95 below 3 mm rose from 6 to 12 of 20. See the separate holdouts, joint-distance splits and lower bounds from the 20 mm cap. The accuracy criterion remains open.

**Local refinement.** Preview and the CLI now offer an optional [elastic solve around the footprint](Engine.md#local-elastic-dents). The [portable C99 implementation](Engine.md#portable-elastic-contact-playback) uses a companion file and the existing skin model. The paired study compares dent distance and the change in enclosed volume, with separate figures for all poses and the comparable subset. Deep capsule contacts and contacts that cover another part of a folded limb remain difficult.

**Source progress.** The [single-hinge experiment](Engine.md#precomputed-dents) supports precomputation, live preview, v3 export, C99 and Metal application. On the demo arm, sphere footprints bring directly contacted p95 below 3 mm in three 100-pose comparisons. The point-only method exceeds the target there. A [study on three more synthetic limbs, capsule probes and presses up to 30 mm](Engine.md#other-limbs-capsule-probes-and-deeper-presses) found that the 3 mm target does not hold everywhere. It also found that the relaxation reference leaves more than 1 mm of penetration in most presses deeper than 10 mm. An opt-in [converged contact reference](Engine.md#converged-contact-reference) now removes that penetration, and capsules have the same footprint refinement as spheres. Against the converged reference the dent is within 3 mm up to 10 mm of depth and misses from 11 mm on, on every fixture, for poses where the comparison is clean. Requests beyond the 20 mm cap miss everywhere. [Guarded training](Engine.md#guarded-training) now addresses under-relaxation at strong flexion for the four tested collider-free rigs. Force calibration, accuracy at 11–20 mm, box and grid footprints, presses beyond 20 mm and imported rigs remain open.

After the contact reference passes, extend the material workspace with a separate mask for dentable regions. Suggest upper arms, forearms, thighs, calves and torso sides where the rig supports them. Sample handles by Poisson disk at 3 cm spacing, optionally 2 cm for detailed assets. Exclude the nearest 5 cm around joints. Linearise at rest, solve a unit normal load at each handle and discard displacements below 1% of its peak.

Inverse-skin each incoming contact at the nearest surface vertex. Map its position, normal and required depth to a valid handle. Merge duplicates, count rejected contacts and solve the capacitance system for up to eight active handles. Add the weighted sparse responses alongside the corrective basis before skinning. Share vectors between Swift, `nskin_contacts_apply` in `Runtime/nskin_runtime.h` and a sparse pass in `Runtime/nskin_apply.metal`.

Specify `NSKIN_FORMAT.md` before adding an optional `contact` section. NSKN v1 is static and v2 already carries GRU data. Reserve v3 for a directory supporting both temporal and contact data. Include handle rest positions, normals, UInt32 offsets and vertex indices, Float32 displacement triples and the handle response matrix. Legacy models should report that contact responses are absent and continue to play.

- Compare 100 seeded poses with one to four contacts up to 2 cm deep against P0-1. Report mean and p95 surface distance, split by depth and joint distance. Target p95 below 3 mm. Publish the range where linearisation fails.
- Require exact zero-contact output, CPU agreement within 0.00001 m and GPU agreement within 0.0001 m. Check a two-handle case by hand, coincident handles and excluded contacts. Report added bytes per handle and microseconds per eight-contact frame on CPU and GPU.

### 0.2-P1-1 · Release dynamics and reaction forces

**Source preview.** The [optional v4 contact data](CONTACT_INTERFACE.md#point-loads-and-host-coupling) stores compliance and fitted release modes. All 77 isolated loads and 106 paired loads on the sample arm met the proposed 20% force limit at 10 mm against a nonlinear constrained reference. A ten-minute lagged hold passed for one damped host. A compression barrier and continuation kept the reference cells upright through 20 mm. All 77 isolated point loads met the force limit at each tested depth. All 77 stored modes met both timing limits, at some cost in waveform accuracy. Physical calibration and moving-boundary dynamics remain open.

The [off-handle and host study](CONTACT_INTERFACE.md#fixed-site-measurements-on-the-example-arm) found that nearest-handle loads met the 20% bound for only 535 of 1,386 comparisons. Optional fixed-site profiles passed all 1,386 on the same rig. The C99 host reproduces two undamped failures and adds a linearly implicit normal step with delayed stiffness. The corrected single-contact checks passed with and without rotational leverage. A second C99 header adds a [stateless step for up to eight contacts](CONTACT_INTERFACE.md#several-contacts-sliding-sites-and-turning-normals) on one or several rigid bodies, with a site stiffness that has no step between handles. Two bodies on neighbouring handles, a hinged body on two feet and a point circling the forearm about 540 times each passed their 600-second checks at 60 and 240 Hz. The blended load between handles is no more accurate than the nearest handle, at 515 of 1,386 comparisons within 20%. Friction, tangential forces, contact between two host bodies and free three-dimensional rotation are still open.

Build a time-integrated reference with mass and damping before fitting release curves. The existing GRU predicts coefficient lag and cannot supply reference forces. Fit one damped second-order mode per handle. Store frequency and damping in the contact section. Extend the contact API to return reaction forces from the solve, with an explicit mapping from merged handles back to input contacts.

Document in `CONTACT_INTERFACE.md` how a host detects collisions, applies forces one frame later and monitors energy growth under stiff settings. Limit this version to normal loads. For a 1 cm sudden release require rebound period within 20% of the integrated reference, decay below 0.5 mm within 1.2× its time and forces within 20% of the reference. Repeat while the joint moves. Reject settings that grow energy during a ten-minute simulated hold.

## Shared suite work

Transport, benchmark and history code comes from the local `studio-suite` project. This tool includes its own copies and builds independently.

### 0.2-S1 · Local live link

**Available in the source preview.** [Studio Link 1.0](STUDIOLINK.md) supports `.nskinmodel` skin models. Use the toolbar, the 500 ms send-on-save option or `neural-skin link send`. [Pinned files](../script/studio-link-1.0.sha256) cover the Swift sender, editor integration, C99 receiver and checks. Check the host skeleton and bind pose before replacing a model.

The shared test host saw 1,000 ordered tickets from two senders. A separate test exercised 1,000 process exits at 28 points in publication, including incomplete temporary writes. No committed payload was missing or had an incorrect CRC. The 60 Hz polling test measured about 9 ms median and 20 ms maximum from the start of the marker rename to a returned ticket on this Mac. This excludes export and any subsequent host work. No allocator callbacks or direct header allocations were detected after opening. System library internals were outside the measurement.

### 0.2-S2 · Benchmark history

**Shared benchmark preview.** The [local benchmark guide](Benchmarks.md) lists the implemented metrics and the remaining noise limitations. Each CLI can generate a combined offline board. Additional metrics and long-duration gates remain proposed.

Add `neural-skin bench [--gate cpu|gpu|long] [--out file]`. Record per-region volume, elastic energy, surface errors and latency from the existing evaluation, model bytes, contact depth, force, rebound, bytes per handle and CPU and GPU cost. Document stable metric IDs in the README. Append one `studio.bench` schema 1 JSON record per metric to ignored `.bench/history.jsonl` with tool version, commit or `unknown`, dirty flag, UTC date, machine model, chip, memory, OS, gate, metric, value, unit, better direction, item, threshold and seed.

The standalone `studio-bench` command emits deterministic Markdown and standalone HTML with inline SVG trends, latest values, bounds and status. Separate machines and gates. Use the previous five clean runs per metric, median baseline and noise equal to 1.4826 times median absolute deviation with a floor of 1% of the baseline magnitude. Flag a worsening beyond three noise units, any threshold breach or any exact hash change. Show insufficient history explicitly. Let `--fail-on-regression` return a failing status.

Check every injected shift of at least four noise units on seeded histories. Target fewer than 1% false alarms across 100 noise-only series of 50 runs. Report misses and false alarms before adopting the rule. Test machine isolation, a single changed hash, absent metrics and renames via an alias map and byte-identical board regeneration.

### 0.2-S3 · Project history

**Available in the source preview.** The [portable project format](STUDIO_PROJECT.md) stores an optional versioned history block in each `.nskinproject` document. The window’s undo manager and `neural-skin history` operate on the same saved cursor. The first edit offers to keep history. File links use relative paths and SHA-256 checks. Editing after undo discards the redo branch.

Try a contact change, a different lattice or a dent setting. Solver caches and training outputs stay outside the document.

The local history covers edits that change the document. A separate CLI export or training run is independent. Record an external model or dataset explicitly with a file or manifest reference. Updating a reference is an undoable action. The linked asset stays intact.

## Migration and release evidence

The history schema has its own version. Existing readers still see their usual fields and tool format version. Test each reader against the included plain sample and an upgraded copy. Older writers can drop unknown fields on save. To keep the original project, use `history extract --original` with a fresh output path. For an inspection folder, use `history unpack`.

Run `./script/test_history.sh` for CLI checks or pass both the new and old executable paths to compare readers. Run `STUDIO_HISTORY_LONG=1 swift test -c release --filter projectHistoryReplay` for 1,000 sequences of 50 edits. Each sequence checks intermediate payloads through undo, redo and reopening. The short suite checks corruption, partial journal recovery, pruning and unchanged source files after failed edits. The shared sources and tests are pinned in `script/studio-project-1.0.sha256`.

Run the [release checks](Release.md), app and CLI fixtures, portable runtime tests and applicable hardware gates. Publish measured comparisons including failed targets, skipped gates and exact blockers. Keep the simpler reference as default when an approximation loses. List the pinned suite revision and observed feature status alongside the benchmark results. For comparisons needing an empirical limit, measure first and then allow 20% deterioration in the relevant direction. Keep hardware observations specific to the machine tested.
