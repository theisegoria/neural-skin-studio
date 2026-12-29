# Dent release after lift-off

This opt-in experiment animates an existing dent after a contact ends. The host supplies collision geometry and the lift-off time. A free release produces only a rest-space displacement for visual skinning. To estimate the normal load **during contact**, use the separate [point-load API](#point-loads-and-host-coupling) with a v4 model. The normalised response amplitudes are measured in metres and cannot be used as forces.

The usual preview, `dent` command, static training and v1–3 exports retain their existing behaviour. The `dent-release` diagnostic writes fit parameters into its report. Only `train --reactions` stores them in the model.

## In the editor

Open `Examples/Sample.nskinproject`, select **Preview** (⌘5) and choose **Dent Release…** in the inspector. The sheet simulates a single press on a snapshot of the current rig. It ignores scene colliders. Changes to handle, depth and drag stay in the sheet and leave the document and its undo history untouched. Use **Done** or Escape to dismiss it.

The blue surface and solid line show the lattice simulation. The coral surface and dashed line show the fitted response. The yellow marker follows the selected vertex. Play at 40× slower speed with Space, or scrub the first 60 ms to inspect rebound. Each surface uses up to 320 nearby triangles. Timing and peak error use the full 500 ms run. Negative indentation means the surface has rebounded past rest.

Try handle **0**, **10 mm** depth and **120 s⁻¹** drag. The 93.85 Hz fit predicts a 10.95 ms period against 11.83 ms in the simulation. It settles in 18.75 ms against 18.33 ms. Peak discrepancy is 3.69 mm. **Fit details** explains the calibration window and shows the smallest tetrahedral volume ratio and residual of the separate held-load solve. Run `SKIN_RELEASE_PREVIEW_FULL=1 swift test -c release -j 3 --filter dentReleasePreview` to check the full sample, both sets of mesh frames and unchanged project data without opening a window.

## Run the comparison

Use a fresh output directory for each test.

```sh
swift build -c release -j 3 --product neural-skin
cli=.build/release/neural-skin
mkdir -p build
"$cli" train Examples/Sample.nskinproject --out build/Arm.nskinmodel --dents
"$cli" dent-release Examples/Sample.nskinproject --out build/Release --handle 0 --depth-mm 10
"$cli" dent-release Examples/Sample.nskinproject --out build/Moving --handle 0 --moving
"$cli" dent-release Examples/Sample.nskinproject --out build/Refined --handle 0 --refine
xcrun clang++ -std=c++17 -O2 Runtime/check_release.cpp -o build/check-release
build/check-release build/Arm.nskinmodel build/Moving
```

`train` keeps a model that already exists. Add `--force` to run it again.

The test uses a single synthetic normal press, independent of any scene colliders. The CLI selects the first handle with moving-joint weight above 0.9, falling back to handle zero. Select a zero-based index with `--handle`. The depth range is 1–20 mm and the default is 10 mm. Mass-proportional drag defaults to 120 s⁻¹. Use `--drag` to select 10–2,000 s⁻¹. Unsupported modes and excessive workloads fail explicitly.

- `report.json` records fitted frequency and damping, the selected vertex, timing, error and the initial one-mode estimate.
- `trace.csv` contains 1,201 samples at 2,400 Hz over half a second. Time is in seconds, angle in radians, gain dimensionless and velocity the derivative of gain in s⁻¹. Positive normal displacement is inward. Negative displacement is rebound.
- `posed.f32` contains the analytic, skinned output in frame-major order. Each vertex uses three consecutive little-endian Float32 values in metres, following the model's vertex order. The report supplies the frame count and sample rate. The output runs at 600 Hz or 2,400 Hz for fitted frequencies of at least 250 Hz. The diagnostic rejects frequencies at or above 1,000 Hz and frame buffers larger than 128 MiB.

## Apply in a host

1. While contact is active, use the ordinary point or [sphere or capsule footprint](Engine.md#sphere-and-capsule-footprints) solver. Capture its final rest-space XYZ displacement before the contact is removed.
2. At lift-off, start a local clock at zero with zero initial velocity. Keep the captured buffer unchanged. Use the selected handle's `frequencyHz` and `dampingRatio` from the report. Refit after changing the rig, material, attachment or grid.
3. At each pose, evaluate the closed form at absolute elapsed time. Multiply the captured shape by the resulting gain. Apply the rest-space displacement before the current joint transform. Cancel the release on renewed contact, rig replacement or a discontinuous time jump. The caller owns all state.
4. Keep separate modes and buffer ownership for separately released loads. A single captured combined footprint can be scaled together, but this survey covers one point handle at a time. The code does not split coupled amplitudes or preserve contact velocities.

The Swift entry point is `DentRelease(frequencyHz:dampingRatio:)` followed by `displacement(_:at:)` or `sample(at:)`. The C++17 helper needs only [nskin_release.hpp](../Runtime/nskin_release.hpp) and [nskin_runtime.h](../Runtime/nskin_runtime.h).

```cpp
#include "nskin_release.hpp"

// captured, scratch and xyz are distinct arrays of 3 * model.count floats.
bool draw_release(const nskin_model& model, float angle, const float* coefficients,
                  double hz, double ratio, double seconds, const float* captured,
                  float* scratch, float* xyz) {
    return nskin::release_displacement(model, hz, ratio, seconds,
                                       captured, scratch, 3u * model.count)
        && nskin_apply_dented(&model, angle, coefficients, scratch, xyz);
}
```

The host may instead use the existing Metal dent-addition pass with the prepared buffer. The release calculation itself runs on the CPU. Swift and C++ both handle underdamping, critical damping and overdamping. They require 0.25–2,000 Hz, a damping ratio of 0.001–8 and elapsed time of 0–3,600 seconds. Sampling a 96 Hz motion at 60 Hz can alias even though the closed form is stable. Use adequate temporal sampling or a filtered presentation.

## Identification and reference

The initial nodal shape is the existing linear unit-load response scaled to the requested surface depth. Release starts with no contact load. The reference integrates all nodal velocities and displacements with the nonlinear Neo-Hookean stress, the rest-space attachment and lumped nodal mass. Density is an **assumption** of 1,000 kg/m³. With step size Δt and drag γ, divide the velocity after the elastic update by 1 + γΔt, then advance displacement with the new velocity. The time step depends on cell size and the elastic wave speed. The solver rejects nonfinite energy and sampled energy above 105% of the initial energy. This guard does not prove numerical convergence.

The initial projected mode uses the Rayleigh quotient of the linear stiffness and mass for the held shape. A separate 3 mm release supplies 50 ms of calibration data. Frequency and damping are searched in log coordinates. The objective adds three dimensionless quantities.

- Normalised squared error, summed over time and divided by the sum of squared reference samples.
- Four times squared relative period error when two downward zero crossings were observed.
- Eight times the mean squared relative overrun in the last excursion time across 1% through 20% of the starting amplitude, in increments of one percentage point. Only observed levels with a subsequent sample contribute. This penalises lingering motion that a waveform-only loss discounts.

The reported 10 mm validation uses a separate nonlinear trajectory. A 3 mm comparison reuses the calibration amplitude. The fit and reference share the same arm, attachment, material and initial spatial response.

The analytic mode solves q″ + 2ζωq′ + ω²q = 0 with q(0) = 1 and q′(0) = 0. Rebound period is the gap between the first two downward zero crossings with linear interpolation. Settling time is the first sample after the final excursion of at least 0.5 mm, requiring 50 ms of subsequent observation. Unobserved periods and settling times are omitted. `--refine` halves the reference integration step and leaves the calibration unchanged. `--moving` drives the hinge through a cosine sweep before skinning. The reference stays in the rest frame. Rotational inertia, friction and moving-boundary stresses remain unmodelled.

## Measured limits

Run `python3 script/check_release.py` from the source root to repeat the entire arm sweep. It builds the release CLI and C++ checker, generates temporary files for each handle and removes only its own temporary outputs. The following results use the bundled arm on Apple M5, 20 mm cells, 10 mm release depth and 120 s⁻¹ drag.

| Across 77 handles | Minimum | Median | Maximum | Within proposed limit |
| --- | ---: | ---: | ---: | ---: |
| Relative period error | 4.15% | 7.10% | 18.38% | 77 / 77 at 20% |
| Analytic / integrated settling time | 0.710 | 0.952 | 1.146 | 77 / 77 at 1.2 |
| RMS normal error over 0.5 s | 0.151 mm | 0.188 mm | 0.296 mm | — |
| Peak normal error | 1.743 mm | 2.470 mm | 3.869 mm | — |

**All 77 handles met both timing limits.** The preceding waveform-only fit passed 66. The better timing comes with a larger waveform error. Median RMS increased from 0.167 to 0.188 mm and worst peak discrepancy rose from 3.465 to 3.869 mm. The loss weights were selected while studying this arm. Each handle sees only its 3 mm trajectory during fitting. The 10 mm test holds out depth on the same rig, with no evidence for other characters.

At twice the reference integration rate all 77 Float32 modes again met both limits. Maximum period error was 18.21% and the largest settling ratio remained 1.146. Run both stored-mode tests from the source root.

```sh
SKIN_RELEASE_SURVEY=1 swift test -c release -j 3 --filter allHandleReleaseFidelity
SKIN_RELEASE_SURVEY=1 SKIN_RELEASE_REFINE=1 swift test -c release -j 3 --filter allHandleReleaseFidelity
```

The C++ checker replayed the 77 static cases and three additional cases covering moving, refined and overdamped settings. The largest Swift–C++ position component discrepancy was 7.46 × 10⁻⁸ m. The Swift tests include numerical RK4 comparisons and ten simulated minutes of **free decay**. A host must never feed the displacement or its derivative into a rigid-body force accumulator.

## Point loads and host coupling

Export a [v4 model](NSKIN_FORMAT.md) when the host needs a frictionless point reaction in newtons. The app's **Preview → Dent Release…** sheet shows the estimated load and constrained reference before lift-off. The sample's handle 0 at 10 mm gives 94.59 N and 99.41 N. The sheet reports an unavailable comparison if the reference has inverted cells or fails its convergence check. It never drives a physical device or changes document history.

Run from the repository root. Use a new CSV path on each run.

```sh
swift build -c release -j 3 --product neural-skin
cli=.build/release/neural-skin
arm=Examples/Sample.nskinproject
mkdir -p build/ReactionCheck
"$cli" train "$arm" --out build/ReactionCheck/Arm.nskinmodel --reactions
"$cli" check-reactions "$arm" --vectors build/ReactionCheck/parity.csv
"$cli" check-reactions "$arm" --paired
"$cli" check-reactions "$arm" --handle 0 --depth-mm 15
xcrun clang++ -std=c++17 -O2 Runtime/check_reactions.cpp -o build/ReactionCheck/check-reactions
build/ReactionCheck/check-reactions build/ReactionCheck/Arm.nskinmodel build/ReactionCheck/parity.csv
SKIN_FORCE_FULL=1 SKIN_RELEASE_PREVIEW_FULL=1 swift test -j 3 -c release
```

The command accepts integer depths from 1 to 20 mm. With no handle selected it checks the whole rig. The optional `--paired` test presses a handle and its nearest neighbour to the same depth and counts each unordered pair once. The lagged hold uses the selected handle or the stiffest handle. Study results include misses. Read `withinLimit`, `passed`, `total` and `hold.stable` before adopting a configuration. The optional CSV is a separate fixed parity sweep, independent of the selected rows.

### Runtime sequence

1. Verify `nskin_open` succeeds and `model.modes` is present. Allocate three floats per vertex for rest displacement and one `nskin_reaction` per input. Use `nskin_handle_response(&model, index, &response)` to inspect the stored compliance, frequency and damping. Retain the file bytes while the model is in use. In Swift prepare `DentCoupling(project:)` once on a worker for each immutable rig.
2. At simulation step n, gather up to eight contacts against the undented posed skin. Retain a body identifier and application point for each. Supply required inward depth in metres and a unit normal pointing **out of the skin**. Use `nskin_contact_unpose` or `nskin_unpose_vertex` to obtain rest inputs. Transform the output forces from posed model axes into world axes if the character has an additional root rotation.
3. Call `nskin_contacts_apply_forces(&model, contacts, count, angle, displacement, &stats, reactions)` or Swift `coupling.apply(contacts, angle: angle)`. Angles use radians. The C displacement pointer may be null for force-only simulation. On failure discard all outputs. Never reuse the preceding frame's force after a failure.
4. Each result is paired with its original contact. A rejected input has handle −1 in C or nil in Swift, and zero load. For repeated handles only the deepest indentation carries load. Equal deepest contacts split it evenly. A neighbouring press can unload a shallower constraint. A zero load is valid. The magnitude is in `newtons`. The vector in `posed_newtons` follows the supplied normal under the selected handle's joint blend.
5. Queue the vector for simulation step n+1. Add it as an external force at the stored body point, including the lever-arm torque for a rotating body. Keep only one pending sample per contact. Drop stale identities and cancel pending loads when contact ends or a body disappears. Do not double-count the same normal force through a separate penalty response.
6. For release, capture the last loaded entries of the departing handles. Call `nskin::release_contacts(model, capture, seconds, count, out, 3*model.count)` or Swift `coupling.release(capture, seconds: times)`. Supply one absolute time since lift-off per entry. Keep tied shares together, applying the same elapsed time. Add the resulting rest-space displacement to any remaining held fields before skinning. Cancel a tail on renewed contact. Never carry a capture across rigs. This superposition does not solve interacting moving boundaries.

The original `nskin_contacts_apply` remains the displacement-only routine. Its output is unchanged. Sphere patch refinement has no calibrated distributed-force output. Converting a broad patch into a point load changes the contact model.

### Force calibration

The 24-iteration visual fields alone overestimated load. Only 10 of 77 handles met the proposed force limit at 10 mm when their raw scales were used. Version 4 keeps the sparse visual fields and solves a separate unit-normal load on the rest tangent with preconditioned conjugate gradients. It requires a residual norm at most 10⁻⁴ of the input norm in at most 256 iterations. Scale the unit-load field to a 3 mm press. One additional nonlinear stress evaluation estimates the effective compliance Cᵢ = δ² / (u · ∇E(u)) in m/N from the virtual work of this shape u at indentation δ. This estimate uses the unconstrained tangent mode and does not call the equilibrium reference. Existing v4 files keep their stored coefficients. Re-export to get the revised calibration. The capacitance solve finds amplitudes aᵢ in metres with nonnegative loads and no unmet depth constraints. A loaded handle returns aᵢ/Cᵢ newtons. The sparse cross-handle ratios remain approximate.

The independent static reference minimises the nonlinear Neo-Hookean lattice energy with the same material and attachments. It projects exact indentation constraints using trilinear binding weights, independently of the normalised response matrix. The multiplier dE/dδ is the normal reaction. A central difference of the minimised energy checks the sign and units. The solver advances depth in increments no larger than one tenth of a cell and extrapolates the entire equilibrium between stages. Below a tetrahedral volume ratio J of 0.5 it adds a compression energy density of ½(λ + μ)(0.5 − J)³/J. The value and its first two derivatives vanish at 0.5. Nonpositive trial determinants are rejected. This barrier only affects the static constrained study and the block convergence test. The existing free-release reference and the original character penalty solver are unchanged.

A passing row requires a positive reference load, force residual at most 0.1%, positive final deformation determinants and absolute relative force error at most 20%.

| Sample arm at 20 mm cell size | Passing loads | Median error | Worst error |
| --- | ---: | ---: | ---: |
| 3 mm | 77/77 | 0.24% | 1.36% |
| 5 mm | 77/77 | 0.50% | 2.11% |
| 10 mm | 77/77 | 1.83% | 7.19% |
| 10 mm, 53 neighbouring pairs | 106/106 | 1.00% | 12.52% |
| 15 mm | 77/77 | 2.47% | 9.70% |
| 20 mm | 77/77 | 4.60% | 18.50% |

Previously one load exceeded the error limit at 15 mm and eleven 20 mm references had inverted elements. The revised 20 mm sweep had a minimum volume ratio of 0.147 and maximum relative force residual of 0.0997%. The reference constitutive law and loading procedure changed, so the two deep-load studies do not share the same ground truth. The 20 mm results concern isolated contacts. Multiple-contact accuracy was tested at 10 mm.

These results measure agreement on a synthetic rig. Real tissue properties, friction, loads on sliding surfaces and the separate [sphere-on-block penalty benchmark](Engine.md#external-contact) still need calibration.

### One-frame delay and stability

The test host holds a 2 kg slider against handle 52 with a constant 112.627 N preload. Initial compression is 12 mm, equilibrium is 10 mm and initial speed is zero. The spring constant k is the inverse compliance, 11,262.67 N/m. The host supplies viscous damping b = 2√(km). For time step h the host uses the previous sample Fₙ₋₁, initially measured at the starting depth.

```text
Fₙ = contactLoad(xₙ)
vₙ₊₁ = (vₙ + h (preload − Fₙ₋₁) / m) / (1 + h b / m)
xₙ₊₁ = xₙ + h vₙ₊₁
Eₙ = ½ m vₙ² + ½ k (xₙ − equilibrium)²
```

This energy includes the dead load's potential relative to equilibrium. At 240 Hz over 144,000 steps (600 simulated seconds), initial and peak energy were 0.022525 J, final energy was 2.31 × 10⁻¹⁵ J and compression stayed between 9.927 and 12 mm. The same case without host damping exceeded the initial energy on step three. A 0.05 kg undamped slider at 60 Hz lost contact on its first step.

**Explicit lag can destabilise a stiff contact.** In a held, undriven check, reject nonfinite energy, lost contact, out-of-range depth or energy above the initial value by more than one part per million. Reduce the host step, add damping or use tighter coupling before retrying. Moving geometry or a changing preload can add work and require a separate energy balance.

The v4 sample costs 940 bytes above v3. The portable checker covered 96 changing poses and 432 inputs including 40 merges and 15 rejections. Across the sampled contact vertices, peak Swift versus portable differences were 4.58 × 10⁻⁵ N per force component, 1.87 × 10⁻⁹ m in the held fields and 4.48 × 10⁻⁸ m in released positions. Both v4 variants, with and without the optional GRU, passed. Playback parity does not improve the independent release timing results above.

### Optional point calibration between handles

A nearest-handle reaction uses the compliance and rotation at the selected handle. The offline `check-reactions PROJECT --off-handle` diagnostic instead visits the most distant eligible mesh vertex assigned to each handle, breaking equal distances by vertex index. It omits handles with no off-handle candidate and reports the coverage. `--handle N` selects one such region. Use `--vertex V` instead of a sweep to query a specific supported mesh vertex. A site must be inside the dentable region and outside the joint exclusion. Supply an integer `--depth-mm` from 1 to 20. These options describe isolated point loads. They cannot be combined with `--paired`.

The reference fixes the site's true normal displacement and solves the nonlinear lattice. The alternative calibrates the same site's linear unit-load shape once at 3 mm, independently of the evaluation depth. The report compares the original and calibrated load with that reference. Both require positive reference force, a residual of at most 0.1%, positive element determinants and at most 20% relative load error. Error concerns load magnitude in the rest frame. Pose rotation is a separate kinematic check.

A host can cache the reported rest vertex, rest normal and compliance for a fixed point on this exact rig and material. `nskin_point_force` rotates the site's normal using the vertex weight and scales it by depth divided by compliance. Rebuild the calibration after any mesh, rig, material or lattice change. This is an optional host-side result. The NSKN bytes, visual fields, multiple-contact solver and release model are unchanged. Never add this load on top of the old force or combine independent point substitutes for a coupled contact. `--vectors PATH` in this mode writes diagnostic CSV for the C checker. Treat unverified rows as test data only.

#### Optional nonlinear point profile

For a preselected fixed site, add `--profile` to either off-handle query. This spends two additional offline full lattice solves at 8 and 16 mm and records their load knots in newtons. Up to 3 mm use the linear calibration described above. Join 3, 8 and 16 mm with straight segments in force, then extend the last slope up to 20 mm. Reject ill-conditioned, inverted or non-increasing fits. The 8 and 16 mm rows are training data. They are never held-out validation, and other depths still use the same site, material, rig and reference solver. Report linear and fitted forces separately. The optional knots on a C anchor default to zero for the linear case. The delayed spring stability argument below applies only to constant stiffness.

### Export checked point loads

Use **Solve → Point Loads…** with a document open. The app initially chooses the most distant eligible off-handle vertex for each represented handle. Enter a zero-based vertex ID and choose **Check Vertex** for a specific contact. **All Handles** restores the sweep. The calibration picker changes which row you inspect. **Save Report…** and **Export Game Files…** cover the whole checked selection. Changing these controls leaves the document untouched.

```sh
swift build -c release --product neural-skin
cli=.build/release/neural-skin
"$cli" point-loads Examples/Dents.nskinproject > ArmChecks.json
"$cli" point-loads Examples/Dents.nskinproject --vertex 559 --out ArmPoint
./script/check_points.sh
```

The command accepts either `--handle H` to pick that region's off-handle site or `--vertex V` to request one eligible vertex. Omit both for a sweep. Output folders must be new. The export pairs the same `Skin.nskinmodel` bytes as `train --reactions` with a sorted [NSKA table](NSKIN_FORMAT.md#fixed-point-loads--nska-version-1), the JSON report and a CSV of posed vectors for reader tests. The two data files alone suffice at runtime.

Each fit uses the 3 mm compliance and nonlinear loads at 8 and 16 mm. The six checks exclude all three depths. Each check independently solves the original nonlinear lattice for an inward displacement at the specified vertex. A reference must have positive reaction, residual ≤0.001 and positive minimum element determinant. A fitted force passes at ≤20% absolute relative error. A failed fit or a miss at 1, 5, 10 or 14 mm blocks the entire requested export. Inspect the report without `--out` and choose the supported vertex explicitly if you only need one. A miss at 18 or 20 mm caps that site at 16 mm. These are sampled limits on a virtual rig. They do not bound every depth, identify a physical material or guarantee stability under motion.

For each calibrated vertex the transfer check takes a different off-handle vertex nearest the midpoint between the calibrated site and its handle. Selection uses only geometry and excludes all calibrated vertices. The check copies the first site's scalar curve unchanged, then compares it with separate equilibrium solves at the neighbour. This tests transfer to an untrained location. It never enables that location for export. Handles without a candidate and missing neighbours remain visible in the report.

| Dents example, 77 sites in each set | Checks | Nearest handle passed | Curve passed | Worst curve error |
| --- | ---: | ---: | ---: | ---: |
| Calibrated, 1 / 5 / 10 / 14 mm | 308 | 117 | 308 | 5.36% |
| Calibrated, 18 / 20 mm | 154 | 62 | 154 | 12.57% |
| Untrained, 1 / 5 / 10 / 14 mm | 308 | 159 | 144 | 103.25% |
| Untrained, 18 / 20 mm | 154 | 72 | 77 | 99.68% |

At vertex 559, 20 mm required 148.99 N. The nearest handle gave 202.86 N and the curve gave 133.16 N. The neighbouring vertex 579 was only 14.68 mm away but required 195.54 N. Reusing the curve missed all six loads at 579, where the nearest handle passed all six.

The [eight sweeps](PointLoads.csv) vary cell size, Poisson ratio and attachment on the same synthetic arm. Reproduce each row by changing `values.cell`, `values.poisson` and `values.gradient` in a copy of `Examples/Dents.nskinproject` to the first three columns, then run `point-loads`. With 1 cm cells, vertex 3 had a reference drop from 53.44 N at 18 mm to 20.51 N at 20 mm. The curve reached 57.91 N, an error of 182.39%, so the host limit drops to 16 mm. With 1 cm cells and Poisson ratio 0.49, vertex 268 missed the 1 mm check by 22.75% and blocked export. The most extreme untrained error exceeded 826%. Both examples passed the residual and determinant checks. These results leave the equilibrium branch and real-world accuracy open.

#### Use the paired files

In C99 or C++, keep both byte buffers immutable and alive for the lifetime of the view. Load once, then call `nskin_anchors_find` for a depth limit or `nskin_anchors_force` for one isolated load. An unknown vertex, excessive depth or invalid angle returns zero and leaves the output unchanged. Choose a fallback in the host. Never add this substitute to the nearest-handle force or compose several independent point loads into a simultaneous solve.

```c
#include "nskin_anchors.h"

nskin_anchor_table points;
float force[3];
if (nskin_anchors_open(&points, modelBytes, modelSize, anchorBytes, anchorSize) &&
    nskin_anchors_force(&points, 559, 0.010f, 1.2f, force)) {
    /* Use the three posed model-axis components in newtons. */
}
```

For Swift, compile [PointLoads.swift](../Runtime/PointLoads.swift) alongside your host and add `-I Runtime` to find the included Clang module. The wrapper owns both buffers. Unsupported loads return `nil`.

```swift
if let points = PointLoads(model:modelData, anchors:anchorData),
   let force = points.force(vertex:559, depthM:0.010, angleRad:1.2) {
    print(force)
}
```

The [portable check](../script/check_points.sh) rebuilds the default pair, compares its model byte for byte with the ordinary v4 export and checks C99, C++17 and Swift against vectors computed by the exporting solver. The default sweep covers ten depths including zero and the three fit knots at four pose angles. The largest component difference across 3,080 vectors was 0.000046 N. These vectors verify the reader and pose rotation separately from the six force-accuracy checks.

The script also generates and imports a [tapered glTF rig](../Examples/PointRig.swift) with 558 vertices, two joints and an asymmetric cross-section. It recalibrates 55 sites from scratch. Their curves passed 330 of 330 checks against 75 for the nearest handle. Copying the curves to 55 untrained neighbours passed only 100 of 330 checks. These 2,200 posed vectors agreed to within 0.000062 N per component. Both rigs are synthetic. The results measure how well the exported approximation follows the same tool’s nonlinear solver.

### Match a contact on the posed surface

When a collision callback supplies a position, match it to the same undented mesh used for collision detection. The [C99 reader](../Runtime/nskin_pose.h) and [Swift wrapper](../Runtime/PointLoads.swift) generate a learned pose from the paired model, including the temporal correction when present. The two binary formats stay unchanged. Use the exact vertex API when the collision already identifies a calibrated vertex.

1. Keep one player per animated instance. Advance once per frame, at 60 Hz for temporal models. Reset on a discontinuity. A failed pose leaves the previous motion state unchanged.
2. Use the returned tightly packed XYZ positions in metres for rendering and collision detection. Keep the frame alive while querying it. In C, preserve both immutable file buffers and the caller’s XYZ scratch until the last lookup. In Swift, each frame retains its own storage.
3. Transform the hit **on the undented surface** and its outward unit normal into posed model axes. Pass penetration separately as a positive depth in metres. The lookup tests all mesh vertices. Searching just the calibrated subset can redirect an untrained point to a distant calibration.
4. Apply a force only on success. The vector uses the calibrated rest normal rotated by the joint blend, in posed model axes. A failed lookup returns a reason and no supported load. Do not add independent responses for simultaneous contacts.

The [C example](../Runtime/point_contact_example.h) separates opening, advancing and sampling. For Swift, retain the player across calls.

```swift
var player = points.makePlayer()
// Once per frame, then pass frame.withPositions to the host collider.
if let frame = player.pose(angleRad:angle) {
    let hit = frame.resolve(position:surfacePoint, normal:outward, depthM:penetration)
    if let force = hit.force {
        print(force)
    } else {
        print(hit.status, hit.vertex as Any, hit.distanceM as Any)
    }
}
```

Exact matching uses zero tolerance. To accommodate numerical roundoff in a coordinate conversion, pass an explicit `toleranceM` in Swift or `tolerance_m` in C, up to 0.001 m. This is a geometric identification budget. It provides no force-accuracy guarantee between vertices. Even an exact hit fails if a second vertex lies within the same radius. Use the smallest tolerance supported by the host.

| Swift status | Meaning |
| --- | --- |
| `accepted` | One calibrated vertex within tolerance, compatible normal and supported depth |
| `tooFar` | Closest vertex outside the allowed radius |
| `ambiguous` | At least two vertices inside or on that radius |
| `untrained` | Closest vertex has no calibration |
| `oblique` | Normal cosine below 0.98, about 11.5° off the calibrated axis |
| `depthLimit` | Negative depth or depth beyond this site’s 16 or 20 mm limit |
| `invalidNormal` | Nonfinite or non-unit contact normal |
| `invalid` | Invalid frame, position, nonfinite depth or tolerance outside the supported interval |

C returns 1 on success and leaves the force buffer untouched on rejection. Read `nskin_anchor_match` for the status. Both readers report the nearest two vertex IDs and distances when available, then the handle, depth limit and normal cosine once a calibrated site is identified. The normal criterion limits the Euclidean separation of two unit directions to 0.2. It is independent of the scalar fit error. Find that error by vertex and checked depth in `PointLoads.json`.

#### Pose checks

The optional export also contains `PointPoses.csv`. The trainer independently evaluates the learned surface at 28 consecutive poses, 0° to 135° in five-degree steps. Each row records a calibrated position, the rotated calibration normal, a 10 mm force and a separate neighbour position when available. The [portable check](../script/check_points.sh) compares all three host readers with those rows, then repeats the queries using exact host positions. It checks temporal playback on the painted arm in [Elastic.nskinproject](../Examples/Elastic.nskinproject).

| Rig | Matched calibrated queries | Rejected untrained queries | Ambiguous at 1 mm | Rejected using normals from posed triangles |
| --- | ---: | ---: | ---: | ---: |
| Example arm | 2,156 | 2,156 | 2 | 163 |
| Imported taper | 1,540 | 1,540 | 0 | 143 |

With a 0.01 mm comparison tolerance, the greatest position difference was 0.000067 mm. The largest force-component difference was 0.000031 N. Those checks use rotated calibration normals. Recomputing area-weighted normals from the deformed triangles changed the direction enough to reject 306 queries. At a fold, a second vertex came within 0.251 mm. These checks concern lookup and pose reproduction. They do not validate a continuous surface force field, collision response or measured tissue.

### Stabilising one delayed normal contact

For a single persistent point with a fixed normal, the optional C99 `nskin_step_normal` helper estimates stiffness k from the preceding positive reaction divided by its sampled depth. The current signed normal velocity v is positive into the surface, x is the current indentation and P is the current external inward load. Let m be the effective mass, b nonnegative host damping and h the step in seconds. Predict the normal reaction at the end of the step with backward Euler.

```text
v_next = (m v + h (P − k x)) / (m + h b + h² k)
x_next = x + h v_next
F_next = k x_next
```

The host uses a delayed calibration sample and current geometry. This changes the integration rule and adds numerical dissipation. It does not make uncorrected one-frame-delayed force application stable. For an isolated constant spring the discrete energy relative to the preload equilibrium falls by m Δv²/2 + k Δx²/2 + h b v_next² at each step in contact. When the free update would separate, the helper returns a zero reaction. Discard the old sample on separation, change of site, normal or body, or reset. Inputs and predicted depths outside the supported range fail. Output is valid only on success.

For an off-centre point `nskin_normal_mass` uses the lever arm r, outward unit normal n and diagonal inertia I in the body's principal axes. The inverse effective mass is 1/M + (r × n) · I⁻¹(r × n). Apply the single impulse along n at the contact point, accounting for the torque r × F. The helper solves one scalar normal degree of freedom. It does not update orientation, identify contacts, resolve sliding or guarantee stability in coupled or changing geometry. For several contacts, a sliding site or a turning normal use the [stateless step](#several-contacts-sliding-sites-and-turning-normals) below.

### Several contacts, sliding sites and turning normals

[nskin_host.h](../Runtime/nskin_host.h) adds an optional C99 step for up to eight frictionless contacts at once, and a second optional call that adds [Coulomb friction](#coulomb-friction). The contacts may belong to one rigid body or to several. It keeps no state between calls. Each call takes the sites, normals and depths as they are at that moment, so a contact may slide across the skin, its normal may turn and it may change body without a reset. It needs a v4 model and includes the existing runtime header.

1. For each contact supply the rest-space site, the outward unit normal and the current depth, as for `nskin_contacts_apply_forces`. Depth must be above zero and at most 20 mm.
2. Describe each body for this step with `nskin_host_body`: inverse mass in 1/kg and the symmetric inverse inertia tensor in the posed model axes. Zero for both describes a body the host moves itself. For each contact fill an `nskin_host_arm` with its body index, the lever from the centre of mass and the outward skin normal in posed axes. `nskin_contact_mass` turns these into the inverse effective mass matrix A. Contacts on the same body couple through A. A host with its own solver can supply A directly.
3. Apply every other force for the step to the body velocities first. Pass each contact's resulting inward normal speed u.
4. Call `nskin_step_contacts(&model, contacts, speeds, A, count, angle, seconds, out)`. Use the output only when it returns 1. Apply `posed_newtons` at each contact point for the step. Do not also apply a penalty force or the static reaction for these contacts.

With step h and current depths x, the end-of-step loads F solve the following system. A contact that would pull carries no load for the step.

```text
(S + h² A) F = x + h u,   F ≥ 0
x_next = x + h u − h² A F
u_next = u − h A F
```

S is the skin compliance between the current sites in m/N. Its diagonal is the site compliance. Its off-diagonal entries come from the stored handle response matrix scaled by the stored compliances and averaged over both directions, so S is symmetric. Two bodies on neighbouring handles therefore feel each other through the skin even when A does not connect them. With A = 0 the step is a static solve. For one contact on one mass it is the same update as `nskin_step_normal` with k equal to the inverse compliance.

The step fails when a predicted depth exceeds 20 mm, when S + h²A is not positive definite and for unusable input. A contact the static solver would reject comes back with handle −1, no load and its free motion. `depth_m` at or below zero means the contact has separated. `nskin_contact_energy` returns the elastic energy stored at the current depths, half the sum of load times depth, for a host energy monitor.

#### Stiffness under a sliding contact

The static solver uses the nearest handle, so its load steps when a sliding site crosses from one handle to the next. `nskin_site_blend` instead weights every handle within the dent radius by ((R − d) / (R d))², where d is the distance to the handle and R the dent radius. A handle whose normal is 41° to 60° from the contact normal fades out. At a handle the result is exactly that handle's stored compliance. Between handles it has no step. The step function uses this blend for S.

The reaction is along the supplied normal only. A frictionless slide over skin whose stiffness changes would also need a tangential force equal to the surface gradient of the stored energy to conserve energy. The step does not return one, and `nskin_site_blend` reports the compliance gradient only for inspection. Applying that force explicitly was tried in the sliding check below and diverged in three of four runs.

**Blending removes the load steps. It does not make the load between handles more accurate.** At the 1,386 off-handle comparisons of the [fixed-site study](#fixed-site-measurements-on-the-example-arm) the blended load met the 20% bound 515 times, against 535 for the nearest handle. Median error was 26.66% and the worst 96.14%. Use a fixed-site calibration where the load between handles matters.

#### Measured on the example arm

`Runtime/check_contacts.c` runs these checks on the v4 Dents model. All results are from one Apple M5 run.

- The symmetric compliance of all 77 handles is positive definite. The largest cross term is 11.2% of the geometric mean of its two diagonal entries. The two directions of the stored cross response differ by at most 1.4% on the same scale.
- With A = 0 the step matches `nskin_contacts_apply_forces` to 1.2 × 10⁻⁷ relative at each of the 77 handles and 2.7 × 10⁻⁵ N per force component at 0 and 1.2 rad. For 38 neighbouring pairs at 10 mm the loads differ by at most 0.42%, which is the effect of averaging the cross terms.
- Across 200 mixed inputs one contact on one mass agrees with `nskin_step_normal` to 6.1 × 10⁻¹⁵.
- Walking from handle 52 to handle 35, the blended compliance runs from 8.88 × 10⁻⁵ to 1.77 × 10⁻⁴ m/N. Its largest change over 4,000 samples is 9.2 × 10⁻⁸ m/N. The nearest-handle value changes by 8.78 × 10⁻⁵ m/N in one sample.

Each hold below starts 2 mm from a 10 mm balance with no host damping and runs 600 simulated seconds. Energy is kinetic plus stored elastic plus the constant preload's potential, relative to the balance. A run passes when it finishes in contact and the energy never exceeds its starting value by more than one part per million.

| Host | Rate | Steps | First energy | Last energy | Depth range | Outcome |
|---|---:|---:|---:|---:|---:|---|
| Two bodies, 2 kg each, on handles 52 and 35 | 240 Hz | 144,000 | 0.03352746 J | 3.8 × 10⁻⁸ J | 8–12 mm | Passed |
| Two bodies, 0.05 kg and 2 kg | 60 Hz | 36,000 | 0.03352746 J | 3.8 × 10⁻⁸ J | 8–12 mm | Passed |
| Same two bodies, static load applied one step late | 60 Hz | 1 | 0.03352746 J | — | — | Contact lost, as expected |
| Hinged body, 0.005 kg m², one foot on each handle | 240 Hz | 144,000 | 0.01315209 J | 6.6 × 10⁻⁸ J | 7.89–11.89 mm | Passed |
| Hinged body, 0.000125 kg m² | 60 Hz | 36,000 | 0.01315209 J | 7.1 × 10⁻⁹ J | 7.89–11.89 mm | Passed |

The hinged body turns about a fixed axis 4 cm above the skin. Its two feet rest on the tangent planes at the two handles, whose normals differ. It swings up to 4.67°, its levers are rebuilt every step and its sites travel up to 2.81 mm. Both feet stayed loaded. The residual energies are at the level of the Float32 depths passed to the step.

The sliding check moves a point around the forearm on a host cylinder of radius 44.84 mm at x = −0.16 m. It starts at 0.2 m/s along the surface under a constant inward preload. The normal turns through 360° on every lap and the site crosses eight handles. The energy of this model is not conserved, because the stored part rises and falls with the stiffness under the point. The check instead requires 600 s in contact between 1 and 20 mm, and a last-minute energy peak no more than 0.1% above the first-minute peak.

| Mass | Rate | Laps | Depth range | First-minute peak | Last-minute peak | Largest load step | Same with nearest handle |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.5 kg | 240 Hz | 544 | 7.28–15.05 mm | 0.110186 J | 0.110186 J | 5.95 N | 35.30 N |
| 0.05 kg | 240 Hz | 546 | 7.38–13.81 mm | 0.103238 J | 0.103238 J | 6.19 N | 16.44 N |
| 0.5 kg | 60 Hz | 540 | 7.11–14.01 mm | 0.110707 J | 0.110707 J | 5.42 N | 12.02 N |
| 0.05 kg | 60 Hz | 542 | 7.27–13.67 mm | 0.103301 J | 0.103301 J | 0.77 N | 1.87 N |

All four runs passed. Angular momentum about the limb axis stayed within 0.04% of its starting value. The last column is a control that drives `nskin_step_normal` with the nearest handle's stiffness at each step. It also completed every run. With the explicit tangential force added, the 0.5 kg point at 240 Hz stopped after 0.12 laps in a soft region and the other three runs left the supported depth within 5, 108 and 674 steps.

#### Coulomb friction

`nskin_step_friction` is a separate velocity update that follows `nskin_step_contacts` in the same step. The normal step is unchanged by it, and a host that does not call it gets the same results as before.

1. Run the normal step and apply its reactions to the body velocities.
2. For each contact pass the velocity of the body's contact point relative to the skin under it, three values in posed model axes. Only the tangential part is used.
3. Call `nskin_step_friction(bodies, body_count, arms, out_of_normal_step, velocities, count, coefficient, seconds, friction)` with the same bodies and arms as for `nskin_contact_mass`. Use the output only when it returns 1.
4. Add each `posed_newton_seconds` impulse to its body at the contact point. Do not move the bodies with it in this step: the depths the normal step returned stand. `slip_m_per_s` is the tangential slip that remains and `sliding` is 1 when the impulse is at the limit.

With u the tangential slip before friction and W the tangential inverse mass of the bodies at the contacts, the impulses p minimise

```text
p·u + ½ p·W p    subject to   |p_i| ≤ μ F_i h   at every contact
```

F is the load from the normal step. The minimised quantity is the work friction does on the bodies. A contact that can be stopped inside the limit is stopped. One that cannot gets an impulse at the limit. A body the host moves takes the full limit against its slip. The solve sweeps the contacts 96 times, starts from no impulse and keeps a change only when it does not raise that work. **Friction therefore never adds energy to the bodies, however far the sweeps are from converged.** Because the update changes velocities only, the stored skin energy and the preload potential are untouched by it, and the bound of the normal step still holds for the whole step.

**Limits.** The skin has no tangential compliance in this model. A held contact stops within one step, and the dent does not shear or follow the load. One coefficient serves both holding and sliding and every contact. The friction impulse is not fed back into the normal solve of the same step, so the normal loads see it one step late. Torsional and rolling friction are not modelled. The reaction on the skin's own skeleton is not returned. The Swift reference solver and the app remain frictionless, so there is no reference to compare a friction result against. It has been checked for stability and for the Coulomb limit only.

`Runtime/check_contacts.c` checks it in two ways. All results are from one Apple M5 run.

- 20,000 random cases of one to three bodies, a quarter of them host-moved, with one to eight contacts, random levers, normals, loads up to 200 N, coefficients up to 1.5 and steps from 1/30 to 1/1000 s. No impulse exceeded its limit. The largest part along a normal was 1.8 × 10⁻¹⁶ of the impulse. The reported slip matched the slip recomputed from the bodies to 2.8 × 10⁻¹⁵ m/s. No case gained kinetic energy. A lone holding contact was left with at most 9.8 × 10⁻¹⁶ m/s. 74,731 contacts slid and 1,530 held. Two one-contact cases with exact answers are checked first.
- A rigid body stands two feet on handles 52 and 35 of the v4 Dents model, starts 2 mm and 1.5 mm from the 10 mm balance, turning, and is thrown sideways. The normal step and the friction step alternate for 20 simulated seconds. Energy is kinetic plus stored elastic plus the potential of the constant balancing force and moment. A run passes when it stays in contact between 0 and 20 mm, the energy never exceeds its start by more than one part per million, the friction half step never raises it by more than 10⁻¹² of the start, and both feet end slower than 1 mm/s.

| Mass | Rate | Coefficient | Thrown at | Foot-steps sliding | First energy | Last energy | Depth range | Largest rise in a friction step |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 2 kg | 240 Hz | 0.5 | 0.94 m/s | 0 | 0.2649 J | 0.1838 J | 8.55–11.77 mm | 5.3 × 10⁻¹⁵ J |
| 2 kg | 30 Hz | 0.5 | 0.94 m/s | 0 | 0.2649 J | 0.1837 J | 9.68–10.24 mm | 5.3 × 10⁻¹⁵ J |
| 0.05 kg | 60 Hz | 0.5 | 0.94 m/s | 0 | 0.1718 J | 0.1418 J | 9.97–10.02 mm | 2.7 × 10⁻¹⁵ J |
| 2 kg | 240 Hz | 5 | 0.94 m/s | 0 | 0.2649 J | 0.1838 J | 8.55–11.77 mm | 5.3 × 10⁻¹⁵ J |
| 0.05 kg | 30 Hz | 5 | 0.94 m/s | 0 | 0.1718 J | 0.1418 J | 9.99–10.01 mm | 5.3 × 10⁻¹⁵ J |
| 2 kg | 1,000 Hz | 0.05 | 0.94 m/s | 284 | 0.2649 J | 0.1841 J | 8.49–12.50 mm | 1.4 × 10⁻¹⁴ J |
| 2 kg | 240 Hz | 0.2 | 3.77 m/s | 19 | 1.6284 J | 0.8863 J | 7.79–14.50 mm | 2.8 × 10⁻¹⁴ J |
| 2 kg | 30 Hz | 0.2 | 3.77 m/s | 1 | 1.6284 J | 0.8862 J | 8.84–10.84 mm | 4.3 × 10⁻¹⁴ J |
| 20 kg | 60 Hz | 0.2 | 1.89 m/s | 36 | 3.8510 J | 1.9558 J | 7.03–16.53 mm | 1.8 × 10⁻¹⁴ J |
| 2 kg | 1,000 Hz | 0.02 | 3.77 m/s | 2,078 | 1.6284 J | 0.8859 J | 7.25–12.80 mm | 4.3 × 10⁻¹⁴ J |

All ten runs passed. The feet hold at once in the first five rows, because the preloads at 10 mm are 113 N and 57 N and the body is light. The energy that remains at the end is a turn about the line through both feet, which neither a normal nor a friction force at the feet resists, with the centre of mass moving round that line. The orientation is held fixed in this check, as in the hinged check, so it is a linear model of the body. The sites do not move along the skin while the feet slide.

These checks use one synthetic arm, at rest pose, with point contacts and a host that knows the exact collision surface. They do not cover friction against a reference, sliding sites under friction, contact between two host bodies, a moving joint during the hold, broad tool faces or free bodies whose orientation the host integrates in three dimensions.

### Reproduce the host and point checks

From the checkout, choose new paths for the results. The Python check needs only the standard library, the local CLI and Xcode command line tools. It reads the shipped arm and calls the C host with the same model and vectors.

```sh
swift build -j 3 -c release --product neural-skin
cli=.build/release/neural-skin
python3 script/check_contact_host.py "$cli" --out build/PointStudy
```

The same script builds `Runtime/check_contacts.c`, writes its output to `contacts.txt` and adds the blended loads at the fixed sites to the summary. To run only the multiple-contact and sliding checks on a v4 Dents model:

```sh
"$cli" train Examples/Dents.nskinproject --out build/DentsArm.nskinmodel --reactions
xcrun clang -std=c99 -Wall -Wextra -Werror -O2 Runtime/check_contacts.c -o build/check-contacts
build/check-contacts build/DentsArm.nskinmodel
```

To exercise just one site from a release folder, use its CLI on the command path.

```sh
neural-skin train Examples/Dents.nskinproject --out Arm.nskinmodel --reactions
neural-skin check-reactions Examples/Dents.nskinproject --vertex 559 --profile \
  --depth-mm 20 --vectors Site.csv
xcrun clang -std=c99 -Wall -Wextra -Werror -O2 Runtime/check_host.c -o check-host
./check-host Arm.nskinmodel Site.csv
```

The [C99 example](../Runtime/check_host.c) expects the Dents fixture. The instability tests deliberately fail their energy bounds and are required negative controls. The runner itself exits successfully only if the expected outcomes, malformed input checks and supplied vectors agree. The vectors are a debugging aid. Their columns are vertex index, handle index, unit normal XYZ, linear compliance in metres per newton, the two optional knot loads, depth in metres, angle in radians, baseline and selected scalar loads, then the three selected force components. Store calibration data alongside the exact model it describes. Check the asset identity in the host before using it. The helper checks vertex, normal, handle and parameter ranges, and cannot identify a substitution with matching geometry and different material.

### Fixed-site measurements on the example arm

At each of the 77 handles, the farthest eligible assigned mesh point lay 14.67–29.41 mm from that handle. The study visited integer depths from 1 through 20 mm except the two fit depths. This gave 1,386 comparisons. All reference residuals were at most 0.09997% and the lowest determinant was 0.1436. Errors below are absolute relative load differences. The passing threshold remained 20%.

| Method | Passing | Median | 95th percentile | Maximum |
|---|---:|---:|---:|---:|
| Existing nearest handle | 535 / 1,386 | 26.90% | 72.77% | 102.20% |
| Site compliance at 3 mm | 1,385 / 1,386 | 1.77% | 6.58% | 21.92% |
| Site profile with 8 and 16 mm knots | 1,386 / 1,386 | 0.36% | 2.66% | 12.57% |

At 10 mm the ordinary nearest handle passed 30 of 77, compared with 77 of 77 for the original on-handle test. The site compliance missed once, at vertex 559 and 20 mm. Its load was 116.33 N against 148.99 N from the nonlinear solve. The profile gave 133.16 N. The largest Swift to C deviation across these profile vectors was 0.00003815 N. The calibration is specific to this rig. The two extra solve depths were chosen after seeing the linear miss. These are interpolation and extrapolation checks on the same sites. A new rig, moving contact, broad tool face, multiple simultaneous calibrated sites and physical material measurements still need independent evaluation.

### Energy checks on the example host

Each hold starts at 12 mm compression and zero speed, with 10 mm equilibrium and 0.02252534 J initial energy. The C99 host sampled the v4 reaction every step at handle 52. It retained the previous sample for the update and checked the original one-part-per-million energy bound. The three corrected cases had **zero external damping**. Their implicit update still dissipates energy.

| Host | Rate | Steps | Peak energy | Outcome |
|---|---:|---:|---:|---|
| 2 kg, original critical damping | 240 Hz | 144,000 | 0.02252534 J | 600 s complete |
| 2 kg, original undamped | 240 Hz | 3 | 0.02257889 J | Energy increased |
| 0.05 kg, original undamped | 60 Hz | 1 | 86.80108 J | Energy increased and contact lost |
| 2 kg, corrected | 240 Hz | 144,000 | 0.02252534 J | 600 s complete |
| 0.05 kg, corrected | 60 Hz | 36,000 | 0.02252534 J | 600 s complete |
| 2 kg cuboid, corrected, 8 cm transverse offset | 240 Hz | 144,000 | 0.02252534 J | 600 s complete |

The cuboid's principal dimensions were 20 × 10 × 8 cm. Its frozen contact direction gave an effective mass of 0.788644 kg. This checks rotational leverage in the normal direction. No evolving orientation or tangential dynamics enter the test. The corrected trajectories had a largest single-step energy increase under 3 × 10⁻¹⁵ J from numerical rounding. All three stayed below their starting energy after the first update. Keep an energy monitor in the host, especially if the geometry, stiffness or integration changes.
