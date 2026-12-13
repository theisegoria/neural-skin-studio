# Dent release after lift-off

This opt-in experiment animates an existing dent after a contact ends. The host supplies collision geometry and the lift-off time. A free release produces only a rest-space displacement for visual skinning. To estimate the normal load **during contact**, use the separate [point-load API](#point-loads-and-host-coupling) with a v4 model. The normalised response amplitudes are measured in metres and cannot be used as forces.

The usual preview, `dent` command, static training and v1–3 exports retain their existing behaviour. The `dent-release` diagnostic writes fit parameters into its report. Only `train --reactions` stores them in the model.

## In the editor

Open `Examples/Sample.nskinproject`, select **Preview** (⌘5) and choose **Dent Release…** in the inspector. The sheet simulates a single press on a snapshot of the current rig. It ignores scene colliders. Changes to handle, depth and drag stay in the sheet and leave the document and its undo history untouched. Use **Done** or Escape to dismiss it.

The blue surface and solid line show the lattice simulation. The coral surface and dashed line show the fitted response. The yellow marker follows the selected vertex. Play at 40× slower speed with Space, or scrub the first 60 ms to inspect rebound. Each surface uses up to 320 nearby triangles. Timing and peak error use the full 500 ms run. Negative indentation means the surface has rebounded past rest.

Try handle **0**, **10 mm** depth and **120 s⁻¹** drag. The 96.52 Hz fit predicts a 10.61 ms period against 11.83 ms in the simulation. It settles in 22.50 ms against 18.33 ms, missing the proposed settling limit. Peak discrepancy is 3.47 mm. Run `SKIN_RELEASE_PREVIEW_FULL=1 swift test -c release -j 3 --filter dentReleasePreview` to check the full sample, both sets of mesh frames and unchanged project data without opening a window.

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

The test uses a single synthetic normal press, independent of any scene colliders. The CLI selects the first handle with moving-joint weight above 0.9, falling back to handle zero. Select a zero-based index with `--handle`. The depth range is 1–20 mm and the default is 10 mm. Mass-proportional drag defaults to 120 s⁻¹. Use `--drag` to select 10–2,000 s⁻¹. Unsupported modes and excessive workloads fail explicitly.

- `report.json` records fitted frequency and damping, the selected vertex, timing, error and the initial one-mode estimate.
- `trace.csv` contains 1,201 samples at 2,400 Hz over half a second. Time is in seconds, angle in radians, gain dimensionless and velocity the derivative of gain in s⁻¹. Positive normal displacement is inward. Negative displacement is rebound.
- `posed.f32` contains the analytic, skinned output in frame-major order. Each vertex uses three consecutive little-endian Float32 values in metres, following the model's vertex order. The report supplies the frame count and sample rate. The output runs at 600 Hz or 2,400 Hz for fitted frequencies of at least 250 Hz. The diagnostic rejects frequencies at or above 1,000 Hz and frame buffers larger than 128 MiB.

## Apply in a host

1. While contact is active, use the ordinary point or [sphere footprint](Engine.md#sphere-footprints) solver. Capture its final rest-space XYZ displacement before the contact is removed.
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

The initial projected mode uses the Rayleigh quotient of the linear stiffness and mass for the held shape. A separate 3 mm release supplies 50 ms of calibration data. The fit minimises squared normal displacement error over that window in logarithmic frequency and damping coordinates. The reported 10 mm validation uses a separate nonlinear trajectory. A 3 mm comparison reuses the calibration amplitude. The fit and reference share the same arm, attachment, material and initial spatial response.

The analytic mode solves q″ + 2ζωq′ + ω²q = 0 with q(0) = 1 and q′(0) = 0. Rebound period is the gap between the first two downward zero crossings with linear interpolation. Settling time is the first sample after the final excursion of at least 0.5 mm, requiring 50 ms of subsequent observation. Unobserved periods and settling times are omitted. `--refine` halves the reference integration step and leaves the calibration unchanged. `--moving` drives the hinge through a cosine sweep before skinning. The reference stays in the rest frame. Rotational inertia, friction and moving-boundary stresses remain unmodelled.

## Measured limits

Run `python3 script/check_release.py` from the source root to repeat the entire arm sweep. It builds the release CLI and C++ checker, generates temporary files for each handle and removes only its own temporary outputs. The following results use the bundled arm on Apple M5, 20 mm cells, 10 mm release depth and 120 s⁻¹ drag.

| Across 77 handles | Minimum | Median | Maximum | Within proposed limit |
| --- | ---: | ---: | ---: | ---: |
| Relative period error | 5.35% | 9.73% | 30.47% | 72 / 77 at 20% |
| Analytic / integrated settling time | 0.729 | 0.964 | 1.227 | 71 / 77 at 1.2 |
| RMS normal error over 0.5 s | 0.121 mm | 0.167 mm | 0.234 mm | — |
| Peak normal error | 1.305 mm | 2.047 mm | 3.465 mm | — |

**66 of 77 handles met both timing limits.** On handle 0 the fitted 96.517 Hz mode had damping ratio 0.21674. The analytic period was 10.613 ms against 11.828 ms at 7,200 integration steps per second. Doubling the integration rate changed the reference period to 11.799 ms. Both reference runs settled in 18.333 ms. The analytic prediction took 22.5 ms and missed the proposed decay limit. The initial projected estimate took 46.667 ms.

The C++ checker replayed the 77 static cases and three additional cases covering moving, refined and overdamped settings. The largest Swift–C++ position component discrepancy was 7.46 × 10⁻⁸ m. The Swift tests include numerical RK4 comparisons and ten simulated minutes of **free decay**. A host must never feed the displacement or its derivative into a rigid-body force accumulator.

## Point loads and host coupling

Export a [v4 model](NSKIN_FORMAT.md) when the host needs a frictionless point reaction in newtons. The app's **Preview → Dent Release…** sheet shows the estimated load and constrained reference before lift-off. The sample's handle 0 at 10 mm gives 87.96 N and 99.49 N. The sheet reports an unavailable comparison if the reference has inverted cells or fails its convergence check. It never drives a physical device or changes document history.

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

1. Verify `nskin_open` succeeds and `model.modes` is present. Allocate three floats per vertex for rest displacement and one `nskin_reaction` per input. Retain the file bytes while the model is in use. In Swift prepare `DentCoupling(project:)` once on a worker for each immutable rig.
2. At simulation step n, gather up to eight contacts against the undented posed skin. Retain a body identifier and application point for each. Supply required inward depth in metres and a unit normal pointing **out of the skin**. Use `nskin_contact_unpose` or `nskin_unpose_vertex` to obtain rest inputs. Transform the output forces from posed model axes into world axes if the character has an additional root rotation.
3. Call `nskin_contacts_apply_forces(&model, contacts, count, angle, displacement, &stats, reactions)` or Swift `coupling.apply(contacts, angle: angle)`. Angles use radians. The C displacement pointer may be null for force-only simulation. On failure discard all outputs. Never reuse the preceding frame's force after a failure.
4. Each result is paired with its original contact. A rejected input has handle −1 in C or nil in Swift, and zero load. For repeated handles only the deepest indentation carries load. Equal deepest contacts split it evenly. A neighbouring press can unload a shallower constraint. A zero load is valid. The magnitude is in `newtons`. The vector in `posed_newtons` follows the supplied normal under the selected handle's joint blend.
5. Queue the vector for simulation step n+1. Add it as an external force at the stored body point, including the lever-arm torque for a rotating body. Keep only one pending sample per contact. Drop stale identities and cancel pending loads when contact ends or a body disappears. Do not double-count the same normal force through a separate penalty response.
6. For release, capture the last loaded entries of the departing handles. Call `nskin::release_contacts(model, capture, seconds, count, out, 3*model.count)` or Swift `coupling.release(capture, seconds: times)`. Supply one absolute time since lift-off per entry. Keep tied shares together, applying the same elapsed time. Add the resulting rest-space displacement to any remaining held fields before skinning. Cancel a tail on renewed contact. Never carry a capture across rigs. This superposition does not solve interacting moving boundaries.

The original `nskin_contacts_apply` remains the displacement-only routine. Its output is unchanged. Sphere patch refinement has no calibrated distributed-force output. Converting a broad patch into a point load changes the contact model.

### Force calibration

The 24-iteration visual fields alone overestimated load. Only 10 of 77 handles met the proposed force limit at 10 mm when their raw scales were used. Version 4 keeps the sparse visual fields and solves a separate unit-normal load on the rest tangent with preconditioned conjugate gradients. It requires a residual norm at most 10⁻⁴ of the input norm in at most 256 iterations. The resulting normal travel per newton gives compliance Cᵢ in m/N. The capacitance solve finds amplitudes aᵢ in metres with nonnegative loads and no unmet depth constraints. A loaded handle returns aᵢ/Cᵢ newtons. The sparse cross-handle ratios remain approximate.

The independent static reference minimises the nonlinear Neo-Hookean lattice energy with the same material and attachments. It projects exact indentation constraints using trilinear binding weights, independently of the normalised response matrix. The multiplier dE/dδ is the normal reaction. A central difference of the minimised energy checks the sign and units. A passing row requires a positive reference load, force residual at most 0.1%, positive final deformation determinants and absolute relative force error at most 20%.

| Sample arm at 20 mm cell size | Passing loads | Median error | Worst error |
| --- | ---: | ---: | ---: |
| 3 mm | 77/77 | 1.31% | 5.67% |
| 5 mm | 77/77 | 2.04% | 8.75% |
| 10 mm | 77/77 | 3.42% | 11.76% |
| 10 mm, 53 neighbouring pairs | 106/106 | 1.30% | 10.26% |
| 15 mm | 76/77 | 3.74% | 30.90% |
| 20 mm | 66/77 | — | — |

At 15 mm handle 0 missed the load limit. Its smallest deformation determinant was only 0.0205. At 20 mm eleven reference solves had inverted elements and count as failures. The raw ratios for those solves have no physical interpretation. These results measure agreement on a synthetic rig. Real tissue properties, friction, loads on sliding surfaces and the separate [sphere-on-block penalty benchmark](Engine.md#external-contact) still need calibration.

### One-frame delay and stability

The test host holds a 2 kg slider against handle 52 with a constant 110.745 N preload. Initial compression is 12 mm, equilibrium is 10 mm and initial speed is zero. The spring constant k is the inverse compliance, 11,074.48 N/m. The host supplies viscous damping b = 2√(km). For time step h the host uses the previous sample Fₙ₋₁, initially measured at the starting depth.

```text
Fₙ = contactLoad(xₙ)
vₙ₊₁ = (vₙ + h (preload − Fₙ₋₁) / m) / (1 + h b / m)
xₙ₊₁ = xₙ + h vₙ₊₁
Eₙ = ½ m vₙ² + ½ k (xₙ − equilibrium)²
```

This energy includes the dead load's potential relative to equilibrium. At 240 Hz over 144,000 steps (600 simulated seconds), initial and peak energy were 0.022149 J, final energy was 5.95 × 10⁻¹⁶ J and compression stayed between 9.928 and 12 mm. The same case without host damping exceeded the initial energy on step four. A 0.05 kg undamped slider at 60 Hz lost contact on its first step.

**Explicit lag can destabilise a stiff contact.** In a held, undriven check, reject nonfinite energy, lost contact, out-of-range depth or energy above the initial value by more than one part per million. Reduce the host step, add damping or use tighter coupling before retrying. Moving geometry or a changing preload can add work and require a separate energy balance.

The v4 sample costs 940 bytes above v3. The portable checker covered 96 changing poses and 432 inputs including 40 merges and 15 rejections. Across the sampled contact vertices, peak Swift versus portable differences were 4.58 × 10⁻⁵ N per force component, 1.87 × 10⁻⁹ m in the held fields and 4.48 × 10⁻⁸ m in released positions. Both v4 variants, with and without the optional GRU, passed. Playback parity does not improve the independent release timing results above.
