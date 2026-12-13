# Dent release after lift-off

This opt-in experiment animates an existing dent after a contact ends. The host supplies collision geometry and the lift-off time. The output is a rest-space displacement for visual skinning. **There is no reaction-force output.** The normalised response amplitudes are measured in metres and cannot be used as forces.

The usual preview, `dent` command, static training and NSKN files retain their existing behaviour. Release parameters live in the diagnostic report. There is no new model section.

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

The C++ checker replayed the 77 static cases and three additional cases covering moving, refined and overdamped settings. The largest Swift–C++ position component discrepancy was 7.46 × 10⁻⁸ m. The Swift tests include numerical RK4 comparisons and ten simulated minutes of **free decay**. The separate ten-minute coupled hold, force accuracy, mixed-contact release, physical calibration and force feedback remain open. A host must never feed the displacement or its derivative into a rigid-body force accumulator.
