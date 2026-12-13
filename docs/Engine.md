# Pose-dependent skin correctives

The built-in arm is a closed, generated test mesh with a single elbow hinge. Scrub the playhead to move between relaxed and flexed poses. Change the maximum angle, Young’s modulus, Poisson ratio, gravity, cell spacing or solver iterations to compare the reference solve, linear blend skinning, dual quaternion skinning, the lattice and learned deformation.

## Input and scope

Load a self-contained glTF 2.0 or GLB file with a skinned triangle mesh, POSITION, JOINTS_0 and WEIGHTS_0 attributes. The first primitive of the first skinned mesh is used. Select a joint by its index in the skin’s joint array. The tool combines influences from that joint and its descendants and rotates the resulting subtree around the bind pivot on the selected mesh-space axis. Other joints remain at bind. For a meaningful result choose a joint with both moving and stationary neighbours. The default selection is joint 1.

This implementation studies one hinge at a time. It does not provide a general multi-joint physiological model. Use centimetre-scale cells on meshes in metres. Vertex and lattice limits are 50,000 vertices and 10,000 cells. Sparse, external and compressed buffers are unsupported. Mesh signed volume comparisons require closed, consistently wound geometry.

## Reference solver

The sampled surface seeds occupied cells. Vertical spans are filled and each cell is divided into six tetrahedra. Trilinear bindings transfer nodal corrections to the mesh surface. A fixed pivot permits direct evaluation of the normalized dual-quaternion blend. The solver starts from that pose, applies gravity and a bone-weighted elastic attachment, and relaxes the tetrahedral field with bounded gradient steps.

For deformation gradient F, volume ratio J, shear modulus μ and Lamé parameter λ, the stored elastic energy density uses the following expression.

```
W = μ/2 (||F||² - 3) - μ (J - 1) + (λ + μ)/2 (J - 1)²
```

The cofactor form avoids inverting a deformed element. The energy readout is volume-weighted. The reference solver is quasi-static. Enable **Self-contact** for short-range repulsion between spatially close nodes that were not neighbours in the rest pose. The contact method is a penalty approximation and cannot guarantee collision-free surfaces. Its finite iteration count affects the result.

## Native training and export

The learned preview and export fit 49 reference poses from 0 to 135 degrees. The trainer rotates each correction back into rest space, derives a 48-shape uncentered principal basis using sample-space eigendecomposition, and fits a deterministic feed-forward predictor with three frozen 128-unit tanh layers and a regularized linear readout. Weak numerical modes are zeroed. Each predicted correction is applied **before** dual-quaternion skinning. The model is fitted to energy-relaxed poses. The optional dynamic response adds a fitted recurrent correction in coefficient space. Enable **Minimize tissue energy** to continue fitting the readout against the tissue potential itself.

```sh
neural-skin demo --out elbow.nskinproject
neural-skin lattice elbow.nskinproject
neural-skin solve elbow.nskinproject --out reference.obj
neural-skin train elbow.nskinproject --out elbow.nskinmodel
neural-skin evaluate elbow.nskinproject
clang -std=c99 -O2 Runtime/example.c -o /tmp/nskin-example
/tmp/nskin-example elbow.nskinmodel
xcrun -sdk macosx metal -c Runtime/nskin_apply.metal -o /tmp/nskin_apply.air
```

Use `neural-skin import arm.glb --out arm.nskinproject` for an external rig. Evaluation measures the three methods against reference solves at twelve intermediate angles, with mean and 95th-percentile vertex error, serialized bytes and prediction latency. These are interpolation tests on the selected hinge.

## Runtime format

NSKN version 1 is little-endian. The 44-byte header contains ASCII NSKN, four UInt32 values for version, vertex count, basis rank and triangle count, then six Float32 values for pivot XYZ and axis XYZ. Rest data stores Float32 XYZW per vertex with W as the moving-subtree weight. Each triangle uses three UInt32 indices. Each basis shape is a tightly packed XYZ Float32 array. The final predictor consists of the UInt32 layer count, widths including input, and four row-major Float32 matrices with an extra bias row.

`Runtime/nskin_runtime.h` reads the model from caller-owned memory. Evaluate coefficients using flexion in radians. The CPU function returns XYZ vertices. For GPU blending, pass the same coefficients, rest block, basis, pivot and axis to `Runtime/nskin_apply.metal`. Use one thread per vertex and respect the buffer alignment requirements of the graphics API.

## Reproduced GPU and surface checks

Run `./script/check_runtime.sh` for a Release build, synthetic arm export, C99 consumer, windowless Metal/C parity comparison and pose evaluation. The parity check rejects nonfinite coordinates and differences greater than 0.00001 m.

On an Apple M5, the 660-vertex arm produced 3,192 tetrahedra and a 566,516-byte model. The largest difference between the C runtime and Metal across 13 angles was 0.0000000373 m. One Release run took 29.6 µs per predicted pose, including the CPU transformation of the mesh.

| Method | Mean difference from reference | 95th percentile |
| --- | ---: | ---: |
| Linear blend | 1.393 mm | 9.353 mm |
| Dual quaternion | 0.283 mm | 1.295 mm |
| Learned correctives | 0.000171 mm | 0.000740 mm |

The small interpolation error reflects a smooth one-dimensional angle sweep of the same synthetic arm used for training. Generalization to new body shapes, multi-joint motion, contact and real tissue remains unverified.


## Temporal response and corrected surfaces

Choose **Dynamic response** in Train for a version 2 model. A 16-state gated recurrent unit predicts a residual over the 48 basis coefficients. Its deterministic reset, update and candidate matrices stay fixed. The readout is trained against damped second-order coefficient trajectories sampled at 60 Hz across four cycle lengths. This approximates inertial lag on a single moving hinge. It is not a full dynamic finite element simulation.

Allocate one zero-initialized `nskin_state` per character and call `nskin_motion_weights` each tick. Use `nskin_apply` or the Metal kernel with those coefficients. The stateless `nskin_weights` entry remains valid for sampling the static component. Version 2 appends ASCII GRU1, 24 × 48 gate coefficients (seven inputs, sixteen prior state values and bias), then a 17 × 48 linear readout. Both matrices have row-major Float32 layout.

```sh
neural-skin cloth elbow.nskinproject --out elbow-surface
```

This emits a fresh directory with `manifest.json`, a frame-major `body.vertices.f32` stream of XYZ samples at 60 Hz, and a fixed `body.triangles.u32` index stream. The manifest is written last and records coordinate units, counts and whether dynamics were active. The cache is an interchange artifact for a cloth adapter. No direct garment simulation is performed here.


### Direct elastic refinement and regional comparisons

The **Minimize tissue energy** option starts at the reproduction fit. It maps predicted corrections onto the grid through a normalized transpose of the surface embedding. Analytical derivatives propagate from the stable Neo-Hookean, gravity and attachment energies through this embedding into the network readout. The final three descent passes at nine training angles use backtracking to accept only decreases of the mean potential. This refinement fixes the hidden layers and basis. Self-contact influences the initialization when enabled. The differentiable objective excludes contact.

```sh
neural-skin evaluate elbow.nskinproject --energy
neural-skin train elbow.nskinproject --out dynamic.nskinmodel --energy --dynamics --self-contact
neural-skin cloth elbow.nskinproject --out corrected-body --energy --dynamics --self-contact
```

One Apple M5 demo run reduced the mean energy from 4.73959 J to 4.42437 J. Mean surface deviation from the fixed-iteration reference rose to 0.235 mm. Energy minimization and reproduction of the reference serve different goals. Choose the ordinary static fit for close interpolation.

The evaluation report also compares volume ratios for the stationary, hinge and moving regions. Each posed surface is transferred to the same grid relative to dual-quaternion skinning. Regions group tetrahedra by mean moving weight below 0.1, from 0.1 through 0.9, and above 0.9. The ratios use signed tetrahedral volume relative to rest, averaged over the evaluation poses. Missing regions are omitted. These are grid estimates, distinct from the closed-surface volume shown in the viewport.

### References

- [glTF 2.0 geometry and skin semantics](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html)
- [Smith, de Goes and Kim, Stable Neo-Hookean Flesh Simulation](https://graphics.pixar.com/library/StableElasticity/)

In one sample run with energy refinement enabled the hinge volume ratios were 0.875 for linear blending, 0.985 for dual-quaternion blending, 0.967 for the reference and 0.956 for the learned pose. Choose a region and evaluate against its reference before deciding which model to deploy.

## Editor workflow

**Character** selects the driven hinge and preview limits. **Lattice** displays active cells, rigid nodes, interpolated weights and material values. Move the slice slider to expose deeper layers. Adjust the stationary, hinge or moving stiffness multiplier to edit an entire region. Enable **Paint material**, choose a brush radius and multiplier and drag across visible nodes. Painting takes priority over region defaults. Blue denotes softer tissue and coral denotes stiffer tissue. A mark is anchored at a rest-space position in metres, so it follows the body and can be sampled again after a grid-size change. Up to 512 marks are retained per project. Undo reverses a stroke. **Clear paint** restores regional settings.

The solver multiplies each tetrahedron's elastic density and first Piola stress by the mean of its nodal stiffness multipliers. Direct training uses the same field. Each brush mark blends the selected multiplier with the existing field over its outer half-radius. Changing the view alone does not affect the material.

**Solve** compares three synchronized views and measured volume bars. **Train** shows the energy density and volume ratio of each sampled pose, then the coefficient reconstruction error. **Preview** scrubs a complete bend cycle, with optional temporal response and a display-only amplification. **Export** writes the model, runtime folder, corrected body cache or a glTF animation. The standalone glTF bakes sixteen posed targets in a closed loop. It needs no runtime library.

```sh
neural-skin morph elbow.nskinproject --out elbow.gltf
```

## Training records and recovery

The project stores the twelve latest runs, including settings snapshots, chart points, measured comparison values and completion status. The snapshots exclude source-file bytes and earlier runs. Selecting a historical run displays its measurements. **Restore settings** restores its input parameters without replacing the source, and **Export Metrics** writes one JSON object per chart point.

Pause and resume operate at computation boundaries. Cancellation wakes a paused worker. The app records progress in the document at intermediate stages, so a saved unfinished run appears as interrupted on reopening. **Restart run** restores its configuration and repeats the deterministic fit. It does not restore a process or optimizer state. Replacing the imported asset clears its history.

## External contact

In **Solve**, turn on **Sphere probe** to adjust the centre and radius in centimetres. The blue rings show the probe in the reference view. Alternatively, **Import Contacts** loads a JSON array such as [Press.json](../Examples/Press.json). This replaces the previous list and turns the optional probe off. Undo restores those settings. **Clear contacts** removes the list and disables the probe.

```sh
swift build -j 3
cli="$(swift build --show-bin-path)/neural-skin"
mkdir -p build
"$cli" contacts Examples/Sample.nskinproject Examples/Press.json --out build/Press.nskinproject
"$cli" solve build/Press.nskinproject --out build/Press.obj
```

The CLI embeds a case in a copy of the project. A solve applies the list at the selected flexion, writes the OBJ and prints a JSON report with active vertex–collider pairs, maximum penetration in metres, contact energy in joules and uncalibrated force vectors on the colliders in newtons. Repeat with a separate project for another pose. The optional `contactCases` field in a version 1 project is ignored by older readers. By default, external contacts affect the reference pose and OBJ only. The optional precomputed response path below adds dents to Preview and exports a separate runtime table. Training data and the ordinary evaluation remain independent of external colliders.

### Collider input

Each entry needs a unique `name`, a `kind` and a three-number `center`. Coordinates use metres in the posed mesh frame before viewport transforms. A file can contain up to 16 colliders, one million grid values total and 32 MiB of JSON.

| Kind | Additional fields |
| --- | --- |
| `sphere` | Positive `radius` |
| `capsule` | `center` and `end` are the two endpoints. Supply a positive `radius`. |
| `box` | Three positive axis-aligned extents in `halfSize` |
| `grid` | `dimensions` of 2–96 samples per axis, uniform `spacing` and signed `distances` with X varying fastest. The grid is centred on `center`. Boundary values must be nonnegative. |

The solver samples mesh vertices. Thin colliders can pass between vertices. An inside test rejects a buried centre with no surface samples, assuming a closed mesh. Signed distance grids use trilinear interpolation and its derivative inside the domain. Only sphere outlines are drawn. All collider types contribute to the measurements.

### Stored reference solves

`contact-cache` keeps reference solves in a folder, so a later run reads them from disk and solves only what is missing or out of date. Give it the project and a folder that is new, empty or an earlier cache.

```sh
"$cli" contact-cache Examples/Sample.nskinproject --out build/ContactCache --poses 8 \
  --case Examples/Press.json --case Examples/PressBoth.json
```

`--poses N` takes 1 to 64 flexion angles, evenly spaced from rest to the project's flexion. One pose is the flexion itself. Each `--case` file is a collider list in the import format above and becomes one contact case, numbered from zero in the order given. Up to 64 cases are accepted. With no `--case` the project's own probe or imported list is case 0. An empty list is allowed and stores the collider-free solve.

| File | Contents |
| --- | --- |
| `manifest.json` | Format `nskin.contact-cache` version 1, the pose angles in radians, the vertex count and one entry per stored solve. Written last. |
| `contacts/<n>.json` | The collider list of case n. The `contacts` command can import it. |
| `solve.<i>.contact.<n>.d.f32` | Pose i, case n. Three little-endian Float32 values per vertex, in model vertex order. |

Each value is the solver's rest-space displacement in metres. Add it to the bind mesh before dual-quaternion skinning at the pose angle to get the solved surface. Every entry records its contact report and the SHA-256 of its displacement file. It also records a key computed from the mesh, joint, material, painted stiffness, cell size, iteration count, gravity, self-contact setting, pose angle and collider list. Viewport and playback settings are not part of the key.

An entry is reused only when its key matches and its file has the recorded length and hash. A changed pose, collider or solver setting is solved again and replaces that entry. So is a missing, truncated or altered file, which the summary counts under `repaired`. The command prints the number of poses and cases, the solves it ran and reused, the displacement bytes and the largest penetration. It refuses a folder that holds other files and a manifest it cannot read. A buried collider fails by name, as in `solve`, and no manifest is written. The cache is separate from the project file, the app and training.

On the sample arm at 12 iterations, eight poses with the two example cases took 0.28 s for 16 solves on an Apple M5. A second run reused all 16 in under 0.01 s. The 16 files hold 126,720 bytes. Run `swift test -j 3 --filter contactCache` for the checks. A stored entry returns the same bits as a fresh solve, the collider-free case matches the ordinary solve exactly, and a flipped bit, a short file and a deleted file are each solved again to the original bytes.

### Numerical checks and limits

At each vertex use a frictionless penalty of `0.5 k min(d, 0)²` with signed distance d and stiffness `k = 180 E A / h`, where E is Young’s modulus, A is the rest triangle area assigned to the vertex and h is cell spacing. Transfer the gradient through the trilinear bindings and precondition the relaxation using contact stiffness. Check the gradient against finite differences. An empty list must reproduce the original solve exactly.

A local Swift test run measured 0.758 mm maximum penetration on the default sphere and 0.283 mm for opposing capsules at 50 iterations without gravity. These examples meet the 1 mm target. The finite-block force comparison **missed the 15% target**. The fixture uses a 40 mm sphere, 10 mm lattice spacing, 30 kPa material, Poisson ratio 0.35, 80 iterations and a flat finite block. Run `swift test -j 3 --filter sphereOnFlatBlockComparison` to reproduce it.

| Depth | Penalty estimate | Hertz half-space | Relative error |
| ---: | ---: | ---: | ---: |
| 1 mm | 0.711 N | 0.288 N | 146.7% |
| 2 mm | 1.811 N | 0.815 N | 122.1% |
| 3 mm | 3.964 N | 1.498 N | 164.6% |

The finite tethered lattice and discrete samples differ from the elastic half-space assumed by the analytical curve. The test checks finite positive reactions and penetration while reporting the force discrepancy. The forces remain experimental and unsuitable for calibrated coupling to a host simulation.

### Supported-block convergence check

The historical benchmark above places its top surface 0.1 mm above a lattice plane. Cell assignment uses the floor of the coordinate divided by cell size, so a further 9.9 mm of simulated material extends above the contact surface. It also retains the skeleton attachment throughout the interior. Both conditions can make the measured response too stiff.

The independent supported-block fixture uses a 160 × 160 × 80 mm lattice with the same 10 mm cells, material, sphere and penalty. It insets face samples by 1 µm to avoid extraneous cells, checks the occupied extents and clamps only the lowest nodal plane. Its interior has no skeleton attachment. This support option is internal to the benchmark. The app, training and CLI retain the original character solver settings.

Run the extended check with the following command. The ordinary test suite runs the 80-iteration case and retains the historical comparison.

```sh
SKIN_CONTACT_CONVERGENCE=1 swift test -j 3 -c release --filter sphereOnSupportedBlockComparison
```

A local Release run measured the following reactions. Percentages are absolute relative errors from the same analytical half-space curve.

| Depth | Hertz | 80 iterations | 500 iterations | 1,500 iterations |
| ---: | ---: | ---: | ---: | ---: |
| 1 mm | 0.288 N | 0.399 N (38.4%) | 0.359 N (24.7%) | 0.351 N (21.8%) |
| 2 mm | 0.815 N | 1.173 N (43.8%) | 0.909 N (11.4%) | 0.860 N (5.5%) |
| 3 mm | 1.498 N | 2.512 N (67.7%) | 1.954 N (30.4%) | 1.851 N (23.6%) |

At 1,500 iterations only the 2 mm point meets the proposed 15% limit. The analytical contact radius of 6.3–11.0 mm is comparable to one cell. The three cases activate only one, five and five vertices respectively. Maximum penetration stays below 0.017 mm, yet forces still vary with iteration count. This measures iteration sensitivity on a finite block. Spatial convergence and calibrated forces remain open. The test requires exact base fixation, increasing positive finite forces and penetration below 1 mm.

## Contact resolution and block size

The `check-block` diagnostic keeps the 40 mm sphere, 30 kPa modulus, Poisson ratio 0.35, fixed base and unilateral penalty. It solves a quarter of the square block with two symmetry planes and reflects the normal force. The body has no skeleton attachment. The quarter mesh mirrors its tetrahedral diagonals across both planes, so even its uniform grid differs from the 1,500-iteration full-block case. This test leaves that earlier fixture in place.

The block depth is half the side length. The outer cells are 10 mm wide. Along each Cartesian axis only the 20 mm nearest the sphere axis or contact plane are subdivided. Every interface conforms. The contact penalty uses the local spacing. A preconditioned nonlinear conjugate-gradient solve uses the same stress and penalty gradients as the editor, with higher precision for the sphere gap and the [compression barrier](CONTACT_INTERFACE.md#force-calibration). A trial passes only when the residual is below 0.1% of the quarter reaction, penetration is at most 1 mm and the force error is at most 15%. The solver computes the Hertz value only after finding the equilibrium.

```sh
swift build -c release -j 3 --product neural-skin
for width in 160 320; do
  for n in 1 2 4 8; do
    .build/release/neural-skin check-block --subdivisions "$n" --width-mm "$width"
  done
done
.build/release/neural-skin check-block --subdivisions 16 --width-mm 160
SKIN_CONTACT_CONVERGENCE=1 swift test -c release -j 3 --filter sphereOn
```

Hertz predicts 0.288, 0.815 and 1.498 N. The table gives each computed reaction with absolute relative error. Maximum sampled penetration across the table was 0.013 mm.

| Width (mm) | Near-contact spacing (mm) | 1 mm press | 2 mm press | 3 mm press |
| ---: | ---: | ---: | ---: | ---: |
| 160 | 10 | 0.416 N (44.5%) | 0.906 N (11.1%) | 1.912 N (27.6%) |
| 160 | 5 | 0.344 N (19.5%) | 0.964 N (18.2%) | 1.827 N (22.0%) |
| 160 | 2.5 | 0.329 N (14.1%) | 0.940 N (15.3%) | 1.763 N (17.7%) |
| 160 | 1.25 | 0.317 N (10.0%) | 0.923 N (13.2%) | 1.736 N (15.9%) |
| 160 | 0.625 | 0.314 N (8.9%) | 0.917 N (12.5%) | 1.729 N (15.4%) |
| 320 | 10 | 0.402 N (39.6%) | 0.839 N (2.8%) | 1.769 N (18.1%) |
| 320 | 5 | 0.332 N (15.1%) | 0.918 N (12.6%) | 1.693 N (13.0%) |
| 320 | 2.5 | 0.317 N (10.0%) | 0.890 N (9.2%) | 1.646 N (9.9%) |
| 320 | 1.25 | 0.306 N (6.0%) | 0.875 N (7.3%) | 1.622 N (8.2%) |

**The uniform 10 mm target is still open.** The larger domain at 2.5 mm and 1.25 mm local spacing passed all three depths. The smaller domain still missed the deepest point at 0.625 mm. The domain sensitivity is consistent with a finite clamped specimen and an analytical half-space having different boundary conditions. These diagnostic settings do not change character exports or provide physical calibration for a character.

## Precomputed dents

For an optional comparison after lift-off, choose **Dent Release…** in the **Preview** inspector. The [dent release guide](CONTACT_INTERFACE.md) covers the two animated surfaces, CLI diagnostic and C++17 displacement helper. The optional [v4 reaction data](NSKIN_FORMAT.md#version-4--optional-reaction-and-release-data) adds per-handle compliance, frequency and damping. Its [coupling study](CONTACT_INTERFACE.md#point-loads-and-host-coupling) uses a constrained point-load reference. The sphere penalty force comparison above is a separate experiment. Ordinary contact playback remains instantaneous.

Open [Dents.nskinproject](../Examples/Dents.nskinproject) and select **Preview**. **Show handles** draws candidate handles in blue and highlights displacement above 0.2 mm in yellow. In **Solve**, position the sphere or import a contact list. Return to Preview and scrub the joint. **Lattice** and **Preview** let you choose the stationary side, moving side or both, and 3 cm or 2 cm handle spacing. The first preview computes and caches the responses locally. Keep **Precomputed dents** enabled in Export for a [version 3 model](NSKIN_FORMAT.md). The original version 1 and 2 writers remain the default.

```sh
swift build -j 3 -c release
cli="$(swift build -c release --show-bin-path)/neural-skin"
mkdir -p build
"$cli" solve Examples/Dents.nskinproject --out build/Reference.obj
"$cli" dent Examples/Dents.nskinproject --out build/Approximation.obj
"$cli" train Examples/Sample.nskinproject --out build/Dents.nskinmodel --dents
"$cli" check-dents Examples/Sample.nskinproject --out build/Dents.f32
"$cli" check-dents Examples/Sample.nskinproject --patch-out build/Patches.bin --seed 761
clang -std=c99 -O2 Runtime/check_dents.c -o build/check-dents
build/check-dents build/Dents.nskinmodel build/Dents.f32 build/Patches.bin
clang -O2 -fobjc-arc -framework Foundation -framework Metal Runtime/check_metal.m -o build/check-metal
build/check-metal build/Dents.nskinmodel
build/check-metal build/Dents.nskinmodel build/Patches.bin
"$cli" contacts Examples/Dents.nskinproject Examples/PressBoth.json --out build/Both.nskinproject
"$cli" solve build/Both.nskinproject --out build/BothReference.obj
"$cli" dent build/Both.nskinproject --out build/BothApproximation.obj
```

Use `--dynamics --dents` to include the existing temporal pose predictor in a v3 file. The dent itself is instantaneous. The reference contacts, OBJ approximation and test vectors are separate from the trained model. Morph animation and cloth exports omit external dents.

### Response model and host integration

The precomputation samples eligible surface vertices in a seeded order with a minimum separation. It skips vertices closer than 5 cm to the selected joint. This is a coarse region mask on the single hinge. There are at most 256 handles and four million handle–vertex combinations. Consistent surface winding is important for normal direction.

Each handle applies a unit inward normal load to its bound lattice nodes. Twenty-four relaxation steps use the first-order elastic tangent at rest, material painting and the skeleton attachment. The response is normalised by inward displacement at its handle. Values below 1% of peak magnitude are dropped. A small matrix records how each response moves every other handle.

For a runtime contact, supply the surface position in metres, outward unit surface normal and requested indentation up to 2 cm. The C99 helper `nskin_contact_unpose` locates the nearest posed vertex and reverses its blended rotation. The Swift example picks the deepest sampled vertex per collider and caps its input depth at 2 cm. Both paths select a nearby handle whose normal is within 60°. Repeated handles retain the deepest request. Unsupported contacts are counted. A pivoted solve finds the amplitudes for up to eight handles.

Call `nskin_contacts_apply` with rest-space inputs and caller-owned storage for three floats per vertex. Check its return value. Models with zero handles can still skin normally. Supply the displacement to `nskin_apply_dented` or dispatch `nskin_add_dents` before `nskin_apply` in Metal. The sparse solve runs on the CPU and Metal adds its expanded result to a copy of the rest buffer. The coefficients have units of displacement. This path does not produce calibrated forces.

### Sphere footprints

Import [PressBoth.json](../Examples/PressBoth.json) into **Solve** on the Dents example. Select **Preview** to compare the two pads pressing opposite sides of the arm. The example starts with 16 vertex–sphere pairs and two active handles. The nonlinear reference reports pairs after relaxation, so its count can differ.

For one to eight spheres, Preview and the dent command use the deepest **eligible** vertex of each sphere. If the deepest penetration lies inside the joint exclusion zone, another sample under the pad can still activate a valid handle. A sphere with no eligible vertex is rejected. Mixed shapes, non-spherical probes and lists longer than eight retain the point approximation.

The sparse solve supplies the surrounding deformation. Within each accepted footprint, the runtime projects all initially penetrating samples through their precomputed eight-node trilinear stencils. It performs ten simultaneous updates in posed space. At each node the update is the accumulated weighted outward penetration vector minus 0.042 times the current shift, divided by the sum of active weights plus 0.30. These empirical regularizers damp overshoot on the sample arm. Each step is limited to 12% of one cell and nodal shifts to 20 mm. The runtime inverse-rotates the interpolated shift at each vertex, retaining the point field in proportion to the stencil weight outside the footprint. No tetrahedral stress or reference solve runs during playback.

For C99 hosts include [nskin_patches.h](../Runtime/nskin_patches.h) alongside the existing runtime. Call nskin_patch_prepare once with the project cell size in metres (0.02 here) and one binding per vertex. Allocate the returned number of scratch nodes and up to eight scratch pairs per vertex. The sample C implementation caps its dense grid at one million nodes. A zero return indicates unsupported input. Call nskin_spheres_apply with the undented posed XYZ array, spheres in posed metres, prepared rows and separate displacement storage. Apply that output just like the point buffer. The existing v3 bytes do not store the cell size. Supply it alongside the asset.

### Measurements and limits

A Release run on an Apple M5 compared 100 poses of the 660-vertex arm against the independent 12-iteration nonlinear tetrahedral reference. Seed 761 generated one to four 35 mm spheres per pose at nominal depths from 1 to 20 mm. Both methods use the same reference and the same 2,128 initially covered vertices across 66,000 samples. The contact mask includes rejected probes and counts overlapping vertices once. The point method used 247 active constraints and rejected one contact. The footprint method used 248 and rejected none. The unchanged 77 handles add 87,808 bytes, about 1,140 bytes per handle.

| Vertex sample | Mean distance | 95th percentile |
| --- | ---: | ---: |
| Point method, entire surface | 0.228 mm | 1.207 mm |
| Point method, inside a probe | 3.382 mm | 9.581 mm |
| Footprint, entire surface | 0.094 mm | 0.552 mm |
| Footprint, inside a probe | 0.651 mm | 1.504 mm |
| Depth 1–10 mm, inside a probe | 0.367 mm | 0.880 mm |
| Depth 11–20 mm, inside a probe | 0.737 mm | 1.668 mm |
| Depth 1–10 mm, all vertices | 0.037 mm | 0.207 mm |
| Depth 11–20 mm, all vertices | 0.152 mm | 0.764 mm |
| Within 8 cm of the joint | 0.112 mm | 0.655 mm |
| At least 8 cm from the joint | 0.088 mm | 0.520 mm |

Repeat the same commands with seed 3917 or 246801. Contact p95 was 1.616 mm and 1.494 mm respectively, compared with 11.340 mm and 9.397 mm for point loads. The proposed 3 mm threshold holds for the tested spherical footprints. Point loads alone miss it. These probes are centred on handle normals of one synthetic arm. The local projection ignores new collisions after the initial sample, and nearby surfaces can share a stencil. The [next section](#other-limbs-capsule-probes-and-deeper-presses) repeats the comparison on other synthetic limbs and finds misses. Imported rigs, other grid scales and general shape mixtures require separate validation. The reference has its own force error and no calibration is implied.

### Other limbs, capsule probes and deeper presses

`check-rigs` repeats the comparison on four synthetic single-hinge limbs, with one extra run that presses capsules into the arm. It needs no project.

```sh
"$cli" check-rigs
"$cli" check-rigs --iterations 80
SKIN_RIG_STUDY=1 swift test -c release -j 3 --filter precomputedDentsOnOtherRigsAndDepths
```

| Fixture | Shape | Vertices | Handles |
| --- | --- | ---: | ---: |
| arm | The sample arm, 108 mm thick | 660 | 77 |
| thigh | 440 mm long, 156 mm thick, handles on the moving side | 1,036 | 68 |
| calf | 420 mm long, tapering from about 121 mm to about 80 mm thick | 726 | 87 |
| slab | 460 mm long, 100 mm thick and 200 mm wide with flattened sides, handles on the moving side | 1,056 | 77 |

Each fixture uses the default 2 cm cells, 30 kPa material and 3 cm handle spacing. It trains its own corrective model. Seeds 761, 3917 and 246801 give 300 poses per fixture with one to four probes each. Sphere probes have a 35 mm radius. Capsule probes have a 30 mm radius and 50 mm between end centres, and lie along the limb. Nominal depth runs from 1 to 30 mm. The runtime accepts at most 20 mm, so the last column shows deeper requests clamped to 20 mm. `--seed N` runs one seed and `--iterations N` sets the relaxation steps of the reference and training solves, from 1 to 80.

The table gives the 95th percentile distance in millimetres between the sphere footprint method and the nonlinear reference, over vertices that start inside a probe. Bold values are below the proposed 3 mm.

| Fixture and reference | 1–5 mm | 6–10 mm | 11–15 mm | 16–20 mm | 21–30 mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| arm, 12 iterations | 3.08 | **0.79** | **0.98** | **1.60** | 3.76 |
| thigh, 12 iterations | 4.89 | **1.52** | **2.03** | 3.88 | 7.25 |
| calf, 12 iterations | 3.00 | **1.50** | **1.43** | **2.15** | 4.41 |
| slab, 12 iterations | 3.73 | **1.28** | 3.02 | **2.65** | 5.71 |
| arm with capsules, 12 iterations | 15.07 | 10.84 | 13.12 | 16.11 | 20.18 |
| arm, 80 iterations | 7.82 | **1.34** | **2.12** | 3.92 | 9.20 |
| thigh, 80 iterations | 16.01 | **2.56** | 5.89 | 11.02 | 15.21 |
| calf, 80 iterations | 8.68 | 4.19 | **2.54** | 5.65 | 9.93 |
| slab, 80 iterations | 9.24 | **2.30** | 4.19 | 4.96 | 10.71 |
| arm with capsules, 80 iterations | 16.92 | 10.90 | 13.55 | 17.11 | 25.03 |

**The 3 mm target does not hold across these fixtures.** Against the default 12-iteration reference the arm and the calf pass from 6 to 20 mm. The thigh misses at 16–20 mm and the slab at 11–15 mm. Every fixture misses at 1–5 mm and beyond the 20 mm cap. The footprint method still beats the point method in every sphere cell. The point method's 95th percentile ranges from 4.16 to 18.89 mm at 12 iterations. Capsules get no footprint refinement and miss at every depth. Between 1.5% and 4.0% of capsule contacts up to 20 mm were rejected, and 27% beyond it. No sphere contact was rejected.

**The reference is not converged for the deeper presses.** It leaves more than 1 mm of penetration in most poses. Of the 300 poses per fixture, the number with at most 1 mm left was as follows.

| Reference | Fixture | 1–5 mm | 6–10 mm | 11–15 mm | 16–20 mm | 21–30 mm |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 12 iterations | arm | 45 / 51 | 15 / 51 | 5 / 51 | 0 / 48 | 0 / 99 |
| 12 iterations | thigh | 41 / 51 | 11 / 51 | 2 / 51 | 0 / 48 | 0 / 99 |
| 12 iterations | calf | 42 / 51 | 15 / 51 | 1 / 51 | 1 / 48 | 0 / 99 |
| 12 iterations | slab | 35 / 51 | 23 / 51 | 8 / 51 | 0 / 48 | 0 / 99 |
| 80 iterations | arm | 46 / 51 | 21 / 51 | 7 / 51 | 0 / 48 | 0 / 99 |
| 80 iterations | thigh | 43 / 51 | 16 / 51 | 7 / 51 | 3 / 48 | 0 / 99 |
| 80 iterations | calf | 45 / 51 | 23 / 51 | 10 / 51 | 2 / 48 | 1 / 99 |
| 80 iterations | slab | 42 / 51 | 29 / 51 | 16 / 51 | 4 / 48 | 13 / 99 |

Over only those poses, the 12-iteration footprint percentile was 0.47–1.00 mm at 1–5 mm, 0.66–1.41 mm at 6–10 mm and 0.94–1.69 mm at 11–15 mm across the four limbs. The misses at 1–5 mm therefore come from the few poses whose reference stayed unresolved. At 80 iterations the same subset gave 0.69–3.07 mm, 1.11–2.25 mm and 1.67–2.46 mm, with the slab above 3 mm at 1–5 mm. Too few deeper poses resolved to report.

The agreement at 12 iterations is partly agreement between two under-relaxed solutions. The larger errors at 80 iterations are the better estimate of the approximation error, and they are still measured against a reference that misses its own 1 mm penetration target in most presses deeper than 10 mm. A converged contact reference for 10–20 mm presses is needed before the dent accuracy at those depths can be stated. Raising the 20 mm cap is not supported by these results. The three-seed run took 5.8 s at 12 iterations and 12.6 s at 80 on an Apple M5 that was also running other builds.

The Swift point solve averaged 1.83 µs over 500 repetitions excluding detection and skinning. Eight 10 mm presses at zero flexion took 33.19 µs per pose across 100 repetitions, including collision detection, 64 footprint pairs and skinning with cached model predictions. The Metal addition and skinning passes took 18.41 µs for the eight-point case and 18.51 µs for the default sphere sweep after warm-up. Both GPU measurements start with a prefilled buffer. Across the three 100-pose sweeps the maximum Swift–C displacement component difference was 6.52 × 10⁻⁹ m. The largest C–Metal posed component difference was 4.48 × 10⁻⁸ m.
