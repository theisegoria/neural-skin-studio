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

## Precomputed dents

Open [Dents.nskinproject](../Examples/Dents.nskinproject) and select **Preview**. **Show handles** draws candidate handles in blue and highlights displacement above 0.2 mm in yellow. In **Solve**, position the sphere or import a contact list. Return to Preview and scrub the joint. **Lattice** and **Preview** let you choose the stationary side, moving side or both, and 3 cm or 2 cm handle spacing. The first preview computes and caches the responses locally. Keep **Precomputed dents** enabled in Export for a [version 3 model](NSKIN_FORMAT.md). The original version 1 and 2 writers remain the default.

```sh
swift build -j 3 -c release
cli="$(swift build -c release --show-bin-path)/neural-skin"
mkdir -p build
"$cli" solve Examples/Dents.nskinproject --out build/Reference.obj
"$cli" dent Examples/Dents.nskinproject --out build/Approximation.obj
"$cli" train Examples/Sample.nskinproject --out build/Dents.nskinmodel --dents
"$cli" check-dents Examples/Sample.nskinproject --out build/Dents.f32
clang -std=c99 -O2 Runtime/check_dents.c -o build/check-dents
build/check-dents build/Dents.nskinmodel build/Dents.f32
clang -O2 -fobjc-arc -framework Foundation -framework Metal Runtime/check_metal.m -o build/check-metal
build/check-metal build/Dents.nskinmodel
```

Use `--dynamics --dents` to include the existing temporal pose predictor in a v3 file. The dent itself is instantaneous. The reference contacts, OBJ approximation and test vectors are separate from the trained model. Morph animation and cloth exports omit external dents.

### Response model and host integration

The precomputation samples eligible surface vertices in a seeded order with a minimum separation. It skips vertices closer than 5 cm to the selected joint. This is a coarse region mask on the single hinge. There are at most 256 handles and four million handle–vertex combinations. Consistent surface winding is important for normal direction.

Each handle applies a unit inward normal load to its bound lattice nodes. Twenty-four relaxation steps use the first-order elastic tangent at rest, material painting and the skeleton attachment. The response is normalised by inward displacement at its handle. Values below 1% of peak magnitude are dropped. A small matrix records how each response moves every other handle.

For a runtime contact, supply the surface position in metres, outward unit surface normal and requested indentation up to 2 cm. The C99 helper `nskin_contact_unpose` locates the nearest posed vertex and reverses its blended rotation. The Swift example picks the deepest sampled vertex per collider and caps its input depth at 2 cm. Both paths select a nearby handle whose normal is within 60°. Repeated handles retain the deepest request. Unsupported contacts are counted. A pivoted solve finds the amplitudes for up to eight handles.

Call `nskin_contacts_apply` with rest-space inputs and caller-owned storage for three floats per vertex. Check its return value. Models with zero handles can still skin normally. Supply the displacement to `nskin_apply_dented` or dispatch `nskin_add_dents` before `nskin_apply` in Metal. The sparse solve runs on the CPU and Metal adds its expanded result to a copy of the rest buffer. The coefficients have units of displacement. This path does not produce calibrated forces.

### Measurements and limits

A Release run on an Apple M5 compared 100 seeded poses of the 660-vertex arm against the finite-iteration reference solver. Each pose used one to four spherical probes at nominal depths from 1 to 20 mm. The default 77 handles added 87,808 bytes, about 1,140 bytes per handle. The run used 247 active constraints across the poses and rejected one contact.

| Vertex sample | Mean distance | 95th percentile |
| --- | ---: | ---: |
| Entire surface | 0.228 mm | 1.207 mm |
| Inside a probe before correction | 3.382 mm | 9.581 mm |
| Depth 1–10 mm, all vertices | 0.063 mm | 0.219 mm |
| Depth 11–20 mm, all vertices | 0.393 mm | 2.334 mm |
| Within 8 cm of the joint | 0.296 mm | 1.577 mm |
| At least 8 cm from the joint | 0.202 mm | 1.108 mm |

The whole-surface p95 meets the proposed 3 mm target. **Directly contacted vertices exceed it.** Sparse point loading cannot reproduce the complete area pressed by a broad collider, and linearisation loses accuracy at larger depths. The reference has its own documented force error. Use the comparison to inspect visual approximation only.

For eight contacts the Swift solve averaged 1.53 µs across 500 repetitions, excluding collision detection, precomputation and skinning. With a prefilled displacement buffer, the combined Metal addition and skinning passes averaged 18.45 µs over 12 command buffers after warm-up. Peak Swift–C displacement difference was 4.66 × 10⁻¹⁰ m. The C and Metal outputs differed by at most 3.73 × 10⁻⁸ m across 13 poses. These measurements apply to this fixture and machine.
