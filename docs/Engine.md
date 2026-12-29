# Pose-dependent skin correctives

The built-in arm is a closed, generated test mesh with a single elbow hinge. Scrub the playhead to move between relaxed and flexed poses. Change the maximum angle, Young’s modulus, Poisson ratio, gravity, cell spacing or solver iterations to compare the reference solve, linear blend skinning, dual quaternion skinning, the lattice and learned deformation.

## Input and scope

Load a self-contained glTF 2.0 or GLB file with a skinned triangle mesh, POSITION, JOINTS_0 and WEIGHTS_0 attributes. The editor and CLI search the [default scene](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#scenes), including nested groups, and choose the first skinned mesh in file node order. Import fails if the declared scene has invalid roots, contains no skinned mesh or excludes any of the selected skin’s joints. Without an explicit default scene, the importer searches all nodes in file order.

If the default scene selects a different rig from earlier versions, new projects store `defaultSceneSkin`. Older projects keep their original rig when reopened or reimported unchanged, so paint and contacts stay attached to the same vertices. Import the file into a new project to switch to the default scene. Reopen that project with this version or newer.

New imports combine every triangle primitive of the selected skinned mesh. Parts that share position and skin accessors reuse their vertices. Parts with different influences keep separate vertices. Materials themselves are not imported.

Each part can use indexed or unindexed [triangle lists, strips or fans](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#meshes). The importer expands strips and fans into triangle lists for preview, volume measurements, cloth caches and glTF export. It preserves the winding of each face and skips faces with repeated indices in strips and fans. Each part must yield at least one triangle. The 150,000-triangle limit applies across all parts after expansion, including skipped faces.

Only vertices used by the expanded faces of a strip or fan contribute to the lattice. A single triangle list keeps its original vertex IDs for compatibility with saved projects.

Select a joint by its index in the skin’s joint array. The tool combines influences from that joint and its descendants and rotates the resulting subtree around the bind pivot on the selected mesh-space axis. Other joints remain at bind. For a meaningful result choose a joint with both moving and stationary neighbours. Import selects joint 1 by default, or joint 0 for a single-joint skin.

Projects with multiple imported parts store the optional `allSkinPrimitives` flag. Earlier projects keep their original first primitive when reopened or reimported unchanged, protecting saved paint, contacts and training results. Import the source into a new project to include the remaining parts. Use this version or newer to reopen combined meshes.

For combined meshes, the 50,000-vertex limit counts rows referenced by triangles in each distinct combination of positions and skin influences. Two parts with different weights can each use half of a shared 30,000-row position buffer and fit as 30,000 vertices. If both use the whole buffer, they need 60,000 vertices and the import stops. Each position accessor still has a 50,000-row limit. Triangle order follows the source file even when material parts alternate between skin weights.

For rigs with more than four influences per vertex, keep each additional `JOINTS_n` and `WEIGHTS_n` pair numbered consecutively. The importer adds up all sets before normalizing each vertex, including weights on descendants. It reads float or normalized unsigned 8-bit and 16-bit weights. Joint indices use unsigned 8-bit or 16-bit integers. Each pair provides four slots per vertex, with limits of 1,024 pairs and 16 million slots per mesh. Reopen and re-export older projects that used additional sets to include those influences in the runtime.

If a closed rig showed **Open mesh** along a texture seam, reopen the project to recalculate the weights. The importer sums influences in double precision before rounding the normalized result to a single-precision weight. This keeps small contributions from disappearing when the two sides list the same bones in different orders. Genuinely different weights can still split the seam.

The editor checks the rig before replacing the current character. In Character, type the zero-based joint index or step through the imported skin. Indices above 255 are supported within the 4,096-node scene limit. Older versions cannot open projects saved with an index above 255. Reset keeps the selected joint on imported characters. Reimporting the same bytes keeps the selected joint, material paint, contacts and training records. A different rig starts with fresh paint, contacts and training history, even when the file name is unchanged.

The importer reads [sparse glTF accessors](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#sparse-accessors) for positions, joint indices, weights, triangle indices and inverse bind matrices. A sparse entry replaces the whole element. Unlisted entries keep their base values, or zero when the sparse accessor has no base. Sparse indices must increase strictly and stay within the accessor. Sparse inverse bind arrays may contain up to 4,096 matrices. External and compressed buffers remain unsupported.

This implementation studies one hinge at a time. It does not provide a general multi-joint physiological model. Use centimetre-scale cells on meshes in metres. Vertex and lattice limits are 50,000 vertices and 10,000 cells. Mesh signed volume comparisons require closed, consistently wound geometry.

## Reference solver

The sampled surface seeds occupied cells. Vertical spans are filled and each cell is divided into six tetrahedra. Trilinear bindings transfer nodal corrections to the mesh surface. A fixed pivot permits direct evaluation of the normalized dual-quaternion blend. The solver starts from that pose, applies gravity and a bone-weighted elastic attachment, and relaxes the tetrahedral field with bounded gradient steps.

Interior nodes inherit joint weights from directly bound nodes through the six grid neighbours. Each layer averages the previous layers in a fixed order, so two influences reaching a node together both contribute. Propagation continues through the entire filled column. Earlier builds stopped after 16 layers and could leave the middle of a rigid part stationary. Rebuild affected training runs, models and cloth caches to pick up the corrected motion and regional stiffness.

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

`train` refuses an output that already exists. Add `--force` to replace that model. Use `neural-skin import arm.glb --out arm.nskinproject` for an external rig. Evaluation measures the three methods against reference solves at twelve intermediate angles, with mean and 95th-percentile vertex error, serialized bytes and prediction latency. These are interpolation tests on the selected hinge.

### Guarded training

The default fit uses the project's relaxation steps, twelve on the sample. To check whether the reference itself has settled, open **Solve**, enable **Convergence study**, then **Penalize compression**. These controls affect the window only. To fit and export the tighter poses, enable **Guard volume during training** in **Train** or **Export**. This second choice is saved in the project as `values.guardedTraining` and travels with run history. Leave **Self-contact** off for this method.

```sh
swift build -c release --product neural-skin
cli=.build/release/neural-skin
out=$(mktemp -d)
"$cli" solve Examples/Dents.nskinproject --out "$out/pose.obj" --guard-volume
"$cli" train Examples/Sample.nskinproject --out "$out/arm.nskinmodel" --guard-volume
"$cli" evaluate Examples/Sample.nskinproject --guard-volume
"$cli" check-rigs --guard-volume --only arm --seed 761
SKIN_GUARDED_STUDY=1 swift test -c release --filter guardedTrainingStudy
```

The trainer and its twelve held-out poses exclude probes, capsules and all imported contact cases. The separate dent response still handles contacts at runtime. The new flag also works with `dent`, `cloth` and `morph`. The guarded solve includes any colliders supplied to `solve`. The original `solve --converged` keeps its original potential.

Each guarded reference starts with 80 relaxation steps without external contacts. A double-precision minimization then uses the ordinary [convergence limits](#converged-contact-reference) and an extra energy per unit rest volume. For a tetrahedron with signed volume ratio J and K = λ + μ, the extra density is zero above 0.20 and −10 K (J − 0.20)² log(J / 0.20) from 0.08 to 0.20. Below 0.08 its quadratic Taylor continuation keeps the value and first two derivatives finite, including for an inverted initial pose. The same function contributes to optional readout refinement. The CLI reports its constants under `convergence.volumePenalty`.

An earlier quadratic penalty still allowed an inverted cell on the slab. Rejecting every nonpositive trial with an unmodified logarithm stalled at 129.37° on the arm. The continued form can recover from an inverted starting state. It is a soft penalty. The trainer therefore rejects a final reference with any inverted tetrahedron or a missed residual limit. The Solve window reports those conditions separately. The checks apply to lattice targets. They give no guarantee about intermediate solver steps, the learned surface between samples or the runtime under arbitrary loads.

#### Held-out surface error

Both models were evaluated against **the same guarded, collider-free reference** at twelve interleaved angles after fitting 49 angles from 0° to 135°. Each row pools vertex distances over those twelve poses. The last columns show the lowest signed volume ratio across all tetrahedra and poses in each reference set.

| Synthetic rig | Default fit p95 (mm) | Guarded fit p95 (mm) | Minimum J, training | Minimum J, held out |
| --- | ---: | ---: | ---: | ---: |
| Arm | 1.6618 | 0.0253 | 0.1177 | 0.1353 |
| Thigh | 4.1433 | 0.0951 | 0.0745 | 0.1107 |
| Calf | 2.4006 | 0.0903 | 0.1174 | 0.1195 |
| Slab | 3.2493 | 0.0783 | 0.0791 | 0.1293 |

All 244 distinct reference poses met the relative residual limit of 0.0001 with positive volumes. At 2.3 rad the original converged arm had three inverted cells and minimum J −0.105. The guarded arm had none and minimum J 0.144. The sample's twelve-step raw solve differed from the guarded reference by as much as 13.558 mm. `evaluate --guard-volume` records that distance and its p95 alongside the fit scores. These measurements compare numerical models on synthetic meshes. They do not measure tissue realism or solve the separate problem of deep dents.

The static arm export remained 566,516 bytes. The C99 example loaded the guarded static, dynamic and dent models. The ordinary static export retained its previous digest separately in Debug and Release. Compare hashes within the same build configuration.

#### Loaded poses after guarded training

Run `neural-skin check-rigs --guard-volume --seed 761` for all five probe and rig combinations. This uses the same penalty for training and contact reference solves. The contact response itself is unchanged. The study uses 100 poses per row. Of 500 loaded comparisons, nine missed a convergence limit. The lowest observed loaded volume ratio was 0.044. Two thigh poses required a probe shift over 2 mm, with a maximum of 3.813 mm. All other rows stayed below 2 mm.

Each cell gives **dent p95 in mm** on the [comparable subset](#against-the-converged-reference), followed by the number of eligible poses. A pose qualifies when both solves meet their limits, the probe stays near its intended patch and the positional shift is at most 2 mm.

| Rig and probe | 1–5 mm (17) | 6–10 mm (17) | 11–15 mm (17) | 16–20 mm (16) | 21–30 mm (33) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Arm, sphere | 1.037 (15) | 1.774 (14) | 3.249 (17) | 4.228 (12) | 12.273 (23) |
| Arm, capsule | 1.655 (15) | 2.799 (12) | 4.175 (15) | 6.530 (12) | 26.268 (21) |
| Thigh, sphere | 1.110 (13) | 2.302 (13) | 4.056 (16) | 5.574 (9) | 14.631 (23) |
| Calf, sphere | 1.035 (14) | 2.408 (16) | 3.739 (15) | 5.019 (13) | 12.757 (29) |
| Slab, sphere | 1.512 (15) | 2.519 (16) | 4.165 (15) | 4.803 (11) | 12.828 (28) |

The comparable subset still misses the 3 mm goal beyond 10 mm in every row. Including contacts that cover another part of a folded limb can raise the error even at shallow depths. For example, the full calf set at 6–10 mm reaches 17.846 mm p95. The runtime continues to cap requests at 20 mm.

### Local elastic dents

The [posed extension](PosedStudy.md) uses the bent lattice from guarded training. The original rest-space option described here remains available and uses the smaller NSKP v1 table.

Open [Dents.nskinproject](../Examples/Dents.nskinproject), choose **Preview** and enable **Refine dents with elasticity** under **Precomputed dents**. This project setting, `values.elasticDents`, changes how the patch moves after the network predicts a pose. You can switch it on and off without training again. It works with one to eight spheres and capsules. A box, grid or longer list uses the original point loads. Pause playback to **Export Pose…**. The OBJ contains the displayed skin in metres, including the displayed animation and corrective strength. It omits the camera, display rotation and guides.

Use these commands from the repository root. The CLI uses the project's flexion and the static model at normal strength. To compare OBJ files directly, set the same angle in Preview and turn off temporal correction and exaggeration.

```sh
swift build -c release -j 3 --product neural-skin
cli="$(swift build -c release --show-bin-path)/neural-skin"
mkdir -p build
"$cli" dent Examples/Dents.nskinproject --out build/elastic.obj --guard-volume --elastic-dents
"$cli" check-rigs --guard-volume --elastic-dents --seed 142857 > build/elastic-142857.json
"$cli" check-rigs --guard-volume --elastic-dents --seed 22877 > build/elastic-22877.json
```

**How the patch moves.** The ordinary footprint projects penetrating samples outward. Removing its regularization reduced the gaps in a pilot but made the error in enclosed volume worse. The optional solve instead balances pressure, shear and attachment over the two rings of tetrahedra touching the sampled footprint. Each vertex's inverse skin rotation brings its probe into the rest frame. The closest point on a capsule is recomputed after each update. The pose predictor and sparse handle solve stay unchanged. The handle field supplies any part of a vertex stencil outside the patch.

The solver uses the stable Neo-Hookean stress divided by λ + μ. The shear coefficient is 1 − 2ν. Painted stiffness and the original attachment weights apply locally. Forty damped iterations use a diagonal scale of 16 times the normalized nodal mass, contact weight 16 and momentum 0.65. After twelve steps, and then every four, each contact multiplier accumulates 0.45 times its signed penetration and stays nonnegative. Steps are bounded to 12% of a cell and internal node offsets to 27 mm. The extra internal travel lets trilinear interpolation represent a deep dent. The surface adjustment in the patch remains bounded to 20 mm.

This short solve freezes the unloaded rotation and starts at rest strain. It uses only the initially covered vertices and has no convergence guarantee. The guarded, fully posed reference uses a separate minimization with a compression penalty. Comparing them tests an approximation to that numerical reference. It cannot establish accuracy against human tissue.

#### Paired checks on unseen contacts

The development sweep used seed 761. For each independent seed above, the study generated 100 poses per rig and probe combination. Each pair uses one fitted model, the same pose, probes, initially covered vertices and loaded and unloaded reference solves. The two methods differ only in the footprint solve. The [existing inclusion rule](#against-the-converged-reference) is unchanged. A comparable pose must pass both reference tolerances, have no remote cover and require at most a 2 mm shift at the probe. The full-set columns keep the other poses.

Each reported p95 is the distance between the two **changes in position** caused by loading, pooled over the initially covered vertices within one rig and depth interval. Volume error is the absolute difference between the predicted and reference changes in enclosed mesh volume, divided by rest volume and averaged over poses. This surface measure is distinct from the minimum tetrahedral volume ratio in the reference. Use a closed, consistently wound mesh to interpret enclosed volume.

Download [all 50 groups as CSV](ElasticStudy.csv), including the failed and excluded cases. The columns below give the original footprint p95 → local elastic p95 in millimetres. Parentheses show the fraction of comparable poses. The 11–20 mm range is where all five of the earlier guarded comparisons exceeded the 3 mm goal.

**Seed 142857**

| Rig, probe | 11–15 mm comparable | 11–15 mm all | 16–20 mm comparable | 16–20 mm all |
| --- | ---: | ---: | ---: | ---: |
| Arm, sphere | 4.19 → 2.25 (14/17) | 12.14 → 11.27 | 5.11 → 2.19 (12/16) | 8.09 → 12.67 |
| Arm, capsule | 8.84 → 7.98 (13/17) | 15.59 → 11.20 | 13.63 → 12.56 (13/16) | 18.95 → 18.12 |
| Thigh, sphere | 3.91 → 2.42 (15/17) | 6.22 → 3.80 | 6.94 → 3.79 (14/16) | 7.15 → 3.60 |
| Calf, sphere | 3.64 → 1.91 (16/17) | 3.58 → 1.93 | 5.37 → 2.17 (15/16) | 5.43 → 2.26 |
| Slab, sphere | 3.15 → 1.21 (13/17) | 16.04 → 7.81 | 5.28 → 1.25 (13/16) | 5.28 → 2.03 |

Across all 165 deep presses in the table, mean volume error changed from 0.321% to 0.218% of rest volume. For the 138 comparable poses it changed from 0.243% to 0.161%. The number of groups below 3 mm rose from 0 to 7 of ten on the comparable subset and from 0 to 3 of ten on the full set.

The improvement is uneven. For seed 142857, the 16–20 mm arm sphere's full-set p95 worsened from 8.09 to 12.67 mm even as its comparable subset improved. The thigh's mean volume error in that interval increased from 0.109% to 0.174%. The arm capsule still missed both deep-contact targets. Across all 500 poses, 75 had remote coverage, two had excessive shifts and four missed reference convergence. These categories can overlap. The 21–30 mm group exceeded the 20 mm displacement budget and missed the target on all five rigs.

**Seed 22877**

| Rig, probe | 11–15 mm comparable | 11–15 mm all | 16–20 mm comparable | 16–20 mm all |
| --- | ---: | ---: | ---: | ---: |
| Arm, sphere | 3.04 → 0.66 (16/17) | 7.17 → 3.11 | 4.33 → 0.67 (14/16) | 4.51 → 1.14 |
| Arm, capsule | 3.85 → 1.18 (15/17) | 7.92 → 7.40 | 7.37 → 3.19 (14/16) | 7.36 → 3.13 |
| Thigh, sphere | 4.00 → 2.04 (14/17) | 8.85 → 3.93 | 6.30 → 2.48 (15/16) | 5.97 → 2.60 |
| Calf, sphere | 4.46 → 2.34 (14/17) | 10.98 → 7.38 | 5.22 → 1.93 (13/16) | 6.85 → 5.50 |
| Slab, sphere | 4.92 → 3.02 (16/17) | 4.90 → 2.94 | 5.36 → 2.18 (15/16) | 6.78 → 4.06 |

Across all 165 deep presses in the table, mean volume error changed from 0.274% to 0.149% of rest volume. For the 146 comparable poses it changed from 0.260% to 0.142%. The number of groups below 3 mm rose from 0 to 8 of ten on the comparable subset and from 0 to 3 of ten on the full set.

The second seed has 59 poses with remote coverage, one excessive shift and five missed convergence limits. One reference pose in the 21–30 mm capsule group contained an inverted element, with minimum signed ratio −0.032. The nominally shallow 1–5 mm calf group shows why the unfiltered results matter. Its full-set p95 increased from 37.72 to 48.54 mm even though the comparable group improved. A probe placed near a fold can cover tissue far away in the rest mesh.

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

Preview and glTF export interpolate the dynamic correction between adjacent 60 Hz samples, including the transition from the last sample back to the first. At a sample time they use the same correction as the corrected body cache. Re-export existing dynamic glTF clips to update keys that fall between samples.

Allocate one zero-initialized `nskin_state` per character and call `nskin_motion_weights` each tick. Use `nskin_apply` or the Metal kernel with those coefficients. The stateless `nskin_weights` entry remains valid for sampling the static component. Version 2 appends ASCII GRU1, 24 × 48 gate coefficients (seven inputs, sixteen prior state values and bias), then a 17 × 48 linear readout. Both matrices have row-major Float32 layout.

```sh
neural-skin cloth elbow.nskinproject --out elbow-surface
```

This emits a fresh directory with `manifest.json`, a frame-major `body.vertices.f32` stream of XYZ samples at 60 Hz, and a fixed `body.triangles.u32` index stream. Each vertex and each triangle occupies exactly 12 bytes, with three little-endian 32-bit values and no padding. Both the app and CLI reject invalid indices, changes in vertex count and non-finite coordinates before publishing the folder. The manifest is written last and records coordinate units, counts and whether dynamics were active. The cache is an interchange artifact for a cloth adapter. No direct garment simulation is performed here.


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

Use **Joint limits** to set the minimum and maximum angles. The cycle starts at the requested flexion capped by the maximum, reaches the minimum halfway through, then returns to the starting pose. If the upper endpoint falls below the minimum, the joint stays at the minimum. Preview, volume curves, dynamic response, corrected body caches and glTF animations use the same range. Training still covers the full 0°–135° range.

The two volume curves share a vertical scale. The horizontal guide marks 100% of the rest volume. Drag the playhead to compare the interpolated percentages for linear blend and dual-quaternion skinning. The measurement uses double-precision triangle edges so that a large coordinate offset does not erase small face areas. Imported and posed vertices still use 32-bit coordinates. For very fine detail, keep the mesh close to its local origin.

**Open mesh** replaces the whole-surface percentages and curves if the combined mesh has a boundary, inconsistent face winding, an edge shared by more than two faces or less than 10⁻¹⁰ m³ of rest volume. Exact duplicate positions along a texture or normal seam count as one vertex when their selected joint weights also match. A joint change can therefore change the result. This check does not detect self-intersections. You can continue to scrub the pose and compare the lattice regions in Solve.

```sh
neural-skin morph elbow.nskinproject --out elbow.gltf
neural-skin morph elbow.nskinproject --out elbow.glb
```

Choose **Animated glTF** for JSON with embedded base64 data or **Animated GLB** for a
[binary glTF 2.0 file](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#glb-file-format-specification).
Both contain the same geometry, weights and key times. Re-export older `.glb` files
that contain JSON if a viewer expects the binary container.

The self-contained glTF stores a base mesh and 16 position targets, with a final key that closes the loop.
Each target stores displacements from the base. The exporter checks the vertex counts, triangle indices,
cycle duration and finite coordinates before replacing an existing file.

## Training records and recovery

The project stores up to twelve recent runs, including settings snapshots, chart points, measured comparison values and completion status. The snapshots exclude source-file bytes and earlier runs. Selecting a historical run displays its measurements. **Restore settings** restores its input parameters without replacing the source, and **Export Metrics** writes one JSON object per chart point.

Contact grids use compact JSON in new snapshots. Ordinary settings must fit below 8 MiB. A snapshot containing a validated grid can use up to 32 MiB in total. Starting a run keeps the newest snapshots that fit within 96 MiB, so large grids can shorten the list. Existing indented grid snapshots within these limits still open. Earlier builds cannot reopen projects containing a snapshot of 8 MiB or more.

Pause and resume operate at computation boundaries. Cancellation wakes a paused worker. The app records progress in the document at intermediate stages, so a saved unfinished run appears as interrupted on reopening. **Restart run** restores its configuration and repeats the deterministic fit. It does not restore a process or optimizer state. Replacing the imported asset clears its history.

### Finished models

When a run started with **Start Run** has fitted its model, the app writes the model to `~/Library/Application Support/Neural Skin Studio/Trained Results` before it compares the held-out poses. The file name is a SHA-256 of what the fit used, so the model comes back when a project with the same inputs opens, also after a restart or in another window. The project file does not change. With other settings the model stays on disk, and **Train** says so. Restore the settings of that run to use it again.

The folder holds 100 models or 1 GB. Exported models make room by themselves, the oldest first. For models that were never exported the app asks, and moves the oldest to the Trash only after a yes. If a model can't be written, it stays in memory, **Train** shows the reason, and quitting asks.

While a run is active, the app asks before you close its window, quit, or replace the source. If an undo has already changed the source, the run can go on, and its model is kept with the source it started from. Models fitted for a preview or on the command line are not kept.

## External contact

Use new files for `demo`, `import` and `contacts`. If history is enabled, save the `contacts` copy beside the source so linked assets stay valid. A change records **Import contacts** under the project's history budget. Reapplying identical contacts preserves redo. The input project and collider file stay unchanged.

In **Solve**, turn on **Sphere probe** to adjust the centre and radius in centimetres. The blue rings show the probe in the reference view. Alternatively, **Import Contacts** loads a JSON array such as [Press.json](../Examples/Press.json). This replaces the previous list and turns the optional probe off. Undo restores those settings. **Clear contacts** removes the list and disables the probe.

```sh
swift build -j 3
cli="$(swift build --show-bin-path)/neural-skin"
mkdir -p build
"$cli" contacts Examples/Sample.nskinproject Examples/Press.json --out build/Press.nskinproject
"$cli" solve build/Press.nskinproject --out build/Press.obj
"$cli" solve build/Press.nskinproject --out build/PressConverged.obj --converged
"$cli" solve build/Press.nskinproject --out build/PressFold.obj --guard-volume --self-contact
```

The CLI embeds a case in a copy of the project. A solve applies the list at the selected flexion, writes the OBJ and prints a JSON report with active vertex–collider pairs, maximum penetration in metres, contact energy in joules and uncalibrated force vectors on the colliders in newtons. Repeat with a separate project for another pose. The optional `contactCases` field in a version 1 project is ignored by older readers. By default, external contacts affect the reference pose and OBJ only. The optional precomputed response path below adds dents to Preview and exports a separate runtime table. Training data and the ordinary evaluation remain independent of external colliders. `--converged` solves the same pose with the [converged contact reference](#converged-contact-reference) and adds its convergence report to the JSON.

### Collider input

Each entry needs a unique `name`, a `kind` and a three-number `center`. Coordinates use metres in the posed mesh frame before viewport transforms. A file can contain up to 16 colliders, one million grid values total and 32 MiB of JSON.

| Kind | Additional fields |
| --- | --- |
| `sphere` | Positive `radius` |
| `capsule` | `center` and `end` are the two endpoints. Supply a positive `radius`. |
| `box` | Three positive axis-aligned extents in `halfSize` |
| `grid` | `dimensions` of 2–96 samples per axis, uniform `spacing` and signed `distances` with X varying fastest. The grid is centred on `center`. Boundary values must be nonnegative. |

The solver samples mesh vertices. Thin colliders can pass between vertices. An inside test rejects a buried centre with no surface samples, assuming a closed mesh. Signed distance grids use trilinear interpolation and its derivative inside the domain. Solve draws rings for a sphere, rounded ends and rails for a capsule and the twelve edges of a box. Dashed boxes show the sampling domain of a grid. Its signed values determine the actual contact surface. All collider types contribute to the measurements.

### Stored reference solves

`contact-cache` keeps reference solves in a folder, so a later run reads them from disk and solves only what is missing or out of date. Give it the project and a folder that is new, empty or an earlier cache.

Changing the stationary, hinge or moving region's stiffness invalidates both the preview and the command-line cache. Older caches are recomputed once because their keys did not record those three settings. Leaving a region at its default and explicitly setting its multiplier to 1 give the same key.

Keep the project and each `--case` file outside the slots being refreshed. The command checks the batch before solving. It refuses linked cache entries, directories in file slots and writes that would replace an input. To reuse a cache's collider definitions in another slot, copy the JSON files to a separate folder first.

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
| `solve.<i>.contact.<n>.x.f32` | Optional. The posed position of every lattice node of the same solve, in the same encoding. The command does not write it. The [document window](#stored-solves-in-the-document-window) does. |

Each value is the solver's rest-space displacement in metres. Add it to the bind mesh before dual-quaternion skinning at the pose angle to get the solved surface. Every entry records its contact report and the SHA-256 of its displacement file. It also records a key computed from the mesh, joint, material, painted stiffness, cell size, iteration count, gravity, self-contact setting, pose angle and collider list. Viewport and playback settings are not part of the key.

An entry is reused only when its key matches and its file has the recorded length and hash. A changed pose, collider or solver setting is solved again and replaces that entry. So is a missing, truncated or altered file, which the summary counts under `repaired`. The command prints the number of poses and cases, the solves it ran and reused, the displacement bytes and the largest penetration. It refuses a folder that holds other files and a manifest it cannot read. A buried collider fails by name, as in `solve`, and no manifest is written. The cache is separate from the project file and training.

On the sample arm at 12 iterations, eight poses with the two example cases took 0.28 s for 16 solves on an Apple M5. A second run reused all 16 in under 0.01 s. The 16 files hold 126,720 bytes. Run `swift test -j 3 --filter contactCache` for the checks. A stored entry returns the same bits as a fresh solve, the collider-free case matches the ordinary solve exactly, and a flipped bit, a short file and a deleted file are each solved again to the original bytes.

### Stored solves in the document window

The app keeps its ordinary relaxation solves in the same format, in `ReferenceSolves` inside the app's folder of the user's caches directory. Every page that shows this relaxation reads it back when the mesh, joint, material, painted stiffness, cell size, iteration count, gravity, self-contact setting, pose angle and collider list are all unchanged. Viewport, playback and history settings do not count. A changed input is solved and stored. The command-line tool and the tests solve every time unless they opt in with `Engine.useReferenceCache(at:)`. The two convergence studies always solve afresh.

Each rig and solver setting has its own folder there, named by the first 16 characters of its key. That folder is a contact cache in which pose i pairs with case i. A solve goes to one of 32 slots chosen from its key, or to one of the next three when that slot is taken, so a folder holds at most 32 solves and a new solve can replace an older one. The app keeps up to eight complete preview caches. Before removing the oldest, it checks the folder key, manifest and every expected slot. Folders with extra files, links, missing entries or unrelated manifests are left alone and do not count towards that limit. Each entry also stores the lattice node positions, the energy density and the volume ratio. The surface and its rest-space displacement are recomputed from the nodes with the solver's own arithmetic, so a solve that is read back equals a fresh one bit for bit. An entry without nodes, a file with the wrong length or hash, and a manifest from other settings are all solved again. A folder that cannot be read or written never fails a preview. The solve then runs every time.

Run `swift test -j 3 --filter "referenceSolveStore|documentPreviews"` for the checks: equal bits after a read from a new store on the same folder, reuse across view settings, a new solve for a moved probe, another angle and another stiffness, repair of a flipped bit, a short file and a deleted file, a one-slot folder that does not grow, removal of the oldest rig folder only, an unusable path left untouched, and equal `Engine.stage` and `Engine.preview` output with and without the cache. The app itself was compiled with this change and not launched.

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

### Converged contact reference

The default solver runs a fixed number of damped relaxation steps and holds colliders out with a penalty spring. A study of the arm fixtures found that it leaves more than 1 mm of a probe inside the skin in most presses deeper than 10 mm, even at 80 steps. There are two separate causes.

1. **Too few steps.** At 12 steps the surface is 1.4 to 2.7 mm from the minimum of the solver's own energy for a 5 to 20 mm press at 0.6 rad, and 0.4 to 0.7 mm at 80 steps. By 500 steps it is within 0.004 mm. The relaxation factor and the step clamp are therefore not at fault: the iteration converges, slowly. Without any collider the 12-step pose is 0.20, 1.37, 3.66, 10.54 and 13.86 mm from the converged surface at 0, 0.6, 1.2, 1.8 and 2.3 rad.
2. **The penalty itself.** At the energy minimum the probe still sits inside the skin by the contact pressure divided by the penalty stiffness. No number of steps removes that. For a 35 mm sphere at 0.6 rad the minimum keeps 0.29 to 0.42 mm at a 5 mm press and 0.88 to 1.08 mm at 20 mm, depending on the place. In the rig study, where up to four probes press at once and at stronger flexion, the 80-step solve kept up to 7 mm at depths up to 20 mm.

`Lattice.solveConverged` removes both. It minimises the same energy as `Lattice.solve` in double precision with a preconditioned nonlinear conjugate gradient method and a backtracking line search, until the gradient is 10⁻⁴ of its starting size. It then adds a multiplier per vertex and collider, updates the multipliers from the remaining penetration and minimises again, until no surface vertex is more than 0.05 mm inside a collider. This is the augmented Lagrangian method, and it reaches the contact constraint without making the penalty stiffer. All four collider kinds are supported.

In **Solve**, enable **Convergence study**. This window setting bypasses the relaxation cache and leaves the document, training and runtime model untouched. You can also use `solve --converged`, `check-rigs --converged`, `Engine.solveConverged` or `Lattice.solveConverged`.

Enable **Self-contact** in **Lattice** for a tissue contact study, optionally with **Penalize compression**. The CLI reads the same project option. The study applies equal and opposite forces when two lattice nodes come within 0.82 cell widths. It excludes rest neighbours with squared distance below 4.1 squared cell widths. Each nonlocal pair has its own nonnegative multiplier and spring stiffness of 12 times Young’s modulus times cell width. This differs from the fixed-step relaxation projection. Guarded training still requires self-contact to be off.

The convergence report adds `selfContactPairs` and `maximumSelfPenetrationMeters` when enabled. Its penetration limit covers both external probes and tissue overlap. The separate surface contact report covers external probes only. These are sampled node distances. A small gap error does not rule out surface intersections between nodes.

Read **Solved flexion** to check the actual angle after the window's joint limits. To compare with the CLI, set the project's flexion inside those limits. **Solver limits met** means the residual and penetration met their numerical targets. Check **Inverted cells** independently. Even one means that part of the volume has collapsed or turned inside out, which makes the pose unreliable. **Export Pose…** writes the last completed solve for the current settings in metres, without camera scaling, the display-only shoulder rotation, reference overlays, lattice nodes or collider guides. It is disabled while the pose changes. Run `swift test --filter 'solveInspector|solveGuides'` to compare the exported bytes with the CLI for both solver modes and check the wire guides.

```sh
"$cli" solve build/Press.nskinproject --out build/PressConverged.obj --converged
SKIN_CONTACT_CONVERGED=1 swift test -c release -j 3 --filter convergedContactDiagnosis
```

The report lists the multiplier updates, energy evaluations, relative residual, largest remaining penetration, smallest element volume ratio, number of inverted elements and whether the limits were met. A solve that does not meet them still returns its result with `converged` false.

Measured on the sample arm at 0.6 rad with one 35 mm sphere, at three places and four depths: penetration fell from 0.29–1.08 mm at the penalty minimum to 0.012–0.036 mm, in one to three multiplier updates and 157 to 226 energy evaluations, about 0.02 s each. The smallest element volume ratio fell from 0.74 at 5 mm to 0.55 at 20 mm. At the first place the surface moved by 0.94 mm between the penalty minimum and the converged result at 20 mm.

**Limits.** Convergence records a local force balance. This study omits friction and does not prevent inverted elements. Without the optional compression penalty or self-contact, the collider-free arm has three inverted cells at 2.3 rad and presses beyond 20 mm add more. A three-seed rig study takes about fifty times the processor time of the 12-step one. The default test `convergedSolveIsTheLimitOfTheDefaultRelaxation` checks that the relaxation tends to the converged penalty minimum and that the multipliers remove the remaining penetration.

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

**The uniform 10 mm tetrahedral test missed the target.** The larger domain at 2.5 mm and 1.25 mm local spacing passed all three depths. The smaller domain still missed the deepest point at 0.625 mm. The domain sensitivity is consistent with a finite clamped specimen and an analytical half-space having different boundary conditions. These diagnostic settings do not change character exports or provide physical calibration for a character.

### Force accuracy with 10 mm bricks

The same block can use eight-node trilinear or 27-node triquadratic elements. The trilinear cells retain the tetrahedral grid's node count and remove the preferred diagonal. The quadratic cells add nodes at edge midpoints, face centres and cell centres. **A 10 mm quadratic element has 5 mm nodal spacing.** The 160 mm quarter model grows from 729 to 4,913 displacement nodes. The 320 mm quarter grows from 4,913 to 35,937. These options only affect the block diagnostic.

Both use the same stable Neo-Hookean stress, compression barrier, fixed base and probe. Two or three Gauss points per axis integrate linear or quadratic elements respectively. The stiffness of the surface penalty still uses the cell dimension, including for quadratic cells. Each sample's force returns through its face shape functions. The numerical solve uses no Hertz values.

Use `--trilinear S` or `--triquadratic S`. S divides the distance between neighbouring nodes into 1, 2, 4 or 8 intervals to sample the surface. Increasing S adds contact evaluations without adding displacement unknowns. In the JSON, `surfaceCellMM`, `nodalSpacingMM` and `contactSpacingMM` distinguish the three scales near the contact. `activeQuarterNodes` counts active contact samples in the quarter block.

```sh
swift build -c release -j 2 --product neural-skin
cli=.build/release/neural-skin
for width in 160 320; do
  "$cli" check-block --subdivisions 1 --width-mm "$width"
  for s in 1 2 4 8; do
    "$cli" check-block --subdivisions 1 --width-mm "$width" --trilinear "$s"
    "$cli" check-block --subdivisions 1 --width-mm "$width" --triquadratic "$s"
  done
  for s in 1 2 4; do
    "$cli" check-block --subdivisions 2 --width-mm "$width" --trilinear "$s"
  done
done
```

**The quadratic nodal check passed at all three depths on both blocks.** The table gives normal force in newtons and signed deviation from Hertz. A finer contact check reveals that the 1 mm press remains sensitive to sampling. See [all 72 measurements](BlockStudy.csv) for residuals, penetration and finer sampling, including the 5 mm trilinear comparison.

| Width | Element | Contact spacing | 1 mm press | 2 mm press | 3 mm press |
| ---: | --- | ---: | ---: | ---: | ---: |
| 160 mm | Trilinear | 10 mm | 0.205 (−28.9%) | 0.764 (−6.3%) | 1.506 (+0.5%) |
| 160 mm | Triquadratic | 5 mm | 0.303 (+5.2%) | 0.919 (+12.7%) | 1.698 (+13.3%) |
| 160 mm | Triquadratic | 2.5 mm | 0.343 (+19.0%) | 0.889 (+9.0%) | 1.688 (+12.7%) |
| 160 mm | Triquadratic | 1.25 mm | 0.340 (+18.0%) | 0.887 (+8.8%) | 1.688 (+12.7%) |
| 160 mm | Triquadratic | 0.625 mm | 0.339 (+17.7%) | 0.888 (+8.9%) | 1.688 (+12.7%) |
| 320 mm | Trilinear | 10 mm | 0.202 (−30.1%) | 0.724 (−11.3%) | 1.426 (−4.8%) |
| 320 mm | Triquadratic | 5 mm | 0.290 (+0.5%) | 0.878 (+7.7%) | 1.591 (+6.2%) |
| 320 mm | Triquadratic | 2.5 mm | 0.333 (+15.5%) | 0.840 (+3.0%) | 1.585 (+5.8%) |
| 320 mm | Triquadratic | 1.25 mm | 0.329 (+14.1%) | 0.840 (+3.1%) | 1.588 (+6.0%) |
| 320 mm | Triquadratic | 0.625 mm | 0.328 (+13.8%) | 0.841 (+3.1%) | 1.587 (+6.0%) |

At 0.625 mm sampling, the 320 mm block met all three force limits. The 160 mm block missed the shallowest press at 17.7%. On both blocks every quadratic trial met the residual target and the largest sampled penetration stayed below 0.031 mm. This checks a sampled surface. A contact can still pass between samples. The regular 10 mm tetrahedral model and real-time character forces are unchanged.

Run the fine-sampling CLI regression and element checks with the following command.

```sh
SKIN_CONTACT_CONVERGENCE=1 swift test -c release -j 2 --no-parallel --filter 'quadraticBlock|trilinearBlock'
```

### Local cubic contact study

In **Solve → Sphere Indentation…**, choose a block width and an element type. The test applies three independent presses to an undeformed block. **Extra depths** switches to a second set of six presses. Each row shows the simulated reaction, the Hertz half-space prediction, signed force error, maximum sampled penetration and relative force residual. The chart connects the measurements. **Save Report…** writes their JSON, including unsuccessful trials. Changing a setting cancels the previous run. Closing the sheet discards the study without altering the character, training data or exported model.

Try **Trilinear** with one surface split on the 160 mm block. A 1 mm press loads only one quarter-block vertex. Its reaction is 28.9% below the reference. Increasing to eight splits on the same displacement grid overshoots by 45.3%. The [quadratic comparison](#force-accuracy-with-10-mm-bricks) also misses this press with fine surface sampling. Changing contact sampling alone cannot resolve the displacement field under this small footprint.

**Local cubic** keeps every cell 10 mm wide with `--subdivisions 1`. Along each axis, the two spans nearest the sphere axis or contact plane interpolate displacement with a cubic polynomial through four equally spaced nodes. The other spans remain linear. Their tensor products agree across shared faces. The innermost eight bricks use 64 nodes each, and the transition bricks use cubic interpolation only in the enriched directions. Four Gauss points integrate each cubic direction and two integrate each linear direction. The 160 mm quarter model has 2,197 displacement nodes, up from 729 for trilinear. The 320 mm quarter has 9,261, up from 4,913. The near-probe nodal spacing is 3.333 mm. The solver retains the original stiffness, 40 mm sphere radius, 30 kPa modulus, Poisson ratio 0.35, unilateral penalty, boundary conditions and stopping rule. Hertz enters only after each solve.

The CLI option `--local-cubic S` divides each nodal interval into S contact intervals. With additional spatial subdivisions, only the first two near-probe cells on each axis use cubic interpolation. The measurements below use the original 10 mm cell size. To reproduce the [24 standard and 12 extra presses](LocalCubicStudy.csv), run the following commands.

```sh
swift build -c release -j 3 --product neural-skin
cli=.build/release/neural-skin
for width in 160 320; do
  for splits in 1 2 4 8; do
    "$cli" check-block --subdivisions 1 --width-mm "$width" --local-cubic "$splits"
  done
  "$cli" check-block --subdivisions 1 --width-mm "$width" --local-cubic 8 --extra-depths
done
SKIN_CONTACT_CONVERGENCE=1 swift test -c release -j 3 --no-parallel --filter 'localCubicBlock|quadraticBlock|trilinearBlock'
```

| Block width | Contact spacing near probe | 1 mm press | 2 mm press | 3 mm press |
| ---: | ---: | ---: | ---: | ---: |
| 160 mm | 3.333 mm | 0.317 N (+10.1%) | 0.895 N (+9.7%) | 1.681 N (+12.2%) |
| 160 mm | 1.667 mm | 0.316 N (+9.5%) | 0.892 N (+9.4%) | 1.689 N (+12.7%) |
| 160 mm | 0.833 mm | 0.315 N (+9.4%) | 0.894 N (+9.6%) | 1.698 N (+13.3%) |
| 160 mm | 0.417 mm | 0.315 N (+9.1%) | 0.894 N (+9.7%) | 1.697 N (+13.3%) |
| 320 mm | 3.333 mm | 0.308 N (+6.7%) | 0.852 N (+4.5%) | 1.582 N (+5.6%) |
| 320 mm | 1.667 mm | 0.304 N (+5.5%) | 0.847 N (+3.9%) | 1.584 N (+5.7%) |
| 320 mm | 0.833 mm | 0.304 N (+5.4%) | 0.849 N (+4.1%) | 1.587 N (+6.0%) |
| 320 mm | 0.417 mm | 0.303 N (+5.2%) | 0.849 N (+4.1%) | 1.588 N (+6.0%) |

**All 24 standard trials met the three limits.** Relative force error peaked at 13.32%, below 15%. Relative residual stayed below 0.001 in 427–987 iterations. Changing from four to eight splits changed the calculated force by at most 0.24% of the finer result.

**Nine of the 12 extra presses met the limits.** With eight splits, both blocks passed at 0.5, 1.5, 2.5 and 3.5 mm. At 0.25 mm, the 160 mm block overshot by 17.57% and the 320 mm block by 15.52%. At 3.9 mm, the 160 mm block overshot by 15.59% and the 320 mm block by 7.17%. All twelve reached the residual and penetration limits. The method still misses the 15% force target near the ends of this range.

Every local cubic solve also checks the final displacement field at 16 splits, about 0.208 mm apart near the probe. This check adds no forces. The largest penetration at the solver samples was 0.0253 mm. The denser check found up to 0.0381 mm, below the 1 mm limit. The app reports the larger of the two values. The JSON records both `penetrationMM` and `auditPenetrationMM` and requires both to pass. This remains a sampled test. The finite block still differs from a half-space, and its reaction does not calibrate contact forces on a character.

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
"$cli" check-dents Examples/Sample.nskinproject --capsule-out build/Capsules.bin --seed 761
clang -std=c99 -O2 Runtime/check_dents.c -o build/check-dents
build/check-dents build/Dents.nskinmodel build/Dents.f32 build/Patches.bin build/Capsules.bin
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

### Sphere and capsule footprints

Import [PressBoth.json](../Examples/PressBoth.json) into **Solve** on the Dents example. Select **Preview** to compare the two pads pressing opposite sides of the arm. The example starts with 16 vertex–sphere pairs and two active handles. The nonlinear reference reports pairs after relaxation, so its count can differ.

For one to eight spheres and capsules, in any mix, Preview and the dent command use the deepest **eligible** vertex of each probe. If the deepest penetration lies inside the joint exclusion zone, another sample under the pad can still activate a valid handle. A probe with no eligible vertex is rejected. A list with a box or a distance grid in it, and a list longer than eight, retain the point approximation.

A capsule is handled as a sphere of the same radius centred on the nearest point of its axis. That point is found again for every sample at every update. A list of spheres alone gives the same bits as before capsules were added.

The sparse solve supplies the surrounding deformation. Within each accepted footprint, the runtime projects all initially penetrating samples through their precomputed eight-node trilinear stencils. It performs ten simultaneous updates in posed space. At each node the update is the accumulated weighted outward penetration vector minus 0.042 times the current shift, divided by the sum of active weights plus 0.30. These empirical regularizers damp overshoot on the sample arm. Each step is limited to 12% of one cell and nodal shifts to 20 mm. The runtime inverse-rotates the interpolated shift at each vertex, retaining the point field in proportion to the stencil weight outside the footprint. No tetrahedral stress or reference solve runs during playback.

For C99 hosts include [nskin_patches.h](../Runtime/nskin_patches.h) alongside the existing runtime. Call nskin_patch_prepare once with the project cell size in metres (0.02 here) and one binding per vertex. Allocate the returned number of scratch nodes and up to eight scratch pairs per vertex. The sample C implementation caps its dense grid at one million nodes. A zero return indicates unsupported input. Call nskin_spheres_apply with the undented posed XYZ array, spheres in posed metres, prepared rows and separate displacement storage. Apply that output just like the point buffer. The existing v3 bytes do not store the cell size. Supply it alongside the asset.

`nskin_capsules_apply` takes the same arguments with an `nskin_capsule` list: `center` and `end` are the two axis end points and must be at least a micrometre apart. For a mixed list fill `nskin_probe` records and call `nskin_probes_apply`. A probe whose `span`, the squared axis length, is zero is a sphere. The sphere call is now a wrapper over the same routine and its arithmetic is unchanged.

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

`--capsule-out` writes 100 poses of one to four capsules, 30 mm in radius with 50 mm between end centres, at 1 to 20 mm. On the sample arm the C99 routine reproduced the Swift displacement to 6.5 × 10⁻⁹ m over those poses and to 5.6 × 10⁻⁹ m over the sphere poses. The fast Metal check reads SDP1. The [elastic Metal check](#portable-elastic-contact-playback) accepts the separate CDP2 capsule stream.

Repeat the same commands with seed 3917 or 246801. Contact p95 was 1.616 mm and 1.494 mm respectively, compared with 11.340 mm and 9.397 mm for point loads. The proposed 3 mm threshold holds for the tested spherical footprints. Point loads alone miss it. These probes are centred on handle normals of one synthetic arm. The local projection ignores new collisions after the initial sample, and nearby surfaces can share a stencil. The [rig study](#other-limbs-capsule-probes-and-deeper-presses) repeats the comparison on other synthetic limbs, with capsules and against a converged reference, and finds misses. Imported rigs, other grid scales and general shape mixtures require separate validation. The reference has its own force error and no calibration is implied.

### Other limbs, capsule probes and deeper presses

`check-rigs` repeats the comparison on four synthetic single-hinge limbs, with one extra run that presses capsules into the arm. It needs no project.

```sh
"$cli" check-rigs
"$cli" check-rigs --iterations 80
"$cli" check-rigs --converged
"$cli" check-rigs --converged --only capsule --seed 761
SKIN_RIG_STUDY=1 swift test -c release -j 3 --filter precomputedDentsOnOtherRigsAndDepths
SKIN_RIG_STUDY=converged swift test -c release -j 3 --filter precomputedDentsOnOtherRigsAndDepths
```

| Fixture | Shape | Vertices | Handles |
| --- | --- | ---: | ---: |
| arm | The sample arm, 108 mm thick | 660 | 77 |
| thigh | 440 mm long, 156 mm thick, handles on the moving side | 1,036 | 68 |
| calf | 420 mm long, tapering from about 121 mm to about 80 mm thick | 726 | 87 |
| slab | 460 mm long, 100 mm thick and 200 mm wide with flattened sides, handles on the moving side | 1,056 | 77 |

Each fixture uses the default 2 cm cells, 30 kPa material and 3 cm handle spacing. It trains its own corrective model. Seeds 761, 3917 and 246801 give 300 poses per fixture with one to four probes each. Sphere probes have a 35 mm radius. Capsule probes have a 30 mm radius and 50 mm between end centres, and lie along the limb. Nominal depth runs from 1 to 30 mm. The runtime accepts at most 20 mm, so the last column shows deeper requests clamped to 20 mm. `--seed N` runs one seed and `--iterations N` sets the relaxation steps of the reference and training solves, from 1 to 80. `--only arm|thigh|calf|slab|capsule` runs one row. `--converged` compares against the [converged contact reference](#converged-contact-reference) instead. Training is unchanged by it.

The first table gives the 95th percentile distance in millimetres between the footprint method and the default relaxation reference, over vertices that start inside a probe. Bold values are below the proposed 3 mm.

| Fixture and reference | 1–5 mm | 6–10 mm | 11–15 mm | 16–20 mm | 21–30 mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| arm, 12 iterations | 3.08 | **0.79** | **0.98** | **1.60** | 3.76 |
| thigh, 12 iterations | 4.89 | **1.52** | **2.03** | 3.88 | 7.25 |
| calf, 12 iterations | 3.00 | **1.50** | **1.43** | **2.15** | 4.41 |
| slab, 12 iterations | 3.73 | **1.28** | 3.02 | **2.65** | 5.71 |
| arm with capsules, 12 iterations | **3.00** | **1.21** | **1.33** | **2.85** | 6.93 |
| arm, 80 iterations | 7.82 | **1.34** | **2.12** | 3.92 | 9.20 |
| thigh, 80 iterations | 16.01 | **2.56** | 5.89 | 11.02 | 15.21 |
| calf, 80 iterations | 8.68 | 4.19 | **2.54** | 5.65 | 9.93 |
| slab, 80 iterations | 9.24 | **2.30** | 4.19 | 4.96 | 10.71 |
| arm with capsules, 80 iterations | 7.71 | **2.59** | 3.27 | 6.58 | 15.42 |

The sphere rows are unchanged from the first study. The capsule rows are new: capsules now get the [footprint refinement](#sphere-and-capsule-footprints). Without it the capsule row at 12 iterations was 15.07, 10.84, 13.12, 16.11 and 20.18 mm. Of the capsule contacts, 2 of 507 up to 20 mm and 5 of 243 beyond it were rejected. No sphere contact was rejected. The point method's 95th percentile ranges from 4.16 to 20.18 mm at 12 iterations, and the footprint method beats it in every cell.

**The relaxation reference is not converged for the deeper presses.** Of the 300 poses per fixture, the number with at most 1 mm of penetration left was as follows.

| Reference | Fixture | 1–5 mm | 6–10 mm | 11–15 mm | 16–20 mm | 21–30 mm |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 12 iterations | arm | 45 / 51 | 15 / 51 | 5 / 51 | 0 / 48 | 0 / 99 |
| 12 iterations | thigh | 41 / 51 | 11 / 51 | 2 / 51 | 0 / 48 | 0 / 99 |
| 12 iterations | calf | 42 / 51 | 15 / 51 | 1 / 51 | 1 / 48 | 0 / 99 |
| 12 iterations | slab | 35 / 51 | 23 / 51 | 8 / 51 | 0 / 48 | 0 / 99 |
| 12 iterations | arm with capsules | 32 / 51 | 5 / 51 | 2 / 51 | 0 / 48 | 0 / 99 |
| 80 iterations | arm | 46 / 51 | 21 / 51 | 7 / 51 | 0 / 48 | 0 / 99 |
| 80 iterations | thigh | 43 / 51 | 16 / 51 | 7 / 51 | 3 / 48 | 0 / 99 |
| 80 iterations | calf | 45 / 51 | 23 / 51 | 10 / 51 | 2 / 48 | 1 / 99 |
| 80 iterations | slab | 42 / 51 | 29 / 51 | 16 / 51 | 4 / 48 | 13 / 99 |
| 80 iterations | arm with capsules | 37 / 51 | 13 / 51 | 5 / 51 | 0 / 48 | 0 / 99 |
| converged | arm | 51 / 51 | 51 / 51 | 51 / 51 | 48 / 48 | 96 / 99 |
| converged | thigh | 50 / 51 | 51 / 51 | 51 / 51 | 48 / 48 | 99 / 99 |
| converged | calf | 51 / 51 | 51 / 51 | 51 / 51 | 48 / 48 | 99 / 99 |
| converged | slab | 51 / 51 | 51 / 51 | 51 / 51 | 48 / 48 | 99 / 99 |
| converged | arm with capsules | 51 / 51 | 50 / 51 | 51 / 51 | 46 / 48 | 97 / 99 |

#### Against the converged reference

With `--converged` each pose is solved twice by the [converged contact reference](#converged-contact-reference), with and without its probes. Two things change in the comparison.

- **The dent alone is compared.** The reference dent is the converged surface with probes minus the converged surface without them. The predicted dent is the footprint result minus the learned undented pose. This removes the error of the learned pose, which was trained on 12-step solves and lies 0.2 to 13.9 mm from the converged collider-free surface depending on flexion. Each probe is moved by the offset between the two undented surfaces at the handle it presses, so the reference is pressed to the same depth as the runtime.
- **A subset of comparable poses is reported.** A pose is left out when a probe also covers skin more than 80 mm, measured at rest, from the handle it was aimed at, which happens where the limb folds onto the probe. It is left out when a probe had to be moved more than 2 mm, and when the reference did not meet its limits. The counts are in the table.

95th percentile dent distance over the comparable poses, in millimetres, with the number of comparable poses out of all poses:

| Fixture | 1–5 mm | 6–10 mm | 11–15 mm | 16–20 mm | 21–30 mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| arm | **1.07** (45 / 51) | **1.90** (46 / 51) | 3.41 (51 / 51) | 4.58 (40 / 48) | 11.90 (77 / 99) |
| thigh | **1.11** (33 / 51) | **2.22** (39 / 51) | 3.61 (33 / 51) | 5.88 (31 / 48) | 13.41 (53 / 99) |
| calf | **1.05** (43 / 51) | **2.11** (39 / 51) | 3.44 (38 / 51) | 5.10 (40 / 48) | 12.22 (73 / 99) |
| slab | **1.70** (36 / 51) | **2.43** (40 / 51) | 3.11 (33 / 51) | 5.33 (32 / 48) | 12.72 (65 / 99) |
| arm with capsules | **1.78** (41 / 51) | **2.97** (41 / 51) | 4.57 (47 / 51) | 6.98 (37 / 48) | 24.26 (72 / 99) |

The same dent distance over every pose, including the ones left out above:

| Fixture | 1–5 mm | 6–10 mm | 11–15 mm | 16–20 mm | 21–30 mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| arm | 11.74 | **2.18** | 3.41 | 6.24 | 12.50 |
| thigh | 29.15 | 5.60 | 10.73 | 18.15 | 17.98 |
| calf | 10.76 | 5.92 | 3.88 | 7.67 | 13.53 |
| slab | 16.06 | 3.83 | 9.65 | 7.74 | 15.97 |
| arm with capsules | 12.86 | 3.73 | 4.78 | 9.74 | 24.31 |

For comparison, the same comparable-pose dent measure against the relaxation gave 0.42–0.78, 0.72–1.21, 0.98–1.59, 1.29–2.18 and 3.61–6.93 mm across the five rows at 12 iterations. At 80 iterations it gave 0.69–1.14, 1.22–2.27, 2.12–3.20, 3.29–5.77 and 8.71–15.20 mm, apart from one slab cell of 11.50 mm at 1–5 mm.

**What the converged reference shows.**

- The reference itself now holds. Its largest remaining penetration was at most 0.05 mm in every sphere cell up to 20 mm except one thigh pose at 1–5 mm (0.62 mm). Three arm poses beyond 20 mm, one thigh pose and five capsule poses did not meet the limits and are counted as unconverged.
- **On comparable poses the footprint dent is within 3 mm up to 10 mm of depth and misses from 11 mm on, on every fixture.** At 16–20 mm the miss is 4.6 to 7.0 mm. The earlier passes at 11–20 mm against 12 iterations were agreement between two under-relaxed solutions: the footprint regularisers were tuned against that reference, which leaves several millimetres of the probe inside the skin at those depths.
- Requests beyond the 20 mm cap miss by 12 mm or more. Raising the cap is not supported.
- Over all poses the miss is larger and starts at 1–5 mm. Those cells are set by the poses left out of the subset: up to 27 remote covers per cell and, on the thigh and slab, 8 to 37 poses per cell whose probe had to be moved by up to 34 mm because the learned pose is that far from the converged undented surface. That is an error of the 12-step training target at strong flexion, not of the dent method, and it is not fixed here.
- The converged solves contain inverted elements in some poses: 0 to 6 per cell up to 15 mm, 2 to 17 at 16–20 mm and 17 to 77 beyond 20 mm. The collider-free solve already inverts three elements at 2.3 rad. The reference is not a trustworthy target for those poses, and they are included in the numbers above.
- Capsules follow the spheres with a larger error at each depth. They pass to 10 mm on comparable poses.

The three-seed run took 5 s of processor time at 12 iterations, 25 s at 80 and 253 s against the converged reference on an Apple M5. Wall time on that machine, which was running other builds, was 10 s, 36 s and 17 minutes.

The Swift point solve averaged 1.83 µs over 500 repetitions excluding detection and skinning. Eight 10 mm presses at zero flexion took 33.19 µs per pose across 100 repetitions, including collision detection, 64 footprint pairs and skinning with cached model predictions. The Metal addition and skinning passes took 18.41 µs for the eight-point case and 18.51 µs for the default sphere sweep after warm-up. Both GPU measurements start with a prefilled buffer. Across the three 100-pose sweeps the maximum Swift–C displacement component difference was 6.52 × 10⁻⁹ m. The largest C–Metal posed component difference was 4.48 × 10⁻⁸ m.

## Portable elastic contact playback

On a mounted disk image, open Terminal at the root of the image and run
`./script/check_elastic.sh`. The checker uses the included CLI and compiles the
C99 reader with Clang in temporary storage. Add `--metal` to compare the GPU
output too. Set `SKIN_CLI` to an absolute executable path to check a different build.
The commands below build from a source checkout.

Use **Export → Model with elastic contacts** and choose a new folder. The command below uses the same exporter. It includes precomputed handle responses even if the Preview checkbox is off. Use **Skin model** or the original `train --dents` for a standalone model and the faster footprint. Existing v3/v4 model files and `nskin_spheres_apply` remain compatible. The optional [NSKP table](NSKIN_FORMAT.md#elastic-patch-companion--nskp-version-1) contains the surface bindings, local material coefficients and lattice topology absent from those models.

```sh
swift build -c release -j 3 --product neural-skin
cli="$(swift build -c release --show-bin-path)/neural-skin"
mkdir -p build
"$cli" export-elastic Examples/Dents.nskinproject --out build/Forearm
"$cli" export-elastic Examples/Elastic.nskinproject --out build/Painted --reactions
SKIN_CLI="$cli" ./script/check_elastic.sh
```

The optional CLI `--reactions` selects v4. The [painted example](../Examples/Elastic.nskinproject) also enables the temporal model. Use `--guard-volume` to fit the unloaded poses with compression control. Both exporters refuse an existing output directory. If you change either file, re-export both. Studio Link transfers the standard model only. Deploy the companion separately or use the fast path until a matching table is available.

### Host calls

1. Include [nskin_elastic.h](../Runtime/nskin_elastic.h) with the patch and model headers. Keep the bytes alive. Call `nskin_elastic_open` once on the model and table. A failed validation leaves the output unchanged. Ignore a failed pair and use the standalone model only after validating it with `nskin_open`.
2. Allocate `nskin_elastic_scratch` once per simultaneous solve. Provide `a.nodes` node records, `a.elements` UInt32 indices and `nskin_elastic_pair_capacity(&a, maxProbes)` pair records. Capacities count elements. The [optional fold comparison](FoldStudy.md#host-integration) needs an extra row for nonempty inputs. The reference reader accepts up to 80,000 nodes and 60,000 tetrahedra. The solver handles zero to eight probes. It uses no per-call heap allocations. The two-ring restriction reduces the force calculations, but each call still scans the full vertex and element arrays.
3. Supply the undented pose as XYZ floats in metres, a bend in radians and posed probes. Set `capsule` to zero for a sphere. For a capsule set it to one and supply two distinct endpoints. Use **separate** pose, scratch and displacement buffers. Check the return from `nskin_elastic_apply` before using the result. Zero probes clear all shifts and require no workspace. An unsupported contact does not add a patch.
4. Use the returned rest-space XYZ shifts with `nskin_apply_dented` or run `nskin_add_dents` before the usual Metal skin pass. This refines displacements only. It does not recalibrate the v4 force estimates. Preserve the ordinary fast solve for tight frame budgets.

The [C99 example](../Runtime/check_elastic.c) checks zero contacts, exact unchanged skinning, mixed sphere/capsule input, merged duplicates, undersized scratch, invalid geometry, corrupt tables, mismatched model bytes and tagged parity vectors. `check-dents --elastic-dents` produces SDP2/CDP2 vectors for that example. Projects with elastic refinement enabled also produce these vectors by default. The accuracy reference in `check-dents` remains the short relaxation. Use `check-rigs --guard-volume --elastic-dents` for the paired convergence study.

### Host measurements

The v3 and v4 outputs matched the ordinary model exports byte for byte. The sample model occupied 654,324 bytes and the painted v4 model with temporal data occupied 663,668. Each table added 224,516 bytes for 660 vertices, 869 nodes and 3,192 elements. Reserving eight probes with the original v1-only header required 269,156 bytes of C scratch on arm64. The current header reserves space for posed coordinates and preload, increasing this to 290,012 bytes for either version. Use `sizeof(nskin_elastic_node)` when sizing scratch. See [posed playback](PosedStudy.md) for the v2 measurements.

The C measurements use 100 repetitions of eight 10 mm sphere presses on an undented pose with zero flexion. They include contact detection and displacement generation. The table and scratch were already available. The 200 parity poses per model use 100 sphere and 100 capsule cases, one to four probes each. Each peak is a maximum absolute Swift-to-C displacement component difference in rest-space metres. The acceptance limit is 0.00001 m. The same inputs passed under AddressSanitizer and UndefinedBehaviorSanitizer.

| C99 model and seed | Fast, µs | Elastic, µs | Sphere peak, m | Capsule peak, m |
| --- | ---: | ---: | ---: | ---: |
| v3 arm, 142857 | 23.60 | 990.03 | 7.34 × 10⁻⁷ | 4.37 × 10⁻⁷ |
| v4 painted arm, 22877 | 24.33 | 961.63 | 1.30 × 10⁻⁸ | 2.72 × 10⁻⁸ |

Times are the median of five runs of the eight-sphere check on an Apple M5, compiled with Clang `-O3`. The optional solve uses about 40 times as much CPU time as the fast footprint on these examples. The measured checks cover synthetic rigs. Time the actual host and its loaded characters before selecting this path.

### Metal verification

Append `--metal` to the check script for offscreen GPU checks. The local elasticity solve still runs on the CPU. The checker compares the resulting C skin against the existing Metal displacement-add and skinning passes, using the same coefficients and shift buffer. The maximum posed coordinate difference was 4.47 × 10⁻⁸ m on each of the four 100-pose sweeps and a separate 100-pose fast control.

Five repeated measurements timed the two GPU passes together using command-buffer timestamps, omitting the first frame of each run. Median run means were 747 and 715 µs for v3 spheres and capsules, and 820 and 887 µs for v4. Even the unchanged fast control varied from 93 to 1,273 µs on this shared Mac. These timings cannot distinguish GPU performance between paths. They exclude CPU contact solving, network inference, presentation and allocation.
