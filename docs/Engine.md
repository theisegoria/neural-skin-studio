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

The cofactor form avoids inverting a deformed element. The energy readout is volume-weighted. The reference solver is quasi-static and currently omits self-contact. Its finite iteration count affects the result.

## Native training and export

The learned preview and export fit 49 reference poses from 0 to 135 degrees. The trainer rotates each correction back into rest space, derives a 48-shape uncentered principal basis using sample-space eigendecomposition, and fits a deterministic feed-forward predictor with three frozen 128-unit tanh layers and a regularized linear readout. Weak numerical modes are zeroed. Each predicted correction is applied **before** dual-quaternion skinning. The model is fitted to energy-relaxed poses. Direct differentiable energy training and a dynamic GRU are future work.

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
