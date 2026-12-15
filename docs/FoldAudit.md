# Can geometric checks choose the better fold response?

This CLI-only experiment compares two predictions when the [fold preference](FoldStudy.md) would change a frame. It has no effect on the editor, exported files or runtime.

The two full runs below are pending. The geometric rule is a hypothesis. No accuracy improvement has been established.

## Reproduce

From the repository root, build the optimized command and run the two independent studies one at a time.

```sh
swift build -c release -j 1 --product neural-skin
cli="$(swift build -c release --show-bin-path)/neural-skin"
mkdir -p build
for seed in 3079451 821903
do
    "$cli" check-rigs --audit-folds --seed "$seed" > "build/fold-audit-$seed.json"
done
```

The two seeds, conditions and scoring rule were fixed before generating these cases. Each seed supplies 100 poses for each of the five existing rig and probe combinations. Preserve every nominal depth from 1 to 30 mm. Keep remote coverage, rejected contacts and convergence failures in the full-set scores.

## Decision

Begin with the raw posed result. Only evaluate an alternative when the existing fold comparison finds opposing responses at a deeply pressed joint.

- Count triangles whose oriented normal has a nonpositive dot product with that of the corresponding unloaded triangle. Exclude a triangle with zero area before loading. A 90° turn or a collapsed face can count as a reversal. This check cannot establish a tetrahedral inversion.
- Sum squared penetration in square metres over **all** surface vertices and input probes. Each term is max(0, −d)², where d is signed distance to the sphere or capsule. No per-vertex area weight is used.
- Select the rest alternative only if it **strictly reduces** the reversal count and **does not increase** the penetration sum. Keep the posed result for ties in face count. The rule receives only the two predictions, the unloaded surface and the probes.

The top-level metrics in each depth group still describe the ordinary operator preference. The `unchecked` fields describe the original posed method. The optional `geometryAudit` object records the experimental scores, counts and each candidate's two geometric measurements. Pose indices start at zero within each seed. The loaded-contact p95 threshold remains strictly below 3 mm.
