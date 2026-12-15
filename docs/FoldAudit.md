# Can geometric checks choose the better fold response?

This CLI-only experiment compares two predictions when the [fold preference](FoldStudy.md) would change a frame. It has no effect on the editor, exported files or runtime.

**Keep the posed response.** The rule changed one of 1,000 poses. Fewer reversed faces and less penetration still led to a worse prediction. For the affected group, loaded-contact p95 rose from 4.140 to 8.046 mm. The check remains an offline diagnostic.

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

The two seeds, conditions and scoring rule were fixed before generating these cases. Each seed supplies 100 poses for each of the five existing rig and probe combinations. The scores include all nominal depths from 1 to 30 mm, including remote coverage, rejected contacts and convergence failures.

## Decision

Begin with the raw posed result. Only evaluate an alternative when the existing fold comparison finds opposing responses at a deeply pressed joint.

- Count triangles whose oriented normal has a nonpositive dot product with that of the corresponding unloaded triangle. Exclude a triangle with zero area before loading. A 90° turn or a collapsed face can count as a reversal. This check cannot establish a tetrahedral inversion.
- Sum squared penetration in square metres over **all** surface vertices and input probes. Each term is max(0, −d)², where d is signed distance to the sphere or capsule. No per-vertex area weight is used.
- Select the rest alternative only if it **strictly reduces** the reversal count and **does not increase** the penetration sum. Keep the posed result for ties in face count. The rule receives only the two predictions, the unloaded surface and the probes.

The top-level metrics in each depth group still describe the ordinary operator preference. The `unchecked` fields describe the original posed method. The optional `geometryAudit` object records the experimental scores, counts and each candidate's two geometric measurements. Pose indices start at zero within each seed. The loaded-contact p95 threshold remains strictly below 3 mm.

## Results

See [all 50 depth groups](FoldAudit.csv) and [all seven decisions](FoldDecisions.csv). The measurements compare the original posed solve, the manual rest preference and the geometry rule on the same covered vertices. Mean distances weight samples. A pass requires loaded-contact p95 below 3 mm. The three methods passed the same groups.

| Depth (mm) | Poses | Covered samples | Fold checks | Manual switches | Geometry switches | Groups passing | Mean distance in mm, posed / manual / geometry |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1–10 | 340 | 5,345 | 25 | 0 | 0 | 16/20 | 0.483 / 0.483 / 0.483 |
| 11–20 | 330 | 11,100 | 31 | 3 | 1 | 13/20 | 0.657 / 0.749 / 0.701 |
| 21–30 | 330 | 14,572 | 62 | 4 | 0 | 0/10 | 2.395 / 2.383 / 2.395 |
| All | 1,000 | 31,017 | 118 | 7 | 1 | 29/50 | 1.443 / 1.471 / 1.459 |

At seed 821903 the 17 mm arm sphere in pose 28 lost its single reversed face after switching. The sum of squared penetrations fell from 535 to 277 mm². Over all 494 covered vertices in the 16–20 mm group, mean distance to the loaded reference increased from 0.684 to 1.677 mm. All 16 references in that group converged without an inversion. The 20 mm motion cap alone gave a p95 floor of 0.098 mm.

Across both seeds, 149 poses had remote coverage, nine missed a reference convergence limit and two had a reference inversion. Three contacts were rejected. The counts can overlap. One accepted switch is insufficient to estimate the average effect on new rigs, but it shows that these two geometric improvements cannot guarantee a better match.
