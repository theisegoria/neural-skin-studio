# When the two sides of a joint overlap

A probe that barely touches one side of a bent elbow may reach deep into the other side. The tessellation, local strain and direction around the probe can lead the two elastic solvers to different shapes. Neither shape is guaranteed to be correct.

**Keep the posed response for general use.** Across 3,000 poses, 287 triggered a check and 19 used the alternate response when enabled. Those switches changed the p95 in 16 of 150 groups. Four groups improved and 12 worsened. The warning is automatic. Enable the alternate only while comparing a particular fold and verify the result before exporting.

**One severe case.** In the [original posed study](PosedStudy.md), the arm sphere at seed 772381 and nominal depth 1–5 mm reached a loaded-contact p95 of 41.74 mm across 113 samples in 17 poses. Two poses had remote coverage. One exceeded the budget across the hinge and produced opposing responses. The two predictions differed by up to 39.36 mm. Selecting the rest solve on that frame brought the group p95 back to 7.25 mm. It still missed the 3 mm target. The 20 mm travel cap alone sets a 4.95 mm p95 floor in that group.

## Inspect a fold

1. Open [Dents.nskinproject](../Examples/Dents.nskinproject). In **Train**, enable **Guard volume during training**. In **Preview**, enable **Precomputed dents**, **Refine dents with elasticity** and **Use trained lattice poses**.
2. A **Folded contact** warning appears when one accepted probe penetrates beyond 20 mm and spans distant regions on opposite sides of the joint. The posed result stays unchanged.
3. To compare, enable **Prefer rest solve on opposing folds**. **Peak solver difference** measures the largest separation at covered vertices on the flagged probes. The number measures disagreement between predictions. It cannot tell you the distance to the true surface.
4. **Rest fallback** means the original elastic solution was chosen for this frame. **Posed elastic** means the posed solution remains active. Compare both against the converged reference under **Solve** with compression protection enabled. Keep the preference off if the posed result is better. Check nearby frames for discontinuities when a contact crosses the decision boundary.

The preference is saved with the project. **Export → Model with elastic contacts** includes the same setting in the paired table. Use a fresh directory for each export. From the repository root, the following commands compare the two preferences and export the selected runtime.

```sh
swift build -c release -j 1 --product neural-skin
cli="$(swift build -c release --show-bin-path)/neural-skin"
mkdir -p build
"$cli" dent Examples/Dents.nskinproject --out build/posed.obj --posed-dents
"$cli" dent Examples/Dents.nskinproject --out build/checked.obj --guard-folds
"$cli" export-elastic Examples/Dents.nskinproject --out build/checked --guard-folds
for seed in 142857 22877 772381 615031 987037 318739
do
    "$cli" check-rigs --guard-folds --seed "$seed" > "build/checked-$seed.json"
done
```

The sample demonstrates the workflow. The two OBJ outputs should match when a probe stays on one side of the limb.

## Decision rule

The check considers only accepted spheres or capsules. For each probe, find the deepest initially covered vertex. Require penetration **greater than 20 mm**. A second covered vertex on that same probe must be **more than 80 mm away in bind space** and have a skinning weight on the opposite side of 0.5. The distance uses the existing study's remote-coverage scale. The detector does not know which vertex was originally pressed and uses the deepest one as its anchor.

Only a flagged frame with the preference enabled performs the second solve. At a covered vertex on a flagged probe, both candidate shifts must exceed 3 mm and their dot product must be negative. A right angle is insufficient. Comparing the shifts in rest space preserves the angle because the same rotation applies to both. If any sample meets those conditions, use the rest solution for the entire frame, keeping the 20 mm surface bound. A whole-frame decision avoids a seam between neighbouring vertices. It can also change another simultaneous contact. There is no temporal hysteresis.

The limits are inherited from the surface budget, remote-coverage distance, hinge midpoint and accuracy criterion. No pose index, seed, probe name or reference displacement enters the decision.

The [offline geometry audit](FoldAudit.md) tried requiring fewer reversed surface triangles and no extra penetration. On two new seeds this switched one pose out of 1,000 and worsened its group’s p95. It has no effect on this preference or on playback.

## How to read the study

The development probe used seeds 761 and 3900. Switching every deep fold to the rest solution gave worse accuracy on the development cases. Choosing the result with less geometric penetration was unreliable as well. In a diagnostic subset of three in-range poses with opposing shifts and substantial disagreement, the original rest solution raised the pooled dent p95 from 17.34 to 39.77 mm. This is why the switch is an explicit operator preference. The default keeps the posed solution and flags the risk.

The four previous cohorts are regression checks. The two new seeds were reserved before selecting the rule. All trials use the same generated limbs, training sweep, depth schedule, reference tolerances and included vertices as the [original study](PosedStudy.md). The full table preserves remote coverage, failed references, rejected probes and the over-budget 21–30 mm groups. `uncheckedFootprintP95MM` measures the original posed prediction. `footprintP95MM` includes the requested fallback. `foldRiskPoses`, `foldChecks` and `foldFallbacks` count frames. `maximumBranchDifferenceMM` is absent when no comparison ran.

## Full results

The [150-group CSV](FoldStudy.csv) includes all poses and both choices. Every previously published baseline was reproduced. The measurements below compare the posed solution with the explicit rest preference enabled. Pass counts refer to loaded contact p95 strictly below 3 mm. Mean error weights covered samples. The 11–20 mm rows are subsets of the 1–20 mm rows.

| Seeds and depth | Poses | Compared | Switched | Groups passing, posed → preference | Mean error, mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| Previous four, 11–20 mm | 660 | 60 | 3 | 26 → 26 of 40 | 0.724 → 0.751 |
| Previous four, 1–20 mm | 1,340 | 108 | 6 | 49 → 49 of 80 | 0.737 → 0.763 |
| New two, 11–20 mm | 330 | 30 | 5 | 12 → 12 of 20 | 0.795 → 0.815 |
| New two, 1–20 mm | 670 | 50 | 5 | 25 → 25 of 40 | 0.741 → 0.754 |
| All six, 21–30 mm | 990 | 129 | 8 | 0 → 0 of 30 | 2.494 → 2.517 |
| All six, 1–30 mm | 3,000 | 287 | 19 | 74 → 74 of 150 | 1.575 → 1.598 |

### Every group that switched

These are **loaded-contact p95 distances in millimetres**. The last column is the largest difference between the two candidates at any covered vertex on a flagged probe in that group. Large disagreement can accompany either a better or a worse outcome.

| Seed | Fixture | Depth, mm | Switched frames | Posed → preference, mm | Peak difference, mm |
| --- | --- | ---: | ---: | ---: | ---: |
| 142857 | Arm sphere | 16–20 | 2 | 8.14 → 12.66 | 33.44 |
| 142857 | Arm sphere | 21–30 | 1 | 6.38 → 7.17 | 17.37 |
| 142857 | Arm capsule | 21–30 | 1 | 20.53 → 20.55 | 26.86 |
| 22877 | Arm capsule | 21–30 | 2 | 20.45 → 22.18 | 39.16 |
| 22877 | Thigh sphere | 21–30 | 1 | 7.54 → 8.08 | 39.88 |
| 22877 | Calf sphere | 1–5 | 1 | 11.63 → 48.54 | 39.87 |
| 772381 | Arm sphere | 1–5 | 1 | 41.74 → 7.25 | 39.36 |
| 772381 | Arm capsule | 1–5 | 1 | 26.59 → 27.82 | 22.86 |
| 772381 | Arm capsule | 11–15 | 1 | 3.77 → 8.45 | 34.09 |
| 772381 | Arm capsule | 21–30 | 1 | 19.93 → 20.60 | 36.13 |
| 772381 | Calf sphere | 21–30 | 1 | 9.60 → 9.12 | 33.14 |
| 615031 | Calf sphere | 21–30 | 1 | 7.46 → 7.80 | 39.65 |
| 987037 | Thigh sphere | 11–15 | 1 | 5.54 → 1.80 | 34.90 |
| 318739 | Arm capsule | 11–15 | 2 | 7.78 → 9.72 | 28.24 |
| 318739 | Calf sphere | 11–15 | 1 | 4.29 → 4.20 | 10.33 |
| 318739 | Slab sphere | 11–15 | 1 | 2.67 → 18.99 | 37.83 |

On the unseen seeds 987037 and 318739 the thigh crossed into the passing range while the slab crossed out. Counting only passes conceals both changes. A selection that works at one angle can also change a neighbouring frame. Inspect motion on both sides of the warning.

## Host integration

The [NSKP v3 table](NSKIN_FORMAT.md#optional-fold-check--nskp-version-3) selects the preference. Use `nskin_elastic_pair_capacity(&asset, maxProbes)` to size the pair array. Nonempty v3 calls need an additional row of scratch so the host can compare complete solutions without allocating each frame. A v1 or v2 caller retains the original capacity. A call with zero probes requires no workspace.

Pass a pointer to `nskin_elastic_report` as the final argument to `nskin_elastic_apply_report` to inspect `fold_risk`, `fold_checked`, `rest_fallback` and `maximum_disagreement_m`. The discrepancy is in **metres**. The v2 reader reports risk but retains the original posed answer. `nskin_elastic_apply` remains available when the host needs only the output displacements. The check does not change the standard NSKN model or recalibrate reaction forces.

### Runtime checks

Run `./script/check_elastic.sh` for C99 checks. On the 660-vertex arm, NSKP v3 and v2 each occupy 401,792 bytes. The v3 scratch requirement at eight probes is 316,412 bytes on arm64, including 26,400 extra bytes for the preserved candidate. Zero contacts still give bit-identical skinning without scratch.

The six seeds above also generated separate parity streams with `check-dents --guard-folds`, 100 sphere and 100 capsule frames per seed. These use the 1–20 mm replay schedule. Swift and C99 reported the same 123 comparisons and nine fallbacks across 1,200 frames. The maximum absolute component difference was 2.08 × 10⁻⁶ m or less against a 10⁻⁵ m limit. The seed 772381 pair of streams also passed under AddressSanitizer and UndefinedBehaviorSanitizer.

One Apple M5 run averaged 2,241 µs for eight 10 mm spheres at zero flexion over 100 repetitions. That case required just the posed solve. A flagged frame runs a second CPU solve. The application is responsible for fitting this extra work into its frame budget. The new mode has no dedicated GPU timing result.
