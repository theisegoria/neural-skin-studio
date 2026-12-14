# Dents on a bent limb

Use the trained lattice when a contact presses a bent limb. This option spends more CPU time on each active patch. The original point, fast footprint and [rest-space elastic](Engine.md#local-elastic-dents) paths remain available.

**The 3 mm target is still open.** On the two new seeds, 14 of 20 deep-contact groups met the limit, up from 7. For one shallow arm sphere group the loaded-contact p95 rose from **7.25 to 41.74 mm**. Inspect folded poses with the converged reference before selecting this option for a character.

The [follow-up fold check](FoldStudy.md) reports when the same probe presses deeply across the joint. An explicit preference can switch that frame back to the rest solve when the two responses materially oppose each other. The measurements below retain the unchecked posed solution.

## Try it

1. Open [Dents.nskinproject](../Examples/Dents.nskinproject). In **Train**, turn on **Guard volume during training**. This uses a stricter offline solve and requires self-contact to be off.
2. In **Preview**, enable **Precomputed dents**, **Refine dents with elasticity** and **Use trained lattice poses**. Look for **Posed elastic** in the contact readout. Switch the last option off to compare the same press with the rest-space solve.
3. Pause and select **Export Pose…** for the displayed mesh. To compare against the CLI, match flexion, set exaggeration to 1, enable static correctives and disable the dynamic part.
4. For runtime files, choose **Export → Model with elastic contacts** and check **Use trained lattice poses**. Keep both files together. Exporting a standalone model omits the optional patch data.

From the repository root, run the following commands with a fresh output directory. The CLI option `--posed-dents` enables guarded training and elastic refinement.

```sh
swift build -c release -j 3 --product neural-skin
cli="$(swift build -c release --show-bin-path)/neural-skin"
mkdir -p build
"$cli" dent Examples/Dents.nskinproject --out build/bent.obj --posed-dents
"$cli" export-elastic Examples/Dents.nskinproject --out build/bent-pair --posed-dents
for seed in 142857 22877 772381 615031
do
    "$cli" check-rigs --posed-dents --seed "$seed" > "build/posed-$seed.json"
done
./script/check_elastic.sh --metal
```

## What changes

The native trainer already solves 49 unloaded poses in 2.8125° increments from 0° through 135°. Keep every third state, including both endpoints. Those 17 frames contain the positions of the lattice nodes. They use no contact cases or held-out loads. The basis, neural predictor and standard NSKN model bytes stay unchanged for the same training settings.

At playback, interpolate the two surrounding frames in world space. For a deformation gradient F₀ in that unloaded pose, the incremental stress is P(F₀ + ∇u) − P(F₀). Subtracting the unloaded force balances the pre-existing stress. Gravity and the constant part of skeletal attachment cancel. The remaining attachment acts on the displacement u. The rest-space path assumes F₀ is the identity, which misses strain near a bent joint.

The solver still selects two rings of tetrahedra around initially covered samples. It also tracks nearby surface samples within 20 mm of each accepted probe, so a sample that slides into a probe can acquire pressure. A separated probe cannot start a solve. For each of 96 steps, the normalized contact weight ramps from 1.2 to 6 during the first 48 steps, then stays at 6. Nonnegative contact multipliers update every 12 steps from step 24, adding 0.8 times the current signed penetration. The node step is capped at 12% of a cell, total internal travel at 35 mm and the final surface adjustment at 20 mm. A soft compression term adds pressure −c min(8, 125c), with c = max(0, 0.2 − det F). It approximates the guarded reference and cannot guarantee convergence or prevent inversion.

Up to eight spheres or capsules use this path. Larger batches, boxes and signed distance grids retain point responses in StudioKit. Rejected contacts stay in the accuracy measurements. The C99 elastic API accepts only spheres and capsules and rejects more than eight probes. Existing v4 point reaction estimates retain their original calibration.

## Evaluation

The [full CSV](PosedStudy.csv) includes all 100 groups, including each failed comparison and every 21–30 mm group. The five fixture and probe combinations, depth schedule, seeded selection of one to four handles, convergence limits, probe alignment and sampling rules are unchanged from the [previous study](ElasticStudy.csv). Each seed supplies 100 poses per combination. The first four depth bands contain 67 poses per combination and the over-budget band contains 33. Seed 761 was used during development. Seeds 142857 and 22877 check the published baselines. Seeds 772381 and 615031 were set aside before evaluating the final solver. The training and solver choices were fixed before these loads were generated. These are new contact configurations on the same synthetic rigs. Some random angles coincide with training angles.

The main measure is absolute distance to the loaded reference at vertices covered by any probe in the starting pose. Count a vertex only once per pose. The **dent** metric instead compares the two changes from unloaded to loaded position. Group p95 uses the sorted sample at zero-based index floor(0.95 × count). The threshold is strictly below 3 mm. Group counts treat each rig, probe, seed and depth interval separately. Mean contact errors weight vertices. Mean volume errors weight poses and use the absolute error of the change in enclosed mesh volume divided by rest volume.

The lower bound for each covered sample is max(0, distance from the predicted unloaded position to the target − 20 mm). The dent bound uses the length of the reference displacement in place of that distance. Even a perfect choice of direction cannot improve those bounds under the existing cap. The CSV reports each p95 floor and the number of samples whose floor alone is at least 3 mm. Other misses can still come from local approximation, the chosen direction around a probe, prediction error or an unresolved reference. A nominally shallow probe can also touch a remote segment of a folded limb. All such poses remain in the full-set measures.

The `within80MMOfJoint` columns use rest-mesh distance strictly below 80 mm from the single hinge. The `fartherFromJoint` columns cover the rest. Empty bands have blank fields. `surfaceMeanMM` and `surfaceP95MM` include all vertices, including untouched skin. `comparable` columns preserve the older restricted comparison separately.

### Unfiltered results

Arrows compare the original rest-space elastic solve with the posed solve. Each 11–20 mm row is a subset of the corresponding 1–20 mm row. The last row includes all 2,000 poses across both cohorts, including the 660 presses beyond the nominal budget. Volume error is a percentage of rest volume.

| Seeds and nominal depth | Poses | Covered samples | Groups below 3 mm, loaded | Groups below 3 mm, dent | Mean loaded error, mm | Mean volume error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Previous, 11–20 mm | 330 | 10,978 | 6 → 12 of 20 | 6 → 12 of 20 | 1.269 → 0.800 | 0.1836% → 0.1537% |
| Previous, 1–20 mm | 670 | 16,344 | 16 → 23 of 40 | 16 → 23 of 40 | 1.222 → 0.777 | 0.1333% → 0.1144% |
| New, 11–20 mm | 330 | 10,843 | 7 → 14 of 20 | 7 → 13 of 20 | 1.192 → 0.647 | 0.1787% → 0.1566% |
| New, 1–20 mm | 670 | 15,766 | 14 → 26 of 40 | 14 → 25 of 40 | 1.131 → 0.695 | 0.1307% → 0.1258% |
| New, 21–30 mm | 330 | 14,694 | 0 → 0 of 10 | 0 → 0 of 10 | 4.046 → 2.607 | 0.3840% → 0.2598% |
| All, 1–30 mm | 2,000 | 61,254 | 30 → 49 of 100 | 30 → 48 of 100 | 2.519 → 1.600 | 0.2229% → 0.1741% |

In the new 1–20 mm comparisons, the mean loaded error for the 3,463 samples within 80 mm of the joint decreased from 1.933 to 0.952 mm. For the other 12,303 samples it decreased from 0.906 to 0.622 mm. These figures include 89 poses with remote coverage, one excessive shift, three poses that missed reference convergence and two rejected contacts. The categories can overlap.

### New deep-contact p95 by fixture

Each cell gives the original and posed **loaded-contact p95 in millimetres**. All 20 groups improved. Six remained above 3 mm. None of those six had a p95 lower bound at or above 3 mm. The cap alone therefore cannot explain these misses.

| Rig and probe | 772381, 11–15 | 772381, 16–20 | 615031, 11–15 | 615031, 16–20 |
| --- | ---: | ---: | ---: | ---: |
| Arm sphere | 3.48 → 1.62 | 2.31 → 0.72 | 2.91 → 1.40 | 2.49 → 0.67 |
| Arm capsule | 8.45 → 3.77 | 7.06 → 5.15 | 9.58 → 6.85 | 6.67 → 4.11 |
| Thigh sphere | 3.28 → 0.86 | 3.71 → 1.40 | 1.31 → 0.71 | 9.31 → 4.35 |
| Calf sphere | 4.94 → 0.89 | 9.94 → 6.35 | 1.35 → 0.64 | 6.61 → 2.37 |
| Slab sphere | 1.75 → 0.86 | 4.50 → 0.88 | 7.99 → 2.95 | 1.96 → 0.76 |

At seed 615031 the 11–15 mm slab passed on loaded distance (2.95 mm) but missed on dent distance (3.01 mm). The distinction matters when the predicted unloaded surface differs from the reference.

### Failures retained

- The new 1–5 mm arm sphere group at seed 772381 had 113 covered vertices across 17 poses. Two poses had remote coverage. All references met the convergence limits. The 20 mm cap gives a p95 floor of 4.95 mm, well below the 41.74 mm result. Restricting the comparison to the other 15 poses would give a misleading dent p95 of just 0.05 mm.
- The previous seed 142857 also regressed in the 1–5 mm thigh sphere group from 9.67 to 21.39 mm. Overall, absolute p95 improved in 95 of the 100 groups. No group was removed for instability.
- Every 21–30 mm group missed the accuracy target and had a cap floor of at least 3 mm. On the two new seeds 12 poses in this range missed reference convergence. One calf pose at seed 772381 inverted a reference tetrahedron, reaching a minimum signed volume ratio of −0.0207.
- The comparisons use a single hinge and numerical tissue model. They give no physical calibration or guarantee for imported rigs, other joints, animating probes or extreme pose exaggeration.

## Portable playback

Load the paired [NSKP v2 table](NSKIN_FORMAT.md#posed-elastic-patch-companion--nskp-version-2) with [nskin_elastic.h](../Runtime/nskin_elastic.h). Existing NSKP v1 pairs remain readable. Recompile the header and size every buffer using its current types. On the 660-vertex arm the table grew from 224,516 to 401,792 bytes, an extra 204 bytes for each of 869 nodes. The posed table costs about 5,218 bytes per handle over the standalone 77-handle model. The eight-probe scratch allocation takes 290,012 bytes on arm64, excluding model, table, pose and output arrays. The solver allocates no heap storage. A zero-contact call clears the shifts without scratch and preserves the undented skinning result bit for bit.

In an early check, a folded capsule gave a maximum Swift-to-C coordinate difference of 25.58 µm, above the 10 µm limit. Tiny rounding differences can accumulate over many updates. The C99 code now matches the Swift SIMD operation order, using explicit fused products for matrix multiplication and cross products and separate scalar operations elsewhere. The Clang header scopes contraction settings to the affected functions. For other compilers, disable implicit floating-point contraction and rerun the parity check. Avoid fast-math transformations.

On an Apple M5 the revised C99 header passed the same 100 sphere and 100 capsule poses at seed 761. Both peak rest-space component differences were 5.59 × 10⁻⁹ m. The C99 solve of eight 10 mm spheres at zero flexion averaged 4,290 µs of CPU time over 100 repetitions, including detection and displacement generation. The fast footprint averaged 31.2 µs. This is one run on a shared machine. Check the cost on the target host.

The same 200 cases passed with AddressSanitizer and UndefinedBehaviorSanitizer. Two additional 200-pose sweeps on the arm at seeds 772381 and 615031 and another 200 poses on the painted, dynamic v4 arm at seed 615031 kept the C peak below 7.46 × 10⁻⁹ m. These `check-dents` streams use the separate 1–20 mm parity schedule. They test agreement between implementations. The `check-rigs` table above measures accuracy against the nonlinear reference.

In a headless Metal run, the displacement-add and skinning passes averaged 140.6 µs for eight active handles at zero flexion. They averaged 321.9 µs for the sphere sweep and 211.0 µs for the capsule sweep. Each mean uses 99 command-buffer durations after one warm-up. The maximum CPU-to-Metal posed coordinate difference across the 300 frames was 7.45 × 10⁻⁸ m. These GPU times exclude CPU contact detection and solving, inference, allocations and presentation. The elastic solver itself runs on the CPU.
