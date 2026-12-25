<img src="Resources/IconArtwork/Previews/Default-128.png" width="112" alt="">

# Neural Skin Studio

Study how a skinned mesh bends and train a compact corrective model.

**Developer preview** · macOS 27 on Apple silicon · Swift 6 · Apache-2.0

## Try the sample

Open `NeuralSkinStudio.xcodeproj` with Xcode 27 and run the app, or use `./script/build_and_run.sh`. Open [Sample.nskinproject](Examples/Sample.nskinproject) from the File menu. The sample uses generated data and runs locally.

Compare linear blending and dual-quaternion skinning with an elastic lattice solve. Scrub the generated elbow before trying a rigged mesh.

The current source adds [external contact](docs/Engine.md#external-contact) to **Solve**. Try **Sphere probe** or import [Press.json](Examples/Press.json). For the [precomputed dent preview](docs/Engine.md#precomputed-dents), open [Dents.nskinproject](Examples/Dents.nskinproject) and choose **Preview**. These experiments are newer than the 0.1 preview. Force estimates are uncalibrated.

To press the forearm from both sides, import [PressBoth.json](Examples/PressBoth.json) into the Dents example. The [sphere and capsule footprint guide](docs/Engine.md#sphere-and-capsule-footprints) includes reproducible reference comparisons and C99 and Metal checks.

For a deeper press, enable **Precomputed dents → Refine dents with elasticity** in **Preview**. Pause and use **Export Pose…** to save the displayed mesh in metres. The [loaded-pose study](docs/Engine.md#local-elastic-dents) compares this option with the fast footprint on identical poses, including the folded limbs and deep capsule contacts that still miss the accuracy target.

For an already bent limb, turn on **Guard volume during training** in **Train**. Then select **Use trained lattice poses** under elastic refinement in **Preview**. The [posed-contact study](docs/PosedStudy.md) compares both methods on the same contacts. The 20 mm displacement limit can prevent a good fit when one probe also presses the other side of a folded joint.

If Preview reports **Folded contact · Beyond 20 mm**, inspect that pose against the converged Solve view. **Prefer rest solve on opposing folds** lets you compare an alternative. It helped 4 of 16 affected groups and worsened 12 in the [fold study](docs/FoldStudy.md). Leave the preference off for general use. **Peak solver difference** measures disagreement in millimetres.

For the same correction in a game, choose **Export → Model with elastic contacts**. Load the resulting pair with [the optional C99 host](docs/Engine.md#portable-elastic-contact-playback). The [painted forearm](Examples/Elastic.nskinproject) shows how stiffness and a temporal model can be combined. The separate **Skin model** export preserves the fast path.

In **Solve**, turn on **Convergence study** to check a pose against the tighter [contact reference](docs/Engine.md#converged-contact-reference). Check the residual, penetration and inverted cells together. **Export Pose…** saves the displayed reference surface as OBJ in metres. The study leaves training and model exports unchanged.

Choose **Solve → Sphere Indentation…** to compare simulated forces against Hertz contact. Switch from **Local cubic** to **Trilinear** with one surface split to see how much a coarse mesh can miss on a shallow press. Choose **Extra depths** and eight splits to see where even the cubic result exceeds the limit. **Save Report…** exports the same measurements as the [command-line study](docs/Engine.md#local-cubic-contact-study). Both run on a separate test block and leave your character unchanged.

In **Train**, **Guard volume during training** fits 49 converged poses and stops if a solved target contains an inverted cell. On four synthetic rigs, the [held-out comparison](docs/Engine.md#guarded-training) measured p95 surface errors of 0.025–0.095 mm against the same reference used to score the default model. Training costs more. The runtime still reads the same model format.

Drag to orbit, use the zoom slider to inspect details, and double-click to reset the camera. Save the project to preserve the inputs. Export creates a separate runtime artifact.

## Xcode

Open [NeuralSkinStudio.xcodeproj](NeuralSkinStudio.xcodeproj) directly. Select **My Mac** on Apple silicon. XcodeGen and a development team are unnecessary for local builds.

| Shared scheme | What to run |
| --- | --- |
| `NeuralSkinStudio` | ⌘R opens the editor. Choose File → Open Demo. ⌘U runs the kit tests. Product → Archive includes the CLI. |
| `NeuralSkinStudioCLI` | ⌘R runs `neural-skin --help` in the debug console. Edit the Run arguments to try a command with an absolute sample path. |
| `NeuralSkinStudioTests` | ⌘U runs the Swift Testing suite without opening a document. |

The static library target `NeuralSkinStudioKit` contains the processing code used by all three schemes. It shares its sources with the Swift package. The checked-in project contains no machine-specific paths or signing team.

## Command line

```sh
swift build
cli="$(swift build --show-bin-path)/neural-skin"
mkdir -p build
"$cli" inspect Examples/Sample.nskinproject
"$cli" preview Examples/Sample.nskinproject
"$cli" export Examples/Sample.nskinproject --out build/Example.nskinmodel
"$cli" --help
```

[Engine guide](docs/Engine.md) · [Runtime](Runtime) · [Architecture and roadmap](docs/Roadmap.md) · [Contributing](CONTRIBUTING.md) · [Packaging](docs/Release.md)

## Compare dent release

Open **Preview → Dent Release…** to compare the lattice simulation and its fitted response after lift-off. The sheet also compares two estimates of the static point load just before lift-off. It leaves the current document unchanged. In [the 77-handle study](docs/CONTACT_INTERFACE.md), all 77 handles met both timing goals. The timing-aware fit increases median RMS displacement error from 0.167 to 0.188 mm. Choose **Fit details** to inspect the held-load solve.

For opt-in per-contact loads in newtons and a fitted release mode per handle, export with `neural-skin train Examples/Sample.nskinproject --out arm.nskinmodel --reactions`. Read the [host coupling guide](docs/CONTACT_INTERFACE.md#point-loads-and-host-coupling) before applying forces. The old `--dents` path still writes v3. Physical calibration against measured materials remains open.

### Check the contact point before applying a force

Choose **Solve → Point Loads…** to compare the force at one mesh vertex with the nonlinear reference and the nearest handle. Switch to **Untrained neighbour** to see what happens when you reuse the same calibration a short distance away. On the example arm, the curve met the 20% error limit at all 462 checked loads on calibrated vertices and only 221 of 462 on nearby vertices.

Choose **Export Game Files…** from the calibrated view for the checked selection. The [paired C99 and Swift readers](docs/CONTACT_INTERFACE.md#export-checked-point-loads) look up the exact vertex and enforce its depth limit. Each force stands alone. Use the coupled solver for simultaneous contacts.

If the game only has a collision point, [match it against the current pose](docs/CONTACT_INTERFACE.md#match-a-contact-on-the-posed-surface). The reader reports the closest two mesh vertices and their distances. It rejects ambiguous points, untrained vertices, incompatible normals and excess depth. The [callable C example](Runtime/point_contact_example.h) opens a pair, advances an animated instance and queries a contact.

```sh
swift run -c release neural-skin point-loads Examples/Dents.nskinproject --vertex 559 --out ArmPoint
./script/check_points.sh
```

A 10 mm press on the example arm met the 20% force tolerance at all 77 precomputed points. Moving to distant vertices assigned to those points reduced that result to 30 of 77. For a known fixed site, try the optional calibration and compare it with the nonlinear reference.

```sh
swift run -c release neural-skin check-reactions Examples/Dents.nskinproject --vertex 559 --depth-mm 20 --profile
```

Across 77 sites and 18 test depths the two-knot profile met the force bound in 1,386 of 1,386 cases. It uses the same synthetic rig at fit and test time. The [C99 contact host](Runtime/check_host.c) also reproduces two unstable delayed-force cases. Its optional correction completed three ten-minute simulated holds using a single fixed direction. A separate [step for several contacts](docs/CONTACT_INTERFACE.md#several-contacts-sliding-sites-and-turning-normals) handles more than one body, sliding sites and turning normals, with normal forces only. Read the [measurements and integration limits](docs/CONTACT_INTERFACE.md#reproduce-the-host-and-point-checks) before reusing either approach.

## Project history

After an edit, choose **Keep History** to save undo and redo with the `.nskinproject` file. Use **Project History** in the toolbar to inspect edits, change the storage limit or relink a moved asset. Try a contact change, a different lattice or a dent setting. Solver caches and training outputs stay outside the document.

The editor checks an existing export against the saved project and any unsaved links, including undo and redo. Choose a different destination for a linked file or a project document. If the destination changes while the export is running, the editor leaves the new file alone. For **Corrected body cache**, choose a new folder. Cancelling or failing midway leaves that name free for a retry.

Open a writable copy of [History.nskinproject](Examples/History.nskinproject) to try it. Three edits are active. Choose **Edit → Redo** for “Enable dent preview and show handles”, then undo to return to the saved state.

A project with history may contain deleted data. Use the [history commands](docs/STUDIO_PROJECT.md) to make a clean copy of the current content before sharing.

```sh
mkdir -p build
work=$(mktemp -d "$PWD/build/history-demo.XXXXXXXX")
swift build -c release --product neural-skin
cli=.build/release/neural-skin
"$cli" history init Examples/Sample.nskinproject --out "$work/Working.nskinproject"
"$cli" history verify "$work/Working.nskinproject"
"$cli" history extract "$work/Working.nskinproject" --out "$work/Current.nskinproject"
```

## Send to Game

Use **Send to Game** (⌥⌘L) to publish a snapshot into a local development channel. The [Studio Link guide](docs/STUDIOLINK.md) covers optional sending after save, file transfer and host acknowledgements. This tool supports `.nskinmodel` skin models. Check the host skeleton and bind pose before replacing a model.

To send an existing asset, substitute its path in `neural-skin link send Forearm.nskinmodel --channel preview --id sample`. Use the returned sequence number with `neural-skin link status --channel preview --seq 1`. Run `./script/check_link.sh` for an isolated sender and C99 receiver check. The inspection receiver deliberately rejects updates.

## Local benchmarks

Run `neural-skin bench` to record a local measurement. The [benchmark guide](docs/Benchmarks.md) explains how to compare measurements, combine histories and interpret alerts.

The CPU gate solves the included bent limb with a contact probe. It records solve time, elastic energy density, the maximum penetration in millimetres and the absolute volume-ratio error in three regions. One millimetre is the penetration alert threshold. This is independent of the unresolved contact-force calibration.

## Verification

Run `swift test` for package checks. Run `./script/verify_xcode.sh` to test all three shared schemes and compare the standalone and embedded commands. On a Mac with a graphical login, `./script/test.sh` also builds the application, checks sample reproducibility and export, opens the sample in a dedicated instance and waits for a completed offscreen Metal frame and verified test process exit. Use a new output path for each export.

| Check | Evidence |
| --- | --- |
| Build | Swift package and Xcode application |
| Tests | [Test sources](Tests) and the local verification script |
| Device | The smoke check covers a Mac GPU frame. External hardware and host-game behaviour require separate testing. |
| Reference | See the [engine guide](docs/Engine.md) for methods, limits and reproducible checks. |

This is a source preview. Published binaries, when available, are distributed through GitHub Releases.

## License

[Apache License 2.0](LICENSE) · [NOTICE](NOTICE)
