# NSKN contact extension

Versions 1 and 2 remain as specified in the [engine guide](Engine.md#runtime-format). The optional version 3 writer preserves the v1 static payload through the final decoder weight, apart from the version word. A little-endian directory and its payload follow. Offsets below are relative to the end of that static payload. All counts are UInt32. All vectors are three consecutive Float32 values.

| Offset | Contents |
| ---: | --- |
| 0 | ASCII DENT |
| 4 | Optional temporal byte count G, either zero or the complete v2 GRU1 block size of 7,876 bytes |
| 8 | Handle count H, 1–256 |
| 12 | Sparse record count M |
| 16 | Float32 selection radius in metres |
| 20 | G bytes, including GRU1 when present |
| 20 + G | H records of vertex index and outward rest normal. The rest position is at that vertex in the original rest table. |
| 20 + G + 16H | H + 1 ascending record offsets from 0 through M |
| 24 + G + 20H | M records of vertex index and XYZ displacement per metre of handle indentation, sorted by vertex within each handle |
| 24 + G + 20H + 16M | H × H row-major response matrix. Row i measures inward displacement at handle i due to a unit indentation at the column handle. |

The matrix and sparse fields are displacement ratios. Their amplitudes have units of metres. They do not encode reaction forces. Validate byte length, ranges, indices and finite values before use. A v1 or v2 model has zero handles. Add the contact displacement in rest space alongside the learned correction, then perform the usual joint transform.

## Version 4 · Optional reaction and release data

`train --reactions` selects version 4 and implies dents. The payload through the end of the DENT matrix has the v3 layout, including the optional GRU. The file then contains exactly one FRC1 block. Offsets below start immediately after the matrix.

| Offset | Little-endian contents |
| ---: | --- |
| 0 | ASCII FRC1 |
| 4 | UInt32 record size, exactly 12 |
| 8 | Float32 mass-proportional drag in s⁻¹, 10–2,000 |
| 12 | Float32 calibration indentation in metres, 0.003 |
| 16 | H triples of Float32 values, in DENT handle order |

Each triple stores positive normal compliance in metres per newton, natural frequency in Hz (0.25–2,000) and dimensionless damping ratio (0.001–8). Current exports use effective compliance at the recorded calibration indentation. Initial v4 writers used the tangent at zero. Both use the stored metres-per-newton scalar directly. Reject nonfinite values, invalid sizes and trailing bytes. Fitted modes describe zero-speed release. They are independent of the temporal GRU. The additional size is 16 + 12H bytes. For the point-contact API and limitations see the [contact guide](CONTACT_INTERFACE.md#point-loads-and-host-coupling).

Readers updated for v4 still accept v1–3. Earlier readers reject v4. Use the ordinary `--dents` export for older hosts. Never infer force units from the v3 normalised matrix alone.

## Fixed point loads · NSKA version 1

`point-loads PROJECT --out NEW_FOLDER` pairs the unchanged version 4 `Skin.nskinmodel` with `Skin.nskinanchors`. This optional table has its own little-endian envelope. The paired NSKN has no extra bytes. Read both files with [nskin_anchors.h](../Runtime/nskin_anchors.h) or [PointLoads.swift](../Runtime/PointLoads.swift).

| Byte offset | Field |
| ---: | --- |
| 0 | ASCII NSKA |
| 4 | UInt32 version, exactly 1 |
| 8 | UInt32 size of the paired model in bytes |
| 12 | UInt32 site count S, 1 through H |
| 16 | UInt64 FNV-1a on the complete paired model |
| 24 | UInt64 FNV-1a on the first 24 bytes followed by the records |
| 32 | S records of 36 bytes each, strictly increasing by vertex |

Each record contains a zero-based UInt32 vertex at offset 0, UInt32 handle at 4, three Float32 components of its unit rest normal at 8, positive Float32 compliance in metres per newton at 20, Float32 forces in newtons at 8 and 16 mm at offsets 24 and 28, then the UInt32 maximum depth in millimetres at 32. The limit is 16 or 20. Require exactly `32 + 36S` bytes, distinct handles, a valid vertex and normal resolving to that handle, finite values and strictly increasing forces at 3, 8 and 16 mm. The 3 mm force is 0.003 divided by the stored compliance.

For each hash start at 14695981039346656037, XOR each byte, then multiply by 1099511628211 modulo 2⁶⁴. Compare both digests before use. They detect accidental swaps or changes. They provide no proof of origin.

The [contact guide](CONTACT_INTERFACE.md#export-checked-point-loads) describes the calibration, error checks and limits. Each stored vertex has its own extrapolation limit.

## Optional sphere and capsule footprints

The [footprint runtime](../Runtime/nskin_patches.h) rebuilds a surface stencil from the existing rest table and the host-supplied project cell spacing in metres. There are no additional model bytes. Existing v3 readers can continue using the point fields.

The separate SDP1 file created by the [diagnostic command](Engine.md#sphere-and-capsule-footprints) is only a parity fixture. It starts with ASCII SDP1, the model vertex count and Float32 cell spacing. Exactly 100 frames follow. Each frame contains a Float32 angle in radians, a sphere count, that many Float32 XYZR records in posed metres, the undented posed XYZ triples and the expected rest-space XYZ displacement triples, each in vertex order. Counts are little-endian UInt32. The checker requires a matching v3 model. The CDP1 file written by `--capsule-out` has the same layout with ASCII CDP1 and, per capsule, seven Float32 values: the first axis end XYZ, the radius and the second axis end XYZ. No diagnostic data is required during playback.

## Elastic patch companion · NSKP version 1

An optional pair uses an unchanged version 3 or 4 `Skin.nskinmodel` and a little-endian `Skin.nskinpatch`. The model alone still works with the original point and fast footprint APIs. The additional file supplies the topology and painted material needed for the local elastic solver. Export the two together. Any model-byte change requires regenerating the pair.

| Offset | Contents |
| ---: | --- |
| 0 | ASCII NSKP |
| 4 | UInt32 version, exactly 1 |
| 8 | UInt32 V, equal to the paired model's vertex count |
| 12 | UInt32 N, lattice node count, 4 to 80,000 |
| 16 | UInt32 T, tetrahedron count, 6 to 60,000 and divisible by 6 |
| 20 | Float32 cell spacing in metres, 0.005 to 0.25 |
| 24 | Float32 shear coefficient 1 − 2ν, 0.019 to 0.801 |
| 28 | UInt32 model length in bytes |
| 32 | UInt64 FNV-1a over the exact NSKN bytes |
| 40 | UInt64 FNV-1a over bytes 0–39 followed by bytes 48 through the end |
| 48 | V rows of eight (UInt32 node index, Float32 weight) pairs. Each row sums to one. |
| 48 + 64V | N Float32 attachment factors, one per node |
| 48 + 64V + 4N | T records of 56 bytes. Four distinct UInt32 node indices, nine Float32 entries of the inverse rest edge matrix in column order, then a Float32 material gain |

Reject trailing data, nonfinite values, out-of-range or repeated tetrahedron indices and incompatible models. Each hash starts at 14695981039346656037. XOR each byte, then multiply by 1099511628211 modulo 2⁶⁴. These checks catch mismatched pairs and accidental damage. They cannot authenticate an untrusted source. The companion applies only to sphere and capsule displacements. Existing v4 reaction modes remain point-load estimates.

The verification streams SDP2 (sphere) and CDP2 (capsule) use the exact framing described for SDP1/CDP1. Their expected displacements come from the local elastic solve. These are test inputs only. Hosts load the paired model and table and receive their own colliders from the game.

## Posed elastic patch companion · NSKP version 2

The optional posed solver sets the UInt32 at offset 4 to 2. All other v1 fields and the NSKN model layout stay the same. At offset 48 + 64V + 4N + 56T, append exactly 17 frames of N Float32 XYZ triples in node order. Coordinates are in the unloaded, posed frame in metres. Frame i samples the guarded training lattice at 135° × i / 16, with i from 0 through 16. Interpolate coordinates linearly between consecutive frames. This adds 204N bytes. Include those bytes in the table digest at offset 40.

Reject nonfinite coordinates and coordinates outside ±4,096 m. Readers that support only v1 must reject v2. Use ordinary elastic export for those hosts. Both versions accept the same SDP2 and CDP2 diagnostic framing. Generate the vectors with the same solver and training options as the exported pair.

## Optional fold check · NSKP version 3

The fold check uses the same binary layout as version 2. The UInt32 version at offset 4 is 3. The digest at offset 40 covers that change. This explicit version tells a receiving host to check folded contacts, even if the original project is unavailable. An older reader must reject the table. The paired NSKN model and SDP2 or CDP2 diagnostic framing stay unchanged. A version 3 host needs one extra scratch pair per vertex for a nonempty probe list. Use `nskin_elastic_pair_capacity` to size the buffer for any version.
