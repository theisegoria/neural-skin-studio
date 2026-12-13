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

## Optional sphere footprints

The [footprint runtime](../Runtime/nskin_patches.h) rebuilds a surface stencil from the existing rest table and the host-supplied project cell spacing in metres. There are no additional model bytes. Existing v3 readers can continue using the point fields.

The separate SDP1 file created by the [diagnostic command](Engine.md#sphere-footprints) is only a parity fixture. It starts with ASCII SDP1, the model vertex count and Float32 cell spacing. Exactly 100 frames follow. Each frame contains a Float32 angle in radians, a sphere count, that many Float32 XYZR records in posed metres, the undented posed XYZ triples and the expected rest-space XYZ displacement triples, each in vertex order. Counts are little-endian UInt32. The checker requires a matching v3 model. No diagnostic data is required during playback.
