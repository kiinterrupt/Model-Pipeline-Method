# RPM1 container format

Single-file skinned character: skeleton, mesh, skin weights, inverse bind
poses and albedo texture. Little-endian throughout. There is no public spec —
this document and `include/rpm_model.h` are the authority, and the loader is
what actually defines it.

Verified against the reference asset: 83 bones, 4712 verts, 23514 indices
(7838 tris), every skin weight set summing to 1.0, every bone index in range.

## Layout

| Offset | Type | Field |
|---|---|---|
| 0 | `char[4]` | magic `RPM1` |
| 4 | `u32` | version, must be `1` |
| 8 | `u32` | `boneCount` (1..1024) |

### Bone table — `boneCount` entries, variable size

| Type | Field |
|---|---|
| `u8` | name length |
| `char[len]` | name, not NUL-terminated |
| `i32` | parent index, `-1` for root |
| `f32[3]` | local translation from parent |
| `f32[4]` | local rotation, quaternion, **w last** |
| `f32[3]` | local scale |

**A parent must precede its child.** The loader rejects the file otherwise.
This is what lets `BuildBind` and `SolvePose` do a single forward pass instead
of a recursive walk — by the time a bone is reached, its parent's world matrix
is already final.

### Mesh header

| Type | Field |
|---|---|
| `u32` | `meshCount` (only the first is read) |
| `u8` + `char[len]` | mesh name, conventionally `"custom"` |
| `u8[3]` | padding, always `00 02 00`, purpose unknown, skipped |
| `u32` | `vertCount` (≤ 1,000,000) |
| `u32` | `indexCount` (≤ 4,000,000) |
| `u32` | skin bone count — same as `boneCount`, unused |

### Vertices — `vertCount` × 56 bytes

| Offset | Type | Field |
|---|---|---|
| 0 | `f32[3]` | position |
| 12 | `f32[3]` | normal |
| 24 | `f32[2]` | UV |
| 32 | `u16[4]` | bone indices into the bone table |
| 40 | `f32[4]` | weights, must sum to 1.0 |

Stride is asserted at compile time and mirrored byte-for-byte by the D3D11
input layout in `model_render.cpp`. Change one, change both.

Weights are **not** renormalised in the shader — the asset is expected to have
done it. `glb_to_rpm.py` normalises on conversion.

### Indices — `indexCount` × `u32`

Triangle list. Every index is bounds-checked against `vertCount` on load; one
bad index faults the GPU rather than producing a visible artefact, so this is
validated rather than trusted.

### Inverse bind poses

| Type | Field |
|---|---|
| `u16[boneCount]` | bone index table, read past |
| `f32[16] × boneCount` | inverse bind matrices, **column-major** |

Stored column-major (translation in the 4th column, indices 3/7/11) and
transposed on load into the row-vector convention everything else uses.

**These must be used, not rebuilt from the hierarchy.** An engine bindpose
folds in the skinned mesh renderer's own transform, which a parent-chain walk
cannot reproduce. Deriving them instead leaves the torso roughly right — those
bones sit near the mesh root, so the error is small — while the limbs splay
outward, because the error grows with distance from the root.

Sanity check on load: bone 0 is the model root, so its inverse bind pose must
be identity. If it is not, the block is misaligned and the matrices are worse
than useless; the loader drops them and falls back to deriving, and
`authoredBind=0` appears in the log.

### Texture

Everything from the first PNG signature (`89 50 4E 47 0D 0A 1A 0A`) to EOF.
Optional — a model with no texture renders white rather than failing to load.

## Handedness

The container is **left-handed** (+Z away from the viewer), matching Unity.

glTF is right-handed, so `glb_to_rpm.py` converts on the way in:

```
vertices/normals   p' = (x, y, -z)
matrices           M' = S · M · S,   S = diag(1, 1, -1, 1)
```

Matrices are converted rather than quaternions because `S·M·S` is exact, while
the quaternion equivalent has two plausible sign conventions and only one is
right. Negating Z also mirrors the mesh, which reverses triangle winding — the
converter swaps two indices per triangle to restore it.

Skip any part of this and the model is mirrored: left hand on the right arm,
every bone driven by its opposite number.

## Failure modes

| Symptom | Cause |
|---|---|
| `Load` returns false immediately | bad magic, version ≠ 1, or file < 32 bytes |
| `Load` returns false after parsing bones | a child precedes its parent |
| Limbs splay outward from the torso | `authoredBind=0` — bind block misaligned |
| Model mirrored | Z negation skipped in conversion |
| Faces missing / inside-out | winding not fixed after Z negation (renderer runs with culling off, which hides this) |
| Head driven by an eyeball | bones matched by index instead of by name |
| Renders white | no PNG found after the index block |
