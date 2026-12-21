# 3D character model pipeline

Loads a rigged, skinned character from a single file and draws it in D3D11,
posed live from 18 tracked joint positions. GPU skinning, one draw call per
character, no dependency on the host application's own renderer beyond a
device, a context and a render target.

## What it does

Given **18 world-space joint positions**, it renders a full 83-bone character.
The other 65 bones — fingers, toes, twist bones, face — are not tracked and
never need to be: they inherit their parent's solved transform and keep their
bind-pose offset, which is why hands and faces look correct with nothing
driving them.

The input is positions, not transforms. A bone's orientation is reconstructed
by aiming it at its tracked child, so roll about a bone's own axis is not
recoverable — forearm twist and finger spin are approximate. If your tracker
can supply real quaternions, that is the upgrade path and only `SolvePose()`
changes.

## Layout

```
include/
  math.h            Vector3 / Vector4 / Matrix. Swap for your own if you have them.
  bone_slots.h      THE 18-SLOT CONTRACT. Read this first.
  rpm_model.h       RPM1 container loader — skeleton, mesh, weights, bind poses, texture.
  glb_model.h       Rigify bone-name mapping, for Blender-exported assets.
  model_render.h    Pose solver + D3D11 renderer interface.
src/
  model_render.cpp  HLSL shaders, GPU resource setup, draw.
tools/
  glb_to_rpm.py     Offline .glb -> .rpm converter. Python 3, no dependencies.
example/
  example_usage.cpp Every call and every ordering constraint, in order.
docs/
  RPM1_FORMAT.md    On-disk format spec + failure-mode table.
```

## Pipeline

```
  Blender / source asset
        |  export .glb
        v
  tools/glb_to_rpm.py            offline, once per asset
        |  .rpm  (RPM1 container)
        v
  RpmModel::Load                 parse, validate, bounds-check
        |
        +--> BuildBoneMap / BuildRigifyMap    joint names -> 18 slots
        +--> ModelRender::BuildBind           bind-pose world + inverse matrices
        +--> ModelRender::Init                vertex/index/constant buffers, shaders, texture
        |
        v                        per character, per frame
  ModelRender::SolvePose         18 positions -> 83 world matrices
        |
        v
  ModelRender::Draw              1 draw call, GPU linear-blend skinning
```

## What it expects from you

C++17, Windows, D3D11. Links `d3d11.lib` and `d3dcompiler.lib` — the latter
comes in via a `#pragma comment` in `model_render.cpp`.

**One external dependency:** `stb_image.h` (public domain, nothing.dev/stb),
for decoding the container's embedded PNG. Not included here — drop it beside
the headers and define `STB_IMAGE_IMPLEMENTATION` in exactly one translation
unit. `STBI_ONLY_PNG` is enough.

**Two symbols the host must define**, both shown in
`example/example_usage.cpp`:

- `namespace Config { bool modelRigidTorso; }` — the solver reads it, the
  header only declares it
- `void LogPrintf(const char*, ...)` — diagnostics

Shaders are compiled at runtime from a string in `model_render.cpp`. To ship
precompiled bytecode instead, replace `CompileShaders()`; nothing else cares.

## The five decisions worth knowing

**Skinning is on the GPU.** Bone matrices are 128 × 64 bytes per character
regardless of mesh density. Transforming 4712 vertices on the CPU and
uploading them would put the whole cost on the CPU and the PCIe bus, and it
scales with the mesh where this scales with the skeleton.

**Joints map by name, never by index.** The source skeleton and the model's
bone array do not correspond — the model carries a root the source rig has no
equivalent for, which shifts everything after it, and the two sets are not the
same size. Matching by index gives you a head driven by an eyeball. Two naming
schemes are tried and whichever resolves more joints wins, so you do not need
to know which tool produced the asset.

**Authored inverse bind poses are used, not derived.** See
`docs/RPM1_FORMAT.md`. Deriving them looks nearly right at the torso and
splays the limbs.

**The torso is rigid by default** (`Config::modelRigidTorso`). A character
whose proportions differ from the tracked subject cannot survive having its
spine pinned joint-for-joint — every attempt deforms the chest. Driving the
pelvis alone and letting the upper body ride on it rigidly keeps the
silhouette exactly as authored, and the pelvis still carries full body
orientation so the character turns and leans correctly. Limbs are unaffected:
every joint in an arm or leg is tracked, so they pose normally.

**Facing comes from the shoulder line.** Aiming a bone at its child fixes its
axis but not the spin around it. For the spine, where every bone points nearly
straight up, that leftover freedom *is* the character's facing — and a fixed
up-hint is parallel to the bone, so the cross product degenerates and the roll
comes out arbitrary. The shoulder line gives a real lateral axis, measured the
same way in bind space so the result is a change in facing rather than an
absolute guess. Hips are the fallback when an arm has no sample.

## Debugging

`DrawCharacterBindPose()` in the example draws the model in bind pose at a
given point. Every skin matrix is a pure translation, so vertices land exactly
where they were authored. This splits the two failure classes cleanly:

- bind pose looks like a person → asset is fine, fault is in `SolvePose`
- bind pose looks like garbage → mesh or bind matrices are wrong, and no
  amount of solver work will help

The load log line carries the two numbers that matter:

```
[model] 83 bones, 4712 verts, 18/18 mapped, authoredBind=1
```

`mapped` below 6 means the asset's bone names match neither scheme and you
need a third mapping table. `authoredBind=0` means the bind block was
misaligned and got dropped — expect splayed limbs.

## Known limits

- **No roll.** Positions cannot express rotation about a bone's own axis.
- **Backface culling is off.** Ripped assets do not guarantee consistent
  winding, and a two-sided draw is cheaper to accept than missing faces. It
  also hides winding bugs — worth turning on while validating a new asset.
- **128-bone ceiling**, set by the constant buffer (`kMaxBones`). Raising it
  means changing the array size in both the struct and the HLSL.
- **One material.** A single albedo texture, one draw call, no submesh
  support. Lighting is a fixed-direction wrap term, not a real light — stable
  matters more than accurate when there is no scene light vector available.
- **`Draw` does not restore pipeline state.** Re-bind before drawing a 2D UI
  over it.
