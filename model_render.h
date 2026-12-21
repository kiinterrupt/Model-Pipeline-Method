#pragma once
// ─── External skinned-model renderer ────────────────────────────────────────
//
// Draws an RPM1 model over each player, posed from the 18 bone positions the
// ESP already tracks.  Runs entirely on the overlay: the game is never asked to
// render anything, so this is a draw-only feature with no writes into the game
// beyond the separate "make the real body invisible" chams material.
//
// Two things make this different from normal skinned rendering:
//
//   1. We have POSITIONS, not transforms.  The game's bone quaternions are read
//      during the transform walk in transform.h and then discarded, so a bone's
//      orientation has to be reconstructed by aiming it at its child.  Roll
//      about the bone's own axis is unrecoverable this way — fingers and
//      forearm twist will be approximate.  Retaining the real quaternions in
//      BoneSnap is the upgrade path; nothing here needs to change but
//      SolvePose().
//
//   2. Only 18 of the model's 83 bones are driven.  The rest — fingers, toes,
//      twist bones, spine1-3, face — inherit their parent's solved transform
//      and keep their bind-pose offset, which is why the hierarchy has to be
//      walked parent-first rather than each bone solved independently.
//
// The overlay has no depth buffer of its own (it only ever drew 2D), so this
// creates one.  Without it the model self-occludes wrongly: far triangles paint
// over near ones in whatever order the index buffer happens to list them.

#include "math.h"
#include "rpm_model.h"
#include <d3d11.h>
#include <cstdint>
#include <vector>

// esp.h already includes this header, so the Config flag is declared
// here rather than pulling esp.h back in and creating a cycle.
namespace Config { extern bool modelRigidTorso; }

namespace ModelRender {

// ─── 4x4 helpers ────────────────────────────────────────────────────────────
// Row-vector convention, matching the game's view matrix: clip = float4(p,1) * M
struct Mat4 {
    float m[4][4];
    static Mat4 Identity() {
        Mat4 r{};
        r.m[0][0] = r.m[1][1] = r.m[2][2] = r.m[3][3] = 1.f;
        return r;
    }
};

inline Mat4 MulMat(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            r.m[i][j] = a.m[i][0]*b.m[0][j] + a.m[i][1]*b.m[1][j]
                      + a.m[i][2]*b.m[2][j] + a.m[i][3]*b.m[3][j];
    return r;
}

// Rotate a DIRECTION (ignores translation) — used to carry a bind-pose
// offset through a parent's solved rotation.
inline Vector3 MulDir(const Mat4& a, const Vector3& v) {
    return { v.x*a.m[0][0] + v.y*a.m[1][0] + v.z*a.m[2][0],
             v.x*a.m[0][1] + v.y*a.m[1][1] + v.z*a.m[2][1],
             v.x*a.m[0][2] + v.y*a.m[1][2] + v.z*a.m[2][2] };
}

inline Vector3 MulPoint(const Mat4& a, const Vector3& v) {
    return { v.x*a.m[0][0] + v.y*a.m[1][0] + v.z*a.m[2][0] + a.m[3][0],
             v.x*a.m[0][1] + v.y*a.m[1][1] + v.z*a.m[2][1] + a.m[3][1],
             v.x*a.m[0][2] + v.y*a.m[1][2] + v.z*a.m[2][2] + a.m[3][2] };
}

// Build a rotation that points +Y down `dir` (model bones run along Y in bind
// pose).  `up` only resolves the remaining spin; any non-parallel vector works.
inline Mat4 AimMatrix(const Vector3& dir, const Vector3& upHint) {
    Vector3 y = dir;
    const float ylen = y.Length();
    if (ylen < 1e-5f) return Mat4::Identity();
    y = y * (1.f / ylen);

    Vector3 up = upHint;
    // Degenerate when the hint is parallel to the bone — pick another axis.
    Vector3 x = { up.y*y.z - up.z*y.y, up.z*y.x - up.x*y.z, up.x*y.y - up.y*y.x };
    if (x.LengthSqr() < 1e-8f) {
        up = { 1.f, 0.f, 0.f };
        x = { up.y*y.z - up.z*y.y, up.z*y.x - up.x*y.z, up.x*y.y - up.y*y.x };
        if (x.LengthSqr() < 1e-8f) return Mat4::Identity();
    }
    x = x * (1.f / x.Length());
    const Vector3 z = { x.y*y.z - x.z*y.y, x.z*y.x - x.x*y.z, x.x*y.y - x.y*y.x };

    Mat4 r = Mat4::Identity();
    r.m[0][0]=x.x; r.m[0][1]=x.y; r.m[0][2]=x.z;
    r.m[1][0]=y.x; r.m[1][1]=y.y; r.m[1][2]=y.z;
    r.m[2][0]=z.x; r.m[2][1]=z.y; r.m[2][2]=z.z;
    return r;
}

// ─── Pose ────────────────────────────────────────────────────────────────────
// One solved world matrix per model bone, plus the inverse bind matrices the
// skinning shader needs.  kMaxBones caps the constant buffer; 83 today.
inline constexpr int kMaxBones = 128;

struct Pose {
    Mat4 skin[kMaxBones];   // world * inverseBind, what the shader consumes
};

// Bind-pose world transforms, computed once at load.  Skinning needs the
// INVERSE of these: a vertex is authored in bind-pose world space, so it must
// be pulled back into bone-local space before the solved transform re-places it.
struct BindData {
    Mat4    world[kMaxBones];
    Mat4    invWorld[kMaxBones];
    Vector3 childDir[kMaxBones];   // bind-pose direction to the first child
    bool    hasChild[kMaxBones]{};
    int     count = 0;
};

inline Mat4 TrsMatrix(const Vector3& t, const Vector4& q, const Vector3& s) {
    const float x=q.x, y=q.y, z=q.z, w=q.w;
    Mat4 r = Mat4::Identity();
    r.m[0][0] = (1 - 2*(y*y + z*z)) * s.x;
    r.m[0][1] = (    2*(x*y + z*w)) * s.x;
    r.m[0][2] = (    2*(x*z - y*w)) * s.x;
    r.m[1][0] = (    2*(x*y - z*w)) * s.y;
    r.m[1][1] = (1 - 2*(x*x + z*z)) * s.y;
    r.m[1][2] = (    2*(y*z + x*w)) * s.y;
    r.m[2][0] = (    2*(x*z + y*w)) * s.z;
    r.m[2][1] = (    2*(y*z - x*w)) * s.z;
    r.m[2][2] = (1 - 2*(x*x + y*y)) * s.z;
    r.m[3][0] = t.x; r.m[3][1] = t.y; r.m[3][2] = t.z;
    return r;
}

// Affine inverse.  General 4x4 inversion is unnecessary here — every bone
// matrix is rotation+uniform-ish scale+translation, so transposing the 3x3 and
// negating the translation through it is both exact and much cheaper.
inline Mat4 AffineInverse(const Mat4& a) {
    Mat4 r = Mat4::Identity();
    // Undo scale by dividing each axis by its own squared length.
    float sx = a.m[0][0]*a.m[0][0] + a.m[0][1]*a.m[0][1] + a.m[0][2]*a.m[0][2];
    float sy = a.m[1][0]*a.m[1][0] + a.m[1][1]*a.m[1][1] + a.m[1][2]*a.m[1][2];
    float sz = a.m[2][0]*a.m[2][0] + a.m[2][1]*a.m[2][1] + a.m[2][2]*a.m[2][2];
    sx = (sx > 1e-12f) ? 1.f/sx : 0.f;
    sy = (sy > 1e-12f) ? 1.f/sy : 0.f;
    sz = (sz > 1e-12f) ? 1.f/sz : 0.f;
    r.m[0][0]=a.m[0][0]*sx; r.m[1][0]=a.m[0][1]*sx; r.m[2][0]=a.m[0][2]*sx;
    r.m[0][1]=a.m[1][0]*sy; r.m[1][1]=a.m[1][1]*sy; r.m[2][1]=a.m[1][2]*sy;
    r.m[0][2]=a.m[2][0]*sz; r.m[1][2]=a.m[2][1]*sz; r.m[2][2]=a.m[2][2]*sz;
    const Vector3 t{ a.m[3][0], a.m[3][1], a.m[3][2] };
    r.m[3][0] = -(t.x*r.m[0][0] + t.y*r.m[1][0] + t.z*r.m[2][0]);
    r.m[3][1] = -(t.x*r.m[0][1] + t.y*r.m[1][1] + t.z*r.m[2][1]);
    r.m[3][2] = -(t.x*r.m[0][2] + t.y*r.m[1][2] + t.z*r.m[2][2]);
    return r;
}

// `scale` uniformly resizes the bind skeleton.  The mesh must be scaled by
// the same factor (see ApplyScale) or the two disagree and the skin tears.
inline void BuildBind(const RpmModel::Model& mdl, BindData& bd, float scale = 1.f) {
    bd.count = (int)mdl.bones.size();
    if (bd.count > kMaxBones) bd.count = kMaxBones;

    // Prefer the AUTHORED inverse bind poses over anything derived from the
    // hierarchy.  Unity's bindpose is bone-world-to-mesh-local at authoring
    // time and folds in the skinned mesh renderer's own transform, which a
    // parent-chain walk cannot reproduce.  With the derived version the torso
    // looked plausible — those bones sit near the mesh root, so the error is
    // small — while arms and legs splayed away, because the error grows with
    // distance from the root.
    const bool haveAuthored = (mdl.invBind.size() >= (size_t)bd.count);

    for (int i = 0; i < bd.count; ++i) {
        const RpmModel::Bone& b = mdl.bones[i];
        const Mat4 local = TrsMatrix(b.pos, b.rot, b.scale);
        // Parents always precede children (Load() enforces it), so the parent
        // world matrix is already final by the time we get here.
        bd.world[i] = (b.parent >= 0) ? MulMat(local, bd.world[b.parent]) : local;

        if (haveAuthored) {
            // Stored column-major; transpose into the row-vector convention
            // everything else here uses.
            const float* s = mdl.invBind[i].m;
            Mat4 t;
            for (int r = 0; r < 4; ++r)
                for (int cc = 0; cc < 4; ++cc)
                    t.m[r][cc] = s[cc * 4 + r];
            bd.invWorld[i] = t;
            // Keep bind world consistent with the authored inverse, or the
            // undriven-bone inheritance below would mix two different spaces.
            bd.world[i] = AffineInverse(t);
        } else {
            bd.invWorld[i] = AffineInverse(bd.world[i]);
        }

        if (scale != 1.f) {
            // Scale the bind skeleton about the model root.  Only translation
            // is touched: scaling the 3x3 as well would compound with the mesh
            // scale and square the effect.
            bd.world[i].m[3][0] *= scale;
            bd.world[i].m[3][1] *= scale;
            bd.world[i].m[3][2] *= scale;
            bd.invWorld[i] = AffineInverse(bd.world[i]);
        }
    }
    // Bind direction from each bone to its first child — the reference the
    // solver rotates away from when aiming a bone at its live child.
    for (int i = 0; i < bd.count; ++i) {
        for (int j = 0; j < bd.count; ++j) {
            if (mdl.bones[j].parent != i) continue;
            const Vector3 a{ bd.world[i].m[3][0], bd.world[i].m[3][1], bd.world[i].m[3][2] };
            const Vector3 c{ bd.world[j].m[3][0], bd.world[j].m[3][1], bd.world[j].m[3][2] };
            Vector3 d = c - a;
            if (d.LengthSqr() > 1e-8f) {
                bd.childDir[i] = d * (1.f / d.Length());
                bd.hasChild[i] = true;
            }
            break;
        }
    }
}

// ESP slot -> the slot that is its child in the chain, for aiming.  -1 means
// the bone has no tracked child and inherits its parent's orientation.
// Index order matches RpmModel::kEspBoneNames / kSkeletonBones.
// Slots whose driven ancestor is NOT connected to them by a real bone.
// The span from spine4 to a shoulder, or pelvis to a hip, is a diagonal
// across the body, not a limb segment — retargeting along it puts the
// joint in the wrong place and drags the whole limb with it.  These
// attach by their bind offset instead, carried through the parent's
// rotation, so the shoulder stays welded to the torso where it belongs.
inline constexpr bool kLimbRoot[18] = {
    false, false, false, false,   // head, neck, spine4, pelvis
    false, true,  false, false,   // l_clavicle, l_upperarm*, l_forearm, l_hand
    false, true,  false, false,   // r_clavicle, r_upperarm*, r_forearm, r_hand
    true,  false, false,          // l_hip*, l_knee, l_foot
    true,  false, false,          // r_hip*, r_knee, r_foot
};

inline constexpr int kEspChild[18] = {
    -1,  0,  1, -1,      // head, neck->head, spine4->neck, pelvis
     5,  6,  7, -1,      // l_clav->l_upperarm, ->l_forearm, ->l_hand, l_hand
     9, 10, 11, -1,      // r_clav->r_upperarm, ->r_forearm, ->r_hand, r_hand
    13, 14, -1,          // l_hip->l_knee, l_knee->l_foot, l_foot
    16, 17, -1,          // r_hip->r_knee, r_knee->r_foot, r_foot
};

// Solve 83 world matrices from 18 tracked positions.
//
// `espBones` is the ESP's 18 world positions in kSkeletonBones order.
// Driven bones take their world position from the tracker and their rotation
// from the direction to their tracked child.  Everything else rides on its
// parent, keeping the bind-pose local offset — which is what makes fingers and
// faces look correct despite nothing tracking them.
inline void SolvePose(const RpmModel::Model& mdl, const RpmModel::BoneMap& map,
                      const BindData& bd, const Vector3* espBones, Pose& out) {
    Mat4 world[kMaxBones];
    bool solved[kMaxBones] = {};
    Mat4 delta[kMaxBones];
    bool hasDelta[kMaxBones] = {};
    for (int i = 0; i < kMaxBones; ++i) delta[i] = Mat4::Identity();

    // ── Body facing ─────────────────────────────────────────────────────
    // Aiming a bone at its child fixes the bone's AXIS but not the rotation
    // AROUND that axis.  For the spine every bone points nearly straight up, so
    // the leftover freedom is precisely the character's facing — and with a
    // fixed (0,1,0) hint that is parallel to the bone, the cross product
    // degenerates and the roll comes out arbitrary.  That is what twisted the
    // torso while the legs (which the hips constrain) looked fine.
    //
    // The shoulder line gives a real lateral axis to resolve it.  The SAME
    // measurement is taken in bind space, so the delta expresses the actual
    // change in facing rather than an absolute guess.
    auto lateral = [&](int slotL, int slotR, bool live) -> Vector3 {
        int bl = map.espToModel[slotL], br = map.espToModel[slotR];
        Vector3 a{}, b{};
        if (live) {
            if (espBones[slotL].empty() || espBones[slotR].empty()) return {};
            a = espBones[slotL]; b = espBones[slotR];
        } else {
            if (bl < 0 || br < 0) return {};
            a = { bd.world[bl].m[3][0], bd.world[bl].m[3][1], bd.world[bl].m[3][2] };
            b = { bd.world[br].m[3][0], bd.world[br].m[3][1], bd.world[br].m[3][2] };
        }
        Vector3 d = b - a;
        const float l = d.Length();
        return (l > 1e-4f) ? d * (1.f / l) : Vector3{};
    };

    // Shoulders first; hips as fallback when an arm is missing a sample.
    Vector3 liveUp = lateral(5, 9, true);
    Vector3 bindUp = lateral(5, 9, false);
    if (liveUp.empty() || bindUp.empty()) {
        liveUp = lateral(12, 15, true);
        bindUp = lateral(12, 15, false);
    }
    const bool haveFacing = !liveUp.empty() && !bindUp.empty();
    if (!haveFacing) { liveUp = { 0.f, 1.f, 0.f }; bindUp = { 0.f, 1.f, 0.f }; }

    // ── Retarget: game DIRECTIONS, model LENGTHS ────────────────────────
    //
    // Snapping each driven bone straight onto its tracked position forces the
    // model to adopt the player's proportions.  For a normal humanoid that is
    // nearly invisible; for this one — which is essentially all torso and head —
    // it crushed the body to human torso length while the head kept its own
    // size, and no amount of fixing rotations would have helped.
    //
    // So only the DIRECTION between joints is taken from the game.  Each bone is
    // then placed at its model bind-pose distance along that direction, walking
    // out from the pelvis.  The pose matches the player; the silhouette stays
    // the model's own.
    int modelToSlot[kMaxBones];
    for (int i = 0; i < kMaxBones; ++i) modelToSlot[i] = -1;
    for (int s = 0; s < 18; ++s) {
        const int b = map.espToModel[s];
        if (b >= 0 && b < bd.count) modelToSlot[b] = s;
    }

    Vector3 pos[kMaxBones];
    bool    hasPos[kMaxBones] = {};

    // Single parent-first walk: a bone's rotation must exist before its
    // children are placed, because a limb root is positioned by carrying its
    // bind offset through the parent's rotation.
    // ── Rigid torso ─────────────────────────────────────────────────────
    // The spine above the pelvis is deliberately NOT driven.
    //
    // This model is essentially one large torso and head.  Its spine bones do
    // not correspond to a human's in length or count, so pinning them to a Rust
    // player's spine deforms the body no matter how the rotations are solved —
    // every attempt at that produced a crushed or folded chest.  Driving the
    // pelvis alone and letting the whole upper body ride on it rigidly keeps the
    // silhouette exactly as authored, and the pelvis still carries full body
    // orientation, so the character turns and leans with the player.
    //
    // Limbs are unaffected: every joint in an arm or leg IS tracked, so they
    // pose normally.
    auto torsoSlot = [](int s) { return s == 0 || s == 1 || s == 2; };  // head, neck, spine4

    for (int i = 0; i < bd.count; ++i) {
        const int slot = modelToSlot[i];
        if (slot < 0 || espBones[slot].empty()) continue;
        if (Config::modelRigidTorso && torsoSlot(slot)) continue;

        int A = mdl.bones[i].parent;
        while (A >= 0 && !hasPos[A]) A = mdl.bones[A].parent;

        // ── rotation ──
        Mat4 bindRS = bd.world[i];
        bindRS.m[3][0] = bindRS.m[3][1] = bindRS.m[3][2] = 0.f;
        Mat4 w = bindRS;
        // The pelvis has no tracked child in kEspChild, but with a rigid torso
        // it is the bone that orients the entire upper body — so give it an
        // explicit aim along the live spine (pelvis -> neck), rolled by the
        // shoulder line.  Without this the whole body would sit at bind
        // orientation and never turn.
        if (slot == 3 && !espBones[1].empty()) {
            const Vector3 up = espBones[1] - espBones[slot];      // pelvis -> neck
            const int bNeck = map.espToModel[1];
            if (up.LengthSqr() > 1e-6f && bNeck >= 0) {
                const Vector3 bUpV{ bd.world[bNeck].m[3][0] - bd.world[i].m[3][0],
                                    bd.world[bNeck].m[3][1] - bd.world[i].m[3][1],
                                    bd.world[bNeck].m[3][2] - bd.world[i].m[3][2] };
                if (bUpV.LengthSqr() > 1e-6f) {
                    const Mat4 toLive = AimMatrix(up,    liveUp);
                    const Mat4 toBind = AimMatrix(bUpV,  bindUp);
                    delta[i]    = MulMat(AffineInverse(toBind), toLive);
                    hasDelta[i] = true;
                    w = MulMat(bindRS, delta[i]);
                }
            }
        }
        const int cs = kEspChild[slot];
        if (cs >= 0 && !espBones[cs].empty() && bd.hasChild[i]) {
            const Vector3 dir = espBones[cs] - espBones[slot];
            if (dir.LengthSqr() > 1e-6f) {
                const Mat4 toLive = AimMatrix(dir, liveUp);
                const Mat4 toBind = AimMatrix(bd.childDir[i], bindUp);
                delta[i]    = MulMat(AffineInverse(toBind), toLive);
                hasDelta[i] = true;
                w = MulMat(bindRS, delta[i]);
            }
        }

        // ── position ──
        // Straight onto the tracked point.  Length-preserving retargeting was
        // tried here and made things worse: it needs every joint of a chain to
        // be a real bone segment, which is false for shoulders and hips, and
        // the errors compounded outward.  Joints landing exactly on the game's
        // bones is the one thing that has always looked right.
        pos[i]    = espBones[slot];
        hasPos[i] = true;

        w.m[3][0] = pos[i].x; w.m[3][1] = pos[i].y; w.m[3][2] = pos[i].z;
        world[i]  = w;
        solved[i] = true;
    }

    // 1b. Chain ends — head, hands, feet — have no tracked child to aim at, so
    // there is no delta of their own.  Leaving them at raw bind orientation
    // pins them to a fixed WORLD direction while the limb above them swings,
    // which is what made the feet point the wrong way and the neck/head sit
    // askew.  Inherit the nearest solved ancestor's rotation instead: a foot
    // then follows its shin, a head follows its neck.
    for (int slot = 0; slot < 18; ++slot) {
        const int bi = map.espToModel[slot];
        if (bi < 0 || bi >= bd.count || !solved[bi] || hasDelta[bi]) continue;
        for (int p = mdl.bones[bi].parent; p >= 0; p = mdl.bones[p].parent) {
            if (!hasDelta[p]) continue;
            Mat4 bindRS = bd.world[bi];
            bindRS.m[3][0] = bindRS.m[3][1] = bindRS.m[3][2] = 0.f;
            Mat4 w = MulMat(bindRS, delta[p]);
            w.m[3][0] = world[bi].m[3][0];
            w.m[3][1] = world[bi].m[3][1];
            w.m[3][2] = world[bi].m[3][2];
            world[bi] = w;
            delta[bi] = delta[p];
            hasDelta[bi] = true;
            break;
        }
    }

    // Nearest DRIVEN descendant of each bone, so an untracked link can tell
    // whether it sits between two anchors or dangles off the end.
    int drivenDesc[kMaxBones];
    for (int i = 0; i < kMaxBones; ++i) drivenDesc[i] = -1;
    for (int i = bd.count - 1; i >= 0; --i) {
        if (solved[i] && drivenDesc[i] < 0) drivenDesc[i] = i;
        const int p = mdl.bones[i].parent;
        if (p >= 0 && drivenDesc[i] >= 0 && drivenDesc[p] < 0)
            drivenDesc[p] = drivenDesc[i];
    }

    // 2. Everything else inherits.  Parent-first order is guaranteed by Load().
    for (int i = 0; i < bd.count; ++i) {
        if (solved[i]) continue;
        const RpmModel::Bone& b = mdl.bones[i];
        if (b.parent < 0) { world[i] = bd.world[i]; solved[i] = true; continue; }

        // local = bindWorld(child) relative to bindWorld(parent)
        const Mat4 local = MulMat(bd.world[i], bd.invWorld[b.parent]);
        world[i]  = MulMat(local, world[b.parent]);
        solved[i] = true;

    }

    for (int i = 0; i < bd.count; ++i)
        out.skin[i] = MulMat(bd.invWorld[i], world[i]);
    for (int i = bd.count; i < kMaxBones; ++i)
        out.skin[i] = Mat4::Identity();
}

// Scale mesh vertices to match a scaled bind skeleton.  Applied to a COPY of
// the model before the vertex buffer is built, so the on-disk asset is never
// mutated and changing the slider is just a rebuild.
inline void ApplyScale(RpmModel::Model& m, float scale) {
    if (scale == 1.f) return;
    for (RpmModel::Vertex& v : m.verts) {
        v.px *= scale; v.py *= scale; v.pz *= scale;
    }
}

// ─── GPU ────────────────────────────────────────────────────────────────────
struct Renderer {
    ID3D11Buffer*             vb   = nullptr;
    ID3D11Buffer*             ib   = nullptr;
    ID3D11Buffer*             cb   = nullptr;
    ID3D11VertexShader*       vs   = nullptr;
    ID3D11PixelShader*        ps   = nullptr;
    ID3D11InputLayout*        il   = nullptr;
    ID3D11ShaderResourceView* srv  = nullptr;
    ID3D11SamplerState*       samp = nullptr;
    ID3D11RasterizerState*    rast = nullptr;
    ID3D11DepthStencilState*  dss  = nullptr;
    ID3D11DepthStencilView*   dsv  = nullptr;
    ID3D11Texture2D*          depth = nullptr;
    ID3D11BlendState*         blend = nullptr;
    UINT indexCount = 0;
    int  depthW = 0, depthH = 0;
    bool ready = false;
};

// Constant buffer layout must match the shader exactly.
struct CBData {
    Mat4 viewProj;
    Mat4 bones[kMaxBones];
};

bool Init(Renderer& r, ID3D11Device* dev, const RpmModel::Model& mdl);
void Release(Renderer& r);
bool EnsureDepth(Renderer& r, ID3D11Device* dev, int w, int h);
void Draw(Renderer& r, ID3D11DeviceContext* ctx, ID3D11RenderTargetView* rtv,
          const Matrix& viewMatrix, const Pose& pose, int w, int h);

} // namespace ModelRender
