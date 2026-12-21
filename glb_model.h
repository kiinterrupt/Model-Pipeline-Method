#pragma once
// ─── glTF 2.0 binary (.glb) loader ───────────────────────────────────────────
//
// Fills the same RpmModel::Model the renderer already consumes, so nothing
// downstream changes: BuildBind / SolvePose / ModelRender::Init all work
// unmodified whether the asset came from a .rpm or a .glb.
//
// The .glb is NOT parsed at runtime.  tools/glb_to_rpm.py converts it offline
// into the RPM1 container the loader already reads, which keeps a JSON parser
// and glTF's accessor/bufferView indirection out of the cheat entirely.  A
// hand-rolled parser for a format this structured is exactly the sort of thing
// that half-works and then renders as garbage that looks like a posing bug.
//
// COORDINATE SYSTEMS.  glTF is right-handed (+Z toward the viewer); Unity and
// therefore Rust are left-handed (+Z away).  Everything is converted on load by
// negating Z:
//     vertices/normals   p' = (x, y, -z)
//     matrices           M' = S * M * S      with S = diag(1, 1, -1, 1)
// The matrix form is used rather than converting quaternions because it cannot
// get the winding or the sign convention subtly wrong — S*M*S is exact, whereas
// the quaternion equivalent has two plausible sign choices and only one is
// right.  Skipping this entirely would mirror the model: left hand on the right
// arm, and every bone driven by its opposite number.

#include "rpm_model.h"
#include <cstdint>
#include <cstring>
#include <string>

namespace GlbModel {

// ─── Rig mapping ─────────────────────────────────────────────────────────────
// Blender/Rigify names carry an exporter-added numeric suffix ("upper_arm.L_010")
// that changes between exports, so matching is by PREFIX, never by full string.
// Order matches RpmModel::kEspBoneNames / kSkeletonBones[18].
//
// This rig has no clavicles; those two slots resolve to nothing and their model
// bones simply inherit from the spine, which is correct — an undriven bone
// keeping its bind offset is exactly what the solver already does for fingers.
inline const char* const kRigifyPrefix[18] = {
    "spine.006",    // head       — Rigify runs the spine chain up into the skull
    "spine.005",    // neck
    "spine.003",    // spine4
    "spine",        // pelvis     — root of the chain, named "spine_01";
                    // "spine.001_02" etc do not match because the
                    // character after the prefix must be '_'.
    "",             // l_clavicle — absent in this rig
    "upper_arm.L",  // l_upperarm
    "forearm.L",    // l_forearm
    "hand.L",       // l_hand
    "",             // r_clavicle — absent
    "upper_arm.R",  // r_upperarm
    "forearm.R",    // r_forearm
    "hand.R",       // r_hand
    "thigh.L",      // l_hip
    "shin.L",       // l_knee
    "foot.L",       // l_foot
    "thigh.R",      // r_hip
    "shin.R",       // r_knee
    "foot.R",       // r_foot
};

// Prefix match that rejects the ".001"/"_end" variants Rigify emits alongside
// the real bone — "shin.L" must not match "shin.L.001" or "shin.L_end".
inline int FindByPrefix(const RpmModel::Model& m, const char* prefix) {
    if (!prefix || !*prefix) return -1;
    const size_t plen = std::strlen(prefix);
    int best = -1;
    for (size_t i = 0; i < m.bones.size(); ++i) {
        const std::string& nm = m.bones[i].name;
        if (nm.size() < plen) continue;
        if (_strnicmp(nm.c_str(), prefix, plen) != 0) continue;
        // What follows the prefix must be the exporter's "_<digits>" suffix.
        const char* rest = nm.c_str() + plen;
        if (*rest != '_') continue;
        bool digitsOnly = true;
        for (const char* q = rest + 1; *q; ++q)
            if (*q < '0' || *q > '9') { digitsOnly = false; break; }
        if (!digitsOnly) continue;
        if (best < 0) best = (int)i;
    }
    return best;
}

inline RpmModel::BoneMap BuildRigifyMap(const RpmModel::Model& m) {
    RpmModel::BoneMap map;
    for (int i = 0; i < 18; ++i) {
        const int b = FindByPrefix(m, kRigifyPrefix[i]);
        map.espToModel[i] = b;
        if (b >= 0 && b < (int)(sizeof(map.driven) / sizeof(map.driven[0]))) {
            map.driven[b] = true;
            ++map.resolved;
        }
    }
    return map;
}

} // namespace GlbModel
