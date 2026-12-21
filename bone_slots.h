#pragma once
// ─── The 18-slot bone contract ───────────────────────────────────────────────
//
// This is the interface between whatever tracks a character's skeleton and the
// model renderer.  The renderer asks for exactly one thing:
//
//     Vector3 espBones[18];      world-space joint positions, THIS order
//
// A slot you have no sample for must be left all-zero.  The solver treats
// zero as "missing" and falls back to bind-pose inheritance for that joint,
// which is why a half-tracked skeleton still renders as a whole character
// instead of collapsing a limb to the world origin.
//
// The names in RpmModel::kEspBoneNames and the prefixes in
// GlbModel::kRigifyPrefix are indexed by these same slots.  Change one, change
// all three — they are three views of the same ordering and nothing checks
// that they agree.

// Source skeleton indices, for a rig that uses the standard humanoid layout
// these values came from.  Only needed if you are pulling joints out of an
// engine's own bone array; if your tracker already produces named joints,
// ignore this enum and just fill the 18 slots below.
enum Bone : int {
    Pelvis     = 0,  L_Hip      = 1,  L_Knee     = 3,  L_Foot  = 4,
    R_Hip      = 14, R_Knee     = 16, R_Foot     = 17,
    Spine1     = 20, Spine2     = 21, Spine3     = 22, Spine4  = 23,
    L_Clavicle = 24, L_UpperArm = 25, L_Forearm  = 26, L_Hand  = 29,
    Neck       = 52, Head       = 53,
    R_Clavicle = 60, R_UpperArm = 61, R_Forearm  = 62, R_Hand  = 65,
};

// THE ORDER.  espBones[i] must be the joint named on line i.
//
//   0  head          6  l_forearm    12  l_hip
//   1  neck          7  l_hand       13  l_knee
//   2  spine4        8  r_clavicle   14  l_foot
//   3  pelvis        9  r_upperarm   15  r_hip
//   4  l_clavicle   10  r_forearm    16  r_knee
//   5  l_upperarm   11  r_hand       17  r_foot
inline const int kSkeletonBones[18] = {
    Head, Neck, Spine4, Pelvis,
    L_Clavicle, L_UpperArm, L_Forearm, L_Hand,
    R_Clavicle, R_UpperArm, R_Forearm, R_Hand,
    L_Hip, L_Knee, L_Foot,
    R_Hip, R_Knee, R_Foot
};

// ─── Optional: 21-slot intermediate ──────────────────────────────────────────
// If you sample the source rig directly it is convenient to grab 21 joints
// (the 18 above plus three extra spine links) and then collapse to 18.  kToEsp
// maps each of the 21 onto its destination slot; -1 drops the joint.
//
// Two spine links map to the same destination (slot 2) on purpose: whichever
// resolves first wins, and the second is redundant.  The renderer only needs
// one spine anchor because the torso is driven rigidly from the pelvis.
inline constexpr int kSourceBoneCount = 21;

inline constexpr int kSourceBoneIds[kSourceBoneCount] = {
     0,  1,  3,  4, 14, 16, 17,
    20, 21, 22, 23, 52, 53,
    24, 25, 26, 29,
    60, 61, 62, 65
};

inline constexpr int kToEsp[kSourceBoneCount] = {
     3, 12, 13, 14, 15, 16, 17,
    -1, -1,  2,  2,  1,  0,
     4,  5,  6,  7,
     8,  9, 10, 11
};

// Collapse a 21-slot sample into the 18 the renderer consumes.
inline void MapSourceToEsp(const Vector3 src[kSourceBoneCount], Vector3 out[18]) {
    for (int i = 0; i < 18; ++i) out[i] = {};
    for (int i = 0; i < kSourceBoneCount; ++i) {
        const int slot = kToEsp[i];
        if (slot < 0 || slot >= 18) continue;
        // First non-empty sample wins — see the duplicate spine mapping above.
        if (!src[i].empty() && out[slot].empty()) out[slot] = src[i];
    }
}

// How many of the 18 must be present before a pose is worth drawing.  Below
// this the character reads as a broken puppet and hiding it looks better than
// showing it.
inline constexpr int kMinGoodSlots = 6;

inline bool PoseIsDrawable(const Vector3 espBones[18]) {
    int n = 0;
    for (int i = 0; i < 18; ++i)
        if (!espBones[i].empty()) ++n;
    return n >= kMinGoodSlots;
}
