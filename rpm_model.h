#pragma once
// ─── RPM1 model container ────────────────────────────────────────────────────
//
// Loader for the ripped Rust player model used by the model-replacement
// renderer.  Format was reverse-engineered from custom_model.rpm; there is no
// public spec, so the layout below is the authority:
//
//   'RPM1'                              magic
//   u32   version                       (1)
//   u32   boneCount                     (83)
//   boneCount x {
//       u8   nameLen,  char name[nameLen]
//       i32  parent                     (-1 = root)
//       f32  pos[3], rot[4], scale[3]   local bind transform
//   }
//   u32   meshCount                     (1)
//   u8    nameLen, char name[nameLen]   ("custom")
//   u8    pad[3]                        purpose unknown, always 00 02 00
//   u32   vertCount, indexCount, skinBoneCount
//   vertCount x 56 bytes {
//       f32 pos[3]        @0
//       f32 normal[3]     @12
//       f32 uv[2]         @24
//       u16 boneIdx[4]    @32     indices into the bone array above
//       f32 weight[4]     @40     sum to 1.0
//   }
//   u32   index[indexCount]             triangle list
//   ...   bone table + bind-pose matrices
//   PNG   albedo texture, runs to EOF
//
// Verified against the shipped asset: 83 bones, 4712 verts, 23514 indices
// (7838 tris), all skin weights sum to 1.0, all bone indices in range.

#include "math.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace RpmModel {

// ─── Bind-pose skeleton ──────────────────────────────────────────────────────
struct Bone {
    std::string name;
    int         parent = -1;   // index into bones, -1 for the root
    Vector3     pos{};         // local translation from parent
    Vector4     rot{};         // local rotation (quaternion)
    Vector3     scale{ 1.f, 1.f, 1.f };
};

#pragma pack(push, 1)
struct Vertex {
    float    px, py, pz;
    float    nx, ny, nz;
    float    u, v;
    uint16_t bone[4];
    float    weight[4];
};
#pragma pack(pop)
static_assert(sizeof(Vertex) == 56, "RPM1 vertex stride is 56 bytes");

// Unity bindposes as stored in the file: 16 floats, COLUMN-major, i.e. the
// translation sits in the 4th column (indices 3/7/11).  The renderer works in
// row-vector convention, so these get transposed on use.
struct BindMatrix { float m[16]; };

struct Model {
    std::vector<Bone>       bones;
    std::vector<Vertex>     verts;
    std::vector<uint32_t>   indices;
    std::vector<BindMatrix> invBind;    // authored inverse bind pose, may be empty
    std::vector<uint8_t>    texturePng; // raw PNG bytes, decode with stb_image
    bool ok = false;

    int FindBone(const char* n) const {
        for (size_t i = 0; i < bones.size(); ++i)
            if (_stricmp(bones[i].name.c_str(), n) == 0) return (int)i;
        return -1;
    }
};

// ─── Reader ──────────────────────────────────────────────────────────────────
// Bounds-checked throughout.  A truncated or foreign file must fail cleanly
// rather than run off the end of the buffer — this parses an on-disk file the
// user supplies, so it is untrusted input by definition.
namespace detail {
struct Cursor {
    const uint8_t* p = nullptr;
    size_t         n = 0, o = 0;
    bool           bad = false;

    bool need(size_t k) {
        if (bad || o + k > n) { bad = true; return false; }
        return true;
    }
    template <typename T> T get() {
        T v{};
        if (need(sizeof(T))) { std::memcpy(&v, p + o, sizeof(T)); o += sizeof(T); }
        return v;
    }
    std::string str() {
        const uint8_t len = get<uint8_t>();
        if (!need(len)) return {};
        std::string s((const char*)p + o, len);
        o += len;
        return s;
    }
    void skip(size_t k) { if (need(k)) o += k; }
};
} // namespace detail

inline bool Load(const char* path, Model& out) {
    out = Model{};

    FILE* f = nullptr;
    if (fopen_s(&f, path, "rb") != 0 || !f) return false;
    fseek(f, 0, SEEK_END);
    const long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len < 32) { fclose(f); return false; }

    std::vector<uint8_t> buf((size_t)len);
    const size_t rd = fread(buf.data(), 1, buf.size(), f);
    fclose(f);
    if (rd != buf.size()) return false;

    detail::Cursor c{ buf.data(), buf.size(), 0, false };

    if (std::memcmp(buf.data(), "RPM1", 4) != 0) return false;
    c.skip(4);

    const uint32_t version   = c.get<uint32_t>();
    const uint32_t boneCount = c.get<uint32_t>();
    if (c.bad || version != 1 || boneCount == 0 || boneCount > 1024) return false;

    out.bones.resize(boneCount);
    for (uint32_t i = 0; i < boneCount; ++i) {
        Bone& b = out.bones[i];
        b.name   = c.str();
        b.parent = c.get<int32_t>();
        b.pos    = { c.get<float>(), c.get<float>(), c.get<float>() };
        b.rot    = { c.get<float>(), c.get<float>(), c.get<float>(), c.get<float>() };
        b.scale  = { c.get<float>(), c.get<float>(), c.get<float>() };
        // A parent must already have been read, or the hierarchy walk below
        // would depend on evaluation order.  Anything else is a bad file.
        if (b.parent >= (int)i) return false;
        if (c.bad) return false;
    }

    const uint32_t meshCount = c.get<uint32_t>();
    if (c.bad || meshCount == 0) return false;
    (void)c.str();      // mesh name ("custom")
    c.skip(3);          // 3 bytes, purpose unknown, constant in every sample

    const uint32_t nVerts = c.get<uint32_t>();
    const uint32_t nIdx   = c.get<uint32_t>();
    (void)c.get<uint32_t>();   // skin bone count — same as boneCount
    if (c.bad || !nVerts || !nIdx || nVerts > 1'000'000 || nIdx > 4'000'000)
        return false;

    if (!c.need((size_t)nVerts * sizeof(Vertex))) return false;
    out.verts.resize(nVerts);
    std::memcpy(out.verts.data(), buf.data() + c.o, (size_t)nVerts * sizeof(Vertex));
    c.o += (size_t)nVerts * sizeof(Vertex);

    if (!c.need((size_t)nIdx * sizeof(uint32_t))) return false;
    out.indices.resize(nIdx);
    std::memcpy(out.indices.data(), buf.data() + c.o, (size_t)nIdx * sizeof(uint32_t));
    c.o += (size_t)nIdx * sizeof(uint32_t);

    // Every index must address a real vertex; a bad one would fault the GPU.
    for (uint32_t v : out.indices)
        if (v >= nVerts) return false;
    // Same for skin indices.
    for (const Vertex& v : out.verts)
        for (int k = 0; k < 4; ++k)
            if (v.bone[k] >= boneCount) return false;

    // Bind poses.  These MUST be used rather than rebuilt from the hierarchy:
    // Unity's bindpose folds in the skinned mesh renderer's own transform, so a
    // bind pose derived purely from bone parents does not match what the vertex
    // weights were authored against.  Getting this wrong leaves the torso
    // roughly right (its bones sit near the mesh root) while the limbs splay
    // outward, which is exactly how it failed before.
    //
    // Layout: u16 boneIndex[boneCount], then boneCount x 16 floats.
    {
        const size_t tableBytes = (size_t)boneCount * sizeof(uint16_t);
        const size_t matBytes   = (size_t)boneCount * 16 * sizeof(float);
        if (c.o + tableBytes + matBytes <= buf.size()) {
            const size_t mo = c.o + tableBytes;
            out.invBind.resize(boneCount);
            std::memcpy(out.invBind.data(), buf.data() + mo, matBytes);
            // Sanity: bone 0 is the model root and its inverse bind pose must be
            // identity.  If it is not, the block is misaligned and the matrices
            // are worse than useless — drop them and fall back to the hierarchy.
            const float* m0 = out.invBind[0].m;
            const bool identity =
                fabsf(m0[0] - 1.f) < 1e-3f && fabsf(m0[5] - 1.f) < 1e-3f &&
                fabsf(m0[10] - 1.f) < 1e-3f && fabsf(m0[15] - 1.f) < 1e-3f;
            if (!identity) out.invBind.clear();
        }
    }

    // Texture: locate the PNG signature and take everything to EOF.
    static const uint8_t kPng[8] = { 0x89,'P','N','G',0x0D,0x0A,0x1A,0x0A };
    for (size_t i = c.o; i + sizeof(kPng) <= buf.size(); ++i) {
        if (std::memcmp(buf.data() + i, kPng, sizeof(kPng)) == 0) {
            out.texturePng.assign(buf.begin() + i, buf.end());
            break;
        }
    }

    out.ok = true;
    return true;
}

// ─── ESP slot → model bone ───────────────────────────────────────────────────
//
// Mapping is BY NAME, never by index.  The game's bone indices and the model's
// bone array do not correspond: the model carries a "RustPlayer(Clone)" root at
// index 0 that the game skeleton has no equivalent for, which shifts everything
// after it, and the two bone sets are not the same size either.  Matching on
// index produces a model whose head is driven by an eyeball — game index 53 is
// Head, model index 53 is r_eye.
//
// Order matches kSkeletonBones[18] in transform.h.  Change one, change both.
inline const char* const kEspBoneNames[18] = {
    "head",       "neck",       "spine4",     "pelvis",
    "l_clavicle", "l_upperarm", "l_forearm",  "l_hand",
    "r_clavicle", "r_upperarm", "r_forearm",  "r_hand",
    "l_hip",      "l_knee",     "l_foot",
    "r_hip",      "r_knee",     "r_foot",
};

// espToModel[i] = model bone index driven by ESP slot i, or -1.
struct BoneMap {
    int  espToModel[18]  = {};
    bool driven[1024]    = {};   // model bone index -> is it driven directly
    int  resolved        = 0;
};

inline BoneMap BuildBoneMap(const Model& m) {
    BoneMap map;
    for (int i = 0; i < 18; ++i) {
        const int b = m.FindBone(kEspBoneNames[i]);
        map.espToModel[i] = b;
        if (b >= 0 && b < (int)(sizeof(map.driven) / sizeof(map.driven[0]))) {
            map.driven[b] = true;
            ++map.resolved;
        }
    }
    return map;
}

} // namespace RpmModel
