// ─── Integration example ─────────────────────────────────────────────────────
//
// Everything the pipeline needs from a host application, in the order it
// happens.  This compiles as-is against the headers in ../include and
// ../src/model_render.cpp; it is not a runnable program because it cannot
// invent a D3D11 device or a skeleton tracker for you, but every call and
// every ordering constraint is real.
//
// Lifetime, top to bottom:
//
//   once at startup        LoadCharacter()      file -> GPU buffers
//   on a scale change      LoadCharacter()      again; the mesh lives in an
//                                               IMMUTABLE vertex buffer
//   once per frame         BeginModelFrame()    depth buffer + clear
//   once per character     DrawCharacter()      solve pose, draw
//   at shutdown            ModelRender::Release()

#include "../include/math.h"
#include "../include/rpm_model.h"
#include "../include/glb_model.h"
#include "../include/model_render.h"
#include "../include/bone_slots.h"

#include <d3d11.h>
#include <cstdio>

// model_render.h declares this extern so the solver can read it without
// pulling your whole config header in.  You MUST define it somewhere or the
// link fails.  true = drive only the pelvis and limbs, keep the torso rigid.
namespace Config { bool modelRigidTorso = true; }

// model_render.cpp calls this for its diagnostics.  Point it at your logger.
void LogPrintf(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
}

// ─── State ───────────────────────────────────────────────────────────────────
// One set per distinct character asset.  Multiple characters on screen share
// all of this: only the Pose differs per draw, which is the entire reason
// skinning is done on the GPU.
static RpmModel::Model        g_model;
static RpmModel::BoneMap      g_boneMap;
static ModelRender::BindData  g_bind;
static ModelRender::Renderer  g_renderer;

// ─── 1. Load ─────────────────────────────────────────────────────────────────
// `scale` uniformly resizes mesh AND bind skeleton.  They must move together;
// scaling one without the other tears the skin.
bool LoadCharacter(ID3D11Device* dev, const char* rpmPath, float scale) {
    if (!RpmModel::Load(rpmPath, g_model)) {
        LogPrintf("[model] load failed: %s\n", rpmPath);
        return false;
    }

    // Two naming schemes, whichever resolves more joints wins.  Exact names
    // ("head", "l_hand") come from a rip of an engine asset; Rigify prefixes
    // ("spine.006", "hand.L") come from a Blender export.  Trying both means
    // you never have to know which pipeline produced the file.
    g_boneMap = RpmModel::BuildBoneMap(g_model);
    const RpmModel::BoneMap rigify = GlbModel::BuildRigifyMap(g_model);
    if (rigify.resolved > g_boneMap.resolved) g_boneMap = rigify;

    if (g_boneMap.resolved < 6) {
        // Under six resolved joints there is nothing to pose against — the
        // asset's bone names do not match either scheme and you need a third
        // mapping table, not a bug hunt in the solver.
        LogPrintf("[model] only %d/18 joints mapped — check bone names\n",
                  g_boneMap.resolved);
        return false;
    }

    ModelRender::BuildBind(g_model, g_bind, scale);

    // Scale a COPY.  Keeping the loaded model pristine means moving a scale
    // slider re-scales from the original instead of compounding.
    RpmModel::Model scaled = g_model;
    ModelRender::ApplyScale(scaled, scale);
    if (!ModelRender::Init(g_renderer, dev, scaled)) return false;

    LogPrintf("[model] %zu bones, %zu verts, %d/18 mapped, authoredBind=%d\n",
              g_model.bones.size(), g_model.verts.size(), g_boneMap.resolved,
              (int)!g_model.invBind.empty());
    // authoredBind=0 means the file's own inverse bind poses failed the
    // identity check and were dropped.  The model will draw, and the limbs
    // will splay outward.  Fix the asset, not the solver.
    return true;
}

// ─── 2. Per frame ────────────────────────────────────────────────────────────
// Depth is per-FRAME, not per-character: one shared buffer is what makes two
// characters occlude each other correctly instead of the later draw always
// painting over the earlier one.
bool BeginModelFrame(ID3D11Device* dev, ID3D11DeviceContext* ctx, int w, int h) {
    if (!g_renderer.ready) return false;
    if (!ModelRender::EnsureDepth(g_renderer, dev, w, h)) return false;
    ctx->ClearDepthStencilView(g_renderer.dsv, D3D11_CLEAR_DEPTH, 1.0f, 0);
    return true;
}

// ─── 3. Per character ────────────────────────────────────────────────────────
// `espBones` is the 18-slot contract from bone_slots.h.  `viewProj` is the
// host's view-projection matrix in row-vector convention.
void DrawCharacter(ID3D11DeviceContext* ctx, ID3D11RenderTargetView* rtv,
                   const Matrix& viewProj, const Vector3 espBones[18],
                   int w, int h) {
    if (!g_renderer.ready) return;
    if (!PoseIsDrawable(espBones)) return;

    ModelRender::Pose pose;
    ModelRender::SolvePose(g_model, g_boneMap, g_bind, espBones, pose);
    ModelRender::Draw(g_renderer, ctx, rtv, viewProj, pose, w, h);
}

// ─── 3b. Bind-pose debug draw ────────────────────────────────────────────────
// Every skin matrix is a pure translation, so each vertex lands exactly where
// it was authored, just moved to `at`.  This is the first thing to try when a
// character looks wrong, because it splits the question cleanly:
//
//   bind pose looks like a person  ->  asset is fine, fault is in SolvePose
//   bind pose looks like garbage   ->  mesh or bind matrices are wrong, and
//                                      no amount of solver work will help
void DrawCharacterBindPose(ID3D11DeviceContext* ctx, ID3D11RenderTargetView* rtv,
                           const Matrix& viewProj, const Vector3& at,
                           int w, int h) {
    if (!g_renderer.ready) return;
    ModelRender::Pose pose;
    for (int i = 0; i < ModelRender::kMaxBones; ++i) {
        pose.skin[i] = ModelRender::Mat4::Identity();
        pose.skin[i].m[3][0] = at.x;
        pose.skin[i].m[3][1] = at.y;
        pose.skin[i].m[3][2] = at.z;
    }
    ModelRender::Draw(g_renderer, ctx, rtv, viewProj, pose, w, h);
}

// ─── 4. Shutdown ─────────────────────────────────────────────────────────────
void ShutdownCharacter() {
    ModelRender::Release(g_renderer);
    g_model = RpmModel::Model{};
}

// ─── Frame shape ─────────────────────────────────────────────────────────────
//
//   if (BeginModelFrame(dev, ctx, w, h)) {
//       for (const Character& c : characters) {
//           if (!c.visible) continue;
//           DrawCharacter(ctx, rtv, viewProj, c.bones, w, h);
//       }
//   }
//
// AFTER the loop, restore whatever pipeline state your UI layer expects.
// Draw() binds its own input layout, shaders, rasteriser, depth-stencil and
// blend state and does NOT put anything back.  If you draw a 2D UI over the
// top — ImGui or otherwise — it will come out wrong unless you re-bind, and
// the symptom is missing or mis-blended UI rather than a broken model, which
// sends you looking in the wrong file.
