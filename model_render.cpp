#include "model_render.h"
#include "stb_image.h"
#include <d3dcompiler.h>
#pragma comment(lib, "d3dcompiler.lib")

extern void LogPrintf(const char* fmt, ...);

namespace ModelRender {

// Skinning happens on the GPU: uploading 4712 transformed vertices per player
// per frame would put the whole cost on the CPU and the PCIe bus, whereas the
// bone matrices are 128 * 64 bytes regardless of how dense the mesh is.
static const char* kShaderSrc = R"(
cbuffer CB : register(b0)
{
    row_major float4x4 gViewProj;
    row_major float4x4 gBones[128];
};

struct VSIn {
    float3 pos    : POSITION;
    float3 nrm    : NORMAL;
    float2 uv     : TEXCOORD0;
    uint4  bone   : BLENDINDICES;
    float4 weight : BLENDWEIGHT;
};

struct VSOut {
    float4 pos : SV_POSITION;
    float2 uv  : TEXCOORD0;
    float3 nrm : TEXCOORD1;
};

VSOut VSMain(VSIn i)
{
    // Linear blend skinning.  Weights are normalised in the asset (verified:
    // every vertex sums to 1.0), so no renormalisation is needed here.
    float4x4 sk = gBones[i.bone.x] * i.weight.x
                + gBones[i.bone.y] * i.weight.y
                + gBones[i.bone.z] * i.weight.z
                + gBones[i.bone.w] * i.weight.w;

    float4 wpos = mul(float4(i.pos, 1.0f), sk);

    VSOut o;
    o.pos = mul(float4(wpos.xyz, 1.0f), gViewProj);
    o.uv  = i.uv;
    o.nrm = normalize(mul(i.nrm, (float3x3)sk));
    return o;
}

Texture2D    gTex : register(t0);
SamplerState gSmp : register(s0);

float4 PSMain(VSOut i) : SV_TARGET
{
    float4 c = gTex.Sample(gSmp, i.uv);
    // Cheap wrap lighting so the silhouette reads as a 3D form rather than a
    // flat cut-out.  Fixed light direction: there is no sun vector available
    // externally and a constant one is stable, which matters more than realism.
    float3 L = normalize(float3(0.3f, 0.9f, 0.35f));
    float  d = saturate(dot(normalize(i.nrm), L) * 0.5f + 0.5f);
    c.rgb *= (0.45f + 0.55f * d);
    return c;
}
)";

static bool CompileShaders(Renderer& r, ID3D11Device* dev) {
    ID3DBlob* vsb = nullptr; ID3DBlob* psb = nullptr; ID3DBlob* err = nullptr;

    if (FAILED(D3DCompile(kShaderSrc, strlen(kShaderSrc), nullptr, nullptr, nullptr,
                          "VSMain", "vs_5_0", 0, 0, &vsb, &err))) {
        LogPrintf("[model] VS compile failed: %s\n",
                  err ? (const char*)err->GetBufferPointer() : "?");
        if (err) err->Release();
        return false;
    }
    if (FAILED(D3DCompile(kShaderSrc, strlen(kShaderSrc), nullptr, nullptr, nullptr,
                          "PSMain", "ps_5_0", 0, 0, &psb, &err))) {
        LogPrintf("[model] PS compile failed: %s\n",
                  err ? (const char*)err->GetBufferPointer() : "?");
        if (err) err->Release();
        vsb->Release();
        return false;
    }

    bool ok = SUCCEEDED(dev->CreateVertexShader(vsb->GetBufferPointer(),
                                                vsb->GetBufferSize(), nullptr, &r.vs))
           && SUCCEEDED(dev->CreatePixelShader(psb->GetBufferPointer(),
                                               psb->GetBufferSize(), nullptr, &r.ps));

    // Must mirror RpmModel::Vertex byte-for-byte.
    const D3D11_INPUT_ELEMENT_DESC layout[] = {
        { "POSITION",     0, DXGI_FORMAT_R32G32B32_FLOAT, 0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "NORMAL",       0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD",     0, DXGI_FORMAT_R32G32_FLOAT,    0, 24, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "BLENDINDICES",0, DXGI_FORMAT_R16G16B16A16_UINT,0, 32, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "BLENDWEIGHT", 0, DXGI_FORMAT_R32G32B32A32_FLOAT,0,40, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    if (ok) ok = SUCCEEDED(dev->CreateInputLayout(layout, 5, vsb->GetBufferPointer(),
                                                  vsb->GetBufferSize(), &r.il));
    vsb->Release(); psb->Release();
    return ok;
}

bool Init(Renderer& r, ID3D11Device* dev, const RpmModel::Model& mdl) {
    if (!dev || !mdl.ok || mdl.verts.empty() || mdl.indices.empty()) return false;
    Release(r);

    if (!CompileShaders(r, dev)) { Release(r); return false; }

    D3D11_BUFFER_DESC bd{};
    D3D11_SUBRESOURCE_DATA sd{};

    bd.Usage = D3D11_USAGE_IMMUTABLE;
    bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    bd.ByteWidth = (UINT)(mdl.verts.size() * sizeof(RpmModel::Vertex));
    sd.pSysMem = mdl.verts.data();
    if (FAILED(dev->CreateBuffer(&bd, &sd, &r.vb))) { Release(r); return false; }

    bd.BindFlags = D3D11_BIND_INDEX_BUFFER;
    bd.ByteWidth = (UINT)(mdl.indices.size() * sizeof(uint32_t));
    sd.pSysMem = mdl.indices.data();
    if (FAILED(dev->CreateBuffer(&bd, &sd, &r.ib))) { Release(r); return false; }
    r.indexCount = (UINT)mdl.indices.size();

    bd = {};
    bd.Usage = D3D11_USAGE_DYNAMIC;
    bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    bd.ByteWidth = sizeof(CBData);
    if (FAILED(dev->CreateBuffer(&bd, nullptr, &r.cb))) { Release(r); return false; }

    // Texture — the embedded PNG.  A model with no texture still draws (white),
    // which is more useful than refusing to load.
    if (!mdl.texturePng.empty()) {
        int w = 0, h = 0, ch = 0;
        stbi_uc* px = stbi_load_from_memory(mdl.texturePng.data(),
                                            (int)mdl.texturePng.size(), &w, &h, &ch, 4);
        if (px) {
            D3D11_TEXTURE2D_DESC td{};
            td.Width = w; td.Height = h; td.MipLevels = 1; td.ArraySize = 1;
            td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
            td.SampleDesc.Count = 1;
            td.Usage = D3D11_USAGE_IMMUTABLE;
            td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
            D3D11_SUBRESOURCE_DATA tsd{ px, (UINT)(w * 4), 0 };
            ID3D11Texture2D* tex = nullptr;
            if (SUCCEEDED(dev->CreateTexture2D(&td, &tsd, &tex))) {
                dev->CreateShaderResourceView(tex, nullptr, &r.srv);
                tex->Release();
            }
            stbi_image_free(px);
            LogPrintf("[model] texture %dx%d\n", w, h);
        }
    }

    D3D11_SAMPLER_DESC smp{};
    smp.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    smp.AddressU = smp.AddressV = smp.AddressW = D3D11_TEXTURE_ADDRESS_WRAP;
    smp.MaxLOD = D3D11_FLOAT32_MAX;
    dev->CreateSamplerState(&smp, &r.samp);

    // Backface culling off: the rip's winding is not guaranteed consistent, and
    // a two-sided draw is cheaper to accept than a model with missing faces.
    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthClipEnable = TRUE;
    dev->CreateRasterizerState(&rd, &r.rast);

    D3D11_DEPTH_STENCIL_DESC ds{};
    ds.DepthEnable = TRUE;
    ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    ds.DepthFunc = D3D11_COMPARISON_LESS;
    dev->CreateDepthStencilState(&ds, &r.dss);

    // Straight alpha over the overlay.  ImGui leaves its own blend state bound,
    // so this has to be set explicitly every draw.
    D3D11_BLEND_DESC bl{};
    bl.RenderTarget[0].BlendEnable = TRUE;
    bl.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
    bl.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    bl.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bl.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    bl.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
    bl.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bl.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    dev->CreateBlendState(&bl, &r.blend);

    r.ready = r.vb && r.ib && r.cb && r.vs && r.ps && r.il;
    LogPrintf("[model] init %s — %u indices, %zu verts\n",
              r.ready ? "OK" : "FAILED", r.indexCount, mdl.verts.size());
    return r.ready;
}

bool EnsureDepth(Renderer& r, ID3D11Device* dev, int w, int h) {
    if (r.dsv && r.depthW == w && r.depthH == h) return true;
    if (r.dsv)   { r.dsv->Release();   r.dsv = nullptr; }
    if (r.depth) { r.depth->Release(); r.depth = nullptr; }
    if (w <= 0 || h <= 0) return false;

    D3D11_TEXTURE2D_DESC td{};
    td.Width = w; td.Height = h; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_D32_FLOAT;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    if (FAILED(dev->CreateTexture2D(&td, nullptr, &r.depth))) return false;
    if (FAILED(dev->CreateDepthStencilView(r.depth, nullptr, &r.dsv))) return false;
    r.depthW = w; r.depthH = h;
    return true;
}

void Draw(Renderer& r, ID3D11DeviceContext* ctx, ID3D11RenderTargetView* rtv,
          const Matrix& viewMatrix, const Pose& pose, int w, int h) {
    if (!r.ready || !ctx || !rtv || !r.dsv) return;

    D3D11_MAPPED_SUBRESOURCE ms{};
    if (FAILED(ctx->Map(r.cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) return;
    CBData* cb = (CBData*)ms.pData;
    std::memcpy(&cb->viewProj, viewMatrix.m, sizeof(float) * 16);
    std::memcpy(cb->bones, pose.skin, sizeof(Mat4) * kMaxBones);
    ctx->Unmap(r.cb, 0);

    const UINT stride = sizeof(RpmModel::Vertex), offset = 0;
    D3D11_VIEWPORT vp{ 0.f, 0.f, (float)w, (float)h, 0.f, 1.f };
    ctx->RSSetViewports(1, &vp);
    ctx->OMSetRenderTargets(1, &rtv, r.dsv);
    ctx->IASetInputLayout(r.il);
    ctx->IASetVertexBuffers(0, 1, &r.vb, &stride, &offset);
    ctx->IASetIndexBuffer(r.ib, DXGI_FORMAT_R32_UINT, 0);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(r.vs, nullptr, 0);
    ctx->VSSetConstantBuffers(0, 1, &r.cb);
    ctx->PSSetShader(r.ps, nullptr, 0);
    if (r.srv)  ctx->PSSetShaderResources(0, 1, &r.srv);
    if (r.samp) ctx->PSSetSamplers(0, 1, &r.samp);
    ctx->RSSetState(r.rast);
    ctx->OMSetDepthStencilState(r.dss, 0);
    const float bf[4] = { 0.f, 0.f, 0.f, 0.f };
    ctx->OMSetBlendState(r.blend, bf, 0xFFFFFFFF);

    ctx->DrawIndexed(r.indexCount, 0, 0);
}

void Release(Renderer& r) {
#define REL(x) if (x) { x->Release(); x = nullptr; }
    REL(r.vb) REL(r.ib) REL(r.cb) REL(r.vs) REL(r.ps) REL(r.il)
    REL(r.srv) REL(r.samp) REL(r.rast) REL(r.dss) REL(r.dsv) REL(r.depth) REL(r.blend)
#undef REL
    r.indexCount = 0; r.depthW = r.depthH = 0; r.ready = false;
}

} // namespace ModelRender
