// skyscatter.cpp - FSX D3D9 sky-scattering post-process, v0.1 (EXPERIMENTAL)
// 32-bit (x86) build only. Loaded by FSX through DLL.XML (exports DLLStart/DLLStop).
//
// How it works:
//  1. Creates dummy D3D9 devices (normal + pure) and patches the shared device vtables
//     (Reset, Present, SetTransform). The vtable lives in d3d9.dll, so FSX's own device is hit.
//  2. SetTransform(VIEW/PROJECTION) gives the camera basis + FOV.
//  3. In Present: copy backbuffer -> texture, draw a fullscreen quad with a ps_2_b shader that
//     computes single-scattering (Rayleigh + Mie) sky colour and blends it over "sky-like" pixels.
//
// Known limits: no depth access -> sky mask is a heuristic (see mask_mode in the ini).

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <tlhelp32.h>
#include <ctype.h>
#include <string.h>
#include "MinHook.h"
#include <d3d9.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>

// ---- minimal d3dx9 declarations (no DX SDK needed; d3dx9_xx.dll loaded at runtime) ----
struct ID3DXBuffer : public IUnknown {
    virtual LPVOID STDMETHODCALLTYPE GetBufferPointer() = 0;
    virtual DWORD  STDMETHODCALLTYPE GetBufferSize() = 0;
};
typedef HRESULT (WINAPI* D3DXCompileShaderFn)(LPCSTR, UINT, const void*, void*, LPCSTR, LPCSTR,
                                              DWORD, ID3DXBuffer**, ID3DXBuffer**, void**);

// ---- globals ----
static HMODULE g_mod;
static char g_dir[MAX_PATH], g_ini[MAX_PATH];
static FILE* g_log;

static void Log(const char* f, ...) {
    if (!g_log) return;
    va_list a; va_start(a, f); vfprintf(g_log, f, a); va_end(a);
    fputc('\n', g_log); fflush(g_log);
}

struct Cfg {
    int   enabled = 1;
    float strength = 0.9f;   // 0..1 blend of computed sky over sky pixels
    float sunElev = 25.f;     // degrees above horizon (manual for now)
    float sunAzim = 90.f;     // degrees, 0 = world north axis, clockwise
    float haze = 1.f;         // aerosol amount
    float exposure = 1.f;
    float sunI = 3.f;         // sun intensity
    int   mask = 2;           // 0 = whole screen (debug), 1 = above horizon, 2 = horizon + blue-ish pixels
    int   zUp = 0;            // 0 = world Y is up, 1 = world Z is up
    int   autoSun = 1;        // 1 = sun position from SimConnect (sim time + lat/lon)
    float azOff = 0.f;        // degrees, world-frame azimuth offset (+ fine tune)
    float elOff = 0.f;        // degrees, elevation fine tune
    int   hazeOn = 1;         // distance haze on terrain (needs depth_mask)
    float hazeStrength = 1.f;
    float hazeDensity = 0.8f; // multiplies extinction (1/visibility)
    float hazeMax = 0.9f;     // max haze opacity
    float hazeMinDist = 150.f;// metres: nearer pixels (cockpit, own aircraft) get no haze
    float hazeZ0 = 0.f;       // >0 overrides the auto-computed depth plane
    int   cloudsOn = 1;       // own volumetric clouds (replace the game's)
    float cloudBase = 1800.f, cloudTop = 3300.f;   // metres MSL
    float cloudCov = 0.5f, cloudErode = 0.4f, cloudSigma = 0.0105f, cloudBright = 1.0f, cloudSun = 2.3f;
    int   depthMask = 1;      // 1 = only draw where the game's depth buffer is empty (sky)
} g;

// sun state shared with the SimConnect thread
static volatile bool g_haveSun;
static volatile float g_calcEl = 25.f, g_calcAz = 90.f;
static volatile float g_planeHdg, g_camHdg;
static volatile float g_altAGL = 1500.f, g_vis = 40000.f;
static volatile double g_posE, g_posN, g_altMSL = 1000.0;
static volatile bool g_havePos;

static float F(const char* k, float def) {
    char b[64], d[64]; sprintf(d, "%g", def);
    GetPrivateProfileStringA("SkyScatter", k, d, b, 64, g_ini);
    return (float)atof(b);
}
static void LoadCfg() {
    g.enabled  = (int)F("enabled", 1);
    g.strength = F("strength", 0.9f);
    g.sunElev  = F("sun_elev", 25.f);
    g.sunAzim  = F("sun_azim", 90.f);
    g.haze     = F("haze", 1.f);
    g.exposure = F("exposure", 1.f);
    g.sunI     = F("sun_intensity", 3.f);
    g.mask     = (int)F("mask_mode", 2);
    g.zUp      = (int)F("world_up_z", 0);
    g.depthMask = (int)F("depth_mask", 1);
    g.cloudsOn = (int)F("cloud_on", 1);
    g.cloudBase = F("cloud_base_m", 1800.f);
    g.cloudTop  = F("cloud_top_m", 3300.f);
    g.cloudCov  = F("cloud_coverage", 0.5f);
    g.cloudErode = F("cloud_erode", 0.4f);
    g.cloudSigma = F("cloud_density", 0.0105f);
    g.cloudBright = F("cloud_brightness", 1.0f);
    g.cloudSun  = F("cloud_sun_light", 2.3f);
    g.hazeOn   = (int)F("haze_on", 1);
    g.hazeStrength = F("haze_strength", 1.f);
    g.hazeDensity  = F("haze_density", 0.8f);
    g.hazeMax  = F("haze_max", 0.9f);
    g.hazeMinDist = F("haze_min_dist", 150.f);
    g.hazeZ0   = F("haze_z0", 0.f);
    g.autoSun  = (int)F("auto_sun", 1);
    g.azOff    = F("azimuth_offset", 0.f);
    g.elOff    = F("elevation_offset", 0.f);
}

// ---- camera state from SetTransform ----
static D3DMATRIX g_view, g_proj;
static bool g_persp, g_haveView, g_havePersp;
static int  g_logView, g_logProj;

static bool IsIdentity(const D3DMATRIX* m) {
    const float* p = &m->_11;
    for (int i = 0; i < 16; i++) {
        float e = (i % 5 == 0) ? 1.f : 0.f;
        if (fabsf(p[i] - e) > 1e-4f) return false;
    }
    return true;
}
static void OnTransform(D3DTRANSFORMSTATETYPE t, const D3DMATRIX* m) {
    if (t == D3DTS_PROJECTION) {
        g_persp = fabsf(m->_44) < 1e-6f && fabsf(fabsf(m->_34) - 1.f) < 1e-3f;
        if (g_persp) { g_proj = *m; g_havePersp = true; }
        if (g_logProj < 12) {
            g_logProj++;
            Log("PROJ persp=%d  _11=%g _22=%g _33=%g _34=%g _43=%g _44=%g",
                (int)g_persp, m->_11, m->_22, m->_33, m->_34, m->_43, m->_44);
        }
    } else if (t == D3DTS_VIEW) {
        if (g_persp && !IsIdentity(m)) { g_view = *m; g_haveView = true; }
        if (g_logView < 12) {
            g_logView++;
            Log("VIEW  r1=(%g %g %g) r2=(%g %g %g) r3=(%g %g %g) t=(%g %g %g)",
                m->_11, m->_12, m->_13, m->_21, m->_22, m->_23, m->_31, m->_32, m->_33,
                m->_41, m->_42, m->_43);
        }
    }
}

// ---- shader ----
static const char* kCommon = R"HLSL(
sampler2D scene : register(s0);
float4 c0 : register(c0); // fwd.xyz, tanHalfX
float4 c1 : register(c1); // right.xyz, tanHalfY
float4 c2 : register(c2); // camUp.xyz, strength
float4 c3 : register(c3); // sunDir.xyz, sunIntensity
float4 c4 : register(c4); // haze, exposure, -, maskMode
float4 c5 : register(c5); // worldUp.xyz
float4 c6 : register(c6); // altAGL(m), beta(1/m), hazeMax, hazeStrength
float4 c7  : register(c7);   // cloud: camX, camAltMSL, camZ
float4 c8  : register(c8);   // cloud: base, top, coverage, erode
float4 c9  : register(c9);   // cloud: sigma, sunIntensity, ambient, brightness
float4 c10 : register(c10);  // cloud: 1/Lshape, 1/Ldetail, 1/Lcoverage
float4 c11 : register(c11);  // ownClouds flag, cloudRT width, height

float3 skyGrad(float h)
{
    float3 c = float3(0.882, 0.910, 0.925);
    c = lerp(c, float3(0.824, 0.878, 0.914), saturate(h / 0.087));
    c = lerp(c, float3(0.569, 0.769, 0.886), saturate((h - 0.087) / 0.173));
    c = lerp(c, float3(0.404, 0.627, 0.839), saturate((h - 0.26) / 0.24));
    c = lerp(c, float3(0.310, 0.490, 0.733), saturate((h - 0.5) / 0.21));
    c = lerp(c, float3(0.235, 0.396, 0.639), saturate((h - 0.71) / 0.16));
    c = lerp(c, float3(0.196, 0.345, 0.596), saturate((h - 0.87) / 0.13));
    return c;
}

float3 atmos(float3 v, float3 s, float3 up, float sunAmt)
{
    float h   = saturate(dot(v, up));
    float sy  = dot(s, up);
    float raw = dot(v, s);
    float mu  = saturate(raw);

    float3 c = skyGrad(h);

    // haze: >1 whitens the horizon, <1 deepens it
    float w = (c4.x - 1.0) * 0.35 * exp(-h * 4.0);
    c = lerp(c, float3(0.90, 0.92, 0.94), saturate(w));
    c = lerp(c, c * c, saturate(-w));

    // day <-> night brightness (keeps a blue cast at low sun)
    float  dayT = saturate((sy + 0.10) / 0.35);
    float  lum  = lerp(0.04, 1.0, dayT);
    float3 tint = lerp(float3(0.75, 0.85, 1.20), float3(1.0, 1.0, 1.0), dayT);
    c = c * lum * tint;

    // twilight warm band toward the sun
    float warm = saturate((0.32 - sy) / 0.32) * saturate((sy + 0.18) / 0.18);
    float band = exp(-h * 7.0);
    float side = 0.35 + 0.65 * mu * mu;
    c = lerp(c, float3(1.0, 0.52, 0.22), saturate(warm * band * side * 0.9));
    c += float3(0.01, 0.015, 0.03) * saturate((0.1 - sy) / 0.5);

    // sun glow + disc
    float ang2 = 2.0 * (1.0 - raw);
    float g = exp(-ang2 * 6.0) * 0.10 + exp(-ang2 * 45.0) * 0.35 + exp(-ang2 * 900.0) * 0.9;
    float3 sc = lerp(float3(1.0, 0.60, 0.30), float3(1.0, 0.97, 0.90), saturate(sy * 3.0));
    c += sc * (g * (c3.w / 3.0) * saturate(sy * 8.0 + 0.4) * sunAmt);
    float disc = smoothstep(0.99985, 0.99992, raw);
    c = lerp(c, float3(1.0, 1.0, 0.97), disc * sunAmt * saturate(sy * 20.0 + 0.2));

    return saturate(c * c4.y);
}

)HLSL";

static const char* kSkyMain = R"HLSL(
sampler2D cloudTex : register(s2);

float4 main(float2 uv : TEXCOORD0) : COLOR
{
    float4 sc = tex2D(scene, uv);
    float2 n  = float2(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0);
    float3 v  = normalize(c0.xyz + n.x * c0.w * c1.xyz + n.y * c1.w * c2.xyz);

    float up   = dot(v, c5.xyz);
    float hor  = smoothstep(-0.03, 0.02, up);
    float blue = saturate((sc.b - sc.r) * 4.0 + 0.1);

    // c4.z = 1 when the depth test already restricts us to real sky pixels:
    // then pixels below the geometric horizon (horizon dip at altitude) are sky too -> cover them
    float mH = lerp(1.0, hor,  step(0.5, c4.w) * (1.0 - c4.z));
    float mB = lerp(1.0, blue, step(1.5, c4.w));
    float nearH = (1.0 - smoothstep(0.0, 0.07, up)) * c4.z;   // near the horizon replace fully (no seam)
    float mBase = c2.w * mH * max(mB, nearH);
    float m = lerp(mBase, mH, c11.x);   // own clouds: replace the game's sky and clouds completely

    float3 a = atmos(v, normalize(c3.xyz), c5.xyz, 1.0);
    float4 cld = tex2D(cloudTex, uv);
    a = lerp(a, cld.rgb, cld.a * c11.x);
    return float4(lerp(sc.rgb, a, m), 1.0);
}
)HLSL";

static const char* kHazeMain = R"HLSL(
float4 main(float2 uv : TEXCOORD0) : COLOR
{
    float2 n  = float2(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0);
    float3 v  = normalize(c0.xyz + n.x * c0.w * c1.xyz + n.y * c1.w * c2.xyz);
    float3 up = c5.xyz;
    float  vy = dot(v, up);

    // flat-earth distance to the ground along this ray; rays at/above the horizon -> very far
    float d   = c6.x / (max(-vy, 0.0) + 0.0015);
    float amt = min(1.0 - exp(-d * c6.y), c6.z) * c6.w;

    // haze colour = sky colour just above the horizon, same azimuth (+ forward scatter toward the sun)
    float3 hz = v - up * vy;
    hz = hz / max(length(hz), 0.001);
    float3 vh  = normalize(hz + up * 0.015);
    float3 col = atmos(vh, normalize(c3.xyz), up, 0.25);
    return float4(col, amt);
}
)HLSL";

static const char* kCloudMain = R"HLSL(
sampler3D noiseTex : register(s1);

float4 NS(float3 p, float invL)
{
    return tex3Dlod(noiseTex, float4(p * invL, 0.0));
}

float cloudD(float3 p, float detail)
{
    float h     = saturate((p.y - c8.x) / (c8.y - c8.x));
    float cov2  = NS(float3(p.x, 9000.0, p.z), c10.z).r;
    float hf    = 0.30 + 0.70 * saturate((cov2 - 0.35) / 0.5);
    float grad  = saturate(h / 0.08) * (1.0 - saturate((h - hf * 0.45) / (hf * 0.55)));
    float shape = NS(p, c10.x).r;
    float lc    = saturate(c8.z * (0.55 + 0.9 * cov2));
    float thr   = 0.96 - 0.32 * lc;
    float d     = saturate((shape - thr) / (1.0 - thr)) * grad;
    if (detail > 0.5 && d > 0.0)
    {
        float dt = 0.5 * NS(p, c10.y).g + 0.3 * NS(p, c10.y * 2.0).b + 0.2 * NS(p, c10.y * 4.0).a;
        d = saturate((d - dt * c8.w * (1.0 - 0.5 * h)) / (1.0 - c8.w));
    }
    return d;
}

float hgp(float c, float g)
{
    return (1.0 - g * g) / (4.0 * 3.14159 * pow(1.0 + g * g - 2.0 * g * c, 1.5));
}

float4 main(float2 uv : TEXCOORD0) : COLOR
{
    float2 n  = float2(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0);
    float3 v  = normalize(c0.xyz + n.x * c0.w * c1.xyz + n.y * c1.w * c2.xyz);
    float3 s  = normalize(c3.xyz);
    float3 up = c5.xyz;
    float  vy = v.y;
    if (abs(vy) < 0.012) return float4(0.0, 0.0, 0.0, 0.0);

    float alt = c7.y;
    float ta  = (c8.x - alt) / vy;
    float tb  = (c8.y - alt) / vy;
    float t0  = max(min(ta, tb), 0.0);
    float t1  = max(ta, tb);
    if (t1 <= 0.0) return float4(0.0, 0.0, 0.0, 0.0);
    t1 = min(t1, t0 + 14000.0);
    float dt  = (t1 - t0) / 20.0;

    float3 cam = float3(c7.x, alt, c7.z);
    float jit  = frac(sin(dot(uv * c11.yz, float2(12.9898, 78.233))) * 43758.5453);
    float mu   = dot(v, s);
    float sigma = c9.x;
    float3 sunCol = float3(1.0, 0.95, 0.86) * c9.y;

    float  T   = 1.0;
    float3 col = float3(0.0, 0.0, 0.0);

    [loop]
    for (int i = 0; i < 20; i++)
    {
        float  t = t0 + (float(i) + jit) * dt;
        float3 p = cam + v * t;
        float  d = cloudD(p, 0.0);
        if (d > 0.003)
        {
            d = cloudD(p, 1.0);
            if (d > 0.003)
            {
                float tau = 0.0;
                tau += cloudD(p + s * 90.0,  0.0) * 90.0  * 0.5;
                tau += cloudD(p + s * 250.0, 0.0) * 250.0 * 0.5;
                tau += cloudD(p + s * 520.0, 0.0) * 520.0 * 0.5;
                tau += cloudD(p + s * 900.0, 0.0) * 900.0 * 0.5;

                float Ls = 0.0;
                float aO = 1.0;
                float bO = 1.0;
                float cO = 1.0;
                [unroll]
                for (int o = 0; o < 3; o++)
                {
                    float ph = 0.5 * hgp(mu * cO, 0.55 * cO + 0.001) + 0.5 * hgp(mu * cO, -0.2 * cO);
                    Ls += bO * exp(-tau * sigma * aO) * ph;
                    aO *= 0.55;
                    bO *= 0.5;
                    cO *= 0.5;
                }
                Ls *= 4.0 * 3.14159 * 0.42;

                float  h      = saturate((p.y - c8.x) / (c8.y - c8.x));
                float  powder = 1.0 - exp(-d * sigma * dt * 2.0);
                float3 amb    = lerp(float3(0.34, 0.42, 0.58), float3(0.66, 0.78, 1.0), h) * c9.z;
                float3 S      = sunCol * (Ls * (0.55 + 0.9 * powder)) + amb;
                float  ext    = exp(-d * sigma * dt);
                col += T * (1.0 - ext) * S;
                T   *= ext;
                if (T < 0.02) break;
            }
        }
    }

    float alpha = 1.0 - T;
    if (alpha < 0.002) return float4(0.0, 0.0, 0.0, 0.0);
    float3 cl = saturate(col / max(alpha, 0.0001)) * c9.w;

    float3 hv = normalize(float3(v.x, 0.02, v.z));
    float3 hz = atmos(hv, s, up, 0.25);
    float fade = exp(-t0 / 45000.0);
    cl = lerp(hz, cl, fade);
    return float4(saturate(cl), alpha);
}
)HLSL";

static ID3DXBuffer* g_psBuf;
static ID3DXBuffer* g_psBuf2;
static ID3DXBuffer* g_psBuf3;
static ID3DXBuffer* CompileSrc(const char* mainSrc, const char* tag, const char* target) {
    size_t la = strlen(kCommon), lb = strlen(mainSrc);
    char* src = (char*)malloc(la + lb + 1);
    memcpy(src, kCommon, la);
    memcpy(src + la, mainSrc, lb + 1);
    ID3DXBuffer* result = 0;
    bool tried = false;
    for (int v = 43; v >= 24 && !tried; --v) {
        char n[32]; sprintf(n, "d3dx9_%d.dll", v);
        HMODULE m = LoadLibraryA(n);
        if (!m) continue;
        D3DXCompileShaderFn fn = (D3DXCompileShaderFn)GetProcAddress(m, "D3DXCompileShader");
        if (!fn) continue;
        tried = true;
        ID3DXBuffer *code = 0, *err = 0;
        HRESULT hr = fn(src, (UINT)(la + lb), 0, 0, "main", target, 0, &code, &err, 0);
        if (SUCCEEDED(hr) && code) { Log("shader '%s' compiled with %s", tag, n); result = code; }
        else if (err) { Log("shader '%s' error (%s): %s", tag, n, (const char*)err->GetBufferPointer()); }
        if (err) err->Release();
    }
    if (!tried) Log("no d3dx9_xx.dll found");
    free(src);
    return result;
}

// ---- per-device resources ----
static IDirect3DDevice9*      rdev;
static IDirect3DTexture9*     rTex;
static IDirect3DSurface9*     rTexSurf;
static IDirect3DPixelShader9* rPS;
static IDirect3DPixelShader9* rPS2;
static IDirect3DPixelShader9* rPS3;
static IDirect3DVolumeTexture9* rVol;
static IDirect3DTexture9*     rCloudTex;
static IDirect3DSurface9*     rCloudSurf;
static UINT rCloudW, rCloudH;
static IDirect3DStateBlock9*  rSB;
static UINT rW, rH;
static bool g_failed;

#define REL(p) do { if (p) { (p)->Release(); (p) = 0; } } while (0)

static void ReleaseRes() {
    REL(rSB); REL(rPS); REL(rPS2); REL(rPS3); REL(rVol); REL(rCloudSurf); REL(rCloudTex); REL(rTexSurf); REL(rTex);
    rdev = 0; rW = rH = 0;
}
static IDirect3DVolumeTexture9* MakeNoiseVolume(IDirect3DDevice9* d) {
    char path[MAX_PATH]; sprintf(path, "%s\\cloudnoise.bin", g_dir);
    FILE* f = fopen(path, "rb");
    if (!f) { Log("cloudnoise.bin not found: %s", path); return 0; }
    const int N = 64; const size_t sz = (size_t)N * N * N * 4;
    BYTE* buf = (BYTE*)malloc(sz);
    size_t rd = buf ? fread(buf, 1, sz, f) : 0;
    fclose(f);
    if (rd != sz) { Log("cloudnoise.bin wrong size (%u of %u)", (unsigned)rd, (unsigned)sz); free(buf); return 0; }
    IDirect3DVolumeTexture9* vt = 0;
    HRESULT hr = d->CreateVolumeTexture(N, N, N, 1, 0, D3DFMT_A8R8G8B8, D3DPOOL_MANAGED, &vt, 0);
    if (FAILED(hr) || !vt) { Log("CreateVolumeTexture failed 0x%08x", (unsigned)hr); free(buf); return 0; }
    D3DLOCKED_BOX lb;
    if (FAILED(vt->LockBox(0, &lb, 0, 0))) { Log("LockBox failed"); vt->Release(); free(buf); return 0; }
    for (int z = 0; z < N; z++)
        for (int y = 0; y < N; y++) {
            BYTE* row = (BYTE*)lb.pBits + (size_t)z * lb.SlicePitch + (size_t)y * lb.RowPitch;
            const BYTE* src = buf + (((size_t)z * N + y) * N) * 4;
            for (int x = 0; x < N; x++) {          // file RGBA -> D3DFMT_A8R8G8B8 bytes (B,G,R,A)
                row[x * 4 + 0] = src[x * 4 + 2];
                row[x * 4 + 1] = src[x * 4 + 1];
                row[x * 4 + 2] = src[x * 4 + 0];
                row[x * 4 + 3] = src[x * 4 + 3];
            }
        }
    vt->UnlockBox(0);
    free(buf);
    Log("cloud noise volume loaded (%s)", path);
    return vt;
}

static bool CreateRes(IDirect3DDevice9* d, const D3DSURFACE_DESC& bd) {
    HRESULT hr = d->CreateTexture(bd.Width, bd.Height, 1, D3DUSAGE_RENDERTARGET, bd.Format,
                                  D3DPOOL_DEFAULT, &rTex, 0);
    if (FAILED(hr)) { Log("CreateTexture failed 0x%08x fmt=%d", (unsigned)hr, (int)bd.Format); ReleaseRes(); return false; }
    rTex->GetSurfaceLevel(0, &rTexSurf);
    if (!g_psBuf)  g_psBuf  = CompileSrc(kSkyMain, "sky", "ps_2_b");
    if (!g_psBuf2) g_psBuf2 = CompileSrc(kHazeMain, "haze", "ps_2_b");
    if (!g_psBuf) { ReleaseRes(); return false; }
    hr = d->CreatePixelShader((const DWORD*)g_psBuf->GetBufferPointer(), &rPS);
    if (FAILED(hr)) { Log("CreatePixelShader failed 0x%08x", (unsigned)hr); ReleaseRes(); return false; }
    if (g_psBuf2) {
        hr = d->CreatePixelShader((const DWORD*)g_psBuf2->GetBufferPointer(), &rPS2);
        if (FAILED(hr)) { Log("CreatePixelShader(haze) failed 0x%08x", (unsigned)hr); rPS2 = 0; }
    }
    // --- clouds: half-res render target, noise volume, ps_3_0 raymarcher ---
    if (!g_psBuf3) g_psBuf3 = CompileSrc(kCloudMain, "cloud", "ps_3_0");
    if (g_psBuf3) {
        hr = d->CreatePixelShader((const DWORD*)g_psBuf3->GetBufferPointer(), &rPS3);
        if (FAILED(hr)) { Log("CreatePixelShader(cloud) failed 0x%08x (GPU without ps_3_0?)", (unsigned)hr); rPS3 = 0; }
    }
    rCloudW = bd.Width / 2; rCloudH = bd.Height / 2;
    hr = d->CreateTexture(rCloudW, rCloudH, 1, D3DUSAGE_RENDERTARGET, D3DFMT_A8R8G8B8, D3DPOOL_DEFAULT, &rCloudTex, 0);
    if (SUCCEEDED(hr) && rCloudTex) rCloudTex->GetSurfaceLevel(0, &rCloudSurf);
    else Log("cloud render target failed 0x%08x", (unsigned)hr);
    rVol = MakeNoiseVolume(d);
    hr = d->CreateStateBlock(D3DSBT_ALL, &rSB);
    if (FAILED(hr)) { Log("CreateStateBlock failed 0x%08x", (unsigned)hr); ReleaseRes(); return false; }
    rdev = d; rW = bd.Width; rH = bd.Height;
    Log("resources created %ux%u fmt=%d", rW, rH, (int)bd.Format);
    return true;
}

// ---- helpers ----
static void Norm(float* v) {
    float l = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (l > 1e-6f) { v[0] /= l; v[1] /= l; v[2] /= l; }
}
static float Clamp(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }

static bool Down(int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; }
static bool Edge(int vk) {
    static bool prev[256];
    bool d = Down(vk), r = d && !prev[vk];
    prev[vk] = d;
    return r;
}
// Ctrl+Shift + F10 toggle | F11 mask mode | F12 dump to log | arrows sun | PgUp/PgDn strength
static void Hotkeys() {
    bool e6 = Edge(VK_F6), e7 = Edge(VK_F7), e8 = Edge(VK_F8), eHome = Edge(VK_HOME), e9 = Edge(VK_F9), e10 = Edge(VK_F10), e11 = Edge(VK_F11), e12 = Edge(VK_F12);
    if (!(Down(VK_CONTROL) && Down(VK_SHIFT))) return;
    if (e6) g.cloudsOn = !g.cloudsOn;
    if (e7) g.hazeOn = !g.hazeOn;
    if (e8) g.autoSun = !g.autoSun;
    if (eHome) {  // look straight ahead in the cockpit, then press: aligns world azimuth to true heading
        float d = g_camHdg - g_planeHdg;
        while (d < 0.f) d += 360.f;
        g.azOff = fmodf(d, 360.f);
        Log("CALIBRATE: camHdg=%.1f planeHdg=%.1f -> azimuth_offset=%.1f (put in ini)", g_camHdg, g_planeHdg, g.azOff);
    }
    if (e9) g.depthMask = !g.depthMask;
    if (e10) g.enabled = !g.enabled;
    if (e11) g.mask = (g.mask + 1) % 3;
    if (e12) Log("DUMP enabled=%d strength=%.2f sun_elev=%.1f sun_azim=%.1f mask_mode=%d world_up_z=%d",
                 g.enabled, g.strength, g.sunElev, g.sunAzim, g.mask, g.zUp);
    bool au = g.autoSun && g_haveSun;
    float* pEl = au ? &g.elOff : &g.sunElev;
    float* pAz = au ? &g.azOff : &g.sunAzim;
    if (Down(VK_UP))    *pEl = Clamp(*pEl + 0.3f, -90.f, 90.f);
    if (Down(VK_DOWN))  *pEl = Clamp(*pEl - 0.3f, -90.f, 90.f);
    if (Down(VK_RIGHT)) *pAz = fmodf(*pAz + 0.6f + 360.f, 360.f);
    if (Down(VK_LEFT))  *pAz = fmodf(*pAz - 0.6f + 360.f, 360.f);
    if (Down(VK_PRIOR)) g.strength = Clamp(g.strength + 0.01f, 0.f, 1.f);
    if (Down(VK_NEXT))  g.strength = Clamp(g.strength - 0.01f, 0.f, 1.f);
}

// ---- overlay ----
struct Vtx { float x, y, z, rhw, u, v; };

static void DrawOverlay(IDirect3DDevice9* d) {
    Hotkeys();
    if (!g.enabled || g_failed || !g_haveView || !g_havePersp) return;

    IDirect3DSurface9* bb = 0;
    if (FAILED(d->GetBackBuffer(0, 0, D3DBACKBUFFER_TYPE_MONO, &bb)) || !bb) return;
    D3DSURFACE_DESC bd; bb->GetDesc(&bd);

    if (d != rdev || bd.Width != rW || bd.Height != rH) {
        ReleaseRes();
        if (!CreateRes(d, bd)) { g_failed = true; bb->Release(); return; }
    }

    // camera basis (world space) from the view matrix, D3D row-vector convention
    float right[3] = { g_view._11, g_view._21, g_view._31 };
    float up[3]    = { g_view._12, g_view._22, g_view._32 };
    float fwd[3]   = { g_view._13, g_view._23, g_view._33 };
    Norm(right); Norm(up); Norm(fwd);
    float tanX = 1.f / g_proj._11, tanY = 1.f / g_proj._22;

    g_camHdg = (g.zUp ? atan2f(fwd[0], fwd[1]) : atan2f(fwd[0], fwd[2])) * 57.29578f;
    if (g_camHdg < 0.f) g_camHdg += 360.f;
    float elDeg = g.sunElev, azDeg = g.sunAzim;
    if (g.autoSun && g_haveSun) { elDeg = g_calcEl + g.elOff; azDeg = g_calcAz + g.azOff; }
    float e = elDeg * 0.0174533f, a = azDeg * 0.0174533f, ce = cosf(e);
    float sun[3], wup[3];
    if (g.zUp) { sun[0] = ce * sinf(a); sun[1] = ce * cosf(a); sun[2] = sinf(e); wup[0] = 0; wup[1] = 0; wup[2] = 1; }
    else       { sun[0] = ce * sinf(a); sun[1] = sinf(e); sun[2] = ce * cosf(a); wup[0] = 0; wup[1] = 1; wup[2] = 0; }

    float K[7][4] = {
        { fwd[0],   fwd[1],   fwd[2],   tanX },
        { right[0], right[1], right[2], tanY },
        { up[0],    up[1],    up[2],    g.strength },
        { sun[0],   sun[1],   sun[2],   g.sunI },
        { g.haze,   g.exposure, 0.f,    (float)g.mask },
        { wup[0],   wup[1],   wup[2],   0.f },
        { Clamp(g_altAGL, 30.f, 20000.f), 3.0f / Clamp(g_vis, 4000.f, 120000.f) * g.hazeDensity, g.hazeMax, g.hazeStrength },
    };

    rSB->Capture();
    IDirect3DSurface9 *oldRT = 0, *oldDS = 0;
    d->GetRenderTarget(0, &oldRT);
    d->GetDepthStencilSurface(&oldDS);
    bool useDepth = g.depthMask && oldDS != 0;
    float qz = useDepth ? 1.0f : 0.0f;
    K[4][2] = useDepth ? 1.0f : 0.0f;
    bool doHaze = useDepth && g.hazeOn && g.hazeStrength > 0.001f && rPS2 != 0;
    float z0 = 1.0f;
    if (doHaze) {
        float A = g_proj._33, B = g_proj._43;
        z0 = (g.hazeZ0 > 0.f) ? g.hazeZ0 : (A + B / g.hazeMinDist);
        if (!(z0 > 0.f && z0 < 1.f)) doHaze = false;
        static bool logged;
        if (!logged) {
            logged = true;
            float nr = (A != 0.f) ? -B / A : 0.f, fr = (A != 1.f) ? A * nr / (A - 1.f) : 0.f;
            Log("haze plane: _33=%g _43=%g near=%g far=%g z0=%g enabled=%d", A, B, nr, fr, z0, (int)doHaze);
            D3DSURFACE_DESC dd; IDirect3DSurface9* ds = oldDS;
            if (ds && SUCCEEDED(ds->GetDesc(&dd))) Log("depth surface %ux%u fmt=%d", dd.Width, dd.Height, (int)dd.Format);
        }
    }

    // cloud shader constants (registers c7..c11)
    bool doClouds = g.cloudsOn && !g.zUp && rPS3 && rCloudSurf && rCloudTex && rVol && g_havePos;
    float K2[5][4] = { {0,0,0,0}, {0,0,0,0}, {0,0,0,0}, {0,0,0,0}, {0,0,0,0} };
    if (doClouds) {
        double psi = (g.autoSun && g_haveSun) ? (double)g.azOff * 0.0174532925 : 0.0;
        double wx = g_posE * cos(psi) + g_posN * sin(psi), wz = g_posN * cos(psi) - g_posE * sin(psi);
        const double PER = 48000.0;
        wx = fmod(wx, PER); if (wx < 0) wx += PER;
        wz = fmod(wz, PER); if (wz < 0) wz += PER;
        K2[0][0] = (float)wx; K2[0][1] = (float)g_altMSL; K2[0][2] = (float)wz;
        K2[1][0] = g.cloudBase; K2[1][1] = g.cloudTop; K2[1][2] = g.cloudCov; K2[1][3] = g.cloudErode;
        K2[2][0] = g.cloudSigma; K2[2][1] = g.cloudSun; K2[2][2] = 0.9f; K2[2][3] = g.cloudBright;
        K2[3][0] = 1.f / 16000.f; K2[3][1] = 1.f / 3200.f; K2[3][2] = 1.f / 48000.f;
        K2[4][0] = 1.0f; K2[4][1] = (float)rCloudW; K2[4][2] = (float)rCloudH;
    }

    if (SUCCEEDED(d->StretchRect(bb, 0, rTexSurf, 0, D3DTEXF_NONE))) {
        if (doClouds) {   // ---- pass 1: raymarch clouds at half resolution ----
            d->SetDepthStencilSurface(0);               // RT is smaller / possibly non-MSAA: no depth here
            d->SetRenderTarget(0, rCloudSurf);
            D3DVIEWPORT9 cvp = { 0, 0, rCloudW, rCloudH, 0.f, 1.f };
            d->SetViewport(&cvp);
            d->SetRenderState(D3DRS_ZENABLE, FALSE);
            d->SetRenderState(D3DRS_ZWRITEENABLE, FALSE);
            d->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
            d->SetRenderState(D3DRS_ALPHATESTENABLE, FALSE);
            d->SetRenderState(D3DRS_CULLMODE, D3DCULL_NONE);
            d->SetRenderState(D3DRS_STENCILENABLE, FALSE);
            d->SetRenderState(D3DRS_FOGENABLE, FALSE);
            d->SetRenderState(D3DRS_SCISSORTESTENABLE, FALSE);
            d->SetRenderState(D3DRS_COLORWRITEENABLE, 0xF);
            d->SetRenderState(D3DRS_SRGBWRITEENABLE, FALSE);
            d->Clear(0, 0, D3DCLEAR_TARGET, 0x00000000, 1.0f, 0);
            d->SetSamplerState(1, D3DSAMP_MINFILTER, D3DTEXF_LINEAR);
            d->SetSamplerState(1, D3DSAMP_MAGFILTER, D3DTEXF_LINEAR);
            d->SetSamplerState(1, D3DSAMP_MIPFILTER, D3DTEXF_NONE);
            d->SetSamplerState(1, D3DSAMP_ADDRESSU, D3DTADDRESS_WRAP);
            d->SetSamplerState(1, D3DSAMP_ADDRESSV, D3DTADDRESS_WRAP);
            d->SetSamplerState(1, D3DSAMP_ADDRESSW, D3DTADDRESS_WRAP);
            d->SetSamplerState(1, D3DSAMP_SRGBTEXTURE, FALSE);
            d->SetTexture(0, 0);
            d->SetTexture(1, rVol);
            d->SetVertexShader(0);
            d->SetPixelShader(rPS3);
            d->SetPixelShaderConstantF(0, &K[0][0], 7);
            d->SetPixelShaderConstantF(7, &K2[0][0], 5);
            d->SetFVF(D3DFVF_XYZRHW | D3DFVF_TEX1);
            float cw = (float)rCloudW, ch = (float)rCloudH;
            Vtx cq[4] = {
                { -0.5f, -0.5f, 0.f, 1.f, 0.f, 0.f }, { cw - 0.5f, -0.5f, 0.f, 1.f, 1.f, 0.f },
                { -0.5f, ch - 0.5f, 0.f, 1.f, 0.f, 1.f }, { cw - 0.5f, ch - 0.5f, 0.f, 1.f, 1.f, 1.f },
            };
            d->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP, 2, cq, sizeof(Vtx));
            d->SetTexture(1, 0);
            d->SetDepthStencilSurface(oldDS);
        }
        d->SetRenderTarget(0, bb);
        D3DVIEWPORT9 vp = { 0, 0, bd.Width, bd.Height, 0.f, 1.f };
        d->SetViewport(&vp);

        d->SetRenderState(D3DRS_ZENABLE, useDepth ? D3DZB_TRUE : D3DZB_FALSE);
        d->SetRenderState(D3DRS_ZWRITEENABLE, FALSE);
        d->SetRenderState(D3DRS_ZFUNC, D3DCMP_LESSEQUAL);
        d->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
        d->SetRenderState(D3DRS_ALPHATESTENABLE, FALSE);
        d->SetRenderState(D3DRS_CULLMODE, D3DCULL_NONE);
        d->SetRenderState(D3DRS_STENCILENABLE, FALSE);
        d->SetRenderState(D3DRS_FOGENABLE, FALSE);
        d->SetRenderState(D3DRS_SCISSORTESTENABLE, FALSE);
        d->SetRenderState(D3DRS_COLORWRITEENABLE, 0xF);
        d->SetRenderState(D3DRS_SRGBWRITEENABLE, FALSE);
        d->SetSamplerState(0, D3DSAMP_MINFILTER, D3DTEXF_POINT);
        d->SetSamplerState(0, D3DSAMP_MAGFILTER, D3DTEXF_POINT);
        d->SetSamplerState(0, D3DSAMP_MIPFILTER, D3DTEXF_NONE);
        d->SetSamplerState(0, D3DSAMP_ADDRESSU, D3DTADDRESS_CLAMP);
        d->SetSamplerState(0, D3DSAMP_ADDRESSV, D3DTADDRESS_CLAMP);
        d->SetSamplerState(0, D3DSAMP_SRGBTEXTURE, FALSE);

        d->SetTexture(0, rTex);
        d->SetTexture(2, doClouds ? (IDirect3DBaseTexture9*)rCloudTex : 0);
        d->SetSamplerState(2, D3DSAMP_MINFILTER, D3DTEXF_LINEAR);
        d->SetSamplerState(2, D3DSAMP_MAGFILTER, D3DTEXF_LINEAR);
        d->SetSamplerState(2, D3DSAMP_MIPFILTER, D3DTEXF_NONE);
        d->SetSamplerState(2, D3DSAMP_ADDRESSU, D3DTADDRESS_CLAMP);
        d->SetSamplerState(2, D3DSAMP_ADDRESSV, D3DTADDRESS_CLAMP);
        d->SetSamplerState(2, D3DSAMP_SRGBTEXTURE, FALSE);
        d->SetVertexShader(0);
        d->SetPixelShader(rPS);
        d->SetPixelShaderConstantF(0, &K[0][0], 7);
        d->SetPixelShaderConstantF(7, &K2[0][0], 5);
        d->SetFVF(D3DFVF_XYZRHW | D3DFVF_TEX1);

        float w = (float)bd.Width, h = (float)bd.Height;
        Vtx q[4] = {
            { -0.5f,  -0.5f, qz, 1.f, 0.f, 0.f },
            { w-0.5f, -0.5f, qz, 1.f, 1.f, 0.f },
            { -0.5f, h-0.5f, qz, 1.f, 0.f, 1.f },
            { w-0.5f, h-0.5f, qz, 1.f, 1.f, 1.f },
        };
        if (doHaze) {   // distance haze: only where the depth buffer is farther than z0 (terrain, not cockpit)
            Vtx hq[4]; memcpy(hq, q, sizeof(q));
            for (int i = 0; i < 4; i++) hq[i].z = z0;
            d->SetRenderState(D3DRS_ZFUNC, D3DCMP_LESS);
            d->SetRenderState(D3DRS_BLENDOP, D3DBLENDOP_ADD);
            d->SetRenderState(D3DRS_SEPARATEALPHABLENDENABLE, FALSE);
            d->SetRenderState(D3DRS_SRCBLEND, D3DBLEND_SRCALPHA);
            d->SetRenderState(D3DRS_DESTBLEND, D3DBLEND_INVSRCALPHA);
            d->SetRenderState(D3DRS_ALPHABLENDENABLE, TRUE);
            d->SetPixelShader(rPS2);
            d->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP, 2, hq, sizeof(Vtx));
            d->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
            d->SetRenderState(D3DRS_ZFUNC, D3DCMP_LESSEQUAL);
            d->SetPixelShader(rPS);
        }
        // sky pass last: opaque, only depth==1 pixels, samples the pre-haze copy so it also undoes haze on sky/clouds
        d->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP, 2, q, sizeof(Vtx));
    }

    d->SetRenderTarget(0, oldRT);
    d->SetDepthStencilSurface(oldDS);
    rSB->Apply();
    REL(oldRT); REL(oldDS); REL(bb);
}

// ---- inline hooks (MinHook) on the real d3d9.dll function bodies ----
// Vtable patching failed here (device vtable lives in heap, e.g. Steam overlay clones it),
// so hook the code itself: it is hit no matter which vtable copy the caller uses.
typedef HRESULT (WINAPI* PresentFn)(IDirect3DDevice9*, const RECT*, const RECT*, HWND, const RGNDATA*);
typedef HRESULT (WINAPI* ResetFn)(IDirect3DDevice9*, D3DPRESENT_PARAMETERS*);
typedef HRESULT (WINAPI* SetTransformFn)(IDirect3DDevice9*, D3DTRANSFORMSTATETYPE, const D3DMATRIX*);
typedef HRESULT (WINAPI* EndSceneFn)(IDirect3DDevice9*);
typedef HRESULT (WINAPI* SetVSCFn)(IDirect3DDevice9*, UINT, const float*, UINT);
typedef HRESULT (WINAPI* ClearFn)(IDirect3DDevice9*, DWORD, const D3DRECT*, DWORD, D3DCOLOR, float, DWORD);
typedef HRESULT (WINAPI* SetRTFn)(IDirect3DDevice9*, DWORD, IDirect3DSurface9*);
typedef HRESULT (WINAPI* DrawPFn)(IDirect3DDevice9*, D3DPRIMITIVETYPE, UINT, UINT);
typedef HRESULT (WINAPI* DrawIPFn)(IDirect3DDevice9*, D3DPRIMITIVETYPE, INT, UINT, UINT, UINT, UINT);
typedef HRESULT (WINAPI* SCPresentFn)(IDirect3DSwapChain9*, const RECT*, const RECT*, HWND, const RGNDATA*, DWORD);

#define SLOTS 4
#define DECL(NAME) static int g_n##NAME; static void* g_t##NAME[SLOTS]; static void* g_o##NAME[SLOTS];
DECL(Present) DECL(Reset) DECL(SetT) DECL(End) DECL(VSC) DECL(SCPresent) DECL(Clear) DECL(SetRT) DECL(DrawP) DECL(DrawIP)

static volatile LONG g_nPresentCalls, g_nSCPresentCalls, g_nEndCalls, g_nSetTCalls, g_nVSCCalls, g_nVscLogged;

static void DiagFrame(IDirect3DDevice9* d) {
    LONG f = InterlockedIncrement(&g_nPresentCalls);
    if (f == 1) Log("first Present: dev=%p vtable=%p", (void*)d, (void*)*(void***)d);
}

template <int N> static HRESULT WINAPI hPresent(IDirect3DDevice9* d, const RECT* a, const RECT* b, HWND c, const RGNDATA* e) {
    DiagFrame(d);
    DrawOverlay(d);
    return ((PresentFn)g_oPresent[N])(d, a, b, c, e);
}
template <int N> static HRESULT WINAPI hReset(IDirect3DDevice9* d, D3DPRESENT_PARAMETERS* p) {
    ReleaseRes(); g_failed = false;
    return ((ResetFn)g_oReset[N])(d, p);
}
template <int N> static HRESULT WINAPI hSetT(IDirect3DDevice9* d, D3DTRANSFORMSTATETYPE t, const D3DMATRIX* m) {
    InterlockedIncrement(&g_nSetTCalls);
    if (m) OnTransform(t, m);
    return ((SetTransformFn)g_oSetT[N])(d, t, m);
}
template <int N> static HRESULT WINAPI hEnd(IDirect3DDevice9* d) {
    InterlockedIncrement(&g_nEndCalls);
    return ((EndSceneFn)g_oEnd[N])(d);
}
template <int N> static HRESULT WINAPI hVSC(IDirect3DDevice9* d, UINT reg, const float* p, UINT cnt) {
    LONG e = g_nEndCalls;
    InterlockedIncrement(&g_nVSCCalls);
    if (p && cnt >= 4 && e >= 400 && e < 460 && g_nVscLogged < 900) {
        InterlockedIncrement(&g_nVscLogged);
        Log("VSC end=%ld reg=%u n=%u [%.3f %.3f %.3f %.3f | %.3f %.3f %.3f %.3f | %.3f %.3f %.3f %.3f | %.3f %.3f %.3f %.3f]",
            e, reg, cnt, p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11], p[12], p[13], p[14], p[15]);
    }
    return ((SetVSCFn)g_oVSC[N])(d, reg, p, cnt);
}
template <int N> static HRESULT WINAPI hSCPresent(IDirect3DSwapChain9* sc, const RECT* a, const RECT* b, HWND c, const RGNDATA* e, DWORD f) {
    InterlockedIncrement(&g_nSCPresentCalls);
    return ((SCPresentFn)g_oSCPresent[N])(sc, a, b, c, e, f);
}

// ---- draw-call sequence log (one frame, to locate where the sky is drawn) ----
static volatile LONG g_nSeq;
static bool SeqOn() { return g_nPresentCalls == 300 && g_nSeq < 260; }

static void DescribeState(IDirect3DDevice9* d, char* buf, size_t n) {
    IDirect3DSurface9* rt = 0; D3DSURFACE_DESC sd; memset(&sd, 0, sizeof(sd));
    if (SUCCEEDED(d->GetRenderTarget(0, &rt)) && rt) rt->GetDesc(&sd);
    DWORD z = 9, zw = 9, zf = 9, ab = 9;
    d->GetRenderState(D3DRS_ZENABLE, &z); d->GetRenderState(D3DRS_ZWRITEENABLE, &zw);
    d->GetRenderState(D3DRS_ZFUNC, &zf);  d->GetRenderState(D3DRS_ALPHABLENDENABLE, &ab);
    IDirect3DPixelShader9* ps = 0; d->GetPixelShader(&ps);
    IDirect3DVertexShader9* vs = 0; d->GetVertexShader(&vs);
    IDirect3DBaseTexture9* t0 = 0; d->GetTexture(0, &t0);
    D3DSURFACE_DESC td; memset(&td, 0, sizeof(td));
    if (t0 && t0->GetType() == D3DRTYPE_TEXTURE) ((IDirect3DTexture9*)t0)->GetLevelDesc(0, &td);
    _snprintf(buf, n, "rt=%p %ux%u z=%lu zw=%lu zf=%lu ab=%lu ps=%p vs=%p tex0=%p %ux%u fmt=%d",
              (void*)rt, sd.Width, sd.Height, z, zw, zf, ab, (void*)ps, (void*)vs, (void*)t0, td.Width, td.Height, (int)td.Format);
    buf[n - 1] = 0;
    REL(rt); REL(ps); REL(vs); REL(t0);
}

template <int N> static HRESULT WINAPI hClear(IDirect3DDevice9* d, DWORD cnt, const D3DRECT* r, DWORD fl, D3DCOLOR c, float z, DWORD st) {
    if (SeqOn()) { LONG k = InterlockedIncrement(&g_nSeq); Log("#%ld CLEAR cnt=%u flags=0x%x color=%08x z=%.2f st=%u", k, cnt, fl, (unsigned)c, z, st); }
    return ((ClearFn)g_oClear[N])(d, cnt, r, fl, c, z, st);
}
template <int N> static HRESULT WINAPI hSetRT(IDirect3DDevice9* d, DWORD idx, IDirect3DSurface9* s) {
    if (SeqOn()) {
        LONG k = InterlockedIncrement(&g_nSeq);
        D3DSURFACE_DESC sd; memset(&sd, 0, sizeof(sd)); if (s) s->GetDesc(&sd);
        Log("#%ld SETRT idx=%u surf=%p %ux%u fmt=%d", k, idx, (void*)s, sd.Width, sd.Height, (int)sd.Format);
    }
    return ((SetRTFn)g_oSetRT[N])(d, idx, s);
}
template <int N> static HRESULT WINAPI hDrawP(IDirect3DDevice9* d, D3DPRIMITIVETYPE t, UINT sv, UINT pc) {
    if (SeqOn()) {
        LONG k = InterlockedIncrement(&g_nSeq); char b[300]; DescribeState(d, b, sizeof(b));
        Log("#%ld DRAW type=%d start=%u prims=%u %s", k, (int)t, sv, pc, b);
    }
    return ((DrawPFn)g_oDrawP[N])(d, t, sv, pc);
}
template <int N> static HRESULT WINAPI hDrawIP(IDirect3DDevice9* d, D3DPRIMITIVETYPE t, INT bvi, UINT minv, UINT nv, UINT si, UINT pc) {
    if (SeqOn()) {
        LONG k = InterlockedIncrement(&g_nSeq); char b[300]; DescribeState(d, b, sizeof(b));
        Log("#%ld DRAWI type=%d base=%d minV=%u nV=%u start=%u prims=%u %s", k, (int)t, bvi, minv, nv, si, pc, b);
    }
    return ((DrawIPFn)g_oDrawIP[N])(d, t, bvi, minv, nv, si, pc);
}

static bool AddHook(void* target, void* detour, void** orig, const char* name) {
    MH_STATUS st = MH_CreateHook(target, detour, orig);
    if (st != MH_OK) { Log("  hook %s target=%p CREATE failed: %s", name, target, MH_StatusToString(st)); return false; }
    st = MH_EnableHook(target);
    Log("  hook %s target=%p enable: %s", name, target, MH_StatusToString(st));
    return st == MH_OK;
}

#define INSTALL(NAME) \
static void Install##NAME(void* t) { \
    if (!t) return; \
    for (int i = 0; i < g_n##NAME; i++) if (g_t##NAME[i] == t) return; \
    void* det = 0; \
    switch (g_n##NAME) { \
    case 0: det = (void*)&h##NAME<0>; break; case 1: det = (void*)&h##NAME<1>; break; \
    case 2: det = (void*)&h##NAME<2>; break; case 3: det = (void*)&h##NAME<3>; break; \
    default: Log("  no free slot for %s", #NAME); return; } \
    int n = g_n##NAME; \
    if (AddHook(t, det, &g_o##NAME[n], #NAME)) { g_t##NAME[n] = t; g_n##NAME++; } \
}
INSTALL(Present) INSTALL(Reset) INSTALL(SetT) INSTALL(End) INSTALL(VSC) INSTALL(SCPresent) INSTALL(Clear) INSTALL(SetRT) INSTALL(DrawP) INSTALL(DrawIP)

static void LogModules() {
    HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPMODULE, GetCurrentProcessId());
    if (snap == INVALID_HANDLE_VALUE) { Log("module snapshot failed"); return; }
    MODULEENTRY32 me; me.dwSize = sizeof(me);
    int total = 0;
    if (Module32First(snap, &me)) {
        do {
            total++;
            char low[MAX_PATH]; int i = 0;
            for (; me.szModule[i] && i < MAX_PATH - 1; i++) low[i] = (char)tolower((unsigned char)me.szModule[i]);
            low[i] = 0;
            if (strstr(low, "d3d") || strstr(low, "dxgi") || strstr(low, "dxvk") || strstr(low, "reshade") ||
                strstr(low, "overlay") || strstr(low, "voodoo") || strstr(low, "opengl") || strstr(low, "vulkan"))
                Log("module %s  %s", me.szModule, me.szExePath);
        } while (Module32Next(snap, &me));
    }
    CloseHandle(snap);
    Log("modules total=%d", total);
}

static DWORD WINAPI StatsThread(LPVOID) {
    for (int t = 1; t <= 24; t++) {
        Sleep(5000);
        Log("t=%ds present=%ld scPresent=%ld endscene=%ld setT=%ld vsc=%ld", t * 5,
            g_nPresentCalls, g_nSCPresentCalls, g_nEndCalls, g_nSetTCalls, g_nVSCCalls);
        if (t == 3) LogModules();
    }
    return 0;
}

// ---- SimConnect (loaded dynamically; no SDK needed) -> real sun position ----
typedef HRESULT (WINAPI* SC_OpenFn)(HANDLE*, const char*, HWND, DWORD, HANDLE, DWORD);
typedef HRESULT (WINAPI* SC_CloseFn)(HANDLE);
typedef HRESULT (WINAPI* SC_AddFn)(HANDLE, DWORD, const char*, const char*, DWORD, float, DWORD);
typedef HRESULT (WINAPI* SC_ReqFn)(HANDLE, DWORD, DWORD, DWORD, DWORD, DWORD, DWORD, DWORD, DWORD);
typedef HRESULT (WINAPI* SC_NextFn)(HANDLE, void**, DWORD*);

static HMODULE LoadSimConnect() {
    HMODULE m = LoadLibraryA("SimConnect.dll");
    if (m) { Log("SimConnect.dll loaded via default search"); return m; }
    Log("SimConnect.dll default search failed (err %lu), looking in WinSxS", GetLastError());
    char win[MAX_PATH]; GetWindowsDirectoryA(win, MAX_PATH);
    char pat[MAX_PATH]; _snprintf(pat, MAX_PATH, "%s\\WinSxS\\x86_microsoft.flightsimulator.simconnect*", win);
    WIN32_FIND_DATAA fd; char best[MAX_PATH] = "";
    HANDLE h = FindFirstFileA(pat, &fd);
    if (h != INVALID_HANDLE_VALUE) {
        do { if (strcmp(fd.cFileName, best) > 0) strcpy(best, fd.cFileName); } while (FindNextFileA(h, &fd));
        FindClose(h);
    }
    if (!best[0]) { Log("no WinSxS simconnect folder found"); return 0; }
    char path[MAX_PATH]; _snprintf(path, MAX_PATH, "%s\\WinSxS\\%s\\SimConnect.dll", win, best);
    m = LoadLibraryA(path);
    Log("LoadLibrary(%s) -> %p (err %lu)", path, (void*)m, m ? 0 : GetLastError());
    return m;
}

// NOAA solar position. day = day of year, hrs = UTC hours, lat/lon degrees (east +).
static void SunPos(double day, double hrs, double lat, double lon, double* el, double* az) {
    const double PI = 3.14159265358979;
    double gam = 2.0 * PI / 365.0 * (day - 1.0 + (hrs - 12.0) / 24.0);
    double eq = 229.18 * (0.000075 + 0.001868 * cos(gam) - 0.032077 * sin(gam) - 0.014615 * cos(2 * gam) - 0.040849 * sin(2 * gam));
    double dec = 0.006918 - 0.399912 * cos(gam) + 0.070257 * sin(gam) - 0.006758 * cos(2 * gam) + 0.000907 * sin(2 * gam)
               - 0.002697 * cos(3 * gam) + 0.00148 * sin(3 * gam);
    double tst = hrs * 60.0 + eq + 4.0 * lon;
    double ha = tst / 4.0 - 180.0;
    double la = lat * PI / 180.0;
    double cz = sin(la) * sin(dec) + cos(la) * cos(dec) * cos(ha * PI / 180.0);
    if (cz > 1) cz = 1; if (cz < -1) cz = -1;
    double z = acos(cz), sz = sin(z);
    *el = 90.0 - z * 180.0 / PI;
    if (sz < 1e-6) { *az = 180.0; return; }
    double c = (sin(la) * cz - sin(dec)) / (cos(la) * sz);
    if (c > 1) c = 1; if (c < -1) c = -1;
    double a = acos(c) * 180.0 / PI;
    *az = (ha > 0) ? fmod(a + 180.0, 360.0) : fmod(540.0 - a, 360.0);
}

static DWORD WINAPI SimThread(LPVOID) {
    HANDLE h = 0;
    SC_OpenFn pOpen = 0; SC_CloseFn pClose = 0; SC_AddFn pAdd = 0; SC_ReqFn pReq = 0; SC_NextFn pNext = 0;
    int fails = 0, updates = 0;
    for (;;) {
        if (!h) {
            if (!pOpen) {
                HMODULE m = LoadSimConnect();
                if (m) {
                    pOpen  = (SC_OpenFn)GetProcAddress(m, "SimConnect_Open");
                    pClose = (SC_CloseFn)GetProcAddress(m, "SimConnect_Close");
                    pAdd   = (SC_AddFn)GetProcAddress(m, "SimConnect_AddToDataDefinition");
                    pReq   = (SC_ReqFn)GetProcAddress(m, "SimConnect_RequestDataOnSimObject");
                    pNext  = (SC_NextFn)GetProcAddress(m, "SimConnect_GetNextDispatch");
                    Log("SimConnect exports: open=%p close=%p add=%p req=%p next=%p",
                        (void*)pOpen, (void*)pClose, (void*)pAdd, (void*)pReq, (void*)pNext);
                    if (!pOpen || !pAdd || !pReq || !pNext) pOpen = 0;
                }
                if (!pOpen) { if (fails++ < 3) Log("SimConnect unavailable, retrying"); Sleep(5000); continue; }
            }
            HRESULT hr = pOpen(&h, "SkyScatter", 0, 0, 0, 0);
            if (FAILED(hr) || !h) { h = 0; if (fails++ < 3) Log("SimConnect_Open failed 0x%08x, retrying", (unsigned)hr); Sleep(3000); continue; }
            const char* names[5] = { "ZULU TIME", "ZULU DAY OF YEAR", "PLANE LATITUDE", "PLANE LONGITUDE", "PLANE HEADING DEGREES TRUE" };
            const char* units[5] = { "seconds", "number", "degrees", "degrees", "degrees" };
            for (int i = 0; i < 5; i++) {
                HRESULT r = pAdd(h, 1, names[i], units[i], 4 /*FLOAT64*/, 0.0f, 0xFFFFFFFF);
                if (FAILED(r)) Log("AddToDataDefinition %s failed 0x%08x", names[i], (unsigned)r);
            }
            HRESULT r = pReq(h, 1, 1, 0 /*user aircraft*/, 4 /*PERIOD_SECOND*/, 0, 0, 0, 0);
            Log("SimConnect connected, request -> 0x%08x", (unsigned)r);
            pAdd(h, 2, "PLANE ALT ABOVE GROUND", "meters", 4, 0.0f, 0xFFFFFFFF);
            pAdd(h, 2, "AMBIENT VISIBILITY", "meters", 4, 0.0f, 0xFFFFFFFF);
            r = pReq(h, 2, 2, 0, 4, 0, 0, 0, 0);
            Log("SimConnect haze request -> 0x%08x", (unsigned)r);
            pAdd(h, 3, "PLANE LATITUDE", "degrees", 4, 0.0f, 0xFFFFFFFF);
            pAdd(h, 3, "PLANE LONGITUDE", "degrees", 4, 0.0f, 0xFFFFFFFF);
            pAdd(h, 3, "PLANE ALTITUDE", "meters", 4, 0.0f, 0xFFFFFFFF);
            r = pReq(h, 3, 3, 0, 2 /*VISUAL_FRAME*/, 0, 0, 0, 0);
            Log("SimConnect position request -> 0x%08x", (unsigned)r);
        }
        void* pd = 0; DWORD cb = 0;
        int got = 0;
        while (SUCCEEDED(pNext(h, &pd, &cb)) && pd) {
            got++;
            DWORD* hd = (DWORD*)pd;       // dwSize, dwVersion, dwID
            DWORD id = hd[2];
            if (id == 8 /*SIMOBJECT_DATA*/ && hd[3] == 1) {
                double v[5];
                memcpy(v, (BYTE*)pd + 40, sizeof(v));
                double el, az;
                SunPos(v[1], v[0] / 3600.0, v[2], v[3], &el, &az);
                g_calcEl = (float)el; g_calcAz = (float)az; g_planeHdg = (float)v[4]; g_haveSun = true;
                if (updates == 0 || updates % 10 == 0)
                    Log("sun: zulu=%.0fs day=%.0f lat=%.3f lon=%.3f -> el=%.1f az=%.1f | planeHdg=%.1f camHdg=%.1f",
                        v[0], v[1], v[2], v[3], el, az, v[4], (float)g_camHdg);
                updates++;
            } else if (id == 8 && hd[3] == 2 && hd[0] >= 40 + 16) {
                double v[2]; memcpy(v, (BYTE*)pd + 40, sizeof(v));
                g_altAGL = (float)v[0];
                if (v[1] > 100.0) g_vis = (float)v[1];
                static int hl = 0;
                if (hl++ % 10 == 0) Log("haze inputs: altAGL=%.0f m  visibility=%.0f m", v[0], v[1]);
            } else if (id == 8 && hd[3] == 3 && hd[0] >= 40 + 24) {
                double v[3]; memcpy(v, (BYTE*)pd + 40, sizeof(v));
                static bool have0 = false; static double lat0, lon0;
                if (!have0) { have0 = true; lat0 = v[0]; lon0 = v[1]; Log("position origin lat=%.5f lon=%.5f", lat0, lon0); }
                g_posE = (v[1] - lon0) * 111320.0 * cos(lat0 * 0.0174532925);
                g_posN = (v[0] - lat0) * 110574.0;
                g_altMSL = v[2];
                g_havePos = true;
            } else if (id == 1) {
                Log("SimConnect exception id=%lu", (unsigned long)hd[3]);
            } else if (id == 3) {
                Log("SimConnect: sim quit");
                if (pClose) pClose(h);
                h = 0; g_haveSun = false;
                break;
            }
        }
        Sleep(got ? 4 : 100);
    }
    return 0;
}

static DWORD WINAPI InitThread(LPVOID) {
    LoadCfg();
    Log("config: enabled=%d strength=%.2f sun_elev=%.1f sun_azim=%.1f mask=%d zUp=%d",
        g.enabled, g.strength, g.sunElev, g.sunAzim, g.mask, g.zUp);

    HMODULE d3d9 = LoadLibraryA("d3d9.dll");
    char d3dPath[MAX_PATH] = "";
    if (d3d9) GetModuleFileNameA(d3d9, d3dPath, MAX_PATH);
    Log("d3d9.dll = %s (base %p)", d3dPath, (void*)d3d9);
    typedef IDirect3D9* (WINAPI* CreateFn)(UINT);
    CreateFn create = d3d9 ? (CreateFn)GetProcAddress(d3d9, "Direct3DCreate9") : 0;
    if (!create) { Log("Direct3DCreate9 not found"); return 0; }

    MH_STATUS ms = MH_Initialize();
    Log("MH_Initialize: %s", MH_StatusToString(ms));
    if (ms != MH_OK && ms != MH_ERROR_ALREADY_INITIALIZED) return 0;

    IDirect3D9* d3d = create(D3D_SDK_VERSION);
    if (!d3d) { Log("Direct3DCreate9 failed"); return 0; }

    HWND w = CreateWindowExA(0, "STATIC", "ss", WS_OVERLAPPED, 0, 0, 8, 8, 0, 0, g_mod, 0);

    const DWORD vps[3] = { D3DCREATE_HARDWARE_VERTEXPROCESSING, D3DCREATE_SOFTWARE_VERTEXPROCESSING,
                           D3DCREATE_MIXED_VERTEXPROCESSING };
    DWORD list[8]; int nl = 0;
    for (int i = 0; i < 3; i++) {
        list[nl++] = vps[i];
        list[nl++] = vps[i] | D3DCREATE_MULTITHREADED;
    }
    list[nl++] = D3DCREATE_HARDWARE_VERTEXPROCESSING | D3DCREATE_PUREDEVICE;
    list[nl++] = D3DCREATE_HARDWARE_VERTEXPROCESSING | D3DCREATE_PUREDEVICE | D3DCREATE_MULTITHREADED;

    bool scDone = false;
    for (int n = 0; n < nl; n++) {
        D3DPRESENT_PARAMETERS pp = {};
        pp.Windowed = TRUE;
        pp.SwapEffect = D3DSWAPEFFECT_DISCARD;
        pp.BackBufferFormat = D3DFMT_UNKNOWN;
        pp.BackBufferWidth = 8; pp.BackBufferHeight = 8;
        pp.hDeviceWindow = w;
        IDirect3DDevice9* dev = 0;
        HRESULT hr = d3d->CreateDevice(D3DADAPTER_DEFAULT, D3DDEVTYPE_HAL, w, list[n], &pp, &dev);
        if (FAILED(hr) || !dev) { Log("variant flags=0x%x failed 0x%08x", (unsigned)list[n], (unsigned)hr); continue; }
        void** vt = *(void***)dev;
        Log("variant flags=0x%x ok vtable=%p Present=%p Reset=%p SetTransform=%p EndScene=%p SetVSC=%p",
            (unsigned)list[n], (void*)vt, vt[17], vt[16], vt[44], vt[42], vt[94]);
        InstallPresent(vt[17]);
        InstallReset(vt[16]);
        InstallSetT(vt[44]);
        InstallEnd(vt[42]);
        InstallVSC(vt[94]);
        InstallClear(vt[43]);
        InstallSetRT(vt[37]);
        InstallDrawP(vt[81]);
        InstallDrawIP(vt[82]);
        if (!scDone) {
            IDirect3DSwapChain9* sc = 0;
            if (SUCCEEDED(dev->GetSwapChain(0, &sc)) && sc) {
                void** sv = *(void***)sc;
                Log("swapchain vtable=%p Present=%p", (void*)sv, sv[3]);
                InstallSCPresent(sv[3]);
                sc->Release();
                scDone = true;
            }
        }
        dev->Release();
    }
    d3d->Release();
    if (w) DestroyWindow(w);
    Log("init done: hooks Present=%d Reset=%d SetT=%d End=%d VSC=%d SCPresent=%d",
        g_nPresent, g_nReset, g_nSetT, g_nEnd, g_nVSC, g_nSCPresent);
    CreateThread(0, 0, StatsThread, 0, 0, 0);
    CreateThread(0, 0, SimThread, 0, 0, 0);
    return 0;
}

// ---- FSX DLL.XML entry points ----
extern "C" __declspec(dllexport) void DLLStart(void) {
    CreateThread(0, 0, InitThread, 0, 0, 0);
}
extern "C" __declspec(dllexport) void DLLStop(void) {
    Log("DLLStop (hooks left in place)");
}

BOOL WINAPI DllMain(HINSTANCE h, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) {
        g_mod = h;
        DisableThreadLibraryCalls(h);
        GetModuleFileNameA(h, g_dir, MAX_PATH);
        char* s = strrchr(g_dir, '\\'); if (s) *s = 0;
        sprintf(g_ini, "%s\\skyscatter.ini", g_dir);
        char lp[MAX_PATH]; sprintf(lp, "%s\\skyscatter.log", g_dir);
        g_log = fopen(lp, "w");
        Log("SkyScatter v0.4.0 loaded");
    }
    return TRUE;
}
