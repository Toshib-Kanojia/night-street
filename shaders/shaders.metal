// Night Street — Metal shaders (compiled at runtime).
//
//  1  G-buffer   geometry → albedo/roughness, normal/metallic, emissive, motion, depth
//  2  Lighting   moon + sky + every town light (world-space light grid) + headlights,
//                with hardware ray-traced shadows and reflections
//  3  MetalFX    temporal upscale (done by the renderer, between 2 and 4)
//  4  Bloom      down/up-sample chain
//  5  Post       tone map + grade
//
// evalSurface() is shared by the rasteriser and by ray-traced hits, so reflections
// show the same windows, signs and wet asphalt as the direct view.
#include <metal_stdlib>
using namespace metal;
using namespace raytracing;

struct Spot { float4 posRange; float4 dirCos; float4 color; };
struct Uniforms {
  float4x4 viewProj;       // jittered
  float4x4 viewProjNoJ;    // un-jittered, this frame
  float4x4 prevViewProj;   // un-jittered, last frame
  float4x4 invViewProj;    // inverse of the jittered matrix
  float4 camPos;    // xyz, time
  float4 moonDir;   // xyz, wetness
  float4 grid;      // x0, z0, cellSize, exposure
  float4 gridDim;   // nx, nz, maxLightsPerCell, spotCount
  float4 screen;    // renderW, renderH, frameIndex, rayTracing on/off
  Spot spots[8];
  float4 lens;      // focus distance, depth-of-field strength, motion-blur strength, unused
  float4 grade;     // photo mode: exposure, contrast, saturation, vignette
  float4 grade2;    // photo mode: colour temperature, filter, brightness, sepia
  float4 env[12];   // time of day, weather and season (weather.cpp fills these: see the E_ names below)
};
#define E_SUN  u.env[0]    // where the sun is, w = how much of its disc shows
#define E_MOON u.env[1]    // where the moon is, w = how much of the night sky shows (1 = full night)
#define E_KEY  u.env[2]    // colour of the key light (sun or moon; its direction is moonDir), w = lamps on
#define E_ZEN  u.env[3]    // day and twilight sky overhead, w = stars
#define E_HOR  u.env[4]    // the same at the horizon, w = cloud cover
#define E_AMB  u.env[5]    // skylight on the ground, w = how many of the evening's windows are still lit
#define E_FOG  u.env[6]    // haze colour, w = haze density (1 = a clear night)
#define E_WX   u.env[7]    // puddle level, lying snow, season (0 spring .. 3 winter), lightning
#define E_TWI  u.env[8]    // glow over the setting or rising sun, w = low fog
#define E_WX2  u.env[9]    // petals or leaves on the ground, bearing of the storm, wheel tracks drying, rain rings
#define E_GEO  u.env[10]   // z of the shore, the town's glow, how bright the mountains stand, daylight
struct Light { float4 posRadius; float4 color; };
struct Instance { float4x4 model; float4x4 prev; float4 tint; float4 fx; float4 fx2; float4 fx3; };
struct RVertex { packed_float3 p; packed_char4 nm; packed_uchar4 col; packed_uchar4 emi; packed_float2 uv; };
struct RTInst { uint firstIndex; uint instance; };

// ---------------------------------------------------------------- helpers
static float hash21(float2 p) { return fract(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
static float hash31(float3 p) { return fract(sin(dot(p, float3(12.9898, 78.233, 45.164))) * 43758.5453); }
static float vnoise(float2 p) {
  float2 i = floor(p), f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash21(i), hash21(i + float2(1, 0)), f.x), mix(hash21(i + float2(0, 1)), hash21(i + float2(1, 1)), f.x), f.y);
}
static float fbm(float2 p) { return vnoise(p) * 0.55 + vnoise(p * 2.1) * 0.3 + vnoise(p * 4.3) * 0.15; }
static float3 hue(float h) { return 0.5 + 0.5 * cos(6.2831 * (h + float3(0.0, 0.33, 0.67))); }

// ---------------------------------------------------------------- materials
struct Surface { float3 albedo; float rough; float metal; float3 emi; float3 N; float alpha; };

// photo detail (Poly Haven CC0), brightness-normalised so vertex colours still set the hue
static float3 photo(texture2d_array<float> photos, float2 uv, int layer, float lod) {
  constexpr sampler psmp(filter::linear, mip_filter::linear, address::repeat, max_anisotropy(8));
  float3 c = lod < 0.0 ? photos.sample(psmp, uv, layer).rgb : photos.sample(psmp, uv, layer, level(lod)).rgb;
  return c * 2.0;
}
// the material library (Poly Haven CC0): colour, and normal xy + roughness + (ambient occlusion | metal flag) per layer.
// Surfaces are mapped by where they are in the world, so a wall needs no texture coordinates of its own.
struct Pbr { float3 albedo; float rough; float metal; float ao; float3 N; };
static Pbr pbr(texture2d_array<float> matA, texture2d_array<float> matN, float3 P, float3 N, int layer, float tpm, float lod) {
  constexpr sampler ms(filter::linear, mip_filter::linear, address::repeat, max_anisotropy(8));
  float3 T = N.y > 0.7 ? normalize(float3(1, 0, 0) - N * N.x) : normalize(cross(float3(0, 1, 0), N) + float3(1e-4, 0, 0));
  float3 B = cross(N, T);
  float2 uv = (N.y > 0.7 ? P.xz : float2(dot(P, T), -dot(P, B))) * tpm;
  float4 a = lod < 0.0 ? matA.sample(ms, uv, layer) : matA.sample(ms, uv, layer, level(lod));
  float4 n = lod < 0.0 ? matN.sample(ms, uv, layer) : matN.sample(ms, uv, layer, level(lod));
  Pbr m;
  m.albedo = a.rgb; m.rough = clamp(n.b, 0.04, 1.0);
  m.metal = step(0.5, n.a); m.ao = saturate((n.a - 0.5 * m.metal) * 2.0);
  float2 t = n.rg * 2.0 - 1.0;
  m.N = normalize(T * t.x + B * t.y + N * sqrt(saturate(1.0 - dot(t, t))) );
  return m;
}
// water beading on bodywork and glass: one bead per cell of the car's own surface coordinates, each a small lens
static float3 beads(float2 uv, float3 N, float amount, float lod, thread float &mask) {
  mask = 0.0;
  if (lod >= 0.0 || amount <= 0.0 || N.y < 0.15) return N;
  float2 g = uv * 70.0, c = floor(g), f = fract(g) - 0.5;
  float h = hash21(c);
  float2 d = f - (float2(hash21(c + 3.1), hash21(c + 7.7)) - 0.5) * 0.45;
  float r = 0.10 + 0.22 * h, l = length(d);
  mask = step(0.5, h) * smoothstep(r, r * 0.55, l) * amount * smoothstep(0.15, 0.5, N.y);
  float3 T = normalize(cross(N, float3(0.0, 0.0, 1.0)) + float3(1e-4, 0, 0)), B = cross(N, T);
  return normalize(N + (T * d.x + B * d.y) * (mask * 2.2 / max(r, 1e-3)));
}
// ---- weather and season on the ground ----
// the lines the traffic drives: 1 on a wheel track, 0 between them (road ribbons carry their own cross-section: uv = metres from the centre line, half width)
static float wheelTrack(float2 uv, float3 P) {
  if (uv.y < 1.0) return 0.0;
  float lw = uv.y > 6.0 ? uv.y * 0.5 : uv.y;
  float q = (fract(abs(uv.x) / lw) - 0.5) * lw;
  return smoothstep(0.55, 0.16, abs(abs(q) - 0.80)) * (0.6 + 0.4 * vnoise(P.xz * float2(0.7, 0.7) + 3.0));
}
// petals (spring) or leaves (autumn) lying where the wind and the gutters have gathered them
static float3 groundLitter(float3 albedo, int mat, float3 P, float2 uv, float lod, constant Uniforms &u) {
  float amt = E_WX2.x;
  bool road = mat == 2 && uv.y > 1.0, leaves = E_WX.z > 1.5;
  float kerb = road ? smoothstep(uv.y - 1.7, uv.y - 0.2, abs(uv.x)) : mat == 3 ? 0.35 : 0.0;
  float dens = saturate(kerb * 0.8 + smoothstep(0.5, 0.78, fbm(P.xz * 0.11 + 4.0)) * 0.5 + 0.03) * amt;
  if (road) dens *= 1.0 - 0.85 * wheelTrack(uv, P);
  float sc = leaves ? 7.0 : 15.0;
  float2 g = P.xz * sc, c = floor(g);
  float hh = hash21(c), ang = hh * 40.0;
  float2 f = fract(g) - 0.5 - (float2(hash21(c + 1.7), hash21(c + 5.3)) - 0.5) * 0.5;
  f = float2(f.x * cos(ang) - f.y * sin(ang), f.x * sin(ang) + f.y * cos(ang));
  float fleck = step(1.0 - dens * 0.9, hh) * smoothstep(0.30, 0.20, length(f * float2(1.0, 1.7)));
  float far = lod >= 0.0 ? 1.0 : smoothstep(5.0, 18.0, length(P - u.camPos.xyz));     // single petals close to; a pale wash further off
  float cover = mix(fleck, dens * 0.30, far);
  float3 pc = leaves ? mix(float3(0.30, 0.10, 0.02), float3(0.42, 0.26, 0.04), fract(hh * 7.0)) : float3(0.50, 0.31, 0.37) * (0.8 + 0.4 * fract(hh * 7.0));
  return mix(albedo, pc, cover);
}
// snow lying on whatever faces the sky
static void snowCover(thread float3 &albedo, thread float &rough, thread float &metal, thread float3 &N, thread float3 &emi, int mat, float3 P, float3 N0, float2 uv, constant Uniforms &u) {
  float sn = E_WX.y;
  bool takes = mat == 1 || mat == 2 || mat == 3 || mat == 4 || mat == 5 || mat == 16 || mat == 18 || mat == 25;
  if (!takes || N0.y < 0.3) return;
  float cover = smoothstep(0.3, 0.75, N0.y) * smoothstep(0.0, 0.35, sn * 1.35 - fbm(P.xz * 0.33 + 9.0) * 0.5);
  float hill = smoothstep(2.0, 7.0, P.y);
  if (mat == 2) {
    // in town the traffic keeps the lanes black and leaves slush between them and along the kerbs; on the mountain it lies, with two dark tracks
    float trk = wheelTrack(uv, P);
    float kerb = uv.y > 1.0 ? smoothstep(uv.y - 1.5, uv.y - 0.3, abs(uv.x)) : smoothstep(0.45, 0.7, fbm(P.xz * 0.2));
    cover *= mix(max(kerb, 0.22 * (1.0 - trk) * smoothstep(0.4, 0.65, fbm(P.xz * 0.5))), 1.0 - 0.8 * trk, hill);
  } else if (mat == 4) cover *= mix(0.12, 0.85, hill);
  else if (mat == 3) cover *= 0.45 + 0.55 * smoothstep(0.35, 0.6, fbm(P.xz * 1.3 + 2.0));   // trodden pavements
  albedo = mix(albedo, float3(0.62, 0.66, 0.72) * (0.88 + 0.12 * vnoise(P.xz * 2.7)), cover);
  rough = mix(rough, 0.8, cover); metal *= 1.0 - cover; emi *= 1.0 - cover;
  N = normalize(mix(N, N0, cover * 0.85));
}
// trees through the year: c is the leaf or bark colour from the picture, top is how much this bit faces the sky
static float3 seasonFoliage(float3 c, float3 P, float top, constant Uniforms &u) {
  int se = int(E_WX.z + 0.5);
  if (se == 0) return c;
  float leaf = saturate((c.g - max(c.r, c.b)) * 5.0 / max(c.g, 0.02));        // green things only: bark keeps its colour
  float h = hash21(floor(P.xz / 6.0)), l = dot(c, float3(0.3, 0.55, 0.15));
  if (se == 1) return c * mix(float3(1.0), float3(0.82, 0.98, 0.78), leaf);    // summer: full, dark green
  if (se == 2) {                                                               // autumn: each tree turns in its own time
    float3 t = h < 0.28 ? float3(1.9, 1.25, 0.22) : h < 0.6 ? float3(1.9, 0.72, 0.16) : h < 0.82 ? float3(1.5, 0.30, 0.14) : float3(0.9, 1.1, 0.5);
    return mix(c, l * t, leaf * 0.88);
  }
  c = mix(c, l * float3(0.62, 0.56, 0.46), leaf * 0.7);                         // winter: what is left has gone dull, and carries snow
  return mix(c, float3(0.60, 0.64, 0.70), E_WX.y * top * smoothstep(0.25, 0.6, vnoise(P.xz * 1.6 + P.y * 0.9)));
}
// Retro-reflection: glass beads in road paint, studs and plates send light back toward its source. Seen from near the lamps (the driver,
// or a camera riding behind the car) they shine far beyond where the beam seems to end; seen from the side they stay dull.
static float retroLight(float3 P, constant Uniforms &u) {
  float r = 0.0; int n = int(u.gridDim.w); float3 toCam = normalize(u.camPos.xyz - P);
  for (int i = 0; i < n; ++i) {
    Spot sp = u.spots[i];
    float3 d = sp.posRange.xyz - P; float d2 = dot(d, d), reach = sp.posRange.w * 3.2;
    if (d2 > reach * reach) continue;
    float3 l = d * rsqrt(max(d2, 1e-4));
    float cone = smoothstep(sp.dirCos.w - 0.10, sp.dirCos.w + 0.12, dot(-l, sp.dirCos.xyz));
    float back = pow(max(dot(toCam, l), 0.0), 90.0);
    r += cone * back * dot(sp.color.rgb, float3(0.33)) / (1.0 + d2 * 0.0016) * (1.0 - smoothstep(reach * 0.75, reach, sqrt(d2)));
  }
  return r;
}

static Surface evalSurface(int mat, float3 P, float3 N, float3 albedo, float rough, float3 emi, float2 uv, float time, float wet, texture2d<float> atlas, texture2d_array<float> photos,
                           texture2d_array<float> matA, texture2d_array<float> matN, float lod, constant Uniforms &u) {
  constexpr sampler asmp(filter::linear, mip_filter::linear, address::clamp_to_edge);
  float in_rough = rough;
  Surface s;
  float metal = 0.0, alpha = 1.0;
  const float3 N0 = N;
  if (mat == 1 && uv.x >= 0.5) {
    // a building wall from the material library, with windows laid out by the building's type (uv.x = layer + 1, uv.y = style + tiles per metre / 4)
    int style = int(floor(uv.y + 1e-3));
    Pbr m = pbr(matA, matN, P, N, int(uv.x - 0.5), fract(uv.y) * 4.0, lod);
    float3 Ng = N;
    albedo *= m.albedo * 1.9 * mix(0.75, 1.0, m.ao); rough = m.rough; metal = m.metal; N = m.N;
    if (abs(Ng.y) < 0.5) {
      float3 T = normalize(cross(float3(0, 1, 0), Ng) + float3(1e-4, 0, 0));
      float uu = dot(P, T);
      // rain streaks under each floor line, grime near the pavement
      albedo *= 1.0 - 0.30 * smoothstep(0.45, 0.8, fbm(float2(uu * 2.6, P.y * 0.11))) * (0.35 + 0.65 * fract(P.y / 3.1));
      albedo *= mix(0.6, 1.0, smoothstep(0.0, 1.6, P.y));
      float fy = P.y / 3.1, fl = floor(fy), fv = fract(fy);
      // bay width, and the window's place in its bay, by type
      float bay = style == 1 ? 1.35 : style == 2 ? 1.5 : style == 3 ? 3.2 : style == 4 ? 2.4 : style == 6 ? 1.9 : 2.6;
      float cu = uu / bay, ci = floor(cu), fu = fract(cu);
      float h = hash21(float2(ci, fl) + floor(P.xz * 0.05) * 3.7 + Ng.xz * 5.0);
      float hf = hash21(float2(fl, 7.0) + floor(P.xz * 0.04) * 1.3 + Ng.xz * 3.0);        // one number for the whole floor
      float2 w0 = float2(0.2, 0.3), w1 = float2(0.8, 0.78);                                 // window corners inside the bay (u, v)
      if (style == 1) { w0 = float2(0.03, 0.30); w1 = float2(0.97, 0.80); }               // office: ribbon glazing between slim mullions
      else if (style == 2) { w0 = float2(0.025, 0.035); w1 = float2(0.975, 0.965); }        // curtain wall: glass from slab to slab
      else if (style == 3) { bool door = fract(ci * 0.5) < 0.25; w0 = door ? float2(0.12, 0.04) : float2(0.3, 0.34); w1 = door ? float2(0.88, 0.74) : float2(0.7, 0.72); }   // flats: balcony door, then a small window
      else if (style == 4) { w0 = float2(0.32, 0.36); w1 = float2(0.68, 0.72); }            // side and back walls: a few small windows
      else if (style == 6) { w0 = float2(0.28, 0.24); w1 = float2(0.72, 0.80); }            // hotel: narrow, regular, tall
      bool has = fl >= 1.0 && style != 5 && !(style == 4 && h < 0.45);
      if (has) {
        float2 q = (float2(fu, fv) - w0) / (w1 - w0);                                        // 0..1 across the glass
        float inWin = step(0.0, q.x) * step(q.x, 1.0) * step(0.0, q.y) * step(q.y, 1.0);
        float zone = smoothstep(45.0, 250.0, length(P.xz - float2(70.0, -48.0)));
        // who is still up: offices leave whole floors lit or dark, homes and hotels light room by room
        float lit = style == 1 || style == 2 ? step(0.62, hf) * step(0.12, h) + step(0.93, h) : step(mix(0.42, 0.72, zone), h);
        lit = min(lit, 1.0) * step(fract(h * 57.0), E_AMB.w);   // fewer and fewer as the night goes on
        float3 wc = style == 1 || style == 2 ? mix(float3(0.80, 0.90, 1.0), float3(1.0, 0.93, 0.80), step(0.7, hf)) * 0.8
                                              : mix(float3(1.0, 0.68, 0.38), float3(0.7, 0.83, 1.0), step(0.86, h)) * (0.5 + fract(h * 17.0));
        float curtain = style == 1 || style == 2 ? 0.0 : step(fract(h * 7.0), 0.5) * (0.35 + 0.65 * step(abs(q.x - 0.5), 0.17 + fract(h * 3.0) * 0.3));
        float blinds = step(0.72, fract(h * 13.0)) * step(0.5, fract(q.y * 9.0));
        // the pane sits back in the wall: the head and one jamb throw a shadow across the top and side of the glass
        float reveal = 1.0 - 0.75 * max(smoothstep(0.86, 1.0, q.y), smoothstep(0.10, 0.0, q.x));
        albedo = mix(albedo, float3(0.02, 0.025, 0.035), inWin);
        rough = mix(rough, 0.05, inWin); metal = mix(metal, 0.0, inWin);
        N = normalize(mix(N, Ng, inWin));
        float room = mix(0.28, 1.0, smoothstep(0.05, 0.85, q.y)) * (0.75 + 0.25 * cos((q.x - 0.5 + (fract(h * 5.0) - 0.5) * 0.5) * 3.1));
        float nb = style == 2 ? 1.0 : style == 1 ? 2.0 : 2.0;
        float bars = 1.0 - 0.8 * max(step(abs(fract(q.x * nb + 0.5) - 0.5), 0.02 * nb), step(abs(q.y - 0.42), 0.03) * step(0.4, fract(h * 23.0)) * (style == 0 || style == 3 ? 1.0 : 0.0));
        float tv = style == 3 || style == 0 ? step(0.93, fract(h * 29.0)) : 0.0;
        float3 glowc = mix(wc, float3(0.45, 0.6, 1.0) * (0.55 + 0.45 * vnoise(float2(time * 5.0 + h * 40.0, h * 9.0))), tv);
        // office ceilings: rows of tube lights seen from below
        float tubes = style == 1 || style == 2 ? 0.55 + 0.9 * smoothstep(0.80, 0.9, q.y) * step(0.3, fract(q.x * 2.0 + h)) : 1.0;
        emi += inWin * lit * glowc * room * bars * reveal * tubes * (1.0 - 0.55 * curtain) * (1.0 - 0.6 * blinds) * (0.55 + 0.75 * fract(h * 41.0)) * mix(1.5, 0.6, zone);
        // frame, sill and the shadow line under it
        float2 fw = float2(0.05, 0.05) / (w1 - w0) * float2(2.6 / bay, 1.0);
        float frame = step(-fw.x, q.x) * step(q.x, 1.0 + fw.x) * step(-fw.y, q.y) * step(q.y, 1.0 + fw.y) * (1.0 - inWin);
        albedo = mix(albedo, style == 2 ? float3(0.05) : albedo * 0.5 + float3(0.03), frame * 0.8);
        rough = mix(rough, 0.45, frame);
        albedo *= 1.0 - 0.35 * (1.0 - inWin) * step(-fw.y * 3.2, q.y) * step(q.y, -fw.y) * step(-fw.x, q.x) * step(q.x, 1.0 + fw.x);
        if (style == 2) { float sp = step(fv, 0.035) + step(0.965, fv); albedo = mix(albedo, float3(0.035, 0.04, 0.05), min(sp, 1.0)); }
      }
      albedo *= 1.0 - 0.3 * step(fv, 0.03) * step(1.0, fl) * (style == 2 ? 0.0 : 1.0);     // floor line
    }
  } else if (mat == 25) {
    // any surface straight from the material library (uv.x = layer, uv.y = tiles per metre); the vertex colour tints it
    Pbr m = pbr(matA, matN, P, N, int(uv.x + 0.5), uv.y, lod);
    albedo *= m.albedo * 1.9 * mix(0.7, 1.0, m.ao); rough = m.rough; metal = m.metal;
    if (N.y > 0.7) { rough = mix(rough, 0.3, wet * 0.5 * (1.0 - metal)); albedo *= 1.0 - 0.2 * wet; }
    N = m.N;
  } else if (mat == 1) {
    // building facade: plaster grain, weathering, and a grid of windows
    albedo *= 0.8 + 0.4 * fbm(P.xz * 1.7 + P.y * 2.3);
    albedo *= mix(0.55, 1.0, smoothstep(0.0, 1.6, P.y));
    if (abs(N.y) < 0.5) {
      float3 T = normalize(cross(float3(0, 1, 0), N) + float3(1e-4, 0, 0));
      float uu = dot(P, T);
      albedo *= photo(photos, float2(uu, P.y) * 0.22, 2, lod);
      albedo *= 1.0 - 0.25 * smoothstep(0.72, 1.0, hash21(float2(floor(uu * 2.3), floor(P.y * 0.12))));
      albedo *= 1.0 - 0.42 * smoothstep(0.45, 0.8, fbm(float2(uu * 2.6, P.y * 0.11))) * (0.35 + 0.65 * fract(P.y / 3.1));
      float fy = P.y / 3.1, fl = floor(fy), fv = fract(fy);
      float cu = uu / 2.6, ci = floor(cu), fu = fract(cu);
      if (fl >= 1.0) {
        float inWin = step(0.2, fu) * step(fu, 0.8) * step(0.3, fv) * step(fv, 0.78);
        float h = hash21(float2(ci, fl) + floor(P.xz * 0.05) * 3.7 + N.xz * 5.0);
        float zone = smoothstep(45.0, 250.0, length(P.xz - float2(70.0, -48.0)));   // 0 at the big crossing, 1 out in the suburbs
        float lit = step(mix(0.40, 0.74, zone), h) * step(fract(h * 57.0), E_AMB.w);
        float3 wc = mix(float3(1.0, 0.68, 0.38), float3(0.7, 0.83, 1.0), step(0.86, h)) * (0.5 + fract(h * 17.0));
        float curtain = step(fract(h * 7.0), 0.5) * (0.35 + 0.65 * step(abs(fu - 0.5), 0.1 + fract(h * 3.0) * 0.18));
        float blinds = step(0.75, fract(h * 13.0)) * step(0.5, fract(fv * 14.0));
        albedo = mix(albedo, float3(0.02, 0.025, 0.035), inWin);
        rough = mix(rough, 0.06, inWin);
        // a room, not a light panel: bright under the ceiling lamp, falling off to the floor; glazing bars; the odd flickering television
        float wx = (fu - 0.2) / 0.6, wy = (fv - 0.3) / 0.48;
        float room = mix(0.28, 1.0, smoothstep(0.05, 0.85, wy)) * (0.75 + 0.25 * cos((wx - 0.5 + (fract(h * 5.0) - 0.5) * 0.5) * 3.1));
        float bars = 1.0 - 0.8 * max(step(abs(wx - 0.5), 0.022), step(abs(wy - 0.42), 0.03) * step(0.4, fract(h * 23.0)));
        float tv = step(0.93, fract(h * 29.0));
        float3 glowc = mix(wc, float3(0.45, 0.6, 1.0) * (0.55 + 0.45 * vnoise(float2(time * 5.0 + h * 40.0, h * 9.0))), tv);
        emi += inWin * lit * glowc * room * bars * (1.0 - 0.55 * curtain) * (1.0 - 0.6 * blinds) * (0.55 + 0.75 * fract(h * 41.0)) * mix(1.5, 0.6, zone);
        float frame = step(0.17, fu) * step(fu, 0.83) * step(0.27, fv) * step(fv, 0.81) * (1.0 - inWin);
        albedo *= (1.0 - 0.45 * frame) * (1.0 - 0.3 * step(fv, 0.04));
      }
    }
  } else if (mat == 2) {
    // asphalt: aggregate speckle, patches, standing water with ripples
    { // two samples at different scales and angles, softened: no crack or stain ever lines up from tile to tile
      float2 r2 = float2(P.x * 0.819 - P.z * 0.574, P.x * 0.574 + P.z * 0.819);
      float3 tA = photo(photos, P.xz * 0.3, 0, lod), tB = photo(photos, r2 * 0.173 + 7.3, 0, lod);
      albedo *= mix(float3(1.0), mix(tA, tB, 0.5), 0.55) * (1.0 - 0.10 * smoothstep(0.45, 0.8, fbm(P.xz * 0.07))); }   // broad, soft wear instead of square repair patches
    // the hollows fill in the rain and shrink afterwards; the wheel tracks dry first once it stops
    float trk = wheelTrack(uv, P) * E_WX2.z, pl = E_WX.x, pth = (0.5 - pl) * 0.32;
    float puddle = smoothstep(0.49 + pth, 0.62 + pth, fbm(P.xz * 0.19)) * smoothstep(0.0, 0.12, pl) * (1.0 - 0.6 * trk);
    albedo *= 1.0 + 0.55 * trk * smoothstep(0.1, 0.5, wet);   // (dry tarmac is paler than wet)
    wet = max(wet * (1.0 - 0.8 * trk), 0.0);
    float pw = max(wet, 0.6 * puddle);
    rough = mix(mix(rough, 0.2, wet * 0.75), 0.02, puddle * pw);
    albedo *= 1.0 - 0.3 * smoothstep(0.55, 0.9, fbm(P.xz * 0.31 + 11.0));
    albedo *= 1.0 - 0.45 * max(wet, pw * puddle) * (0.5 + 0.5 * puddle);
    float2 c = floor(P.xz * 1.6), f = fract(P.xz * 1.6) - 0.5;
    float ph = fract(time * 0.9 + hash21(c));
    float ring = sin(clamp(length(f) - ph * 0.5, -0.05, 0.05) * 125.0) * (1.0 - ph);
    { Pbr m = pbr(matA, matN, P, N, M_ASPHALT_04, 0.42, lod);     // the stone in the surface: it breaks up reflections where the road is only damp
      N = normalize(mix(m.N, N, puddle * pw * 0.92 + 0.08)); rough = mix(rough, max(rough, m.rough * 0.75), (1.0 - puddle) * 0.6); }
    N = normalize(N + float3(f.x, 0.0, f.y) * ring * 0.2 * puddle * pw * E_WX2.w);
  } else if (mat == 3 && uv.x >= 0.5) {
    // pavement from the library, a different paving in each district
    Pbr m = pbr(matA, matN, P, N, int(uv.x - 0.5), uv.y, lod);
    albedo *= m.albedo * 2.2 * mix(0.7, 1.0, m.ao); N = m.N;
    rough = mix(m.rough, 0.35, wet * 0.5);
    albedo *= 1.0 - 0.25 * wet;
  } else if (mat == 3) {
    float2 t = P.xz / 0.4, ft = fract(t);
    albedo *= photo(photos, P.xz * 0.45, 1, lod) * (0.9 + 0.15 * hash21(floor(t))) * (1.0 - 0.3 * min(step(ft.x, 0.04) + step(ft.y, 0.04), 1.0));
    rough = mix(rough, 0.4, wet * 0.5);
    albedo *= 1.0 - 0.25 * wet;
  } else if (mat == 4) {
    albedo *= 0.8 + 0.3 * vnoise(P.xz * 18.0);
    albedo = mix(albedo, float3(0.09, 0.09, 0.10), 0.75 * smoothstep(0.5, 0.78, fbm(P.xz * 1.3)));   // worn through by tyres
    rough = mix(rough, 0.3, wet * 0.5);
  } else if (mat == 5) {
    albedo *= (0.7 + 0.5 * fbm(P.xz * 0.6)) * photo(photos, P.xz * 0.3, 6, lod);
  } else if (mat == 6) {
    metal = 1.0;
  } else if (mat == 7) {
    // shopfront: shelves of products under ceiling strip lights
    float3 T = normalize(cross(float3(0, 1, 0), N) + float3(1e-4, 0, 0));
    // the vertex colour carries the kind of shop (r) and a seed (g), so no two fronts look the same
    float uu = dot(P, T), y = P.y;
    int style = int(albedo.r * 4.0);
    float seed = albedo.g;
    float3 inside;
    float strip = 0.0;
    if (style == 0) {
      // retail: shelves of goods in muted colours under a ceiling strip light
      float row = floor(y / 0.42), fy = fract(y / 0.42), item = floor(uu / 0.16);
      float h = hash21(float2(item, row + floor(uu / 9.0) * 7.0 + seed * 31.0));
      float tall = step(fy, 0.25 + 0.6 * fract(h * 9.0)), gap = step(0.86, fract(uu / 0.16));
      inside = mix(float3(1.0, 0.95, 0.85), hue(h) * 0.55 + 0.4, 0.55 * tall * (1.0 - gap)) * mix(1.0, 0.25, step(fy, 0.12));
      strip = smoothstep(2.25, 2.4, y) * 1.5;
      inside *= 0.75;
    } else if (style == 1) {
      // izakaya / diner: timber wall, paper menu slips, a counter with people sat along it
      inside = float3(0.6, 0.36, 0.17) * (0.8 + 0.2 * sin(uu * 9.0 + seed * 20.0));
      float sl = floor(uu / 0.22), slip = step(1.72, y) * step(y, 2.18) * step(0.28, fract(uu / 0.22)) * step(0.3, hash21(float2(sl, seed * 50.0)));
      inside = mix(inside, float3(0.95, 0.9, 0.76) * (0.7 + 0.3 * step(0.5, fract(y * 9.0 + sl))), slip);
      float cu = uu / 0.8 + seed * 10.0, fu = (fract(cu) - 0.5) * 0.8;
      float present = step(0.42, hash21(float2(floor(cu), seed * 91.0)));
      float head = smoothstep(0.15, 0.12, length(float2(fu, y - 1.45)));
      float back = smoothstep(0.24, 0.2, abs(fu)) * step(y, 1.3) * step(0.95, y);
      inside = mix(inside, float3(0.2, 0.11, 0.05), step(y, 1.02) * step(0.86, y));
      inside *= mix(0.3, 1.0, smoothstep(0.8, 0.9, y));
      inside = mix(inside, float3(0.025, 0.025, 0.03), present * max(head, back));
    } else if (style == 2) {
      // frosted glass: curtain folds, lower half obscured, a poster or two
      inside = float3(0.92, 0.86, 0.72) * (0.72 + 0.28 * sin(uu * 13.0 + sin(y * 2.0) + seed * 9.0)) * mix(0.5, 1.0, smoothstep(0.95, 1.15, y));
      float pc = floor(uu / 1.7 + seed * 5.0), pu = fract(uu / 1.7 + seed * 5.0);
      float poster = step(0.18, pu) * step(pu, 0.46) * step(1.15, y) * step(y, 1.95) * step(0.4, hash21(float2(pc, seed * 3.0)));
      inside = mix(inside, hue(hash21(float2(pc, seed * 7.0))) * 0.5 + 0.25, poster * 0.85);
    } else {
      // bar / workshop: dim room, pools of light from pendant lamps
      float lu = (fract(uu / 1.5 + seed * 3.0) - 0.5) * 1.5, d = length(float2(lu, y - 1.95));
      inside = float3(0.13, 0.1, 0.08) + float3(1.0, 0.82, 0.55) * (exp(-d * d * 20.0) * 2.4 + exp(-d * 2.4) * 0.4);
      inside *= mix(0.3, 1.0, smoothstep(0.75, 0.95, y));
      float bottle = step(1.25, y) * step(y, 1.5) * step(0.5, fract(uu / 0.09)) * step(abs(fract(uu / 3.0 + seed) - 0.5), 0.3);
      inside += float3(0.25, 0.2, 0.12) * bottle;
    }
    emi = emi * (inside + strip) * smoothstep(0.1, 0.35, y);
    albedo = float3(0.02, 0.02, 0.022);
    rough = 0.05;
  } else if (mat == 8) {
    // blossom / leaf cards: a ragged cluster cut out of the quad
    float2 q = fract(uv) - 0.5;
    float blob = 1.0 - smoothstep(0.3, 0.48, length(q) + (vnoise(uv * 5.0) - 0.5) * 0.3);
    alpha = blob * step(rough > 0.97 ? 0.63 : 0.38, vnoise(uv * 26.0 + 3.0));   // (roughness 1: fallen petals, scattered thin)
    albedo *= 0.7 + 0.6 * vnoise(uv * 38.0);
    emi *= albedo * 3.0;
    if (E_WX.z > 0.5) {   // the blossom is over: leaves in summer, colour in autumn, bare twigs and snow in winter
      int se = int(E_WX.z + 0.5); bool blossom = emi.r > 0.0; float l = dot(albedo, float3(0.3, 0.55, 0.15)), hh = hash21(floor(P.xz / 6.0));
      if (se == 1) { if (blossom) albedo = l * float3(0.30, 0.62, 0.20); }
      else if (se == 2) albedo = l * (blossom ? mix(float3(1.5, 0.42, 0.14), float3(1.6, 0.85, 0.2), hh) * 0.8 : mix(float3(1.7, 1.2, 0.25), float3(1.6, 0.7, 0.2), hh) * 1.5);
      else { alpha *= step(0.62, vnoise(uv * 26.0 + 3.0)); albedo = mix(float3(0.07, 0.06, 0.05), float3(0.60, 0.64, 0.70), E_WX.y * step(0.45, vnoise(uv * 9.0))); }
      emi = float3(0.0);
    }
  } else if (mat == 9) {
    // distant ridges: moonlit, misty; written as emissive and flagged unlit (metal = 2)
    float haze = albedo.r;
    albedo.g = max(albedo.g, E_WX.y * smoothstep(15.0, 80.0, P.y) * 0.85);   // winter: the snow line comes down
    float lit = saturate(dot(N, normalize(float3(-0.55, 0.5, -0.65))));
    float3 c = mix(float3(0.035, 0.04, 0.07), float3(0.075, 0.07, 0.12), haze) * (0.55 + 0.9 * lit);
    c *= 1.0 - 0.25 * hash21(floor(P.xz * 0.35)) * smoothstep(0.0, 60.0, P.y);
    c = mix(c, float3(0.060, 0.090, 0.150), (1.0 - smoothstep(-10.0, 70.0, P.y)) * (0.35 + haze * 0.5));
    c = mix(c, float3(0.050, 0.075, 0.130), haze * 0.45);
    c = mix(c, float3(0.30, 0.32, 0.42) * (0.45 + 0.75 * lit), albedo.g);   // moonlit snow
    emi = c * 0.5; albedo = float3(0.0); metal = 2.0; rough = 1.0;
  } else if (mat == 10) {
    // traffic light lamp: col = (lamp index / 2, signal group, phase / 16)
    int k = int(round(albedo.r * 2.0)), axis = int(round(albedo.g));
    float c = fmod(time + albedo.b * 16.0, 16.0);
    int g0 = c < 6.0 ? 0 : (c < 7.5 ? 1 : 2), g1 = (c >= 8.0 && c < 14.0) ? 0 : ((c >= 14.0 && c < 15.5) ? 1 : 2);
    int state = axis == 0 ? g0 : g1;
    float3 lampCol = k == 0 ? float3(0.05, 1.0, 0.45) : (k == 1 ? float3(1.0, 0.6, 0.03) : float3(1.0, 0.07, 0.05));
    emi = state == k ? lampCol * 5.0 : lampCol * 0.02;
    albedo = float3(0.02); rough = 0.3;
  } else if (mat == 11) {
    // LED billboard: animated ads
    float seed = albedo.r, t = time;
    int mode = int(fract(seed * 7.0 + floor(t / 9.0) * 0.37) * 3.0);
    float3 c;
    if (mode == 0) {
      c = mix(hue(seed + t * 0.05), hue(seed + 0.33 + t * 0.05), uv.x + 0.3 * sin(uv.y * 6.0 + t));
      c += 0.5 * smoothstep(0.02, 0.0, abs(fract(uv.x * 3.0 - t * 0.2) - 0.5) - 0.12);
    } else if (mode == 1) {
      float bar = floor(uv.x * 24.0), hgt = 0.3 + 0.7 * abs(sin(t * 3.0 + bar * 0.7));
      c = hue(seed + bar / 24.0) * step(1.0 - uv.y, hgt * 0.8);
    } else {
      float2 q = uv - float2(0.5 + 0.2 * sin(t * 1.5), 0.5);
      c = mix(hue(seed) * 0.15, hue(seed + 0.1), smoothstep(0.02, 0.0, abs(q.x) - 0.1) * step(abs(q.y), 0.35));
    }
    c *= 0.75 + 0.25 * step(0.5, fract(uv.y * 120.0));     // LED rows
    emi = c * 2.6; albedo = float3(0.02); rough = 0.3;
  } else if (mat == 12) {
    float3 tx = (lod >= 0.0 ? atlas.sample(asmp, uv, level(lod)) : atlas.sample(asmp, uv)).rgb;
    // a few tubes buzz and drop out like tired neon
    float2 cell = floor(uv * 24.0);
    float id = hash21(cell);
    float fl = id > 0.9 ? step(0.25, fract(sin(floor(time * 14.0) * 12.9898 + id * 78.0) * 43758.5453)) * 0.75 + 0.25 : 1.0;
    albedo = tx * 0.5; emi = tx * emi * 1.4 * fl; rough = 0.5;
  } else if (mat == 13) {
    rough = 0.03 + 0.10 * photo(photos, uv * 1.3, 12, lod).r * 0.5; metal = 0.0;   // glass: faint smears catch the street light
    albedo = mix(albedo, albedo * float3(0.75, 1.0, 0.9), 0.5);                       // the green of toughened glass
    { float bm; N = beads(uv, N, max(0.45, (wet - 0.6) * 2.5), lod, bm); rough = mix(rough, 0.02, bm); }
  } else if (mat == 14) {
    // clear-coated paint: fine wash scratches and road film roughen the coat a little; flakes in the base sparkle
    float sc = photo(photos, uv * 2.4, 11, lod).r * 0.5, im = photo(photos, uv * 0.8 + 0.37, 12, lod).r * 0.5;
    rough = clamp(rough + 0.20 * sc + 0.09 * im, 0.04, 1.0);
    albedo *= (1.0 - 0.12 * im) * (0.93 + 0.16 * hash21(floor(uv * 1400.0)));
    metal = 0.35;
    // metal flake under the lacquer: a few grains in every patch catch the light at their own angle
    { float2 fc = floor(uv * 2600.0); float fh = hash21(fc);
      if (lod < 0.0 && fh > 0.9) { N = normalize(N + (float3(hash21(fc + 1.3), hash21(fc + 5.1), hash21(fc + 9.7)) - 0.5) * 0.5); rough = max(0.04, rough - 0.1); } }
    // orange peel: the lacquer is never optically flat
    if (lod < 0.0) N = normalize(N + float3(vnoise(uv * 240.0) - 0.5, 0.0, vnoise(uv * 240.0 + 17.0) - 0.5) * 0.035);
    // rain standing in beads on the upward faces
    { float bm; N = beads(uv, N, max(0.4, (wet - 0.6) * 2.5), lod, bm); rough = mix(rough, 0.02, bm); albedo *= 1.0 - 0.25 * bm; }
  } else if (mat == 20) {
    albedo *= photo(photos, uv * 3.0, 8, lod); rough = 0.86; metal = 0.0;                                   // tyre rubber
    albedo = mix(albedo, float3(0.045, 0.036, 0.03), 0.35 * vnoise(uv * 9.0));                                  // brake dust and road grime, in patches
    rough = mix(rough, 0.5, wet * 0.35);
  } else if (mat == 21) {
    float3 w = photo(photos, uv * 7.0, 7, lod); albedo = float3(0.035) * w * w; rough = 0.22; metal = 0.25;  // carbon weave under lacquer
  } else if (mat == 22) {
    float3 b = photo(photos, uv * 4.0, 9, lod); albedo *= b; rough = clamp(rough * (0.7 + 0.6 * b.g), 0.08, 0.6); metal = 1.0;   // brushed wheel metal
  } else if (mat == 23) {
    albedo *= photo(photos, uv * 5.0, 10, lod); rough = 0.62; metal = 0.0;                                   // seat leather and trim
  } else if (mat == 15) {
    float4 tx = lod >= 0.0 ? atlas.sample(asmp, uv, level(lod)) : atlas.sample(asmp, uv);
    alpha = tx.a;
    albedo = tx.rgb / max(tx.a, 0.01);
    emi = albedo * 0.06; rough = 0.4;
  } else if (mat == 16) {
    // dark timber: vertical planks with grain
    float3 T = normalize(cross(float3(0, 1, 0), N) + float3(1e-4, 0, 0));
    float uu = dot(P, T), plank = fract(uu / 0.22);
    albedo *= photo(photos, float2(P.y, uu) * 0.6, 3, lod);
    albedo *= (0.75 + 0.5 * hash21(float2(floor(uu / 0.22), 3.0))) * (1.0 - 0.5 * step(plank, 0.06));
    albedo *= 0.8 + 0.3 * vnoise(float2(uu * 40.0, P.y * 3.0));
    albedo *= mix(0.6, 1.0, smoothstep(0.0, 1.2, P.y));
  } else if (mat == 17) {
    // warm interior seen through wooden slats (koshi)
    float3 T = normalize(cross(float3(0, 1, 0), N) + float3(1e-4, 0, 0));
    float uu = dot(P, T);
    float slat = step(fract(uu / 0.18), 0.42);
    float rail = step(abs(P.y - 0.5), 0.05) + step(abs(P.y - 2.5), 0.05);
    float open_ = (1.0 - slat) * (1.0 - min(rail, 1.0));
    float people = 0.6 + 0.4 * vnoise(float2(uu * 1.3, P.y * 1.1 + time * 0.15));
    emi = emi * open_ * people;
    albedo = mix(float3(0.03, 0.02, 0.012), albedo, open_ * 0.3); rough = 0.7;
  } else if (mat == 18) {
    // roof tiles: rows along the slope with a rounded profile
    float3 Tr = normalize(cross(float3(0, 1, 0), N) + float3(1e-4, 0, 0));
    albedo *= photo(photos, float2(dot(P, Tr) * 0.7, P.y * 1.3), 4, lod);
    float row = fract(P.y * 2.6), col_ = fract(dot(P, Tr) * 2.2);
    albedo *= (0.6 + 0.4 * smoothstep(0.0, 0.35, row)) * (0.8 + 0.2 * sin(col_ * 6.2831));
    rough = mix(0.5, 0.75, row);
    rough = mix(rough, 0.25, wet * 0.5);
  } else if (mat == 19) {
    if (albedo.b > 0.2) {
      // the sea: a long swell rolling in, small chop on top, and surf breaking where it meets the sand
      float shore = albedo.r;
      float2 q = P.xz;
      float swell = sin(q.y * 0.21 + q.x * 0.05 + time * 0.8) * 0.5 + sin(q.y * 0.37 - q.x * 0.11 + time * 1.1) * 0.3;
      float2 g = float2(vnoise(q * 0.55 + float2(time * 0.35, time * 0.2)) - 0.5, vnoise(q * 0.55 * 1.9 - float2(time * 0.3, -time * 0.42)) - 0.5);
      float2 g2 = float2(vnoise(q * 2.3 + time * 0.6) - 0.5, vnoise(q * 2.7 - time * 0.5) - 0.5);
      N = normalize(float3(g.x * 0.28 + g2.x * 0.10 + 0.02 * swell, 1.0, g.y * 0.28 + g2.y * 0.10 + 0.06 * swell));
      albedo = mix(float3(0.003, 0.010, 0.018), float3(0.010, 0.040, 0.050), shore * 0.8);   // shallows go teal
      rough = 0.05;
      float wave = fract(shore * 1.6 - time * 0.11 + vnoise(q * 0.12) * 0.5);
      float foam = smoothstep(0.78, 1.0, shore + 0.22 * vnoise(q * 0.9 + time * 0.25)) + shore * smoothstep(0.82, 0.98, wave) * smoothstep(0.25, 0.6, shore) * (0.5 + 0.5 * vnoise(q * 1.7 - time * 0.3));
      foam = saturate(foam);
      albedo = mix(albedo, float3(0.62, 0.66, 0.70), foam);
      rough = mix(rough, 0.7, foam);
    } else {
    // canal water: slow ripples
    float2 q = P.xz * float2(0.9, 0.35);
    N = normalize(float3((vnoise(q + time * 0.25) - 0.5) * 0.12, 1.0, (vnoise(q * 1.7 - time * 0.2) - 0.5) * 0.12));
    albedo = float3(0.004, 0.008, 0.014); rough = 0.04;
    }
  }
  // ---- time of day and season ----
  if (mat == 7 || mat == 12 || mat == 17) {   // shops and signs come on street by street at dusk (a shop by day is lit, but only just shows through the glass)
    float hh = hash21(floor(P.xz / 9.0));
    emi *= max(smoothstep(hh * 0.7, hh * 0.7 + 0.3, E_KEY.w), mat == 7 ? 0.22 : 0.0);
  } else if (mat != 1 && mat != 9 && mat != 10 && mat != 11) emi *= E_KEY.w;   // lamps and headlights; signals and screens never sleep
  if (E_WX2.x > 0.0 && (mat == 2 || mat == 3) && N0.y > 0.7) albedo = groundLitter(albedo, mat, P, uv, lod, u);
  if (E_WX.y > 0.0) snowCover(albedo, rough, metal, N, emi, mat, P, N0, uv, u);
  if (mat == 4 && lod < 0.0) {   // (primary surfaces only: lod < 0 is the G-buffer pass)
    bool stud = in_rough < 0.3;   // (studs are the only glossy thing made of road paint)
    float rl = retroLight(P, u) * E_KEY.w;
    rl = min(rl, 2.5);
    if (stud) { emi += albedo * rl * 9.0; albedo *= 0.35; rough = 0.2; }
    else emi += albedo * rl * 0.10 * (1.0 - 0.5 * wet);   // wet paint drowns its beads
  }
  s.albedo = albedo; s.rough = rough; s.metal = metal; s.emi = emi; s.N = N; s.alpha = alpha;
  return s;
}


// ---------------------------------------------------------------- the player's car: paint finish, grime, wear and damage (src/tune.h)
// Instance.fx  = kind (1 body, 2 wheel, 3 brake disc, 4 fitted part), dirt 0..1, paint finish (or the disc's heat), glass tint + 8 * headlamp colour
// Instance.fx2 = damage 0..1 at the front, the rear, the -x side and the +x side;   fx3 = half length, half width of the body
static float3 carDent(float3 p, float4 dm, float hl, float hw) {
  float n1 = vnoise(p.xy * 4.3 + 3.0), n2 = vnoise(p.zy * 3.1 + 11.0);
  float f = dm.x * smoothstep(hl - 0.85, hl - 0.05, p.z), r = dm.y * smoothstep(-hl + 0.85, -hl + 0.05, p.z);
  float sl = dm.z * smoothstep(-hw + 0.30, -hw + 0.02, p.x), sr = dm.w * smoothstep(hw - 0.30, hw - 0.02, p.x);
  float3 o = float3((sl - sr) * (0.006 + 0.034 * smoothstep(0.30, 0.85, n2)), (f + r) * (n2 - 0.5) * 0.04, (r - f) * (0.012 + 0.04 * n1));   // ends crumple inwards, sides take dents in patches: never deeper than the skin stands off what is behind it (a deeper dent turns the panel inside out, and the black inner structure shows as holes)
  return o * smoothstep(0.10, 0.30, p.y);
}
static void carFx(thread Surface &s, int mat, float3 lp, float3 Ng, float3 V, float4 vcol, float3 vemi, float4 fx, float4 fx2, float4 fx3) {
  int kind = int(fx.x + 0.5); float dirt = fx.y;
  if (kind == 3) {   // a brake disc: dull red when it has been worked hard, brightest in the band the pads sweep
    float r = length(lp.yz), h = saturate(fx.z);
    s.emi += float3(0.9, 0.035, 0.004) * (h * h * 0.6) * smoothstep(0.42, 0.6, r) * (0.75 + 0.25 * vnoise(lp.yz * 9.0));
    s.albedo = mix(s.albedo, float3(0.03, 0.028, 0.026), 0.4 * dirt);
    return;
  }
  if (kind == 2) {   // wheels: brake dust on the rim, road film on the tyre
    float n = vnoise(lp.yz * 7.0 + lp.x * 3.0);
    if (mat == 20) s.albedo = mix(s.albedo, float3(0.075, 0.068, 0.06), dirt * (0.25 + 0.4 * n));
    else { float m = dirt * (0.5 + 0.4 * n); s.albedo = mix(s.albedo, float3(0.032, 0.028, 0.025), m); s.rough = mix(s.rough, 0.8, m); s.metal *= 1.0 - 0.6 * m; }
    return;
  }
  float hl = fx3.x, hw = fx3.y;
  bool lamp = dot(vemi, float3(1.0)) > 0.05;
  bool glass = mat == 13 || (mat == 0 && !lamp && vcol.a < 0.06 && max(vcol.r, max(vcol.g, vcol.b)) < 0.02);
  if (mat == 14) {   // the paint's finish
    int fin = int(fx.z + 0.5); float NoV = saturate(dot(Ng, V));
    if (fin == 0) { s.metal = 0.12; s.rough = min(s.rough, 0.2); s.N = normalize(mix(Ng, s.N, 0.6)); }                                                           // gloss: solid colour under deep lacquer
    else if (fin == 1) { s.metal = 0.72; s.rough = clamp(s.rough, 0.16, 0.3); s.albedo *= 1.12; }                                                               // metallic: the flake carries the light
    else if (fin == 2) { s.metal = 0.42; s.rough = min(s.rough, 0.2); s.albedo = mix(s.albedo, s.albedo.brg * 0.85 + s.albedo.gbr * 0.25 + 0.025, pow(1.0 - NoV, 1.4) * 0.9); }   // pearl: the colour travels as the panel turns away
    else if (fin == 3) { s.metal = 0.0; s.rough = 0.66; s.N = Ng; s.albedo *= 0.9; }                                                                             // matte
    else { s.metal = 0.28; s.rough = 0.38; s.N = Ng; }                                                                                                          // satin
  }
  if (glass) {
    int g = int(fx.w + 0.5) & 7;
    if (g == 1) { s.albedo = float3(0.82, 0.84, 0.86); s.metal = 1.0; s.rough = 0.03; }
    else if (g == 2) { s.albedo = float3(0.05, 0.14, 0.42); s.metal = 0.85; }
    else if (g == 3) { s.albedo = float3(0.04, 0.24, 0.13); s.metal = 0.85; }
    else if (g == 4) { s.albedo = float3(0.20, 0.07, 0.36); s.metal = 0.85; }
    else if (g == 5) { s.albedo = float3(0.10, 0.11, 0.12); s.rough = 0.09; }
  }
  if (lamp) {
    int hc = int(fx.w + 0.5) >> 3;
    if (hc > 0 && lp.z > 0.0 && vemi.g > 0.45 * vemi.r) {   // headlamp colour (never the indicators or the tail lamps)
      float l = dot(s.emi, float3(0.3, 0.5, 0.2));
      s.emi = l * (hc == 1 ? float3(1.0, 1.0, 1.0) : hc == 2 ? float3(0.62, 0.84, 1.15) : hc == 3 ? float3(1.1, 0.95, 0.32) : float3(0.78, 0.62, 1.15));
    }
    float d = lp.z > 0.0 ? fx2.x : fx2.y;
    if (d > 0.3) {   // a cracked lens: lines through it, the lamp dimmer; a hard enough hit puts one side out
      float c1 = abs(vnoise(lp.xy * 26.0 + 5.0) - 0.5), c2 = abs(vnoise(lp.xy * 61.0 + lp.z * 40.0) - 0.5);
      float line = max(smoothstep(0.035, 0.008, c1), 0.7 * smoothstep(0.03, 0.006, c2)) * smoothstep(0.3, 0.5, d);
      s.emi *= mix(1.0, 0.12, line) * (1.0 - 0.45 * d) * ((d > 0.7 && lp.x * (lp.z > 0.0 ? 1.0 : -1.0) > 0.0) ? 0.04 : 1.0);
      s.albedo = mix(s.albedo, float3(0.5), line); s.rough = mix(s.rough, 0.6, line);
    }
  }
  if (!lamp && dot(fx2, float4(1.0)) > 0.01) {   // scuffs: long scrapes in the direction things went past, down to primer and then to metal
    float ends = max(fx2.x * smoothstep(hl - 1.0, hl - 0.1, lp.z), fx2.y * smoothstep(-hl + 1.0, -hl + 0.1, lp.z));
    float sides = max(fx2.z * smoothstep(-hw + 0.26, -hw + 0.03, lp.x), fx2.w * smoothstep(hw - 0.26, hw - 0.03, lp.x));
    float a = max(ends, sides);
    if (a > 0.02) {
      float q = vnoise(float2((sides > ends ? lp.z : lp.x) * 2.3, lp.y * 60.0)) * 0.55 + fbm(lp.zy * float2(4.0, 6.0) + lp.x * 3.0) * 0.45;
      float thr = 1.0 - 0.47 * a, m = smoothstep(thr, thr + 0.06, q) * (glass ? 0.4 : 1.0), deep = smoothstep(thr + 0.13, thr + 0.2, q);
      s.albedo = mix(s.albedo, mix(float3(0.30, 0.30, 0.31), float3(0.50, 0.50, 0.52), deep), m * 0.9);
      s.rough = mix(s.rough, mix(0.75, 0.42, deep), m); s.metal = mix(s.metal, deep, m); s.N = normalize(mix(s.N, Ng, m));
    }
  }
  if (dirt > 0.004) {   // road grime: a dust film everywhere that never hides the paint, and real dirt where the wheels throw it: the sills, behind each wheel, across the tail
    float axle = fx3.w > 0.3 ? fx3.w : hl * 0.6;
    float low = smoothstep(0.62, 0.16, lp.y);                                                     // the sills and the bottoms of the bumpers
    float side = smoothstep(hw - 0.34, hw - 0.06, abs(lp.x));
    float bf = lp.z - axle, br = lp.z + axle;                                                     // spray fans out behind each wheel
    float spray = side * smoothstep(0.95, 0.30, lp.y) * max(smoothstep(-1.05, -0.42, bf) * smoothstep(-0.18, -0.36, bf), smoothstep(-0.85, -0.42, br) * smoothstep(-0.18, -0.36, br));
    float tail = smoothstep(-hl + 0.45, -hl + 0.05, lp.z) * smoothstep(1.05, 0.35, lp.y);         // the wake pulls it up over the tail
    float n = fbm(lp.zy * float2(2.2, 5.0) + lp.x * 1.7), sp = vnoise(lp.zy * 46.0 + lp.x * 31.0);
    float streak = vnoise(float2(lp.z * 1.3 + lp.x * 0.7, lp.y * 22.0));                          // drawn out along the car by the air
    float heavy = saturate(dirt * (1.05 * low + 0.85 * spray + 0.60 * tail) * (0.45 + 0.75 * n + 0.25 * streak));
    heavy = smoothstep(0.16, 0.78, heavy) * (0.8 + 0.2 * sp);
    float film = dirt * (0.10 + 0.16 * n) * (0.6 + 0.4 * saturate(Ng.y)) * (0.75 + 0.25 * sp);   // dust settles on what faces up
    if (glass) { heavy *= 0.45; film = film * 0.6 + dirt * 0.05; }
    float m = saturate(max(heavy * 0.86, film));
    float3 mud = mix(float3(0.21, 0.175, 0.13), float3(0.085, 0.072, 0.058), saturate(heavy * 1.2 - 0.25) * (0.6 + 0.4 * sp));   // dry dust is pale, caked dirt dark
    s.albedo = mix(s.albedo, mud, m);
    s.rough = mix(s.rough, 0.9, saturate(m * 1.6)); s.metal *= 1.0 - m; s.N = normalize(mix(s.N, Ng, m * 0.8)); s.emi *= 1.0 - 0.6 * heavy;
  }
}

// ---------------------------------------------------------------- G-buffer
struct VIn {
  float3 pos [[attribute(0)]];
  float4 nrm [[attribute(1)]];
  float4 col [[attribute(2)]];
  float4 emi [[attribute(3)]];
  float2 uv [[attribute(4)]];
};
struct VOut {
  float4 position [[position]];
  float3 wpos;
  float3 nrm;
  float4 col;
  float3 emi;
  float2 uv;
  float4 curClip;
  float4 prevClip;
  float mat [[flat]];
  float3 lpos; float4 fx [[flat]]; float4 fx2 [[flat]]; float4 fx3 [[flat]];   // the player's car: position in its own space, and its condition
};
struct GOut {
  float4 albedo [[color(0)]];
  float4 normal [[color(1)]];
  float4 emissive [[color(2)]];
  float2 motion [[color(3)]];
};

// vehicle lamps (material 28): which lamp a vertex belongs to is in uv.x, the switches are in the instance tint's w
// (1 lamps on, 2 braking, 4 left indicator, 8 right indicator, 16 roof sign); see traffic.h
static float lampGain(float which, float flags) {
  int f = int(flags + 0.5), w = int(which + 0.5);
  float on = float(f & 1);
  return w == 2 ? ((f & 2) != 0 ? 1.0 : 0.26 * on) : w == 3 ? float((f >> 2) & 1) : w == 4 ? float((f >> 3) & 1) : w == 5 ? float((f >> 4) & 1) : w == 7 ? float((f >> 1) & 1) : on;
}

vertex VOut gbufferVS(VIn in [[stage_in]], uint iid [[instance_id]], constant Uniforms &u [[buffer(1)]], const device Instance *inst [[buffer(2)]]) {
  Instance I = inst[iid];
  float3 lp = in.pos, ln = in.nrm.xyz;
  if ((I.fx.x == 1.0 || I.fx.x == 4.0) && dot(I.fx2, float4(1.0)) > 0.004) {   // the player's car, damaged: the bodywork is pushed in where it was hit
    float3 n0 = normalize(ln), d0 = carDent(lp, I.fx2, I.fx3.x, I.fx3.y); const float e = 0.03;
    float s0 = dot(d0, n0);
    ln = normalize(n0 - float3(dot(carDent(lp + float3(e, 0, 0), I.fx2, I.fx3.x, I.fx3.y), n0) - s0, dot(carDent(lp + float3(0, e, 0), I.fx2, I.fx3.x, I.fx3.y), n0) - s0, dot(carDent(lp + float3(0, 0, e), I.fx2, I.fx3.x, I.fx3.y), n0) - s0) / e) * length(ln);
    lp += d0;
  }
  float4 wp = I.model * float4(lp, 1.0);
  VOut o;
  o.lpos = in.pos; o.fx = I.fx; o.fx2 = I.fx2; o.fx3 = I.fx3;
  o.position = u.viewProj * wp;
  o.wpos = wp.xyz;
  o.nrm = (I.model * float4(ln, 0.0)).xyz;
  // the instance tint recolours only pure-white vertices (coats, NPC paint, umbrellas)
  float tw = step(0.985, min(in.col.r, min(in.col.g, in.col.b)));
  o.col = float4(pow(in.col.rgb, float3(2.2)) * mix(float3(1.0), I.tint.rgb, tw), in.col.a);
  if (I.fx3.z > 0.5 && I.fx.x == 1.0 && round(in.nrm.w * 127.0) == 14.0 && in.emi.a < 0.002) o.col.rgb = I.tint.rgb;   // the player's car resprayed: the paint covers the model's own livery (tune.h)
  o.emi = pow(in.emi.rgb, float3(2.2)) * in.emi.a * 8.0;
  o.uv = in.uv;
  o.curClip = u.viewProjNoJ * wp;
  o.prevClip = u.prevViewProj * (I.prev * float4(lp, 1.0));
  o.mat = round(in.nrm.w * 127.0);
  if (o.mat == 28.0) { o.emi *= lampGain(in.uv.x, I.tint.w); o.mat = 0.0; o.uv = float2(0.0); }
  return o;
}

fragment GOut gbufferFS(VOut in [[stage_in]], constant Uniforms &u [[buffer(1)]], texture2d<float> atlas [[texture(0)]], texture2d_array<float> photos [[texture(1)]], texture2d_array<float> plants [[texture(2)]],
                        texture2d_array<float> matA [[texture(3)]], texture2d_array<float> matN [[texture(4)]], texture2d_array<float> models [[texture(5)]]) {
  Surface s = evalSurface(int(in.mat), in.wpos, normalize(in.nrm), in.col.rgb, in.col.a, in.emi, in.uv, u.camPos.w, u.moonDir.w, atlas, photos, matA, matN, -1.0, u);
  if (in.fx.x > 0.5) carFx(s, int(in.mat), in.lpos, normalize(in.nrm), normalize(u.camPos.xyz - in.wpos), in.col, in.emi, in.fx, in.fx2, in.fx3);
  if (int(in.mat) == 24) {   // a tree or shrub: one of the baked pictures of a real model, cut out along its own outline
    constexpr sampler ps(filter::linear, mip_filter::linear, address::clamp_to_edge, max_anisotropy(4));
    float4 t = plants.sample(ps, in.uv, uint(in.col.a * 64.0 + 0.5), bias(-0.6));
    if (t.a < 0.38) discard_fragment();
    // close to the camera the real model takes over: the card thins out over a few metres as the model fills in
    if (u.screen.w > -1.0 && length(in.wpos.xz - u.camPos.xz) < 66.0 + 12.0 * hash21(floor(in.position.xy))) discard_fragment();
    s.albedo = seasonFoliage(t.rgb, in.wpos, saturate(1.6 - in.uv.y * 2.2), u) * in.col.rgb * 2.7; s.rough = 0.92; s.metal = 0.0; s.alpha = 1.0;
  }
  if (int(in.mat) == 26 || int(in.mat) == 27) {   // a real model (tree, shrub, street furniture) with its own picture
    constexpr sampler rs(filter::linear, mip_filter::linear, address::repeat, max_anisotropy(4));
    float4 t = models.sample(rs, in.uv, uint(in.col.a * 255.0 + 0.5), bias(-0.5));
    if (int(in.mat) == 27) {
      if (t.a < 0.42) discard_fragment();
      if (length(in.wpos.xz - u.camPos.xz) > 66.0 + 12.0 * hash21(floor(in.position.xy))) discard_fragment();
      float3 Vd = normalize(u.camPos.xyz - in.wpos);
      if (dot(s.N, Vd) < 0.0) s.N = -s.N;                       // a leaf is lit from whichever side it is seen
      s.N = normalize(s.N + float3(0.0, 0.6 + 2.2 * in.emi.r, 0.0));   // and a canopy catches light from above (blossom, flagged in emi, lets it through from every side)
    } else if (length(in.wpos.xz - u.camPos.xz) > 78.0) discard_fragment();
    s.albedo = seasonFoliage(t.rgb, in.wpos, saturate(s.N.y * 1.4), u) * in.col.rgb * (int(in.mat) == 27 ? 1.5 : 1.0); s.rough = int(in.mat) == 27 ? 0.85 : 0.9; s.metal = 0.0; s.alpha = 1.0; s.emi = int(in.mat) == 26 ? s.albedo * in.emi.g : float3(0.0);   // (emi.g on a character: people inside a vehicle, who would otherwise be black behind its glass at night, keep a little of their own colour)
  }
  if (s.alpha < 0.5) discard_fragment();
  // car glass is see-through: a per-frame stipple that the temporal upscaler blends into transparency
  if (int(in.mat) == 13) {
    int2 ip = int2(in.position.xy);
    if (((ip.x + ip.y + int(u.screen.z)) & 1) == 0) discard_fragment();
  }
  GOut o;
  o.albedo = float4(s.albedo, s.rough);
  o.normal = float4(s.N, s.metal);
  o.emissive = float4(s.emi, 1.0);
  float2 cur = in.curClip.xy / in.curClip.w, prev = in.prevClip.xy / in.prevClip.w;
  o.motion = (prev - cur) * float2(0.5, -0.5);
  return o;
}

// ---------------------------------------------------------------- full-screen triangle
struct FSOut { float4 position [[position]]; float2 uv; };
vertex FSOut fullscreenVS(uint vid [[vertex_id]]) {
  FSOut o;
  float2 p = float2((vid << 1) & 2, vid & 2);
  o.position = float4(p * 2.0 - 1.0, 0.0, 1.0);
  o.uv = float2(p.x, 1.0 - p.y);
  return o;
}

// ---------------------------------------------------------------- lighting
static float3 skyColor(float3 d, constant Uniforms &u) {
  float h = clamp(d.y, -0.1, 1.0);
  float nk = E_MOON.w, cov = E_HOR.w, flash = E_WX.w;
  // a clear night: deep blue overhead, paling to blue-green toward the horizon
  float3 c = mix(float3(0.026, 0.066, 0.110), float3(0.011, 0.027, 0.068), smoothstep(0.0, 0.25, h));
  c = mix(c, float3(0.004, 0.009, 0.027), smoothstep(0.2, 0.85, h)) * nk;
  // the city's own light on the low air: mostly cool white, a trace of neon magenta right on the horizon
  c += (float3(0.055, 0.072, 0.100) * exp(-max(h, 0.0) * 7.0) + float3(0.045, 0.018, 0.040) * exp(-abs(h) * 20.0)) * E_GEO.y * nk;
  // dusk, dawn and the overcast day: the sky's own gradient, and a pale glow over the place where the sun is
  float3 sd = normalize(E_SUN.xyz);
  float sa = saturate(dot(normalize(d.xz + float2(1e-5, 0.0)), normalize(sd.xz)) * 0.5 + 0.5), mus = dot(d, sd);
  c += mix(E_HOR.rgb, E_ZEN.rgb, pow(saturate(h), 0.45)) + E_TWI.rgb * exp(-max(h, 0.0) * 5.5) * sa * sa * sa;
  float3 md = normalize(E_MOON.xyz);
  float mu = dot(d, md);
  // broken cloud, silvered where it faces the moon and lit from below near the horizon; it closes over by day and in the rain
  float2 cp = d.xz / max(d.y + 0.12, 0.05);
  float cl = smoothstep(0.50 - cov * 0.40, 0.84 - cov * 0.46, fbm(cp * 0.9 + float2(3.1, 1.7)) * 0.7 + fbm(cp * 2.3 + float2(7.7, 2.2)) * 0.3) * smoothstep(0.02 * (1.0 - cov), 0.22 - 0.2 * cov, h);
  float3 cloudCol = (float3(0.030, 0.042, 0.062) + float3(0.10, 0.12, 0.16) * pow(saturate(mu), 6.0) * smoothstep(0.0, 0.1, md.y)) * nk + float3(0.040, 0.040, 0.052) * exp(-h * 5.0) * E_GEO.y * nk;
  cloudCol += (E_HOR.rgb * 0.8 + E_ZEN.rgb * 0.25) * (0.72 + 0.4 * fbm(cp * 1.7 + 11.0)) + E_TWI.rgb * 0.5 * sa * sa * exp(-h * 3.0) + E_SUN.w * float3(0.30, 0.28, 0.25) * pow(saturate(mus), 5.0);
  // lightning inside the cloud, a long way off
  float2 bz = float2(cos(E_WX2.y), sin(E_WX2.y));
  float fl = flash * pow(saturate(dot(normalize(d.xz + float2(1e-5, 0.0)), bz) * 0.5 + 0.5), 3.0) * exp(-max(h, 0.0) * 2.2);
  cloudCol += float3(0.55, 0.66, 0.95) * (fl * 0.9 + flash * 0.04);
  c += float3(0.30, 0.36, 0.55) * fl * 0.5;
  // stars of different brightness and colour, hidden where there is cloud
  float r = hash31(floor(d * 300.0));
  float st = step(0.9965, r) * smoothstep(0.05, 0.4, h) * (0.35 + 0.65 * fract(r * 733.0));
  c += mix(float3(0.75, 0.85, 1.0), float3(1.0, 0.9, 0.75), fract(r * 91.0)) * st * 0.9 * (1.0 - cl) * E_ZEN.w;
  c = mix(c, cloudCol, cl * mix(0.75, 0.96, cov));
  // the moon and its halo; the sun as a pale disc where the cloud lets it through
  float m = smoothstep(0.9993, 0.9996, mu) * smoothstep(-0.02, 0.03, md.y);
  c += (float3(0.10, 0.13, 0.20) * pow(saturate(mu), 180.0) * 0.6 + float3(0.03, 0.04, 0.07) * pow(saturate(mu), 12.0)) * nk;
  c += E_SUN.w * float3(1.0, 0.93, 0.85) * (smoothstep(0.99975, 0.99990, mus) * 5.0 + pow(saturate(mus), 300.0) * 0.5 + pow(saturate(mus), 24.0) * 0.10);
  c += m * float3(2.3, 2.3, 2.1) * (1.0 - cl * 0.6) * (0.25 + 0.75 * nk);
  // fog takes the horizon first, then the whole sky
  return mix(c, E_FOG.rgb, saturate(E_TWI.w * 1.15) * exp(-max(d.y, 0.0) * mix(16.0, 1.6, E_TWI.w)));
}
static float D_GGX(float NoH, float a) { float a2 = a * a, d = NoH * NoH * (a2 - 1.0) + 1.0; return a2 / (3.14159265 * d * d + 1e-5); }
static float V_Smith(float NoV, float NoL, float a) { float k = a * 0.5; return 0.25 / ((NoV * (1.0 - k) + k) * (NoL * (1.0 - k) + k) + 1e-5); }
static float3 brdf(float3 N, float3 V, float3 L, float3 albedo, float rough, float metal) {
  float3 H = normalize(V + L + float3(0, 1e-5, 0));
  float NoL = saturate(dot(N, L)), NoV = saturate(dot(N, V)) + 1e-4, NoH = saturate(dot(N, H)), VoH = saturate(dot(V, H));
  float a = max(rough * rough, 0.002);
  float3 F0 = mix(float3(0.04), albedo, metal);
  float3 F = F0 + (1.0 - F0) * pow(1.0 - VoH, 5.0);
  return (albedo * (1.0 - metal) * (1.0 - F) / 3.14159265 + F * min(D_GGX(NoH, a) * V_Smith(NoV, NoL, a), 40.0)) * NoL;
}
static float3 ambient(float3 N, float3 albedo, float metal) {
  return mix(float3(0.012, 0.014, 0.018), float3(0.034, 0.047, 0.082), N.y * 0.5 + 0.5) * albedo * (1.0 - metal * 0.7);   // moonlit sky above, a little bounce from below
}
// what fills the shadows: the town's own glow at night (k), the sky by day, and for an instant the lightning
static float3 ambientEnv(float3 N, float3 albedo, float metal, float k, constant Uniforms &u) {
  return ambient(N, albedo, metal) * (k * E_GEO.y) + (E_AMB.rgb * mix(0.42, 1.0, N.y * 0.5 + 0.5) + float3(0.42, 0.50, 0.70) * E_WX.w * (0.5 + 0.5 * N.y)) * albedo * (1.0 - metal * 0.7);
}
static float lightAtten(float dist2, float r) { float w = saturate(1.0 - pow(sqrt(dist2) / r, 4.0)); return w * w / (dist2 + 1.0); }

static bool occluded(float3 P, float3 dir, float maxDist, instance_acceleration_structure accel) {
  ray r; r.origin = P; r.direction = dir; r.min_distance = 0.03; r.max_distance = maxDist;
  intersector<triangle_data, instancing> it;
  it.accept_any_intersection(true);
  it.assume_geometry_type(geometry_type::triangle);
  it.force_opacity(forced_opacity::opaque);
  return it.intersect(r, accel).type != intersection_type::none;
}

// town lights near P, from the world-space grid
static float3 gridLights(float3 P, float3 N, float3 V, float3 albedo, float rough, float metal, constant Uniforms &u,
                         const device Light *lights, const device uint *cells, const device uint *lightIdx,
                         bool shadows, instance_acceleration_structure accel) {
  float3 col = float3(0.0);
  if (E_KEY.w <= 0.0) return col;   // daylight: the lamps are off
  float cs = u.grid.z;
  int cx = int(floor((P.x - u.grid.x) / cs)), cz = int(floor((P.z - u.grid.y) / cs)), nx = int(u.gridDim.x), nz = int(u.gridDim.y);
  if (cx < 0 || cz < 0 || cx >= nx || cz >= nz) return col;
  uint ci = uint(cz * nx + cx) * 2u, start = cells[ci], count = min(cells[ci + 1u], uint(u.gridDim.z));
  for (uint i = 0u; i < count; ++i) {
    Light L = lights[lightIdx[start + i]];
    float3 d = L.posRadius.xyz - P;
    float dist2 = dot(d, d), r = L.posRadius.w;
    if (dist2 > r * r) continue;
    float dist = sqrt(max(dist2, 1e-6));
    float3 c = brdf(N, V, d / dist, albedo, rough, metal) * L.color.rgb * lightAtten(dist2, r);
    if (shadows && L.color.w > 0.5 && dot(c, float3(1.0)) > 0.002 && occluded(P + N * 0.03, d / dist, dist - 0.3, accel)) continue;
    col += c;
  }
  return col * E_KEY.w;
}

static float3 spotLights(float3 P, float3 N, float3 V, float3 albedo, float rough, float metal, constant Uniforms &u, bool shadows, instance_acceleration_structure accel) {
  float3 col = float3(0.0);
  int n = int(u.gridDim.w);
  for (int i = 0; i < n; ++i) {
    Spot s = u.spots[i];
    float3 d = P - s.posRange.xyz;
    float dist2 = dot(d, d), range = s.posRange.w;
    if (dist2 > range * range) continue;
    float dist = sqrt(max(dist2, 1e-6));
    float3 L = d / dist;
    float cosA = dot(L, s.dirCos.xyz);
    if (cosA < s.dirCos.w) continue;
    // low-beam shaping: soft cone edge, sharp cut-off above the beam axis, hot spot just below it
    float cone = smoothstep(s.dirCos.w, s.dirCos.w + 0.18, cosA);
    float cutoff = 1.0 - smoothstep(0.0, 0.035, L.y - s.dirCos.y);
    float hot = 1.0 + 2.5 * exp(-(1.0 - cosA) * 60.0);
    float w = saturate(1.0 - pow(dist / range, 4.0));
    float3 c = brdf(N, V, -L, albedo, rough, metal) * s.color.rgb * cone * cutoff * hot * w * w / (dist2 + 1.0);
    if (dot(c, float3(1.0)) < 0.002) continue;
    if (shadows && occluded(P + N * 0.03, -L, dist - 0.25, accel)) continue;
    col += c;
  }
  return col;
}

fragment float4 lightingFS(FSOut in [[stage_in]],
                           constant Uniforms &u [[buffer(0)]],
                           const device Light *lights [[buffer(1)]],
                           const device uint *cells [[buffer(2)]],
                           const device uint *lightIdx [[buffer(3)]],
                           const device RVertex *verts [[buffer(4)]],
                           const device uint *indices [[buffer(5)]],
                           const device RTInst *rtInst [[buffer(6)]],
                           const device Instance *inst [[buffer(7)]],
                           instance_acceleration_structure accel [[buffer(8)]],
                           texture2d<float> gAlbedo [[texture(0)]],
                           texture2d<float> gNormal [[texture(1)]],
                           texture2d<float> gEmissive [[texture(2)]],
                           depth2d<float> gDepth [[texture(3)]],
                           texture2d<float> atlas [[texture(4)]], texture2d_array<float> photos [[texture(5)]],
                           texture2d_array<float> matA [[texture(6)]], texture2d_array<float> matN [[texture(7)]]) {
  uint2 px = uint2(in.position.xy);
  float depth = gDepth.read(px);
  float2 ndc = float2(in.uv.x * 2.0 - 1.0, 1.0 - in.uv.y * 2.0);
  float4 wp = u.invViewProj * float4(ndc, depth, 1.0);
  float3 P = wp.xyz / wp.w, cam = u.camPos.xyz, V = normalize(cam - P);
  if (depth >= 1.0) return float4(skyColor(-V, u), 1.0);

  float4 a = gAlbedo.read(px), n = gNormal.read(px);
  float3 albedo = a.rgb, N = normalize(n.xyz), emi = gEmissive.read(px).rgb;
  float rough = a.a, metal = n.a, time = u.camPos.w, wet = u.moonDir.w;
  bool rt = u.screen.w > 0.5;
  float dist = length(cam - P);
  if (metal > 1.5) return float4(mix(mix(emi * E_GEO.z, float3(0.07, 0.045, 0.085) * E_MOON.w * E_GEO.y + E_FOG.rgb * (1.0 - E_MOON.w * E_GEO.y), 0.35 + 0.25 * E_GEO.w), E_FOG.rgb, saturate(E_TWI.w * 1.1)), 1.0);   // mountains: self-shaded, and lost in fog

  float3 col = ambientEnv(N, albedo, metal, 2.3, u);   // the town's own glow fills the shadows
  if (rt && E_GEO.w > 0.02 && dist < 150.0) {   // by day the sky is the light: one short ray toward it tells how much of it this point sees
    float3 rn = float3(hash31(float3(in.position.xy, u.screen.z + 3.0)), hash31(float3(in.position.yx, u.screen.z + 11.0)), hash31(float3(in.position.xy * 1.3, u.screen.z + 19.0))) * 2.0 - 1.0;
    float3 ad = normalize(N + float3(0.0, 0.35, 0.0) + rn * 0.75);
    if (dot(ad, N) > 0.05 && occluded(P + N * 0.05, ad, 7.0, accel)) col -= E_AMB.rgb * mix(0.42, 1.0, N.y * 0.5 + 0.5) * albedo * (1.0 - metal * 0.7) * 0.62;
  }
  // moonlight with a ray-traced shadow
  float3 Lm = normalize(u.moonDir.xyz);
  float3 moon = brdf(N, V, Lm, albedo, rough, metal) * E_KEY.rgb;   // a bright moon (the country beyond the street lamps is seen by it), or the sun through cloud
  if (rt && dot(moon, float3(1.0)) > 0.001 && occluded(P + N * 0.04, Lm, 400.0, accel)) moon = float3(0.0);
  col += moon;
  col += gridLights(P, N, V, albedo, rough, metal, u, lights, cells, lightIdx, rt && dist < 90.0, accel);
  col += spotLights(P, N, V, albedo, rough, metal, u, rt, accel);

  // reflections: ray traced on glossy surfaces (wet road, puddles, glass, paint)
  float3 F0 = mix(float3(0.04), albedo, saturate(metal));
  float3 F = F0 + (1.0 - F0) * pow(1.0 - saturate(dot(N, V)), 5.0);
  float gloss = (1.0 - rough) * (1.0 - rough);
  float3 R = reflect(-V, N);
  float3 refl = skyColor(R, u);
  if (rt && rough < 0.45 && dist < 220.0) {
    // jitter the ray inside the roughness cone; the temporal upscaler accumulates it into a soft reflection
    float3 rnd = float3(hash31(float3(in.position.xy, u.screen.z)), hash31(float3(in.position.yx, u.screen.z + 7.0)), hash31(float3(in.position.xy * 1.7, u.screen.z + 13.0))) * 2.0 - 1.0;
    float3 Rj = normalize(R + rnd * rough * rough * 0.7);
    if (dot(Rj, N) < 0.02) Rj = R;
    ray r; r.origin = P + N * 0.04; r.direction = Rj; r.min_distance = 0.02; r.max_distance = 260.0;
    intersector<triangle_data, instancing> it;
    it.assume_geometry_type(geometry_type::triangle);
    it.force_opacity(forced_opacity::opaque);
    auto hit = it.intersect(r, accel);
    if (hit.type != intersection_type::none) {
      RTInst ri = rtInst[hit.instance_id];
      uint b = ri.firstIndex + hit.primitive_id * 3u;
      RVertex v0 = verts[indices[b]], v1 = verts[indices[b + 1u]], v2 = verts[indices[b + 2u]];
      float2 bc = hit.triangle_barycentric_coord;
      float w0 = 1.0 - bc.x - bc.y;
      Instance I = inst[ri.instance];
      float3 hn = normalize((I.model * float4(float3(v0.nm.xyz) * w0 + float3(v1.nm.xyz) * bc.x + float3(v2.nm.xyz) * bc.y, 0.0)).xyz);
      float3 hc = pow((float3(v0.col.rgb) * w0 + float3(v1.col.rgb) * bc.x + float3(v2.col.rgb) * bc.y) / 255.0, float3(2.2)) * (min(v0.col.r, min(v0.col.g, v0.col.b)) >= 252 ? I.tint.rgb : float3(1.0));
      if (I.fx3.z > 0.5 && I.fx.x == 1.0 && int(v0.nm.w) == 14 && v0.emi.a == 0) hc = I.tint.rgb;   // (a resprayed car: see gbufferVS)
      float4 he4 = (float4(v0.emi) * w0 + float4(v1.emi) * bc.x + float4(v2.emi) * bc.y) / 255.0;
      float3 he = pow(he4.rgb, float3(2.2)) * he4.a * 8.0;
      float2 huv = float2(v0.uv) * w0 + float2(v1.uv) * bc.x + float2(v2.uv) * bc.y;
      float3 hp = r.origin + Rj * hit.distance;
      if (dot(hn, Rj) > 0.0) hn = -hn;
      int hm = int(v0.nm.w);
      if (hm == 28) { he *= lampGain(v0.uv.x, I.tint.w); hm = 0; }
      Surface s = evalSurface(hm, hp, hn, hc, float(v0.col.a) / 255.0, he, huv, time, wet, atlas, photos, matA, matN, 2.0, u);
      float3 hv = -Rj;
      float3 hcol = s.emi + ambientEnv(s.N, s.albedo, s.metal, 1.0, u) + brdf(s.N, hv, Lm, s.albedo, s.rough, s.metal) * E_KEY.rgb * (E_MOON.w > 0.5 ? 0.16 : 0.6);
      hcol += gridLights(hp, s.N, hv, s.albedo, max(s.rough, 0.3), s.metal, u, lights, cells, lightIdx, false, accel);
      hcol += spotLights(hp, s.N, hv, s.albedo, max(s.rough, 0.3), s.metal, u, false, accel);
      refl = mix(min(hcol, float3(6.0)), float3(0.095, 0.058, 0.10) * E_MOON.w * E_GEO.y + E_FOG.rgb * (1.0 - E_MOON.w * E_GEO.y), 1.0 - exp(-hit.distance * 0.0052 * (1.0 + 2.0 * E_TWI.w)));   // clamp fireflies
    }
  }
  col += refl * F * gloss;
  col += emi;

  // night haze
  float haze = dist * 0.0034 * E_FOG.w;   // rain brings the mist down
  if (E_TWI.w > 0.002) {
    // low fog: it lies a few metres deep on the flat of the town, thickest over the canal, the river and the sea, and the hill stands clear of it
    const float FH = 6.0;
    float k = (P.y - cam.y) / FH, along = abs(k) > 1e-3 ? (1.0 - exp(-k)) / k : 1.0;
    float3 Pm = mix(cam, P, 0.6);
    float pool = 0.42 + 1.1 * exp(-abs(Pm.x + 575.0) / 80.0) + 1.1 * exp(-abs(Pm.x - 658.0) / 100.0) + 1.3 * smoothstep(110.0, -30.0, Pm.z - E_GEO.x);
    haze += E_TWI.w * 0.030 * pool * exp(-max(cam.y, 0.0) / FH) * along * dist;
  }
  col = mix(col, E_FOG.rgb, 1.0 - exp(-haze));
  if (E_KEY.w > 0.0) {
    // Light you can see in the air: every lamp near the line of sight lights the mist and rain between the eye and the surface. Three
    // stretches of the view ray each take the lamps of the grid cell at their middle, and the glow of a point lamp along a straight
    // line has an exact answer, so there is no marching. Thin on a clear night, thick in rain and fog.
    float dens = haze / max(dist, 1.0) * 26.0;
    float3 rd = (P - cam) / max(dist, 1e-3), glow = float3(0.0);
    const float SEG[4] = {0.0, 18.0, 42.0, 80.0};
    float cs = u.grid.z; int nx = int(u.gridDim.x), nz = int(u.gridDim.y);
    for (int k = 0; k < 3; ++k) {
      float t0 = SEG[k], t1 = min(SEG[k + 1], dist);
      if (t1 <= t0) break;
      float3 M = cam + rd * (0.5 * (t0 + t1));
      int cx = int(floor((M.x - u.grid.x) / cs)), cz = int(floor((M.z - u.grid.y) / cs));
      if (cx < 0 || cz < 0 || cx >= nx || cz >= nz) continue;
      uint ci = uint(cz * nx + cx) * 2u, start = cells[ci], count = min(cells[ci + 1u], 14u);
      for (uint i = 0u; i < count; ++i) {
        Light L = lights[lightIdx[start + i]];
        float3 q = L.posRadius.xyz - cam; float tc = dot(q, rd), h2 = max(dot(q, q) - tc * tc, 0.04), r = L.posRadius.w;
        if (h2 > r * r) continue;
        float h = sqrt(h2);
        glow += L.color.rgb * ((atan((t1 - tc) / h) - atan((t0 - tc) / h)) / h) * (1.0 - h2 / (r * r));
      }
    }
    col += min(glow * dens * E_KEY.w * 0.0009, float3(0.9));
  }
  return float4(col, 1.0);
}

// ---------------------------------------------------------------- particles
struct PVert { packed_float3 pos; float kind; packed_float2 uv; packed_float2 pad; packed_float4 col; };
struct POut { float4 position [[position]]; float2 uv; float4 col; float kind [[flat]]; };
vertex POut particleVS(uint vid [[vertex_id]], constant Uniforms &u [[buffer(0)]], const device PVert *p [[buffer(1)]]) {
  PVert v = p[vid];
  POut o;
  o.position = u.viewProj * float4(float3(v.pos), 1.0);
  o.uv = float2(v.uv); o.col = float4(v.col); o.kind = v.kind;
  return o;
}
fragment float4 particleFS(POut in [[stage_in]]) {
  float2 q = in.uv * 2.0 - 1.0;
  float d = length(q), a;
  int k = int(in.kind);
  if (k == 0) {                                  // smoke puff: soft, lumpy
    a = exp(-d * d * 3.0) * smoothstep(1.0, 0.7, d) * (0.75 + 0.25 * vnoise(in.uv * 5.0 + in.col.a * 31.0));
  } else if (k == 1) {                           // petal
    a = smoothstep(1.0, 0.8, length(q * float2(1.0, 1.9)));
  } else if (k == 2) {                           // rain streak
    a = smoothstep(1.0, 0.0, abs(q.x)) * smoothstep(1.0, 0.6, abs(q.y));
  } else if (k == 4) {                           // tyre mark on the road
    a = smoothstep(1.0, 0.55, abs(q.y)) * (0.8 + 0.2 * vnoise(in.uv * float2(9.0, 2.0)));
  } else {                                       // light halo / flame core / spark
    a = exp(-d * d * 5.0) * 0.8 + exp(-d * 9.0) * 0.6;
    a *= smoothstep(1.0, 0.85, d);
  }
  return in.col * a;                              // premultiplied: alpha 0 = additive
}

// ---------------------------------------------------------------- bloom
struct BloomParams { float4 p; };  // threshold (0 = off), strength, texelX, texelY
fragment float4 bloomDownFS(FSOut in [[stage_in]], constant BloomParams &b [[buffer(0)]], texture2d<float> src [[texture(0)]]) {
  constexpr sampler smp(filter::linear, address::clamp_to_edge);
  float2 t = b.p.zw;
  float3 c = (src.sample(smp, in.uv + t * float2(-1, -1)).rgb + src.sample(smp, in.uv + t * float2(1, -1)).rgb +
              src.sample(smp, in.uv + t * float2(-1, 1)).rgb + src.sample(smp, in.uv + t * float2(1, 1)).rgb) * 0.25;
  if (b.p.x > 0.0) {
    float l = max(c.r, max(c.g, c.b));
    c *= saturate((l - b.p.x) / max(l, 1e-4));       // soft threshold keeps colour
    c = min(c, float3(30.0));
  }
  return float4(c, 1.0);
}
fragment float4 bloomUpFS(FSOut in [[stage_in]], constant BloomParams &b [[buffer(0)]], texture2d<float> src [[texture(0)]]) {
  constexpr sampler smp(filter::linear, address::clamp_to_edge);
  float2 t = b.p.zw;
  float3 c = (src.sample(smp, in.uv + t * float2(-1, 0)).rgb + src.sample(smp, in.uv + t * float2(1, 0)).rgb +
              src.sample(smp, in.uv + t * float2(0, -1)).rgb + src.sample(smp, in.uv + t * float2(0, 1)).rgb) * 0.25;
  return float4(c * b.p.y, 1.0);
}

// ---------------------------------------------------------------- post
static float3 aces(float3 c) {
  const float3x3 I = float3x3(float3(0.59719, 0.07600, 0.02840), float3(0.35458, 0.90834, 0.13383), float3(0.04823, 0.01566, 0.83777));
  const float3x3 O = float3x3(float3(1.60475, -0.10208, -0.00327), float3(-0.53108, 1.10813, -0.07276), float3(-0.07367, -0.00605, 1.07602));
  float3 v = I * c;
  return saturate(O * ((v * (v + 0.0245786) - 0.000090537) / (v * (0.983729 * v + 0.4329510) + 0.238081)));
}
static float cocAt(float2 uv, constant Uniforms &u, depth2d<float> gDepth) {
  constexpr sampler ps(filter::nearest, address::clamp_to_edge);
  float d = gDepth.sample(ps, uv);
  float4 wp = u.invViewProj * float4(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, d, 1.0);
  float dist = d >= 1.0 ? 400.0 : length(wp.xyz / wp.w - u.camPos.xyz), f = u.lens.x;
  // sharp in a band round the subject, falling soft in front and (more gently) behind
  return dist > f ? saturate((dist - f) / (f * 1.6 + 6.0) - 0.12) : 0.3 * saturate((f - dist) / (f * 0.8 + 1.0) - 0.35);   // the ground in front stays readable
}
fragment float4 postFS(FSOut in [[stage_in]], constant Uniforms &u [[buffer(0)]], texture2d<float> hdr [[texture(0)]], texture2d<float> bloom [[texture(1)]],
                       texture2d<float> gMotion [[texture(2)]], depth2d<float> gDepth [[texture(3)]]) {
  constexpr sampler smp(filter::linear, address::clamp_to_edge);
  float2 q = in.uv - 0.5;
  // lens: depth of field and motion blur in one gather. Each tap is offset by a point on the aperture disc (scaled by how far out
  // of focus this pixel is) and by a point along the pixel's motion over the frame (a 180-degree shutter).
  float coc = u.lens.y > 0.0 ? cocAt(in.uv, u, gDepth) : 0.0;
  float2 mv = gMotion.sample(smp, in.uv).xy * 0.5 * u.lens.z;
  float ml = length(mv);
  float mlMax = 0.014 * max(1.0, u.lens.z * u.lens.z);   // a short shutter when driving; in photo mode as long as the photographer asks
  if (ml > mlMax) mv *= mlMax / ml;
  float aspect = abs(dfdy(in.uv.y)) / max(abs(dfdx(in.uv.x)), 1e-8);
  float2 rad = float2(1.0 / aspect, 1.0) * coc * u.lens.y * 0.0075;
  float3 c = hdr.sample(smp, in.uv).rgb;
  if (coc > 0.01 || ml > 0.0006) {
    float wsum = 1.0;
    float n0 = hash21(in.position.xy + fract(u.camPos.w) * 61.0);
    const int TAPS = u.lens.z > 1.01 || u.lens.y > 1.2 ? 28 : 12;
    for (int i = 0; i < TAPS; i++) {
      float fi = (float(i) + n0) / float(TAPS), ang = float(i) * 2.39996 + n0 * 6.2832;
      float2 uv2 = in.uv + float2(cos(ang), sin(ang)) * sqrt(fi) * rad + mv * (fi - 0.5);
      // a tap that lands on something in focus (the car) must not smear into the soft background, and a still thing must not streak
      float w = 1.0;
      if (coc > 0.01) w *= mix(0.08, 1.0, saturate(cocAt(uv2, u, gDepth) * 1.6 / coc));
      if (ml > 0.0006) w *= mix(0.1, 1.0, saturate(length(gMotion.sample(smp, uv2).xy) * 0.5 * 2.0 / ml));
      // lamps and headlights are left out of the smear entirely (their glow is the bloom's job), so no light is ever drawn into a streak
      float3 tap = hdr.sample(smp, uv2).rgb;
      w *= 1.0 - smoothstep(1.5, 4.0, max(tap.r, max(tap.g, tap.b)));
      c += tap * w; wsum += w;
    }
    c /= wsum;
  }
  // sharpen what is in focus and still: an unsharp mask on compressed colour, so lamps grow no dark rings
  if (coc < 0.06 && ml < 0.003) {
    float2 px = float2(abs(dfdx(in.uv.x)), abs(dfdy(in.uv.y)));
    float3 n0 = hdr.sample(smp, in.uv + float2(px.x, 0)).rgb, n1 = hdr.sample(smp, in.uv - float2(px.x, 0)).rgb;
    float3 n2 = hdr.sample(smp, in.uv + float2(0, px.y)).rgb, n3 = hdr.sample(smp, in.uv - float2(0, px.y)).rgb;
    const float3 LW = float3(0.2126, 0.7152, 0.0722);
    float3 cc = c / (1.0 + dot(c, LW));
    float3 lo = min(min(n0 / (1.0 + dot(n0, LW)), n1 / (1.0 + dot(n1, LW))), min(n2 / (1.0 + dot(n2, LW)), n3 / (1.0 + dot(n3, LW))));
    float3 hi = max(max(n0 / (1.0 + dot(n0, LW)), n1 / (1.0 + dot(n1, LW))), max(n2 / (1.0 + dot(n2, LW)), n3 / (1.0 + dot(n3, LW))));
    float3 blur = (n0 / (1.0 + dot(n0, LW)) + n1 / (1.0 + dot(n1, LW)) + n2 / (1.0 + dot(n2, LW)) + n3 / (1.0 + dot(n3, LW))) * 0.25;
    float amt = u.lens.w > 0.0 ? u.lens.w : 0.6;
    float3 sh = clamp(cc + (cc - blur) * amt, min(lo, cc) * 0.85, max(hi, cc) * 1.1);
    c = sh / max(1.0 - dot(sh, LW), 0.02);
  }
  // a touch of colour fringing toward the corners
  float2 ca = q * dot(q, q) * 0.005;
  c.r += hdr.sample(smp, in.uv + ca).r - hdr.sample(smp, in.uv).r;
  c.b += hdr.sample(smp, in.uv - ca).b - hdr.sample(smp, in.uv).b;
  c = max(c, float3(0.0));
  // glow: wide, round bloom only (no lens streaks)
  float3 b = bloom.sample(smp, in.uv).rgb;
  c += b * 0.20;
  c = aces(c * u.grid.w / 0.6 * u.grade.x);
  // grade: blue-green shadows, clean neutral highlights, a little more contrast and colour
  float l = dot(c, float3(0.2126, 0.7152, 0.0722));
  c = mix(float3(l), c, 1.20);
  c = mix(c, c * c * (3.0 - 2.0 * c), 0.28);
  c += float3(0.000, 0.015, 0.027) * (1.0 - smoothstep(0.0, 0.3, l)) + float3(0.010, 0.010, 0.004) * smoothstep(0.3, 1.0, l);
  // the photographer's own adjustments (all neutral while driving)
  {
    c = mix(float3(dot(c, float3(0.2126, 0.7152, 0.0722))), c, u.grade.z);
    c = (c - 0.5) * u.grade.y + 0.5 + u.grade2.z;
    c *= float3(1.0 + 0.18 * u.grade2.x, 1.0, 1.0 - 0.18 * u.grade2.x);
    c = max(c, float3(0.0));
    float g = dot(c, float3(0.2126, 0.7152, 0.0722));
    int filt = int(u.grade2.y + 0.5);
    if (filt == 1) c = float3(g);                                                             // monochrome
    else if (filt == 2) c = float3(smoothstep(0.06, 0.8, g));                                // noir: hard black and white
    else if (filt == 3) c = mix(c, c * float3(0.82, 0.98, 1.18), 0.8);                        // cold
    else if (filt == 4) c = mix(c, c * float3(1.16, 1.0, 0.80), 0.8);                         // warm
    else if (filt == 5) c = mix(float3(g), c, 1.45) * 1.04;                                   // vivid
    else if (filt == 6) c = c * 0.86 + float3(0.055, 0.05, 0.06);                             // faded film
    else if (filt == 7) c = mix(c, float3(g) * float3(0.55, 1.0, 0.85) + c * float3(0.45, 0.0, 0.15), 0.55);   // teal night
    c = mix(c, g * float3(1.07, 0.92, 0.72), u.grade2.w);                                     // sepia
  }
  c *= 1.0 - 0.42 * u.grade.w * smoothstep(0.08, 0.55, dot(q, q) * 1.6);
  c += (hash21(in.position.xy + fract(u.camPos.w) * 100.0) - 0.5) * 0.014;
  return float4(saturate(c), 1.0);
}
