#include <functional>
#include <cstdlib>
#include <cstdio>
// Procedural town generator (C++ port of the three.js prototype's logic).
// Road network → roads, junctions, sidewalks → buildings along every road →
// backdrop blocks → street lamps, shop lights and alley lanterns as real lights.
#include "scene.h"

#include "meshbuild.h"
#include "crash.h"
#include "materials.inc"
using namespace mb;

namespace {

// ---------- road network ----------
struct RoadClass { float w, walk; };
const RoadClass AVENUE = {14.f, 4.2f}, STREET = {10.5f, 3.2f}, ALLEY = {7.2f, 1.6f};
enum Cls { C_AVENUE, C_STREET, C_ALLEY };
const RoadClass &rc(Cls c) { return c == C_AVENUE ? AVENUE : c == C_STREET ? STREET : ALLEY; }

struct Node { float x, z, r = 0; std::vector<int> edges; };
struct Sample { float x, z, tx, tz; };
struct Edge { int a, b; Cls cls; float bend; std::vector<Sample> pts; float length = 0; int hr = -1, hseg = 0, hi = 0; };   // hr, hseg, hi: a hill road (hill.inc): which one, which stretch of it, and the index of its sample that pts[0] is

// ---------- occupancy grid (1 m cells) ----------
enum Occ : uint8_t { FREE = 0, ROAD = 1, PARK = 3, BUILT = 4 };
struct Grid {
  int x0, z0, w, h;
  std::vector<uint8_t> d;
  Grid(int x0_, int z0_, int w_, int h_) : x0(x0_), z0(z0_), w(w_), h(h_), d(size_t(w_) * h_, 0) {}
  uint8_t get(float x, float z) const {
    int gx = int(floorf(x)) - x0, gz = int(floorf(z)) - z0;
    return (gx < 0 || gz < 0 || gx >= w || gz >= h) ? 255 : d[size_t(gz) * w + gx];
  }
  void set(float x, float z, uint8_t v) {
    int gx = int(floorf(x)) - x0, gz = int(floorf(z)) - z0;
    if (gx < 0 || gz < 0 || gx >= w || gz >= h) return;
    uint8_t &c = d[size_t(gz) * w + gx];
    if (c < v) c = v;
  }
  void disc(float x, float z, float r, uint8_t v) {
    for (float dz = -r; dz <= r; dz += 0.7f) for (float dx = -r; dx <= r; dx += 0.7f) if (dx * dx + dz * dz <= r * r) set(x + dx, z + dz, v);
  }
  // rotated rectangle: test (mark=false) or mark as built
  bool rect(float cx, float cz, float rw, float rd, float rot, float pad, bool mark) {
    float c = cosf(rot), s = sinf(rot), hw = rw / 2 + pad, hd = rd / 2 + pad;
    for (float lz = -hd; lz <= hd; lz += 0.7f) for (float lx = -hw; lx <= hw; lx += 0.7f) {
      float x = cx + lx * c + lz * s, z = cz - lx * s + lz * c;
      if (mark) set(x, z, BUILT);
      else if (get(x, z) != FREE) return false;
    }
    return true;
  }
};

const uint32_t WALLS[] = {0x8c8174, 0x9a9184, 0x7d766c, 0xa39a8c, 0x6f6a63, 0xb2a58f, 0x6c6a66, 0x7a7671, 0x8f8678, 0x6d7278};
const uint32_t SHOPGLOW[] = {0xffc27a, 0xfff0d0, 0xcfe4ff, 0xbfe9ff, 0xd6fff0, 0xffd59e};   // shop windows: as much cool white and green-white as warm
const uint32_t NEON[] = {0x3fe7ff, 0xff4f8b, 0x49ffb0, 0x7cff9b, 0x4f8cff, 0xb98cff, 0xffd24a, 0x35f0d0};   // signs: cyan, green, blue and violet alongside the pink and amber
const uint32_t AWNING[] = {0x8a2020, 0x1f3f6a, 0x3a3a3a, 0x2f5a35, 0xa0561a};

enum Kind { K_SHOP, K_MACHIYA, K_ZAKKYO, K_KONBINI, K_APARTMENT, K_GARAGE, K_OFFICE, K_HOTEL, K_PACHINKO, K_PARKTOWER, K_WAREHOUSE, K_HOUSE, K_APATO, K_FAMIRES, K_GASSTAND };
struct Lot { float x, z, rot, w, d; int floors; bool street; Cls cls; Kind kind = K_SHOP; bool big = false; bool corner = false; };   // corner: a side wall faces a road too, so it gets real windows

struct Local {
  float x, z, rot;
  V3 operator()(float lx, float ly, float lz) const { return v3(x, 0, z) + rotY(lx, ly, lz, rot); }
  V3 dir(float lx, float ly, float lz) const { return rotY(lx, ly, lz, rot); }
};

// gable roof with the ridge parallel to the street
void gableRoof(Scene &S, const Local &W, float y0, float w, float d, float rise, float over, const Surf &tile, const Surf &gable, float zc = 0) {
  float hw = w / 2 + over, hd = d / 2 + over, l = hypotf(hd, rise);
  quad(S, W(-hw, y0, zc + hd), W(hw, y0, zc + hd), W(hw, y0 + rise, zc), W(-hw, y0 + rise, zc), W.dir(0, hd / l, rise / l), tile);
  quad(S, W(hw, y0, zc - hd), W(-hw, y0, zc - hd), W(-hw, y0 + rise, zc), W(hw, y0 + rise, zc), W.dir(0, hd / l, -rise / l), tile);
  // underside so eaves are not paper thin, then gables and the ridge
  quad(S, W(-hw, y0 - 0.12f, zc + hd), W(hw, y0 - 0.12f, zc + hd), W(hw, y0 - 0.12f, zc - hd), W(-hw, y0 - 0.12f, zc - hd), v3(0, -1, 0), gable);
  for (float sz : {1.f, -1.f}) quad(S, W(-hw, y0 - 0.12f, zc + sz * hd), W(hw, y0 - 0.12f, zc + sz * hd), W(hw, y0, zc + sz * hd), W(-hw, y0, zc + sz * hd), W.dir(0, 0, sz), gable);
  for (float sx : {1.f, -1.f}) {
    tri(S, W(sx * (w / 2), y0, zc + d / 2), W(sx * (w / 2), y0, zc - d / 2), W(sx * (w / 2), y0 + rise * (d / 2) / hd, zc), W.dir(sx, 0, 0), gable);
    quad(S, W(sx * hw, y0 - 0.12f, zc + hd), W(sx * hw, y0 - 0.12f, zc - hd), W(sx * hw, y0 + rise - 0.12f, zc), W(sx * hw, y0 + rise, zc), W.dir(sx, 0, 0), gable);
  }
  box(S, W(0, y0 + rise + 0.06f, zc), w + over * 2 + 0.1f, 0.2f, 0.3f, W.rot, tile);
}

// a real street-furniture model to stand here (models.cpp picks which of the kind's models)
void prop(Scene &S, int kind, V3 p, float yaw, float scale = 1) { S.propSpots.push_back({p.x, p.y, p.z, yaw, scale, kind}); }

void lantern(Scene &S, V3 p, Col c, float size = 0.34f, float intensity = 45.f) {
  box(S, p, size, size * 1.25f, size, 0, {hex(0x40140a), 0.6f, MAT_PLAIN, c, 3.2f});
  box(S, p + v3(0, size * 0.7f, 0), size * 0.6f, 0.05f, size * 0.6f, 0, {hex(0x101010), 0.6f});
  box(S, p - v3(0, size * 0.7f, 0), size * 0.6f, 0.05f, size * 0.6f, 0, {hex(0x101010), 0.6f});
  if (intensity > 0) addLight(S, p - v3(0, 0.35f, 0), 8.f, c, intensity);
}

void vending(Scene &S, RNG &R, const Local &W, float lx, float lz) {
  // no two alike: the maker's colour, a tall or a squat cabinet, one door or two, a lit crown or a plain top, the bin for empties beside it
  const uint32_t BODY[] = {0xf2f2f2, 0xc8141c, 0x1c4fb0, 0xf2f2f2, 0x1a8a4a, 0xf0c010, 0x1a1a1c, 0xe86a1a, 0x4aa8d8, 0xe8e0d0};
  uint32_t b = R.pick(BODY);
  float h = R.chance(0.75f) ? 1.86f : 1.6f, w = R.chance(0.7f) ? 1.0f : 1.25f, d = 0.7f;
  int rows = h > 1.7f ? 3 : 2;
  const Surf body{hex(b), 0.4f}, dark{hex(0x151515), 0.4f}, steel{hex(0xa8acb0), 0.35f, MAT_METAL};
  BrkScope bk(S, BK_VENDING, W(lx, h / 2 + 0.01f, lz), W.rot, w / 2, h / 2, d / 2);   // (crash.h: it can be knocked over)
  box(S, W(lx, h / 2, lz), w, h, d, W.rot, body);
  float gy0 = h - 0.2f - rows * 0.34f, gh = rows * 0.34f;
  box(S, W(lx, gy0 + gh / 2, lz + d / 2 + 0.01f), w - 0.14f, gh, 0.02f, W.rot, {Col{0.125f, R.f(), 0}, 0.2f, MAT_SHOP, hex(R.chance(0.8f) ? 0xf4f8ff : 0xfff0d8), 1.5f});
  for (int r = 1; r < rows; r++) box(S, W(lx, gy0 + r * 0.34f, lz + d / 2 + 0.025f), w - 0.14f, 0.035f, 0.01f, W.rot, body);            // shelf fronts
  for (int r = 0; r < rows; r++) for (float x = -w / 2 + 0.16f; x < w / 2 - 0.1f; x += 0.11f)                                        // a button under every can: blue cold, red hot
    box(S, W(lx + x, gy0 + r * 0.34f + 0.03f, lz + d / 2 + 0.028f), 0.05f, 0.02f, 0.006f, W.rot, {hex(0x101010), 0.4f, MAT_PLAIN, hex(R.chance(0.7f) ? 0x4a9aff : 0xff4a3a), 1.6f});
  box(S, W(lx + w / 2 - 0.16f, gy0 - 0.22f, lz + d / 2 + 0.015f), 0.2f, 0.3f, 0.02f, W.rot, steel);                                   // coin and note panel
  box(S, W(lx + w / 2 - 0.16f, gy0 - 0.14f, lz + d / 2 + 0.028f), 0.12f, 0.04f, 0.006f, W.rot, {hex(0x101010), 0.4f, MAT_PLAIN, hex(0x40ff70), 1.8f});
  box(S, W(lx - 0.08f, 0.3f, lz + d / 2 + 0.01f), w - 0.4f, 0.24f, 0.02f, W.rot, dark);                                              // delivery hatch
  if (R.chance(0.5f)) box(S, W(lx, h + 0.09f, lz + 0.05f), w, 0.18f, d - 0.1f, W.rot, {hex(b), 0.4f, MAT_PLAIN, hex(b), 0.9f});     // lit crown
  if (R.chance(0.5f)) { box(S, W(lx + w / 2 + 0.26f, 0.42f, lz + 0.1f), 0.36f, 0.84f, 0.36f, W.rot, {hex(R.chance(0.5f) ? 0x2a6ad0 : 0x8a8d90), 0.6f}); box(S, W(lx + w / 2 + 0.26f, 0.7f, lz + 0.285f), 0.2f, 0.09f, 0.01f, W.rot, dark); }   // empties bin
  addLight(S, W(lx, 1.3f, lz + 1.3f), 6.f, hex(0xe8f0ff), 28.f);
}

void signBoard(Scene &S, RNG &R, const Local &W, float y, float z, float maxW, float height, int index = -1) {
  if (S.hSigns.empty()) return;
  const Surf signSurf{hex(0xffffff), 0.5f, MAT_SIGN, {1, 1, 1}, 1.3f}, signBack{hex(0x101010), 0.6f};
  const UVRect &r = S.hSigns[index >= 0 && size_t(index) < S.hSigns.size() ? size_t(index) : size_t(R.f() * S.hSigns.size()) % S.hSigns.size()];
  float bw = std::min(maxW, height * r.aspect), bh = bw / r.aspect;
  box(S, W(0, y, z), bw + 0.1f, bh + 0.1f, 0.15f, W.rot, signBack);
  quadUV(S, W(-bw / 2, y - bh / 2, z + 0.085f), W(bw / 2, y - bh / 2, z + 0.085f), W(bw / 2, y + bh / 2, z + 0.085f), W(-bw / 2, y + bh / 2, z + 0.085f), W.dir(0, 0, 1), signSurf, r);
}

void verticalSign(Scene &S, RNG &R, const Local &W, float sx, float sy, float sh, float fz, bool light = true) {
  if (S.vSigns.empty()) return;
  const Surf signSurf{hex(0xffffff), 0.5f, MAT_SIGN, {1, 1, 1}, 1.3f}, signBack{hex(0x101010), 0.6f};
  const UVRect &r = S.vSigns[size_t(R.f() * S.vSigns.size()) % S.vSigns.size()];
  float sw = sh * r.aspect, zc = fz + sw / 2 + 0.1f;
  box(S, W(sx, sy, zc), 0.12f, sh + 0.1f, sw + 0.1f, W.rot, signBack);
  quadUV(S, W(sx + 0.07f, sy - sh / 2, zc + sw / 2), W(sx + 0.07f, sy - sh / 2, zc - sw / 2), W(sx + 0.07f, sy + sh / 2, zc - sw / 2), W(sx + 0.07f, sy + sh / 2, zc + sw / 2), W.dir(1, 0, 0), signSurf, r);
  quadUV(S, W(sx - 0.07f, sy - sh / 2, zc - sw / 2), W(sx - 0.07f, sy - sh / 2, zc + sw / 2), W(sx - 0.07f, sy + sh / 2, zc + sw / 2), W(sx - 0.07f, sy + sh / 2, zc - sw / 2), W.dir(-1, 0, 0), signSurf, r);
  if (light) addLight(S, W(sx, sy, fz + 1.2f), 9.f, hex(R.pick(NEON)), 30.f);
}

void rooftop(Scene &S, RNG &R, const Local &W, const Lot &L, float h) {
  Surf dark{hex(0x55524e), 0.9f};
  box(S, W(0, h + 0.28f, 0), L.w + 0.2f, 0.55f, L.d + 0.2f, L.rot, dark);
  if (R.chance(0.5f)) box(S, W(R.range(-L.w / 4, L.w / 4), h + 1.3f, R.range(-L.d / 4, L.d / 4)), 1.6f, 1.6f, 1.6f, L.rot, {hex(0x9c9a92), 0.7f});
  if (R.chance(0.4f)) box(S, W(R.range(-L.w / 3, L.w / 3), h + 0.9f, -L.d / 2 + 1.4f), 2.2f, 1.8f, 2.2f, L.rot, {hex(0x6a6762), 0.9f});
  for (int k = R.irange(0, 2); k > 0; k--) prop(S, Scene::P_AIRCON, W(R.range(-L.w / 3, L.w / 3), h + 0.55f, R.range(-L.d / 3, L.d / 3)), L.rot + float(R.irange(0, 3)) * 1.5708f);
  if (R.chance(0.35f)) {  // water tank on legs
    float x = R.range(-L.w / 4, L.w / 4), z = R.range(-L.d / 4, L.d / 4);
    box(S, W(x, h + 1.9f, z), 1.5f, 1.4f, 1.5f, L.rot, {hex(0xb8b4a8), 0.6f});
    for (float ax : {-0.6f, 0.6f}) for (float az : {-0.6f, 0.6f}) box(S, W(x + ax, h + 0.85f, z + az), 0.1f, 0.7f, 0.1f, L.rot, dark);
  }
}

void beam(Scene &S, V3 a, V3 b, float t, const Surf &s) {
  V3 d = simd_normalize(b - a), u = simd_normalize(simd_cross(d, fabsf(d.y) > 0.9f ? v3(1, 0, 0) : v3(0, 1, 0))) * (t / 2), v = simd_normalize(simd_cross(d, u)) * (t / 2);
  const V3 o[4] = {u + v, v - u, -u - v, u - v};
  for (int k = 0; k < 4; k++) {
    V3 o0 = o[k], o1 = o[(k + 1) % 4], n = simd_normalize(o0 + o1);
    quad(S, a + o0, a + o1, b + o1, b + o0, n, s);
    quad(S, a + o0, b + o0, b + o1, a + o1, n, s);
  }
}

#include "buildings.inc"
#define HILL_PART 0
#include "hill.inc"

void machiya(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float h = 5.4f, fz = L.d / 2;
  const float wg = R.range(0.26f, 0.5f);
  const Surf wood = lib(R.pick(TIMBERS), {wg * 1.1f, wg, wg * 0.9f}), plaster = lib(R.chance(0.6f) ? M_WHITE_STUCCO_02 : M_WORN_PLASTER_WALL, {0.86f, 0.83f, 0.75f}), tile{hex(R.chance(0.7f) ? 0x3a3d44 : 0x33312e), 0.6f, MAT_ROOF};
  Col warm = hex(R.chance(0.5f) ? 0xffb56b : 0xffc98a);
  box(S, W(0, h / 2, 0), L.w, h, L.d, L.rot, wood);
  box(S, W(0, 4.15f, fz + 0.02f), L.w - 0.3f, 1.9f, 0.05f, L.rot, plaster);                                    // upper floor plaster
  bool open = R.chance(0.85f);
  box(S, W(0, 1.45f, fz + 0.04f), L.w - 0.7f, 2.5f, 0.06f, L.rot, {hex(0x2a1c12), 0.7f, MAT_LATTICE, warm, open ? 1.5f : 0.15f});  // koshi lattice front
  for (float sx : {-0.25f, 0.25f}) box(S, W(sx * L.w, 4.1f, fz + 0.06f), L.w * 0.3f, 1.1f, 0.06f, L.rot, {hex(0x2a1c12), 0.7f, MAT_LATTICE, warm, R.chance(0.6f) ? 0.8f : 0.05f});
  // tiled pent roof between the floors, main gable roof
  float l = hypotf(1.1f, 0.5f);
  quad(S, W(-L.w / 2 - 0.2f, 2.85f, fz + 1.1f), W(L.w / 2 + 0.2f, 2.85f, fz + 1.1f), W(L.w / 2 + 0.2f, 3.35f, fz), W(-L.w / 2 - 0.2f, 3.35f, fz), W.dir(0, 1.1f / l, 0.5f / l), tile);
  quad(S, W(-L.w / 2 - 0.2f, 2.8f, fz + 1.1f), W(L.w / 2 + 0.2f, 2.8f, fz + 1.1f), W(L.w / 2 + 0.2f, 2.8f, fz), W(-L.w / 2 - 0.2f, 2.8f, fz), v3(0, -1, 0), wood);
  box(S, W(0, 2.82f, fz + 1.1f), L.w + 0.4f, 0.1f, 0.08f, L.rot, wood);
  gableRoof(S, W, h, L.w, L.d, 1.5f, 0.55f, tile, plaster);
  // noren over the door, paper lantern, wooden sign
  float dx = R.range(-L.w / 4, L.w / 4);
  const uint32_t NOREN[] = {0x1d2f6a, 0x7a1414, 0xe8e2d0, 0x23402a};
  Col nc = hex(R.pick(NOREN));
  for (int k = -1; k <= 1; k++) box(S, W(dx + k * 0.52f, 2.25f, fz + 0.12f), 0.48f, 0.75f, 0.02f, L.rot, {nc, 0.9f});
  box(S, W(dx, 2.66f, fz + 0.12f), 1.7f, 0.05f, 0.05f, L.rot, wood);
  if (open) {
    lantern(S, W(dx + (R.chance(0.5f) ? 1.25f : -1.25f), 2.2f, fz + 0.45f), hex(R.chance(0.6f) ? 0xff4a26 : 0xffd9a0));
    addLight(S, W(0, 2.0f, fz + 1.5f), 10.f, warm, 42.f);
    if (R.chance(0.5f)) verticalSign(S, R, W, (R.chance(0.5f) ? -1 : 1) * (L.w / 2 - 0.3f), 4.2f, R.range(1.6f, 2.3f), fz + 0.4f, false);
  }
  // potted plants by the door
  for (int k = 0; k < 3; k++) if (R.chance(0.6f)) {
    float px = dx + 1.5f + k * 0.45f;
    if (fabsf(px) > L.w / 2 - 0.3f) continue;
    box(S, W(px, 0.15f, fz + 0.35f), 0.28f, 0.3f, 0.28f, L.rot, {hex(0x6a4030), 0.9f});
    box(S, W(px, 0.5f, fz + 0.35f), 0.36f, 0.45f, 0.36f, L.rot, {hex(0x2c4a22), 0.9f});
  }
}

void konbini(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  S.shopFronts.push_back(simd_make_float4(L.x, L.z, L.rot, 0));   // (traffic: a delivery van may stop outside)
  float h = 3.9f, fz = L.d / 2;
  const uint32_t BRAND[][2] = {{0xff7a1a, 0x0aa08a}, {0x1c6ad8, 0x3ac0f0}, {0xd81c2a, 0x18a050}};
  int b = R.irange(0, 2);
  box(S, W(0, h / 2, 0), L.w, h, L.d, L.rot, lib(M_WHITE_STUCCO_02));
  box(S, W(0, 1.45f, fz + 0.03f), L.w - 0.5f, 2.6f, 0.05f, L.rot, {Col{0.125f, R.f(), 0}, 0.12f, MAT_SHOP, hex(0xf2f6ff), 1.9f});
  for (float x = -L.w / 2 + 0.4f; x < L.w / 2; x += 2.2f) box(S, W(x, 1.45f, fz + 0.07f), 0.06f, 2.6f, 0.06f, L.rot, {hex(0xc8c8c8), 0.4f, MAT_METAL});
  // lit fascia with the chain's stripes
  box(S, W(0, 3.25f, fz + 0.12f), L.w + 0.1f, 0.9f, 0.3f, L.rot, {hex(0xf4f4f0), 0.5f, MAT_PLAIN, hex(0xffffff), 0.9f});
  box(S, W(0, 3.5f, fz + 0.28f), L.w + 0.1f, 0.16f, 0.02f, L.rot, {hex(BRAND[b][0]), 0.5f, MAT_PLAIN, hex(BRAND[b][0]), 2.2f});
  box(S, W(0, 3.0f, fz + 0.28f), L.w + 0.1f, 0.16f, 0.02f, L.rot, {hex(BRAND[b][1]), 0.5f, MAT_PLAIN, hex(BRAND[b][1]), 2.2f});
  box(S, W(0, h + 0.2f, 0), L.w + 0.2f, 0.4f, L.d + 0.2f, L.rot, {hex(0x8a8884), 0.9f});
  for (int k = 0; k < 2; k++) box(S, W(-L.w / 4 + k * L.w / 2, h + 0.8f, 0), 1.4f, 0.9f, 1.0f, L.rot, {hex(0xb0aea6), 0.7f});
  addLight(S, W(0, 2.6f, fz + 2.2f), 16.f, hex(0xeaf2ff), 130.f);
  // bins, ice chest, a rack of umbrellas
  box(S, W(L.w / 2 - 0.9f, 0.55f, fz + 0.4f), 1.2f, 1.0f, 0.55f, L.rot, {hex(0xe8e8e4), 0.5f});
  box(S, W(-L.w / 2 + 0.7f, 0.45f, fz + 0.35f), 0.9f, 0.9f, 0.45f, L.rot, {hex(0x3a3d42), 0.6f});
  box(S, W(L.w / 2 - 2.2f, 2.3f, fz + 0.5f), 0.08f, 0.08f, 0.9f, L.rot, {hex(0x202020), 0.5f});
  lantern(S, W(L.w / 2 - 2.2f, 2.0f, fz + 0.9f), hex(0xfff0d0), 0.3f, 0);
  if (R.chance(0.5f)) prop(S, Scene::P_WETSIGN, W(R.range(-1.5f, 1.5f), 0.16f, fz + 0.7f), L.rot + R.range(-0.4f, 0.4f));
  if (R.chance(0.35f)) prop(S, Scene::P_HANDTRUCK, W(-L.w / 2 + 1.7f, 0.16f, fz + 0.35f), L.rot + 3.14f);
  prop(S, Scene::P_AIRCON, W(L.w / 2 + 0.45f, 0.1f, -1.0f), L.rot + 1.5708f);
  S.places.push_back({2, L.x, L.z, L.rot, L.w, L.d});   // a bay at the kerb, bicycles by the door (places.cpp)
}

void apartment(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float fh = 3.1f, h = L.floors * fh, fz = L.d / 2;
  const uint32_t TILE[] = {0xb9ab98, 0x9c8f86, 0xc6bfb2, 0x8a7a70, 0xa8a49c};
  (void)TILE;
  { int wm = R.pick(TILES); Col wt = tintOf(R, 0.6f); shell(S, W, L.w, L.d, 0, h, wallLib(wm, 3, wt), wallLib(wm, L.corner ? 0 : 4, wt), lib(R.pick(FLATROOFS))); }
  roofPlant(S, R, W, L.w, L.d, h, false);
  const Surf slab{hex(0x9a968e), 0.85f}, railS{hex(R.chance(0.5f) ? 0x4a4d52 : 0xcfcabd), 0.6f};
  for (int f = 1; f < L.floors; f++) {
    float y = f * fh;
    box(S, W(0, y - 0.06f, fz + 0.6f), L.w - 0.4f, 0.12f, 1.2f, L.rot, slab);
    box(S, W(0, y + 0.5f, fz + 1.18f), L.w - 0.4f, 0.95f, 0.05f, L.rot, railS);
    for (float sx : {-1.f, 1.f}) box(S, W(sx * (L.w / 2 - 0.22f), y + 0.5f, fz + 0.6f), 0.05f, 0.95f, 1.2f, L.rot, railS);
    for (float x = -L.w / 2 + 2.4f; x < L.w / 2 - 1; x += 3.2f) {
      box(S, W(x, y + 1.0f, fz + 0.6f), 0.06f, 2.0f, 1.1f, L.rot, slab);                         // privacy screen
      if (R.chance(0.5f)) box(S, W(x - 0.6f, y + 0.32f, fz + 0.75f), 0.8f, 0.55f, 0.32f, L.rot, {hex(0xd8d6ce), 0.6f});  // AC unit
    }
  }
  // entrance: glass lobby, mailboxes, bikes
  box(S, W(0, 1.3f, fz + 0.03f), 2.6f, 2.4f, 0.05f, L.rot, {hex(0x202020), 0.15f, MAT_PLAIN, hex(0xffe2b0), 0.9f});
  box(S, W(0, 2.75f, fz + 0.5f), 3.4f, 0.14f, 1.1f, L.rot, slab);
  box(S, W(2.0f, 1.2f, fz + 0.1f), 1.0f, 0.7f, 0.12f, L.rot, {hex(0xa8a8a8), 0.4f, MAT_METAL});
  addLight(S, W(0, 2.3f, fz + 1.2f), 8.f, hex(0xffe2b0), 30.f);
  if (R.chance(0.6f)) vending(S, R, W, -L.w / 2 + 0.9f, fz + 0.45f);
}

void garage(Scene &S, RNG &R, const Lot &L) {
  Local W{L.x, L.z, L.rot};
  float h = 6.2f, fz = L.d / 2, bw = L.w * 0.62f, bx = -L.w * 0.12f;
  // the working bay is a real room, open to the street, that a car can be driven into (the tuning garage: tune.h)
  float bd = std::min(8.f, L.d - 2.6f), x0 = bx - bw / 2, x1 = bx + bw / 2, zc = fz - bd / 2, bh = 3.5f;
  {
    Surf gw = wallLib(R.pick(SHEETS), 5, tintOf(R, 0.55f, 0.9f)), rf = lib(M_BITUMEN);
    shell(S, W, L.w, L.d - bd, 0, h, gw, gw, rf, 0, -bd / 2);                       // the building behind the bay
    shell(S, W, L.w / 2 - x1, bd, 0, h, gw, gw, rf, (x1 + L.w / 2) / 2, zc);        // the office beside it
    shell(S, W, x0 + L.w / 2, bd, 0, h, gw, gw, rf, (x0 - L.w / 2) / 2, zc);        // the pier on the other side
    shell(S, W, bw, bd, bh, h, gw, gw, rf, bx, zc);                                 // the floor above
  }
  rooftop(S, R, W, L, h);
  (void)R.f();   // (the painted bay front that used to be here drew one number: the rest of the town must not be reshuffled)
  RNG D(uint32_t(int(L.x * 13.1f) * 7919 + int(L.z * 17.3f) * 104729 + 777));
  const Surf conc = lib(M_BRUSHED_CONCRETE_03, {0.62f, 0.63f, 0.66f}), ceilS{hex(0x2a2c30), 0.8f}, tube{hex(0xf2f5ff), 0.4f, MAT_PLAIN, hex(0xe6eeff), 5.f}, steel{hex(0xa8acb0), 0.4f, MAT_METAL};
  const Surf chest{hex(0x1c2e48), 0.4f}, dark{hex(0x15161a), 0.5f}, mark{hex(0xd8dde4), 0.5f}, glowS{hex(0x9fd8ff), 0.5f, MAT_PLAIN, hex(0x7fd0ff), 1.6f};
  box(S, W(bx, 0.03f, zc + 1.2f), bw, 0.1f, bd + 2.4f, L.rot, conc);                                  // the floor, running out as an apron to the pavement
  box(S, W(bx, bh + 0.06f, zc), bw, 0.12f, bd, L.rot, ceilS, 0, true);                               // ceiling
  box(S, W(bx, bh - 0.22f, fz - 0.2f), bw, 0.44f, 0.3f, L.rot, steel);                               // the shutter, rolled up
  for (float lx : {-bw * 0.22f, bw * 0.22f}) box(S, W(bx + lx, bh - 0.04f, zc), 0.12f, 0.06f, bd * 0.6f, L.rot, tube, 0, true);   // strip lights
  addLight(S, W(bx, bh - 0.5f, zc), 12.f, hex(0xe6eeff), 95.f);
  addLight(S, W(bx, 2.6f, fz + 2.2f), 15.f, hex(0xe6eeff), 70.f);
  // the marker: a bay outlined on the floor, lit at the corners. Stop on it and the garage opens.
  for (float sx : {-1.f, 1.f}) { box(S, W(bx + sx * 1.25f, 0.085f, zc), 0.08f, 0.012f, 4.9f, L.rot, mark); box(S, W(bx, 0.085f, zc + sx * 2.45f), 2.58f, 0.012f, 0.08f, L.rot, mark); }
  for (float sx : {-1.f, 1.f}) for (float sz : {-1.f, 1.f}) box(S, W(bx + sx * 1.25f, 0.09f, zc + sz * 2.45f), 0.22f, 0.02f, 0.22f, L.rot, glowS);
  // tool chest and bench on the back wall, tyres down one side
  box(S, W(x0 + 1.0f, 0.5f, fz - bd + 0.42f), 1.5f, 1.0f, 0.6f, L.rot, chest); box(S, W(x0 + 1.0f, 1.02f, fz - bd + 0.42f), 1.56f, 0.04f, 0.64f, L.rot, steel);
  box(S, W(x1 - 1.3f, 0.9f, fz - bd + 0.4f), 2.0f, 0.06f, 0.7f, L.rot, steel); box(S, W(x1 - 1.3f, 0.45f, fz - bd + 0.4f), 1.9f, 0.86f, 0.06f, L.rot, dark);
  box(S, W(bx, 2.0f, fz - bd + 0.04f), bw * 0.5f, 0.9f, 0.04f, L.rot, dark);                         // tool board
  for (int k = 0; k < 2; k++) { int n = D.irange(2, 4); for (int j = 0; j < n; j++) prop(S, Scene::P_TYRE, W(x1 - 0.5f, 0.24f + j * 0.2f, fz - 1.4f - k * 0.8f), L.rot + j * 0.7f); }
  box(S, W(L.w * 0.36f, 1.1f, fz + 0.03f), L.w * 0.2f, 2.1f, 0.05f, L.rot, {hex(0x202020), 0.2f, MAT_PLAIN, hex(0xffe2b0), 0.5f});   // the office door
  signBoard(S, R, W, 4.4f, fz + 0.1f, L.w * 0.9f, 1.0f, R.chance(0.5f) ? 17 : 16);
  signBoard(S, R, W, 5.5f, fz + 0.1f, L.w * 0.7f, 0.6f, R.chance(0.5f) ? 6 : 5);
  // tyre stacks, oil drums
  for (int k = 0; k < 3; k++) {
    float x = L.w / 2 - 0.6f - k * 0.75f;
    int n = R.irange(2, 4);
    for (int j = 0; j < n; j++) prop(S, Scene::P_TYRE, W(x, 0.16f + j * 0.2f, fz + 0.55f), L.rot + j * 0.7f);
  }
  { V3 c = W(bx, 0, zc), f = W(bx, 0, fz + 6.f); S.tuneBays.push_back({c.x, c.z, L.rot, bw / 2, bd / 2}); S.clearZones.push_back(v3(f.x, f.z, bw / 2 + 5.f)); }   // the way in stays clear of lamps, railings and trees
}

// ---------- the lived-in layer: rooftop rails and aerials, air conditioners, drain pipes, and things left out on the forecourt ----------
// Uses its own random stream (seeded by the plot) so adding detail never reshuffles the rest of the town.
void dressLot(Scene &S, const Lot &L) {
  RNG D(uint32_t(int(L.x * 13.1f) * 7919 + int(L.z * 17.3f) * 104729 + 12345));
  Local W{L.x, L.z, L.rot};
  float fh = 3.1f, h = L.floors * fh, fz = L.d / 2;
  if (L.kind == K_HOUSE || L.kind == K_GASSTAND || L.kind == K_WAREHOUSE || L.kind == K_FAMIRES || L.kind == K_APATO || L.kind == K_PACHINKO || L.kind == K_PARKTOWER) return;
  bool boxy = !L.street || L.kind == K_SHOP || L.kind == K_ZAKKYO;
  const Surf metal{hex(0x8a8d90), 0.5f, MAT_METAL}, ac{hex(0xd0cec6), 0.6f}, dark{hex(0x2a2a2c), 0.7f};
  if (boxy) {
    for (float sz : {-1.f, 1.f}) box(S, W(0, h + 1.05f, sz * (L.d / 2 - 0.1f)), L.w, 0.06f, 0.06f, L.rot, metal);
    for (float sx : {-1.f, 1.f}) box(S, W(sx * (L.w / 2 - 0.1f), h + 1.05f, 0), 0.06f, 0.06f, L.d, L.rot, metal);
    for (float sx : {-1.f, 1.f}) for (float sz : {-1.f, 1.f}) box(S, W(sx * (L.w / 2 - 0.1f), h + 0.8f, sz * (L.d / 2 - 0.1f)), 0.07f, 0.55f, 0.07f, L.rot, metal);
    if (D.chance(0.45f)) {   // television aerial
      float x = D.range(-L.w / 3, L.w / 3), z = D.range(-L.d / 3, L.d / 3), ah = D.range(2.6f, 4.2f);
      box(S, W(x, h + 0.55f + ah / 2, z), 0.06f, ah, 0.06f, L.rot, metal);
      for (int k = 0; k < 3; k++) box(S, W(x, h + 0.4f + ah - k * 0.35f, z), 1.1f - k * 0.2f, 0.035f, 0.035f, L.rot, metal);
      if (L.floors >= 6) box(S, W(x, h + 0.65f + ah, z), 0.16f, 0.16f, 0.16f, L.rot, {hex(0x300000), 0.3f, MAT_PLAIN, hex(0xff1408), 5.f});
    }
    if (L.street) {
      box(S, W((D.chance(0.5f) ? 1 : -1) * (L.w / 2 - 0.22f), h / 2, fz + 0.07f), 0.09f, h, 0.09f, L.rot, dark);            // drain pipe
      for (int f = 2; f <= L.floors; f++) box(S, W(0, (f - 1) * fh + 0.02f, fz + 0.06f), L.w + 0.06f, 0.1f, 0.14f, L.rot, {hex(0x6a665f), 0.85f});   // string course
      for (int f = 1; f < L.floors; f++) for (int k = D.irange(0, 2); k > 0; k--) {
        float x = D.range(-L.w / 2 + 0.8f, L.w / 2 - 0.8f), y = f * fh + 0.52f;
        box(S, W(x, y, fz + 0.2f), 0.8f, 0.52f, 0.32f, L.rot, ac);
        box(S, W(x - 0.12f, y, fz + 0.365f), 0.4f, 0.4f, 0.02f, L.rot, dark);
        box(S, W(x, y - 0.3f, fz + 0.16f), 0.7f, 0.04f, 0.3f, L.rot, metal);
      }
    }
  }
  if (!L.street) return;
  // forecourt clutter, tucked against the wall and clear of the pavement
  const uint32_t CRATE[] = {0xd8b020, 0xb02820, 0x2050a0, 0x2f7a3a}, POT[] = {0x8a5a3a, 0x77756f, 0x3a3a3c};
  for (int n = 0 * D.irange(0, L.cls == C_AVENUE ? 1 : 2); n > 0; n--) {   // (game: the sim places breakable props here instead)
    float x = D.range(-L.w / 2 + 0.7f, L.w / 2 - 0.7f), z = fz + D.range(0.4f, 0.75f), y0 = 0.1f;
    switch (D.irange(0, 5)) {
      case 0: box(S, W(x, y0 + 0.22f, z), 0.9f, 0.45f, 0.4f, L.rot, {hex(D.pick(POT)), 0.9f}); box(S, W(x, y0 + 0.66f, z), 0.8f, 0.5f, 0.34f, L.rot, {hex(0x2a5a30), 0.95f}); break;
      case 1: for (int k = D.irange(2, 4), i = 0; i < k; i++) box(S, W(x + (i % 2) * 0.03f, y0 + 0.15f + i * 0.31f, z), 0.46f, 0.3f, 0.34f, L.rot + (i % 2) * 0.08f, {hex(D.pick(CRATE)), 0.7f}); break;
      case 2: for (float sg : {-1.f, 1.f}) box(S, W(x, y0 + 0.45f, z + sg * 0.11f), 0.55f, 0.92f, 0.03f, L.rot, {hex(0x202020), 0.5f, MAT_PLAIN, hex(D.chance(0.5f) ? 0xfff0d0 : 0xffb0a0), 0.9f}, sg * 0.24f); break;
      case 3: box(S, W(x, y0 + 0.42f, z), 0.5f, 0.84f, 0.5f, L.rot, {hex(D.chance(0.5f) ? 0x2a4a7a : 0x5a5d60), 0.6f}); box(S, W(x, y0 + 0.86f, z), 0.54f, 0.05f, 0.54f, L.rot, dark); break;
      case 4: box(S, W(x, y0 + 0.03f, z), 0.36f, 0.05f, 0.36f, L.rot, dark); box(S, W(x, y0 + 0.3f, z), 0.2f, 0.5f, 0.2f, L.rot, {hex(0xff5a14), 0.6f}); box(S, W(x, y0 + 0.36f, z), 0.22f, 0.1f, 0.22f, L.rot, {hex(0xf0f0ea), 0.6f}); break;
      default: for (float sx : {-0.3f, 0.3f}) { box(S, W(x + sx, y0 + 0.42f, z), 0.32f, 0.05f, 0.32f, L.rot, {hex(0x7a4a2a), 0.7f, MAT_WOOD}); box(S, W(x + sx, y0 + 0.2f, z), 0.06f, 0.42f, 0.06f, L.rot, metal); } break;
    }
  }
  if (L.cls != C_AVENUE && D.chance(0.09f)) {   // a cat, sitting by the wall and watching the street
    float x = D.range(-L.w / 2 + 0.6f, L.w / 2 - 0.6f), z = fz + 0.42f, y0 = 0.1f, yaw = L.rot + D.range(-0.9f, 0.9f);
    const uint32_t FUR[] = {0x1a1a1c, 0xd8d4cc, 0xb8742a, 0x77756f};
    Surf fur{hex(D.pick(FUR)), 0.95f};
    V3 c = W(x, 0, z), fwd = rotY(0, 0, 1, yaw);
    box(S, c + v3(0, y0 + 0.14f, 0), 0.17f, 0.28f, 0.26f, yaw, fur, -0.25f);
    box(S, c + fwd * 0.1f + v3(0, y0 + 0.33f, 0), 0.15f, 0.13f, 0.14f, yaw, fur);
    for (float sx : {-0.05f, 0.05f}) box(S, c + fwd * 0.1f + rotY(sx, 0, 0, yaw) + v3(0, y0 + 0.42f, 0), 0.04f, 0.06f, 0.03f, yaw, fur);
    box(S, c - fwd * 0.2f + v3(0, y0 + 0.03f, 0), 0.04f, 0.04f, 0.24f, yaw + 0.9f, fur);
    for (float sx : {-0.035f, 0.035f}) box(S, c + fwd * 0.175f + rotY(sx, 0, 0, yaw) + v3(0, y0 + 0.345f, 0), 0.022f, 0.022f, 0.01f, yaw, {hex(0x202010), 0.2f, MAT_PLAIN, hex(0xc8ff60), 2.5f});
  }
  if ((L.kind == K_SHOP || L.kind == K_ZAKKYO || L.kind == K_MACHIYA) && D.chance(0.16f)) {   // kitchen vent over the door
    float x = D.range(-L.w / 3, L.w / 3);
    box(S, W(x, 3.05f, fz + 0.22f), 0.5f, 0.4f, 0.4f, L.rot, metal);
    V3 p = W(x, 3.2f, fz + 0.5f);
    S.steam.push_back(p);
  }
}

void building(Scene &S, RNG &R, const Lot &L) {
  if (L.street) {
    if (L.kind == K_MACHIYA) return machiya(S, R, L);
    if (L.kind == K_KONBINI) return konbini(S, R, L);
    if (L.kind == K_APARTMENT) return apartment(S, R, L);
    if (L.kind == K_GARAGE) return garage(S, R, L);
    if (L.kind == K_OFFICE) return office(S, R, L);
    if (L.kind == K_HOTEL) return hotel(S, R, L);
    if (L.kind == K_PACHINKO) return pachinko(S, R, L);
    if (L.kind == K_PARKTOWER) return parkTower(S, R, L);
    if (L.kind == K_WAREHOUSE) { S.shopFronts.push_back(simd_make_float4(L.x, L.z, L.rot, 1)); return warehouse(S, R, L); }
    if (L.kind == K_APATO) return apato(S, R, L);
    if (L.kind == K_FAMIRES) return famires(S, R, L);
    if (L.kind == K_GASSTAND) return gasStand(S, R, L);
  }
  if (L.kind == K_HOUSE) return house(S, R, L);
  Local W{L.x, L.z, L.rot};
  float fh = 3.1f, h = L.floors * fh;
  {
    // the wall finish says what the building is: tile on the pencil buildings, plaster or tile on the shop houses, and for the
    // blocks behind the streets glass or stone on the towers and tile on the flats. Party walls have only a few small windows.
    bool zakF = L.street && L.kind == K_ZAKKYO, towerB = !L.street && L.floors >= 14;
    int wm = towerB ? (R.chance(0.5f) ? M_METAL_PLATE_02 : R.chance(0.5f) ? M_GRANITE_TILE_03 : R.pick(CONCS)) : (!L.street || zakF) ? R.pick(TILES) : (R.chance(0.45f) ? R.pick(PLASTERS) : R.chance(0.55f) ? R.pick(TILES) : R.pick(CONCS));
    Col wt = wm == M_METAL_PLATE_02 ? Col{0.15f, 0.19f, 0.24f} : tintOf(R, 0.58f);
    int fs = towerB ? (wm == M_METAL_PLATE_02 ? 2 : 1) : !L.street ? (R.chance(0.65f) ? 3 : 6) : zakF ? (R.chance(0.5f) ? 1 : 0) : 0;
    shell(S, W, L.w, L.d, 0, h, wallLib(wm, fs, wt), wallLib(wm, L.street && !L.corner ? 4 : fs, wt), lib(R.pick(FLATROOFS)));
    if (towerB) {
      roofPlant(S, R, W, L.w, L.d, h, true);
      if (R.chance(0.6f)) { float ch = R.range(3, 7); Surf cr = wallLib(wm, 5, {wt.r * 0.8f, wt.g * 0.8f, wt.b * 0.8f}); shell(S, W, L.w * 0.6f, L.d * 0.6f, h, h + ch, cr, cr, lib(M_BITUMEN)); }   // the plant floors, stepped back
    } else rooftop(S, R, W, L, h);
  }
  if (!L.street) return;

  float fz = L.d / 2;
  bool open = R.chance(0.85f), zak = L.kind == K_ZAKKYO;
  Col glow = hex(R.pick(SHOPGLOW));
  // shopfront: glowing glass + mullions + awning + sign board
  float sk = R.f();
  int shopStyle = sk < 0.34f ? 0 : sk < 0.7f ? 1 : sk < 0.85f ? 2 : 3;   // retail, diner, frosted, bar
  if (open) box(S, W(0, 1.3f, fz + 0.03f), L.w - 0.8f, 2.3f, 0.05f, L.rot, {Col{(shopStyle + 0.5f) / 4, R.f(), 0}, 0.15f, MAT_SHOP, glow, shopStyle == 0 ? 1.1f : 1.25f});
  else { box(S, W(0, 1.3f, fz + 0.03f), L.w - 0.8f, 2.3f, 0.05f, L.rot, {hex(0x8f9296), 0.45f, MAT_METAL}); V3 c = W(0, 0, fz + 0.055f); S.places.push_back({4, c.x, c.z, L.rot, L.w - 0.8f, 2.45f}); }   // closed for the night: the shutter is down (places.cpp)
  for (float x = -L.w / 2 + 0.6f; x < L.w / 2 - 0.3f; x += 1.9f) box(S, W(x, 1.3f, fz + 0.07f), 0.07f, 2.3f, 0.06f, L.rot, {hex(0x222222), 0.5f});
  box(S, W(0, 2.75f, fz + 0.7f), L.w - 0.2f, 0.08f, 1.5f, L.rot, {hex(R.pick(AWNING)), 0.8f});
  const Surf signBack{hex(0x101010), 0.6f};
  if (R.chance(zak ? 1.f : 0.7f)) signBoard(S, R, W, 3.45f, fz + 0.1f, L.w * 0.85f, 0.9f);
  // zakkyo: a tenant on every floor, each with its own sign
  if (zak) for (int f = 2; f <= L.floors; f++) if (R.chance(0.75f)) {
    signBoard(S, R, W, f * fh - 0.45f, fz + 0.1f, L.w * 0.8f, 0.7f);
    if (f % 2 == 0) addLight(S, W(0, f * fh - 0.6f, fz + 1.5f), 8.f, hex(R.pick(NEON)), 22.f);
  }
  // LED billboard high on taller avenue buildings
  if (L.big || (L.cls == C_AVENUE && L.floors >= 4 && !zak && R.chance(0.3f))) {
    float sw = L.big ? std::min(L.w * 0.92f, 11.f) : std::min(L.w * 0.8f, R.range(5, 8)), sh = sw * R.range(0.5f, 0.62f), y = L.big ? h * 0.66f : h - sh / 2 - 1.0f, z = fz + 0.2f;
    box(S, W(0, y, z - 0.08f), sw + 0.3f, sh + 0.3f, 0.25f, L.rot, signBack);
    Surf scr{{R.f(), R.f(), R.f()}, 0.3f, MAT_SCREEN, {1, 1, 1}, 2.0f};
    quadUV(S, W(-sw / 2, y - sh / 2, z + 0.06f), W(sw / 2, y - sh / 2, z + 0.06f), W(sw / 2, y + sh / 2, z + 0.06f), W(-sw / 2, y + sh / 2, z + 0.06f), W.dir(0, 0, 1), scr, {0, 0, 1, 1, sw / sh});
    addLight(S, W(0, y - 1, z + 4), 16.f, hex(0x9ab8ff), 120.f);
  }
  // vertical neon signs sticking out from the facade
  int signs = zak ? R.irange(2, 3) : L.cls == C_ALLEY ? R.irange(0, 1) : R.irange(0, 2);
  for (int i = 0; i < signs; i++) {
    float sh = R.range(2.2f, 3.8f), sx = (i % 2 ? -1 : 1) * (L.w / 2 - 0.4f), sy = std::min(h - sh / 2, fh + sh / 2 + 0.4f + (i / 2) * (sh + 0.5f) + (i % 2) * 0.6f);
    verticalSign(S, R, W, sx, sy, sh, fz, i < 2);
  }
  // the shop itself lights the sidewalk and road
  if (open) addLight(S, W(0, 2.2f, fz + 1.6f), 12.f, glow, 50.f);
  if (R.chance(0.22f)) vending(S, R, W, (R.chance(0.5f) ? -1 : 1) * (L.w / 2 - 0.8f), fz + 0.45f);
}

// ---------- shrine park ----------
void shrine(Scene &S, RNG &R, const Local &W, float w, float d) {
  const Surf verm{hex(0xc8321e), 0.5f}, stone{hex(0x7a776f), 0.9f}, wood{hex(0x3a2a1e), 0.85f, MAT_WOOD}, tile{hex(0x2f4a44), 0.55f, MAT_ROOF}, black{hex(0x141414), 0.5f};
  quad(S, W(-w / 2, 0.03f, -d / 2), W(w / 2, 0.03f, -d / 2), W(w / 2, 0.03f, d / 2), W(-w / 2, 0.03f, d / 2), v3(0, 1, 0), {hex(0x77736a), 0.95f, MAT_GROUND});
  // low stone wall on three sides
  box(S, W(0, 0.5f, -d / 2 + 0.25f), w, 1.0f, 0.5f, W.rot, stone);
  for (float sx : {-1.f, 1.f}) box(S, W(sx * (w / 2 - 0.25f), 0.5f, 0), 0.5f, 1.0f, d, W.rot, stone);
  // torii
  float tz = d / 2 - 2.0f;
  for (float sx : {-1.f, 1.f}) {
    box(S, W(sx * 2.1f, 2.3f, tz), 0.38f, 4.6f, 0.38f, W.rot, verm);
    box(S, W(sx * 2.1f, 0.25f, tz), 0.6f, 0.5f, 0.6f, W.rot, black);
  }
  box(S, W(0, 4.7f, tz), 6.2f, 0.32f, 0.5f, W.rot, verm);
  box(S, W(0, 4.95f, tz), 6.7f, 0.16f, 0.65f, W.rot, black);
  box(S, W(0, 3.75f, tz), 5.2f, 0.26f, 0.3f, W.rot, verm);
  box(S, W(0, 4.2f, tz), 0.5f, 0.7f, 0.12f, W.rot, black);
  // approach path, stone lanterns
  quad(S, W(-1.3f, 0.05f, -d / 2 + 9), W(1.3f, 0.05f, -d / 2 + 9), W(1.3f, 0.05f, d / 2), W(-1.3f, 0.05f, d / 2), v3(0, 1, 0), {hex(0x8f8b82), 0.9f, MAT_WALK});
  for (float lz : {d / 2 - 6.f, d / 2 - 11.f}) for (float sx : {-1.f, 1.f}) {
    V3 p = W(sx * 2.4f, 0, lz);
    box(S, p + v3(0, 0.2f, 0), 0.6f, 0.4f, 0.6f, W.rot, stone);
    box(S, p + v3(0, 0.95f, 0), 0.26f, 1.1f, 0.26f, W.rot, stone);
    box(S, p + v3(0, 1.72f, 0), 0.46f, 0.44f, 0.46f, W.rot, {hex(0x504030), 0.8f, MAT_PLAIN, hex(0xffc27a), 3.f});
    box(S, p + v3(0, 2.02f, 0), 0.8f, 0.16f, 0.8f, W.rot, stone);
    box(S, p + v3(0, 2.2f, 0), 0.3f, 0.2f, 0.3f, W.rot, stone);
    addLight(S, p + v3(0, 1.6f, 0), 9.f, hex(0xffc27a), 55.f);
  }
  // hall on a stone platform
  float hz = -d / 2 + 5.5f;
  box(S, W(0, 0.3f, hz), 9.5f, 0.6f, 7.5f, W.rot, stone);
  for (int k = 0; k < 2; k++) box(S, W(0, 0.15f + k * 0.15f, hz + 4.1f - k * 0.35f), 3.4f, 0.3f - k * 0.0f, 0.7f, W.rot, stone);
  box(S, W(0, 2.2f, hz), 7.0f, 3.2f, 5.0f, W.rot, wood);
  box(S, W(0, 1.9f, hz + 2.53f), 5.0f, 2.3f, 0.06f, W.rot, {hex(0x2a1c12), 0.7f, MAT_LATTICE, hex(0xffc27a), 1.2f});
  for (float sx : {-1.f, 1.f}) for (float sz : {-1.f, 1.f}) box(S, W(sx * 3.9f, 2.2f, hz + sz * 2.9f), 0.3f, 3.2f, 0.3f, W.rot, verm);
  gableRoof(S, W, 3.8f, 7.6f, 5.8f, 2.5f, 1.4f, tile, wood, hz);
  box(S, W(0, 3.35f, hz + 3.1f), 4.6f, 0.2f, 0.2f, W.rot, {hex(0xc8b888), 0.9f});   // shimenawa
  box(S, W(0, 0.95f, hz + 3.3f), 1.3f, 0.7f, 0.7f, W.rot, wood);                    // offering box
  for (float sx : {-1.f, 1.f}) lantern(S, W(sx * 2.9f, 2.9f, hz + 3.3f), hex(0xff5a30), 0.42f, 50.f);
  addLight(S, W(0, 3.0f, hz + 5.5f), 14.f, hex(0xffc890), 60.f);
  // trees around the edge
  for (int k = 0; k < 9; k++) {
    float lx = (k % 2 ? 1 : -1) * R.range(w / 2 - 5.5f, w / 2 - 2), lz = -d / 2 + 2.5f + k * (d - 6) / 9;
    V3 p = W(lx, 0, lz);
    S.treeSpots.push_back(simd_make_float3(p.x, p.z, k % 3 == 0 ? 0.f : 1.f));
  }
}

// ---------- coin parking ----------
void coinParking(Scene &S, RNG &R, const Local &W, float w, float d, int &parked) {
  const Surf white{hex(0xe4e2da), 0.6f, MAT_PAINT}, yellow{hex(0xf2c21a), 0.5f}, iron{hex(0x2a2c30), 0.5f, MAT_METAL};
  quad(S, W(-w / 2, 0.03f, -d / 2), W(w / 2, 0.03f, -d / 2), W(w / 2, 0.03f, d / 2 + 1.3f), W(-w / 2, 0.03f, d / 2 + 1.3f), v3(0, 1, 0), {hex(0x54555a), 0.75f, MAT_ASPHALT});
  int bays = int(w / 3.0f);
  float x0 = -bays * 1.5f;
  for (int k = 0; k <= bays; k++) box(S, W(x0 + k * 3.0f, 0.04f, -d / 2 + 3.2f), 0.1f, 0.01f, 5.4f, W.rot, white);
  for (int k = 0; k < bays; k++) {
    float lx = x0 + k * 3.0f + 1.5f;
    box(S, W(lx, 0.1f, -d / 2 + 1.0f), 1.8f, 0.14f, 0.2f, W.rot, yellow);                 // wheel stop
    box(S, W(lx, 0.07f, -d / 2 + 3.3f), 1.5f, 0.08f, 0.5f, W.rot, iron);                  // flap lock
    if (parked < 16 && R.chance(0.7f)) {
      V3 p = W(lx + R.range(-0.15f, 0.15f), 0, -d / 2 + 3.3f + R.range(-0.2f, 0.2f));
      S.parking.push_back(simd_make_float4(p.x, p.z, W.rot + (R.chance(0.3f) ? float(M_PI) : 0.f) + R.range(-0.04f, 0.04f), float(parked % 4)));
      parked++;
    }
  }
  // fence at the back and sides
  // (in panels, each of which a car can knock flat: crash.h)
  { int np = std::max(1, int(ceilf(w / 2.6f))); float pw = w / np; for (int k = 0; k < np; k++) { BrkScope bk(S, BK_FENCE, W.rot); box(S, W(-w / 2 + (k + 0.5f) * pw, 0.9f, -d / 2 + 0.1f), pw - 0.03f, 1.8f, 0.06f, W.rot, {hex(0x8a8d90), 0.6f, MAT_METAL}); } }
  for (float sx : {-1.f, 1.f}) { int np = std::max(1, int(ceilf((d - 2.0f) / 2.6f))); float pl = (d - 2.0f) / np; for (int k = 0; k < np; k++) { BrkScope bk(S, BK_FENCE, W.rot); box(S, W(sx * (w / 2 - 0.05f), 0.6f, -1.0f - (d - 2.0f) / 2 + (k + 0.5f) * pl), 0.06f, 1.2f, pl - 0.03f, W.rot, {hex(0x8a8d90), 0.6f, MAT_METAL}); } }
  // sign on a pole, pay station, floodlight
  float sx = w / 2 - 0.6f, sz = d / 2 - 2.4f;   // inside the lot: the whole frontage is the way in and out
  brkBegin(S, BK_SIGN, W(sx, 2.0f, sz), W.rot, 0.08f, 2.0f, 0.08f);
  box(S, W(sx, 2.0f, sz), 0.14f, 4.0f, 0.14f, W.rot, iron);
  box(S, W(sx, 4.3f, sz), 1.3f, 1.3f, 0.2f, W.rot, {hex(0x1c4fb0), 0.4f, MAT_PLAIN, hex(0x2a6cff), 2.4f});
  box(S, W(sx, 4.3f, sz + 0.11f), 0.5f, 0.8f, 0.02f, W.rot, {hex(0xffffff), 0.4f, MAT_PLAIN, hex(0xffffff), 3.f});
  Local Ws{W(sx, 0, sz).x, W(sx, 0, sz).z, W.rot};
  signBoard(S, R, Ws, 3.2f, 0.12f, 1.8f, 0.5f, 14);
  brkEnd();
  box(S, W(-w / 2 + 0.6f, 0.8f, d / 2 - 2.4f), 0.7f, 1.6f, 0.5f, W.rot, {hex(0xe8e8e4), 0.5f});
  box(S, W(-w / 2 + 0.6f, 1.2f, d / 2 - 2.14f), 0.5f, 0.4f, 0.02f, W.rot, {hex(0x101010), 0.3f, MAT_PLAIN, hex(0x9ad0ff), 2.f});
  box(S, W(0, 3.0f, -d / 2 + 0.3f), 0.12f, 6.0f, 0.12f, W.rot, iron);
  box(S, W(0, 6.0f, -d / 2 + 0.8f), 0.9f, 0.14f, 0.5f, W.rot, {hex(0x202020), 0.4f, MAT_PLAIN, hex(0xe8f0ff), 6.f});
  addLight(S, W(0, 5.6f, -d / 2 + 1.2f), 18.f, hex(0xe8f0ff), 190.f, true);
}

// ---------- level-crossing warning post: striped pole, crossbuck, twin red lamps ----------
void xingPost(Scene &S, V3 p, V3 f, V3 n) {
  const Surf yel{hex(0xf2c21a), 0.5f}, blk{hex(0x111111), 0.5f}, grey{hex(0x8a8d90), 0.5f, MAT_METAL};
  float yaw = atan2f(-n.z, n.x);
  for (int k = 0; k < 8; k++) box(S, p + v3(0, 0.21f + k * 0.42f, 0), 0.14f, 0.42f, 0.14f, yaw, k % 2 ? blk : yel);
  box(S, p + v3(0, 0.75f, 0) - f * 0.22f, 0.42f, 1.1f, 0.36f, yaw, grey);                      // barrier mechanism
  box(S, p + v3(0, 2.45f, 0) + f * 0.02f, 0.9f, 0.36f, 0.12f, yaw, blk);                       // lamp board
  for (float s : {-1.f, 1.f}) {
    box(S, p + v3(0, 2.45f, 0) + n * (s * 0.28f) + f * 0.085f, 0.22f, 0.22f, 0.02f, yaw, {hex(0x3a0404), 0.3f, MAT_PLAIN, hex(0xff1408), 0.35f});
    // crossbuck plank
    V3 c = p + v3(0, 3.2f, 0) + f * (0.09f + s * 0.012f), d1 = n * 0.7071f + v3(0, s * 0.7071f, 0), d2 = v3(0, 0.7071f, 0) - n * (s * 0.7071f);
    quad(S, c - d1 * 0.62f - d2 * 0.07f, c + d1 * 0.62f - d2 * 0.07f, c + d1 * 0.62f + d2 * 0.07f, c - d1 * 0.62f + d2 * 0.07f, f, yel);
    for (float e : {-0.45f, 0.45f}) quad(S, c + d1 * (e - 0.09f) - d2 * 0.072f + f * 0.004f, c + d1 * (e + 0.09f) - d2 * 0.072f + f * 0.004f, c + d1 * (e + 0.09f) + d2 * 0.072f + f * 0.004f, c + d1 * (e - 0.09f) + d2 * 0.072f + f * 0.004f, f, blk);
  }
  box(S, p + v3(0, 3.9f, 0), 0.3f, 0.3f, 0.3f, yaw, grey);                                     // bell
}

}  // namespace

// ---------- the tower: a red-and-white lattice broadcasting tower, lit up for the night ----------
void tower(Scene &S, V3 c, float plot) {
  const float H = 118, B = std::min(15.f, plot / 2 - 4), TOP = 0.78f * H;
  const Surf orange{hex(0xd8401a), 0.5f, MAT_PLAIN, hex(0xff641c), 1.7f}, white{hex(0xe8e4dc), 0.5f, MAT_PLAIN, hex(0xffe2b8), 1.3f};
  const Surf paving{hex(0x8a867e), 0.9f, MAT_WALK}, concrete{hex(0x77756f), 0.85f}, glow{hex(0x403020), 0.3f, MAT_PLAIN, hex(0xffd9a0), 1.0f}, dark{hex(0x1a1a1c), 0.6f};
  const V3 UP = v3(0, 1, 0);
  float h = plot / 2;
  quad(S, c + v3(-h, 0.04f, -h), c + v3(h, 0.04f, -h), c + v3(h, 0.04f, h), c + v3(-h, 0.04f, h), UP, paving);
  quad(S, c + v3(-h, 0.04f, -h), c + v3(-h, 0.04f, h), c + v3(h, 0.04f, h), c + v3(h, 0.04f, -h), UP, paving);
  auto hw = [&](float y) { return y < TOP ? 1.3f + (B - 1.3f) * powf(1 - y / TOP, 2.1f) : 1.3f; };
  const float SX[4] = {1, 1, -1, -1}, SZ[4] = {1, -1, -1, 1};
  float y0 = 0; int level = 0;
  while (y0 < TOP - 0.5f) {
    float y1 = std::min(TOP, y0 + std::max(3.2f, 10.f * (1 - y0 / H * 0.85f)));
    float w0 = hw(y0), w1 = hw(y1), t = y0 / H, th = 0.32f + 0.75f * (1 - t);
    const Surf &s = int(y0 / TOP * 7) % 2 == 0 ? orange : white;
    for (int k = 0; k < 4; k++) {
      int k2 = (k + 1) % 4;
      V3 a0 = c + v3(SX[k] * w0, y0, SZ[k] * w0), a1 = c + v3(SX[k] * w1, y1, SZ[k] * w1), b0 = c + v3(SX[k2] * w0, y0, SZ[k2] * w0), b1 = c + v3(SX[k2] * w1, y1, SZ[k2] * w1);
      beam(S, a0, a1, th, s);
      beam(S, a1, b1, th * 0.6f, s);
      if (level > 0) { beam(S, a0, b1, th * 0.42f, s); beam(S, b0, a1, th * 0.42f, s); }
      else beam(S, a0 + (a1 - a0) * 0.45f, (a1 + b1) * 0.5f, th * 0.6f, s), beam(S, b0 + (b1 - b0) * 0.45f, (a1 + b1) * 0.5f, th * 0.6f, s);   // the arch between the feet
    }
    y0 = y1; level++;
  }
  // observation decks, the hall between the feet, the mast
  for (float f : {0.36f, 0.66f}) {
    float y = f * H, w = hw(y) * 2 + (f < 0.5f ? 5.5f : 2.6f), dh = f < 0.5f ? 5.5f : 3.2f;
    box(S, c + v3(0, y, 0), w, dh, w, 0, white);
    box(S, c + v3(0, y, 0), w + 0.1f, dh * 0.42f, w + 0.1f, 0, glow);
    box(S, c + v3(0, y + dh / 2 + 0.15f, 0), w + 0.6f, 0.3f, w + 0.6f, 0, dark);
  }
  box(S, c + v3(0, 4.5f, 0), B * 1.05f, 9, B * 1.05f, 0, concrete);
  for (float y : {2.2f, 6.2f}) box(S, c + v3(0, y, 0), B * 1.05f + 0.1f, 1.7f, B * 1.05f + 0.1f, 0, glow);
  beam(S, c + v3(0, TOP, 0), c + v3(0, TOP + (H - TOP) * 0.55f, 0), 1.5f, white);
  beam(S, c + v3(0, TOP + (H - TOP) * 0.55f, 0), c + v3(0, H, 0), 0.6f, orange);
  box(S, c + v3(0, H + 0.3f, 0), 0.7f, 0.7f, 0.7f, 0, {hex(0x300000), 0.3f, MAT_PLAIN, hex(0xff1408), 6.f});
  // floodlights at the feet wash the plaza and the street in orange
  for (int k = 0; k < 4; k++) addLight(S, c + v3(SX[k] * B * 0.75f, 7.f, SZ[k] * B * 0.75f), 30.f, hex(0xff8a3a), 240.f);
  for (int k = 0; k < 8; k++) { float a = float(k) * 0.785f + 0.39f; S.treeSpots.push_back(v3(c.x + cosf(a) * (h - 2.5f) * 1.2f * std::min(1.f, 1 / std::max(fabsf(cosf(a)), fabsf(sinf(a))) / 1.2f), c.z + sinf(a) * (h - 2.5f) * 1.2f * std::min(1.f, 1 / std::max(fabsf(cosf(a)), fabsf(sinf(a))) / 1.2f), k % 2 ? 1.f : 0.f)); }
}

void buildScene(Scene &S) {
  RNG R(8128);
  std::vector<Node> nodes;
  std::vector<Edge> edges;
  // ---------- Namihama: the road network, district by district (reference/namihama_map.webp; 1 px of that map = 2 m) ----------
  // North is -z. The sea lies along the north, the mountain along the south, the canal west of the centre, the river east of it.
  auto node = [&](float x, float z) { nodes.push_back({x, z}); return int(nodes.size()) - 1; };
  auto addEdge = [&](int a, int b, Cls cls, float bend) {
    for (size_t i = 0; i < edges.size(); i++) if ((edges[i].a == a && edges[i].b == b) || (edges[i].a == b && edges[i].b == a)) return int(i);
    edges.push_back({a, b, cls, bend});
    return int(edges.size()) - 1;
  };
  // the centre: one lattice of streets, split down the middle by the railway (the station sits in the gap)
  const float CX[] = {-470, -365, -260, -155, -50, 120, 215, 310, 405, 500};
  const float CZ[] = {-520, -425, -335, -245, -150, -55, 20, 85};
  const int NCX = 10, NCZ = 8, RAILGAP = 4, AVE_ROW = 4;   // the primary road is row 4; columns 4 and 5 flank the tracks
  auto cid = [&](int c, int r) { return r * NCX + c; };
  for (int r = 0; r < NCZ; r++) for (int c = 0; c < NCX; c++) node(CX[c] + R.range(-7, 7), CZ[r] + (r == AVE_ROW ? 0.f : R.range(-7, 7)));
  for (int r = 0; r < NCZ; r++) for (int c = 0; c < NCX; c++) {
    bool neon = r < AVE_ROW && c <= RAILGAP, down = r < AVE_ROW && c > RAILGAP;
    if (c + 1 < NCX && !(c == RAILGAP && r == 2))   // (no road through the station itself)
      addEdge(cid(c, r), cid(c + 1, r), r == AVE_ROW ? C_AVENUE : down ? C_STREET : R.chance(neon ? 0.4f : 0.5f) ? C_ALLEY : C_STREET, r == AVE_ROW ? 0.f : R.range(-12, 12));
    if (r + 1 < NCZ) addEdge(cid(c, r), cid(c, r + 1), (down && c % 2 == 1) ? C_AVENUE : down ? C_STREET : R.chance(neon ? 0.4f : 0.5f) ? C_ALLEY : C_STREET, R.range(-12, 12));
  }
  // the expressway loop round the centre: long uninterrupted sides, joined to the streets only at its interchanges
  const float RX0 = -530, RX1 = 562, RZ0 = -578, RZ1 = 141, CH = 70;
  std::vector<int> ringE;
  int rN1 = node(-155, RZ0), rN2 = node(215, RZ0), rS1 = node(-260, RZ1), rS2 = node(310, RZ1);
  int rW1 = node(RX0, -425), rW2 = node(RX0, -150), rW3 = node(RX0, 20), rE1 = node(RX1, -335), rE2 = node(RX1, -150), rE3 = node(RX1, 20);
  int kNWa = node(RX0, RZ0 + CH), kNWb = node(RX0 + CH, RZ0), kNEa = node(RX1 - CH, RZ0), kNEb = node(RX1, RZ0 + CH);
  int kSEa = node(RX1, RZ1 - CH), kSEb = node(RX1 - CH, RZ1), kSWa = node(RX0 + CH, RZ1), kSWb = node(RX0, RZ1 - CH);
  {
    const int loop[] = {kNWb, rN1, rN2, kNEa, kNEb, rE1, rE2, rE3, kSEa, kSEb, rS2, rS1, kSWa, kSWb, rW3, rW2, rW1, kNWa};
    for (int k = 0; k < 18; k++) ringE.push_back(addEdge(loop[k], loop[(k + 1) % 18], C_AVENUE, 0));
  }
  addEdge(rN1, cid(3, 0), C_STREET, 0); addEdge(rN2, cid(6, 0), C_STREET, 0);                       // interchanges: north
  addEdge(rS1, cid(2, NCZ - 1), C_STREET, 0); addEdge(rS2, cid(7, NCZ - 1), C_STREET, 0);           // south
  addEdge(rW1, cid(0, 1), C_STREET, 0); addEdge(rW2, cid(0, AVE_ROW), C_AVENUE, 0); addEdge(rW3, cid(0, 6), C_STREET, 0);   // west
  addEdge(rE1, cid(NCX - 1, 2), C_STREET, 0); addEdge(rE2, cid(NCX - 1, AVE_ROW), C_AVENUE, 0); addEdge(rE3, cid(NCX - 1, 6), C_STREET, 0);   // east
  // ---------- the coast road: a zig-zag along the whole bay, out to the lighthouse cape in the north-east ----------
  std::vector<int> coastE, coastN;
  {
    const float CP[][2] = {{-1120, -690}, {-960, -705}, {-800, -690}, {-640, -712}, {-480, -682}, {-320, -748}, {-155, -690}, {10, -752}, {215, -694}, {400, -756}, {560, -698}, {700, -742}, {800, -760}, {890, -815}, {960, -860}};
    RNG RC(4711);
    for (auto &q : CP) coastN.push_back(node(q[0], q[1]));
    for (size_t k = 0; k + 1 < coastN.size(); k++) coastE.push_back(addEdge(coastN[k], coastN[k + 1], C_STREET, RC.range(-5, 5)));
    S.coastEdges = coastE;
    S.coastEdges.push_back(addEdge(rN1, coastN[6], C_STREET, RC.range(-5, 5)));   // (the roads down to the sea are favoured too)
    S.coastEdges.push_back(addEdge(rN2, coastN[8], C_STREET, RC.range(-5, 5)));
  }
  // ---------- the port (north-west): a few wide roads between the quays and the container yards ----------
  int pt[3][4];
  {
    const float PX[] = {-1120, -960, -800, -640}, PZ[] = {-545, -400};
    for (int c = 0; c < 4; c++) { pt[0][c] = coastN[size_t(c)]; for (int r = 0; r < 2; r++) pt[r + 1][c] = node(PX[c], PZ[r]); }
    for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) { if (c + 1 < 4 && r > 0) addEdge(pt[r][c], pt[r][c + 1], C_STREET, 0); if (r + 1 < 3) addEdge(pt[r][c], pt[r + 1][c], C_STREET, 0); }
    addEdge(pt[2][3], rW1, C_STREET, 0);   // over the canal to the loop
  }
  // ---------- the west side: homes on winding lanes ----------
  int westFoot = -1, westCorner = -1;
  {
    const float WX[] = {-1130, -1010, -890, -770, -650}, WZ[] = {-320, -235, -150, -60, 40, 140};
    RNG RW(2718);
    int w[6][5];
    for (int r = 0; r < 6; r++) for (int c = 0; c < 5; c++) w[r][c] = node(WX[c] + RW.range(-20, 20), WZ[r] + RW.range(-18, 18));
    for (int r = 0; r < 6; r++) for (int c = 0; c < 5; c++) {
      bool edge = r == 0 || r == 5 || c == 0 || c == 4;
      if (c + 1 < 5 && (edge || r == 2 || RW.chance(0.85f))) addEdge(w[r][c], w[r][c + 1], r == 2 ? C_STREET : RW.chance(0.5f) ? C_ALLEY : C_STREET, RW.range(-12, 12));
      if (r + 1 < 6 && (edge || RW.chance(0.85f))) addEdge(w[r][c], w[r + 1][c], RW.chance(0.5f) ? C_ALLEY : C_STREET, RW.range(-12, 12));
    }
    addEdge(pt[2][0], w[0][0], C_STREET, 0); addEdge(pt[2][2], w[0][3], C_STREET, 0); addEdge(pt[2][3], w[0][4], C_STREET, 0);   // up to the port
    addEdge(w[2][4], rW2, C_AVENUE, 0); addEdge(w[4][4], rW3, C_STREET, 0);                                                    // over the canal to the loop
    westFoot = w[5][4]; westCorner = w[5][0];
  }
  // ---------- the farm flats (east, across the river): a few long straight roads ----------
  int fm[5][4];
  {
    const float FX[] = {760, 900, 1040, 1170}, FZ[] = {-600, -335, -150, 20, 150};
    for (int r = 0; r < 5; r++) for (int c = 0; c < 4; c++) fm[r][c] = node(FX[c], FZ[r]);
    RNG RF(5150);
    for (int r = 0; r < 5; r++) for (int c = 0; c < 4; c++) { if (c + 1 < 4) addEdge(fm[r][c], fm[r][c + 1], r == 1 ? C_AVENUE : C_STREET, r == 1 ? 0.f : RF.range(-16, 16)); if (r + 1 < 5 && c != 2 && c != 0) addEdge(fm[r][c], fm[r + 1][c], C_STREET, RF.range(-16, 16)); }
    // The river road: one long run of S-bends down the east bank, from the coast to the foothills. It meets each of the
    // three bridge roads at a junction of its own.
    int b1 = node(712, -335), b2 = node(712, -150), b3 = node(712, 20);
    addEdge(rE1, b1, C_AVENUE, 0); addEdge(b1, fm[1][0], C_AVENUE, 0);   // three bridges over the river
    addEdge(rE2, b2, C_AVENUE, 0); addEdge(b2, fm[2][0], C_AVENUE, 0);
    addEdge(rE3, b3, C_STREET, 0); addEdge(b3, fm[3][0], C_STREET, 0);
    {
      const int via[] = {fm[0][0], node(700, -515), node(752, -425), b1, node(756, -243), b2, node(760, -66), b3, node(752, 88), fm[4][0]};
      for (int k = 0; k + 1 < 10; k++) addEdge(via[k], via[k + 1], C_STREET, k % 2 ? 14.f : -14.f);
    }
    addEdge(fm[0][0], coastN[12], C_STREET, 0);
  }
  // ---------- the foothill road along the south, and the two mountain passes that climb from it to the summit ----------
  std::vector<int> hillE, hillN;
  hill::Design HD;
  {
    int f0 = node(-640, 228), f1 = node(-425, 215), f2 = node(-260, 222), f3 = node(-110, 215), f4 = node(120, 222), f5 = node(310, 215), f6 = node(562, 226);
    const int F[] = {f0, f1, f2, f3, f4, f5, f6};
    for (int k = 0; k + 1 < 7; k++) addEdge(F[k], F[k + 1], C_STREET, k % 2 ? 6.f : -6.f);
    addEdge(rS1, f2, C_STREET, 0); addEdge(rS2, f5, C_STREET, 0); addEdge(westFoot, f0, C_STREET, 0); addEdge(f6, fm[4][0], C_STREET, 0);
#define HILL_PART 1
#include "hill.inc"   // the passes, the river link and the ridge road
  }
  std::vector<char> isRing(4096, 0);
  for (int ei : ringE) isRing[size_t(ei)] = 1;
  // which district a point lies in decides what gets built there
  enum Dist { D_NONE, D_NEON, D_DOWN, D_OLD, D_BAND, D_PORT, D_WEST, D_FARM };
  auto district = [&](float x, float z) {
    if (z > 236) return D_NONE;                                   // the mountain
    if (x > RIVER_X - 40) return x > RIVER_X + 40 ? D_FARM : D_NONE;
    if (x < CANAL_X - 10) return z < -360 ? D_PORT : D_WEST;
    if (x > RX0 + 8 && x < RX1 - 8 && z > RZ0 + 8 && z < RZ1 - 8) return z < -150 ? (x < RAIL_X ? D_NEON : D_DOWN) : D_OLD;
    return D_BAND;                                                // between the loop and the sea, and between the loop and the mountain
  };
  // pavements are laid in a different paving in each district (granite slabs in the business quarter, herringbone brick among the
  // bars, hexagonal blocks in the old town, plain concrete at the port...)
  auto walkAt = [&](float x, float z, Cls cls) {
    int L;
    switch (district(x, z)) {
      case D_DOWN: L = cls == C_ALLEY ? M_SQUARE_CONCRETE_PAVERS : M_GRANITE_TILE_03; break;
      case D_NEON: L = cls == C_ALLEY ? M_CONCRETE_PAVERS_02 : M_HERRINGBONE_PAVEMENT_03; break;
      case D_OLD: L = M_HEXAGONAL_CONCRETE_PAVING; break;
      case D_WEST: L = M_INTERLOCKING_CONCRETE_PAVERS; break;
      case D_BAND: L = M_CONCRETE_PAVERS_02; break;
      case D_PORT: L = M_CRACKED_CONCRETE; break;
      case D_FARM: L = M_BRUSHED_CONCRETE_03; break;
      default: L = M_ANTI_SLIP_CONCRETE; break;
    }
    Surf w{{0.8f, 0.8f, 0.8f}, 0.9f, MAT_WALK}; w.su = float(L + 1); w.sv = MATLIB[L].tpm;
    return w;
  };
  std::vector<char> isHill(4096, 0);
  for (int ei : hillE) isHill[size_t(ei)] = 1;
  for (size_t i = 0; i < edges.size(); i++) { nodes[edges[i].a].edges.push_back(int(i)); nodes[edges[i].b].edges.push_back(int(i)); }
  for (size_t ni = 0; ni < nodes.size(); ni++) {
    Node &n = nodes[ni];
    float m = 0; for (int e : n.edges) m = std::max(m, rc(edges[e].cls).w); n.r = m / 2 + 4.5f;
    // Roads that meet at a sharp angle must be cut back further, or one road's pavement and kerb end up lying across its
    // neighbour's carriageway (and the cars drive over them). The junction is as big as its tightest pair of roads needs.
    for (int ea : n.edges) for (int eb : n.edges) {
      if (ea >= eb) continue;
      const Node &A = nodes[edges[ea].a == int(ni) ? edges[ea].b : edges[ea].a], &B = nodes[edges[eb].a == int(ni) ? edges[eb].b : edges[eb].a];
      float ax = A.x - n.x, az = A.z - n.z, bx = B.x - n.x, bz = B.z - n.z, la = hypotf(ax, az), lb = hypotf(bx, bz);
      if (la < 1 || lb < 1) continue;
      float th = acosf(std::clamp((ax * bx + az * bz) / (la * lb), -1.f, 1.f)) - 0.12f;   // a little less, for the roads' bends
      if (th > 2.6f) continue;
      const RoadClass &Ca = rc(edges[ea].cls), &Cb = rc(edges[eb].cls);
      float need = (Ca.w / 2 + Ca.walk + Cb.w / 2 + Cb.walk + 0.6f) / (2 * sinf(std::max(0.35f, th) / 2));
      n.r = std::max(n.r, std::min(need, 20.f));
    }
  }
  // the two avenues meet in a big scramble crossing
  S.scrambleNode = cid(RAILGAP, 3);   // the big crossing outside the station
  nodes[S.scrambleNode].r = std::max(18.f, nodes[S.scrambleNode].r);

  // sample every road centre line, trimmed back to the junction edges
  for (auto &e : edges) {
    const Node &A = nodes[e.a], &B = nodes[e.b];
    float dx = B.x - A.x, dz = B.z - A.z, L = hypotf(dx, dz), nx = -dz / L, nz = dx / L;
    if (e.hr >= 0) {   // a hill road brings its own centre line (hill.inc), trimmed back to the junctions like any other
      const hill::Road &HRd = HD.roads[size_t(e.hr)]; e.hi = -1;
      for (int i = HRd.cut[size_t(e.hseg)]; i <= HRd.cut[size_t(e.hseg) + 1]; i++) { const hill::HP &q = HRd.p[size_t(i)]; bool in = hypotf(q.x - A.x, q.z - A.z) >= A.r && hypotf(q.x - B.x, q.z - B.z) >= B.r; if (!in) { if (e.hi >= 0 && i > (HRd.cut[size_t(e.hseg)] + HRd.cut[size_t(e.hseg) + 1]) / 2) break; continue; } if (e.hi < 0) e.hi = i; e.pts.push_back({q.x, q.z, q.tx, q.tz}); }
      e.length = float(e.pts.size());
      continue;
    }
    int n = int(ceilf(L));
    std::vector<Sample> raw;
    for (int i = 0; i <= n; i++) {
      float t = float(i) / n, b = sinf(float(M_PI) * t) * e.bend;
      float x = A.x + dx * t + nx * b, z = A.z + dz * t + nz * b;
      if (hypotf(x - A.x, z - A.z) < A.r || hypotf(x - B.x, z - B.z) < B.r) continue;
      raw.push_back({x, z, 0, 0});
    }
    for (size_t i = 0; i < raw.size(); i++) {
      const Sample &p = raw[i > 0 ? i - 1 : i], &q = raw[i + 1 < raw.size() ? i + 1 : i];
      float tx = q.x - p.x, tz = q.z - p.z, l = hypotf(tx, tz);
      if (l < 1e-4f) { raw[i].tx = dx / L; raw[i].tz = dz / L; } else { raw[i].tx = tx / l; raw[i].tz = tz / l; }   // (a road trimmed to one sample keeps its overall direction)
    }
    e.pts = raw;
    e.length = float(raw.size());
  }

  S.x0 = 1e9f; S.z0 = 1e9f; S.x1 = -1e9f; S.z1 = -1e9f;
  for (auto &n : nodes) { S.x0 = std::min(S.x0, n.x); S.x1 = std::max(S.x1, n.x); S.z0 = std::min(S.z0, n.z); S.z1 = std::max(S.z1, n.z); }
  S.x0 -= 120; S.z0 -= 120; S.x1 += 120; S.z1 += 120;
  Grid grid(int(S.x0), int(S.z0), int(S.x1 - S.x0), int(S.z1 - S.z0));

  const Surf asphalt{hex(0x5a5b60), 0.75f, MAT_ASPHALT}, walk{hex(0x8a867e), 0.9f, MAT_WALK}, curb{hex(0x8a8782), 0.8f};
  const Surf white{hex(0xe4e2da), 0.6f, MAT_PAINT}, orange{hex(0xe08a1e), 0.6f, MAT_PAINT};
  const V3 UP = v3(0, 1, 0);

  // ground
  const float cx0 = CANAL_X - CANAL_W / 2, cx1 = CANAL_X + CANAL_W / 2, zA = S.z0 - 600, zB = S.z1 + 600, wy = -1.7f;
  const Surf ground{hex(0x2a2927), 0.95f, MAT_GROUND}, stone{hex(0x6d6a63), 0.9f, MAT_WALK}, water{hex(0x010305), 0.04f, MAT_WATER};
  // ---------- the hill: a mountain with ridges and gullies, graded to the roads that climb it ----------
#define HILL_PART 2
#include "hill.inc"

  {   // where the railway and the canal meet the hill they go underground: a tunnel mouth and a culvert
    const Surf conc{hex(0x6a6862), 0.9f, MAT_WALK}, dark{hex(0x050506), 0.9f};
    float zt = 262;
    box(S, v3(RAIL_X, 4.0f, zt), 13.f, 8.f, 1.2f, 0, conc); box(S, v3(RAIL_X, 3.0f, zt - 0.65f), 9.6f, 6.f, 0.1f, 0, dark);
    box(S, v3(CANAL_X, 1.0f, zt), CANAL_W + 4, 3.6f, 1.2f, 0, conc); box(S, v3(CANAL_X, -0.2f, zt - 0.65f), CANAL_W - 1, 2.6f, 0.1f, 0, dark);
  }

  // ---------- the shore: where the land stops is set by the coast road ----------
  const int SX0 = int(S.x0) - 2700, SXN = int(S.x1 - S.x0) + 5400;
  std::vector<float> zs(size_t(SXN), 1e9f);
  {
    std::vector<float> zr(size_t(SXN), 1e9f);
    auto put = [&](float x, float z) { int k = int(floorf(x)) - SX0; if (k >= 0 && k < SXN) zr[size_t(k)] = std::min(zr[size_t(k)], z); };
    for (int ei : coastE) for (auto &p : edges[size_t(ei)].pts) put(p.x, p.z);
    for (int c : coastN) put(nodes[size_t(c)].x, nodes[size_t(c)].z);
    int first = -1, last = -1;
    for (int k = 0; k < SXN; k++) if (zr[size_t(k)] < 1e8f) { if (first < 0) first = k; last = k; }
    if (first < 0) { first = last = 0; zr[0] = -306.f; }   // no coast road in range: a straight shore
    for (int k = first, prev = first; k <= last; k++) {
      if (zr[size_t(k)] < 1e8f) { prev = k; continue; }
      int nx = k; while (zr[size_t(nx)] > 1e8f) nx++;
      for (int m = prev + 1; m < nx; m++) zr[size_t(m)] = zr[size_t(prev)] + (zr[size_t(nx)] - zr[size_t(prev)]) * float(m - prev) / float(nx - prev);
      k = nx - 1;
    }
    for (int k = 0; k < first; k++) zr[size_t(k)] = zr[size_t(first)];
    for (int k = last + 1; k < SXN; k++) zr[size_t(k)] = zr[size_t(last)];
    for (int k = 0; k < SXN; k++) { float a = 0; int c = 0; for (int m = std::max(0, k - 5); m <= std::min(SXN - 1, k + 5); m++) { a += zr[size_t(m)]; c++; } zs[size_t(k)] = a / c; }
  }
  auto wallZ = [&](float x) { float f = x - SX0; int k = std::clamp(int(floorf(f)), 0, SXN - 2); float t = f - k; return zs[size_t(k)] + (zs[size_t(k) + 1] - zs[size_t(k)]) * t - 12.5f; };
  const float zCN = wallZ(CANAL_X) - 34, zSeaEnd = S.z0 - 2500;
  {
    const Surf sand{hex(0x9c8e74), 0.95f, MAT_GROUND}, wallS{hex(0x6a6862), 0.9f, MAT_WALK}, promen{hex(0x8a867e), 0.9f, MAT_WALK};
    auto seaQuad = [&](float xa, float xb, float za0, float zb0, float za1, float zb1, float r0, float r1) {   // 0 = shore edge, 1 = seaward edge; r = how close to the beach (for the surf)
      Surf s0{Col{r0, 0, 0.5f}, 0.04f, MAT_WATER}, s1{Col{r1, 0, 0.5f}, 0.04f, MAT_WATER};
      uint32_t i0 = addVert(S, v3(xa, wy, za1), UP, s1), i1 = addVert(S, v3(xb, wy, zb1), UP, s1), i2 = addVert(S, v3(xb, wy, zb0), UP, s0), i3 = addVert(S, v3(xa, wy, za0), UP, s0);
      S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3, i0, i2, i1, i0, i3, i2});
    };
    auto strip = [&](float xa, float xb) {
      float za = wallZ(xa), zb = wallZ(xb);
      quad(S, v3(xa, 0, za), v3(xb, 0, zb), v3(xb, 0, zB), v3(xa, 0, zB), UP, ground);
      if (xb > S.x0 - 60 && xa < S.x1 + 60) {
        quad(S, v3(xa, 0.03f, za), v3(xb, 0.03f, zb), v3(xb, 0.03f, zb + 3.4f), v3(xa, 0.03f, za + 3.4f), UP, promen);
        box(S, v3((xa + xb) / 2, 0.24f, (za + zb) / 2 + 0.2f), hypotf(xb - xa, zb - za) + 0.05f, 0.44f, 0.4f, atan2f(-(zb - za), xb - xa), wallS);   // low parapet
      }
      V3 n = v3(0, 0, -1);
      quad(S, v3(xa, -0.95f, za), v3(xb, -0.95f, zb), v3(xb, 0.02f, zb), v3(xa, 0.02f, za), n, wallS);
      quad(S, v3(xa, -0.95f, za), v3(xa, 0.02f, za), v3(xb, 0.02f, zb), v3(xb, -0.95f, zb), n, wallS);
      quad(S, v3(xa, -1.9f, za - 20), v3(xb, -1.9f, zb - 20), v3(xb, -0.95f, zb), v3(xa, -0.95f, za), UP, sand);
      seaQuad(xa, xb, za - 12, zb - 12, za - 32, zb - 32, 1, 0);
      seaQuad(xa, xb, za - 32, zb - 32, zSeaEnd, zSeaEnd, 0, 0);
    };
    const float GX0 = S.x0 - 600, GX1 = S.x1 + 600;
    for (float x = GX0; x < GX1; x += 6) {
      float xa = x, xb = std::min(GX1, x + 6);
      bool cut = false;
      for (auto g : {simd_make_float2(cx0, cx1), simd_make_float2(RIVER_X - RIVER_W / 2, RIVER_X + RIVER_W / 2)}) if (xb > g.x && xa < g.y) { if (xa < g.x) strip(xa, g.x); if (xb > g.y) strip(g.y, xb); cut = true; }
      if (!cut) strip(xa, xb);
    }
    seaQuad(cx0, cx1, zCN, zCN, zSeaEnd, zSeaEnd, 0, 0);                                   // the canal runs out into the sea
    seaQuad(RIVER_X - RIVER_W / 2, RIVER_X + RIVER_W / 2, wallZ(RIVER_X) - 34, wallZ(RIVER_X) - 34, zSeaEnd, zSeaEnd, 0, 0);   // and so does the river
    seaQuad(GX0 - 2200, GX0, wallZ(GX0) - 12, wallZ(GX0) - 12, zSeaEnd, zSeaEnd, 0, 0);     // and the sea carries on past the edges of the map
    seaQuad(GX1, GX1 + 2200, wallZ(GX1) - 12, wallZ(GX1) - 12, zSeaEnd, zSeaEnd, 0, 0);
    for (float x = S.x0; x <= S.x1; x += 0.7f) for (float z = S.z0; z <= wallZ(x) + 3.8f; z += 0.7f) grid.set(x, z, BUILT);   // nothing is built on the beach or in the water

    // promenade: railing on the sea wall, globe lamps, concrete wave-breakers at its foot
    RNG RC(9001);
    const Surf rail{hex(0xdcdad2), 0.5f, MAT_METAL}, tetra{hex(0x7a7872), 0.95f}, lampPole{hex(0x2a3a34), 0.5f, MAT_METAL};
    V3 prevTop = v3(0, 0, 0); bool have = false; int k = 0;
    for (float x = S.x0 - 30; x <= S.x1 + 30; x += 2.5f, k++) {
      bool gap = (x > cx0 - 1.5f && x < cx1 + 1.5f) || fabsf(x - RIVER_X) < RIVER_W / 2 + 1.5f || fabsf(x - RAIL_X) < 6.5f;
      V3 base = v3(x, 0.46f, wallZ(x) + 0.2f);
      if (gap) { have = false; continue; }
      box(S, base + v3(0, 0.35f, 0), 0.07f, 0.7f, 0.07f, 0, rail);
      if (have) { beam(S, prevTop, base + v3(0, 0.68f, 0), 0.05f, rail); beam(S, prevTop - v3(0, 0.32f, 0), base + v3(0, 0.36f, 0), 0.04f, rail); }
      prevTop = base + v3(0, 0.68f, 0); have = true;
      if (k % 11 == 5) {   // globe lamp
        V3 lp = v3(x, 0, wallZ(x) + 1.0f);
        box(S, lp + v3(0, 1.75f, 0), 0.11f, 3.5f, 0.11f, 0, lampPole);
        box(S, lp + v3(0, 3.7f, 0), 0.42f, 0.42f, 0.42f, 0.78f, {hex(0x504030), 0.3f, MAT_PLAIN, hex(0xffe2b0), 5.f});
        addLight(S, lp + v3(0, 3.5f, 0), 15.f, hex(0xffe2b0), 95.f, true);
      }
      if (RC.chance(0.3f)) for (int t = 0; t < 4; t++) {
        V3 tp = v3(x + RC.range(-2, 2), -0.75f + RC.range(-0.25f, 0.25f), wallZ(x) - 1.2f - RC.range(0, 2.4f));
        box(S, tp, 1.5f, 0.55f, 0.55f, RC.range(0, 3.1f), tetra, RC.range(-0.6f, 0.6f), true);
        box(S, tp, 0.55f, 1.4f, 0.55f, RC.range(0, 3.1f), tetra, RC.range(-0.5f, 0.5f), true);
      }
    }
    {   // a wooden pier
      float px = nodes[size_t(coastN[6])].x - 60, pz0 = wallZ(px);
      const Surf wood{hex(0x6a4a2e), 0.8f, MAT_WOOD}, pile{hex(0x3a2c20), 0.9f};
      box(S, v3(px, 0.12f, pz0 - 26), 3.4f, 0.2f, 52.f, 0, wood, 0, true);
      box(S, v3(px, 0.12f, pz0 - 55), 9.f, 0.2f, 6.f, 0, wood, 0, true);
      for (float d = 3; d < 56; d += 6.5f) for (float sx : {-1.5f, 1.5f}) box(S, v3(px + sx, -1.0f, pz0 - d), 0.28f, 2.4f, 0.28f, 0, pile);
      for (float d = 4; d < 52; d += 2.6f) for (float sx : {-1.62f, 1.62f}) box(S, v3(px + sx, 0.62f, pz0 - d), 0.06f, 0.8f, 0.06f, 0, pile);
      for (float sx : {-1.62f, 1.62f}) box(S, v3(px + sx, 1.0f, pz0 - 28), 0.07f, 0.06f, 48.f, 0, pile);
      for (float d : {10.f, 28.f, 46.f, 56.f}) {
        box(S, v3(px - 1.5f, 1.6f, pz0 - d), 0.08f, 3.0f, 0.08f, 0, pile);
        lantern(S, v3(px - 1.5f, 3.0f, pz0 - d), hex(0xffa040), 0.36f, 60.f);
      }
    }
    {   // the lighthouse, on a rock off the furthest point
      float lx = nodes[size_t(coastN.back())].x + 26, lz = wallZ(lx) - 74;
      const Surf rock{hex(0x3a3a3c), 0.95f}, whiteT{hex(0xe6e2d8), 0.6f}, redT{hex(0xb02a20), 0.6f};
      for (int t = 0; t < 9; t++) box(S, v3(lx + RC.range(-7, 7), -1.2f + RC.range(0, 0.9f), lz + RC.range(-6, 6)), RC.range(5, 10), RC.range(1.5f, 3.2f), RC.range(5, 9), RC.range(0, 3.1f), rock, RC.range(-0.2f, 0.2f), true);
      box(S, v3(lx, 0.6f, lz), 7.f, 1.6f, 7.f, 0.3f, rock);
      for (int t = 0; t < 7; t++) box(S, v3(lx, 1.4f + t * 3.0f + 1.5f, lz), 4.4f - t * 0.36f, 3.0f, 4.4f - t * 0.36f, 0.3f + t * 0.785f, t % 3 == 1 ? redT : whiteT);
      box(S, v3(lx, 22.8f, lz), 3.4f, 0.3f, 3.4f, 0.3f, {hex(0x202020), 0.5f});
      box(S, v3(lx, 23.9f, lz), 1.7f, 1.9f, 1.7f, 0.3f, {hex(0x606050), 0.2f, MAT_PLAIN, hex(0xfff2c8), 7.f});
      box(S, v3(lx, 25.2f, lz), 2.4f, 0.7f, 2.4f, 0.3f, redT);
      S.lighthouse = v3(lx, 23.9f, lz);
      addLight(S, v3(lx, 22.f, lz), 34.f, hex(0xfff2c8), 150.f, true);
    }
    for (int b = 0; b < 7; b++) {   // fishing boats lying off the shore, lamps lit
      float bx = S.x0 + 40 + RC.range(0, S.x1 - S.x0 - 80), bz = wallZ(bx) - RC.range(70, 260), yaw = RC.range(0, 3.1f);
      box(S, v3(bx, -1.45f, bz), 2.4f, 0.9f, 7.5f, yaw, {hex(0x1c2a3a), 0.6f}, 0, true);
      V3 cb = v3(bx, 0, bz) + rotY(0, 0, -1.4f, yaw);
      box(S, v3(cb.x, -0.55f, cb.z), 1.7f, 1.1f, 2.2f, yaw, {hex(0xd8d4c8), 0.6f});
      box(S, v3(bx, 0.6f, bz), 0.07f, 2.6f, 0.07f, 0, {hex(0x202020), 0.5f});
      Col lc = hex(b % 3 == 0 ? 0xfff0d0 : b % 3 == 1 ? 0x9affc0 : 0xffb060);
      box(S, v3(bx, 1.95f, bz), 0.26f, 0.26f, 0.26f, 0, {hex(0x202020), 0.3f, MAT_PLAIN, lc, 6.f});
      addLight(S, v3(bx, 1.7f, bz), 22.f, lc, 70.f, true);
    }
    for (float z = wallZ(RAIL_X) - 6; z > S.z0 - 420; z -= 14) {   // the railway carries on across the bay on a low trestle
      box(S, v3(RAIL_X, -1.0f, z), 9.4f, 2.1f, 1.3f, 0, {hex(0x77756f), 0.9f});
      for (float sx : {-5.5f, 5.5f}) box(S, v3(RAIL_X + sx, -0.35f, z - 7), 0.35f, 0.85f, 14.f, 0, {hex(0x4a4d52), 0.6f, MAT_METAL});
    }
  }
  // canal and river: water, stone walls, paved banks
  auto channel = [&](float c0, float c1, float zn, float mouth) {
    quad(S, v3(c0, wy, zn), v3(c1, wy, zn), v3(c1, wy, zB), v3(c0, wy, zB), UP, water);
    for (float z = zn; z < zB; z += 40) {   // walls in pieces so the light grid shades them evenly
      float z2 = std::min(zB, z + 40);
      quad(S, v3(c0, wy, z), v3(c0, wy, z2), v3(c0, 0.02f, z2), v3(c0, 0.02f, z), v3(1, 0, 0), {hex(0x55534e), 0.9f});
      quad(S, v3(c1, wy, z2), v3(c1, wy, z), v3(c1, 0.02f, z), v3(c1, 0.02f, z2), v3(-1, 0, 0), {hex(0x55534e), 0.9f});
      if (z > mouth + 2 && z < S.z1 + 40) {
        quad(S, v3(c0 - 3.4f, 0.03f, z), v3(c0, 0.03f, z), v3(c0, 0.03f, z2), v3(c0 - 3.4f, 0.03f, z2), UP, stone);
        quad(S, v3(c1, 0.03f, z), v3(c1 + 3.4f, 0.03f, z), v3(c1 + 3.4f, 0.03f, z2), v3(c1, 0.03f, z2), UP, stone);
      }
    }
    for (float z = S.z0; z < S.z1; z += 1) for (float x = c0 - 4.5f; x <= c1 + 4.5f; x += 0.7f) grid.set(x, z, PARK);
  };
  channel(cx0, cx1, zCN, wallZ(CANAL_X));
  channel(RIVER_X - RIVER_W / 2, RIVER_X + RIVER_W / 2, wallZ(RIVER_X) - 34, wallZ(RIVER_X));
  for (float z = S.z0; z < S.z1; z += 1) for (float x = RAIL_X - 8.5f; x <= RAIL_X + 8.5f; x += 0.7f) grid.set(x, z, PARK);

  struct GuardPipe { V3 m, post; float yaw, len; bool hasPost; };
  std::vector<GuardPipe> guardPipes;
  // ---------- roads ----------
  auto off = [&S](const Sample &s, float o, float y) { float x = s.x + s.tz * o, z = s.z - s.tx * o; float h = S.hillAt(x, z); return v3(x, y + bridgeY(x) * (h > 2 ? 0.f : 1 - h * 0.5f) + h, z); };   // (hill height is taken at the point itself: a mountain road banks into its bends)  // left of travel = +o
  for (auto &e : edges) {
    const RoadClass &C = rc(e.cls);
    float hw = C.w / 2;
    for (size_t i = 0; i + 1 < e.pts.size(); i++) {
      if (e.hr >= 0) break;   // (a mountain road has no pavements: hill.inc lays its tarmac, gutters and lines)
      const Sample &a = e.pts[i], &b = e.pts[i + 1];
      quadUV(S, off(a, -hw, 0.02f), off(a, hw, 0.02f), off(b, hw, 0.02f), off(b, -hw, 0.02f), UP, asphalt, {-hw, hw, hw, hw, 1});   // uv = metres from the centre line, half width (wheel tracks, gutters)
      for (float sg : {1.f, -1.f}) {
        quad(S, off(a, sg * (hw + 0.25f), 0.16f), off(a, sg * (hw + C.walk), 0.16f), off(b, sg * (hw + C.walk), 0.16f), off(b, sg * (hw + 0.25f), 0.16f), UP, walkAt(a.x, a.z, e.cls));
        if (i >= 3 && i + 4 < e.pts.size() && bridgeY(a.x) < 0.01f && bridgeY(b.x) < 0.01f)   // forecourt strip: no bare gap in front of the shops
          quad(S, off(a, sg * (hw + C.walk), 0.157f), off(a, sg * (hw + C.walk + 1.5f), 0.157f), off(b, sg * (hw + C.walk + 1.5f), 0.157f), off(b, sg * (hw + C.walk), 0.157f), UP, {hex(0x6c6963), 0.9f, MAT_WALK});
        quad(S, off(a, sg * hw, 0.17f), off(a, sg * (hw + 0.25f), 0.17f), off(b, sg * (hw + 0.25f), 0.17f), off(b, sg * hw, 0.17f), UP, curb);
        if (e.cls != C_ALLEY) {   // yellow tactile paving down the middle of the pavement
          float t0 = sg * (hw + C.walk * 0.5f - 0.15f), t1 = sg * (hw + C.walk * 0.5f + 0.15f);
          quad(S, off(a, t0, 0.166f), off(a, t1, 0.166f), off(b, t1, 0.166f), off(b, t0, 0.166f), UP, {hex(0xd8a818), 0.7f, MAT_PAINT});
        }
        if (e.cls == C_AVENUE && i > 6 && i + 8 < e.pts.size() && bridgeY(a.x) < 0.01f && bridgeY(b.x) < 0.01f && (i / 14) % 4 != 3) {   // white guard pipes, with gaps
          // (put up later, once the plots are known: a petrol station or a car park needs its stretch of kerb left open)
          V3 m = (off(a, sg * (hw + 0.42f), 0.16f) + off(b, sg * (hw + 0.42f), 0.16f)) * 0.5f;
          guardPipes.push_back({m, off(a, sg * (hw + 0.42f), 0.16f), atan2f(a.tx, a.tz), hypotf(b.x - a.x, b.z - a.z) + 0.04f, i % 2 == 0});
        }
        V3 n = v3(-a.tz * sg, 0, a.tx * sg);  // curb face looks at the road
        quad(S, off(a, sg * hw, 0.0f), off(b, sg * hw, 0.0f), off(b, sg * hw, 0.17f), off(a, sg * hw, 0.17f), n, curb);
      }
      if (e.cls != C_ALLEY) {
        for (float sg : {1.f, -1.f}) quad(S, off(a, sg * (hw - 0.55f), 0.03f), off(a, sg * (hw - 0.4f), 0.03f), off(b, sg * (hw - 0.4f), 0.03f), off(b, sg * (hw - 0.55f), 0.03f), UP, white);
        bool dash = (i % 10) < 5;
        if (e.cls == C_AVENUE) {
          quad(S, off(a, -0.1f, 0.03f), off(a, 0.1f, 0.03f), off(b, 0.1f, 0.03f), off(b, -0.1f, 0.03f), UP, orange);
          if (dash) for (float sg : {1.f, -1.f}) quad(S, off(a, sg * hw * 0.5f - 0.07f, 0.03f), off(a, sg * hw * 0.5f + 0.07f, 0.03f), off(b, sg * hw * 0.5f + 0.07f, 0.03f), off(b, sg * hw * 0.5f - 0.07f, 0.03f), UP, white);
        } else if (dash) quad(S, off(a, -0.08f, 0.03f), off(a, 0.08f, 0.03f), off(b, 0.08f, 0.03f), off(b, -0.08f, 0.03f), UP, white);
        if (i % 9 == 4) {   // reflective road studs: amber down the middle, white at the edges. Dull until a headlight finds them (the shader sends the light back the way it came)
          const Surf studW{hex(0xf4f6ff), 0.25f, MAT_PAINT, {0, 0, 0}, 0, 2, 0}, studA{hex(0xffb028), 0.25f, MAT_PAINT, {0, 0, 0}, 0, 2, 0};
          float sy = atan2f(a.tx, a.tz);
          box(S, off(a, 0, 0.05f), 0.17f, 0.03f, 0.15f, sy, e.cls == C_AVENUE ? studA : studW);
          for (float sg : {1.f, -1.f}) box(S, off(a, sg * (hw - 0.47f), 0.05f), 0.16f, 0.03f, 0.15f, sy, studW);
          if (e.cls == C_AVENUE) for (float sg : {1.f, -1.f}) box(S, off(a, sg * hw * 0.5f, 0.05f), 0.16f, 0.03f, 0.15f, sy, studW);
        }
      }
    }
    // zebra crossings at both ends
    if (e.cls != C_ALLEY && e.pts.size() > 12) {
      for (size_t k : {size_t(2), e.pts.size() - 3}) {
        const Sample &s = e.pts[k];
        float yaw = atan2f(s.tx, s.tz);
        for (float o = -hw + 0.8f; o <= hw - 0.8f; o += 0.9f) box(S, off(s, o, 0.035f), 0.45f, 0.01f, 2.8f, yaw, white);
      }
      // stop lines across the lane arriving at each junction
      for (int end = 0; end < 2; end++) {
        const Sample &s = e.pts[end ? e.pts.size() - 7 : 6];
        float mid = (end ? 1.f : -1.f) * (hw + 0.15f) / 2;
        box(S, off(s, mid, 0.035f), hw - 0.75f, 0.01f, 0.4f, atan2f(s.tx, s.tz), white);
      }
    }
    // humped bridge over the canal: side skirts, deck underside, vermilion railings
    const Surf deck{hex(0x4a4844), 0.9f}, rail{hex(0xb8301c), 0.5f};
    float oo = hw + C.walk;
    for (size_t i = 0; i + 1 < e.pts.size(); i++) {
      const Sample &a = e.pts[i], &b = e.pts[i + 1];
      if (bridgeY(a.x) < 0.01f && bridgeY(b.x) < 0.01f) continue;
      if (S.hillAt(a.x, a.z) > 0.5f) continue;   // on the hill there is no bridge to hang a skirt from
      float wd = std::min(fabsf((a.x + b.x) / 2 - CANAL_X) - CANAL_W / 2, fabsf((a.x + b.x) / 2 - RIVER_X) - RIVER_W / 2);   // how far from open water
      bool overWater = wd < 0.6f;
      for (float sg : {1.f, -1.f}) {
        V3 A = off(a, sg * oo, 0.16f), B = off(b, sg * oo, 0.16f), n = v3(a.tz * sg, 0, -a.tx * sg);
        V3 A0 = overWater ? A - v3(0, 0.75f, 0) : v3(A.x, 0, A.z), B0 = overWater ? B - v3(0, 0.75f, 0) : v3(B.x, 0, B.z);
        quad(S, A0, B0, B, A, n, deck);
        if (wd < 5) {
          V3 m = (off(a, sg * (oo - 0.15f), 0.16f) + off(b, sg * (oo - 0.15f), 0.16f)) * 0.5f;
          float yaw = atan2f(a.tx, a.tz), len = hypotf(b.x - a.x, b.z - a.z) + 0.06f;
          box(S, m + v3(0, 1.0f, 0), 0.12f, 0.1f, len, yaw, rail);
          box(S, m + v3(0, 0.55f, 0), 0.06f, 0.06f, len, yaw, rail);
          if (i % 2 == 0) box(S, off(a, sg * (oo - 0.15f), 0.16f) + v3(0, 0.56f, 0), 0.14f, 1.12f, 0.14f, yaw, rail);
        }
      }
      if (overWater) {
        V3 p0 = off(a, -oo, -0.59f), p1 = off(a, oo, -0.59f), p2 = off(b, oo, -0.59f), p3 = off(b, -oo, -0.59f);
        quad(S, p0, p1, p2, p3, v3(0, -1, 0), deck);
      }
      if (fabsf(a.x - CANAL_X) < 0.51f) S.canalCross.push_back(simd_make_float2(a.z, oo + 1.5f));
      if ((a.x - RAIL_X) * (b.x - RAIL_X) <= 0 && a.x != b.x) {   // level crossing
        float t = (RAIL_X - a.x) / (b.x - a.x), zc = a.z + (b.z - a.z) * t, ux = a.tx, uz = a.tz;
        if (ux < 0) { ux = -ux; uz = -uz; }
        if (S.hillAt(RAIL_X, zc) > 0.5f) continue;   // up on the hill the railway is in its tunnel far below
        Crossing c{RAIL_X, zc, ux, uz, hw, C.walk, {}, hw + 0.55f, {}};
        int k = 0;
        for (float sgn : {-1.f, 1.f}) for (float ed : {-1.f, 1.f}) {
          float px = RAIL_X + ux * sgn * 7.4f - uz * ed * (hw + 0.75f), pz = zc + uz * sgn * 7.4f + ux * ed * (hw + 0.75f), py = bridgeY(px) + S.hillAt(px, pz) + 0.16f;
          V3 f = v3(ux * sgn, 0, uz * sgn), n = v3(-uz, 0, ux);
          xingPost(S, v3(px, py, pz), f, n);
          c.arm[k] = simd_make_float4(px - f.x * 0.22f, py + 1.02f, pz - f.z * 0.22f, atan2f(ux * ed, uz * ed));
          for (int l = 0; l < 2; l++) c.lamp[k * 2 + l] = v3(px, py + 2.45f, pz) + n * ((l ? 1.f : -1.f) * 0.28f) + f * 0.16f;
          k++;
        }
        S.crossings.push_back(c);
      }
    }
    for (auto &p : e.pts) grid.disc(p.x, p.z, hw + C.walk + (bridgeY(p.x) > 0.01f ? 7.f : 0.5f), ROAD);
  }

  // ---------- junctions ----------
  struct Corner { V3 p, out; int edge; float ang; };
  for (size_t ni = 0; ni < nodes.size(); ni++) {
    Node &n = nodes[ni];
    if (n.edges.empty()) continue;
    grid.disc(n.x, n.z, n.r + 3, ROAD);
    // A junction on the hill is modelled flat, like any other, and then every vertex and light it produced is lifted to the
    // ground at its own position (the hill is level across each road there, so the pieces meet the roads exactly).
    const float hb = S.hillAt(n.x, n.z);
    const size_t jv0 = S.verts.size(), jl0 = S.lights.size();
    // on the hill the junction's tarmac is laid in small triangles, so that once lifted it follows the ground instead of cutting through it
    std::function<void(V3, V3, V3, int)> lay = [&](V3 A, V3 B, V3 Cc, int depth) {
      float ab = simd_distance(A, B), bc = simd_distance(B, Cc), ca = simd_distance(Cc, A), mx = std::max(ab, std::max(bc, ca));
      if (hb <= 0.05f || mx < 3.f || depth > 6) { tri(S, A, B, Cc, UP, asphalt); tri(S, A, Cc, B, UP, asphalt); return; }
      if (mx == ab) { V3 m = (A + B) * 0.5f; lay(A, m, Cc, depth + 1); lay(m, B, Cc, depth + 1); }
      else if (mx == bc) { V3 m = (B + Cc) * 0.5f; lay(A, B, m, depth + 1); lay(A, m, Cc, depth + 1); }
      else { V3 m = (Cc + A) * 0.5f; lay(A, B, m, depth + 1); lay(m, B, Cc, depth + 1); }
    };
    std::vector<Corner> cs;
    for (int ei : n.edges) {
      Edge &e = edges[ei];
      if (e.pts.empty()) continue;
      const Sample &s = e.a == int(ni) ? e.pts.front() : e.pts.back();
      const RoadClass &C = rc(e.cls);
      for (float sg : {1.f, -1.f}) {
        V3 p = off(s, sg * C.w / 2, 0.02f);
        if (hb > 0.05f) p.y = 0.02f;
        V3 out = v3(s.tz * sg * C.walk, 0, -s.tx * sg * C.walk);
        cs.push_back({p, out, ei, atan2f(p.z - n.z, p.x - n.x)});
      }
    }
    std::sort(cs.begin(), cs.end(), [](const Corner &a, const Corner &b) { return a.ang < b.ang; });
    V3 c = v3(n.x, 0.02f, n.z);
    for (size_t i = 0; i < cs.size(); i++) {
      const Corner &a = cs[i], &b = cs[(i + 1) % cs.size()];
      if (hb > 0.05f) lay(c, b.p, a.p, 0); else tri(S, c, b.p, a.p, UP, asphalt);
      if (a.edge == b.edge) continue;
      // raised sidewalk corner between two neighbouring roads
      // the corner always faces outward through the gap between the two roads (the bisector of the gap as seen from the centre)
      float gapA = b.ang - a.ang;
      if (gapA <= 0) gapA += 2 * float(M_PI);
      float am = a.ang + gapA / 2;
      V3 mid = (a.p + b.p) * 0.5f, dir = v3(cosf(am), 0, sinf(am));
      float reach = std::max(simd_length(a.out), simd_length(b.out)) * 1.6f;
      if (gapA > 1.02f * float(M_PI)) {
        // a bend: the outside of the corner is an elbow, not a straight cut. Asphalt out to the elbow, pavement and kerb round it.
        float hw = std::max(simd_length(a.p - v3(n.x, 0.02f, n.z)), simd_length(b.p - v3(n.x, 0.02f, n.z)));
        float half = (2 * float(M_PI) - gapA) / 2, ext = std::min(std::min(hw * 0.9f, 0.5f * hw / std::max(0.35f, sinf(std::max(0.2f, half)))), hb > 0.05f ? 5.f : 1e9f);   // (a hairpin's outside edge stays tight)
        V3 X = v3(n.x, 0.02f, n.z) + dir * ext, Xo = X + dir * (reach * 0.72f);
        if (hb > 0.05f) { lay(c, X, a.p, 0); lay(c, b.p, X, 0); } else { tri(S, c, X, a.p, UP, asphalt); tri(S, c, a.p, X, UP, asphalt); tri(S, c, b.p, X, UP, asphalt); tri(S, c, X, b.p, UP, asphalt); }
        auto up = [](V3 q) { q.y = 0.16f; return q; };
        {   // bends had no light at all: a lamp on the outside of the corner, leaning over the road
          V3 lp = X + dir * 1.1f;
          box(S, v3(lp.x, 3.1f, lp.z), 0.16f, 6.2f, 0.16f, 0, {hex(0x50545a), 0.5f, MAT_METAL});
          V3 hp = lp - dir * 1.3f;
          box(S, v3((lp.x + hp.x) / 2, 6.15f, (lp.z + hp.z) / 2), 0.1f, 0.1f, 1.5f, atan2f(dir.x, dir.z), {hex(0x50545a), 0.5f, MAT_METAL});
          box(S, v3(hp.x, 6.05f, hp.z), 0.34f, 0.12f, 0.6f, atan2f(dir.x, dir.z), {hex(0x403020), 0.4f, MAT_PLAIN, hex(0xffc27a), 5.f});
          addLight(S, v3(hp.x, 5.8f, hp.z), 22.f, hex(0xffc27a), 190.f, true);
        }
        for (int k = 0; k < 2; k++) {
          const Corner &q = k ? b : a;
          { const Surf wj = walkAt(X.x, X.z, C_STREET); quad(S, up(q.p), up(q.p + q.out), up(Xo), up(X), UP, wj); quad(S, up(q.p), up(X), up(Xo), up(q.p + q.out), UP, wj); }
          { V3 qo = q.p + q.out; S.pads.push_back({q.p.x, q.p.z, qo.x, qo.z, Xo.x, Xo.z, X.x, X.z, X.x, X.z}); }
          V3 fn = -dir;
          quad(S, v3(q.p.x, 0, q.p.z), v3(X.x, 0, X.z), v3(X.x, 0.17f, X.z), v3(q.p.x, 0.17f, q.p.z), fn, curb);
          quad(S, v3(q.p.x, 0, q.p.z), v3(q.p.x, 0.17f, q.p.z), v3(X.x, 0.17f, X.z), v3(X.x, 0, X.z), fn, curb);
        }
        continue;
      }
      V3 pts[5] = {a.p, a.p + a.out, mid + dir * reach, b.p + b.out, b.p};
      V3 cc = v3(0, 0, 0);
      for (auto &p : pts) cc += p;
      cc /= 5.f;
      for (auto &p : pts) p.y = 0.16f;
      cc.y = 0.16f;
      { const Surf wj = walkAt(cc.x, cc.z, C_STREET); for (int k = 0; k < 5; k++) tri(S, cc, pts[(k + 1) % 5], pts[k], UP, wj); }
      S.pads.push_back({pts[0].x, pts[0].z, pts[1].x, pts[1].z, pts[2].x, pts[2].z, pts[3].x, pts[3].z, pts[4].x, pts[4].z});
      V3 fn = simd_normalize(v3(n.x - mid.x, 0, n.z - mid.z));
      quad(S, v3(a.p.x, 0, a.p.z), v3(b.p.x, 0, b.p.z), v3(b.p.x, 0.17f, b.p.z), v3(a.p.x, 0.17f, a.p.z), fn, curb);
    }
    // ---- a big junction is not left as bare tarmac: guide lines carry each road's centre line through it, and a lamp hangs over the middle ----
    if (n.r > 11.5f && int(ni) != S.scrambleNode) {
      struct End { V3 p; float ix, iz; bool avenue; };
      std::vector<End> ends;
      for (int ei : n.edges) {
        Edge &e = edges[ei];
        if (e.pts.size() < 4) continue;
        bool front = e.a == int(ni);
        const Sample &sm = front ? e.pts.front() : e.pts.back();
        ends.push_back({v3(sm.x, 0.035f, sm.z), front ? -sm.tx : sm.tx, front ? -sm.tz : sm.tz, e.cls == C_AVENUE});
      }
      auto dash = [&](V3 a, V3 b2, float w, const Surf &sf) {
        V3 d = b2 - a; float l = simd_length(d);
        if (l < 0.05f) return;
        V3 sd = v3(d.z, 0, -d.x) * (w / 2 / l);
        quad(S, a - sd, a + sd, b2 + sd, b2 - sd, UP, sf); quad(S, a - sd, b2 - sd, b2 + sd, a + sd, UP, sf);
      };
      for (size_t i = 0; i < ends.size(); i++) for (size_t j = i + 1; j < ends.size(); j++) {
        const End &A = ends[i], &B = ends[j];
        float gap = simd_distance(A.p, B.p), kk = std::max(2.f, gap * 0.45f), straight = -(A.ix * B.ix + A.iz * B.iz);
        if (straight < 0.2f && ends.size() > 3) continue;   // at a crossroads only the through routes and gentle turns are marked
        V3 c1 = A.p + v3(A.ix, 0, A.iz) * kk, c2 = B.p + v3(B.ix, 0, B.iz) * kk;
        const Surf &paint = straight > 0.8f && A.avenue && B.avenue ? orange : white;
        int steps = std::max(6, int(gap / 1.2f));
        V3 prev = A.p;
        for (int k = 1; k <= steps; k++) {
          float t = float(k) / steps, u = 1 - t;
          V3 q = A.p * (u * u * u) + c1 * (3 * u * u * t) + c2 * (3 * u * t * t) + B.p * (t * t * t);
          if (k % 3 != 0 && k > 1 && k < steps) dash(prev, q, straight > 0.8f ? 0.15f : 0.11f, paint);   // two on, one off
          prev = q;
        }
      }
      // lamp on span wires from the pavement corners
      std::vector<V3> posts;
      for (size_t i = 0; i < cs.size(); i++) {
        const Corner &a = cs[i], &b2 = cs[(i + 1) % cs.size()];
        if (a.edge == b2.edge) continue;
        float gapA = b2.ang - a.ang; if (gapA <= 0) gapA += 2 * float(M_PI);
        if (gapA > 1.02f * float(M_PI)) continue;
        float am = a.ang + gapA / 2;
        V3 mid = (a.p + b2.p) * 0.5f;
        posts.push_back(v3(mid.x + cosf(am) * 1.3f, 0.16f, mid.z + sinf(am) * 1.3f));
      }
      if (posts.size() >= 2) {
        bool ave = false; for (auto &e2 : ends) ave = ave || e2.avenue;
        Col lc = ave ? hex(0xdfe8ff) : hex(0xffa646);
        V3 lampP = v3(n.x, 7.4f, n.z);
        const Surf steel{hex(0x50545a), 0.5f, MAT_METAL}, wire{hex(0x0c0c0d), 0.6f};
        size_t stepP = posts.size() > 2 ? posts.size() / 2 : 1;
        for (size_t k = 0; k < posts.size() && k < 2 * stepP; k += stepP) {
          V3 pp = posts[k];
          box(S, pp + v3(0, 4.3f, 0), 0.2f, 8.6f, 0.2f, 0, steel);
          beam(S, pp + v3(0, 8.5f, 0), lampP + v3(0, 0.25f, 0), 0.05f, wire);
        }
        box(S, lampP, 0.7f, 0.22f, 0.7f, 0.6f, {hex(0x303030), 0.4f, MAT_PLAIN, lc, 6.f});
        box(S, lampP + v3(0, 0.2f, 0), 0.5f, 0.16f, 0.5f, 0.6f, steel);
        addLight(S, lampP - v3(0, 0.5f, 0), std::min(30.f, n.r + 9), lc, 330.f, true);
      }
    }
    if (hb > 0.05f) {
      for (size_t k = jv0; k < S.verts.size(); k++) S.verts[k].p[1] += S.hillAt(S.verts[k].p[0], S.verts[k].p[2]);
      for (size_t k = jl0; k < S.lights.size(); k++) S.lights[k].posRadius.y += S.hillAt(S.lights[k].posRadius.x, S.lights[k].posRadius.z);
    }
    S.junctions++;
  }
  S.roads = int(edges.size());

  // ---------- railway: ballast, sleepers, rails, overhead line, fences ----------
  {
    auto crossed = [&](float z, float pad) { for (auto &c : S.crossings) if (fabsf(z - c.z) < c.halfW + c.walk + pad) return true; return false; };
    const Surf ballast{hex(0x6a655c), 0.95f, MAT_GROUND}, sleeper{hex(0x57534d), 0.9f}, steel{hex(0x8a8d92), 0.3f, MAT_METAL}, mast{hex(0x5a5e62), 0.6f, MAT_METAL}, wireS{hex(0x0c0c0d), 0.5f}, fence{hex(0x5f6e66), 0.7f};
    float zA = S.z0 - 420, zB = S.z1 + 420;
    for (float z = zA; z < zB; z += 2) if (!crossed(z + 1, 1.0f))
      quad(S, v3(RAIL_X - 5.2f, 0.07f, z), v3(RAIL_X + 5.2f, 0.07f, z), v3(RAIL_X + 5.2f, 0.07f, z + 2), v3(RAIL_X - 5.2f, 0.07f, z + 2), UP, ballast);
    for (float z = S.z0 - 40; z < S.z1 + 40; z += 0.75f) if (!crossed(z, 0.3f))
      for (float tr : {-TRACK_OFF, TRACK_OFF}) box(S, v3(RAIL_X + tr, 0.12f, z), 2.3f, 0.12f, 0.22f, 0, sleeper);
    for (float z = zA; z < zB; z += 30) for (float tr : {-TRACK_OFF, TRACK_OFF}) {
      for (float g : {-0.535f, 0.535f}) box(S, v3(RAIL_X + tr + g, 0.2f, z + 15), 0.07f, 0.13f, 30.02f, 0, steel);
      box(S, v3(RAIL_X + tr, 5.5f, z + 15), 0.03f, 0.03f, 30.02f, 0, wireS);
      box(S, v3(RAIL_X + tr, 6.25f, z + 15), 0.025f, 0.025f, 30.02f, 0, wireS);
    }
    for (float z = S.z0 - 60; z < S.z1 + 60; z += 45) {
      if (crossed(z, 3)) continue;
      for (float sx : {-1.f, 1.f}) box(S, v3(RAIL_X + sx * 5.0f, 3.6f, z), 0.22f, 7.2f, 0.22f, 0, mast);
      box(S, v3(RAIL_X, 6.9f, z), 10.2f, 0.16f, 0.16f, 0, mast);
      for (float tr : {-TRACK_OFF, TRACK_OFF}) box(S, v3(RAIL_X + tr, 6.2f, z), 0.04f, 1.4f, 0.04f, 0, mast);
    }
    for (float z = S.z0 - 60; z < S.z1 + 60; z += 4) if (!crossed(z + 2, 2.4f) && fabsf(z + 2 + 335) > 77)   // (no fence along the platforms)
      for (float sx : {-1.f, 1.f}) { BrkScope bk(S, BK_FENCE, 0.f); box(S, v3(RAIL_X + sx * 5.8f, 0.7f, z + 2), 0.05f, 1.3f, 4.f, 0, fence); }
  }
  // ---------- scramble crossing: diagonal zebra bands across the big junction ----------
  if (S.scrambleNode >= 0) {
    const Node &n = nodes[S.scrambleNode];
    for (float ang : {float(M_PI) / 4, 3 * float(M_PI) / 4}) for (float t = -n.r * 0.78f; t <= n.r * 0.78f; t += 0.95f)
      box(S, v3(n.x + sinf(ang) * t, 0.035f, n.z + cosf(ang) * t), 4.2f, 0.01f, 0.5f, ang, white);
    // the square is lit like a stage: tall masts on the four corners
    for (int k = 0; k < 4; k++) {
      float a = float(M_PI) / 4 + k * float(M_PI) / 2;
      V3 b = v3(n.x + cosf(a) * (n.r + 4.5f), 0.16f, n.z + sinf(a) * (n.r + 4.5f)), in = v3(-cosf(a), 0, -sinf(a));
      box(S, b + v3(0, 5.5f, 0), 0.22f, 11.f, 0.22f, 0, {hex(0x50545a), 0.5f, MAT_METAL});
      box(S, b + v3(0, 11.f, 0) + in * 0.5f, 1.2f, 0.2f, 1.2f, a, {hex(0x202020), 0.4f, MAT_PLAIN, hex(0xeaf2ff), 7.f});
      addLight(S, b + v3(0, 10.4f, 0) + in * 3.f, 30.f, hex(0xe6eeff), 520.f, true);
    }
  }

  // ---------- elevated expressway: runs clear across the town on piers, over streets, canal and railway alike ----------
  const float EXZ = 1e6f, EXY = 12.4f;   // (the old straight flyover is gone: the expressway is now the loop round the centre)
  if (false) {
    float ex0 = S.x0 + 30, ex1 = S.x1 - 30;
    const Surf concrete{hex(0x77756f), 0.85f, MAT_WALK}, pier{hex(0x8a8882), 0.8f}, barrier{hex(0x9a988f), 0.7f}, metal{hex(0x50545a), 0.5f, MAT_METAL};
    for (float x = ex0; x < ex1; x += 20) {
      box(S, v3(x + 10, EXY, EXZ), 20.05f, 1.4f, 11.f, 0, concrete, 0, true);
      for (float sz : {-1.f, 1.f}) box(S, v3(x + 10, EXY + 1.25f, EXZ + sz * 5.4f), 20.05f, 1.1f, 0.22f, 0, barrier);
    }
    int k = 0;
    for (float x = ex0 + 6; x < ex1; x += 30, k++) {
      float px = 1e9f;
      for (float o : {0.f, 7.f, -7.f, 13.f, -13.f}) if (grid.rect(x + o, EXZ, 3.4f, 3.4f, 0, 0.6f, false)) { px = x + o; break; }
      if (px < 1e8f && fabsf(px - CANAL_X) > CANAL_W / 2 + 3) {
        grid.rect(px, EXZ, 3.4f, 3.4f, 0, 0.3f, true);
        box(S, v3(px, (EXY - 1.9f) / 2, EXZ), 1.9f, EXY - 1.9f, 1.9f, 0, pier);
        box(S, v3(px, EXY - 1.3f, EXZ), 2.4f, 1.2f, 9.6f, 0, pier);
        addLight(S, v3(px + 3, EXY - 2.4f, EXZ), 15.f, hex(0xffb060), 55.f);
      }
      float lz = EXZ + (k % 2 ? 5.2f : -5.2f);   // sodium lamps along the carriageway
      box(S, v3(x, EXY + 3.6f, lz), 0.12f, 5.8f, 0.12f, 0, metal);
      box(S, v3(x, EXY + 6.4f, lz + (k % 2 ? -0.7f : 0.7f)), 0.3f, 0.12f, 1.5f, 0, {hex(0x403020), 0.4f, MAT_PLAIN, hex(0xffb060), 5.f});
    }
    S.expressZ = EXZ; S.expressX0 = ex0; S.expressX1 = ex1; S.expressY = EXY + 0.7f;
  }
  // ---------- a great torii straddling one of the streets ----------
  for (auto &e : edges) {
    if (e.cls != C_STREET || e.pts.size() < 60) continue;
    const Sample &s = e.pts[e.pts.size() * 3 / 10];
    if (fabsf(s.x - CANAL_X) < 45 || fabsf(s.x - RAIL_X) < 45 || fabsf(s.z - EXZ) < 25 || s.x < -150) continue;
    const RoadClass &C = rc(e.cls);
    const Surf red{hex(0xb8281c), 0.5f, MAT_PLAIN, hex(0xff3a1c), 0.5f}, black{hex(0x141414), 0.6f}, stone{hex(0x6d6a63), 0.9f};
    float half = C.w / 2 + 1.0f;
    V3 a = off(s, half, 0.16f), b = off(s, -half, 0.16f), across = simd_normalize(a - b), up = v3(0, 1, 0);
    for (V3 p : {a, b}) {
      float lean = p.x == a.x && p.z == a.z ? -0.25f : 0.25f;
      box(S, p + up * 0.3f, 1.3f, 0.6f, 1.3f, atan2f(s.tx, s.tz), stone);
      beam(S, p + up * 0.5f, p + up * 8.9f + across * lean, 0.75f, red);
      addLight(S, p + up * 1.2f + v3(s.tx, 0, s.tz) * 1.5f, 11.f, hex(0xff7a4a), 60.f);
    }
    beam(S, a + up * 7.2f + across * 0.9f, b + up * 7.2f - across * 0.9f, 0.5f, red);
    beam(S, a + up * 8.9f + across * 1.9f, b + up * 8.9f - across * 1.9f, 0.7f, red);
    beam(S, a + up * 9.55f + across * 2.5f, b + up * 9.55f - across * 2.5f, 0.6f, black);
    box(S, (a + b) * 0.5f + up * 8.05f, 0.9f, 1.3f, 0.2f, atan2f(across.x, across.z) + float(M_PI) / 2, {hex(0x1a1a1a), 0.5f, MAT_PLAIN, hex(0xffd070), 1.5f});
    if (getenv("NS_DEBUG")) fprintf(stderr, "torii at %.0f %.0f\n", s.x, s.z);
    break;
  }

  // ---------- kerbside parking on avenues and streets: two cars with one space left between them ----------
  {
    int nb = 0, pk = 0;
    for (size_t ei = 0; ei < edges.size() && nb < 14; ei++) {
      Edge &e = edges[ei];
      if (e.cls == C_ALLEY || e.pts.size() < 52 || (e.cls == C_STREET && ei % 3 != 0)) continue;
      for (int which = 0; which < (e.cls == C_AVENUE ? 2 : 1) && nb < 14; which++) {
        size_t i = which ? e.pts.size() * 68 / 100 : e.pts.size() * 32 / 100;
        float side = (nb % 2) ? 1.f : -1.f;
        bool ok = true;
        for (size_t j = i - 14; j <= i + 14; j++) if (bridgeY(e.pts[j].x) > 0.01f || fabsf(e.pts[j].x - RAIL_X) < 24 || fabsf(e.pts[j].z - EXZ) < 9) ok = false;
        const Sample &sm = e.pts[i];
        if (!ok || hypotf(sm.x - nodes[S.scrambleNode].x, sm.z - nodes[S.scrambleNode].z) < 50) continue;
        const float lat = rc(e.cls).w / 2 - 1.0f;
        bool blocked = false;
        for (auto &c : S.clearZones) if (hypotf(sm.x - c.x, sm.z - c.y) < c.z + 12) blocked = true;
        if (blocked) continue;
        float nx = sm.tz * side, nz = -sm.tx * side, yaw = atan2f(sm.tx, sm.tz);
        V3 c = v3(sm.x + nx * lat, 0, sm.z + nz * lat);
        S.bays.push_back({c.x, c.z, sm.tx, sm.tz, nx, nz, lat});
        for (float a : {-5.7f, 5.7f}) { S.parking.push_back(simd_make_float4(c.x + sm.tx * a, c.z + sm.tz * a, yaw + (side > 0 ? float(M_PI) : 0.f), float(pk % 4))); pk++; }
        // bay markings: a line on the traffic side and ticks between the three spaces
        V3 in = v3(c.x - nx * 1.05f, 0.03f, c.z - nz * 1.05f);
        box(S, in, 0.12f, 0.012f, 17.4f, yaw, white);
        for (float a : {-8.7f, -2.9f, 2.9f, 8.7f}) box(S, v3(c.x + sm.tx * a - nx * 0.1f, 0.03f, c.z + sm.tz * a - nz * 0.1f), 1.9f, 0.012f, 0.12f, yaw, white);
        if (getenv("NS_DEBUG")) fprintf(stderr, "bay at %.0f %.0f\n", c.x, c.z);
        nb++;
      }
    }
  }

  // ---------- the tower gets a whole block to itself, next to the big crossing if it can ----------
  float tq[4][2]; bool hasTower = false;
  auto inTowerBlock = [&](float x, float z) {
    if (!hasTower) return false;
    int pos = 0, neg = 0;
    for (int k = 0; k < 4; k++) { float ax = tq[k][0], az = tq[k][1], bx = tq[(k + 1) % 4][0], bz = tq[(k + 1) % 4][1], cr = (bx - ax) * (z - az) - (bz - az) * (x - ax); (cr >= 0 ? pos : neg)++; }
    return pos == 0 || neg == 0;
  };
  {
    auto has = [&](int a, int b) { for (size_t i = 0; i < edges.size(); i++) if ((edges[i].a == a && edges[i].b == b) || (edges[i].a == b && edges[i].b == a)) return int(i); return -1; };
    const int PREF[][2] = {{1, 5}, {2, 5}, {1, 6}, {0, 5}, {2, 6}, {0, 6}, {3, 5}, {3, 6}};   // tower park: the south-west of the old town
    for (auto &b : PREF) {
      int c = b[0], r = b[1], n00 = cid(c, r), n10 = cid(c + 1, r), n01 = cid(c, r + 1), n11 = cid(c + 1, r + 1);
      int e0 = has(n00, n10), e1 = has(n01, n11), e2 = has(n00, n01), e3 = has(n10, n11);
      if (e0 < 0 || e1 < 0 || e2 < 0 || e3 < 0 || has(n00, n11) >= 0 || has(n10, n01) >= 0) continue;
      float cx = (nodes[n00].x + nodes[n10].x + nodes[n01].x + nodes[n11].x) / 4, cz = (nodes[n00].z + nodes[n10].z + nodes[n01].z + nodes[n11].z) / 4;
      if (fabsf(cx - CANAL_X) < 50 || fabsf(cx - RAIL_X) < 50) continue;
      float size = 0;
      for (float sz = 62; sz >= 36; sz -= 2) if (grid.rect(cx, cz, sz, sz, 0, 1.0f, false)) { size = sz; break; }
      if (size == 0) continue;
      grid.rect(cx, cz, size, size, 0, 1.0f, true);
      tower(S, v3(cx, 0, cz), size);
      S.tower = v3(cx, 0, cz);
      S.towerEdges = {e0, e1, e2, e3};
      const int Q[4] = {n00, n10, n11, n01};
      for (int k = 0; k < 4; k++) { tq[k][0] = nodes[Q[k]].x; tq[k][1] = nodes[Q[k]].z; }
      hasTower = true;
      {   // open paved plaza across the block, so the tower is seen from every road round it
        V3 q[4];
        for (int k = 0; k < 4; k++) q[k] = v3(cx + (tq[k][0] - cx) * 0.7f, 0.035f, cz + (tq[k][1] - cz) * 0.7f);
        const Surf paving{hex(0x8a867e), 0.9f, MAT_WALK};
        quad(S, q[0], q[1], q[2], q[3], UP, paving); quad(S, q[0], q[3], q[2], q[1], UP, paving);
      }
      if (getenv("NS_DEBUG")) fprintf(stderr, "tower at %.0f %.0f on a %.0f m plot (block %d,%d)\n", cx, cz, size, c, r);
      break;
    }
  }

  // ---------- landmarks: the things each district is known by ----------
  {
    RNG RL(31337);
    const Surf steelW{hex(0xd8d6ce), 0.5f, MAT_METAL}, steelR{hex(0xc23a2a), 0.5f, MAT_METAL}, conc{hex(0x77756f), 0.9f, MAT_WALK}, dark{hex(0x1c1d20), 0.6f};
    auto beacon = [&](V3 p) { box(S, p, 0.5f, 0.5f, 0.5f, 0, {hex(0x401010), 0.4f, MAT_PLAIN, hex(0xff2a1a), 6.f}); };
    // -- the port: four gantry cranes on the quay, container stacks in the yards, storage tanks
    for (float cx : {-1050.f, -930.f, -810.f, -700.f}) {
      for (float lz : {-642.f, -664.f}) for (float lx : {-9.f, 9.f}) { box(S, v3(cx + lx, 16, lz), 1.5f, 32, 1.5f, 0, steelR); grid.rect(cx + lx, lz, 2.4f, 2.4f, 0, 0, true); }
      for (float lz : {-642.f, -664.f}) box(S, v3(cx, 31, lz), 20, 1.6f, 1.6f, 0, steelR);
      for (float lx : {-9.f, 9.f}) box(S, v3(cx + lx, 31, -653), 1.4f, 1.4f, 22, 0, steelR);
      box(S, v3(cx, 34, -676), 2.2f, 2.6f, 74, 0, steelW);                       // the boom, reaching out over the road and the water
      box(S, v3(cx, 40, -653), 7, 5, 9, 0, steelW);                              // machinery house
      beam(S, v3(cx, 52, -653), v3(cx, 35, -710), 0.3f, steelR); beam(S, v3(cx, 52, -653), v3(cx, 35, -642), 0.3f, steelR);
      box(S, v3(cx, 47, -653), 1.0f, 10, 1.0f, 0, steelR); beacon(v3(cx, 52.4f, -653)); beacon(v3(cx, 35.6f, -712));
      addLight(S, v3(cx, 30, -672), 46.f, hex(0xfff0d8), 520.f);
    }
    {
      static const uint32_t BOXC[] = {0xb5412e, 0x2c5f8a, 0x2f7a55, 0xc79a2e, 0x7a7d82, 0x8a3a52, 0x2a8a96};
      const float bx[3][2] = {{-1098, -982}, {-938, -822}, {-778, -662}};
      for (int b = 0; b < 3; b++) for (int half = 0; half < 2; half++) {
        if (b == 0 && half == 1) continue;   // (the tanks stand here)
        float z0 = half ? -523 : -625, z1 = half ? -424 : -568;
        for (float z = z0; z <= z1; z += 7.2f) for (float x = bx[b][0] + 7; x <= bx[b][1] - 7; x += 13.6f) {
          if (RL.chance(0.3f) || !grid.rect(x, z, 12.6f, 3.0f, 0, 0.2f, false)) continue;
          grid.rect(x, z, 12.6f, 3.0f, 0, 0.2f, true);
          int n = RL.irange(1, 3);
          for (int k = 0; k < n; k++) box(S, v3(x, 1.45f + k * 2.9f, z), 12.2f, 2.9f, 2.6f, 0, {hex(RL.pick(BOXC)), 0.7f, MAT_METAL});
        }
      }
      for (float tx : {-1076.f, -1004.f}) for (float tz : {-502.f, -444.f}) {   // storage tanks
        for (int k = 0; k < 3; k++) box(S, v3(tx, 8.5f, tz), 25.f, 17, 14.4f, k * 1.0472f, {hex(0xdcdad2), 0.6f});
        box(S, v3(tx, 17.4f, tz), 5, 0.8f, 5, 0, steelW); beacon(v3(tx, 18.2f, tz));
        grid.rect(tx, tz, 26, 26, 0, 0.5f, true);
      }
    }
    // -- central station: two halls joined by a concourse over the tracks, platforms beneath
    {
      const float sz = -335;
      const Surf glass{hex(0x20303c), 0.2f, MAT_PLAIN, hex(0xcfe6ff), 1.3f}, wall{hex(0x8f8d86), 0.8f, MAT_FACADE};
      for (float hx : {-8.f, 80.f}) { box(S, v3(hx, 7, sz), 34, 14, 30, 0, wall); box(S, v3(hx, 4.2f, sz + (hx < 36 ? 0 : 0)), 34.3f, 6.5f, 22, 0, glass); grid.rect(hx, sz, 34, 30, 0, 0.5f, true); }
      box(S, v3(RAIL_X, 11, sz), 122, 6, 24, 0, wall); box(S, v3(RAIL_X, 11, sz), 122.3f, 3.0f, 20, 0, glass);
      box(S, v3(RAIL_X, 15.2f, sz - 12.2f), 16, 1.5f, 0.3f, 0, {hex(0x101418), 0.5f, MAT_PLAIN, hex(0x49ffb0), 1.1f});     // the name board
      box(S, v3(RAIL_X, 15.2f, sz + 12.2f), 16, 1.5f, 0.3f, 0, {hex(0x101418), 0.5f, MAT_PLAIN, hex(0x49ffb0), 1.1f});
      for (float px : {RAIL_X - 7.4f, RAIL_X + 7.4f}) {
        box(S, v3(px, 0.55f, sz), 2.8f, 1.1f, 150, 0, conc);                                                   // platform
        box(S, v3(px, 4.7f, sz), 4.2f, 0.25f, 150, 0, dark);                                                   // canopy
        for (float z = sz - 70; z <= sz + 70; z += 14) { box(S, v3(px, 2.9f, z), 0.2f, 3.6f, 0.2f, 0, steelW); }
        for (float z = sz - 60; z <= sz + 60; z += 40) addLight(S, v3(px, 4.2f, z), 16.f, hex(0xdff0ff), 90.f);
      }
      addLight(S, v3(-34, 6, sz), 30.f, hex(0xcfe6ff), 260.f); addLight(S, v3(106, 6, sz), 30.f, hex(0xcfe6ff), 260.f);
    }
    // -- the parking area off the expressway: where the cars meet, and where a drive begins
    {
      const float mx = 350, mz = -613;
      const Surf lot{hex(0x4c4d52), 0.75f, MAT_ASPHALT}, paint{hex(0xe4e2da), 0.6f, MAT_PAINT};
      quad(S, v3(mx - 48, 0.17f, mz - 19), v3(mx + 48, 0.17f, mz - 19), v3(mx + 48, 0.17f, mz + 19), v3(mx - 48, 0.17f, mz + 19), UP, lot);
      quad(S, v3(mx - 48, 0.17f, mz - 19), v3(mx - 48, 0.17f, mz + 19), v3(mx + 48, 0.17f, mz + 19), v3(mx + 48, 0.17f, mz - 19), UP, lot);
      for (float x = mx - 45; x <= mx + 45; x += 3.0f) box(S, v3(x, 0.185f, mz - 15.5f), 0.12f, 0.01f, 6, 0, paint);
      int pk = 0;
      for (float x = mx - 43.5f; x <= mx + 43; x += 6.0f) if (RL.chance(0.55f)) S.parking.push_back(simd_make_float4(x, mz - 15.5f, RL.chance(0.5f) ? 0.f : float(M_PI), float(pk++ % 4)));
      for (float x : {mx - 40, mx - 13, mx + 13, mx + 40}) { box(S, v3(x, 5, mz - 19.5f), 0.22f, 10, 0.22f, 0, steelW); box(S, v3(x, 10, mz - 18.6f), 0.5f, 0.2f, 2.0f, 0, {hex(0x404040), 0.4f, MAT_PLAIN, hex(0xdfe8ff), 6.f}); addLight(S, v3(x, 9.4f, mz - 17.5f), 30.f, hex(0xdfe8ff), 330.f, true); S.posts.push_back(v3(x, mz - 19.5f, 0.12f)); }
      box(S, v3(mx - 52, 4.5f, mz), 1.2f, 9, 1.2f, 0, dark); box(S, v3(mx - 52, 8, mz), 0.4f, 3.4f, 5.2f, 0, {hex(0x0a2a6a), 0.5f, MAT_PLAIN, hex(0x4f8cff), 3.0f});   // the blue "P" pylon
      for (float x = mx - 52; x <= mx + 52; x += 1) for (float z = mz - 21; z <= mz + 21; z += 1) if (grid.get(x, z) == FREE) grid.set(x, z, PARK);
      S.meet = v3(mx, 0, mz);
    }
    // -- the big wheel on the bay
    {
      const float wx = -330, wz = -655, wy2 = 37, RW = 31;
      static const uint32_t WC[] = {0x3fe7ff, 0xff4f8b, 0x49ffb0, 0x4f8cff, 0xffd24a, 0xb98cff};
      for (float sx : {-1.f, 1.f}) for (float sz2 : {-1.f, 1.f}) beam(S, v3(wx + sx * 13, 0, wz + sz2 * 5), v3(wx, wy2, wz + sz2 * 1.6f), 0.7f, steelW);
      box(S, v3(wx, wy2, wz), 1.6f, 1.6f, 4.4f, 0, steelW);
      for (int k = 0; k < 24; k++) {
        float a0 = k * 0.2618f, a1 = (k + 1) * 0.2618f;
        V3 p0 = v3(wx + cosf(a0) * RW, wy2 + sinf(a0) * RW, wz), p1 = v3(wx + cosf(a1) * RW, wy2 + sinf(a1) * RW, wz);
        const Surf lit{hex(0x202020), 0.4f, MAT_PLAIN, hex(WC[k % 6]), 3.4f};
        for (float o : {-1.3f, 1.3f}) beam(S, p0 + v3(0, 0, o), p1 + v3(0, 0, o), 0.34f, lit);
        if (k % 2 == 0) { beam(S, v3(wx, wy2, wz), p0, 0.22f, lit); box(S, p0 - v3(0, 1.9f, 0), 2.2f, 2.4f, 2.2f, 0, {hex(WC[(k / 2) % 6]), 0.5f, MAT_PLAIN, hex(WC[(k / 2) % 6]), 1.2f}); }
      }
      for (int k = 0; k < 4; k++) addLight(S, v3(wx + (k % 2 ? 18.f : -18.f), 8 + (k / 2) * 30.f, wz + 10), 34.f, hex(WC[k]), 200.f);
      grid.rect(wx, wz, 32, 14, 0, 0.5f, true);
    }
    // -- the river bridge: twin pylons and cable stays on the expressway spur
    for (float pxs : {-21.f, 21.f}) {
      for (float pzs : {-12.5f, 12.5f}) { box(S, v3(RIVER_X + pxs, 19, -335 + pzs), 1.8f, 38, 1.8f, 0, steelW); S.posts.push_back(v3(RIVER_X + pxs, -335 + pzs, 0.35f)); beacon(v3(RIVER_X + pxs, 38.4f, -335 + pzs)); for (int k = 1; k <= 4; k++) for (float dir : {-1.f, 1.f}) beam(S, v3(RIVER_X + pxs, 37 - k * 3.f, -335 + pzs), v3(RIVER_X + pxs + dir * k * 15.f, 2.2f, -335 + pzs * 0.95f), 0.12f, steelW); }
      box(S, v3(RIVER_X + pxs, 36, -335), 1.4f, 1.6f, 25, 0, steelW);
      addLight(S, v3(RIVER_X + pxs, 14, -335), 40.f, hex(0xcfe2ff), 300.f);
    }
    // -- the summit lookout: a terrace beside the road with a rail, lamps and a beacon mast
    {
      float sx = -34, sz = 611, h0 = S.hillAt(-34, 640);   // on the downhill side: the whole city lies below it
      box(S, v3(sx, h0 - 7.0f, sz), 34, 14.6f, 22, 0, conc);
      for (float x = sx - 16.5f; x <= sx + 16.5f; x += 3.0f) box(S, v3(x, h0 + 0.85f, sz - 10.7f), 0.1f, 1.1f, 0.1f, 0, steelW);
      box(S, v3(sx, h0 + 1.35f, sz - 10.7f), 34, 0.08f, 0.08f, 0, steelW);
      box(S, v3(sx + 12, h0 + 9, sz + 4), 0.5f, 18, 0.5f, 0, steelR); beacon(v3(sx + 12, h0 + 18.3f, sz + 4));
      for (float x : {sx - 12, sx + 2}) { box(S, v3(x, h0 + 2.3f, sz - 8), 0.14f, 4, 0.14f, 0, dark); lantern(S, v3(x, h0 + 4.3f, sz - 8), hex(0xffd9a0), 0.4f, 70.f); }
      for (float x = sx - 18; x <= sx + 18; x += 1) for (float z = sz - 12; z <= sz + 12; z += 1) grid.set(x, z, BUILT);
    }
    // -- the ground itself, district by district, so nothing outside the centre is bare black earth
    {
      auto ground2 = [&](float x0, float z0, float x1, float z1, const Surf &g) {   // (in 60 m pieces, each with both faces)
        for (float x = x0; x < x1; x += 60) for (float z = z0; z < z1; z += 60) {
          float xb = std::min(x1, x + 60), zb = std::min(z1, z + 60);
          quad(S, v3(x, 0.012f, z), v3(x, 0.012f, zb), v3(xb, 0.012f, zb), v3(xb, 0.012f, z), UP, g);
          quad(S, v3(x, 0.012f, z), v3(xb, 0.012f, z), v3(xb, 0.012f, zb), v3(x, 0.012f, zb), UP, g);
        }
      };
      ground2(-1160, -676, CANAL_X - CANAL_W / 2 - 4, -372, {hex(0x9a9892), 0.9f, MAT_WALK});              // the port: one great concrete apron
      ground2(-1230, -352, CANAL_X - CANAL_W / 2 - 4, 236, {hex(0x4a5a42), 0.95f, MAT_GROUND});            // west side: gardens and verges
      ground2(RIVER_X + RIVER_W / 2 + 4, -660, 1240, 236, {hex(0x526640), 0.95f, MAT_GROUND});             // the farm flats: earth and grass
      // floodlight masts over the container yards
      for (float mx : {-1120.f, -960.f, -800.f, -640.f}) for (float mz : {-545.f, -400.f}) {
        float x = mx + 12, z = mz + 12;
        box(S, v3(x, 14, z), 0.5f, 28, 0.5f, 0, steelW); box(S, v3(x, 28.3f, z), 4.2f, 0.9f, 1.2f, 0.785f, {hex(0x303030), 0.4f, MAT_PLAIN, hex(0xe6f2ff), 7.f});
        addLight(S, v3(x, 26, z), 96.f, hex(0xe0f0ff), 5200.f, true);
        S.posts.push_back(v3(x, z, 0.25f));
      }
    }
    // -- rice paddies and vegetable plots between the farm roads
    {
      const Surf paddy{hex(0x24504a), 0.18f}, crop{hex(0x4e7a36), 0.92f, MAT_GROUND}, bund{hex(0x5a5444), 0.95f, MAT_GROUND};
      for (float z = -585; z < 140; z += 37) for (float x = RIVER_X + 110; x < 1165; x += 49) {
        if (!grid.rect(x, z, 45, 33, 0, 1.5f, false)) continue;
        if (RL.chance(0.13f)) {   // a row of greenhouses, lit from inside through the night
          for (float gx : {-14.f, 0.f, 14.f}) { box(S, v3(x + gx, 1.6f, z), 9, 3.2f, 28, 0, {hex(0x9fb8a8), 0.3f, MAT_PLAIN, hex(0xe6ffd0), 0.55f}); box(S, v3(x + gx, 3.5f, z), 6, 0.9f, 28, 0, {hex(0x9fb8a8), 0.3f, MAT_PLAIN, hex(0xe6ffd0), 0.4f}); }
          addLight(S, v3(x, 5, z + 18), 30.f, hex(0xdcffc8), 170.f);
          grid.rect(x, z, 40, 30, 0, 0.5f, true);
          continue;
        }
        const Surf &f = RL.chance(0.65f) ? paddy : crop;
        quad(S, v3(x - 22.5f, 0.02f, z - 16.5f), v3(x - 22.5f, 0.02f, z + 16.5f), v3(x + 22.5f, 0.02f, z + 16.5f), v3(x + 22.5f, 0.02f, z - 16.5f), UP, f);
        quad(S, v3(x - 22.5f, 0.02f, z - 16.5f), v3(x + 22.5f, 0.02f, z - 16.5f), v3(x + 22.5f, 0.02f, z + 16.5f), v3(x - 22.5f, 0.02f, z + 16.5f), UP, f);
        box(S, v3(x, 0.12f, z - 17.6f), 47, 0.24f, 0.9f, 0, bund); box(S, v3(x - 23.6f, 0.12f, z), 0.9f, 0.24f, 35, 0, bund);
        for (float xx = x - 23; xx <= x + 23; xx += 1) for (float zz = z - 17; zz <= z + 17; zz += 1) grid.set(xx, zz, PARK);
      }
    }
  }
  // ---------- reserved plots: one shrine park, three coin car parks ----------
  {
    int parked = 0, made = 0;
    Sample lotRoad{0, 0, 0, 0}; float lotN[2] = {0, 0}, lotO = 0; RoadClass lotC = STREET;
    auto place = [&](float w, float d, Cls cls, int startEdge, Local &out) {
      for (size_t k = 0; k < edges.size(); k++) {
        auto &e = edges[(k + size_t(startEdge)) % edges.size()];
        if (e.cls != cls || float(e.pts.size()) < w + 24) continue;
        const RoadClass &C = rc(e.cls);
        for (float side : {1.f, -1.f}) {
          const Sample &s = e.pts[e.pts.size() / 2];
          if (fabsf(s.x - CANAL_X) < 40) continue;
          { bool nearBay = false; for (auto &b : S.bays) if (hypotf(s.x - b.x, s.z - b.z) < 26) nearBay = true; if (nearBay) continue; }
          float lx = s.tz * side, lz = -s.tx * side, o = C.w / 2 + C.walk + 1.3f + d / 2;
          float cx = s.x + lx * o, cz = s.z + lz * o, rot = atan2f(-lx, -lz);
          if (!grid.rect(cx, cz, w, d, rot, 0.5f, false)) continue;
          grid.rect(cx, cz, w, d, rot, 0.5f, true);
          out = {cx, cz, rot};
          lotRoad = s; lotN[0] = lx; lotN[1] = lz; lotO = o; lotC = C;
          return true;
        }
      }
      return false;
    };
    // the nearest free roadside plot to a chosen spot
    auto placeNear = [&](float tx, float tz, float w, float d, Local &out) {
      float best = 1e9f; bool found = false;
      for (auto &e : edges) {
        if (e.cls == C_AVENUE || isRing[size_t(&e - &edges[0])] || float(e.pts.size()) < w + 16) continue;
        const RoadClass &C = rc(e.cls);
        for (size_t i = size_t(w / 2) + 6; i + size_t(w / 2) + 6 < e.pts.size(); i += 5) for (float side : {1.f, -1.f}) {
          const Sample &sp = e.pts[i];
          float lx = sp.tz * side, lz = -sp.tx * side, o = C.w / 2 + C.walk + 1.3f + d / 2, cx = sp.x + lx * o, cz = sp.z + lz * o, dd = hypotf(cx - tx, cz - tz), rot = atan2f(-lx, -lz);
          if (dd >= best || !grid.rect(cx, cz, w, d, rot, 0.5f, false)) continue;
          best = dd; out = {cx, cz, rot}; found = true;
        }
      }
      if (found) grid.rect(out.x, out.z, w, d, out.rot, 0.5f, true);
      return found;
    };
    Local P{0, 0, 0};
    if (placeNear(300, -30, 30, 30, P)) {   // the five-storey pagoda of the old town's temple
      const Surf lacq{hex(0x9c2b1e), 0.55f}, tile{hex(0x23302e), 0.55f, MAT_ROOF}, gold{hex(0x8a6a20), 0.35f, MAT_PLAIN, hex(0xffc860), 2.4f}, stoneP{hex(0x77736a), 0.95f, MAT_GROUND};
      quad(S, P(-15, 0.03f, -15), P(15, 0.03f, -15), P(15, 0.03f, 15), P(-15, 0.03f, 15), UP, stoneP); quad(S, P(-15, 0.03f, -15), P(-15, 0.03f, 15), P(15, 0.03f, 15), P(15, 0.03f, -15), UP, stoneP);
      box(S, P(0, 0.5f, 0), 14, 1.0f, 14, P.rot, {hex(0x6d6a63), 0.9f});
      float y = 1.0f;
      for (int k = 0; k < 5; k++) {
        float bw = 9.0f - k * 1.25f, rw = 15.0f - k * 1.9f;
        box(S, P(0, y + 2.0f, 0), bw, 4.0f, bw, P.rot, lacq);
        box(S, P(0, y + 2.2f, 0), bw + 0.1f, 1.1f, bw + 0.1f, P.rot, {hex(0x3a2a14), 0.5f, MAT_PLAIN, hex(0xffc27a), 1.1f});   // lit lattice
        box(S, P(0, y + 4.25f, 0), rw, 0.5f, rw, P.rot, tile); box(S, P(0, y + 4.6f, 0), rw * 0.7f, 0.45f, rw * 0.7f, P.rot, tile);
        y += 5.0f;
      }
      box(S, P(0, y + 3.0f, 0), 0.35f, 6, 0.35f, P.rot, gold);
      for (float sx : {-9.f, 9.f}) lantern(S, P(sx, 2.6f, 11), hex(0xffb060), 0.4f, 70.f);
      addLight(S, P(0, 8, 10), 26.f, hex(0xffc27a), 200.f);
      S.pagoda = v3(P.x, 0, P.z);
    }
    if (placeNear(-176, 262, 28, 26, P)) { shrine(S, R, P, 28, 26); if (getenv("NS_DEBUG")) fprintf(stderr, "shrine %.0f %.0f rot %.2f\n", P.x, P.z, P.rot); }
    else if (place(28, 26, C_STREET, 7, P)) { shrine(S, R, P, 28, 26); if (getenv("NS_DEBUG")) fprintf(stderr, "shrine %.0f %.0f rot %.2f\n", P.x, P.z, P.rot); }
    for (int start : {3, 19, 33, 41, 11, 27, 47, 52, 7, 23}) if (made < 6 && place(18, 12, C_STREET, start, P)) {
      const float w = 18, d = 12;
      coinParking(S, R, P, w, d, parked); made++;
      // the way in: the pavement in front becomes a driveway, ramped up from the road and down into the lot
      const Surf drive{hex(0x54555a), 0.75f, MAT_ASPHALT};
      float z0 = d / 2 + 0.3f, z1 = d / 2 + 1.3f, z2 = z1 + lotC.walk, z3 = z2 + 0.55f, xw = w / 2 - 0.9f;
      auto strip = [&](float za, float ya, float zb, float yb) {
        V3 a = P(-xw, ya, za), b = P(xw, ya, za), c = P(xw, yb, zb), e2 = P(-xw, yb, zb);
        quad(S, a, b, c, e2, UP, drive); quad(S, a, e2, c, b, UP, drive);
      };
      strip(z0, 0.036f, z1, 0.172f); strip(z1, 0.172f, z2, 0.172f); strip(z2, 0.172f, z3, 0.024f);
      S.lots.push_back({lotRoad.x, lotRoad.z, lotN[0], lotN[1], lotRoad.tx, lotRoad.tz, lotO - 2.6f, lotC.w / 2, lotC.walk, w});
      S.clearZones.push_back(v3(lotRoad.x, lotRoad.z, w / 2 + 2.5f));
      if (getenv("NS_DEBUG")) fprintf(stderr, "parking %.0f %.0f rot %.2f road %.0f %.0f\n", P.x, P.z, P.rot, lotRoad.x, lotRoad.z);
    }
  }

  // ---------- buildings fronting every road ----------
  // What stands on a plot follows the rules a Japanese city grows by:
  //  - land use by district (business east of the station, entertainment west of it, the old town, homes, the port, farms);
  //  - the class of road in front: the wider the road, the taller the building may be (the road-width slant rule), so avenues are
  //    lined with tall narrow buildings and the lanes behind them stay low;
  //  - nearness to the station and the big crossing raises everything;
  //  - corners go to the uses that want to be seen from two roads: convenience stores, petrol stations, hotels, pachinko halls;
  //  - uses that serve a neighbourhood keep their distance from one another (one convenience store per few hundred metres...).
  std::vector<Lot> lots;
  {
    const float stX = RAIL_X, stZ = -335;
    std::vector<simd_float3> placed;   // x, z, kind: where the spaced-out uses already stand
    auto farFrom = [&](Kind k, float x, float z, float dist) { for (auto &q : placed) if (int(q.z) == int(k) && hypotf(x - q.x, z - q.y) < dist) return false; return true; };
    struct Plan { Kind kind; float w, d; int floors; float gap; };
    auto plan = [&](int D, Cls cls, bool corner, float x, float z) {
      float ds = hypotf(x - stX, z - stZ), dsc = S.scrambleNode >= 0 ? hypotf(x - nodes[S.scrambleNode].x, z - nodes[S.scrambleNode].z) : 1e6f;
      float core = std::max(expf(-ds / 190.f), expf(-dsc / 190.f));
      int cap = cls == C_AVENUE ? 11 : cls == C_STREET ? 7 : 3;   // 1.5 x the width of the road and its pavements, in 3.1 m floors
      float k = R.f();
      Plan P{K_SHOP, R.range(6.5f, 10), R.range(9, 12), 3, R.range(0.3f, 0.7f)};
      auto set = [&](Kind kind, float w0, float w1, float d0, float d1, int f0, int f1, float gap) { P = {kind, R.range(w0, w1), R.range(d0, d1), std::min(cap, R.irange(f0, f1)), gap}; };
      auto konbini = [&](float spacing) { if (corner && cls != C_ALLEY && farFrom(K_KONBINI, x, z, spacing)) { set(K_KONBINI, 12, 15, 10.5f, 12, 1, 1, 1.0f); return true; } return false; };
      const int up = int(core * 3.5f);
      switch (D) {
        case D_DOWN:
          if (cls == C_AVENUE) {
            if (corner && k < 0.4f && farFrom(K_HOTEL, x, z, 230)) set(K_HOTEL, 13, 17, 13, 15, 9, 12, 0.6f);
            else if (konbini(170)) {}
            else if (k < 0.62f) set(K_OFFICE, 14, 24, 14, 17, 7 + up, 10 + up, 0.6f);
            else if (k < 0.9f) set(K_ZAKKYO, 6, 9, 11, 14, 6 + up, 9 + up, 0.35f);
            else set(K_SHOP, 8, 12, 10, 13, 4, 6, 0.35f);
          } else if (cls == C_STREET) {
            if (konbini(150)) {}
            else if (k < 0.08f && farFrom(K_PARKTOWER, x, z, 170)) set(K_PARKTOWER, 7.5f, 9, 8, 9.5f, 9, 12, 0.5f);
            else if (k < 0.5f) set(K_ZAKKYO, 5.5f, 8.5f, 10, 13, 5, 7, 0.3f);
            else if (k < 0.72f) set(K_OFFICE, 10, 15, 12, 14, 5, 7, 0.5f);
            else if (k < 0.8f && farFrom(K_HOTEL, x, z, 200)) set(K_HOTEL, 11, 14, 12, 14, 7, 7, 0.5f);
            else set(K_SHOP, 6.5f, 10, 9, 12, 3, 4, 0.3f);
          } else if (k < 0.7f) set(K_SHOP, 4.5f, 7, 9, 11, 2, 3, 0.25f); else set(K_MACHIYA, 5, 7.5f, 10, 12, 2, 2, 0.3f);
          break;
        case D_NEON:
          if (cls == C_AVENUE) {
            if (k < 0.3f && farFrom(K_PACHINKO, x, z, 250)) set(K_PACHINKO, 20, 27, 15, 18, 3, 4, 0.8f);
            else if (konbini(150)) {}
            else if (corner && k < 0.55f && farFrom(K_HOTEL, x, z, 210)) set(K_HOTEL, 12, 16, 13, 15, 8, 11, 0.5f);
            else if (k < 0.75f) set(K_ZAKKYO, 5.5f, 9, 11, 14, 6 + up, 9 + up, 0.3f);
            else set(K_SHOP, 8, 12, 10, 13, 4, 6, 0.3f);
          } else if (cls == C_STREET) {
            if (konbini(140)) {}
            else if (k < 0.07f && farFrom(K_PARKTOWER, x, z, 160)) set(K_PARKTOWER, 7.5f, 9, 8, 9.5f, 8, 11, 0.5f);
            else if (k < 0.14f && farFrom(K_HOTEL, x, z, 150)) set(K_HOTEL, 10, 13, 12, 14, 6, 7, 0.5f);       // the hotels of the back streets
            else if (k < 0.68f) set(K_ZAKKYO, 5, 8, 10, 13, 4, 7, 0.25f);
            else set(K_SHOP, 6, 9.5f, 9, 12, 3, 4, 0.25f);
          } else if (k < 0.65f) set(K_SHOP, 4.5f, 6.5f, 9, 11, 2, 3, 0.2f); else set(K_MACHIYA, 4.8f, 7, 10, 12, 2, 2, 0.25f);   // the bar lanes
          break;
        case D_OLD:
          if (cls == C_AVENUE) {
            if (konbini(220)) {}
            else if (k < 0.2f) set(K_APARTMENT, 14, 20, 12, 14, 4, 6, 1.2f);
            else if (k < 0.7f) set(K_SHOP, 6.5f, 10, 10, 13, 2, 4, 0.35f);
            else set(K_MACHIYA, 6, 8.5f, 10, 13, 2, 2, 0.4f);
          } else if (cls == C_STREET) {
            if (k < 0.6f) set(K_MACHIYA, 5.5f, 8, 10, 13, 2, 2, 0.4f);
            else if (k < 0.82f) set(K_SHOP, 6, 9, 9, 12, 2, 3, 0.35f);
            else set(K_HOUSE, 9, 11.5f, 11, 12.5f, 2, 2, 0.8f);
          } else if (k < 0.72f) set(K_MACHIYA, 4.8f, 7.5f, 10, 12, 2, 2, 0.3f); else set(K_HOUSE, 8.5f, 10.5f, 10.5f, 12, 2, 2, 0.6f);
          break;
        case D_BAND:   // between the loop and the sea or the mountain: flats and homes, and along the big roads everything a driver stops for
          if (cls == C_AVENUE) {
            if (corner && farFrom(K_GASSTAND, x, z, 430)) set(K_GASSTAND, 24, 27, 19, 21, 1, 1, 1.5f);
            else if (konbini(190)) {}
            else if (k < 0.12f && farFrom(K_FAMIRES, x, z, 320)) set(K_FAMIRES, 16, 20, 17, 19, 1, 1, 1.5f);
            else if (k < 0.5f) set(K_APARTMENT, 14, 22, 12, 15, 5, 9, 1.4f);
            else if (k < 0.62f) set(K_GARAGE, 10, 14, 10, 13, 2, 2, 1.0f);
            else if (k < 0.74f) set(K_ZAKKYO, 6, 9, 11, 13, 4, 6, 0.4f);
            else set(K_SHOP, 7, 10.5f, 10, 13, 2, 4, 0.4f);
          } else if (cls == C_STREET) {
            if (konbini(260)) {}
            else if (k < 0.28f) set(K_APARTMENT, 13, 19, 12, 14, 3, 6, 1.4f);
            else if (k < 0.66f) set(K_HOUSE, 9, 12, 11, 13, 2, 2, 0.9f);
            else if (k < 0.82f) set(K_APATO, 12, 16, 9, 10, 2, 2, 1.2f);
            else set(K_SHOP, 6.5f, 9.5f, 9, 12, 2, 3, 0.5f);
          } else if (k < 0.72f) set(K_HOUSE, 8.5f, 11, 10.5f, 12, 2, 2, 0.7f); else if (k < 0.9f) set(K_APATO, 11.5f, 14, 9, 10, 2, 2, 1.0f); else set(K_MACHIYA, 5.5f, 8, 10, 12, 2, 2, 0.5f);
          break;
        case D_WEST:
          if (cls != C_ALLEY && corner && farFrom(K_GASSTAND, x, z, 520)) set(K_GASSTAND, 24, 26, 19, 21, 1, 1, 1.5f);
          else if (konbini(300)) {}
          else if (cls != C_ALLEY && k < 0.1f) set(K_APARTMENT, 13, 18, 12, 14, 3, 5, 1.6f);
          else if (cls != C_ALLEY && k < 0.22f) set(K_APATO, 12, 16, 9, 10, 2, 2, 1.2f);
          else if (corner && k < 0.4f) set(K_SHOP, 6.5f, 9.5f, 9, 12, 2, 2, 0.6f);                                       // the corner shop
          else set(K_HOUSE, 9, 12, 11, 13, 2, 2, R.range(0.8f, 1.8f));
          break;
        case D_PORT:
          if (corner && farFrom(K_GASSTAND, x, z, 600)) set(K_GASSTAND, 25, 27, 19, 21, 1, 1, 2.0f);
          else if (k < 0.72f) set(K_WAREHOUSE, 18, 30, 16, 22, 1, 1, R.range(2, 6));
          else if (k < 0.88f) set(K_GARAGE, 10, 14, 10, 13, 2, 2, 2.0f);
          else set(K_OFFICE, 10, 14, 11, 13, 2, 3, 2.0f);
          break;
        default:   // the farm flats: a farmhouse, or a shed for the machinery
          if (k < 0.3f) set(K_WAREHOUSE, 14, 20, 12, 16, 1, 1, 6.0f); else set(K_HOUSE, 10, 12, 11.5f, 13, 2, 2, 6.0f);
          break;
      }
      return P;
    };
    for (auto &e : edges) {
      const RoadClass &C = rc(e.cls);
      const bool cornerA = nodes[e.a].edges.size() >= 3, cornerB = nodes[e.b].edges.size() >= 3;
      for (float side : {1.f, -1.f}) {
        size_t i = 0;
        while (i < e.pts.size()) {
          const Sample &s = e.pts[i];
          float lx = s.tz * side, lz = -s.tx * side;
          const float px0 = s.x + lx * (C.w / 2 + C.walk + 6), pz0 = s.z + lz * (C.w / 2 + C.walk + 6);
          if (inTowerBlock(px0, pz0)) { i += 2; continue; }
          const int D = district(px0, pz0);
          // the expressway, the mountain and the riverbanks have no frontages; farms have only the odd building, the port about half its length
          if (isRing[size_t(&e - &edges[0])] || D == D_NONE || (D == D_FARM && !R.chance(0.08f)) || (D == D_PORT && !R.chance(0.45f))) { i += 6; continue; }
          bool corner = (cornerA && i < 26) || (cornerB && i + 34 > e.pts.size());
          Plan P = plan(D, e.cls, corner, px0, pz0);
          bool big = S.scrambleNode >= 0 && hypotf(px0 - nodes[S.scrambleNode].x, pz0 - nodes[S.scrambleNode].z) < 62;
          if (big) P = {R.chance(0.5f) ? K_ZAKKYO : K_SHOP, R.range(9, 13), R.range(11, 14), R.irange(8, 11), 0.3f};       // the big crossing: department stores and screens
          bool done = false;
          for (int attempt = 0; attempt < 2 && !done; attempt++) {
            float w = P.w, d = P.d, o = C.w / 2 + C.walk + 1.3f + d / 2;
            float cx = s.x + lx * o + s.tx * (w / 2), cz = s.z + lz * o + s.tz * (w / 2), rot = atan2f(-lx, -lz);
            if (grid.rect(cx, cz, w, d, rot, 0.3f, false)) {
              if (P.kind == K_GASSTAND) {
                // only the kiosk is solid; the forecourt is reserved (nothing else may be built on it) but stays open to drive across
                Local Wg{cx, cz, rot};
                for (float lz2 = -d / 2; lz2 <= d / 2; lz2 += 0.7f) for (float lx2 = -w / 2; lx2 <= w / 2; lx2 += 0.7f) { V3 q = Wg(lx2, 0, lz2); grid.set(q.x, q.z, PARK); }
                V3 kq = Wg(-w / 2 + 8.5f / 2 + 0.8f, 0, -d / 2 + 2.5f + 0.6f);
                grid.rect(kq.x, kq.z, 8.5f, 5.0f, rot, 0.1f, true);
              } else grid.rect(cx, cz, w, d, rot, 0.3f, true);
              if (P.kind == K_KONBINI || P.kind == K_GASSTAND || P.kind == K_HOTEL || P.kind == K_PACHINKO || P.kind == K_PARKTOWER || P.kind == K_FAMIRES) placed.push_back(simd_make_float3(cx, cz, float(P.kind)));
              if (P.kind == K_GASSTAND || P.kind == K_FAMIRES || P.kind == K_KONBINI) S.pois.push_back({cx, cz, s.x + s.tx * (w / 2), s.z + s.tz * (w / 2), P.kind == K_FAMIRES ? 0 : P.kind == K_GASSTAND ? 1 : 2});   // modes: deliveries and photo hunts
              if (P.kind == K_GASSTAND || P.kind == K_FAMIRES) S.clearZones.push_back(v3(cx - lx * (d / 2 + 1.3f + C.walk), cz - lz * (d / 2 + 1.3f + C.walk), w / 2 + 1.5f));   // the kerb in front stays clear
              lots.push_back({cx, cz, rot, w, d, P.floors, true, e.cls, P.kind, big, corner});
              i += size_t(w + P.gap + 0.5f);
              done = true;
            } else if (attempt == 0 && P.w > 10.5f) {
              // the plot is too small for that: something narrow that suits the district takes it instead
              bool homes = D == D_WEST || D == D_FARM || (D == D_BAND && e.cls != C_AVENUE) || (D == D_OLD && e.cls == C_ALLEY);
              P = {homes ? K_MACHIYA : D == D_PORT ? K_GARAGE : K_SHOP, R.range(5.5f, 8), R.range(9, 11), homes ? 2 : std::min(P.floors, 4), 0.4f};
              if (P.kind == K_GARAGE) P.w = 9.5f;
            } else break;
          }
          if (!done) i += 2;
        }
      }
    }
  }
  // ---------- backdrop blocks ----------
  float mx = (S.x0 + S.x1) / 2, mz = (S.z0 + S.z1) / 2;
  for (float z = S.z0 + 10; z < S.z1 - 10; z += 4) for (float x = S.x0 + 10; x < S.x1 - 10; x += 4) {
    float cx = x + R.range(-1.5f, 1.5f), cz = z + R.range(-1.5f, 1.5f);
    if (grid.get(cx, cz) != FREE || inTowerBlock(cx, cz)) continue;
    const int D = district(cx, cz);
    if (D == D_NONE || D == D_FARM || D == D_PORT || (D == D_WEST && !R.chance(0.55f)) || (D == D_BAND && !R.chance(0.5f))) continue;   // block interiors fill up only where the city is dense
    float w = R.range(9, 18), d = R.range(9, 15), rot = R.chance(0.5f) ? 0 : float(M_PI) / 2;
    if (D == D_OLD || D == D_WEST) { w = R.range(9, 12); d = R.range(11, 13); rot = float(R.irange(0, 3)) * float(M_PI) / 2; }
    if (D == D_DOWN) { w = R.range(22, 34); d = R.range(22, 34); }   // tower footprints
    if (!grid.rect(cx, cz, w, d, rot, 1.2f, false)) continue;
    grid.rect(cx, cz, w, d, rot, 1.2f, true);
    float dist = hypotf(cx - mx, cz - mz);
    int floors = D == D_DOWN ? R.irange(18, 52) : D == D_NEON ? R.irange(5, 10) : D == D_OLD || D == D_WEST ? R.irange(2, 3) : R.irange(3, 6);
    (void)dist;
    if (fabsf(cz - EXZ) < 6.5f + std::max(w, d) / 2) floors = std::min(floors, 2);
    Kind bk = K_SHOP;
    if ((D == D_OLD || D == D_WEST || D == D_BAND) && (D != D_BAND || R.chance(0.55f)) && w <= 13.5f && d <= 13.5f) { bk = K_HOUSE; floors = 2; }   // behind the street fronts, homes
    lots.push_back({cx, cz, rot, w, d, floors, false, C_STREET, bk});
  }
  if (getenv("NS_STATS")) {
    const char *KN[] = {"shop", "machiya", "zakkyo", "konbini", "apartment", "garage", "office", "hotel", "pachinko", "parktower", "warehouse", "house", "apato", "famires", "gasstand"};
    int cnt[15] = {0}; for (auto &L : lots) cnt[int(L.kind)]++;
    for (int k = 0; k < 15; k++) fprintf(stderr, "%s %d  ", KN[k], cnt[k]);
    fprintf(stderr, "\n");
    for (auto &L : lots) if (L.kind == K_GASSTAND || L.kind == K_PACHINKO || L.kind == K_FAMIRES) fprintf(stderr, "%s at %.0f %.0f rot %.2f\n", KN[int(L.kind)], L.x, L.z, L.rot);
  }
  for (auto &L : lots) {
    building(S, R, L); dressLot(S, L);
    if (L.kind == K_KONBINI || L.kind == K_PACHINKO) S.soundSpots.push_back(simd_make_float4(L.x, L.z, L.kind == K_KONBINI ? 0.f : 1.f, 0));   // (audio)
    Local W{L.x, L.z, L.rot}; Scene::Block b; const float sx[4] = {-1, 1, 1, -1}, sz[4] = {-1, -1, 1, 1};
    for (int k = 0; k < 4; k++) { V3 q = W(sx[k] * L.w / 2, 0, sz[k] * L.d / 2); b.c[k][0] = q.x; b.c[k][1] = q.z; }
    b.h = L.floors * 3.1f; if (L.kind != K_GASSTAND) S.blocks.push_back(b);
    if (!L.street && L.floors >= 18) for (int k = 0; k < 4; k += 2) box(S, v3(b.c[k][0], b.h + 2.4f, b.c[k][1]), 0.6f, 0.6f, 0.6f, 0, {hex(0x401010), 0.4f, MAT_PLAIN, hex(0xff2a1a), 6.f});   // aircraft warning lights
  }
  S.buildings = int(lots.size());
  S.occ = grid.d; S.occX0 = grid.x0; S.occZ0 = grid.z0; S.occW = grid.w; S.occH = grid.h;   // (taken after every building has been placed)

  auto cleared = [&](float x, float z) { for (auto &c : S.clearZones) if (hypotf(x - c.x, z - c.y) < c.z) return true; return false; };
  {   // the white guard pipes along the avenues, left open wherever a forecourt meets the road
    const Surf pipe{hex(0xe6e6e2), 0.45f};
    // (built in sections of a post and the two metres of rail it carries: each section is a piece a car can break off, crash.h.
    //  The list holds the two sides of the road alternately.)
    for (size_t side = 0; side < 2; side++) for (size_t k = side; k < guardPipes.size();) {
      size_t n = 1;
      if (k + 2 < guardPipes.size() && guardPipes[k].hasPost && !guardPipes[k + 2].hasPost && simd_distance(guardPipes[k].m, guardPipes[k + 2].m) < 2.5f) n = 2;
      BrkScope bk(S, BK_PIPE, guardPipes[k].yaw);
      for (size_t j = 0; j < n; j++) {
        const GuardPipe &g = guardPipes[k + 2 * j];
        if (cleared(g.m.x, g.m.z)) continue;
        box(S, g.m + v3(0, 0.78f, 0), 0.06f, 0.06f, g.len, g.yaw, pipe);
        box(S, g.m + v3(0, 0.45f, 0), 0.045f, 0.045f, g.len, g.yaw, pipe);
        if (g.hasPost) box(S, g.post + v3(0, 0.4f, 0), 0.07f, 0.8f, 0.07f, g.yaw, pipe);
      }
      k += 2 * n;
    }
  }
  // ---------- street lamps (real lights) and alley lantern strings ----------
  const Col lampCol = hex(0xffc27a);
  const Surf pole{hex(0x50545a), 0.5f, MAT_METAL};
  for (auto &e : edges) {
    const RoadClass &C = rc(e.cls);
    float hw = C.w / 2;
    if (e.cls != C_ALLEY) {
      for (size_t i = 12; i + 4 < e.pts.size(); i += 28) {
        const Sample &s = e.pts[i];
        if (cleared(s.x, s.z)) continue;
        float side = (i / 28) % 2 ? 1.f : -1.f;
        V3 base = off(s, side * (hw + 0.75f), 0.16f);
        V3 head = off(s, side * (hw - 1.2f), 6.3f);
        // (game: the post, arm and lamp are drawn by the simulation, so that they can be knocked down)
        // lamp colour by district: white LED on the main roads and in the centre, blue-green mercury light in the port and
        // on the farm roads, warm sodium only in the old town and among the west-side homes
        const int LD = district(s.x, s.z);
        bool warm = e.cls != C_AVENUE && (LD == D_OLD || LD == D_WEST);
        Col lc = warm ? hex(0xffb868) : (LD == D_PORT || LD == D_FARM) ? hex(0xb8ffe6) : e.cls == C_AVENUE ? hex(0xdfe8ff) : hex(0xcfe2ff);
        S.lampPosts.push_back(simd_make_float4(base.x, base.z, atan2f(head.x - base.x, head.z - base.z), warm ? 0.f : 1.f));
        addLight(S, head - v3(0, 0.4f, 0), e.cls == C_AVENUE ? 22.f : 19.f, lc, e.cls == C_AVENUE ? 270.f : 185.f, true);
      }
    } else if (isHill[size_t(&e - &edges[0])]) {
      // mountain road: tarmac, lines, gutters, retaining walls and the furniture of the bends (hill.inc); a steel barrier wherever no wall stands, reflectors on its posts
#define HILL_PART 3
#include "hill.inc"
      const Surf rail{hex(0xc8c8c2), 0.45f, MAT_METAL}, post{hex(0x8a8d90), 0.5f, MAT_METAL};
      for (float side : {1.f, -1.f}) {
        V3 prevP = v3(0, 0, 0); bool have = false;
        for (size_t i = 2; i + 2 < e.pts.size(); i += 3) {
          const Sample &s = e.pts[i];
          if (!hillRail(i, side)) { have = false; continue; }   // (a retaining wall stands here instead)
          V3 b = off(s, side * hillRailOff(i, side), 0.0f);
          box(S, b + v3(0, 0.3f, 0), 0.1f, 0.6f, 0.1f, 0, post);
          box(S, b + v3(0, 0.66f, 0), 0.08f, 0.08f, 0.08f, 0, {hex(0x402000), 0.3f, MAT_PLAIN, hex(0xff9a20), 2.2f});
          if (have) { beam(S, prevP, b + v3(0, 0.5f, 0), 0.16f, rail); for (float u : {0.34f, 0.67f}) S.posts.push_back(v3(prevP.x + (b.x - prevP.x) * u, prevP.z + (b.z - prevP.z) * u, 0.1f)); }   // the rail holds a car
          S.posts.push_back(v3(b.x, b.z, 0.1f));
          prevP = b + v3(0, 0.5f, 0); have = true;
        }
      }
    } else {
      // paper lanterns strung across the alley on a sagging cable from eave to eave
      const uint32_t LANT[] = {0xff4a26, 0xffa040, 0xff6a3a};
      const Surf cable{hex(0x0c0c0d), 0.6f};
      for (size_t i = 4; i + 4 < e.pts.size(); i += 7) {
        const Sample &s = e.pts[i];
        if (bridgeY(s.x) > 0.01f || fabsf(s.x - RAIL_X) < 16 || fabsf(s.x - CANAL_X) < 24) continue;
        const int SEG = 8;
        float span = hw + C.walk + 1.25f;
        V3 prev = v3(0, 0, 0);
        Col c = hex(R.pick(LANT));
        for (int k = 0; k <= SEG; k++) {
          float f = float(k) / SEG;
          V3 p = off(s, span * (1 - 2 * f), 4.2f - sinf(float(M_PI) * f) * 0.45f);
          if (k > 0) { V3 d = p - prev; box(S, (p + prev) * 0.5f, 0.025f, 0.025f, simd_length(d) + 0.02f, atan2f(d.x, d.z), cable, -atan2f(d.y, hypotf(d.x, d.z))); }
          if (k >= 2 && k <= SEG - 2) lantern(S, p - v3(0, 0.24f, 0), c, 0.22f, k == SEG / 2 ? 55.f : 0.f);
          prev = p;
        }
      }
    }
  }

  // ---------- hairpin warnings: a fan of yellow chevron boards round the outside of every tight bend on the mountain ----------
  for (int ni : hillN) {
    const Node &n = nodes[size_t(ni)];
    std::vector<V3> dirs;
    for (int ei : n.edges) { if (!isHill[size_t(ei)]) continue; const Node &o = nodes[size_t(edges[size_t(ei)].a == ni ? edges[size_t(ei)].b : edges[size_t(ei)].a)]; dirs.push_back(simd_normalize(v3(o.x - n.x, 0, o.z - n.z))); }
    if (dirs.size() != 2 || simd_dot(dirs[0], dirs[1]) < 0.15f) continue;   // (only where the road doubles back)
    V3 out = -simd_normalize(dirs[0] + dirs[1]);
    const Surf post{hex(0x8a8d90), 0.5f, MAT_METAL}, yel{hex(0xd8a800), 0.5f, MAT_PLAIN, hex(0xffd21a), 0.9f}, blk{hex(0x0a0a0a), 0.6f};
    for (int k = -3; k <= 3; k++) {
      float a = k * 0.26f;
      V3 d = v3(out.x * cosf(a) - out.z * sinf(a), 0, out.x * sinf(a) + out.z * cosf(a));
      float bx = n.x + d.x * (n.r + 4.6f), bz = n.z + d.z * (n.r + 4.6f), by = S.hillAt(bx, bz), yaw = atan2f(-d.x, -d.z);
      if (grid.get(bx, bz) == ROAD) continue;
      box(S, v3(bx, by + 0.85f, bz), 0.09f, 1.7f, 0.09f, 0, post);
      box(S, v3(bx, by + 1.45f, bz), 1.25f, 0.55f, 0.05f, yaw, yel);
      for (float sx : {-0.36f, 0.f, 0.36f}) box(S, v3(bx, by + 1.45f, bz) + rotY(sx, 0, -0.035f, yaw), 0.16f, 0.4f, 0.02f, yaw, blk, 0);
    }
    addLight(S, v3(n.x + out.x * (n.r + 2), S.hillAt(n.x, n.z) + 4.5f, n.z + out.z * (n.r + 2)), 20.f, hex(0xcfffe9), 150.f);
  }
  // ---------- utility poles and sagging wires along streets and alleys ----------
  {
    const Surf conc{hex(0x77746e), 0.9f}, wire{hex(0x0c0c0d), 0.6f}, can{hex(0x9a9c9e), 0.5f, MAT_METAL};
    for (auto &e : edges) {
      if (e.cls == C_AVENUE || isHill[size_t(&e - &edges[0])]) continue;
      const RoadClass &C = rc(e.cls);
      V3 prev = v3(0, 0, 0), prevArm = v3(0, 0, 0);
      bool have = false;
      int k = 0;
      for (size_t i = 6; i + 4 < e.pts.size(); i += 26, k++) {
        const Sample &s = e.pts[i];
        if (bridgeY(s.x) > 0.01f || cleared(s.x, s.z)) { have = false; continue; }
        V3 base = off(s, C.w / 2 + (e.cls == C_ALLEY ? 0.45f : 0.6f), 0);
        float yaw = atan2f(s.tx, s.tz);
        V3 arm = v3(s.tz, 0, -s.tx);
        brkBegin(S, BK_POLE, base + v3(0, 4.3f, 0), yaw, 0.13f, 4.3f, 0.13f);   // (crash.h: a hard enough hit brings it down)
        box(S, base + v3(0, 4.3f, 0), 0.26f, 8.6f, 0.26f, yaw, conc);
        S.posts.push_back(v3(base.x, base.z, 0.13f));   // solid to the player
        box(S, base + v3(0, 8.0f, 0), 1.7f, 0.1f, 0.1f, yaw, conc);
        box(S, base + v3(0, 7.3f, 0), 1.2f, 0.1f, 0.1f, yaw, conc);
        if (k % 3 == 0) box(S, base + v3(0, 6.5f, 0) - arm * 0.35f, 0.5f, 0.85f, 0.5f, yaw, can);
        brkEnd();
        if (have) for (int w = 0; w < 5; w++) {
          float lat = w < 3 ? (w - 1) * 0.75f : (w == 3 ? -0.5f : 0.5f), hy = w < 3 ? 8.08f : 7.38f;
          V3 a = prev + prevArm * lat + v3(0, hy, 0), b = base + arm * lat + v3(0, hy, 0);
          const int SEG = 5;
          for (int j = 0; j < SEG; j++) {
            float t0 = float(j) / SEG, t1 = float(j + 1) / SEG;
            V3 p0 = a + (b - a) * t0 - v3(0, 0.7f * 4 * t0 * (1 - t0), 0), p1 = a + (b - a) * t1 - v3(0, 0.7f * 4 * t1 * (1 - t1), 0), dlt = p1 - p0;
            float lh = hypotf(dlt.x, dlt.z);
            box(S, (p0 + p1) * 0.5f, 0.03f, 0.03f, simd_length(dlt) + 0.02f, atan2f(dlt.x, dlt.z), wire, -atan2f(dlt.y, lh));
          }
        }
        prev = base; prevArm = arm; have = true;
      }
    }
  }

  // manhole covers along every street, off the centre line where the sewer runs
  { RNG RMH(8080); for (auto &e : edges) { if (isRing[size_t(&e - &edges[0])] || isHill[size_t(&e - &edges[0])]) continue; for (size_t i = 14; i + 10 < e.pts.size(); i += size_t(RMH.irange(28, 60))) { const Sample &q = e.pts[i]; if (bridgeY(q.x) > 0.01f) continue; float o = RMH.range(-1.f, 1.f) * rc(e.cls).w * 0.3f; prop(S, Scene::P_MANHOLE, v3(q.x + q.tz * o, -0.035f, q.z - q.tx * o), RMH.range(0, 6.28f), 1.15f); } } }
  // ---------- traffic lights at junctions with 3+ roads ----------
  for (size_t ni = 0; ni < nodes.size(); ni++) {
    Node &n = nodes[ni];
    if (n.edges.size() < 3) continue;
    float phase = R.range(0, 16);
    S.soundSpots.push_back(simd_make_float4(n.x, n.z, 2.f, phase));   // (audio: the walk signal chirps)
    int poleNo = 0;
    for (int ei : n.edges) {
      Edge &e = edges[ei];
      if (e.pts.size() < 6) continue;
      bool fromA = e.a == int(ni);
      Sample s = fromA ? e.pts[2] : e.pts[e.pts.size() - 3];
      if (!fromA) { s.tx = -s.tx; s.tz = -s.tz; }                    // tangent leaving the junction
      const RoadClass &C = rc(e.cls);
      float vh = C.w / 2, yaw = atan2f(s.tx, s.tz);
      V3 base = off(s, -(vh + 0.6f), 0.16f);                         // kerbside, left of traffic arriving here
      V3 arm = v3(s.tz, 0, -s.tx) * std::min(vh * 0.6f, 3.2f);
      V3 tip = base + arm + v3(0, 5.1f, 0);
      // signals differ from junction to junction, as they do on a real street: galvanised, brown or zebra-banded poles; lamps in a row
      // with hoods, or stacked upright on the narrower roads; a plate with the junction's name; a push button and a pedestrian signal
      RNG RT(uint32_t(ni * 131 + size_t(ei) * 17 + 99));
      const uint32_t POLEC[] = {0x50545a, 0x8a8d90, 0x4a3a2e, 0x3a4a3e};
      const Surf tpole{hex(POLEC[(ni * 7) % 4]), 0.5f, MAT_METAL}, hood{hex(0x1c1d20), 0.6f};
      bool upright = e.cls != C_AVENUE && (ni % 3) == 0;
      BrkScope bk(S, BK_SIGNAL, base + v3(0, 2.8f, 0), 0, 0.1f, 2.8f, 0.1f);   // (crash.h: the pole and everything it carries is one piece, to the end of this block)
      box(S, base + v3(0, 2.8f, 0), 0.18f, 5.6f, 0.18f, 0, tpole);
      if ((ni % 4) == 1) for (int b2 = 0; b2 < 4; b2++) box(S, base + v3(0, 0.25f + b2 * 0.3f, 0), 0.19f, 0.15f, 0.19f, 0, {hex(b2 % 2 ? 0x151515 : 0xf0c010), 0.6f});   // warning bands at the foot
      S.posts.push_back(v3(base.x, base.z, 0.1f));
      box(S, base + arm * 0.5f + v3(0, 5.3f, 0), 0.1f, 0.1f, simd_length(arm), atan2f(arm.x, arm.z), tpole);
      if (!upright) box(S, tip, 1.25f, 0.44f, 0.28f, yaw, {hex(0x2a2d30), 0.6f});
      else box(S, tip, 0.44f, 1.25f, 0.28f, yaw, {hex(0x2a2d30), 0.6f});
      { V3 rt = v3(cosf(yaw), 0, -sinf(yaw)), fw = v3(s.tx, 0, s.tz);
        for (int k = 0; k < 3; k++) { V3 lp = tip + (upright ? v3(0, (1 - k) * 0.38f, 0) : rt * ((k - 1) * 0.38f)); box(S, lp + fw * 0.26f + v3(0, 0.15f, 0), 0.3f, 0.03f, 0.26f, yaw, hood); }   // hoods
        if (RT.chance(0.45f)) {   // the junction's name, white on blue, hung beside the lamps
          V3 np = tip - rt * (upright ? 0.9f : 1.35f) + v3(0, 0.02f, 0);
          box(S, np, 1.1f, 0.34f, 0.04f, yaw, {hex(0x1d4fb0), 0.5f, MAT_PLAIN, hex(0x1d4fb0), 0.25f});
          box(S, np + fw * 0.025f, 0.8f, 0.1f, 0.01f, yaw, {hex(0xf2f2f2), 0.5f, MAT_PLAIN, hex(0xffffff), 0.5f});
        }
        if (RT.chance(0.4f)) {   // a second box under the main one for the turn arrow
          V3 ap = tip - v3(0, upright ? 0.9f : 0.5f, 0) + (upright ? v3(0, 0, 0) : rt * 0.38f);
          box(S, ap, 0.44f, 0.44f, 0.26f, yaw, {hex(0x2a2d30), 0.6f});
          box(S, ap + fw * 0.135f, 0.2f, 0.05f, 0.01f, yaw, {hex(0x0a3a20), 0.4f, MAT_PLAIN, hex(0x10ff80), 0.35f});
        }
        // pedestrian signal for the crossing beside this pole: red man over green man, facing along the kerb
        if (e.cls != C_ALLEY) {
          V3 pp = base + v3(0, 2.75f, 0) + fw * 0.2f;
          box(S, pp, 0.3f, 0.62f, 0.2f, yaw + 1.5708f, {hex(0x2a2d30), 0.6f});
          float axis2 = fabsf(s.tx) > fabsf(s.tz) ? 1.f : 0.f;
          for (int k = 0; k < 2; k++) box(S, pp + v3(0, k ? -0.15f : 0.15f, 0) + rt * 0.105f, 0.02f, 0.22f, 0.22f, yaw, Surf{{k ? 0.f : 1.f, axis2, phase / 16.f}, 0.3f, MAT_SIGNAL, {1, 1, 1}, 1.f});
          box(S, base + v3(0, 1.15f, 0) + rt * 0.11f, 0.05f, 0.2f, 0.13f, yaw, {hex(0xf0c010), 0.5f});   // push button
        }
        if (poleNo == 0 && RT.chance(0.8f)) prop(S, Scene::P_UTILBOX, base - fw * 1.1f - rt * 0.15f, yaw + 1.5708f);   // the controller cabinet
      }
      if (int(ni) != S.scrambleNode && (poleNo++ % 2) == 0) {   // a street light on alternate signal poles: junctions are never a black hole
        box(S, base + v3(0, 6.5f, 0), 0.13f, 1.8f, 0.13f, 0, pole);
        box(S, base + arm * 0.3f + v3(0, 7.35f, 0), 0.1f, 0.1f, simd_length(arm) * 0.6f, atan2f(arm.x, arm.z), pole);
        box(S, base + arm * 0.55f + v3(0, 7.28f, 0), 0.42f, 0.14f, 0.8f, atan2f(arm.x, arm.z), {hex(0x202020), 0.4f, MAT_PLAIN, lampCol, 6.f});
        addLight(S, base + arm * 0.6f + v3(0, 6.9f, 0), 19.f, lampCol, 300.f, false);
      }
      float axis = fabsf(s.tx) > fabsf(s.tz) ? 0.f : 1.f;
      V3 right = v3(cosf(yaw), 0, -sinf(yaw)), fwd = v3(s.tx, 0, s.tz);
      for (int k = 0; k < 3; k++) {
        Surf lamp{{k / 2.f, axis, phase / 16.f}, 0.3f, MAT_SIGNAL, {1, 1, 1}, 1.f};
        box(S, tip + ((e.cls != C_AVENUE && (ni % 3) == 0) ? v3(0, (1 - k) * 0.38f, 0) : right * ((k - 1) * 0.38f)) + fwd * 0.15f, 0.26f, 0.26f, 0.02f, yaw, lamp);
      }
    }
  }

  // camera path: the longest avenue
  const Edge *best = nullptr;
  for (auto &e : edges) if (e.cls == C_AVENUE && (!best || e.length > best->length)) best = &e;
  if (best) for (auto &p : best->pts) S.flyPath.push_back(v3(p.x, 0, p.z));

  if (getenv("NS_DEBUG")) {
    for (size_t i = 0; i < edges.size(); i++) if (edges[i].pts.size() > 30) { const Sample &m = edges[i].pts[edges[i].pts.size() / 2]; fprintf(stderr, "edge %zu cls %d len %zu mid %.1f %.1f tan %.2f %.2f\n", i, int(edges[i].cls), edges[i].pts.size(), m.x, m.z, m.tx, m.tz); }
    for (size_t i = 0; i < nodes.size(); i++) if (nodes[i].edges.size() >= 2) fprintf(stderr, "node %zu at %.1f %.1f r %.1f roads %zu\n", i, nodes[i].x, nodes[i].z, nodes[i].r, nodes[i].edges.size());
  }
  // hand the road network to the simulation
  for (auto &n : nodes) S.nodes.push_back({n.x, n.z, n.r, n.edges});
  for (auto &e : edges) {
    NetEdge ne{e.a, e.b, int(e.cls), rc(e.cls).w, e.hr >= 0 ? 0.f : rc(e.cls).walk, {}};   // (a mountain road has no pavements)
    for (auto &p : e.pts) ne.pts.push_back({p.x, p.z, p.tx, p.tz, S.height(p.x, p.z)});
    S.edges.push_back(ne);
  }
  for (int ei : hillE) { const Edge &e = edges[size_t(ei)]; std::vector<Scene::HillRow> rows; for (size_t i = 0; i < e.pts.size(); i++) { const hill::HP &q = HD.roads[size_t(e.hr)].p[size_t(e.hi) + i]; rows.push_back({q.wl, q.wr, q.bank}); } S.hillRows.push_back(rows); }
  // canal edge railings and lantern posts (skipping the bridges)
  auto bridged = [&](float z) { for (auto &c : S.canalCross) if (fabsf(z - c.x) < c.y) return true; return false; };
  const Surf iron{hex(0x1c1d20), 0.5f, MAT_METAL};
  int lk = 0;
  for (float z = wallZ(CANAL_X) + 6; z < 258.f; z += 2.5f) {
    if (bridged(z) || bridged(z + 2.5f)) continue;
    for (float x : {cx0 - 0.15f, cx1 + 0.15f}) {
      box(S, v3(x, 0.5f, z), 0.07f, 1.0f, 0.07f, 0, iron);
      box(S, v3(x, 0.98f, z + 1.25f), 0.05f, 0.05f, 2.5f, 0, iron);
      box(S, v3(x, 0.55f, z + 1.25f), 0.03f, 0.03f, 2.5f, 0, iron);
    }
    if (++lk % 9 == 0) {
      float x = (lk / 9) % 2 ? cx0 - 0.5f : cx1 + 0.5f;
      const Col lc = hex(0xffb070);
      box(S, v3(x, 1.4f, z), 0.1f, 2.8f, 0.1f, 0, iron);
      box(S, v3(x, 2.95f, z), 0.34f, 0.42f, 0.34f, 0, {hex(0x40200c), 0.6f, MAT_PLAIN, lc, 4.f});
      box(S, v3(x, 3.2f, z), 0.5f, 0.06f, 0.5f, 0, iron);
      addLight(S, v3(x, 2.7f, z), 11.f, lc, 70.f);
    }
  }
  buildPlaces(S);   // platforms, bus stops, shop bays, bicycles, taxi rank (places.cpp)
  S.staticRT = {0, uint32_t(S.idx.size())};
}
