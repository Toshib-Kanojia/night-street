// Working places and street life: fuel pumps that fill the tank, a drive-through car wash, a card at the convenience store,
// bus stops with a bus that calls at them, the taxi rank and bicycle parks at the station, delivery scooters, cats and birds.
// buildPlaces adds the static pieces to the town; the Town methods here run the parts that move.
#include "town.h"
#include "crash.h"
#include "physics.h"
#include "meshbuild.h"
#include <cstdlib>
#include <cstring>
using namespace mb;

namespace {
const float PI = float(M_PI);
float clampf(float v, float a, float b) { return std::min(b, std::max(a, v)); }
float smooth(float t) { t = clampf(t, 0, 1); return t * t * (3 - 2 * t); }
simd_float4x4 T(V3 p) { simd_float4x4 m = matrix_identity_float4x4; m.columns[3] = simd_make_float4(p.x, p.y, p.z, 1); return m; }
simd_float4x4 RY(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(c, 0, -s, 0), simd_make_float4(0, 1, 0, 0), simd_make_float4(s, 0, c, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 RX(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(1, 0, 0, 0), simd_make_float4(0, c, s, 0), simd_make_float4(0, -s, c, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 RZ(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(c, s, 0, 0), simd_make_float4(-s, c, 0, 0), simd_make_float4(0, 0, 1, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 SC(float x, float y, float z) { return simd_diagonal_matrix(simd_make_float4(x, y, z, 1)); }
simd_float4x4 operator*(const simd_float4x4 &a, const simd_float4x4 &b) { return simd_mul(a, b); }
const simd_float4x4 I4 = matrix_identity_float4x4;
float frand() { static uint32_t s = 0x9E3779B9u; s ^= s << 13; s ^= s >> 17; s ^= s << 5; return float(s >> 8) / 16777216.f; }
float frange(float a, float b) { return a + (b - a) * frand(); }

// Builds boxes, beams, rings and cylinders through a transform, so that one description of a bicycle (or a bench, or a cat)
// can be stood anywhere at any angle.
struct Tx {
  Scene &S; simd_float4x4 m;
  V3 P(float x, float y, float z) const { simd_float4 r = simd_mul(m, simd_make_float4(x, y, z, 1)); return v3(r.x, r.y, r.z); }
  V3 P(V3 p) const { return P(p.x, p.y, p.z); }
  V3 D(float x, float y, float z) const { simd_float4 r = simd_mul(m, simd_make_float4(x, y, z, 0)); V3 d = v3(r.x, r.y, r.z); float l = simd_length(d); return l > 1e-6f ? d / l : v3(0, 1, 0); }
  void box(float x, float y, float z, float w, float h, float d, const Surf &s) const {
    float a = w / 2, b = h / 2, c = d / 2;
    quad(S, P(x - a, y - b, z + c), P(x + a, y - b, z + c), P(x + a, y + b, z + c), P(x - a, y + b, z + c), D(0, 0, 1), s);
    quad(S, P(x + a, y - b, z - c), P(x - a, y - b, z - c), P(x - a, y + b, z - c), P(x + a, y + b, z - c), D(0, 0, -1), s);
    quad(S, P(x + a, y - b, z + c), P(x + a, y - b, z - c), P(x + a, y + b, z - c), P(x + a, y + b, z + c), D(1, 0, 0), s);
    quad(S, P(x - a, y - b, z - c), P(x - a, y - b, z + c), P(x - a, y + b, z + c), P(x - a, y + b, z - c), D(-1, 0, 0), s);
    quad(S, P(x - a, y + b, z + c), P(x + a, y + b, z + c), P(x + a, y + b, z - c), P(x - a, y + b, z - c), D(0, 1, 0), s);
    quad(S, P(x - a, y - b, z - c), P(x + a, y - b, z - c), P(x + a, y - b, z + c), P(x - a, y - b, z + c), D(0, -1, 0), s);
  }
  void beam(V3 a0, V3 b0, float t, const Surf &s) const {
    V3 a = P(a0), b = P(b0), d = simd_normalize(b - a), u = simd_normalize(simd_cross(d, fabsf(d.y) > 0.9f ? v3(1, 0, 0) : v3(0, 1, 0))) * (t / 2), v = simd_normalize(simd_cross(d, u)) * (t / 2);
    const V3 o[4] = {u + v, v - u, -u - v, u - v};
    for (int k = 0; k < 4; k++) { V3 o0 = o[k], o1 = o[(k + 1) % 4], n = simd_normalize(o0 + o1); quad(S, a + o0, a + o1, b + o1, b + o0, n, s); }
  }
  void ring(V3 c, float r, float t, int n, const Surf &s) const {   // a wheel rim in the local yz plane
    for (int k = 0; k < n; k++) { float a0 = k * 2 * PI / n, a1 = (k + 1) * 2 * PI / n; beam(c + v3(0, cosf(a0) * r, sinf(a0) * r), c + v3(0, cosf(a1) * r, sinf(a1) * r), t, s); }
  }
  void wheel(V3 c, float r, float w, int n, const Surf &side, const Surf &cap) const {   // a solid wheel, axle along local x
    for (int k = 0; k < n; k++) {
      float a0 = k * 2 * PI / n, a1 = (k + 1) * 2 * PI / n;
      V3 n0 = v3(0, cosf(a0), sinf(a0)), n1 = v3(0, cosf(a1), sinf(a1)), hx = v3(w / 2, 0, 0);
      quad(S, P(c + n0 * r - hx), P(c + n0 * r + hx), P(c + n1 * r + hx), P(c + n1 * r - hx), D(0, cosf((a0 + a1) / 2), sinf((a0 + a1) / 2)), side);
      tri(S, P(c + hx), P(c + n0 * r + hx), P(c + n1 * r + hx), D(1, 0, 0), cap); tri(S, P(c - hx), P(c + n1 * r - hx), P(c + n0 * r - hx), D(-1, 0, 0), cap);
    }
  }
  void sign(float x, float y, float z, float w, float h, const UVRect &r, float ei) const {   // a picture from the sign atlas, facing local +z
    quadUV(S, P(x - w / 2, y - h / 2, z), P(x + w / 2, y - h / 2, z), P(x + w / 2, y + h / 2, z), P(x - w / 2, y + h / 2, z), D(0, 0, 1), {hex(0xffffff), 0.5f, MAT_SIGN, {1, 1, 1}, ei}, r);
  }
};
struct Range { Scene &S; MeshRange &r; Range(Scene &s, MeshRange &m) : S(s), r(m) { r.first = uint32_t(S.idx.size()); } ~Range() { r.count = uint32_t(S.idx.size()) - r.first; } };

const uint32_t BIKE_COL[] = {0xb8bcc0, 0x1c2f5a, 0x8a1a1a, 0xe8e6de, 0x1a1a1c, 0x6ab0a0, 0x2f5a35, 0xc8b060};

// an everyday bicycle (step-through frame, basket, rack), about 250 triangles; origin on the ground between the wheels, nose toward +z
void bicycle(const Tx &X, uint32_t colour, bool basket) {
  const Surf tyre{hex(0x101011), 0.9f}, fr{hex(colour), 0.4f, MAT_METAL}, steel{hex(0xa8acb0), 0.35f, MAT_METAL}, black{hex(0x141416), 0.7f};
  for (float z : {-0.52f, 0.52f}) { X.ring(v3(0, 0.33f, z), 0.32f, 0.04f, 10, tyre); X.beam(v3(0, 0.33f, z - 0.3f), v3(0, 0.33f, z + 0.3f), 0.012f, steel); X.beam(v3(0, 0.03f, z), v3(0, 0.63f, z), 0.012f, steel); }
  X.beam(v3(0, 0.3f, -0.12f), v3(0, 0.84f, -0.26f), 0.035f, fr); X.beam(v3(0, 0.3f, -0.12f), v3(0, 0.68f, 0.36f), 0.04f, fr); X.beam(v3(0, 0.5f, -0.17f), v3(0, 0.7f, 0.36f), 0.03f, fr);
  X.beam(v3(0, 0.96f, 0.34f), v3(0, 0.33f, 0.52f), 0.035f, fr); X.beam(v3(0, 0.3f, -0.12f), v3(0, 0.33f, -0.52f), 0.03f, fr); X.beam(v3(0, 0.72f, -0.23f), v3(0, 0.33f, -0.52f), 0.025f, fr);
  X.beam(v3(-0.27f, 1.0f, 0.3f), v3(0.27f, 1.0f, 0.3f), 0.025f, steel); X.beam(v3(0, 0.96f, 0.34f), v3(0, 1.0f, 0.3f), 0.03f, steel);
  for (float sx : {-0.27f, 0.27f}) X.beam(v3(sx, 1.0f, 0.3f), v3(sx, 1.0f, 0.18f), 0.03f, black);
  X.box(0, 0.88f, -0.28f, 0.17f, 0.06f, 0.26f, black);
  X.box(0, 0.7f, -0.56f, 0.14f, 0.02f, 0.38f, steel);
  X.beam(v3(0, 0.66f, 0.5f), v3(0, 0.72f, 0.74f), 0.02f, steel);
  if (basket) { for (float sx : {-0.16f, 0.16f}) X.box(sx, 0.86f, 0.62f, 0.01f, 0.2f, 0.26f, steel); for (float sz : {0.49f, 0.75f}) X.box(0, 0.86f, sz, 0.32f, 0.2f, 0.01f, steel); X.box(0, 0.765f, 0.62f, 0.32f, 0.01f, 0.26f, steel); }
  X.beam(v3(-0.03f, 0.3f, -0.3f), v3(-0.2f, 0.02f, -0.36f), 0.02f, steel);   // side stand
}

// a small scooter; with a rider and a delivery box when it is traffic. The bodywork is pure white so that an instance tint colours it.
void scooter(const Tx &X, bool rider, bool withBox, uint32_t paint, bool wheels) {
  const Surf body{hex(paint), 0.4f, MAT_CARPAINT}, black{hex(0x121214), 0.7f}, steel{hex(0xa8acb0), 0.35f, MAT_METAL}, tyre{hex(0x101011), 0.9f, MAT_TYRE};
  if (wheels) for (float z : {-0.6f, 0.62f}) X.wheel(v3(0, 0.22f, z), 0.22f, 0.1f, 12, tyre, {hex(0x55585c), 0.4f, MAT_METAL});
  X.box(0, 0.3f, 0.02f, 0.3f, 0.07f, 0.52f, body);
  X.box(0, 0.5f, -0.44f, 0.34f, 0.34f, 0.74f, body);
  X.box(0, 0.71f, -0.36f, 0.3f, 0.08f, 0.62f, black);
  X.box(0, 0.62f, 0.36f, 0.4f, 0.62f, 0.06f, body);
  X.box(0, 0.42f, 0.64f, 0.14f, 0.05f, 0.34f, body);
  X.beam(v3(0, 0.34f, 0.6f), v3(0, 1.0f, 0.36f), 0.07f, black);
  X.beam(v3(-0.3f, 1.02f, 0.36f), v3(0.3f, 1.02f, 0.36f), 0.035f, steel);
  for (float sx : {-0.3f, 0.3f}) { X.beam(v3(sx, 1.02f, 0.36f), v3(sx * 0.75f, 1.02f, 0.36f), 0.045f, black); X.beam(v3(sx * 0.8f, 1.04f, 0.36f), v3(sx * 0.95f, 1.2f, 0.33f), 0.012f, steel); X.box(sx * 0.95f, 1.22f, 0.33f, 0.09f, 0.06f, 0.01f, steel); }
  X.box(0, 0.94f, 0.42f, 0.2f, 0.16f, 0.1f, body);
  X.box(0, 0.94f, 0.475f, 0.12f, 0.1f, 0.01f, {hex(0x505050), 0.2f, MAT_PLAIN, hex(0xfff2d8), rider ? 6.f : 0.f});     // headlamp
  X.box(0, 0.6f, -0.815f, 0.14f, 0.06f, 0.01f, {hex(0x400404), 0.3f, MAT_PLAIN, hex(0xff1408), rider ? 2.5f : 0.15f});
  X.box(0, 0.36f, -0.84f, 0.16f, 0.1f, 0.01f, {hex(0xe8e8e0), 0.5f});                                                   // number plate
  X.box(0, 0.36f, -0.66f, 0.2f, 0.04f, 0.4f, black);
  if (withBox) {
    X.box(0, 1.0f, -0.62f, 0.44f, 0.44f, 0.44f, {hex(0xf0efe8), 0.5f}); X.box(0, 0.76f, -0.62f, 0.3f, 0.04f, 0.36f, steel);
    for (float sx : {-0.222f, 0.222f}) X.box(sx, 1.02f, -0.62f, 0.004f, 0.14f, 0.36f, {hex(0xc81e1e), 0.5f, MAT_PLAIN, hex(0xc81e1e), 0.25f});
    X.box(0, 1.02f, -0.842f, 0.36f, 0.14f, 0.004f, {hex(0xc81e1e), 0.5f, MAT_PLAIN, hex(0xc81e1e), 0.25f});
  }
  if (rider) {
    const Surf jacket{hex(0x1c2430), 0.85f}, trousers{hex(0x15161a), 0.9f}, helmet{hex(0xe8e8e4), 0.35f}, visor{hex(0x0a0c10), 0.1f, MAT_GLASS};
    X.box(0, 1.08f, -0.24f, 0.4f, 0.56f, 0.24f, jacket); X.box(0, 1.5f, -0.2f, 0.25f, 0.26f, 0.27f, helmet); X.box(0, 1.5f, -0.06f, 0.2f, 0.1f, 0.01f, visor);
    for (float sx : {-1.f, 1.f}) {
      X.beam(v3(sx * 0.21f, 1.28f, -0.2f), v3(sx * 0.27f, 1.1f, 0.12f), 0.1f, jacket); X.beam(v3(sx * 0.27f, 1.1f, 0.12f), v3(sx * 0.28f, 1.04f, 0.36f), 0.09f, jacket);
      X.beam(v3(sx * 0.12f, 0.8f, -0.26f), v3(sx * 0.16f, 0.78f, 0.12f), 0.15f, trousers); X.beam(v3(sx * 0.16f, 0.78f, 0.12f), v3(sx * 0.15f, 0.36f, 0.16f), 0.12f, trousers);
      X.box(sx * 0.15f, 0.345f, 0.21f, 0.1f, 0.08f, 0.26f, {hex(0x0c0c0d), 0.7f});
    }
  }
}

// a route bus: white with a green waist, a lit saloon behind the window band, the door on the kerb (left) side
void busBody(const Tx &X, const Scene &S) {
  const Surf white{hex(0xffffff), 0.42f, MAT_CARPAINT}, green{hex(0x1a8a5a), 0.45f}, dark{hex(0x0c0d10), 0.25f}, glass{hex(0x0a0d12), 0.07f}, under{hex(0x18191c), 0.85f};
  const Surf glow{hex(0xdfe6ea), 0.6f, MAT_PLAIN, hex(0xe8f2ff), 1.0f}, seatS{hex(0x1d4f8a), 0.9f, MAT_PLAIN, hex(0x1d4f8a), 0.35f}, head{hex(0x1a1612), 0.9f, MAT_PLAIN, hex(0x1a1612), 0.2f};
  const float L = 10.4f, W = 2.48f, y0 = 0.42f, yw0 = 1.5f, yw1 = 2.55f, y1 = 3.08f, hl = L / 2, hw = W / 2;
  X.box(0, (y0 + yw0) / 2, 0, W, yw0 - y0, L, white); X.box(0, (yw1 + y1) / 2, 0, W, y1 - yw1, L, white);
  X.box(0, y1 + 0.1f, -0.6f, W - 0.5f, 0.2f, L - 2.4f, {hex(0xd8dad8), 0.6f});
  for (float sx : {-1.f, 1.f}) { X.box(sx * (hw + 0.004f), 1.2f, 0, 0.01f, 0.2f, L - 0.02f, green); X.box(sx * (hw + 0.004f), 1.03f, 0, 0.01f, 0.05f, L - 0.02f, {hex(0x1d4fa0), 0.45f}); }
  // the saloon: a lit box seen through the window openings, rows of seat backs and a few heads against it
  X.box(0, (yw0 + yw1) / 2, -0.3f, W - 0.5f, yw1 - yw0, L - 1.8f, glow);
  X.box(0, yw0 + 0.02f, 0, W - 0.06f, 0.04f, L - 0.1f, {hex(0x2a2c30), 0.6f}); X.box(0, yw1 - 0.02f, 0, W - 0.06f, 0.04f, L - 0.1f, {hex(0xe8ecf0), 0.5f, MAT_PLAIN, hex(0xf0f6ff), 2.5f});
  for (float z = -hl + 0.5f; z < hl - 1.2f; z += 1.42f) for (float sx : {-1.f, 1.f}) X.box(sx * (hw - 0.03f), (yw0 + yw1) / 2, z, 0.06f, yw1 - yw0, 0.14f, white);   // pillars
  for (float sx : {-1.f, 1.f}) for (float sz : {-1.f, 1.f}) X.box(sx * (hw - 0.03f), (yw0 + yw1) / 2, sz * (hl - 0.06f), 0.06f, yw1 - yw0, 0.12f, white);
  { uint32_t h = 2166136261u; int k = 0;
    for (float z = -hl + 1.1f; z < hl - 2.6f; z += 0.85f, k++) for (float sx : {-1.f, 1.f}) {
      h = (h ^ uint32_t(k * 2 + (sx > 0))) * 16777619u;
      if (sx < 0 && fabsf(z + 0.3f) < 0.9f) continue;                                                 // the middle door
      X.box(sx * (hw - 0.22f), yw0 + 0.3f, z, 0.1f, 0.6f, 0.42f, seatS);
      if ((h >> 9) % 5 < 2) X.box(sx * (hw - 0.3f), yw0 + 0.7f, z + 0.2f, 0.2f, 0.24f, 0.2f, head);
    } }
  // doors on the left (+x is the kerb side for a vehicle heading +z)
  for (float dz : {hl - 1.35f, -0.3f}) { X.box(hw + 0.006f, 1.55f, dz, 0.012f, 2.0f, 1.1f, dark); X.box(hw + 0.014f, 1.9f, dz, 0.006f, 1.1f, 0.9f, glass); X.box(hw + 0.016f, 1.55f, dz, 0.01f, 2.0f, 0.03f, {hex(0x55585c), 0.4f, MAT_METAL}); }
  // front: deep windscreen, the destination display over it, lamps and bumper
  X.box(0, 2.0f, hl + 0.004f, W - 0.24f, 1.25f, 0.012f, glass); X.box(0, 2.84f, hl + 0.004f, W - 0.3f, 0.36f, 0.012f, dark);
  if (!S.townSigns.empty()) { UVRect r = S.townSigns[0]; float u0 = r.u0 + (r.u1 - r.u0) * 0.56f; r.u0 = u0; X.sign(0, 2.84f, hl + 0.012f, 1.1f, 0.26f, r, 1.8f); }
  X.box(0, 0.62f, hl + 0.03f, W, 0.3f, 0.1f, under);
  for (float sx : {-1.f, 1.f}) { X.box(sx * 0.9f, 0.98f, hl + 0.006f, 0.34f, 0.16f, 0.012f, {hex(0x606468), 0.2f, MAT_METAL}); X.box(sx * (hw + 0.18f), 2.35f, hl - 0.1f, 0.3f, 0.03f, 0.03f, dark); X.box(sx * (hw + 0.32f), 2.2f, hl - 0.1f, 0.05f, 0.34f, 0.18f, dark); }
  // back
  X.box(0, 2.0f, -hl - 0.004f, W - 0.5f, 0.9f, 0.012f, glass); X.box(0, 0.62f, -hl - 0.03f, W, 0.3f, 0.1f, under);
  for (float sx : {-1.f, 1.f}) X.box(sx * 0.95f, 1.1f, -hl - 0.006f, 0.22f, 0.4f, 0.012f, {hex(0x400404), 0.3f, MAT_PLAIN, hex(0xff1408), 1.2f});
  X.box(0, 0.5f, 0, W - 0.3f, 0.3f, L - 0.6f, under);
  for (float z : {3.3f, -2.7f}) for (float sx : {-1.f, 1.f}) X.box(sx * (hw - 0.14f), 0.62f, z, 0.3f, 0.62f, 1.25f, under);   // wheel arches
}

void bench(const Tx &X) {
  const Surf wood{hex(0x6a4a30), 0.8f, MAT_WOOD}, iron{hex(0x2a2c30), 0.5f, MAT_METAL};
  for (float z : {-0.14f, 0.f, 0.14f}) X.box(0, 0.44f, z, 1.6f, 0.035f, 0.11f, wood);
  for (float y : {0.66f, 0.8f}) X.box(0, y, -0.23f, 1.6f, 0.1f, 0.03f, wood);
  for (float sx : {-0.7f, 0.7f}) { X.box(sx, 0.22f, 0, 0.05f, 0.44f, 0.4f, iron); X.box(sx, 0.64f, -0.23f, 0.05f, 0.44f, 0.04f, iron); }
}

void cat(const Tx &X, uint32_t furCol, bool loaf) {   // sitting upright, or tucked up like a loaf
  const Surf fur{hex(furCol), 0.95f}, eye{hex(0x202010), 0.2f, MAT_PLAIN, hex(0xc8ff60), 2.2f};
  if (loaf) { X.box(0, 0.09f, 0, 0.18f, 0.17f, 0.36f, fur); X.box(0, 0.2f, 0.17f, 0.14f, 0.13f, 0.13f, fur); }
  else { X.box(0, 0.11f, -0.03f, 0.18f, 0.22f, 0.26f, fur); X.box(0, 0.26f, 0.05f, 0.15f, 0.2f, 0.14f, fur); X.box(0, 0.42f, 0.09f, 0.14f, 0.13f, 0.13f, fur); }
  float hy = loaf ? 0.2f : 0.42f, hz = loaf ? 0.17f : 0.09f;
  for (float sx : {-0.045f, 0.045f}) { X.box(sx, hy + 0.085f, hz - 0.01f, 0.04f, 0.055f, 0.03f, fur); X.box(sx * 0.75f, hy + 0.012f, hz + 0.066f, 0.022f, 0.02f, 0.004f, eye); }
  X.beam(v3(0.04f, 0.03f, -0.15f), v3(0.16f, 0.03f, loaf ? 0.02f : -0.32f), 0.04f, fur);
}

struct Near { const NetEdge *e = nullptr; size_t i = 0; float d = 1e9f; };
Near nearRoad(const Scene &S, float x, float z, int cls = -1) {
  Near n;
  for (auto &e : S.edges) { if (cls >= 0 && e.cls != cls) continue; for (size_t i = 0; i < e.pts.size(); i++) { float d = hypotf(e.pts[i].x - x, e.pts[i].z - z); if (d < n.d) { n.d = d; n.e = &e; n.i = i; } } }
  return n;
}
bool kerbClear(const Scene &S, float x, float z, float r) {   // no parked car, junction or bridge within r
  for (auto &pk : S.parking) if (hypotf(pk.x - x, pk.y - z) < r) return false;
  for (auto &n : S.nodes) if (hypotf(n.x - x, n.z - z) < n.r + r + 3) return false;
  return bridgeY(x) < 0.01f && S.hillAt(x, z) < 0.3f && fabsf(x - RAIL_X) > 22;
}
}  // namespace

// ================================================================== moving meshes
void buildPlaceMeshes(Scene &S, TownMeshes &M) {
  Tx X{S, I4};
  auto brush = [&](const Tx &B, float len) {   // a column of bristles round a shaft along local y
    B.box(0, len / 2, 0, 0.1f, len, 0.1f, {hex(0x2a2c30), 0.5f, MAT_METAL});
    for (int k = 0; k < 22; k++) {
      float a = k * 2 * PI / 22, r = 0.3f + 0.07f * float((k * 7) % 5) / 4, c = cosf(a), s = sinf(a);
      Surf f{hex(k % 3 == 0 ? 0xf0f4f8 : k % 3 == 1 ? 0x2a7ad8 : 0x1d5ab0), 0.9f};
      quad(S, B.P(c * 0.05f, 0.04f, s * 0.05f), B.P(c * r, 0.04f, s * r), B.P(c * r, len - 0.04f, s * r), B.P(c * 0.05f, len - 0.04f, s * 0.05f), B.D(-s, 0, c), f);
    }
  };
  { Range g(S, M.brushV); brush(X, 2.3f); }
  { Range g(S, M.brushH); brush(Tx{S, T(v3(-1.15f, 0, 0)) * RZ(-PI / 2)}, 2.3f); }   // lying along x, centred
  { Range g(S, M.cube); X.box(0, 0, 0, 1, 1, 1, {hex(0xffffff), 0.7f}); }
  { Range g(S, M.nozzle);   // the pump's nozzle: grip toward -z, spout toward +z
    X.box(0, 0, -0.06f, 0.06f, 0.16f, 0.12f, {hex(0xd82020), 0.5f}); X.box(0, 0.05f, 0.06f, 0.05f, 0.05f, 0.14f, {hex(0x2a2c30), 0.5f}); X.beam(v3(0, 0.05f, 0.1f), v3(0, 0, 0.3f), 0.03f, {hex(0xa8acb0), 0.3f, MAT_METAL}); }
  { Range g(S, M.taxiLamp); X.box(0, 0.06f, 0, 0.34f, 0.12f, 0.14f, {hex(0x4a4a40), 0.4f, MAT_PLAIN, hex(0xe8ffd0), 2.2f}); }
  for (int k = 0; k < 3; k++) {   // a bird, pure white (the instance tint makes it a crow or a pigeon): standing, wings up, wings down
    Range g(S, M.bird[k]);
    const Surf w{hex(0xffffff), 0.9f}, beak{hex(0x3a3428), 0.6f};
    X.box(0, 0.1f, 0, 0.1f, 0.1f, 0.2f, w); X.box(0, 0.17f, 0.11f, 0.07f, 0.08f, 0.08f, w); X.box(0, 0.165f, 0.17f, 0.025f, 0.025f, 0.05f, beak); X.box(0, 0.1f, -0.15f, 0.07f, 0.025f, 0.12f, w);
    if (k == 0) { for (float sx : {-0.025f, 0.025f}) X.box(sx, 0.025f, 0, 0.012f, 0.05f, 0.012f, beak); continue; }
    float up = k == 1 ? 0.14f : -0.1f;
    for (float sx : {-1.f, 1.f}) quad(S, v3(sx * 0.05f, 0.13f, 0.08f), v3(sx * 0.36f, 0.13f + up, 0.03f), v3(sx * 0.34f, 0.13f + up, -0.1f), v3(sx * 0.05f, 0.13f, -0.08f), v3(0, 1, 0), w);
  }
  // the scooter and the bus join the traffic's models
  {
    CarModel c{};
    { Range g(S, c.body); scooter(X, true, true, 0xffffff, false); }
    { Range g(S, c.wheel); cylX(S, v3(0, 0, 0), 0.22f, 0.1f, 14, {hex(0x101011), 0.9f, MAT_TYRE}, {hex(0x55585c), 0.4f, MAT_METAL}); }
    c.L = 1.85f; c.W = 0.72f; c.wheelR = 0.22f; c.zF = 0.62f; c.zR = -0.6f; c.track = 0; c.tireW = 0.1f; c.type = 0;
    c.head[0] = 0; c.head[1] = 0.94f; c.head[2] = 0.48f; c.tail[0] = 0; c.tail[1] = 0.6f; c.tail[2] = -0.82f;
    M.scooter = int(S.npcCars.size()); S.npcCars.push_back(c);
  }
  {
    CarModel c{};
    { Range g(S, c.body); busBody(X, S); }
    { Range g(S, c.wheel); cylX(S, v3(0, 0, 0), 0.48f, 0.3f, 16, {hex(0x101011), 0.9f, MAT_TYRE}, {hex(0x8a8d90), 0.4f, MAT_METAL}); }
    c.L = 10.4f; c.W = 2.48f; c.wheelR = 0.48f; c.zF = 3.3f; c.zR = -2.7f; c.track = 1.03f; c.tireW = 0.3f; c.type = 0;
    c.head[0] = 0.9f; c.head[1] = 0.98f; c.head[2] = 5.22f; c.tail[0] = 0.95f; c.tail[1] = 1.1f; c.tail[2] = -5.22f;
    M.bus = int(S.npcCars.size()); S.npcCars.push_back(c);
  }
}

// ================================================================== static pieces of the town
void buildPlaces(Scene &S) {
  RNG R(52525);
  Tx X{S, I4};
  const Surf conc{hex(0x6a6862), 0.9f, MAT_WALK}, concD{hex(0x77756f), 0.9f}, steel{hex(0xa8acb0), 0.4f, MAT_METAL}, iron{hex(0x2a2c30), 0.5f, MAT_METAL}, paint{hex(0xe4e2da), 0.6f, MAT_PAINT};
  const Surf black{hex(0x0b0c0e), 0.5f}, whiteP{hex(0xe8e8e4), 0.5f};
  std::vector<Scene::Place> made;
  auto ground = [&](float x, float z) { return S.height(x, z); };

  // ---------- the railway leaves the town through a cut-and-cover tunnel into the hillside ----------
  {
    float zp = 0;
    for (float z = 0; z < S.z1 + 300; z += 1) if (S.hillAt(RAIL_X, z) > 0.03f) { zp = z - 6; break; }
    if (zp > 0) {
      float zEnd = zp;
      for (float z = zp; z < zp + 300; z += 2) { zEnd = z; if (S.hillAt(RAIL_X, z) > 9.2f) break; }
      float len = zEnd - zp + 4, zm = zp + len / 2;
      for (float sx : {-1.f, 1.f}) { X.box(RAIL_X + sx * 7.3f, 4.1f, zp + 0.6f, 3.4f, 8.2f, 1.2f, concD); X.box(RAIL_X + sx * 6.0f, 3.7f, zm, 0.7f, 7.4f, len, concD); }
      X.box(RAIL_X, 7.6f, zp + 0.6f, 18.f, 1.4f, 1.2f, concD); X.box(RAIL_X, 7.65f, zm, 12.7f, 0.7f, len, concD);
      X.box(RAIL_X, 8.36f, zp + 0.6f, 18.4f, 0.14f, 1.5f, {hex(0x55524e), 0.9f});
      X.box(RAIL_X, 3.45f, zp + 8, 11.3f, 6.9f, 0.1f, {hex(0x020203), 1.f});                           // the dark beyond
      for (float sx : {-1.f, 1.f}) X.box(RAIL_X + sx * 5.63f, 3.45f, zp + 4.6f, 0.04f, 6.9f, 6.8f, {hex(0x08090a), 1.f});
      X.box(RAIL_X, 6.88f, zp + 4.6f, 11.3f, 0.04f, 6.8f, {hex(0x08090a), 1.f});
      X.box(RAIL_X, 7.3f, zp - 0.02f, 2.2f, 0.5f, 0.04f, {hex(0x1c4fb0), 0.5f});                       // the tunnel's name plate
    }
  }
  // ---------- Central Station: platforms brought out to the trains, name boards, benches, lights ----------
  for (float sx : {-1.f, 1.f}) {
    float xe = RAIL_X + sx * 3.86f;   // the platform edge (the train's side is at 3.65)
    X.box(RAIL_X + sx * 4.95f, 0.55f, STATION_Z, 2.18f, 1.1f, 150, conc);
    X.box(xe + sx * 0.12f, 1.104f, STATION_Z, 0.1f, 0.01f, 150, paint);
    for (float z = STATION_Z - 74.8f; z < STATION_Z + 74.5f; z += 0.6f) X.box(xe + sx * 0.85f, 1.106f, z + 0.2f, 0.3f, 0.012f, 0.4f, {hex(0xd8b018), 0.75f});   // tactile paving
    for (float z = STATION_Z - 60; z <= STATION_Z + 60; z += 24) {
      float bx = RAIL_X + sx * 8.55f, w = 2.6f, h = 0.65f;
      X.box(bx, 2.75f, z, 0.08f, h + 0.12f, w + 0.12f, {hex(0x1a1c20), 0.5f});
      for (float e : {-1.f, 1.f}) X.box(bx, 1.75f, z + e * 1.1f, 0.07f, 1.3f, 0.07f, steel);
      if (S.townSigns.size() > 1) { Tx B{S, T(v3(bx - sx * 0.045f, 2.75f, z)) * RY(sx > 0 ? -PI / 2 : PI / 2)}; B.sign(0, 0, 0, std::min(w, h * S.townSigns[1].aspect), h, S.townSigns[1], 1.1f); }
      addLight(S, v3(RAIL_X + sx * 6.6f, 4.3f, z + 12), 15.f, hex(0xe4f0ff), 150.f);
      Tx Bn{S, T(v3(RAIL_X + sx * 8.2f, 1.1f, z + 6)) * RY(sx > 0 ? -PI / 2 : PI / 2)}; bench(Bn);
    }
    for (float z = STATION_Z - 70; z <= STATION_Z + 70; z += 10) X.box(RAIL_X + sx * 6.9f, 4.52f, z, 0.9f, 0.05f, 2.4f, {hex(0xe8ecf0), 0.4f, MAT_PLAIN, hex(0xeaf4ff), 2.6f});   // lights under the canopy
  }
  // ---------- level crossings: the direction indicator under each pair of lamps ----------
  for (auto &c : S.crossings) for (int k = 0; k < 4; k++) {
    float sgn = k < 2 ? -1.f : 1.f;
    V3 f = v3(c.tx * sgn, 0, c.tz * sgn), p = v3(c.arm[k].x + f.x * 0.22f, c.arm[k].y - 1.02f, c.arm[k].z + f.z * 0.22f);
    Tx B{S, T(p) * RY(atan2f(f.x, f.z))};
    B.box(0, 1.93f, 0.085f, 0.86f, 0.3f, 0.03f, black);
    B.box(0, 1.93f, 0.1f, 0.01f, 0.26f, 0.006f, {hex(0x3a3d40), 0.5f});
    B.box(0, 2.11f, 0.09f, 0.9f, 0.05f, 0.1f, black);                                                 // hood
  }
  // ---------- station forecourts: paving, the taxi rank, bicycle parks ----------
  struct Hall { float wall, sgn; } halls[2] = {{-25.f, -1.f}, {97.f, 1.f}};   // the outer wall of each hall, and which way it faces
  for (auto &h : halls) {
    Near n = nearRoad(S, h.wall + h.sgn * 22, STATION_Z);
    if (!n.e) continue;
    float kerbX = n.e->pts[n.i].x - h.sgn * (n.e->w / 2 + n.e->walk);     // back of the pavement on the station's side
    float depth = fabsf(kerbX - h.wall);
    if (depth < 6 || depth > 40) continue;
    float x0 = std::min(kerbX, h.wall), x1 = std::max(kerbX, h.wall) + 0.0f;
    quad(S, v3(x0 - 2, 0.035f, STATION_Z + 15), v3(x1, 0.035f, STATION_Z + 15), v3(x1, 0.035f, STATION_Z - 15), v3(x0 - 2, 0.035f, STATION_Z - 15), v3(0, 1, 0), {hex(0x77756f), 0.85f, MAT_WALK});
    quad(S, v3(x0 - 2, 0.035f, STATION_Z - 15), v3(x1, 0.035f, STATION_Z - 15), v3(x1, 0.035f, STATION_Z + 15), v3(x0 - 2, 0.035f, STATION_Z + 15), v3(0, 1, 0), {hex(0x77756f), 0.85f, MAT_WALK});
    // bicycles in two rows against the hall, under a low shelter, either side of the doors
    for (float zs : {-1.f, 1.f}) {
      float zc = STATION_Z + zs * 9.5f, bxp = h.wall + h.sgn * 1.25f;
      X.box(h.wall + h.sgn * 1.3f, 2.3f, zc, 2.5f, 0.06f, 9.4f, {hex(0x8a8f93), 0.5f, MAT_METAL});
      for (float e : {-4.5f, 0.f, 4.5f}) { X.box(h.wall + h.sgn * 2.45f, 1.15f, zc + e, 0.07f, 2.3f, 0.07f, steel); S.posts.push_back(v3(h.wall + h.sgn * 2.45f, zc + e, 0.08f)); }
      X.box(h.wall + h.sgn * 0.75f, 0.32f, zc, 0.04f, 0.04f, 9.0f, steel);
      X.box(h.wall + h.sgn * 1.3f, 2.24f, zc, 0.2f, 0.03f, 8.6f, {hex(0xe8ecf0), 0.4f, MAT_PLAIN, hex(0xeaf4ff), 1.6f});
      addLight(S, v3(h.wall + h.sgn * 1.6f, 2.0f, zc), 8.f, hex(0xe4f0ff), 40.f);
      for (float z = zc - 4.3f; z <= zc + 4.3f; z += 0.52f) {
        if (R.chance(0.22f)) continue;
        float yaw = (h.sgn > 0 ? -PI / 2 : PI / 2) + R.range(-0.08f, 0.08f);
        Tx B{S, T(v3(bxp + R.range(-0.08f, 0.08f), 0.035f, z)) * RY(yaw) * RZ(R.range(0.08f, 0.16f))};
        BrkScope bk(S, BK_BIKE, yaw);   // (crash.h: each one can be knocked over)
        if (R.chance(0.1f)) { Tx Sc{S, T(v3(bxp + h.sgn * 0.1f, 0.035f, z)) * RY(yaw) * RZ(0.14f)}; scooter(Sc, false, false, R.pick(BIKE_COL), true); z += 0.3f; }
        else bicycle(B, R.pick(BIKE_COL), R.chance(0.75f));
      }
    }
    made.push_back({PL_BIRDS, h.wall + h.sgn * depth * 0.55f, STATION_Z + 3, 0, 0, 7});
    if (h.sgn < 0) {
      // the rank: four cabs nose to tail along the forecourt's edge, facing the way the near lane runs
      float tx = kerbX - h.sgn * 0.0f + (h.sgn < 0 ? 2.6f : -2.6f), yaw = h.sgn < 0 ? 0.f : PI;   // (left-hand traffic: the lane beside a kerb to its east runs toward +z)
      for (int k = 0; k < 4; k++) made.push_back({PL_TAXI, tx, STATION_Z + 9.5f - k * 5.6f, yaw, float(k), 0});
      for (float e : {-1.35f, 1.35f}) X.box(tx + e, 0.042f, STATION_Z - 1.5f, 0.12f, 0.008f, 24.5f, paint);
      for (int k = 0; k <= 4; k++) X.box(tx, 0.042f, STATION_Z + 12.4f - k * 5.6f, 2.7f, 0.008f, 0.12f, paint);
      float sx = tx + 1.9f, sz = STATION_Z + 13.4f;
      brkBegin(S, BK_SIGN, v3(sx, 1.5f, sz), 0, 0.06f, 1.5f, 0.06f);   // (crash.h)
      X.box(sx, 1.5f, sz, 0.09f, 3.0f, 0.09f, steel); S.posts.push_back(v3(sx, sz, 0.08f));
      X.box(sx, 2.75f, sz, 0.1f, 0.5f, 1.9f, {hex(0x1c4fb0), 0.5f});
      if (S.townSigns.size() > 2) for (float e : {-1.f, 1.f}) { Tx B{S, T(v3(sx + e * 0.055f, 2.75f, sz)) * RY(e * PI / 2)}; B.sign(0, 0, 0, 1.8f, 1.8f / S.townSigns[2].aspect, S.townSigns[2], 1.2f); }
      brkEnd();
      addLight(S, v3(tx, 3.2f, STATION_Z), 12.f, hex(0xe4f0ff), 70.f);
    }
  }
  // ---------- convenience stores: a marked bay at the kerb, bicycles and a scooter by the door ----------
  int storeN = 0;
  for (size_t pi = 0, pn = S.places.size(); pi < pn; pi++) {
    const Scene::Place L = S.places[pi];
    if (L.kind != PL_STORE) continue;
    storeN++;
    Tx W{S, T(v3(L.x, 0, L.z)) * RY(L.rot)};
    float fz = L.d / 2;
    for (int k = R.irange(1, 4), i = 0; i < k; i++) {
      Tx B{S, W.m * T(v3(-L.w / 2 + 1.9f + i * 0.55f, 0.16f, fz + 1.0f)) * RY(PI + R.range(-0.1f, 0.1f)) * RZ(R.range(0.08f, 0.16f))};
      BrkScope bk(S, BK_BIKE, L.rot);   // (crash.h)
      if (i == 0 && R.chance(0.35f)) scooter(B, false, R.chance(0.5f), R.pick(BIKE_COL), true); else bicycle(B, R.pick(BIKE_COL), R.chance(0.7f));
    }
    V3 front = W.P(0, 0, fz + 5.5f);
    Near n = nearRoad(S, front.x, front.z);
    if (!n.e || n.d > 16 || n.e->pts.size() < 12) continue;
    const RoadSample &q = n.e->pts[n.i];
    V3 t = v3(q.tx, 0, q.tz), sd = v3(q.tz, 0, -q.tx);
    float side = simd_dot(sd, v3(L.x - q.x, 0, L.z - q.z)) > 0 ? 1.f : -1.f;
    float along = clampf(simd_dot(t, v3(L.x - q.x, 0, L.z - q.z)), -3, 3);
    V3 c = v3(q.x, 0, q.z) + t * along + sd * (side * (n.e->w / 2 - 1.25f));
    if (!kerbClear(S, c.x, c.z, 7.5f)) continue;
    float yaw = atan2f(t.x * side, t.z * side);   // the direction the kerb lane runs
    Tx B{S, T(v3(c.x, ground(c.x, c.z) + 0.022f, c.z)) * RY(yaw)};
    for (float e : {-1.f, 1.f}) { B.box(e * 1.2f, 0, 0, 0.1f, 0.008f, 6.0f, paint); B.box(0, 0, e * 3.0f, 2.5f, 0.008f, 0.1f, paint); }
    for (float z = -2.4f; z <= 2.4f; z += 1.2f) B.box(0, 0, z, 0.9f, 0.008f, 0.1f, paint);   // hatching: a waiting bay
    made.push_back({PL_BAY, c.x, c.z, yaw, 1.3f, 3.1f});
    if (storeN % 3 == 0) { V3 bp = W.P(L.w / 2 - 3.5f, 0, fz + 2.6f); made.push_back({PL_BIRDS, bp.x, bp.z, 1, 0, 5}); }
  }
  // ---------- bus stops along the avenues (and one outside the station) ----------
  {
    int made0 = 0, ei = 0;
    auto busStop = [&](const NetEdge &e, size_t i, float side) {
      const RoadSample &q = e.pts[i];
      V3 t = v3(q.tx, 0, q.tz) * side, left = v3(t.z, 0, -t.x);   // side -1: the stop serves traffic running B to A
      V3 kerb = v3(q.x, 0, q.z) + left * (e.w / 2), stop = v3(q.x, 0, q.z) + left * (e.w / 2 - 1.7f);
      if (!kerbClear(S, kerb.x, kerb.z, 9) || (S.expressY > 0 && fabsf(q.z - S.expressZ) < 14)) return false;
      for (auto &cz : S.clearZones) if (hypotf(kerb.x - cz.x, kerb.z - cz.y) < cz.z + 6) return false;
      float yaw = atan2f(t.x, t.z), gy = ground(kerb.x, kerb.z) + 0.16f;
      Tx B{S, T(v3(kerb.x, gy, kerb.z)) * RY(yaw)};   // local +x: away from the road, +z: the way the bus is going
      // the pole with its round sign and timetable, then a shelter with a bench
      brkBegin(S, BK_SIGN, B.P(0.5f, 1.3f, 3.2f), yaw, 0.05f, 1.3f, 0.05f);   // (crash.h: the stop's pole, then the shelter, are pieces a car can knock down)
      B.box(0.5f, 1.3f, 3.2f, 0.07f, 2.6f, 0.07f, steel); B.wheel(v3(0.5f, 2.45f, 3.2f), 0.3f, 0.05f, 14, whiteP, {hex(0x1c6a3a), 0.5f, MAT_PLAIN, hex(0x1c6a3a), 0.25f});
      B.box(0.5f, 1.6f, 3.2f, 0.05f, 0.6f, 0.4f, whiteP);
      brkBegin(S, BK_SHELTER, yaw);
      { V3 p = B.P(0.5f, 0, 3.2f); S.posts.push_back(v3(p.x, p.z, 0.08f)); }
      float sw = std::min(1.5f, e.walk - 1.5f);
      for (float z : {-2.f, 2.f}) { B.box(0.9f + sw, 1.2f, z, 0.07f, 2.4f, 0.07f, iron); V3 p = B.P(0.9f + sw, 0, z); S.posts.push_back(v3(p.x, p.z, 0.08f)); }
      B.box(0.9f + sw, 1.35f, 0, 0.03f, 1.9f, 3.9f, {hex(0x1a2a30), 0.15f, MAT_GLASS});
      B.box(0.75f + sw / 2, 2.44f, 0, sw + 0.7f, 0.07f, 4.4f, {hex(0x3a3d42), 0.5f, MAT_METAL});
      B.box(0.75f + sw / 2, 2.39f, 0, 0.16f, 0.03f, 3.6f, {hex(0xe8ecf0), 0.4f, MAT_PLAIN, hex(0xeaf4ff), 2.2f});
      if (S.townSigns.size() > 3) { Tx Sg{S, B.m * T(v3(0.45f, 2.62f, 0)) * RY(-PI / 2)}; Sg.sign(0, 0, 0, 1.9f, 1.9f / S.townSigns[3].aspect, S.townSigns[3], 1.0f); Sg.box(0, 0, -0.02f, 2.0f, 0.44f, 0.03f, whiteP); }
      { Tx Bn{S, B.m * T(v3(0.62f + sw, 0, 0)) * RY(-PI / 2)}; bench(Bn); }
      brkEnd();
      addLight(S, B.P(0.8f, 2.1f, 0), 7.f, hex(0xe4f0ff), 34.f);
      made.push_back({PL_BUSSTOP, stop.x, stop.z, yaw, 0, 0});
      if (made0 % 3 == 1) { V3 bp = B.P(1.6f, 0, -4.5f); made.push_back({PL_BIRDS, bp.x, bp.z, made0 % 2 ? 1.f : 0.f, 0, 4}); }
      made0++;
      return true;
    };
    { Near n = nearRoad(S, 119, STATION_Z - 34, 0); if (n.e && n.d < 20) { V3 sd = v3(n.e->pts[n.i].tz, 0, -n.e->pts[n.i].tx); busStop(*n.e, n.i, sd.x < 0 ? 1.f : -1.f); } }   // on the station's side of the avenue
    for (auto &e : S.edges) {
      if (e.cls != 0 || e.pts.size() < 56) continue;
      if (ei++ % 2) continue;
      busStop(e, e.pts.size() * 2 / 5, 1); busStop(e, e.pts.size() * 3 / 5, -1);
      if (made0 > 40) break;
    }
  }
  // ---------- shops that have closed for the night: the roller shutter is down ----------
  for (auto &L : S.places) {
    if (L.kind != PL_SHOPFRONT) continue;
    Tx W{S, T(v3(L.x, 0, L.z)) * RY(L.rot)};
    float g = R.range(0.42f, 0.6f); Col c{g, g * 1.01f, g * 1.03f};
    for (float y = 0.2f; y < L.d + 0.1f; y += 0.105f) W.box(0, y, 0.012f, L.w, 0.05f, 0.02f, {c, 0.45f, MAT_METAL});
    W.box(0, 0.09f, 0.02f, L.w, 0.14f, 0.05f, {hex(0x4a4d52), 0.5f, MAT_METAL});
    W.box(0, L.d + 0.24f, 0.07f, L.w + 0.1f, 0.26f, 0.2f, {hex(0x6a6d70), 0.5f, MAT_METAL});
    for (float x = -L.w / 2; x <= L.w / 2 + 0.01f; x += L.w / std::max(1.f, floorf(L.w / 2.8f))) W.box(x, L.d / 2 + 0.1f, 0.03f, 0.07f, L.d, 0.06f, {hex(0x55585c), 0.5f, MAT_METAL});
    if (R.chance(0.3f)) W.box(R.range(-L.w / 3, L.w / 3), 1.35f, 0.04f, 0.42f, 0.6f, 0.005f, {hex(0xe8e4d8), 0.8f});   // a notice taped to it
  }
  // ---------- cats on walls ----------
  for (auto &L : S.places) {
    if (L.kind != PL_CAT) continue;
    static const uint32_t FUR[] = {0x1a1a1c, 0xd8d4cc, 0xb8742a, 0x77756f, 0x3a3028};
    Tx C{S, T(v3(L.x, L.w, L.z)) * RY(L.rot)}; cat(C, FUR[size_t(fabsf(L.x) * 3 + fabsf(L.z)) % 5], L.d > 0.5f);
  }
  S.places.insert(S.places.end(), made.begin(), made.end());
  if (getenv("NS_STATS") || getenv("NS_DEBUG")) {
    int n[9] = {0}; for (auto &p : S.places) n[std::min(8, p.kind)]++;
    fprintf(stderr, "places: %d pumps, %d car washes, %d stores (%d with a bay), %d bus stops, %d shuttered shops, %d taxis, %d flocks, %d cats\n", n[0], n[1], n[2], n[5], n[3], n[4], n[6], n[7], n[8]);
    for (auto &p : S.places) if (p.kind == PL_WASH || p.kind == PL_BAY || p.kind == PL_BUSSTOP) fprintf(stderr, "  %s at %.0f %.0f yaw %.2f\n", p.kind == PL_WASH ? "car wash" : p.kind == PL_BAY ? "store bay" : "bus stop", p.x, p.z, p.rot);
    for (auto &p : S.places) if (p.kind == PL_PUMP) fprintf(stderr, "  pump at %.1f %.1f\n", p.x, p.z);
  }
}

// ================================================================== the parts that run
static const TownMeshes &MS() { return townMeshes(); }
static const char *CARDS[][2] = {{"HOT COFFEE", "\xC2\xA5" "150  \xC2\xB7  into the cup holder"}, {"ONIGIRI & GREEN TEA", "\xC2\xA5" "280  \xC2\xB7  salmon, still warm"}, {"NIKUMAN", "\xC2\xA5" "180  \xC2\xB7  straight from the steamer"},
                                 {"CANNED COFFEE", "\xC2\xA5" "130  \xC2\xB7  hot from the cabinet"}, {"KARAAGE & COLA", "\xC2\xA5" "360  \xC2\xB7  for the road"}, {"MELON PAN", "\xC2\xA5" "140  \xC2\xB7  and a milk tea"}};
const float TANK = 60.f;   // litres

void initPlaces(Town &W) {
  const Scene &S = W.S;
  static const uint32_t CAB[] = {0x101012, 0x0f3a2a, 0xe8b800, 0x101012};
  for (auto &p : S.places) {
    float gy = S.height(p.x, p.z);
    if (p.kind == PL_PUMP) W.pumps.push_back({v3(p.x, gy + 0.16f, p.z), p.rot});
    else if (p.kind == PL_WASH) { Town::Wash w; w.c = v3(p.x, gy + 0.165f, p.z); w.rot = p.rot; w.hw = p.w; w.hl = p.d; W.washes.push_back(w); }
    else if (p.kind == PL_BAY) W.bays.push_back({v3(p.x, gy, p.z), p.rot, p.w, p.d});
    else if (p.kind == PL_BUSSTOP) W.stops.push_back({v3(p.x, gy, p.z), p.rot});
    else if (p.kind == PL_TAXI) { Col c = hex(CAB[size_t(p.w) % 4]); W.taxis.push_back({v3(p.x, gy + 0.04f, p.z), p.rot, simd_make_float4(c.r, c.g, c.b, 1)}); }
    else if (p.kind == PL_BIRDS) {
      Town::Flock f; f.c = v3(p.x, gy + (S.hillAt(p.x, p.z) > 0.3f ? 0 : 0.0f), p.z); f.crows = p.rot > 0.5f;
      for (int k = 0; k < int(p.d); k++) { Town::Bird b; float a = frange(0, 6.28f), r = frange(0.3f, 2.4f); b.home = f.c + v3(cosf(a) * r, 0, sinf(a) * r); b.p = b.home; b.yaw = frange(0, 6.28f); b.phase = frange(0, 9); f.birds.push_back(b); }
      W.flocks.push_back(f);
    }
  }
  if (const char *e = getenv("NS_FUEL")) W.fuel = clampf(float(atof(e)), 0, 1);
}

float Town::throttle(float fwd, float speed) const {
  if (fuel > 0) return fwd;
  return speed > 2.8f ? std::min(fwd, 0.f) : fwd * 0.28f;   // fumes: enough to creep to a pump
}

void Town::drive(const Player &p, float dt) {
  pl = p; hasPlayer = true; washed = false;
  V3 f = v3(sinf(p.yaw), 0, cosf(p.yaw));
  // ---- the tank ----
  float before = fuel;
  fuel = 1;   // the tank never runs down: running dry was an irritation, not a pleasure (the pumps are still there to pull up at)
  if (before > 0.15f && fuel <= 0.15f) say = "FUEL LOW";
  if (before > 0 && fuel <= 0) say = "OUT OF FUEL";
  stillT = p.speed < 1.f ? stillT + dt : 0;
  // ---- at a pump: stop beside it for a second and the attendant's nozzle goes in ----
  int near = -1; float bd = 3.9f;
  for (size_t i = 0; i < pumps.size(); i++) { float d = hypotf(pumps[i].p.x - p.pos.x, pumps[i].p.z - p.pos.z); if (d < bd) { bd = d; near = int(i); } }
  bool filling = near >= 0 && stillT > 1.f && (fuel < 0.999f || (litres >= 0 && nozzle > 0.5f));
  if (near != atPump && litres >= 0 && near < 0) { litres = -1; }
  if (filling) {
    if (litres < 0) { litres = 0; V3 sd = v3(f.z, 0, -f.x); hoseSide = simd_dot(sd, pumps[size_t(near)].p - p.pos) > 0 ? 1.f : -1.f; }
    atPump = near;
    nozzle = std::min(1.f, nozzle + dt / 0.9f);
    if (nozzle >= 1 && fuel < 1) { float add = std::min(1 - fuel, dt * 0.11f); fuel += add; litres += add * TANK; if (fuel >= 1) say = "FULL TANK"; }
  } else {
    nozzle = std::max(0.f, nozzle - dt / 0.7f);
    if (nozzle <= 0 && (near < 0 || p.speed > 1.5f)) { litres = -1; atPump = -1; }
  }
  // ---- car wash: drive through between the brushes ----
  for (auto &w : washes) {
    V3 rel = p.pos - w.c; float c = cosf(w.rot), s = sinf(w.rot), lx = rel.x * c - rel.z * s, lz = rel.x * s + rel.z * c;
    bool in = fabsf(lx) < w.hw + 0.25f && fabsf(lz) < w.hl + 1.2f;
    w.inside = in;
    if (in && fabsf(lz) < 1.2f && !w.done) { w.done = true; washed = true; say = "CAR WASHED"; if (getenv("NS_DEBUG")) fprintf(stderr, "car wash: through the brushes at %.0f %.0f, dirt cleared\n", w.c.x, w.c.z); }
    if (!in && fabsf(lz) > w.hl + 3) w.done = false;
  }
  // ---- parked in the bay outside a shop: a small card ----
  int bay = -1;
  for (size_t i = 0; i < bays.size(); i++) {
    V3 rel = p.pos - bays[i].c; float c = cosf(bays[i].yaw), s = sinf(bays[i].yaw), lx = rel.x * c - rel.z * s, lz = rel.x * s + rel.z * c;
    if (fabsf(lx) < bays[i].hw + 0.5f && fabsf(lz) < bays[i].hl) bay = int(i);
  }
  if (bay >= 0 && p.speed < 0.6f) bayT += dt; else bayT = 0;
  if (bay < 0) atBay = -1;
  if (bay >= 0 && bayT > 0.8f && atBay != bay) {
    atBay = bay;
    static int turn = 0; int k = (bay * 5 + turn++) % 6;
    card = CARDS[k][0]; cardSub = CARDS[k][1]; cardT = 5.5f;
    if (getenv("NS_DEBUG")) fprintf(stderr, "shop bay %d: %s\n", bay, card.c_str());
  }
  static const bool hold = getenv("NS_CARDHOLD") != nullptr;   // tests: the card stays up while the car is in the bay
  if (cardT > 0 && !(hold && bay >= 0)) { cardT -= dt; if (cardT <= 0 || (bay < 0 && cardT < 4.5f)) { cardT = 0; card.clear(); cardSub.clear(); } }
}

bool Town::testSpawn(simd_float3 &pos, float &yaw) const {
  const char *e = getenv("NS_PLACE");
  if (!e) return false;
  auto at = [&](V3 p, float y) { pos = v3(p.x, S.height(p.x, p.z) + 0.05f, p.z); yaw = y; return true; };
  int idx = 0; if (const char *c = strchr(e, ':')) idx = atoi(c + 1);
  if (!strncmp(e, "pump", 4) && !pumps.empty()) { const Pump &q = pumps[size_t(idx) % pumps.size()]; V3 a = v3(cosf(q.rot), 0, -sinf(q.rot)), n = v3(sinf(q.rot), 0, cosf(q.rot)); return at(q.p + n * 2.05f - a * 0.4f, atan2f(a.x, a.z)); }
  if (!strncmp(e, "wash", 4) && !washes.empty()) { const Wash &w = washes[size_t(idx) % washes.size()]; V3 n = v3(sinf(w.rot), 0, cosf(w.rot)); return at(w.c + n * (w.hl + 7.5f), w.rot + PI); }
  if (!strncmp(e, "store", 5) && !bays.empty()) { const Bay &b = bays[size_t(idx) % bays.size()]; return at(b.c, b.yaw); }
  if (!strncmp(e, "bus", 3) && !stops.empty()) { const Stop &b = stops[size_t(idx) % stops.size()]; V3 t = v3(sinf(b.yaw), 0, cosf(b.yaw)), left = v3(t.z, 0, -t.x); return at(b.p + t * 15.f - left * 5.4f, b.yaw + PI); }   // in the far lane, facing the bus as it comes
  if ((!strncmp(e, "taxi", 4) || !strncmp(e, "station", 7)) && !taxis.empty()) { const Taxi &t = taxis[0]; return at(v3(t.p.x + 6.5f, 0, STATION_Z - 11.f), -0.22f); }
  if (!strncmp(e, "xing", 4) && !S.crossings.empty()) { const Crossing &c = S.crossings[size_t(idx) % S.crossings.size()]; return at(v3(c.x - c.tx * 15 + c.tz * 2.4f, 0, c.z - c.tz * 15 - c.tx * 2.4f), atan2f(c.tx, c.tz)); }
  if (!strncmp(e, "track", 5) && !S.crossings.empty()) { const Crossing &c = S.crossings[size_t(idx) % S.crossings.size()]; return at(v3(RAIL_X - TRACK_OFF, 0, c.z), 0); }   // on the west track, facing the trains that come up it
  return false;
}
void Town::testInput(float &throttle, float &brake, float speed) const {
  static const char *e = getenv("NS_PUSH");
  if (!e) return;
  float want = float(atof(e));
  throttle = speed < want ? 0.55f : 0; brake = speed > want + 1.5f ? 0.4f : 0;
}

float Town::busCap(simd_float3 pos, simd_float3 fwd, float v, float dt) {
  if (busWait > 0) { busWait -= dt; return 0; }
  float cap = 1e9f; int best = -1; float bd = 46;
  for (size_t i = 0; i < stops.size(); i++) {
    if (int(i) == busDone) continue;
    V3 rel = stops[i].p - pos; float al = simd_dot(rel, fwd), lat = fabsf(rel.x * fwd.z - rel.z * fwd.x);
    if (al < -2 || al > bd || lat > 4.5f || sinf(stops[i].yaw) * fwd.x + cosf(stops[i].yaw) * fwd.z < 0.8f) continue;
    bd = al; best = int(i);
  }
  if (busDone >= 0 && simd_distance(stops[size_t(busDone)].p, pos) > 30) busDone = -1;
  if (best < 0) return cap;
  float d = std::max(0.f, bd - 1.0f);
  cap = sqrtf(2 * 1.6f * d) + 0.25f;
  if (d < 1.2f && v < 0.5f) { busWait = 7.f; busDone = best; busStop = best; if (getenv("NS_DEBUG")) fprintf(stderr, "t=%.1f the bus pulls up at the stop at %.0f %.0f (bus at %.1f %.1f)\n", clock, stops[size_t(best)].p.x, stops[size_t(best)].p.z, pos.x, pos.z); return 0; }
  return cap;
}

void Town::solids(std::vector<PhysBox> &out) const {
  if (S.npcCars.empty()) return;
  const CarModel &M = S.npcCars[0];
  for (auto &t : taxis) out.push_back({t.p.x, t.p.y + 0.7f, t.p.z, M.W * 0.5f, 0.7f, M.L * 0.47f});   // (the rank runs north-south: the boxes need no turning)
}

void Town::updatePlaces(float dt, simd_float3 cam) {
  // car-wash brushes spin up when a car is in the bay, and the water comes on
  for (auto &w : washes) {
    bool near = w.inside;
    w.on += clampf((near ? 1.f : 0.f) - w.on, -dt / 2.5f, dt / 0.6f);
    w.spin += dt * (1.2f + 9.f * w.on);
    if (w.on > 0.05f && simd_distance(w.c, cam) < 70) {
      float c = cosf(w.rot), s = sinf(w.rot);
      float rate = 150 * w.on * dt; int n = int(rate) + (frand() < rate - floorf(rate) ? 1 : 0);
      for (int i = 0; i < n; i++) {
        float lx = frange(-1.25f, 1.25f), lz = frange(-w.hl + 0.6f, w.hl - 0.6f);
        V3 p = w.c + v3(lx * c + lz * s, 3.0f, -lx * s + lz * c);
        drops.push_back({p, v3(frange(-0.4f, 0.4f), frange(-7, -5), frange(-0.4f, 0.4f)), 0, 0.5f, 0});
        if (i % 3 == 0) drops.push_back({w.c + v3(lx * c + lz * s, frange(0.3f, 1.6f), -lx * s + lz * c), v3(frange(-0.5f, 0.5f), frange(0.2f, 0.9f), frange(-0.5f, 0.5f)), 0, frange(0.8f, 1.5f), 1});
      }
    }
  }
  size_t k = 0;
  for (auto &d : drops) { d.life += dt; if (d.life >= d.max) continue; d.p += d.v * dt; if (d.kind == 0 && d.p.y < 0.25f) continue; drops[k++] = d; }
  drops.resize(k);
  if (drops.size() > 900) drops.erase(drops.begin(), drops.begin() + long(drops.size() - 900));
  // birds: pecking about until a car comes near, then up and away; back when it is quiet
  for (auto &f : flocks) {
    if (simd_distance_squared(f.c, cam) > 150 * 150) continue;
    bool scare = false;
    for (auto &m : movers) if (hypotf(m.x - f.c.x, m.z - f.c.z) < 10.5f) scare = true;
    f.calm = scare ? 0 : f.calm + dt;
    for (auto &b : f.birds) {
      b.phase += dt;
      if (b.state == 0) {
        if (scare) { b.state = 1; b.t = 0; V3 away = v3(0, 0, 0); for (auto &m : movers) { V3 d = b.p - m; d.y = 0; float l = simd_length(d); if (l < 14) away += d / std::max(l, 0.5f); } float l = simd_length(away); away = l > 0.01f ? away / l : v3(1, 0, 0);
          float a = frange(-0.8f, 0.8f); b.v = v3(away.x * cosf(a) - away.z * sinf(a), 0, away.x * sinf(a) + away.z * cosf(a)) * frange(5, 8) + v3(0, frange(3.5f, 5.5f), 0); }
        else if (fmodf(b.phase, 5.f) < dt) { b.yaw += frange(-1.4f, 1.4f); }
        else if (fmodf(b.phase, 5.f) > 4.4f) { V3 st = v3(sinf(b.yaw), 0, cosf(b.yaw)) * (0.5f * dt); if (simd_distance(b.p + st, f.c) < 3.2f) b.p += st; else b.yaw += PI; }   // a few steps
      } else if (b.state == 1) {
        b.t += dt; b.p += b.v * dt; b.v.y += (b.p.y < 9 + 3 * sinf(b.phase) ? 1.5f : -2.f) * dt; b.v.y = clampf(b.v.y, -2, 5.5f);
        float a = 0.9f * dt, c = cosf(a), s = sinf(a); b.v = v3(b.v.x * c - b.v.z * s, b.v.y, b.v.x * s + b.v.z * c);   // a wide circle overhead
        b.yaw = atan2f(b.v.x, b.v.z);
        if (b.t > 6 && f.calm > 7) b.state = 2;
      } else {
        V3 to = b.home - b.p; float l = simd_length(to);
        if (l < 0.35f) { b.state = 0; b.p = b.home; b.v = v3(0, 0, 0); }
        else { V3 want = to / l * std::min(7.f, 2.f + l); b.v += (want - b.v) * std::min(1.f, dt * 2.5f); b.p += b.v * dt; b.yaw = atan2f(b.v.x, b.v.z); if (scare) { b.state = 1; b.t = 0; b.v.y = 4; } }
      }
    }
  }
}

void Town::drawPlaces(FrameData &out, simd_float3 cam) {
  const TownMeshes &M = MS();
  const simd_float4 white = {1, 1, 1, 1};
  auto flush = [&](std::vector<InstanceData> &v, MeshRange r, bool rt) {
    if (v.empty() || !r.count) return;
    uint32_t first = uint32_t(out.inst.size());
    out.inst.insert(out.inst.end(), v.begin(), v.end());
    out.draws.push_back({r, first, uint32_t(v.size()), rt});
  };
  // car-wash brushes
  std::vector<InstanceData> bv, bh;
  for (auto &w : washes) {
    if (simd_distance_squared(w.c, cam) > 140 * 140) continue;
    simd_float4x4 base = T(w.c) * RY(w.rot);
    float pd = frameDt * (1.2f + 9.f * w.on);
    for (float z : {-1.2f, 1.5f}) for (float sx : {-1.f, 1.f}) {
      simd_float4x4 b = base * T(v3(sx * 1.24f, 0.05f, z));
      bv.push_back({b * RY(w.spin * sx), cut ? b * RY(w.spin * sx) : b * RY((w.spin - pd) * sx), white});
    }
    simd_float4x4 b = base * T(v3(0, 1.86f + 0.12f * sinf(w.spin * 0.21f) * w.on, 0.15f));
    bh.push_back({b * RX(w.spin), cut ? b * RX(w.spin) : b * RX(w.spin - pd), white});
  }
  flush(bv, M.brushV, false); flush(bh, M.brushH, false);
  // the fuel hose from the pump to the car
  if (hasPlayer && atPump >= 0 && nozzle > 0.01f && size_t(atPump) < pumps.size()) {
    std::vector<InstanceData> seg, noz;
    const Pump &q = pumps[size_t(atPump)];
    V3 f = v3(sinf(pl.yaw), 0, cosf(pl.yaw)), sd = v3(f.z, 0, -f.x);
    V3 toCar = pl.pos - q.p; toCar.y = 0; float tl = std::max(0.1f, simd_length(toCar)); toCar = toCar / tl;
    V3 a = q.p + toCar * 0.3f + v3(0, 1.0f, 0);                                                    // the holster
    V3 filler = pl.pos - f * (pl.halfL * 0.55f) + sd * (hoseSide * (pl.halfW + 0.03f)) + v3(0, 0.78f, 0);
    float u = smooth(nozzle);
    V3 b = a + (filler - a) * u + v3(0, 0.35f * sinf(u * PI), 0);
    V3 into = simd_normalize(sd * -hoseSide * u + toCar * (1 - u) + v3(0, -0.15f, 0));
    auto basis = [&](V3 p, V3 z) { z = simd_normalize(z); V3 x = simd_normalize(simd_cross(v3(0, 1, 0), z) + v3(1e-4f, 0, 0)), y = simd_cross(z, x); return simd_matrix(simd_make_float4(x.x, x.y, x.z, 0), simd_make_float4(y.x, y.y, y.z, 0), simd_make_float4(z.x, z.y, z.z, 0), simd_make_float4(p.x, p.y, p.z, 1)); };
    V3 grip = b - into * 0.3f;
    simd_float4x4 nm = basis(grip, into); noz.push_back({nm, nm, white});
    // the hose hangs in a curve from the cabinet to the grip
    const int N = 9; V3 prev = a + v3(0, -0.05f, 0);
    float sag = 0.45f + 0.25f * (1 - u);
    for (int i = 1; i <= N; i++) {
      float t = float(i) / N;
      V3 p = a + (grip - into * 0.12f - a) * t - v3(0, sag * sinf(t * PI), 0);
      p.y = std::max(p.y, q.p.y + 0.06f);
      V3 d = p - prev; float l = simd_length(d);
      simd_float4x4 m = basis((p + prev) * 0.5f, d) * SC(0.034f, 0.034f, l + 0.01f);
      seg.push_back({m, m, simd_make_float4(0.012f, 0.012f, 0.013f, 1)});
      prev = p;
    }
    flush(seg, M.cube, false); flush(noz, M.nozzle, false);
  }
  // taxis on the rank (the traffic's own taxi model), each with its roof lamp lit
  if (!taxis.empty() && !S.npcCars.empty() && simd_distance_squared(taxis[0].p, cam) < 320 * 320) {
    const CarModel &C = S.npcCars[0];
    std::vector<InstanceData> body, wheels, lamps;
    for (auto &t : taxis) {
      simd_float4x4 car = T(t.p) * RY(t.yaw);
      body.push_back({car, car, t.tint});
      for (float z : {C.zF, C.zR}) for (float sx : {-1.f, 1.f}) { bool turned = C.mirrorWheel && sx < 0; simd_float4x4 m = car * T(v3(sx * C.track, C.wheelR, z)) * RY(turned ? PI : 0.f); wheels.push_back({m, m, white}); }
      simd_float4x4 lm = car * T(v3(0, 1.43f, 0.1f)); lamps.push_back({lm, lm, white});
    }
    flush(body, C.body, true); flush(wheels, C.wheel, true); flush(lamps, M.taxiLamp, false);
  }
  // birds
  std::vector<InstanceData> bd[3];
  for (auto &f : flocks) {
    if (simd_distance_squared(f.c, cam) > 110 * 110) continue;
    simd_float4 tint = f.crows ? simd_make_float4(0.012f, 0.012f, 0.016f, 1) : simd_make_float4(0.2f, 0.21f, 0.24f, 1);
    for (auto &b : f.birds) {
      float peck = b.state == 0 && fmodf(b.phase, 2.3f) < 0.35f ? 0.7f : 0.f;
      simd_float4x4 m = T(b.p + v3(0, b.state == 0 ? 0.0f : 0, 0)) * RY(b.yaw) * RX(peck) * SC(f.crows ? 1.55f : 1.15f, f.crows ? 1.55f : 1.15f, f.crows ? 1.55f : 1.15f);
      simd_float4x4 pm = cut ? m : T(v3(-b.v.x, -b.v.y, -b.v.z) * (b.state == 0 ? 0 : frameDt)) * m;
      int k = b.state == 0 ? 0 : (fmodf(b.phase * 5.5f, 1.f) < 0.5f ? 1 : 2);
      bd[k].push_back({m, pm, tint});
    }
  }
  for (int k = 0; k < 3; k++) flush(bd[k], M.bird[k], false);
}

void Town::placeSprites(FrameData &out, simd_float3 right, simd_float3 up, simd_float3 cam, float dt) {
  auto sprite = [&](V3 c, V3 ax, V3 ay, float kind, simd_float4 col) {
    static const float Q[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    for (auto &q : Q) { V3 p = c + ax * q[0] + ay * q[1]; out.particles.push_back({{p.x, p.y, p.z}, kind, {q[0] * 0.5f + 0.5f, q[1] * 0.5f + 0.5f}, {0, 0}, {col.x, col.y, col.z, col.w}}); }
  };
  for (auto &d : drops) {
    float t = d.life / d.max;
    if (d.kind == 0) sprite(d.p, right * 0.014f, v3(0, 0.24f, 0), 2, simd_make_float4(0.7f, 0.85f, 1.0f, 0) * (1 - t * 0.5f));
    else { float sz = 0.25f + 0.6f * t, a = 0.16f * (1 - t) * std::min(1.f, t * 6); sprite(d.p, right * sz, up * sz, 0, simd_make_float4(0.8f * a, 0.86f * a, 0.9f * a, a + d.max * 1e-4f)); }
  }
  (void)dt; (void)cam;
}
