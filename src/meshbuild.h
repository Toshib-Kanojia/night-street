// Small mesh-building toolkit shared by the generators.
#pragma once
#include "scene.h"
#include <algorithm>
#include <cmath>

namespace mb {

// deterministic RNG (mulberry32)
struct RNG {
  uint32_t a;
  explicit RNG(uint32_t seed) : a(seed) {}
  float f() {
    a += 0x6D2B79F5u;
    uint32_t t = a;
    t = (t ^ (t >> 15)) * (t | 1u);
    t ^= t + (t ^ (t >> 7)) * (t | 61u);
    return float((t ^ (t >> 14))) / 4294967296.0f;
  }
  float range(float lo, float hi) { return lo + (hi - lo) * f(); }
  int irange(int lo, int hi) { return std::min(hi, lo + int(f() * float(hi - lo + 1))); }   // (f() can round up to exactly 1)
  bool chance(float p) { return f() < p; }
  template <class T, size_t N> const T &pick(const T (&arr)[N]) { return arr[std::min(N - 1, size_t(f() * N))]; }
};

struct Col { float r, g, b; };
inline Col hex(uint32_t h) {
  auto lin = [](float c) { return powf(c, 2.2f); };
  return {lin(((h >> 16) & 255) / 255.f), lin(((h >> 8) & 255) / 255.f), lin((h & 255) / 255.f)};
}
using V3 = simd_float3;
inline V3 v3(float x, float y, float z) { return simd_make_float3(x, y, z); }

struct Surf { Col col; float rough = 0.85f; Mat mat = MAT_PLAIN; Col emi = {0, 0, 0}; float ei = 0; float su = 0, sv = 0; };   // su, sv: what the material wants in uv when the face has no picture coordinates of its own
inline uint8_t u8(float v) { return uint8_t(std::clamp(v, 0.f, 1.f) * 255.f + 0.5f); }

inline uint32_t addVert(Scene &S, V3 p, V3 n, const Surf &s, float u = 0, float v = 0) {
  Vertex vx;
  vx.p[0] = p.x; vx.p[1] = p.y; vx.p[2] = p.z;
  vx.n[0] = int8_t(n.x * 127); vx.n[1] = int8_t(n.y * 127); vx.n[2] = int8_t(n.z * 127);
  vx.mat = s.mat;
  vx.col[0] = u8(powf(s.col.r, 1 / 2.2f)); vx.col[1] = u8(powf(s.col.g, 1 / 2.2f)); vx.col[2] = u8(powf(s.col.b, 1 / 2.2f));
  vx.col[3] = u8(s.rough);
  vx.emi[0] = u8(powf(s.emi.r, 1 / 2.2f)); vx.emi[1] = u8(powf(s.emi.g, 1 / 2.2f)); vx.emi[2] = u8(powf(s.emi.b, 1 / 2.2f));
  vx.emi[3] = u8(s.ei / 8.f);
  if (u == 0 && v == 0) { u = s.su; v = s.sv; }
  vx.uv[0] = u; vx.uv[1] = v;
  S.verts.push_back(vx);
  return uint32_t(S.verts.size() - 1);
}
inline void quad(Scene &S, V3 a, V3 b, V3 c, V3 d, V3 n, const Surf &s) {
  uint32_t i0 = addVert(S, a, n, s), i1 = addVert(S, b, n, s), i2 = addVert(S, c, n, s), i3 = addVert(S, d, n, s);
  S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
}
// quad with a uv rectangle: a = bottom-left, b = bottom-right, c = top-right, d = top-left
inline void quadUV(Scene &S, V3 a, V3 b, V3 c, V3 d, V3 n, const Surf &s, UVRect r) {
  uint32_t i0 = addVert(S, a, n, s, r.u0, r.v1), i1 = addVert(S, b, n, s, r.u1, r.v1), i2 = addVert(S, c, n, s, r.u1, r.v0), i3 = addVert(S, d, n, s, r.u0, r.v0);
  S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
}
inline void tri(Scene &S, V3 a, V3 b, V3 c, V3 n, const Surf &s) {
  uint32_t i0 = addVert(S, a, n, s), i1 = addVert(S, b, n, s), i2 = addVert(S, c, n, s);
  S.idx.insert(S.idx.end(), {i0, i1, i2});
}
// local (lx, lz) rotated by yaw the same way three.js rotates about Y
inline V3 rotY(float lx, float ly, float lz, float yaw) {
  float c = cosf(yaw), s = sinf(yaw);
  return v3(lx * c + lz * s, ly, -lx * s + lz * c);
}
// box centred at c, size (w,h,d), rotated by yaw (and optional pitch about local x); bottom skipped
inline void box(Scene &S, V3 c, float w, float h, float d, float yaw, const Surf &s, float pitch = 0, bool bottom = false) {
  float hw = w / 2, hh = h / 2, hd = d / 2, cp = cosf(pitch), sp = sinf(pitch);
  auto R = [&](float x, float y, float z) { return rotY(x, y * cp - z * sp, y * sp + z * cp, yaw); };
  auto P = [&](float x, float y, float z) { return c + R(x, y, z); };
  quad(S, P(-hw, -hh, hd), P(hw, -hh, hd), P(hw, hh, hd), P(-hw, hh, hd), R(0, 0, 1), s);
  quad(S, P(hw, -hh, -hd), P(-hw, -hh, -hd), P(-hw, hh, -hd), P(hw, hh, -hd), R(0, 0, -1), s);
  quad(S, P(hw, -hh, hd), P(hw, -hh, -hd), P(hw, hh, -hd), P(hw, hh, hd), R(1, 0, 0), s);
  quad(S, P(-hw, -hh, -hd), P(-hw, -hh, hd), P(-hw, hh, hd), P(-hw, hh, -hd), R(-1, 0, 0), s);
  quad(S, P(-hw, hh, hd), P(hw, hh, hd), P(hw, hh, -hd), P(-hw, hh, -hd), R(0, 1, 0), s);
  if (bottom) quad(S, P(-hw, -hh, -hd), P(hw, -hh, -hd), P(hw, -hh, hd), P(-hw, -hh, hd), R(0, -1, 0), s);
}
// cylinder with its axis along local x, centred at c
inline void cylX(Scene &S, V3 c, float r, float w, int segs, const Surf &side, const Surf &cap) {
  for (int i = 0; i < segs; i++) {
    float a0 = float(i) / segs * 2 * float(M_PI), a1 = float(i + 1) / segs * 2 * float(M_PI);
    V3 n0 = v3(0, cosf(a0), sinf(a0)), n1 = v3(0, cosf(a1), sinf(a1));
    V3 p0 = c + n0 * r, p1 = c + n1 * r, hx = v3(w / 2, 0, 0);
    uint32_t i0 = addVert(S, p0 - hx, n0, side), i1 = addVert(S, p0 + hx, n0, side), i2 = addVert(S, p1 + hx, n1, side), i3 = addVert(S, p1 - hx, n1, side);
    S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
    tri(S, c + hx, p0 + hx, p1 + hx, v3(1, 0, 0), cap);
    tri(S, c - hx, p1 - hx, p0 - hx, v3(-1, 0, 0), cap);
  }
}
inline void addLight(Scene &S, V3 p, float radius, Col c, float intensity, bool shadow = false) {
  S.lights.push_back({simd_make_float4(p.x, p.y, p.z, radius), simd_make_float4(c.r * intensity, c.g * intensity, c.b * intensity, shadow ? 1.f : 0.f)});
}

}  // namespace mb
