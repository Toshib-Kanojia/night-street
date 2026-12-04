// Everyday traffic for Namihama: kei cars and trucks, hatchbacks, saloons, estates, minivans, taxis, delivery vans, a box truck,
// a city bus, scooters and motorcycles; plus the rows of cars parked at the kerb.
//
// Four-wheelers are built here, with the same lofted-section method as the racers' built-in bodies (cars.cpp) but with coarser
// rings (about 5,000 triangles a car instead of 14,000: there are many of them), lamps the simulation can switch (MAT_LAMP), and
// number plates. Two-wheelers are open-licence models (CC-BY, see CREDITS.md) converted by tools/bike2nsv.py, with a rider added.
// Local frame as everywhere: forward +z, up +y, the car's left +x (Japan drives on the left, the driver sits on the right, -x).
#include "traffic.h"
#include "occupants.h"
#include "meshbuild.h"
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
using namespace mb;

namespace {
const float H = float(M_PI) / 2, PI = float(M_PI);

struct Station { float z, hw, yb, yt; };
struct WheelCut { float z, y, arch; };
// a body as a run of rounded-rectangle sections (the generator of cars.cpp, with a height → angle look-up added)
struct BodyShape {
  std::vector<Station> st;
  float nx = 4, nyTop = 3, nyBot = 6, tumble = 0.1f, dome = 0.06f;
  std::vector<WheelCut> wheels;
  float z0() const { return st.front().z; }
  float z1() const { return st.back().z; }
  float herm(float Station::*k, float z) const {
    size_t n = st.size();
    if (z <= st[0].z) return st[0].*k;
    if (z >= st[n - 1].z) return st[n - 1].*k;
    size_t i = 0;
    while (st[i + 1].z < z) i++;
    const Station &s0 = st[i > 0 ? i - 1 : 0], &s1 = st[i], &s2 = st[i + 1], &s3 = st[std::min(n - 1, i + 2)];
    float h = s2.z - s1.z, t = (z - s1.z) / h, d = s2.*k - s1.*k;
    float m1 = (s2.*k - s0.*k) / std::max(1e-4f, s2.z - s0.z) * h, m2 = (s3.*k - s1.*k) / std::max(1e-4f, s3.z - s1.z) * h;
    if (d == 0 || (m1 > 0) != (d > 0)) m1 = 0;
    if (d == 0 || (m2 > 0) != (d > 0)) m2 = 0;
    float t2 = t * t, t3 = t2 * t;
    return (2 * t3 - 3 * t2 + 1) * s1.*k + (t3 - 2 * t2 + t) * m1 + (-2 * t3 + 3 * t2) * s2.*k + (t3 - t2) * m2;
  }
  void params(float z, float &hw, float &yb, float &yt) const {
    hw = herm(&Station::hw, z); yb = herm(&Station::yb, z); yt = herm(&Station::yt, z);
    for (auto &w : wheels) { float dz = z - w.z; if (fabsf(dz) < w.arch) yb = std::max(yb, w.y + sqrtf(w.arch * w.arch - dz * dz)); }
    yb = std::min(yb, yt - 0.04f);
  }
  V3 point(float z, float t, float off = 0) const {
    float hw, yb, yt;
    params(z, hw, yb, yt);
    float c = cosf(t), s = sinf(t), ex = 2 / nx, ey = 2 / (s > 0 ? nyTop : nyBot);
    float x = (hw + off) * (c < 0 ? -1.f : 1.f) * powf(fabsf(c), ex);
    float hh = (yt - yb) / 2 + off, yc = (yt + yb) / 2;
    float y = yc + hh * (s < 0 ? -1.f : 1.f) * powf(fabsf(s), ey);
    if (s > 0) x *= 1 - tumble * s * s;
    return v3(x, y, z);
  }
  // the angle at which the +x flank is at height y
  float tOf(float z, float y) const {
    float hw, yb, yt;
    params(z, hw, yb, yt);
    float yc = (yt + yb) / 2, hh = (yt - yb) / 2, f = std::clamp((y - yc) / hh, -1.f, 1.f);
    return f >= 0 ? asinf(powf(f, nyTop / 2)) : -asinf(powf(-f, nyBot / 2));
  }
};

// where the rings of a lofted patch go: at every section, closely round the wheel arches, and no further apart than `step`
std::vector<float> rings(const BodyShape &B, float z0, float z1, float step) {
  std::vector<float> zs{z0, z1}, out;
  for (auto &s : B.st) if (s.z > z0 + 0.004f && s.z < z1 - 0.004f) zs.push_back(s.z);
  for (auto &w : B.wheels) for (int i = -6; i <= 6; i++) { float z = w.z + w.arch * sinf(i / 6.f * H); if (z > z0 + 0.004f && z < z1 - 0.004f) zs.push_back(z); }
  std::sort(zs.begin(), zs.end());
  for (size_t i = 0; i < zs.size(); i++) {
    if (!out.empty() && zs[i] - out.back() < 0.012f && i + 1 < zs.size()) continue;
    if (!out.empty()) { float a = out.back(); int n = int(ceilf((zs[i] - a) / step)); for (int k = 1; k < n; k++) out.push_back(a + (zs[i] - a) * k / n); }
    out.push_back(zs[i]);
  }
  return out;
}
// a patch of the body surface: z0..z1 along the car, angle t0..t1 round it, `off` proud of the surface
// ym: 0 = t0, t1 are angles; 1 / 2 = they are heights on the left / right flank (a t0 below -1.5 means "from the bottom"), so a band
// keeps its height where a wheel arch lifts the section
void loft(Scene &S, const BodyShape &B, float z0, float z1, float t0, float t1, float off, const Surf &s, float step = 0.1f, int segsFull = 28, int ym = 0) {
  std::vector<float> zs = rings(B, z0, z1, step);
  auto span = [&](float z, float &a, float &b) {
    a = t0; b = t1;
    if (!ym) return;
    a = t0 <= -1.5f ? -H : B.tOf(z, t0); b = B.tOf(z, t1);
    if (ym == 2) { float a2 = PI - b, b2 = PI - a; a = a2; b = b2; }
  };
  float sa, sb;
  span((z0 + z1) / 2, sa, sb);
  int segs = std::max(2, int(roundf(segsFull * fabsf(sb - sa) / (2 * PI))));
  uint32_t base = uint32_t(S.verts.size());
  bool lamp = s.mat == MAT_LAMP;
  for (float z : zs) for (int j = 0; j <= segs; j++) {
    span(z, sa, sb);
    float t = sa + (sb - sa) * j / segs;
    V3 p = B.point(z, t, off);
    V3 dz = B.point(z + 0.01f, t, off) - B.point(z - 0.01f, t, off), dt = B.point(z, t + 0.02f, off) - B.point(z, t - 0.02f, off);
    V3 n = simd_cross(dt, dz);
    float l = simd_length(n);
    n = l > 1e-7f ? n / l : v3(0, 1, 0);
    if (lamp) addVert(S, p, n, s); else addVert(S, p, n, s, p.z + 0.01f, p.x + p.y);   // paint and glass carry their detail in metres
  }
  int W = segs + 1;
  for (size_t i = 0; i + 1 < zs.size(); i++) for (int j = 0; j < segs; j++) {
    uint32_t a = base + uint32_t(i) * W + j, b = a + W;
    S.idx.insert(S.idx.end(), {a, a + 1, b, a + 1, b + 1, b});
  }
}
void loftPair(Scene &S, const BodyShape &B, float z0, float z1, float t0, float t1, float off, const Surf &s, float step = 0.1f) {
  loft(S, B, z0, z1, t0, t1, off, s, step);
  loft(S, B, z0, z1, PI - t1, PI - t0, off, s, step);
}
// the same patch on the two flanks, with a different surface each side (indicators: left and right)
void loftLR(Scene &S, const BodyShape &B, float z0, float z1, float t0, float t1, float off, const Surf &left, const Surf &right, float step = 0.1f) {
  loft(S, B, z0, z1, t0, t1, off, left, step);
  loft(S, B, z0, z1, PI - t1, PI - t0, off, right, step);
}
void loftYLR(Scene &S, const BodyShape &B, float z0, float z1, float y0, float y1, float off, const Surf &left, const Surf &right, float step = 0.1f) {
  loft(S, B, z0, z1, y0, y1, off, left, step, 28, 1);
  loft(S, B, z0, z1, y0, y1, off, right, step, 28, 2);
}
void loftYPair(Scene &S, const BodyShape &B, float z0, float z1, float y0, float y1, float off, const Surf &s, float step = 0.1f) { loftYLR(S, B, z0, z1, y0, y1, off, s, s, step); }
// gently domed end caps
void caps(Scene &S, const BodyShape &B, const Surf &s, int ends = 3) {
  const int segs = 28, K = 3;
  for (int end = -1; end <= 1; end += 2) {
    if (!(ends & (end > 0 ? 1 : 2))) continue;
    float z = end > 0 ? B.z1() : B.z0();
    std::vector<V3> ring;
    V3 c = v3(0, 0, 0);
    for (int j = 0; j < segs; j++) { ring.push_back(B.point(z, float(j) / segs * 2 * PI - H)); c += ring.back(); }
    c /= float(segs);
    auto P = [&](int k, int j) {
      float f = float(k) / K;
      V3 p = ring[size_t(j % segs)];
      return v3(p.x + (c.x - p.x) * f, p.y + (c.y - p.y) * f, z + end * B.dome * (1 - (1 - f) * (1 - f)));
    };
    for (int k = 0; k < K; k++) for (int j = 0; j < segs; j++) {
      V3 a = P(k, j), b = P(k, j + 1), cc = P(k + 1, j), d = P(k + 1, j + 1);
      V3 n = simd_cross(b - a, cc - a);
      float l = simd_length(n);
      n = l > 1e-8f ? n / l : v3(0, 0, float(end));
      if (n.z * end < 0) n = -n;
      n = simd_normalize(n + v3(0, 0, float(end)) * 1.5f);
      uint32_t i0 = addVert(S, a, n, s, a.x, a.y + 0.01f), i1 = addVert(S, b, n, s, b.x, b.y + 0.01f), i2 = addVert(S, d, n, s, d.x, d.y + 0.01f), i3 = addVert(S, cc, n, s, cc.x, cc.y + 0.01f);
      S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
    }
  }
}
// a box between two points (limbs, bars, stays)
void limb(Scene &S, V3 a, V3 b, float w, float h, const Surf &s) {
  V3 d = b - a;
  float l = simd_length(d);
  if (l < 1e-5f) return;
  d /= l;
  V3 up = fabsf(d.y) > 0.95f ? v3(0, 0, 1) : v3(0, 1, 0), sx = simd_normalize(simd_cross(up, d)), sy = simd_cross(d, sx);
  V3 c[8];
  for (int i = 0; i < 8; i++) c[i] = (i & 4 ? b : a) + sx * ((i & 1 ? 0.5f : -0.5f) * w) + sy * ((i & 2 ? 0.5f : -0.5f) * h);
  quad(S, c[0], c[1], c[3], c[2], -d, s); quad(S, c[4], c[5], c[7], c[6], d, s);
  quad(S, c[0], c[1], c[5], c[4], -sy, s); quad(S, c[2], c[3], c[7], c[6], sy, s);
  quad(S, c[0], c[2], c[6], c[4], -sx, s); quad(S, c[1], c[3], c[7], c[5], sx, s);
}
void sphere(Scene &S, V3 c, float r, const Surf &s, float sy = 1, float sz = 1) {
  const int A = 10, Bn = 7;
  uint32_t base = uint32_t(S.verts.size());
  for (int i = 0; i <= Bn; i++) for (int j = 0; j <= A; j++) {
    float ph = float(i) / Bn * PI, th = float(j) / A * 2 * PI;
    V3 n = v3(sinf(ph) * cosf(th), cosf(ph), sinf(ph) * sinf(th));
    addVert(S, c + v3(n.x * r, n.y * r * sy, n.z * r * sz), n, s);
  }
  for (int i = 0; i < Bn; i++) for (int j = 0; j < A; j++) {
    uint32_t a = base + uint32_t(i * (A + 1) + j), b = a + A + 1;
    S.idx.insert(S.idx.end(), {a, a + 1, b, a + 1, b + 1, b});
  }
}
// disc / ring facing along x (wheel faces)
void ringX(Scene &S, float x, float sx, float r0, float r1, const Surf &s, int N = 20) {
  V3 n = v3(sx, 0, 0);
  for (int k = 0; k < N; k++) {
    float a0 = float(k) / N * 2 * PI, a1 = float(k + 1) / N * 2 * PI;
    V3 d0 = v3(0, cosf(a0), sinf(a0)), d1 = v3(0, cosf(a1), sinf(a1)), o = v3(x, 0, 0);
    quad(S, o + d0 * r0, o + d1 * r0, o + d1 * r1, o + d0 * r1, n, s);
  }
}

Surf lampSurf(uint32_t lens, uint32_t glow, float ei, int which) { Surf s{hex(lens), 0.22f, MAT_LAMP, hex(glow), ei}; s.su = float(which); return s; }
const Surf HEAD = lampSurf(0x8a8e92, 0xfff2dc, 3.4f, 1), TAIL = lampSurf(0x5a0808, 0xff1408, 5.0f, 2), STOP = lampSurf(0x4a0606, 0xff1408, 5.0f, 7);
const Surf IND_L = lampSurf(0x7a4208, 0xff8a10, 4.5f, 3), IND_R = lampSurf(0x7a4208, 0xff8a10, 4.5f, 4), MARKER = lampSurf(0x7a4208, 0xff8a10, 1.6f, 1);
const Surf PAINT{hex(0xffffff), 0.28f, MAT_CARPAINT}, GLASS{hex(0x05070a), 0.04f}, TRIM{hex(0x0c0c0d), 0.45f}, MATTE{hex(0x101012), 0.9f};
const Surf CHROME{hex(0xd8d8d8), 0.15f, MAT_METAL}, REVERSE{hex(0xc8c8c8), 0.2f};

void plate(Scene &S, float y, float z, float sg, int which, float scale = 1) {
  if (S.plates.empty()) return;
  const UVRect &r = S.plates[size_t(which) % S.plates.size()];
  const Surf pl{hex(0xf2f2f2), 0.4f, MAT_STICKER}, back{hex(0x0c0c0d), 0.6f};
  float hw = 0.165f * scale, hh = 0.0825f * scale;
  box(S, v3(0, y, z - sg * 0.006f), hw * 2 + 0.02f, hh * 2 + 0.02f, 0.008f, 0, back, 0, true);
  quadUV(S, v3(-sg * hw, y - hh, z), v3(sg * hw, y - hh, z), v3(sg * hw, y + hh, z), v3(-sg * hw, y + hh, z), v3(0, 0, sg), pl, r);
}

// wheel: axis along x, centred on the origin, the same both sides.  style: 0 steel wheel with a cover, 1 alloy, 2 truck steel, 3 black steel
MeshRange wheelMesh(Scene &S, float r, float w, int style) {
  MeshRange m;
  m.first = uint32_t(S.idx.size());
  const Surf tyre{hex(0x121213), 0.88f}, dark{hex(0x161719), 0.6f}, silver{hex(0xb4b8be), 0.3f, MAT_METAL}, steel{hex(style == 2 ? 0xd8d8d4 : 0x1c1d20), 0.45f}, hub{hex(0x8a8d92), 0.35f, MAT_METAL};
  float rr = r * (style == 2 ? 0.6f : 0.66f);
  cylX(S, v3(0, 0, 0), r, w, 20, tyre, tyre);
  for (float sx : {-1.f, 1.f}) {
    float xf = sx * (w / 2 + 0.003f);
    ringX(S, xf, sx, rr, r - 0.012f, tyre, 20);                       // sidewall
    if (style == 1) {
      ringX(S, xf - sx * 0.03f, sx, 0, rr, dark, 16);
      ringX(S, xf + sx * 0.002f, sx, rr * 0.86f, rr, silver, 20);
      for (int k = 0; k < 5; k++) {
        float a = float(k) / 5 * 2 * PI, c = cosf(a), s = sinf(a);
        V3 ax = v3(0, c, s), sd = v3(0, -s, c), o = v3(xf + sx * 0.004f, 0, 0);
        quad(S, o + ax * 0.05f - sd * 0.035f, o + ax * 0.05f + sd * 0.035f, o + ax * rr * 0.9f + sd * 0.024f, o + ax * rr * 0.9f - sd * 0.024f, v3(sx, 0, 0), silver);
      }
      ringX(S, xf + sx * 0.006f, sx, 0, 0.062f, silver, 10);
    } else if (style == 0) {
      ringX(S, xf + sx * 0.002f, sx, 0, rr, silver, 20);                 // full wheel cover
      for (int k = 0; k < 8; k++) {
        float a = (float(k) + 0.5f) / 8 * 2 * PI, c = cosf(a), s = sinf(a);
        V3 ax = v3(0, c, s), sd = v3(0, -s, c), o = v3(xf + sx * 0.004f, 0, 0);
        quad(S, o + ax * rr * 0.5f - sd * 0.016f, o + ax * rr * 0.5f + sd * 0.016f, o + ax * rr * 0.84f + sd * 0.028f, o + ax * rr * 0.84f - sd * 0.028f, v3(sx, 0, 0), dark);
      }
      ringX(S, xf + sx * 0.005f, sx, 0, 0.05f, hub, 10);
    } else {
      ringX(S, xf - sx * (style == 2 ? 0.045f : 0.02f), sx, 0, rr, steel, 16);
      ringX(S, xf, sx, rr * 0.9f, rr, steel, 20);
      for (int k = 0; k < (style == 2 ? 6 : 5); k++) {
        float a = float(k) / (style == 2 ? 6 : 5) * 2 * PI;
        V3 o = v3(xf - sx * (style == 2 ? 0.043f : 0.018f), cosf(a) * rr * 0.6f, sinf(a) * rr * 0.6f);
        quad(S, o + v3(0, -0.03f, -0.03f), o + v3(0, -0.03f, 0.03f), o + v3(0, 0.03f, 0.03f), o + v3(0, 0.03f, -0.03f), v3(sx, 0, 0), dark);
      }
      cylX(S, v3(xf - sx * 0.02f, 0, 0), style == 2 ? 0.1f : 0.055f, 0.05f, 10, hub, hub);
    }
  }
  m.count = uint32_t(S.idx.size()) - m.first;
  return m;
}

enum : unsigned {
  F_TAXI = 1, F_FENDER_MIRROR = 2, F_BLACK_BUMPER = 4, F_ROOF_RAIL = 8, F_PILLAR_LAMP = 16, F_PAINT_PILLAR = 32, F_STRIPE = 64, F_CHROME = 128,
  F_NO_REAR = 256, F_TAXI_BAR = 512, F_NO_SKIRT = 1024,
};
struct VSpec {
  float L, W, wheelR, tireW, zF, zR, track;
  float nx, nyTop, dome, tumble;
  std::vector<Station> body, cabin;
  float cnx, ctumble, tg;          // glasshouse: squareness of its section, tumblehome, the angle where the side glass meets the roof
  float roof0, roof1;              // painted roof from / to
  std::vector<float> pillars;      // B, C, D pillars (z)
  std::vector<float> seams;        // door shut lines (z)
  float panel0, panel1;            // flanks panelled in between these (a van without side windows); equal = none
  float headY, headH, headZ;       // head lamps: height of their centre, their height, how far back they wrap round the corner
  int tailStyle; float ty0, ty1;   // 0 a band across the tail, 1 upright lamps at the corners; from / to (height)
  float stopY, stopZ;              // high stop lamp (0 = none)
  float mirrorZ;
  unsigned flags;
  int wheelStyle;
  uint32_t stripe = 0;
};

// What shows through the windows: a dark deck at the waistline, the dashboard, a steering wheel on the right, seat backs and
// head rests; and where the people sit (handed to occupants.inc by buildTraffic's add()). Everything below the waistline is
// hidden by the body, as it is from outside a real car, so nothing more is built.
std::vector<occupants::Seat> gSeats;   // the seats of the vehicle built last
const Surf CABGLASS{hex(0x05070a), 0.04f, MAT_GLASS};
void cabinInterior(Scene &S, const VSpec &T, const BodyShape &B, const BodyShape &C) {
  gSeats.clear();
  const Surf cloth{hex(0x1b1c20), 0.9f}, dash{hex(0x101113), 0.75f}, glow{hex(0x0a0b0d), 0.5f, MAT_PLAIN, hex(0x9fd0ff), 0.35f};
  const float cz0 = C.z0(), cz1 = C.z1(), hipZ = cz1 - 1.02f;
  float hw, yb, deck;
  B.params(hipZ, hw, yb, deck);
  float roof = C.herm(&Station::yt, hipZ - 0.1f), sx = std::min(0.4f, T.W * 0.215f);
  float hipY = std::min(deck - 0.3f, roof - 0.93f);
  loft(S, B, std::max(B.z0() + 0.02f, cz0 + 0.05f), std::min(B.z1() - 0.02f, cz1 - 0.03f), H - 0.85f, H + 0.85f, 0.004f, cloth, 0.2f);   // the deck
  float dashZ = hipZ + 0.62f;
  box(S, v3(0, deck + 0.04f, (dashZ + cz1) / 2), C.herm(&Station::hw, dashZ) * 1.8f, 0.1f, cz1 - dashZ, 0, dash, 0, false);
  box(S, v3(-sx, deck + 0.105f, dashZ + 0.03f), 0.3f, 0.07f, 0.1f, 0, glow, -0.5f, false);   // the instrument binnacle, faintly lit
  occupants::Seat d;
  d.kind = occupants::DRIVER; d.hip = v3(-sx, hipY, hipZ); d.recline = 0.3f;
  d.wheel = d.hip + v3(0, 0.27f, 0.42f); d.wheelR = 0.18f; d.wheelTilt = 0.42f;
  d.foot = d.hip + v3(0.11f, -0.22f, 0.7f);
  bool taxi = T.flags & F_TAXI;
  if (taxi) d.look = occupants::UNIFORM;
  occupants::addSteeringWheel(S, d.wheel, d.wheelR, d.wheelTilt);
  gSeats.push_back(d);
  auto chair = [&](float x, float z, float w) {   // a seat back and its head rest, seen from the chest up
    box(S, v3(x, hipY + 0.33f, z - 0.24f), w, 0.56f, 0.1f, 0, cloth, -0.3f, false);
    box(S, v3(x, hipY + 0.7f, z - 0.36f), 0.24f, 0.17f, 0.09f, 0, cloth, -0.2f, false);
  };
  chair(-sx, hipZ, 0.46f); chair(sx, hipZ, 0.46f);
  occupants::Seat p;
  p.kind = occupants::PASSENGER; p.hip = v3(sx, hipY, hipZ); p.recline = 0.32f; p.foot = p.hip + v3(0.1f, -0.22f, 0.55f);
  p.chance = taxi ? 0 : 0.3f;
  if (!taxi) gSeats.push_back(p);
  if (cz0 < hipZ - 1.35f && T.panel1 <= T.panel0) {   // a second row
    float rz = hipZ - 0.88f, ry = std::min(hipY + 0.03f, C.herm(&Station::yt, rz - 0.15f) - 0.93f);
    box(S, v3(0, ry + 0.33f, rz - 0.26f), hw * 1.5f, 0.54f, 0.1f, 0, cloth, -0.3f, false);
    for (float x : {sx, -sx}) {
      box(S, v3(x, ry + 0.68f, rz - 0.38f), 0.22f, 0.15f, 0.09f, 0, cloth, -0.2f, false);
      p.hip = v3(x, ry, rz); p.foot = p.hip + v3(0.1f, -0.22f, 0.55f); p.chance = taxi ? (x > 0 ? 0.5f : 0.12f) : 0.1f;
      gSeats.push_back(p);
    }
  }
}

CarModel buildVeh(Scene &S, const VSpec &T, int kind, int plateNo, const std::function<void(const BodyShape &, const BodyShape &)> &extra = nullptr) {
  CarModel M;
  M.type = 8 + kind; M.kind = kind; M.L = T.L; M.W = T.W; M.wheelR = T.wheelR; M.zF = T.zF; M.zR = T.zR; M.track = T.track; M.tireW = T.tireW;
  M.body.first = uint32_t(S.idx.size());
  float arch = T.wheelR + 0.055f;
  BodyShape B;
  B.st = T.body; B.nx = T.nx; B.nyTop = T.nyTop; B.tumble = T.tumble; B.dome = T.dome;
  B.wheels = {{T.zF, T.wheelR, arch}, {T.zR, T.wheelR, arch}};
  const float bz0 = B.z0(), bz1 = B.z1();
  bool rear = !(T.flags & F_NO_REAR);
  loft(S, B, bz0, bz1, -H, 3 * H, 0, PAINT);
  caps(S, B, PAINT);
  if (!(T.flags & F_NO_SKIRT)) loftPair(S, B, std::max(bz0 + 0.05f, T.zR + arch + 0.06f), T.zF - arch - 0.06f, -1.0f, -0.62f, 0.012f, TRIM);
  for (float z : T.seams) loftPair(S, B, z - 0.006f, z + 0.006f, -0.6f, B.tOf(z, 1e3f) * 0.62f, 0.004f, MATTE, 0.02f);

  BodyShape C;
  C.st = T.cabin; C.nx = C.nyTop = C.nyBot = T.cnx; C.tumble = T.ctumble; C.dome = 0;
  const float cz0 = C.z0(), cz1 = C.z1(), tg = T.tg;
  const Surf pillar = (T.flags & F_PAINT_PILLAR) ? PAINT : TRIM;
  loft(S, C, cz0, cz1, -0.3f, PI + 0.3f, 0, getenv("NS_DARKGLASS") ? GLASS : CABGLASS, 0.1f, 30);   // tinted and see-through: the people inside show (occupants.inc)
  cabinInterior(S, T, B, C);
  loft(S, C, T.roof0, T.roof1, tg, PI - tg, 0.006f, PAINT, 0.12f, 30);
  loftPair(S, C, cz0, cz1, tg, tg + 0.16f, 0.004f, PAINT);                         // cant rails, running on down the screen pillars
  loftPair(S, C, T.roof1, cz1, tg - 0.2f, tg, 0.005f, PAINT);                      // A pillars
  loftPair(S, C, cz0, T.roof0, tg - 0.2f, tg, 0.005f, PAINT);                      // rear pillars
  loftPair(S, C, cz0, cz1, -0.3f, -0.16f, 0.004f, TRIM);                           // waist rubbers
  for (float z : T.pillars) loftPair(S, C, z - 0.05f, z + 0.05f, -0.3f, tg + 0.04f, 0.005f, pillar, 0.05f);
  if (T.panel1 > T.panel0) loftPair(S, C, T.panel0, T.panel1, -0.3f, tg + 0.04f, 0.0055f, PAINT);
  if (T.flags & F_PILLAR_LAMP) loftPair(S, C, cz0 + 0.03f, cz0 + 0.13f, 0.02f, tg - 0.05f, 0.012f, TAIL, 0.05f);
  if (T.flags & F_ROOF_RAIL) for (float sx : {-1.f, 1.f}) {
    V3 a = C.point(T.roof0 + 0.15f, sx > 0 ? tg + 0.25f : PI - tg - 0.25f), b = C.point(T.roof1 - 0.25f, sx > 0 ? tg + 0.25f : PI - tg - 0.25f);
    limb(S, a + v3(0, 0.035f, 0), b + v3(0, 0.035f, 0), 0.035f, 0.03f, TRIM);
  }
  float roofY = C.herm(&Station::yt, (T.roof0 + T.roof1) / 2), roofZ = (T.roof0 + T.roof1) / 2;
  if (T.flags & F_TAXI) {   // the lit sign on the roof
    const Surf sign = lampSurf(0x9a8a60, (T.flags & F_TAXI_BAR) ? 0xe8f0ff : 0xffd890, 3.6f, 5);
    float w = (T.flags & F_TAXI_BAR) ? 0.62f : 0.3f;
    box(S, v3(0, roofY + 0.02f, roofZ + 0.2f), w + 0.06f, 0.04f, 0.2f, 0, TRIM, 0, true);
    box(S, v3(0, roofY + 0.1f, roofZ + 0.2f), w, 0.13f, 0.15f, 0, sign, 0, true);
  }
  // mirrors
  for (float sx : {-1.f, 1.f}) {
    if (T.flags & F_FENDER_MIRROR) {
      V3 p = B.point(T.zF + 0.22f, sx > 0 ? 1.0f : PI - 1.0f);
      limb(S, p, p + v3(sx * 0.05f, 0.14f, 0), 0.02f, 0.02f, TRIM);
      box(S, p + v3(sx * 0.06f, 0.17f, 0), 0.13f, 0.08f, 0.05f, 0, CHROME, 0, true);
    } else {
      float hw, yb, yt;
      B.params(T.mirrorZ, hw, yb, yt);
      box(S, v3(sx * (hw + 0.07f), yt + 0.07f, T.mirrorZ), 0.17f, 0.1f, 0.09f, 0, (T.flags & F_BLACK_BUMPER) ? TRIM : PAINT, 0, true);
    }
  }
  // door handles
  for (float z : T.seams) if (z < T.mirrorZ - 0.5f) for (float sx : {-1.f, 1.f}) {
    float hw, yb, yt;
    B.params(z + 0.16f, hw, yb, yt);
    V3 p = B.point(z + 0.16f, sx > 0 ? B.tOf(z + 0.16f, yt - 0.1f) : PI - B.tOf(z + 0.16f, yt - 0.1f), 0.008f);
    box(S, p, 0.02f, 0.03f, 0.14f, 0, (T.flags & F_CHROME) ? CHROME : TRIM, 0, true);
  }
  if (T.stripe) {   // company band along the flank
    const Surf band{hex(T.stripe), 0.3f, MAT_CARPAINT};
    float hw, yb, yt;
    B.params(0, hw, yb, yt);
    loftYPair(S, B, bz0 + 0.12f, bz1 - 0.2f, yt - 0.33f, yt - 0.2f, 0.0045f, band);
  }
  // ---- nose ----
  {
    float hw, yb, yt;
    B.params(bz1, hw, yb, yt);
    float fz = bz1 + T.dome * 0.85f, hh = T.headH, hy = std::min(T.headY, yt - hh / 2 - 0.035f);
    bool black = T.flags & F_BLACK_BUMPER;
    const Surf housing{hex(0x3a3e44), 0.18f, MAT_METAL};
    for (float sx : {-1.f, 1.f}) {
      box(S, v3(sx * hw * 0.64f, hy, fz - 0.008f), hw * 0.46f, hh, 0.03f, 0, housing);
      box(S, v3(sx * hw * 0.6f, hy, fz - 0.002f), hw * 0.3f, hh * 0.72f, 0.03f, 0, HEAD);
      box(S, v3(sx * (hw * 0.64f + hw * 0.23f + 0.035f), hy, fz - 0.02f), 0.07f, hh * 0.8f, 0.03f, 0, sx > 0 ? IND_L : IND_R);
    }
    loftYPair(S, B, bz1 - T.headZ * 0.6f, bz1 - 0.005f, hy - hh / 2, hy + hh / 2, 0.008f, housing, 0.05f);
    loftYLR(S, B, bz1 - T.headZ, bz1 - T.headZ * 0.6f, hy - hh / 2, hy + hh / 2, 0.008f, IND_L, IND_R, 0.05f);
    box(S, v3(0, hy, fz + 0.004f), hw * 0.74f, hh * 0.85f, 0.02f, 0, MATTE);                                   // grille between the lamps
    if (T.flags & F_CHROME) { box(S, v3(0, hy + hh * 0.42f, fz + 0.012f), hw * 0.76f, 0.02f, 0.012f, 0, CHROME); box(S, v3(0, hy, fz + 0.012f), hw * 0.7f, 0.014f, 0.012f, 0, CHROME); }
    float bumpTop = std::min(hy - hh / 2 - 0.03f, yb + 0.25f);
    if (black) {
      loftYPair(S, B, bz1 - 0.22f, bz1, -2, bumpTop, 0.008f, TRIM, 0.06f);
      box(S, v3(0, (yb + bumpTop) / 2 + 0.01f, fz + 0.004f), hw * 1.86f, bumpTop - yb - 0.03f, 0.02f, 0, TRIM);
    } else box(S, v3(0, yb + 0.12f, fz + 0.002f), hw * 1.1f, 0.11f, 0.02f, 0, MATTE);                           // lower intake
    plate(S, std::clamp((yb + bumpTop) / 2 + 0.03f, 0.36f, 0.6f), fz + 0.02f, 1, plateNo);
    box(S, v3(0, yb - 0.005f, bz1 - 0.05f), hw * 1.6f, 0.03f, 0.14f, 0, TRIM, 0, true);
    M.head[0] = hw * 0.64f; M.head[1] = hy; M.head[2] = fz + 0.02f;
  }
  // ---- tail ----
  if (rear) {
    float hw, yb, yt;
    B.params(bz0, hw, yb, yt);
    float rz = bz0 - T.dome * 0.85f;
    bool black = T.flags & F_BLACK_BUMPER;
    if (T.tailStyle == 0) {
      float th = T.ty1 - T.ty0, y = std::min((T.ty0 + T.ty1) / 2, yt - th / 2 - 0.03f);
      for (float sx : {-1.f, 1.f}) {
        box(S, v3(sx * hw * 0.69f, y, rz + 0.008f), hw * 0.46f, th, 0.03f, 0, TAIL);
        box(S, v3(sx * hw * 0.37f, y, rz + 0.004f), hw * 0.16f, th, 0.03f, 0, sx > 0 ? IND_L : IND_R);
        box(S, v3(sx * hw * 0.24f, y, rz + 0.002f), hw * 0.09f, th, 0.03f, 0, REVERSE);
      }
      loftYPair(S, B, bz0 + 0.004f, bz0 + 0.17f, y - th / 2, y + th / 2, 0.008f, TAIL, 0.05f);
      if (T.flags & F_CHROME) box(S, v3(0, y, rz + 0.0f), hw * 0.4f, 0.03f, 0.03f, 0, CHROME);
    } else {
      float yTop = std::min(T.ty1, yt - 0.03f), ySplit = T.ty0 + (yTop - T.ty0) * 0.62f;
      for (float sx : {-1.f, 1.f}) {
        box(S, v3(sx * hw * 0.84f, (T.ty0 + ySplit) / 2, rz + 0.014f), hw * 0.2f, ySplit - T.ty0, 0.03f, 0, TAIL);
        box(S, v3(sx * hw * 0.84f, (ySplit + yTop) / 2, rz + 0.012f), hw * 0.2f, yTop - ySplit, 0.03f, 0, sx > 0 ? IND_L : IND_R);
      }
      loftYPair(S, B, bz0 + 0.004f, bz0 + 0.11f, T.ty0, ySplit, 0.008f, TAIL, 0.05f);
    }
    float bumpTop = yb + 0.26f;
    if (black) {
      loftYPair(S, B, bz0, bz0 + 0.2f, -2, bumpTop, 0.008f, TRIM, 0.06f);
      box(S, v3(0, (yb + bumpTop) / 2 + 0.01f, rz - 0.004f), hw * 1.86f, bumpTop - yb - 0.03f, 0.02f, 0, TRIM);
    }
    float py = T.tailStyle == 0 ? std::max(yb + 0.2f, T.ty0 - 0.2f) : std::clamp(T.ty0 - 0.02f, 0.5f, 0.8f);
    plate(S, py, rz - 0.02f, -1, plateNo);
    box(S, v3(0, yb - 0.01f, bz0 + 0.07f), hw * 1.5f, 0.05f, 0.18f, 0, MATTE, 0, true);
    box(S, v3(-hw * 0.5f, yb + 0.01f, bz0 - 0.02f), 0.06f, 0.05f, 0.12f, 0, {hex(0x55585c), 0.35f, MAT_METAL}, 0, true);   // tail pipe
    M.tail[0] = hw * (T.tailStyle == 0 ? 0.69f : 0.84f); M.tail[1] = T.tailStyle == 0 ? (T.ty0 + T.ty1) / 2 : T.ty0 + (T.ty1 - T.ty0) * 0.3f; M.tail[2] = rz - 0.02f;
  }
  if (T.stopY > 0) box(S, v3(0, T.stopY, T.stopZ), 0.3f, 0.025f, 0.03f, 0, STOP, 0, true);
  if (extra) extra(B, C);
  // under-body, so nothing shows through the arches
  box(S, v3(0, 0.19f, (bz0 + bz1) / 2), T.W * 0.84f, 0.06f, (bz1 - bz0) * 0.9f, 0, MATTE, 0, true);
  for (float z : {T.zF, T.zR}) if (z > bz0 && z < bz1) for (float sx : {-1.f, 1.f}) box(S, v3(sx * (T.W / 2 - 0.22f), T.wheelR + 0.1f, z), 0.3f, arch * 1.5f, arch * 1.9f, 0, MATTE, 0, true);
  M.body.count = uint32_t(S.idx.size()) - M.body.first;
  M.wheel = wheelMesh(S, T.wheelR, T.tireW, T.wheelStyle);
  return M;
}

// ---------------------------------------------------------------------------------------------------------------------------
// the shapes
// ---------------------------------------------------------------------------------------------------------------------------
VSpec keiCar() {      // tall kei wagon, 3.4 x 1.48 x 1.72 m
  return {3.395f, 1.475f, 0.275f, 0.155f, 1.14f, -1.31f, 0.645f, 6.5f, 4.f, 0.035f, 0.05f,
          {{-1.697f, 0.68f, 0.33f, 0.96f}, {-1.62f, 0.725f, 0.25f, 1.02f}, {-0.8f, 0.737f, 0.21f, 1.04f}, {0.3f, 0.737f, 0.21f, 1.03f}, {0.95f, 0.732f, 0.21f, 0.99f}, {1.35f, 0.725f, 0.22f, 0.93f}, {1.62f, 0.70f, 0.25f, 0.84f}, {1.697f, 0.655f, 0.31f, 0.75f}},
          {{-1.665f, 0.69f, 0.98f, 1.06f}, {-1.57f, 0.685f, 0.98f, 1.66f}, {-0.6f, 0.685f, 0.98f, 1.705f}, {0.25f, 0.685f, 0.98f, 1.70f}, {0.62f, 0.68f, 0.98f, 1.60f}, {1.2f, 0.69f, 0.93f, 0.99f}},
          5.f, 0.1f, 0.62f, -1.5f, 0.42f, {0.02f, -0.92f}, {0.72f, -0.05f, -0.95f}, 0, 0, 0.82f, 0.12f, 0.3f, 1, 0.66f, 0.98f, 1.6f, -1.6f, 0.78f, F_PILLAR_LAMP, 0};
}
VSpec keiVan() {      // one-box kei van, 3.4 x 1.48 x 1.89 m
  return {3.395f, 1.475f, 0.27f, 0.15f, 1.2f, -1.2f, 0.63f, 7.f, 4.f, 0.035f, 0.05f,
          {{-1.697f, 0.70f, 0.31f, 1.0f}, {-1.61f, 0.73f, 0.25f, 1.05f}, {0, 0.737f, 0.22f, 1.05f}, {1.2f, 0.732f, 0.22f, 1.0f}, {1.55f, 0.72f, 0.24f, 0.94f}, {1.697f, 0.68f, 0.3f, 0.86f}},
          {{-1.66f, 0.70f, 1.0f, 1.08f}, {-1.58f, 0.69f, 1.0f, 1.83f}, {0.5f, 0.69f, 1.0f, 1.87f}, {0.92f, 0.69f, 1.0f, 1.82f}, {1.5f, 0.70f, 0.96f, 1.02f}},
          5.5f, 0.07f, 0.66f, -1.5f, 0.9f, {0.25f, -0.75f}, {0.85f, 0.2f, -0.8f}, 0, 0, 0.84f, 0.12f, 0.22f, 1, 0.62f, 0.98f, 0, 0, 0.98f, F_BLACK_BUMPER | F_PAINT_PILLAR, 3};
}
VSpec hatchback() {   // compact five-door, 3.99 x 1.695 x 1.51 m
  return {3.99f, 1.695f, 0.3f, 0.185f, 1.2f, -1.335f, 0.735f, 5.5f, 3.4f, 0.05f, 0.1f,
          {{-1.995f, 0.76f, 0.34f, 0.93f}, {-1.9f, 0.82f, 0.26f, 0.99f}, {-1.2f, 0.845f, 0.21f, 1.0f}, {0, 0.845f, 0.2f, 0.98f}, {0.8f, 0.84f, 0.2f, 0.94f}, {1.4f, 0.83f, 0.21f, 0.85f}, {1.8f, 0.80f, 0.23f, 0.75f}, {1.995f, 0.71f, 0.31f, 0.64f}},
          {{-1.94f, 0.78f, 0.92f, 0.98f}, {-1.66f, 0.745f, 0.92f, 1.38f}, {-1.0f, 0.735f, 0.92f, 1.495f}, {-0.1f, 0.735f, 0.92f, 1.51f}, {0.35f, 0.74f, 0.92f, 1.44f}, {1.18f, 0.78f, 0.86f, 0.9f}},
          3.6f, 0.2f, 0.6f, -1.5f, 0.12f, {-0.08f, -1.05f}, {0.72f, -0.1f, -1.05f}, 0, 0, 0.7f, 0.12f, 0.42f, 1, 0.72f, 0.97f, 1.37f, -1.69f, 0.82f, 0, 1};
}
VSpec saloon() {      // four-door saloon, 4.6 x 1.7 x 1.46 m
  return {4.6f, 1.7f, 0.31f, 0.2f, 1.4f, -1.33f, 0.735f, 6.f, 3.2f, 0.05f, 0.1f,
          {{-2.3f, 0.78f, 0.34f, 0.87f}, {-2.17f, 0.83f, 0.27f, 0.96f}, {-1.5f, 0.846f, 0.22f, 0.975f}, {-0.5f, 0.85f, 0.21f, 0.96f}, {0.6f, 0.85f, 0.21f, 0.94f}, {1.4f, 0.84f, 0.22f, 0.89f}, {2.05f, 0.82f, 0.24f, 0.82f}, {2.3f, 0.76f, 0.3f, 0.72f}},
          {{-1.62f, 0.78f, 0.9f, 0.98f}, {-1.05f, 0.74f, 0.9f, 1.42f}, {-0.3f, 0.735f, 0.9f, 1.465f}, {0.2f, 0.735f, 0.9f, 1.45f}, {1.0f, 0.78f, 0.88f, 0.96f}},
          3.4f, 0.24f, 0.6f, -0.95f, 0.25f, {-0.3f}, {0.62f, -0.3f, -1.12f}, 0, 0, 0.72f, 0.11f, 0.4f, 0, 0.78f, 0.9f, 1.02f, -1.5f, 0.72f, 0, 1};
}
VSpec estate() {      // estate car, 4.5 x 1.695 x 1.48 m
  return {4.5f, 1.695f, 0.31f, 0.195f, 1.36f, -1.3f, 0.735f, 6.f, 3.2f, 0.05f, 0.1f,
          {{-2.25f, 0.77f, 0.34f, 0.9f}, {-2.14f, 0.825f, 0.27f, 0.97f}, {-1.5f, 0.846f, 0.22f, 0.98f}, {-0.5f, 0.848f, 0.21f, 0.96f}, {0.6f, 0.848f, 0.21f, 0.94f}, {1.35f, 0.84f, 0.22f, 0.88f}, {2.0f, 0.815f, 0.24f, 0.8f}, {2.25f, 0.75f, 0.3f, 0.7f}},
          {{-2.2f, 0.78f, 0.9f, 0.97f}, {-1.92f, 0.745f, 0.9f, 1.38f}, {-1.1f, 0.738f, 0.9f, 1.46f}, {-0.3f, 0.735f, 0.9f, 1.475f}, {0.2f, 0.735f, 0.9f, 1.455f}, {0.98f, 0.78f, 0.88f, 0.95f}},
          3.6f, 0.22f, 0.6f, -1.75f, 0.25f, {-0.3f, -1.25f}, {0.6f, -0.3f, -1.15f}, 0, 0, 0.71f, 0.11f, 0.4f, 1, 0.74f, 0.96f, 1.36f, -1.95f, 0.7f, F_ROOF_RAIL, 1};
}
VSpec minivan() {     // family minivan, 4.7 x 1.695 x 1.85 m
  return {4.695f, 1.695f, 0.315f, 0.195f, 1.42f, -1.43f, 0.735f, 7.f, 4.f, 0.045f, 0.06f,
          {{-2.347f, 0.76f, 0.35f, 1.0f}, {-2.25f, 0.82f, 0.27f, 1.06f}, {-1.0f, 0.846f, 0.21f, 1.07f}, {0.6f, 0.846f, 0.21f, 1.05f}, {1.45f, 0.84f, 0.22f, 0.99f}, {2.0f, 0.82f, 0.23f, 0.9f}, {2.25f, 0.79f, 0.26f, 0.82f}, {2.347f, 0.72f, 0.33f, 0.72f}},
          {{-2.31f, 0.79f, 1.0f, 1.08f}, {-2.17f, 0.765f, 1.0f, 1.74f}, {-1.0f, 0.758f, 1.0f, 1.84f}, {0.4f, 0.758f, 1.0f, 1.84f}, {0.95f, 0.758f, 1.0f, 1.75f}, {1.86f, 0.79f, 0.96f, 1.02f}},
          4.6f, 0.12f, 0.62f, -2.05f, 0.72f, {0.38f, -0.72f, -1.72f}, {1.1f, 0.38f, -0.72f}, 0, 0, 0.8f, 0.12f, 0.45f, 1, 0.74f, 1.04f, 1.72f, -2.22f, 1.25f, F_PILLAR_LAMP, 1};
}
VSpec taxiSaloon() {  // the boxy three-box taxi, 4.59 x 1.695 x 1.52 m
  VSpec v = {4.59f, 1.695f, 0.305f, 0.185f, 1.38f, -1.3f, 0.73f, 8.f, 4.f, 0.04f, 0.06f,
          {{-2.295f, 0.79f, 0.35f, 0.9f}, {-2.19f, 0.835f, 0.28f, 0.97f}, {-1.5f, 0.846f, 0.23f, 0.985f}, {-0.5f, 0.848f, 0.22f, 0.975f}, {0.6f, 0.848f, 0.22f, 0.96f}, {1.4f, 0.84f, 0.23f, 0.93f}, {2.1f, 0.83f, 0.25f, 0.88f}, {2.295f, 0.79f, 0.31f, 0.8f}},
          {{-1.52f, 0.79f, 0.92f, 1.0f}, {-1.15f, 0.755f, 0.92f, 1.45f}, {-0.3f, 0.75f, 0.92f, 1.5f}, {0.3f, 0.75f, 0.92f, 1.485f}, {0.88f, 0.79f, 0.9f, 0.98f}},
          4.4f, 0.16f, 0.62f, -1.02f, 0.32f, {-0.28f}, {0.6f, -0.28f, -1.1f}, 0, 0, 0.76f, 0.12f, 0.3f, 0, 0.74f, 0.88f, 0, 0, 0.72f, F_TAXI | F_FENDER_MIRROR | F_CHROME, 0};
  return v;
}
VSpec taxiTall() {    // the tall purpose-built taxi, 4.4 x 1.695 x 1.75 m
  return {4.4f, 1.695f, 0.3f, 0.185f, 1.33f, -1.42f, 0.735f, 6.5f, 3.8f, 0.045f, 0.07f,
          {{-2.2f, 0.76f, 0.35f, 0.98f}, {-2.1f, 0.82f, 0.27f, 1.03f}, {-1.0f, 0.845f, 0.22f, 1.04f}, {0.5f, 0.845f, 0.22f, 1.02f}, {1.3f, 0.84f, 0.22f, 0.97f}, {1.85f, 0.82f, 0.24f, 0.88f}, {2.1f, 0.79f, 0.26f, 0.8f}, {2.2f, 0.72f, 0.33f, 0.7f}},
          {{-2.16f, 0.79f, 0.97f, 1.05f}, {-1.98f, 0.76f, 0.97f, 1.62f}, {-1.0f, 0.752f, 0.97f, 1.74f}, {0.2f, 0.752f, 0.97f, 1.74f}, {0.72f, 0.752f, 0.97f, 1.65f}, {1.52f, 0.79f, 0.93f, 0.99f}},
          4.4f, 0.13f, 0.62f, -1.85f, 0.5f, {0.2f, -0.95f}, {0.95f, 0.2f, -0.95f}, 0, 0, 0.8f, 0.11f, 0.4f, 1, 0.72f, 1.0f, 1.6f, -2.02f, 1.02f, F_TAXI | F_PILLAR_LAMP, 0};
}
VSpec van() {         // cab-over delivery van, 4.7 x 1.695 x 1.98 m
  return {4.695f, 1.695f, 0.33f, 0.195f, 1.56f, -1.02f, 0.73f, 8.f, 4.5f, 0.04f, 0.05f,
          {{-2.347f, 0.78f, 0.36f, 1.05f}, {-2.27f, 0.83f, 0.29f, 1.1f}, {0, 0.846f, 0.24f, 1.1f}, {1.6f, 0.84f, 0.24f, 1.07f}, {2.1f, 0.83f, 0.25f, 1.01f}, {2.28f, 0.80f, 0.28f, 0.95f}, {2.347f, 0.75f, 0.35f, 0.87f}},
          {{-2.315f, 0.80f, 1.04f, 1.12f}, {-2.22f, 0.787f, 1.04f, 1.9f}, {0, 0.782f, 1.04f, 1.97f}, {1.2f, 0.782f, 1.04f, 1.95f}, {1.56f, 0.782f, 1.04f, 1.86f}, {2.22f, 0.80f, 1.0f, 1.07f}},
          6.f, 0.06f, 0.68f, -2.15f, 1.3f, {0.9f}, {1.5f, 0.9f, -0.3f}, -2.16f, 0.82f, 0.86f, 0.13f, 0.2f, 1, 0.66f, 1.05f, 0, 0, 1.62f, F_BLACK_BUMPER | F_PAINT_PILLAR, 3};
}

// kei truck: the cab of a kei van with a drop-side bed behind it, 3.4 x 1.48 x 1.78 m
CarModel buildKeiTruck(Scene &S, int plateNo) {
  VSpec T = {3.395f, 1.475f, 0.265f, 0.145f, 0.98f, -0.93f, 0.63f, 7.f, 4.f, 0.03f, 0.05f,
             {{0.36f, 0.70f, 0.34f, 0.98f}, {0.45f, 0.73f, 0.27f, 1.0f}, {1.3f, 0.732f, 0.25f, 1.0f}, {1.58f, 0.72f, 0.26f, 0.97f}, {1.697f, 0.68f, 0.33f, 0.9f}},
             {{0.39f, 0.70f, 0.96f, 1.04f}, {0.47f, 0.69f, 0.96f, 1.74f}, {1.0f, 0.69f, 0.96f, 1.765f}, {1.3f, 0.685f, 0.96f, 1.7f}, {1.67f, 0.70f, 0.93f, 1.0f}},
             5.5f, 0.07f, 0.66f, 0.5f, 1.22f, {}, {0.62f}, 0, 0, 0.74f, 0.11f, 0.16f, 1, 0, 0, 0, 0, 1.36f, F_BLACK_BUMPER | F_PAINT_PILLAR | F_NO_REAR | F_NO_SKIRT, 3};
  CarModel M = buildVeh(S, T, TK_KEITRUCK, plateNo, [&](const BodyShape &, const BodyShape &) {
    const Surf frame{hex(0x18191b), 0.7f}, deck{hex(0x2a2c2e), 0.8f};
    float z0 = -1.697f, z1 = 0.32f, zc = (z0 + z1) / 2, len = z1 - z0, hw = 0.705f;
    box(S, v3(0, 0.42f, zc + 0.1f), 0.72f, 0.16f, len + 0.3f, 0, frame, 0, true);                 // chassis
    box(S, v3(0, 0.6f, zc), hw * 2, 0.06f, len, 0, PAINT, 0, true);                             // bed floor edge
    box(S, v3(0, 0.635f, zc), hw * 2 - 0.08f, 0.012f, len - 0.08f, 0, deck);
    for (float sx : {-1.f, 1.f}) box(S, v3(sx * (hw - 0.018f), 0.78f, zc), 0.036f, 0.3f, len, 0, PAINT, 0, true);   // drop sides
    box(S, v3(0, 0.78f, z0 + 0.018f), hw * 2, 0.3f, 0.036f, 0, PAINT, 0, true);                 // tail gate
    box(S, v3(0, 0.78f, z1 - 0.018f), hw * 2, 0.3f, 0.036f, 0, PAINT, 0, true);
    for (float sx : {-1.f, 1.f}) { limb(S, v3(sx * (hw - 0.05f), 0.93f, z1 - 0.04f), v3(sx * (hw - 0.05f), 1.72f, z1 - 0.04f), 0.035f, 0.035f, frame); }   // guard frame behind the cab
    limb(S, v3(-hw + 0.05f, 1.72f, z1 - 0.04f), v3(hw - 0.05f, 1.72f, z1 - 0.04f), 0.035f, 0.035f, frame);
    limb(S, v3(-hw + 0.05f, 1.35f, z1 - 0.04f), v3(hw - 0.05f, 1.35f, z1 - 0.04f), 0.03f, 0.03f, frame);
    for (float sx : {-1.f, 1.f}) for (float z : {-1.25f, -0.6f}) box(S, v3(sx * (hw + 0.003f), 0.78f, z), 0.01f, 0.3f, 0.03f, 0, frame, 0, true);   // gate hinges
    for (float sx : {-1.f, 1.f}) {   // lamps under the gate, mud flaps
      box(S, v3(sx * 0.52f, 0.5f, z0 + 0.01f), 0.2f, 0.09f, 0.04f, 0, TAIL);
      box(S, v3(sx * 0.66f, 0.5f, z0 + 0.01f), 0.07f, 0.09f, 0.04f, 0, sx > 0 ? IND_L : IND_R);
      box(S, v3(sx * 0.62f, 0.3f, -0.93f - 0.34f), 0.2f, 0.26f, 0.015f, 0, frame, 0, true);
      box(S, v3(sx * 0.63f, 0.56f, -0.93f), 0.2f, 0.03f, 0.74f, 0, frame, 0, true);             // rear mudguards
    }
    plate(S, 0.47f, z0 - 0.012f, -1, plateNo);
  });
  M.tail[0] = 0.52f; M.tail[1] = 0.5f; M.tail[2] = -1.7f;
  return M;
}

// 2-tonne box truck: cab-over cab, aluminium box, 6.1 x 2.0 x 2.9 m
CarModel buildBoxTruck(Scene &S, int plateNo) {
  VSpec T = {6.1f, 2.0f, 0.36f, 0.22f, 1.95f, -1.4f, 0.8f, 8.f, 4.5f, 0.035f, 0.04f,
             {{1.5f, 0.89f, 0.5f, 1.25f}, {1.6f, 0.925f, 0.42f, 1.27f}, {2.6f, 0.93f, 0.4f, 1.27f}, {2.93f, 0.92f, 0.42f, 1.24f}, {3.05f, 0.875f, 0.5f, 1.16f}},
             {{1.53f, 0.895f, 1.2f, 1.3f}, {1.62f, 0.885f, 1.2f, 2.2f}, {2.3f, 0.885f, 1.2f, 2.23f}, {2.62f, 0.88f, 1.2f, 2.13f}, {3.01f, 0.895f, 1.17f, 1.26f}},
             6.f, 0.06f, 0.68f, 1.66f, 2.5f, {}, {1.82f}, 0, 0, 0.88f, 0.13f, 0.2f, 1, 0, 0, 0, 0, 2.6f, F_NO_REAR | F_NO_SKIRT | F_PAINT_PILLAR, 2};
  CarModel M = buildVeh(S, T, TK_TRUCK, plateNo, [&](const BodyShape &, const BodyShape &) {
    const Surf frame{hex(0x151617), 0.7f}, alu{hex(0xb9bcc0), 0.42f, MAT_METAL}, rail{hex(0x8d9196), 0.35f, MAT_METAL};
    float z0 = -3.05f, z1 = 1.4f, zc = (z0 + z1) / 2, len = z1 - z0, hw = 1.0f, y0 = 0.98f, y1 = 2.9f;
    box(S, v3(0, 0.72f, -0.6f), 0.86f, 0.22f, 5.0f, 0, frame, 0, true);                         // chassis rails
    box(S, v3(0, (y0 + y1) / 2, zc), hw * 2, y1 - y0, len, 0, PAINT, 0, true);                 // the box: painted panels...
    for (float sx : {-1.f, 1.f}) {                                                              // ...in aluminium frames
      for (float y : {y0 + 0.03f, y1 - 0.03f}) box(S, v3(sx * (hw + 0.004f), y, zc), 0.02f, 0.07f, len + 0.02f, 0, rail, 0, true);
      for (float z : {z0 + 0.03f, z1 - 0.03f}) box(S, v3(sx * (hw + 0.004f), (y0 + y1) / 2, z), 0.02f, y1 - y0, 0.07f, 0, rail, 0, true);
      for (int k = 1; k < 8; k++) box(S, v3(sx * (hw + 0.002f), (y0 + y1) / 2, z0 + len * k / 8), 0.012f, y1 - y0 - 0.1f, 0.022f, 0, alu, 0, true);   // ribs
      box(S, v3(sx * 0.93f, 0.62f, -0.2f), 0.04f, 0.34f, 1.9f, 0, alu, 0, true);                 // side guard
      for (float z : {1.2f, 0.0f, -1.2f, -2.4f}) box(S, v3(sx * (hw + 0.012f), y0 - 0.05f, z), 0.02f, 0.035f, 0.07f, 0, MARKER);   // marker lamps along the sill
      box(S, v3(sx * 0.8f, 0.62f, -1.4f), 0.32f, 0.04f, 0.95f, 0, frame, 0, true);               // mudguard
      box(S, v3(sx * 0.8f, 0.45f, -1.9f), 0.3f, 0.36f, 0.015f, 0, frame, 0, true);               // mud flap
    }
    box(S, v3(0, y1 + 0.004f, zc), hw * 2 + 0.03f, 0.03f, len + 0.03f, 0, rail, 0, true);
    // rear doors: two leaves, lock rods, hinges
    box(S, v3(0, (y0 + y1) / 2, z0 - 0.006f), 0.02f, y1 - y0 - 0.08f, 0.014f, 0, frame, 0, true);
    for (float sx : {-1.f, 1.f}) {
      box(S, v3(sx * 0.3f, (y0 + y1) / 2, z0 - 0.012f), 0.025f, y1 - y0 - 0.06f, 0.025f, 0, rail, 0, true);
      box(S, v3(sx * 0.3f, y0 + 0.75f, z0 - 0.025f), 0.16f, 0.03f, 0.02f, 0, rail, 0, true);
      box(S, v3(sx * (hw - 0.03f), (y0 + y1) / 2, z0 - 0.004f), 0.06f, y1 - y0, 0.02f, 0, rail, 0, true);
      box(S, v3(sx * 0.72f, 0.82f, z0 + 0.0f), 0.3f, 0.11f, 0.05f, 0, TAIL);                     // lamp bars under the floor
      box(S, v3(sx * 0.92f, 0.82f, z0 + 0.0f), 0.09f, 0.11f, 0.05f, 0, sx > 0 ? IND_L : IND_R);
      box(S, v3(sx * 0.5f, 0.82f, z0 + 0.0f), 0.1f, 0.11f, 0.05f, 0, REVERSE);
    }
    box(S, v3(0, y1 - 0.03f, z0 - 0.004f), hw * 2, 0.07f, 0.02f, 0, rail, 0, true);
    box(S, v3(0, y0 + 0.03f, z0 - 0.004f), hw * 2, 0.07f, 0.02f, 0, rail, 0, true);
    box(S, v3(0, 0.58f, z0 + 0.06f), 1.8f, 0.1f, 0.08f, 0, frame, 0, true);                     // under-run bar
    box(S, v3(-0.62f, 0.62f, 0.5f), 0.36f, 0.34f, 0.7f, 0, alu, 0, true);                       // fuel tank
    box(S, v3(0.6f, 0.66f, 0.6f), 0.3f, 0.3f, 0.45f, 0, frame, 0, true);                        // battery box
    for (float sx : {-1.f, 1.f}) box(S, v3(sx * 0.9f, 2.26f, 2.9f), 0.05f, 0.03f, 0.05f, 0, MARKER, 0, true);   // cab roof markers
    plate(S, 0.82f, z0 - 0.03f, -1, plateNo, 1.33f);
  });
  M.tail[0] = 0.72f; M.tail[1] = 0.82f; M.tail[2] = -3.08f;
  return M;
}

// city bus (one-man, two doors on the kerb side), 10.5 x 2.49 x 3.06 m
CarModel buildBus(Scene &S, int plateNo, uint32_t bandCol, uint32_t skirtCol) {
  CarModel M;
  const float L = 10.5f, W = 2.49f, r = 0.48f;
  M.type = 8 + TK_BUS; M.kind = TK_BUS; M.L = L; M.W = W; M.wheelR = r; M.zF = 2.95f; M.zR = -2.4f; M.track = 1.02f; M.tireW = 0.29f;
  M.body.first = uint32_t(S.idx.size());
  BodyShape B;
  B.st = {{-5.25f, 1.18f, 0.44f, 2.98f}, {-5.12f, 1.24f, 0.38f, 3.04f}, {0, 1.245f, 0.36f, 3.05f}, {4.95f, 1.24f, 0.38f, 3.04f}, {5.17f, 1.22f, 0.42f, 3.0f}, {5.25f, 1.17f, 0.48f, 2.94f}};
  B.nx = 14; B.nyTop = 9; B.nyBot = 9; B.tumble = 0.02f; B.dome = 0.05f;
  float arch = r + 0.07f;
  M.track = 1.245f - M.tireW / 2 + 0.03f;   // flat sides: the wheels stand a little proud of them, in arches painted on (a section cut for the wheels would bend the whole side)
  const Surf band{hex(bandCol), 0.3f, MAT_CARPAINT}, skirt{hex(skirtCol), 0.32f, MAT_CARPAINT}, frame{hex(0x0c0c0d), 0.4f};
  const Surf lit = lampSurf(0x10141a, 0xdfe8e4, 0.12f, 1), sign = lampSurf(0x1a1206, 0xffa020, 1.5f, 1), rub{hex(0x0e0e10), 0.7f};
  const bool seeIn = !getenv("NS_DARKGLASS");
  if (!seeIn) { loft(S, B, B.z0(), B.z1(), -H, 3 * H, 0, PAINT, 0.5f, 32); caps(S, B, PAINT); }
  else {   // the skin is left open where the side windows and the windscreen are, so the inside can be seen
    const float w0 = 1.24f, w1 = 2.36f, za = -5.0f, zb = 5.06f;
    loft(S, B, B.z0(), za, -H, 3 * H, 0, PAINT, 0.5f, 32);
    loft(S, B, zb, B.z1(), -H, 3 * H, 0, PAINT, 0.5f, 32);
    loft(S, B, za, zb, -2, w0, 0, PAINT, 0.5f, 28, 1); loft(S, B, za, zb, -2, w0, 0, PAINT, 0.5f, 28, 2);
    float ta = B.tOf(0, w1);
    loft(S, B, za, zb, ta, PI - ta, 0, PAINT, 0.5f, 32);
    caps(S, B, PAINT, 2);
    float f0 = 5.25f + B.dome * 0.5f;
    box(S, v3(0, 0.83f, f0), 2.4f, 0.76f, 0.03f, 0, PAINT); box(S, v3(0, 2.95f, f0), 2.36f, 0.14f, 0.03f, 0, PAINT);
    for (float sx : {-1.f, 1.f}) box(S, v3(sx * 1.165f, 1.85f, f0), 0.12f, 1.4f, 0.03f, 0, PAINT);
  }
  loftYPair(S, B, B.z0() + 0.02f, B.z1() - 0.02f, -2, 0.78f, 0.004f, skirt, 0.5f);                 // skirt colour
  loftYPair(S, B, B.z0() + 0.02f, B.z1() - 0.02f, 0.78f, 1.02f, 0.004f, band, 0.5f);               // waist band
  for (float z : {M.zF, M.zR}) for (float sx : {-1.f, 1.f}) {   // wheel arches
    V3 c = v3(sx * 1.253f, r, z), n = v3(sx, 0, 0);
    for (int k = 0; k < 12; k++) { float a0 = k / 12.f * PI, a1 = (k + 1) / 12.f * PI; tri(S, c, c + v3(0, sinf(a0), cosf(a0)) * arch, c + v3(0, sinf(a1), cosf(a1)) * arch, n, MATTE); }
    quad(S, c + v3(0, -r + 0.34f, -arch), c + v3(0, -r + 0.34f, arch), c + v3(0, 0, arch), c + v3(0, 0, -arch), n, MATTE);
  }
  // Inside, as far as it shows through the glass: the lit saloon is a pale panel down the middle of the bus, so whoever sits by
  // a window is a silhouette against it from either side; a dark deck at the window sill hides everything lower; the driver
  // sits front right behind the windscreen with a bulkhead behind him.
  gSeats.clear();
  if (seeIn) {
    const Surf saloon = lampSurf(0x30343a, 0xdfe8e4, 0.34f, 1), deck{hex(0x15161a), 0.85f}, cab{hex(0x0e0f11), 0.8f};
    box(S, v3(0, 1.84f, -0.55f), 0.03f, 1.02f, 8.7f, 0, saloon, 0, false);
    box(S, v3(0, 1.26f, 0), W - 0.12f, 0.06f, 10.2f, 0, deck, 0, false);
    box(S, v3(0, 2.38f, 0), W - 0.12f, 0.04f, 10.2f, 0, cab, 0, true);          // ceiling
    box(S, v3(-0.55f, 1.8f, 3.86f), 1.3f, 1.1f, 0.04f, 0, lampSurf(0x30343a, 0xdfe8e4, 0.2f, 1), 0, false);   // the bulkhead behind the driver, catching the saloon's light
    box(S, v3(0, 1.3f, 4.95f), W - 0.3f, 0.12f, 0.5f, 0, cab, 0, false);        // dashboard
    occupants::Seat d;
    d.kind = occupants::DRIVER; d.hip = v3(-0.72f, 1.2f, 4.32f); d.recline = 0.3f; d.look = occupants::UNIFORM;
    d.wheel = d.hip + v3(0, 0.27f, 0.42f); d.wheelR = 0.18f; d.wheelTilt = 0.42f; d.foot = d.hip + v3(0.11f, -0.22f, 0.7f);
    occupants::addSteeringWheel(S, d.wheel, d.wheelR, d.wheelTilt);
    gSeats.push_back(d);
    occupants::Seat p;
    p.kind = occupants::PASSENGER; p.recline = 0.32f; p.chance = 0.5f; p.far = 1;
    for (float z = -4.45f; z < 3.4f; z += 0.87f) for (float x : {-0.86f, 0.86f}) {
      if (x > 0 && z > -1.0f && z < 0.9f) continue;   // the middle door
      p.hip = v3(x, 1.12f, z); p.foot = p.hip + v3(0.1f, -0.22f, 0.55f);
      gSeats.push_back(p);
      box(S, v3(x, 1.5f, z - 0.27f), 0.42f, 0.5f, 0.06f, 0, deck, -0.12f, false);   // seat back
    }
  }
  // side windows: lit from inside, between dark pillars; the kerb side (+x) has the two doors
  const float wy0 = 1.3f, wy1 = 2.3f;
  if (!seeIn) loftYPair(S, B, -5.0f, 4.72f, wy0 - 0.05f, wy1 + 0.05f, 0.005f, frame, 0.5f);
  else {   // only the pillars and the rails: the panes between them are see-through
    for (float z = -4.9f; z < 4.75f; z += 1.36f) loftYPair(S, B, z - 0.06f, z + 0.05f, wy0 - 0.05f, wy1 + 0.05f, 0.005f, frame, 0.5f);
    loftYPair(S, B, -5.0f, 4.72f, wy0 - 0.06f, wy0, 0.005f, frame, 0.5f); loftYPair(S, B, -5.0f, 4.72f, wy1, wy1 + 0.06f, 0.005f, frame, 0.5f);
  }
  for (float sx : {1.f, -1.f}) {
    auto win = [&](float za, float zb, const Surf &sf, float ya = -1, float yb = -1) {
      loft(S, B, za, zb, ya < 0 ? wy0 : ya, yb < 0 ? wy1 : yb, 0.009f, sf, 0.5f, 28, sx > 0 ? 1 : 2);
    };
    std::vector<std::pair<float, float>> doors;
    if (sx > 0) doors = {{3.75f, 4.6f}, {-0.6f, 0.55f}};
    for (float z = -4.9f; z < 4.6f; z += 1.36f) {
      float za = z + 0.05f, zb = std::min(z + 1.31f, 4.66f);
      bool door = false;
      for (auto &d : doors) if (za < d.second && zb > d.first) door = true;
      if (!door) win(za, zb, seeIn ? CABGLASS : lit);
    }
    for (auto &d : doors) {   // glazed folding doors, down to the step
      win(d.first, d.second, frame, 0.42f, 2.32f);
      float m = (d.first + d.second) / 2;
      if (sx > 0) { loft(S, B, d.first + 0.06f, m - 0.03f, 0.55f, 2.2f, 0.013f, lit, 0.5f, 28, 1); loft(S, B, m + 0.03f, d.second - 0.06f, 0.55f, 2.2f, 0.013f, lit, 0.5f, 28, 1); }
    }
    win(4.72f, 5.05f, seeIn ? CABGLASS : GLASS, 1.2f, 2.3f);   // driver's side glass / front quarter
  }
  // front: big screen, destination sign above it, lamps, bumper
  float fz = 5.25f + B.dome * 0.9f;
  box(S, v3(0, 1.82f, fz + 0.003f), 2.22f, 1.26f, 0.02f, 0, seeIn ? CABGLASS : GLASS);
  box(S, v3(0, 2.68f, fz + 0.003f), 2.22f, 0.42f, 0.02f, 0, frame);
  box(S, v3(-0.14f, 2.68f, fz + 0.012f), 1.3f, 0.2f, 0.012f, 0, sign);
  box(S, v3(0.86f, 2.68f, fz + 0.012f), 0.22f, 0.2f, 0.012f, 0, sign);
  box(S, v3(0, 1.82f, fz + 0.012f), 0.03f, 1.26f, 0.012f, 0, frame);
  for (float sx : {-1.f, 1.f}) {
    box(S, v3(sx * 0.86f, 0.86f, fz + 0.004f), 0.42f, 0.16f, 0.03f, 0, HEAD);
    box(S, v3(sx * 1.13f, 0.86f, fz - 0.01f), 0.1f, 0.14f, 0.03f, 0, sx > 0 ? IND_L : IND_R);
    limb(S, v3(sx * 1.22f, 2.3f, 5.05f), v3(sx * 1.48f, 2.38f, 5.3f), 0.03f, 0.03f, frame);        // mirror arms
    box(S, v3(sx * 1.5f, 2.2f, 5.32f), 0.05f, 0.4f, 0.2f, 0, frame, 0, true);
    box(S, v3(sx * 0.95f, 3.02f, 5.1f), 0.06f, 0.035f, 0.05f, 0, MARKER, 0, true);
  }
  box(S, v3(0, 0.58f, fz + 0.006f), 2.36f, 0.3f, 0.03f, 0, frame);
  plate(S, 0.6f, fz + 0.026f, 1, plateNo, 1.33f);
  // rear: window, small route sign, engine cover, lamps
  float rz = -5.25f - B.dome * 0.9f;
  box(S, v3(0, 2.0f, rz - 0.003f), 2.0f, 0.8f, 0.02f, 0, lit);
  box(S, v3(0, 2.62f, rz - 0.003f), 1.1f, 0.24f, 0.02f, 0, frame);
  box(S, v3(0, 2.62f, rz - 0.012f), 0.9f, 0.16f, 0.012f, 0, sign);
  box(S, v3(0, 1.12f, rz - 0.003f), 1.7f, 0.6f, 0.02f, 0, frame);
  for (int k = 0; k < 6; k++) box(S, v3(0, 0.9f + k * 0.09f, rz - 0.012f), 1.5f, 0.03f, 0.012f, 0, MATTE);
  for (float sx : {-1.f, 1.f}) {
    box(S, v3(sx * 1.04f, 1.0f, rz - 0.004f), 0.16f, 0.3f, 0.03f, 0, TAIL);
    box(S, v3(sx * 1.04f, 1.3f, rz - 0.004f), 0.16f, 0.22f, 0.03f, 0, sx > 0 ? IND_L : IND_R);
    box(S, v3(sx * 1.04f, 0.76f, rz - 0.004f), 0.16f, 0.12f, 0.03f, 0, REVERSE);
    box(S, v3(sx * 0.9f, 2.9f, rz - 0.004f), 0.2f, 0.05f, 0.03f, 0, STOP);
  }
  box(S, v3(0, 0.56f, rz - 0.006f), 2.36f, 0.26f, 0.03f, 0, frame);
  plate(S, 0.74f, rz - 0.026f, -1, plateNo, 1.33f);
  // roof: air-conditioning unit, vents
  box(S, v3(0, 3.13f, -1.0f), 1.7f, 0.2f, 2.6f, 0, {hex(0xd0d2d4), 0.5f}, 0, true);
  box(S, v3(0, 3.1f, 2.6f), 0.7f, 0.1f, 0.7f, 0, {hex(0xd0d2d4), 0.5f}, 0, true);
  box(S, v3(0, 0.3f, 0), W * 0.86f, 0.1f, L * 0.92f, 0, MATTE, 0, true);
  for (float z : {M.zF, M.zR}) for (float sx : {-1.f, 1.f}) box(S, v3(sx * (W / 2 - 0.3f), r + 0.14f, z), 0.4f, arch * 1.5f, arch * 1.9f, 0, MATTE, 0, true);
  M.body.count = uint32_t(S.idx.size()) - M.body.first;
  M.wheel = wheelMesh(S, r, M.tireW, 2);
  M.head[0] = 0.86f; M.head[1] = 0.86f; M.head[2] = fz + 0.03f;
  M.tail[0] = 1.04f; M.tail[1] = 1.0f; M.tail[2] = rz - 0.03f;
  return M;
}

// ---------------------------------------------------------------------------------------------------------------------------
// two-wheelers: a converted model, its lamps, and somebody riding it
// ---------------------------------------------------------------------------------------------------------------------------
struct BikeSpec {
  const char *file; bool flip;
  float seatY, seatZ, handY, handZ, handX, footY, footZ, footX;   // where the rider touches it
  float headY, headZ, tailY, tailZ;                               // lamps
  float lean;                                                     // how far the rider leans forward (0 upright)
  uint32_t jacket, helmet;
};
bool buildBike(Scene &S, const char *dir, const BikeSpec &K0, int kind, bool rider, CarModel &M, occupants::Seat *seat = nullptr) {
  BikeSpec K = K0;
  std::string path = std::string(dir) + "/" + K.file;
  FILE *f = fopen(path.c_str(), "rb");
  if (!f) { fprintf(stderr, "traffic: %s is missing\n", path.c_str()); return false; }
  char magic[4]; uint32_t n = 0;
  bool ok = fread(magic, 1, 4, f) == 4 && memcmp(magic, "NSV1", 4) == 0 && fread(&n, 4, 1, f) == 1 && n > 0 && n < 200000 && n % 3 == 0;
  struct Rec { float p[3]; int8_t n[3]; uint8_t kind, c[3], rough; };
  static_assert(sizeof(Rec) == 20, "nsv record");
  std::vector<Rec> rec(ok ? n : 0);
  ok = ok && fread(rec.data(), sizeof(Rec), n, f) == n;
  fclose(f);
  if (!ok) { fprintf(stderr, "traffic: %s is damaged\n", path.c_str()); return false; }
  M = CarModel();
  M.type = 8 + kind; M.kind = kind;
  M.body.first = uint32_t(S.idx.size());
  V3 lo = v3(1e9f, 1e9f, 1e9f), hi = -lo;
  float sg = K.flip ? -1.f : 1.f;
  for (auto &q : rec) {
    V3 p = v3(q.p[0] * sg, q.p[1], q.p[2] * sg), nn = simd_normalize(v3(q.n[0] * sg, q.n[1], q.n[2] * sg) + v3(0, 1e-4f, 0));
    if (!std::isfinite(p.x + p.y + p.z)) p = v3(0, 0.3f, 0);
    lo = simd_min(lo, p); hi = simd_max(hi, p);
    Col c{powf(q.c[0] / 255.f, 2.2f), powf(q.c[1] / 255.f, 2.2f), powf(q.c[2] / 255.f, 2.2f)};
    float rough = q.rough / 255.f;
    Surf s = q.kind == 1 ? PAINT : q.kind == 2 ? Surf{c, rough, MAT_CARPAINT} : q.kind == 4 ? Surf{c, rough, MAT_METAL} : Surf{c, rough};
    S.idx.push_back(addVert(S, p, nn, s, p.z + 0.01f, p.y));
  }
  M.L = hi.z - lo.z; M.W = std::max(0.62f, hi.x - lo.x);
  {   // the lamps and the rider go where the model really is: its foremost / rearmost surface at lamp height, the top of its seat
    float hz = -1e9f, tz = 1e9f, sy = 0;
    for (auto &q : rec) {
      float x = q.p[0] * sg, y = q.p[1], z = q.p[2] * sg;
      if (fabsf(x) < 0.15f && fabsf(y - K.headY) < 0.1f) hz = std::max(hz, z);
      if (fabsf(x) < 0.15f && fabsf(y - K.tailY) < 0.1f) tz = std::min(tz, z);
      if (fabsf(x) < 0.12f && fabsf(z - K.seatZ) < 0.12f && y < 0.95f) sy = std::max(sy, y);
    }
    if (hz > -1e8f) K.headZ = hz + 0.015f;
    if (tz < 1e8f) K.tailZ = tz - 0.02f;
    if (sy > 0.5f) K.seatY = sy - 0.02f;
    // the grips: the widest part of the handlebar (mirrors, where a model has them, stand higher and are passed over)
    float wide = 0, low = 1e9f; V3 g = v3(0, 0, 0); int gn = 0;
    for (auto &q : rec) if (q.p[2] * sg > 0 && q.p[1] > 0.7f) wide = std::max(wide, fabsf(q.p[0]));
    for (auto &q : rec) if (q.p[2] * sg > 0 && q.p[1] > 0.7f && fabsf(q.p[0]) > wide - 0.04f) low = std::min(low, q.p[1]);
    for (auto &q : rec) if (q.p[2] * sg > 0 && q.p[1] > 0.7f && q.p[1] < low + 0.07f && fabsf(q.p[0]) > wide - 0.05f) { g += v3(fabsf(q.p[0]), q.p[1], q.p[2] * sg); gn++; }
    if (gn > 0 && wide > 0.2f) { g /= float(gn); K.handX = g.x - 0.035f; K.handY = g.y; K.handZ = g.z; }
    if (getenv("NS_OCCDBG")) fprintf(stderr, "bike %s: seat top %.2f at z %.2f, grips %.2f %.2f %.2f (%d points), feet %.2f %.2f %.2f\n", K.file, K.seatY, K.seatZ, K.handX, K.handY, K.handZ, gn, K.footX, K.footY, K.footZ);
  }
  if (seat) {   // where a rider touches this model (occupants.inc poses a real character to fit)
    bool moto = kind == TK_MOTO;
    seat->kind = occupants::RIDER;
    seat->hip = v3(0, K.seatY + 0.105f, K.seatZ);
    seat->grip = v3(K.handX, K.handY, K.handZ);
    seat->foot = v3(K.footX, K.footY, K.footZ);
    seat->recline = -K.lean; seat->footPitch = moto ? 0.22f : 0.04f;
    seat->helmet = moto ? occupants::H_FULL : occupants::H_SCOOTER;
    seat->box = moto ? 0 : 0.34f;
    seat->boxAt = v3(0, K.seatY + 0.27f, std::max(K.seatZ - 0.62f, lo.z + 0.2f));
  }
  // lamps: one head lamp, a tail lamp, four indicators, a small plate
  float hz = K.headZ, hy = K.headY;
  for (int k = 0; k < 10; k++) {
    float a0 = k / 10.f * 2 * PI, a1 = (k + 1) / 10.f * 2 * PI;
    tri(S, v3(0, hy, hz), v3(cosf(a0) * 0.075f, hy + sinf(a0) * 0.075f, hz - 0.01f), v3(cosf(a1) * 0.075f, hy + sinf(a1) * 0.075f, hz - 0.01f), v3(0, 0, 1), HEAD);
  }
  box(S, v3(0, hy, hz - 0.05f), 0.17f, 0.17f, 0.08f, 0, TRIM, 0, true);
  box(S, v3(0, K.tailY, K.tailZ), 0.11f, 0.05f, 0.04f, 0, TAIL, 0, true);
  for (float sx : {-1.f, 1.f}) {
    box(S, v3(sx * 0.17f, hy - 0.09f, hz - 0.08f), 0.06f, 0.04f, 0.05f, 0, sx > 0 ? IND_L : IND_R, 0, true);
    box(S, v3(sx * 0.14f, K.tailY - 0.01f, K.tailZ + 0.03f), 0.06f, 0.04f, 0.05f, 0, sx > 0 ? IND_L : IND_R, 0, true);
  }
  plate(S, K.tailY - 0.13f, K.tailZ - 0.02f, -1, 3, 0.55f);
  if (rider && getenv("NS_OLDRIDER")) {   // (the box figure this game began with: real characters ride now, see occupants.inc)
    const Surf jacket{hex(K.jacket), 0.8f}, jeans{hex(0x161c2a), 0.85f}, boot{hex(0x0c0c0d), 0.7f}, glove{hex(0x101012), 0.7f}, shell{hex(K.helmet), 0.25f, MAT_CARPAINT}, visor{hex(0x050608), 0.06f, MAT_METAL};
    V3 hip = v3(0, K.seatY + 0.09f, K.seatZ), sh = hip + v3(0, 0.5f * cosf(K.lean), 0.5f * sinf(K.lean)), head = sh + v3(0, 0.2f, 0.04f + 0.05f * K.lean);
    limb(S, hip + v3(0, -0.06f, 0), sh, 0.36f, 0.22f, jacket);                         // trunk
    box(S, hip + v3(0, -0.02f, 0.02f), 0.34f, 0.16f, 0.26f, 0, jeans, 0, true);        // seat of the trousers
    limb(S, sh + v3(0, -0.02f, 0), sh + v3(0, 0.1f, 0.02f), 0.11f, 0.11f, jacket);     // neck
    sphere(S, head, 0.135f, shell, 1.05f, 1.1f);
    box(S, head + v3(0, 0.0f, 0.125f), 0.2f, 0.085f, 0.06f, 0, visor, 0, true);
    for (float sx : {-1.f, 1.f}) {
      V3 s0 = sh + v3(sx * 0.2f, -0.05f, 0), hand = v3(sx * K.handX, K.handY, K.handZ), elbow = (s0 + hand) * 0.5f + v3(sx * 0.05f, -0.09f, -0.04f);
      limb(S, s0, elbow, 0.1f, 0.1f, jacket); limb(S, elbow, hand, 0.085f, 0.085f, jacket);
      box(S, hand, 0.1f, 0.08f, 0.1f, 0, glove, 0, true);
      V3 h0 = hip + v3(sx * 0.11f, -0.03f, 0.02f), foot = v3(sx * K.footX, K.footY, K.footZ), knee = v3(sx * (K.footX + 0.03f), std::max(K.seatY + 0.02f, K.footY + 0.4f), std::max(hip.z + 0.36f, foot.z + 0.02f));
      float thigh = simd_distance(h0, knee);
      if (thigh > 0.48f) knee = h0 + (knee - h0) * (0.48f / thigh);
      limb(S, h0, knee, 0.14f, 0.14f, jeans); limb(S, knee, foot + v3(0, 0.06f, 0), 0.11f, 0.11f, jeans);
      box(S, foot + v3(0, 0.03f, 0.06f), 0.1f, 0.08f, 0.26f, 0, boot, 0, true);
    }
  }
  M.body.count = uint32_t(S.idx.size()) - M.body.first;
  M.wheel = MeshRange{};   // the wheels are part of the model and do not turn
  M.wheelR = 0.25f; M.zF = M.L * 0.36f; M.zR = -M.L * 0.36f; M.track = 0.01f; M.tireW = 0.1f;
  M.head[0] = 0.001f; M.head[1] = hy; M.head[2] = hz + 0.01f;
  M.tail[0] = 0.001f; M.tail[1] = K.tailY; M.tail[2] = K.tailZ - 0.02f;
  return true;
}

// ---------------------------------------------------------------------------------------------------------------------------
// the table
// ---------------------------------------------------------------------------------------------------------------------------
std::vector<TrafficType> gTypes;
std::vector<int> gParkedOnly;          // riderless two-wheelers (model indices), for parking
struct Weighted { uint32_t rgb; float w; };
// Japanese new-car colour shares, roughly: white and pearl a third, black a fifth, silver and grey a quarter, then blue, red, brown, the rest
const Weighted CAR_COLOURS[] = {{0xf2f2ee, 30}, {0xe6e4dc, 6}, {0x0c0d10, 20}, {0xa9adb2, 13}, {0x5d6166, 9}, {0x1c2d52, 5}, {0x3a6ea5, 2}, {0x8a1418, 4}, {0x4a3528, 3}, {0x9a8f78, 2}, {0x2f3a33, 2}, {0x6a707a, 3}, {0xc8b8a0, 1}};
const Weighted KEI_COLOURS[] = {{0xf2f2ee, 26}, {0xa9adb2, 14}, {0x0c0d10, 12}, {0xe9d9b4, 6}, {0xd9a4b0, 5}, {0x9cc4d8, 5}, {0xb7d2a8, 3}, {0xe0c040, 3}, {0x5d6166, 6}, {0x8a1418, 4}, {0x7a5a3a, 4}, {0x2a4a8a, 4}, {0xd86a2a, 2}};
const Weighted WORK_COLOURS[] = {{0xf2f2ee, 62}, {0xa9adb2, 22}, {0xdfe2e4, 8}, {0x2a4a8a, 3}, {0x2f5a3a, 3}, {0x5d6166, 2}};
const Weighted TRUCK_COLOURS[] = {{0xf2f2ee, 46}, {0xc4c8cc, 24}, {0x2a4a8a, 9}, {0x2f6a44, 8}, {0xd8b020, 5}, {0x8a1418, 4}, {0xe07a20, 4}};
const Weighted TAXI_PLAIN[] = {{0x0b0c0e, 46}, {0x12233f, 16}, {0x10382a, 10}, {0xe2b200, 14}, {0xb0b4b8, 8}, {0xd8601a, 6}};
const Weighted TAXI_BAND[] = {{0xf2f2ee, 60}, {0xe9e2c8, 25}, {0xc4c8cc, 15}};
const Weighted TAXI_TALL[] = {{0x13203c, 62}, {0x0b0c0e, 30}, {0xf2f2ee, 8}};
const Weighted BUS_COLOURS[] = {{0xf2f2ee, 70}, {0xe9e2c8, 30}};
const Weighted BIKE_COLOURS[] = {{0xf2f2ee, 22}, {0x0c0d10, 24}, {0xa9adb2, 12}, {0x8a1418, 12}, {0x2a4a8a, 10}, {0x9cc4d8, 6}, {0xe0c040, 5}, {0xd86a2a, 4}, {0x2f5a3a, 5}};
template <size_t N> Col pickCol(const Weighted (&a)[N], float u) {
  float tot = 0;
  for (auto &k : a) tot += k.w;
  float x = u * tot;
  for (auto &k : a) { if (x < k.w) return hex(k.rgb); x -= k.w; }
  return hex(a[0].rgb);
}
float hash01(uint32_t s) { s ^= s >> 16; s *= 0x7feb352du; s ^= s >> 15; s *= 0x846ca68bu; s ^= s >> 16; return float(s >> 8) / 16777216.f; }

std::vector<TrafficParked> gParked;
size_t gParkedFor = size_t(-1);
}  // namespace

const char *trafficKindName(int k) {
  static const char *N[TK_KINDS] = {"kei car", "kei truck", "kei van", "hatchback", "saloon", "estate", "minivan", "taxi", "delivery van", "box truck", "city bus", "scooter", "motorcycle"};
  return k >= 0 && k < TK_KINDS ? N[k] : "?";
}
const std::vector<TrafficType> &trafficTypes() { return gTypes; }
int trafficType(const char *name) { for (size_t i = 0; i < gTypes.size(); i++) if (!strcmp(gTypes[i].name, name)) return int(i); return -1; }
int trafficFirst(TrafficKind kind) { for (size_t i = 0; i < gTypes.size(); i++) if (gTypes[i].kind == kind) return int(i); return -1; }
const CarModel *trafficModel(const Scene &S, int type) { return type >= 0 && size_t(type) < gTypes.size() ? &S.npcCars[size_t(gTypes[size_t(type)].model)] : nullptr; }

simd_float4 trafficColour(int type, uint32_t seed) {
  if (type < 0 || size_t(type) >= gTypes.size()) return simd_make_float4(1, 1, 1, 1);
  const TrafficType &t = gTypes[size_t(type)];
  float u = hash01(seed * 2654435761u + 77u);
  Col c;
  switch (t.kind) {
    case TK_KEI: c = pickCol(KEI_COLOURS, u); break;
    case TK_KEITRUCK: case TK_KEIVAN: case TK_VAN: c = pickCol(WORK_COLOURS, u); break;
    case TK_TRUCK: c = pickCol(TRUCK_COLOURS, u); break;
    case TK_TAXI: c = !strcmp(t.name, "taxi_tall") ? pickCol(TAXI_TALL, u) : strstr(t.name, "band") ? pickCol(TAXI_BAND, u) : pickCol(TAXI_PLAIN, u); break;
    case TK_BUS: c = pickCol(BUS_COLOURS, u); break;
    case TK_SCOOTER: case TK_MOTO: c = pickCol(BIKE_COLOURS, u); break;
    default: c = pickCol(CAR_COLOURS, u);
  }
  return simd_make_float4(c.r, c.g, c.b, 1);
}

int trafficZone(float x, float z) {
  const float RX0 = -530, RX1 = 562, RZ0 = -578, RZ1 = 141;   // the loop round the centre (scene.cpp)
  if (z > 236) return TZ_NONE;
  if (x > RIVER_X - 40) return x > RIVER_X + 40 ? TZ_FARM : TZ_NONE;
  if (x < CANAL_X - 10) return z < -360 ? TZ_PORT : TZ_WEST;
  if (x > RX0 + 8 && x < RX1 - 8 && z > RZ0 + 8 && z < RZ1 - 8) return z < -150 ? (x < RAIL_X ? TZ_NEON : TZ_DOWNTOWN) : TZ_OLDTOWN;
  return TZ_BAND;
}
float trafficZoneWeight(int type, float x, float z, int cls) {
  if (type < 0 || size_t(type) >= gTypes.size()) return 0;
  //                                   neon  down  old   band  port  west  farm  none
  static const float Z[TK_KINDS][8] = {{0.45f, 0.4f, 0.9f, 0.75f, 0.3f, 1.0f, 1.0f, 0.5f},     // kei car
                                       {0.12f, 0.1f, 0.5f, 0.5f, 0.8f, 0.7f, 1.0f, 0.3f},      // kei truck
                                       {0.5f, 0.5f, 0.7f, 0.6f, 0.7f, 0.7f, 0.8f, 0.3f},       // kei van
                                       {0.7f, 0.7f, 0.8f, 0.8f, 0.35f, 0.9f, 0.8f, 0.6f},      // hatchback
                                       {0.7f, 0.85f, 0.6f, 0.75f, 0.35f, 0.7f, 0.6f, 0.7f},    // saloon
                                       {0.5f, 0.6f, 0.6f, 0.7f, 0.3f, 0.8f, 0.7f, 0.6f},       // estate
                                       {0.6f, 0.7f, 0.7f, 0.8f, 0.3f, 0.9f, 0.7f, 0.6f},       // minivan
                                       {1.0f, 0.85f, 0.3f, 0.25f, 0.05f, 0.12f, 0.04f, 0.1f},  // taxi
                                       {0.45f, 0.6f, 0.4f, 0.6f, 1.0f, 0.5f, 0.5f, 0.4f},      // delivery van
                                       {0.08f, 0.2f, 0.06f, 0.4f, 1.0f, 0.25f, 0.3f, 0.5f},    // box truck
                                       {0.9f, 1.0f, 0.6f, 0.7f, 0.3f, 0.6f, 0.3f, 0.0f},       // city bus
                                       {0.75f, 0.5f, 1.0f, 0.7f, 0.2f, 1.0f, 0.5f, 0.2f},      // scooter
                                       {0.6f, 0.5f, 0.5f, 0.6f, 0.3f, 0.6f, 0.5f, 0.7f}};      // motorcycle
  TrafficKind k = gTypes[size_t(type)].kind;
  float w = Z[k][trafficZone(x, z)];
  if (k == TK_TAXI) w = std::max(w, 1.15f - hypotf(x - RAIL_X, z + 335) / 300.f);               // the station draws them in
  if (k == TK_BUS && cls != 0) return 0;                                                        // avenues only
  if (cls == 2) w *= k == TK_KEI || k == TK_SCOOTER || k == TK_KEIVAN || k == TK_KEITRUCK ? 1.15f : k == TK_TRUCK ? 0.f : k == TK_HATCH || k == TK_TAXI || k == TK_MOTO ? 0.5f : 0.22f;   // lanes belong to small things
  if (cls == 0 && (k == TK_KEITRUCK || k == TK_SCOOTER)) w *= 0.7f;
  return std::clamp(w, 0.f, 1.f);
}

const std::vector<TrafficParked> &trafficParked(const Scene &S) {
  if (gParkedFor == S.parking.size()) return gParked;
  gParkedFor = S.parking.size();
  gParked.clear();
  std::vector<int> ordinary;   // what stands in a car park
  for (size_t i = 0; i < gTypes.size(); i++) { TrafficKind k = gTypes[i].kind; if (k == TK_KEI || k == TK_HATCH || k == TK_SALOON || k == TK_ESTATE || k == TK_MINIVAN) ordinary.push_back(int(i)); }
  for (size_t i = 0; i < S.parking.size(); i++) {
    const simd_float4 &pk = S.parking[i];
    TrafficParked q;
    q.x = pk.x; q.z = pk.y; q.yaw = pk.z; q.y = S.height(pk.x, pk.y) + 0.03f; q.hazard = false;
    if (S.meet.y >= 0 && fabsf(q.x - S.meet.x) < 48 && fabsf(q.z - S.meet.z) < 19) q.y += 0.15f;   // the parking area is laid on top of the ground
    uint32_t seed = uint32_t(i) * 7919u + uint32_t(fabsf(pk.x) * 13.f) + uint32_t(fabsf(pk.y) * 7.f);
    int type = -1;
    if (pk.w >= 200) { q.model = int(pk.w - 200 + 0.25f); q.tint = simd_make_float4(1, 1, 1, 0); float u = hash01(seed); Col c = pickCol(BIKE_COLOURS, u); q.tint = simd_make_float4(c.r, c.g, c.b, 0); gParked.push_back(q); continue; }
    if (pk.w >= 100) { type = int(pk.w - 100 + 0.01f); q.hazard = pk.w - 100 - float(type) > 0.25f; }
    else if (!ordinary.empty()) type = ordinary[size_t(hash01(seed + 3) * float(ordinary.size())) % ordinary.size()];
    if (type < 0 || size_t(type) >= gTypes.size()) { q.model = int(size_t(1) % std::max<size_t>(1, S.npcCars.size())); q.tint = simd_make_float4(0.8f, 0.8f, 0.8f, 0); gParked.push_back(q); continue; }
    q.model = gTypes[size_t(type)].model;
    q.tint = trafficColour(type, seed);
    q.tint.w = 0;   // lamps off
    gParked.push_back(q);
  }
  return gParked;
}

// ---------------------------------------------------------------------------------------------------------------------------
// kerbside parking: short rows of cars where a road is wide enough and nothing needs the kerb
// ---------------------------------------------------------------------------------------------------------------------------
static float e_wMax() { return 17.f; }   // how far a shop door may be from the middle of its road
static void parkAtKerbs(Scene &S) {
  RNG R(90210);
  auto has = [&](const std::vector<int> &v, int e) { return std::find(v.begin(), v.end(), e) != v.end(); };
  auto pickKind = [&](std::initializer_list<std::pair<TrafficKind, float>> ws) {
    float tot = 0;
    for (auto &w : ws) tot += w.second;
    float x = R.f() * tot;
    TrafficKind k = ws.begin()->first;
    for (auto &w : ws) { if (x < w.second) { k = w.first; break; } x -= w.second; }
    std::vector<int> c;
    for (size_t i = 0; i < gTypes.size(); i++) if (gTypes[i].kind == k) c.push_back(int(i));
    return c.empty() ? -1 : c[size_t(R.irange(0, int(c.size()) - 1))];
  };
  int rows = 0, carsN = 0;
  V3 sc = S.scrambleNode >= 0 ? v3(S.nodes[size_t(S.scrambleNode)].x, 0, S.nodes[size_t(S.scrambleNode)].z) : v3(1e6f, 0, 1e6f);
  for (size_t ei = 0; ei < S.edges.size(); ei++) {
    const NetEdge &e = S.edges[ei];
    int n = int(e.pts.size());
    if (e.cls == 2 || n < 60 || e.w < 10) continue;
    if (has(S.towerEdges, int(ei)) || has(S.coastEdges, int(ei)) || has(S.hillEdges, int(ei))) continue;
    const RoadSample &mid = e.pts[size_t(n / 2)];
    int zone = trafficZone(mid.x, mid.z);
    if (zone == TZ_NONE) continue;
    static const float P[8] = {0.3f, 0.22f, 0.5f, 0.42f, 0.5f, 0.5f, 0.2f, 0};
    float p = P[zone] * (e.cls == 0 ? 0.8f : 1.f);
    for (float side : {1.f, -1.f}) {
      int i = 27 + R.irange(0, 12);
      while (i < n - 32) {
        int want = R.irange(1, 4);
        const float pitch = 6.1f;
        int len = int(ceilf(want * pitch));
        if (i + len > n - 27) break;
        if (!R.chance(p)) { i += R.irange(14, 40); continue; }
        bool ok = true;
        for (int j = i - 6; j <= i + len + 6 && ok; j++) {
          const RoadSample &q = e.pts[size_t(j)];
          if (bridgeY(q.x) > 0.01f || fabsf(q.x - RAIL_X) < 26 || S.hillAt(q.x, q.z) > 0.2f || hypotf(q.x - sc.x, q.z - sc.z) < 60) ok = false;
          for (auto &c : S.clearZones) if (hypotf(q.x - c.x, q.z - c.y) < c.z + 4.f + e.w / 2) ok = false;   // driveways, forecourts (and whatever else asks for a clear kerb)
          for (auto &b : S.bays) if (hypotf(q.x - b.x, q.z - b.z) < 34) ok = false;
          for (auto &l : S.lots) if (hypotf(q.x - l.ex, q.z - l.ez) < l.w / 2 + 6) ok = false;
          for (auto &c : S.crossings) if (hypotf(q.x - c.x, q.z - c.z) < 30) ok = false;
        }
        const RoadSample &a = e.pts[size_t(i)], &b = e.pts[size_t(i + len)];
        if (a.tx * b.tx + a.tz * b.tz < 0.985f) ok = false;   // not round a bend
        if (!ok) { i += 12; continue; }
        const RoadSample &c = e.pts[size_t(i + len / 2)];
        float nx = c.tz * side, nz = -c.tx * side;
        V3 kerb = v3(c.x + nx * e.w / 2, 0, c.z + nz * e.w / 2);
        int shop = -1;
        for (auto &sf : S.shopFronts) if (hypotf(sf.x - kerb.x, sf.y - kerb.z) < 17) shop = int(sf.w);
        for (int k = 0; k < want; k++) {
          int t;
          bool hazard = false;
          if (shop == 0 && k == 0) { t = pickKind({{TK_VAN, 3}, {TK_TRUCK, 2}, {TK_KEIVAN, 2}, {TK_KEITRUCK, 1}}); hazard = true; }
          else if (shop == 1) t = pickKind({{TK_TRUCK, 3}, {TK_VAN, 3}, {TK_KEITRUCK, 2}, {TK_KEIVAN, 1}, {TK_HATCH, 1}});
          else if (zone == TZ_PORT) t = pickKind({{TK_TRUCK, 3}, {TK_VAN, 3}, {TK_KEITRUCK, 2}, {TK_KEI, 2}, {TK_SALOON, 1}, {TK_HATCH, 1}});
          else if (zone == TZ_NEON || zone == TZ_DOWNTOWN) t = pickKind({{TK_SALOON, 3}, {TK_HATCH, 2}, {TK_MINIVAN, 2}, {TK_KEI, 2}, {TK_VAN, 2}, {TK_ESTATE, 1}, {TK_KEIVAN, 1}, {TK_TAXI, 1.5f}});
          else t = pickKind({{TK_KEI, 5}, {TK_HATCH, 3}, {TK_MINIVAN, 3}, {TK_SALOON, 2}, {TK_ESTATE, 2}, {TK_KEIVAN, 2}, {TK_KEITRUCK, 1.5f}, {TK_VAN, 1}});
          if (t < 0) continue;
          const CarModel &M = S.npcCars[size_t(gTypes[size_t(t)].model)];
          if (M.L > 5 && k + 1 >= want) { t = pickKind({{TK_KEIVAN, 1}, {TK_VAN, 1}}); if (t < 0) continue; }   // a truck needs two spaces
          const CarModel &M2 = S.npcCars[size_t(gTypes[size_t(t)].model)];
          float along = 3.0f + k * pitch + (M2.L > 5 ? pitch / 2 : 0) + R.range(-0.3f, 0.3f);
          const RoadSample &q = e.pts[size_t(std::clamp(i + int(along), 0, n - 1))];
          float lat = e.w / 2 - 0.14f - M2.W / 2 - R.range(0, 0.12f);
          float yaw = atan2f(q.tx, q.tz) + (side < 0 ? PI : 0.f) + R.range(-0.025f, 0.025f);
          S.parking.push_back(simd_make_float4(q.x + q.tz * side * lat, q.z - q.tx * side * lat, yaw, 100.f + float(t) + (hazard ? 0.5f : 0.f)));
          carsN++;
          if (M2.L > 5) k++;
        }
        float left = e.cls == 0 ? 10.8f : e.w - 4.9f;
        S.kerbRows.push_back(simd_make_float4(c.x, c.z, len / 2.f, left));
        if (getenv("NS_TLIST")) fprintf(stderr, "TROW %d cars at %.0f %.0f (kerb %.0f %.0f) road class %d zone %d shop %d\n", want, c.x, c.z, kerb.x, kerb.z, e.cls, zone, shop);
        rows++;
        i += len + R.irange(16, 70);
      }
    }
  }
  // outside a convenience store: one vehicle at the kerb by the door, often a delivery with its hazard lights going. The shops
  // stand on corners, so this is the one place a car stops this near a junction: never closer than 14 m to the end of the road.
  int stops = 0;
  for (auto &sf : S.shopFronts) if (sf.w == 0 && R.chance(0.75f)) {
    V3 door = v3(sf.x, 0, sf.y) + rotY(0, 0, 9.f, sf.z);
    float best = 20; int be = -1, bi = 0;
    for (size_t ei = 0; ei < S.edges.size(); ei++) {
      const NetEdge &e = S.edges[ei];
      if (e.cls == 2 || e.pts.size() < 34 || fabsf(e.pts[e.pts.size() / 2].x - door.x) > 200 || fabsf(e.pts[e.pts.size() / 2].z - door.z) > 200) continue;
      for (size_t i = 14; i + 15 < e.pts.size(); i++) { float d = hypotf(e.pts[i].x - door.x, e.pts[i].z - door.z); if (d < best) { best = d; be = int(ei); bi = int(i); } }
    }
    if (be < 0 || best > e_wMax()) continue;
    const NetEdge &e = S.edges[size_t(be)];
    const RoadSample &q = e.pts[size_t(bi)];
    float side = (door.x - q.x) * q.tz - (door.z - q.z) * q.tx > 0 ? 1.f : -1.f;
    bool ok = bridgeY(q.x) < 0.01f && fabsf(q.x - RAIL_X) > 26 && S.hillAt(q.x, q.z) < 0.2f && hypotf(q.x - sc.x, q.z - sc.z) > 60;
    for (auto &c : S.clearZones) if (hypotf(q.x - c.x, q.z - c.y) < c.z + 4.f + e.w / 2) ok = false;
    for (auto &b : S.bays) if (hypotf(q.x - b.x, q.z - b.z) < 30) ok = false;
    for (auto &l : S.lots) if (hypotf(q.x - l.ex, q.z - l.ez) < l.w / 2 + 6) ok = false;
    for (auto &kr : S.kerbRows) if (hypotf(q.x - kr.x, q.z - kr.y) < kr.z + 12) ok = false;
    if (!ok) continue;
    bool hazard = R.chance(0.6f);
    int t = hazard ? pickKind({{TK_VAN, 3}, {TK_KEIVAN, 2}, {TK_KEITRUCK, 1}}) : pickKind({{TK_KEI, 3}, {TK_HATCH, 2}, {TK_TAXI, 1}, {TK_MINIVAN, 1}});
    if (t < 0) continue;
    const CarModel &M = S.npcCars[size_t(gTypes[size_t(t)].model)];
    float lat = e.w / 2 - 0.14f - M.W / 2;
    S.parking.push_back(simd_make_float4(q.x + q.tz * side * lat, q.z - q.tx * side * lat, atan2f(q.tx, q.tz) + (side < 0 ? PI : 0.f) + R.range(-0.02f, 0.02f), 100.f + float(t) + (hazard ? 0.5f : 0.f)));
    S.kerbRows.push_back(simd_make_float4(q.x, q.z, 3.5f, e.cls == 0 ? 10.8f : e.w - 4.9f));
    if (getenv("NS_TLIST")) fprintf(stderr, "TSTOP %s at %.0f %.0f outside the shop at %.0f %.0f hazard %d\n", gTypes[size_t(t)].name, q.x, q.z, sf.x, sf.y, int(hazard));
    stops++; carsN++;
  }
  // a scooter or two left outside most convenience stores, on the pavement by the door
  if (!gParkedOnly.empty()) for (auto &sf : S.shopFronts) if (sf.w == 0 && R.chance(0.7f)) {
    int nb = R.irange(1, 2);
    for (int k = 0; k < nb; k++) {
      V3 p = v3(sf.x, 0, sf.y) + rotY(R.range(-3.5f, 3.5f), 0, 6.0f + 0.9f, sf.z);   // just in front of the shop window
      if (S.hillAt(p.x, p.z) > 0.2f) continue;
      S.parking.push_back(simd_make_float4(p.x, p.z, sf.z + H + R.range(-0.3f, 0.3f), 200.f + float(gParkedOnly[size_t(R.irange(0, int(gParkedOnly.size()) - 1))])));
    }
  }
  if (getenv("NS_DEBUG") || getenv("NS_STATS")) fprintf(stderr, "traffic: %d cars parked at the kerb in %d rows (%zu parked in all)\n", carsN, rows, S.parking.size());
}

void buildTraffic(Scene &S, const char *dir) {
  if (getenv("NS_NOTRAFFIC") || S.npcCars.size() < 4) return;
  gTypes.clear(); gParkedOnly.clear();
  size_t v0 = S.verts.size(), i0 = S.idx.size();
  auto add = [&](const char *name, TrafficKind kind, CarModel M, float vmax, float accel, float brake, float aLat, int count, int plateNo, bool bike = false) {
    S.npcCars.push_back(M);
    gTypes.push_back({name, kind, int(S.npcCars.size()) - 1, vmax, accel, brake, aLat, count, bike, plateNo});
    if (!gSeats.empty()) { occupants::define(int(S.npcCars.size()) - 1, gSeats); gSeats.clear(); }
  };
  // (plates: 0-3 and 7 private white, 4 kei yellow, 5 business green)
  add("kei_car", TK_KEI, buildVeh(S, keiCar(), TK_KEI, 4), 11.5f, 3.0f, 10.f, 3.4f, 14, 4);
  add("kei_truck", TK_KEITRUCK, buildKeiTruck(S, 4), 10.5f, 2.6f, 9.5f, 3.0f, 6, 4);
  add("kei_van", TK_KEIVAN, buildVeh(S, keiVan(), TK_KEIVAN, 4), 11.f, 2.8f, 10.f, 3.2f, 7, 4);
  add("hatchback", TK_HATCH, buildVeh(S, hatchback(), TK_HATCH, 0), 12.5f, 3.4f, 10.5f, 3.8f, 14, 0);
  add("saloon", TK_SALOON, buildVeh(S, saloon(), TK_SALOON, 1), 12.5f, 3.4f, 10.5f, 3.7f, 12, 1);
  add("estate", TK_ESTATE, buildVeh(S, estate(), TK_ESTATE, 2), 12.5f, 3.3f, 10.5f, 3.7f, 6, 2);
  add("minivan", TK_MINIVAN, buildVeh(S, minivan(), TK_MINIVAN, 7), 12.f, 3.1f, 10.f, 3.4f, 10, 7);
  add("taxi_plain", TK_TAXI, buildVeh(S, taxiSaloon(), TK_TAXI, 5), 12.f, 3.2f, 10.5f, 3.6f, 9, 5);
  { VSpec t = taxiSaloon(); t.stripe = 0xd8601a; t.flags |= F_TAXI_BAR; add("taxi_band_orange", TK_TAXI, buildVeh(S, t, TK_TAXI, 5), 12.f, 3.2f, 10.5f, 3.6f, 3, 5); }
  { VSpec t = taxiSaloon(); t.stripe = 0x1f6a4a; t.flags |= F_TAXI_BAR; add("taxi_band_green", TK_TAXI, buildVeh(S, t, TK_TAXI, 5), 12.f, 3.2f, 10.5f, 3.6f, 3, 5); }
  add("taxi_tall", TK_TAXI, buildVeh(S, taxiTall(), TK_TAXI, 5), 12.f, 3.1f, 10.5f, 3.5f, 6, 5);
  add("van_panel", TK_VAN, buildVeh(S, van(), TK_VAN, 3), 11.5f, 2.8f, 10.f, 3.2f, 8, 3);
  { VSpec t = van(); t.panel0 = t.panel1 = 0; t.pillars = {0.9f, -0.3f, -1.4f}; add("van_window", TK_VAN, buildVeh(S, t, TK_VAN, 3), 11.5f, 2.8f, 10.f, 3.2f, 2, 3); }
  add("box_truck", TK_TRUCK, buildBoxTruck(S, 5), 10.f, 2.0f, 8.5f, 2.6f, 8, 5);
  add("bus_blue", TK_BUS, buildBus(S, 5, 0x1c4a9a, 0x1c4a9a), 9.5f, 1.6f, 7.5f, 2.2f, 3, 5);
  add("bus_green", TK_BUS, buildBus(S, 5, 0xd8601a, 0x2f6a44), 9.5f, 1.6f, 7.5f, 2.2f, 3, 5);
  // two-wheelers (converted CC-BY models: see CREDITS.md)
  const BikeSpec BIKES[] = {
      // file          flip   seat         hands              feet               head lamp     tail lamp     lean  jacket    helmet
      // (seat height and the grips are then measured on the model itself; lean: how far the rider's trunk comes forward, rad)
      {"scooter_a.nsv", false, 0.76f, -0.30f, 0.98f, 0.36f, 0.25f, 0.31f, 0.13f, 0.13f, 0.8f, 0.6f, 0.62f, -0.86f, 0.03f, 0x1b1d22, 0xe8e8e4},
      {"scooter_c.nsv", false, 0.76f, -0.24f, 1.0f, 0.36f, 0.26f, 0.25f, 0.16f, 0.13f, 0.98f, 0.5f, 0.55f, -0.86f, 0.03f, 0x3a2a1c, 0x15161a},
      {"scooter_d.nsv", false, 0.76f, -0.2f, 1.0f, 0.36f, 0.26f, 0.28f, 0.22f, 0.14f, 0.9f, 0.55f, 0.6f, -0.88f, 0.03f, 0x1f2a3a, 0xc8ccd0},
      {"moto_a.nsv", false, 0.8f, -0.3f, 0.98f, 0.42f, 0.3f, 0.33f, -0.1f, 0.2f, 0.9f, 0.72f, 0.72f, -0.96f, 0.24f, 0x101012, 0x15161a},
      // (this model was converted nose to tail: its fairing pointed backwards and the rider sat facing the tail lamp. Turned round here.)
      {"moto_b.nsv", true, 0.82f, -0.3f, 0.88f, 0.48f, 0.27f, 0.4f, -0.42f, 0.19f, 0.78f, 0.86f, 0.78f, -0.96f, 0.62f, 0x15161a, 0xb01828},
  };
  static const char *BN[] = {"scooter_a", "scooter_c", "scooter_d", "moto_a", "moto_b"};
  for (int i = 0; i < 5; i++) {
    CarModel M;
    bool moto = i >= 3;
    occupants::Seat seat;
    if (!buildBike(S, dir, BIKES[i], moto ? TK_MOTO : TK_SCOOTER, true, M, &seat)) continue;
    add(BN[i], moto ? TK_MOTO : TK_SCOOTER, M, moto ? 13.5f : 10.5f, moto ? 4.2f : 3.0f, 10.f, moto ? 4.2f : 3.4f, moto ? 3 : (i == 0 ? 4 : 3), 3, true);
    occupants::define(int(S.npcCars.size()) - 1, {seat});
    CarModel P;
    if (!moto && buildBike(S, dir, BIKES[i], TK_SCOOTER, false, P)) { S.npcCars.push_back(P); gParkedOnly.push_back(int(S.npcCars.size()) - 1); }
  }
  parkAtKerbs(S);
  if (const char *show = getenv("NS_TSHOW")) {   // a line-up of every model, for looking at them
    float x = 0, z = 0, yaw = 0, off = 0, gap = 0.7f;   // (a fourth number widens the gaps between them)
    if (sscanf(show, "%f,%f,%f,%f", &x, &z, &yaw, &gap) >= 2) {
      auto put = [&](const CarModel &M, float code) { off += M.W / 2 + gap; V3 p = v3(x, 0, z) + rotY(off, 0, 0, yaw); S.parking.push_back(simd_make_float4(p.x, p.z, yaw, code)); off += M.W / 2 + gap; fprintf(stderr, "TSHOW %.1f at %.1f %.1f\n", code, p.x, p.z); };
      for (size_t i = 0; i < gTypes.size(); i++) put(S.npcCars[size_t(gTypes[i].model)], 100.f + float(i) + 0.5f);
      for (int m : gParkedOnly) put(S.npcCars[size_t(m)], 200.f + float(m));
    }
  }
  if (getenv("NS_DEBUG") || getenv("NS_STATS")) {
    fprintf(stderr, "traffic: %zu vehicle types, %zuk triangles of models\n", gTypes.size(), (S.idx.size() - i0) / 3000);
    for (auto &t : gTypes) { const CarModel &M = S.npcCars[size_t(t.model)]; fprintf(stderr, "  %-18s %-12s %.2f x %.2f m  body %u + wheel %u triangles, %d on the road\n", t.name, trafficKindName(t.kind), M.L, M.W, M.body.count / 3, M.wheel.count / 3, t.count); }
  }
  (void)v0;
}
