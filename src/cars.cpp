// Car models (C++ port of the lofted-body generator), wheel and pedestrian meshes.
// Proportions are inspired by four JDM icons — no logos, badges or names.
// Local frame: forward = +z, up = +y, right-hand drive (driver at local -x).
#include "meshbuild.h"
using namespace mb;

namespace {
const float H = float(M_PI) / 2;

struct Station { float z, hw, yb, yt; };
struct WheelCut { float z, y, arch; };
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
};

// loft a patch of the body surface: z0..z1 along the car, angle t0..t1 around it
void loft(Scene &S, const BodyShape &B, float z0, float z1, float t0, float t1, float off, const Surf &s, float step = 0.05f, int segsFull = 44) {
  int rings = std::max(2, int(ceilf((z1 - z0) / step)));
  int segs = std::max(2, int(roundf(segsFull * (t1 - t0) / (2 * float(M_PI)))));
  uint32_t base = uint32_t(S.verts.size());
  for (int i = 0; i <= rings; i++) {
    float z = z0 + (z1 - z0) * i / rings;
    for (int j = 0; j <= segs; j++) {
      float t = t0 + (t1 - t0) * j / segs;
      V3 p = B.point(z, t, off);
      V3 dz = B.point(z + 0.01f, t, off) - B.point(z - 0.01f, t, off), dt = B.point(z, t + 0.02f, off) - B.point(z, t - 0.02f, off);
      V3 n = simd_normalize(simd_cross(dt, dz));
      if (simd_length(dt) < 1e-5f) n = v3(0, 1, 0);
      addVert(S, p, n, s);
    }
  }
  int W = segs + 1;
  for (int i = 0; i < rings; i++) for (int j = 0; j < segs; j++) {
    uint32_t a = base + i * W + j, b = a + W;
    S.idx.insert(S.idx.end(), {a, a + 1, b, a + 1, b + 1, b});
  }
}
void loftPair(Scene &S, const BodyShape &B, float z0, float z1, float t0, float t1, float off, const Surf &s, float step = 0.03f) {
  loft(S, B, z0, z1, t0, t1, off, s, step);
  loft(S, B, z0, z1, float(M_PI) - t1, float(M_PI) - t0, off, s, step);
}
// domed end caps (nose / tail)
void caps(Scene &S, const BodyShape &B, const Surf &s) {
  const int segs = 44, K = 5;
  for (int end = -1; end <= 1; end += 2) {
    float z = end > 0 ? B.z1() : B.z0();
    std::vector<V3> ring;
    V3 c = v3(0, 0, 0);
    for (int j = 0; j < segs; j++) { ring.push_back(B.point(z, float(j) / segs * 2 * float(M_PI) - H)); c += ring.back(); }
    c /= float(segs);
    auto P = [&](int k, int j) {
      float f = float(k) / K;
      V3 p = ring[j % segs];
      return v3(p.x + (c.x - p.x) * f, p.y + (c.y - p.y) * f, z + end * B.dome * (1 - (1 - f) * (1 - f)));
    };
    for (int k = 0; k < K; k++) for (int j = 0; j < segs; j++) {
      V3 a = P(k, j), b = P(k, j + 1), cc = P(k + 1, j), d = P(k + 1, j + 1);
      V3 n = simd_normalize(simd_cross(b - a, cc - a) * float(end));
      if (n.z * end < 0) n = -n;
      quad(S, a, b, d, cc, n, s);
    }
  }
}

// decal patch on the body: uv comes from (fz, ft) = fractions along z and around the section
template <class F> void loftUV(Scene &S, const BodyShape &B, float z0, float z1, float t0, float t1, float off, F uv) {
  const Surf st{hex(0xffffff), 0.4f, MAT_STICKER};
  int rings = std::max(2, int(ceilf((z1 - z0) / 0.06f))), segs = std::max(2, int(ceilf(fabsf(t1 - t0) / 0.12f)));
  uint32_t base = uint32_t(S.verts.size());
  for (int i = 0; i <= rings; i++) for (int j = 0; j <= segs; j++) {
    float fz = float(i) / rings, ft = float(j) / segs, z = z0 + (z1 - z0) * fz, t = t0 + (t1 - t0) * ft;
    V3 p = B.point(z, t, off);
    V3 dz = B.point(z + 0.01f, t, off) - B.point(z - 0.01f, t, off), dt = B.point(z, t + 0.02f, off) - B.point(z, t - 0.02f, off);
    V3 n = simd_normalize(simd_cross(dt, dz));
    float u, v;
    uv(fz, ft, u, v);
    addVert(S, p, n, st, u, v);
  }
  int W = segs + 1;
  for (int i = 0; i < rings; i++) for (int j = 0; j < segs; j++) {
    uint32_t a = base + i * W + j, b = a + W;
    S.idx.insert(S.idx.end(), {a, a + 1, b, a + 1, b + 1, b});
  }
}
// a decal on both flanks, reading correctly from each side. zc = centre, len along the car, tLo..tHi = height band
void sideDecal(Scene &S, const BodyShape &B, float zc, float len, float tLo, float tHi, UVRect r, float off = 0.005f) {
  float z0 = zc - len / 2, z1 = zc + len / 2;
  loftUV(S, B, z0, z1, tLo, tHi, off, [&](float fz, float ft, float &u, float &v) { u = r.u1 + (r.u0 - r.u1) * fz; v = r.v1 + (r.v0 - r.v1) * ft; });
  loftUV(S, B, z0, z1, float(M_PI) - tHi, float(M_PI) - tLo, off, [&](float fz, float ft, float &u, float &v) { u = r.u0 + (r.u1 - r.u0) * fz; v = r.v0 + (r.v1 - r.v0) * ft; });
}
// decal across the top (windscreen banner, bonnet): reads from the front when front = true
void topDecal(Scene &S, const BodyShape &B, float z0, float z1, float halfT, UVRect r, bool front, float off = 0.006f) {
  loftUV(S, B, z0, z1, H - halfT, H + halfT, off, [&](float fz, float ft, float &u, float &v) {
    u = front ? r.u1 + (r.u0 - r.u1) * ft : r.u0 + (r.u1 - r.u0) * ft;
    v = front ? r.v0 + (r.v1 - r.v0) * fz : r.v1 + (r.v0 - r.v1) * fz;
  });
}
void discZ(Scene &S, V3 c, float r, float sign, const Surf &s, int segs = 14) {
  for (int i = 0; i < segs; i++) {
    float a0 = float(i) / segs * 2 * float(M_PI), a1 = float(i + 1) / segs * 2 * float(M_PI);
    V3 p0 = c + v3(cosf(a0), sinf(a0), 0) * r, p1 = c + v3(cosf(a1), sinf(a1), 0) * r;
    if (sign > 0) tri(S, c, p0, p1, v3(0, 0, 1), s); else tri(S, c, p1, p0, v3(0, 0, -1), s);
  }
}
// exhaust tip: tube along z ending at zEnd (rear), dark inside
void tubeZ(Scene &S, V3 c, float r, float len, const Surf &side, const Surf &inner, int segs = 14) {
  for (int i = 0; i < segs; i++) {
    float a0 = float(i) / segs * 2 * float(M_PI), a1 = float(i + 1) / segs * 2 * float(M_PI);
    V3 n0 = v3(cosf(a0), sinf(a0), 0), n1 = v3(cosf(a1), sinf(a1), 0), hz = v3(0, 0, len / 2);
    uint32_t i0 = addVert(S, c + n0 * r - hz, n0, side), i1 = addVert(S, c + n0 * r + hz, n0, side), i2 = addVert(S, c + n1 * r + hz, n1, side), i3 = addVert(S, c + n1 * r - hz, n1, side);
    S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
    // rolled lip
    quad(S, c + n0 * r - hz, c + n1 * r - hz, c + n1 * (r * 0.8f) - hz, c + n0 * (r * 0.8f) - hz, v3(0, 0, -1), side);
  }
  discZ(S, c - v3(0, 0, len / 2 - 0.03f), r * 0.82f, -1, inner, segs);
}
void sphere(Scene &S, V3 c, float r, const Surf &s, float sy = 1) {
  const int A = 12, Bn = 8;
  uint32_t base = uint32_t(S.verts.size());
  for (int i = 0; i <= Bn; i++) for (int j = 0; j <= A; j++) {
    float ph = float(i) / Bn * float(M_PI), th = float(j) / A * 2 * float(M_PI);
    V3 n = v3(sinf(ph) * cosf(th), cosf(ph), sinf(ph) * sinf(th));
    addVert(S, c + v3(n.x * r, n.y * r * sy, n.z * r), n, s);
  }
  for (int i = 0; i < Bn; i++) for (int j = 0; j < A; j++) {
    uint32_t a = base + i * (A + 1) + j, b = a + A + 1;
    S.idx.insert(S.idx.end(), {a, a + 1, b, a + 1, b + 1, b});
  }
}
// seated driver: shoulders, arms to the wheel, helmet with visor
void driver(Scene &S, V3 seat, uint32_t suit, uint32_t helmet) {
  const Surf cloth{hex(suit), 0.85f}, shell{hex(helmet), 0.22f, MAT_CARPAINT}, visor{hex(0x050608), 0.05f, MAT_METAL};
  box(S, seat + v3(0, 0.02f, 0), 0.40f, 0.34f, 0.2f, 0, cloth, -0.16f, true);
  box(S, seat + v3(0, 0.22f, 0.02f), 0.11f, 0.08f, 0.11f, 0, cloth, 0, true);
  sphere(S, seat + v3(0, 0.37f, 0.03f), 0.125f, shell, 1.05f);
  box(S, seat + v3(0, 0.375f, 0.125f), 0.19f, 0.075f, 0.05f, 0, visor, 0, true);
  for (float sx : {-1.f, 1.f}) box(S, seat + v3(sx * 0.19f, 0.03f, 0.2f), 0.075f, 0.075f, 0.42f, 0, cloth, 0.25f, true);
}
void steeringWheel(Scene &S, V3 c) {
  const Surf rim{hex(0x0a0a0b), 0.6f};
  const int N = 12; float r = 0.17f, tilt = 0.35f;
  for (int i = 0; i < N; i++) {
    float a = (float(i) + 0.5f) / N * 2 * float(M_PI);
    V3 q = c + v3(cosf(a) * r, sinf(a) * r * cosf(tilt), -sinf(a) * r * sinf(tilt));
    box(S, q, 0.095f, 0.03f, 0.03f, 0, rim, 0, true);
  }
  box(S, c, 0.3f, 0.035f, 0.03f, 0, rim, 0, true);
  box(S, c + v3(0, 0, 0.12f), 0.06f, 0.06f, 0.26f, 0, rim, 0, true);
}

struct Spec {
  float L, W, wheelR, tireW, zF, zR, track, n, nx, nyTop, dome, tumble;
  std::vector<Station> body, cabin;
  float roof0, roof1, bPillar;
  float hz0, hz1, ht0, ht1;  // headlight patch (0 = none → pop-ups)
  int wing;                  // 0 none, 1 duck, 2 tall, 3 hoop
  uint32_t color;
};

// race suit, helmet
const uint32_t DRIVER[4][2] = {{0x1b1d22, 0xff4f8b}, {0xf0f0ec, 0x1f5fc8}, {0x1b1d22, 0xf2f2ee}, {0x2a3a6a, 0xffd21f}};

void buildCar(Scene &S, const Spec &T, int type, std::vector<CarModel> *out = nullptr) {
  CarModel M;
  M.type = type; M.L = T.L; M.W = T.W; M.wheelR = T.wheelR; M.zF = T.zF; M.zR = T.zR; M.track = T.track; M.tireW = T.tireW;
  M.body.first = uint32_t(S.idx.size());
  const Surf paint{hex(T.color), 0.28f, MAT_CARPAINT}, glass{hex(0x05070a), 0.03f, MAT_GLASS}, trim{hex(0x0c0c0d), 0.45f}, matte{hex(0x101012), 0.9f};
  const Surf head{hex(0x202020), 0.2f, MAT_PLAIN, hex(0xfff2dc), 6.f}, tail{hex(0x300000), 0.3f, MAT_PLAIN, hex(0xff1208), 3.5f}, amber{hex(0x3a1a00), 0.3f, MAT_PLAIN, hex(0xff8a10), 1.2f};
  const Surf chrome{hex(0xd8d8d8), 0.15f, MAT_METAL}, plate{hex(0xf2f2ea), 0.5f, MAT_PLAIN, hex(0xffffff), 0.3f};
  float arch = T.wheelR + 0.055f, L = T.L, W = T.W;

  BodyShape B;
  B.st = T.body; B.nx = T.nx; B.nyTop = T.nyTop; B.tumble = T.tumble; B.dome = T.dome;
  B.wheels = {{T.zF, T.wheelR, arch}, {T.zR, T.wheelR, arch}};
  loft(S, B, B.z0(), B.z1(), -H, 3 * H, 0, paint);
  caps(S, B, paint);
  // side skirts, door seams
  loftPair(S, B, T.zR + arch + 0.08f, T.zF - arch - 0.08f, -0.92f, -0.6f, 0.02f, trim);
  for (float z : {0.62f, -0.72f}) loftPair(S, B, z - 0.005f, z + 0.005f, -0.55f, 0.72f, 0.003f, matte, 0.01f);

  bool open = T.cabin.empty();
  float ws = open ? 0.42f : T.cabin.back().z;
  if (!open) {
    BodyShape C;
    C.st = T.cabin; C.nx = C.nyTop = C.nyBot = 3.2f; C.tumble = 0.28f; C.dome = 0;
    loft(S, C, C.z0(), C.z1(), -0.3f, float(M_PI) + 0.3f, 0, glass);
    loft(S, C, T.roof0, T.roof1, H - 0.92f, H + 0.92f, 0.006f, paint);
    loftPair(S, C, C.z0(), C.z1(), 0.6f, 0.75f, 0.004f, paint);
    loftPair(S, C, C.z0(), C.z1(), -0.3f, -0.18f, 0.004f, trim);
    if (T.bPillar != 0) loftPair(S, C, T.bPillar - 0.04f, T.bPillar + 0.04f, -0.3f, 0.66f, 0.005f, trim, 0.02f);
    // windscreen frame / A-pillars and rear screen surround
    loftPair(S, C, T.roof1, C.z1(), 0.42f, 0.6f, 0.005f, paint);
    loftPair(S, C, C.z0(), T.roof0, 0.42f, 0.6f, 0.005f, paint);
    // interior seen through the glass: dark deck, dash, seats, driver, wheel
    loft(S, B, C.z0() + 0.06f, C.z1() - 0.04f, H - 0.8f, H + 0.8f, 0.004f, matte);
    float dhw, dyb, deck;
    B.params((T.roof0 + T.roof1) / 2, dhw, dyb, deck);
    float seatZ = (T.roof0 + T.roof1) / 2 - 0.05f, dashZ = T.roof1 + 0.3f;
    box(S, v3(0, deck + 0.03f, dashZ), C.herm(&Station::hw, dashZ) * 1.7f, 0.1f, 0.3f, 0, {hex(0x121214), 0.8f}, 0, true);
    box(S, v3(-0.33f, deck + 0.09f, dashZ - 0.06f), 0.26f, 0.05f, 0.1f, 0, {hex(0x08080a), 0.5f, MAT_PLAIN, hex(0xff5a1a), 0.5f}, -0.4f, true);
    for (float sx : {-0.33f, 0.33f}) {
      box(S, v3(sx, deck - 0.02f, seatZ - 0.19f), 0.4f, 0.4f, 0.09f, 0, {hex(type == 2 ? 0x16181c : 0x7a1414), 0.8f}, -0.14f, true);
      box(S, v3(sx, deck + 0.22f, seatZ - 0.23f), 0.2f, 0.1f, 0.08f, 0, {hex(0x121214), 0.8f}, -0.14f, true);
    }
    driver(S, v3(-0.33f, deck - 0.2f, seatZ - 0.06f), DRIVER[type % 4][0], DRIVER[type % 4][1]);
    steeringWheel(S, v3(-0.33f, deck + 0.04f, seatZ + 0.33f));
    if (type == 7) {  // patrol car: red light bar on a low plinth
      float rt = C.herm(&Station::yt, (T.roof0 + T.roof1) / 2), rz = (T.roof0 + T.roof1) / 2 + 0.1f;
      box(S, v3(0, rt + 0.03f, rz), 1.05f, 0.05f, 0.24f, 0, {hex(0x101012), 0.5f}, 0, true);
      box(S, v3(0, rt + 0.11f, rz), 0.98f, 0.12f, 0.2f, 0, {hex(0x500404), 0.3f, MAT_PLAIN, hex(0xff1408), 4.5f}, 0, true);
    }
    if (type == 4) {  // taxi roof lamp
      float rt = C.herm(&Station::yt, (T.roof0 + T.roof1) / 2);
      box(S, v3(0, rt + 0.07f, (T.roof0 + T.roof1) / 2 + 0.15f), 0.34f, 0.13f, 0.16f, 0, {hex(0x504020), 0.4f, MAT_PLAIN, hex(0xffd070), 3.5f}, 0, true);
    }
    if (type == 0 || type == 1) {  // half cage
      const Surf cage{hex(type == 0 ? 0xd83a6a : 0xdddddd), 0.4f};
      box(S, v3(0, deck + 0.27f, seatZ - 0.36f), C.herm(&Station::hw, seatZ - 0.34f) * 1.6f, 0.035f, 0.035f, 0, cage, 0, true);
      for (float sx : {-1.f, 1.f}) box(S, v3(sx * 0.2f, deck + 0.14f, seatZ - 0.56f), 0.035f, 0.035f, 0.48f, 0, cage, 0.6f, true);
    }
  } else {
    // roadster: windscreen, cockpit tub, seats, driver
    float hw, yb, yt;
    B.params(ws, hw, yb, yt);
    box(S, v3(0, yt + 0.17f, ws - 0.08f), W * 0.84f, 0.42f, 0.02f, 0, glass, -0.95f, true);
    box(S, v3(0, yt + 0.29f, ws - 0.25f), W * 0.88f, 0.035f, 0.035f, 0, trim, -0.95f, true);
    loft(S, B, -0.95f, ws - 0.12f, H - 0.78f, H + 0.78f, 0.004f, matte);
    for (float sx : {-0.33f, 0.33f}) box(S, v3(sx, 0.9f, -0.84f), 0.44f, 0.4f, 0.1f, 0, {hex(0x8a1010), 0.8f}, -0.18f, true);
    // driver (right-hand drive)
    driver(S, v3(-0.33f, 0.9f, -0.7f), DRIVER[type % 4][0], DRIVER[type % 4][1]);
    steeringWheel(S, v3(-0.33f, 0.93f, -0.28f));
    box(S, v3(0, yt + 0.02f, ws - 0.28f), W * 0.8f, 0.1f, 0.28f, 0, {hex(0x121214), 0.8f}, 0, true);
    // roll hoops behind the seats
    for (float sx : {-0.33f, 0.33f}) {
      box(S, v3(sx, 1.2f, -1.0f), 0.36f, 0.035f, 0.035f, 0, chrome, 0, true);
      for (float e : {-0.17f, 0.17f}) box(S, v3(sx + e, 1.05f, -1.0f), 0.035f, 0.32f, 0.035f, 0, chrome, 0, true);
    }
  }
  // mirrors
  float mz = ws - 0.2f;
  for (float sx : {-1.f, 1.f}) {
    V3 p = B.point(mz, sx > 0 ? 0.55f : float(M_PI) - 0.55f);
    box(S, v3(p.x + sx * 0.11f, p.y + 0.11f, mz), 0.14f, 0.09f, 0.18f, 0, paint, 0, true);
  }
  // headlights
  if (T.hz1 > 0) {
    loftPair(S, B, T.hz0, T.hz1, T.ht0, T.ht1, 0.004f, {hex(0x6d737b), 0.1f, MAT_METAL});
    loftPair(S, B, T.hz0 + (T.hz1 - T.hz0) * 0.25f, T.hz1 - 0.02f, T.ht0 + 0.06f, T.ht1 - 0.05f, 0.008f, head);
    loftPair(S, B, T.hz0 + 0.01f, T.hz0 + (T.hz1 - T.hz0) * 0.22f, T.ht0 + 0.04f, T.ht1 - 0.04f, 0.008f, amber);
  } else {
    float hw, yb, yt;
    B.params(1.44f, hw, yb, yt);
    for (float sx : {-1.f, 1.f}) {
      box(S, v3(sx * 0.42f, yt + 0.07f, 1.45f), 0.34f, 0.16f, 0.22f, 0, paint, 0, true);
      box(S, v3(sx * 0.42f, yt + 0.07f, 1.565f), 0.26f, 0.11f, 0.02f, 0, head);
    }
  }
  // front fascia: intake, plate
  float hw, yb, yt;
  B.params(L / 2, hw, yb, yt);
  float fz = L / 2 + T.dome * 0.85f;
  box(S, v3(0, yb + 0.13f, fz), W * 0.5f, 0.14f, 0.03f, 0, matte);
  box(S, v3(0, (yb + yt) / 2 + 0.02f, fz + 0.012f), 0.33f, 0.165f, 0.02f, 0, plate);
  box(S, v3(0, yb - 0.005f, L / 2 - 0.04f), W * 0.8f, 0.03f, 0.14f, 0, trim, 0, true);
  // tail: wrap-around lights + centre garnish + plate + exhausts
  float tz0 = -L / 2 + 0.005f, tz1 = -L / 2 + 0.2f;
  loftPair(S, B, tz0, tz1, 0.18f, 0.62f, 0.004f, trim, 0.02f);
  if (type != 1) loftPair(S, B, tz0 + 0.01f, tz1 - 0.02f, 0.3f, 0.58f, 0.008f, tail, 0.02f);
  B.params(-L / 2, hw, yb, yt);
  float rz = -L / 2 - T.dome * 0.85f;
  if (type == 1) {
    // four round lamps
    box(S, v3(0, yt - 0.135f, rz + 0.012f), hw * 1.7f, 0.2f, 0.02f, 0, trim);
    for (float sx : {-1.f, 1.f}) {
      discZ(S, v3(sx * hw * 0.68f, yt - 0.135f, rz - 0.004f), 0.088f, -1, tail);
      discZ(S, v3(sx * hw * 0.36f, yt - 0.135f, rz - 0.004f), 0.07f, -1, tail);
      discZ(S, v3(sx * hw * 0.68f, yt - 0.135f, rz - 0.006f), 0.035f, -1, {hex(0x400000), 0.3f, MAT_PLAIN, hex(0xff5030), 5.f});
    }
  } else if (type == 2) {
    // three round lamps a side in a dark panel
    box(S, v3(0, yt - 0.14f, rz + 0.012f), hw * 1.75f, 0.17f, 0.02f, 0, trim);
    for (float sx : {-1.f, 1.f}) for (int k = 0; k < 3; k++)
      discZ(S, v3(sx * hw * (0.36f + k * 0.2f), yt - 0.14f, rz - 0.004f), 0.062f, -1, k == 1 ? amber : tail);
  } else if (type == 3) {
    for (float sx : {-1.f, 1.f}) { V3 c = v3(sx * hw * 0.62f, yt - 0.15f, rz + 0.004f); discZ(S, c, 0.085f, -1, tail); discZ(S, c + v3(-sx * 0.1f, 0, 0), 0.085f, -1, tail); }
  } else {
    for (float sx : {-1.f, 1.f}) box(S, v3(sx * hw * 0.55f, yt - 0.13f, rz + 0.01f), hw * 0.5f, 0.075f, 0.03f, 0, tail);
  }
  box(S, v3(0, yb + 0.17f, rz - 0.012f), 0.33f, 0.165f, 0.02f, 0, plate);
  // rear diffuser with fins
  box(S, v3(0, yb - 0.02f, -L / 2 + 0.08f), W * 0.7f, 0.08f, 0.22f, 0, matte, 0, true);
  for (float x = -0.3f; x <= 0.31f; x += 0.15f) box(S, v3(x, yb - 0.02f, -L / 2 + 0.02f), 0.012f, 0.1f, 0.2f, 0, trim, 0, true);
  const Surf sooty{hex(0x050505), 0.9f}, burnt{hex(0x9a8fb0), 0.2f, MAT_METAL};
  if (type == 0) tubeZ(S, v3(0.42f, yb + 0.05f, -L / 2 - 0.1f), 0.062f, 0.36f, burnt, sooty);                                      // one big cannon
  else if (type == 1) for (float x : {-0.36f, -0.52f}) tubeZ(S, v3(-x, yb + 0.05f, -L / 2 - 0.07f), 0.045f, 0.26f, chrome, sooty);  // twin, one side
  else if (type == 2) tubeZ(S, v3(0.4f, yb + 0.06f, -L / 2 - 0.08f), 0.068f, 0.3f, chrome, sooty);
  else for (float x : {0.34f, 0.44f}) tubeZ(S, v3(x, yb + 0.05f, -L / 2 - 0.05f), 0.032f, 0.2f, chrome, sooty);

  // ---- body kit ----
  float fhw, fyb, fyt;
  B.params(L / 2 - 0.1f, fhw, fyb, fyt);
  const Surf carbon{hex(0x0b0b0d), 0.35f, MAT_CARPAINT};
  // front splitter and its stays
  if (type < 4) box(S, v3(0, fyb - 0.03f, L / 2 - 0.02f), fhw * 1.9f, 0.018f, 0.3f, 0, carbon, 0, true);
  if (type < 3) for (float sx : {-1.f, 1.f}) box(S, v3(sx * fhw * 0.6f, fyb + 0.02f, L / 2 + 0.09f), 0.008f, 0.1f, 0.008f, 0, chrome, 0.5f, true);
  // canards on the bumper corners
  if (type == 0 || type == 2) for (float sx : {-1.f, 1.f}) for (float dy : {0.1f, 0.2f}) {
    V3 q = B.point(L / 2 - 0.22f, sx > 0 ? -0.35f : float(M_PI) + 0.35f);
    box(S, v3(q.x + sx * 0.03f, fyb + dy, L / 2 - 0.22f), 0.1f, 0.012f, 0.22f, 0, carbon, -0.22f, true);
  }
  // over-fenders: two stepped shells so the flare blends into the wing
  if (type == 0 || type == 1) for (float z : {T.zF, T.zR}) {
    loftPair(S, B, z - arch - 0.16f, z + arch + 0.16f, -1.2f, 0.5f, 0.014f, paint, 0.03f);
    loftPair(S, B, z - arch - 0.09f, z + arch + 0.09f, -1.2f, 0.36f, 0.03f, paint, 0.03f);
    // rivets along the top edge
    for (float dz = -arch - 0.05f; dz <= arch + 0.06f; dz += 0.1f) for (float sx : {-1.f, 1.f}) {
      V3 q = B.point(z + dz, sx > 0 ? 0.3f : float(M_PI) - 0.3f, 0.033f);
      box(S, q, 0.014f, 0.014f, 0.014f, 0, chrome, 0, true);
    }
  }
  // side-skirt extensions
  if (type < 4) loftPair(S, B, T.zR + arch + 0.05f, T.zF - arch - 0.05f, -1.15f, -0.9f, 0.03f, carbon);
  // bonnet louvres / vents
  if (type == 1 || type == 2) for (float sx : {-1.f, 1.f}) for (int k = 0; k < 4; k++) {
    float z = T.zF + 0.05f + k * 0.07f;
    loft(S, B, z, z + 0.035f, H + sx * 0.38f - 0.14f, H + sx * 0.38f + 0.14f, 0.004f, matte, 0.02f);
  }
  if (type == 0) loft(S, B, T.zF - 0.25f, T.zF + 0.3f, H - 0.2f, H + 0.2f, 0.004f, matte, 0.05f);  // bonnet vent
  // tow straps
  if (type == 0 || type == 3) {
    box(S, v3(-fhw * 0.55f, fyb + 0.1f, L / 2 + T.dome + 0.03f), 0.03f, 0.05f, 0.12f, 0, {hex(0xe01818), 0.7f}, 0, true);
    box(S, v3(fhw * 0.5f, yb + 0.1f, -L / 2 - T.dome - 0.03f), 0.03f, 0.05f, 0.12f, 0, {hex(0xe01818), 0.7f}, 0, true);
  }

  // ---- livery: stickers, numbers, banners (all invented names) ----
  if (type < 4 && !S.stickers.empty() && !S.sideGfx.empty() && !S.banners.empty() && !S.numbers.empty()) {
    auto st = [&](int i) { return S.stickers[size_t(i) % S.stickers.size()]; };
    float doorZ = (T.zF + T.zR) / 2 + 0.05f, span = T.zF - T.zR - 2 * arch;
    if (type == 0) {         // drift missile: slashes down the flank, sponsor stack, number
      sideDecal(S, B, doorZ, span * 0.95f, -0.25f, 0.42f, S.sideGfx[0]);
      sideDecal(S, B, doorZ + 0.2f, 0.44f, 0.05f, 0.5f, S.numbers[0], 0.007f);
      sideDecal(S, B, doorZ - 0.55f, 0.6f, -0.5f, -0.3f, st(6), 0.007f);
      sideDecal(S, B, T.zR - 0.05f, 0.62f, 0.42f, 0.6f, st(0), 0.036f);
      sideDecal(S, B, T.zF + 0.02f, 0.5f, 0.42f, 0.58f, st(1), 0.036f);
    } else if (type == 1) {  // works team: stripe, sponsor row on the sill
      sideDecal(S, B, doorZ, span * 0.95f, -0.36f, -0.12f, S.sideGfx[2]);
      sideDecal(S, B, doorZ + 0.2f, 0.42f, 0.0f, 0.46f, S.numbers[1], 0.007f);
      for (int k = 0; k < 3; k++) sideDecal(S, B, doorZ - 0.62f + k * 0.5f, 0.44f, -0.62f, -0.44f, st(3 + k * 2), 0.007f);
      sideDecal(S, B, T.zR, 0.66f, 0.45f, 0.62f, st(2), 0.036f);
    } else if (type == 2) {  // street: one bold stripe and a door sticker
      sideDecal(S, B, doorZ, span * 0.95f, -0.4f, 0.05f, S.sideGfx[1]);
      sideDecal(S, B, doorZ - 0.3f, 0.7f, 0.12f, 0.36f, st(8), 0.007f);
      sideDecal(S, B, T.zR + 0.1f, 0.5f, 0.42f, 0.58f, st(4), 0.007f);
    } else {                 // club racer: roundel and two small stickers
      sideDecal(S, B, doorZ, 0.46f, -0.2f, 0.5f, S.numbers[2], 0.007f);
      sideDecal(S, B, T.zR + 0.08f, 0.5f, 0.3f, 0.5f, st(9), 0.007f);
      sideDecal(S, B, T.zF - 0.12f, 0.46f, 0.3f, 0.48f, st(11), 0.007f);
      topDecal(S, B, L / 2 - 0.75f, L / 2 - 0.35f, 0.3f, S.numbers[2], true);
    }
    if (!open) {
      BodyShape C;
      C.st = T.cabin; C.nx = C.nyTop = C.nyBot = 3.2f; C.tumble = 0.28f; C.dome = 0;
      topDecal(S, C, T.roof1 + 0.03f, T.roof1 + 0.17f, 0.78f, S.banners[size_t(type)], true, 0.007f);
      if (type != 2) topDecal(S, C, T.roof0 - 0.2f, T.roof0 - 0.05f, 0.7f, S.stickers[size_t(type == 0 ? 6 : 3)], false, 0.007f);
    }
  }
  // wing
  B.params(-L / 2 + 0.3f, hw, yb, yt);
  if (T.wing == 1) box(S, v3(0, yt + 0.03f, -L / 2 + 0.2f), W * 0.86f, 0.04f, 0.16f, 0, paint, 0.35f, true);
  else if (T.wing >= 2) {
    bool tall = T.wing == 2;
    float hh = tall ? 0.26f : 0.17f;
    box(S, v3(0, yt + hh, -L / 2 + 0.3f), W * (tall ? 0.94f : 0.98f), 0.045f, 0.32f, 0, tall ? Surf{hex(0x17181b), 0.32f, MAT_CARPAINT} : paint, 0.08f, true);
    for (float sx : {-1.f, 1.f}) box(S, v3(sx * W * (tall ? 0.3f : 0.45f), yt + hh / 2, -L / 2 + 0.3f), 0.05f, hh, 0.12f, 0, tall ? trim : paint);
    if (tall) for (float sx : {-1.f, 1.f}) box(S, v3(sx * W * 0.47f, yt + hh + 0.02f, -L / 2 + 0.3f), 0.012f, 0.14f, 0.36f, 0, {hex(0x17181b), 0.32f, MAT_CARPAINT}, 0, true);
  }
  // under-body so you never see through the arches
  box(S, v3(0, 0.17f, 0), W * 0.86f, 0.06f, L * 0.9f, 0, matte, 0, true);
  for (float z : {T.zF, T.zR}) for (float sx : {-1.f, 1.f}) box(S, v3(sx * (W / 2 - 0.22f), T.wheelR + 0.1f, z), 0.3f, arch * 1.5f, arch * 1.9f, 0, matte, 0, true);
  M.body.count = uint32_t(S.idx.size()) - M.body.first;

  // ---- wheel (axis along x, centred at the origin, symmetric) ----
  M.wheel.first = uint32_t(S.idx.size());
  const Surf tire{hex(0x111112), 0.88f}, rim{hex(type == 1 ? 0x9a7a3a : 0xb8bcc2), 0.22f, MAT_METAL}, dark{hex(0x1a1b1e), 0.5f, MAT_METAL};
  float r = T.wheelR, w = T.tireW, rr = r * 0.66f;
  cylX(S, v3(0, 0, 0), r, w, 24, tire, tire);
  cylX(S, v3(0, 0, 0), rr, w + 0.004f, 20, dark, dark);
  for (float sx : {-1.f, 1.f}) {
    for (int k = 0; k < 6; k++) {
      float a = float(k) / 6 * 2 * float(M_PI);
      // spoke: a thin box rotated about the axle
      float mid = rr * 0.52f, c = cosf(a), s = sinf(a);
      V3 centre = v3(sx * (w / 2 + 0.004f), c * mid, s * mid);
      V3 ax = v3(0, c, s), side = v3(0, -s, c), n = v3(sx, 0, 0);
      float hl = rr * 0.48f, hwid = 0.024f;
      quad(S, centre - ax * hl - side * hwid, centre - ax * hl + side * hwid, centre + ax * hl + side * hwid, centre + ax * hl - side * hwid, n, rim);
    }
    cylX(S, v3(sx * (w / 2 + 0.006f), 0, 0), 0.07f, 0.01f, 12, rim, rim);
    // polished lip, brake disc behind the spokes
    const int N = 28;
    for (int k = 0; k < N; k++) {
      float a0 = float(k) / N * 2 * float(M_PI), a1 = float(k + 1) / N * 2 * float(M_PI);
      V3 d0 = v3(0, cosf(a0), sinf(a0)), d1 = v3(0, cosf(a1), sinf(a1)), o = v3(sx * (w / 2 + 0.005f), 0, 0), nn = v3(sx, 0, 0);
      auto ring = [&](float r0, float r1, const Surf &sf, float dx) {
        V3 oo = o + v3(sx * dx, 0, 0);
        if (sx > 0) quad(S, oo + d0 * r0, oo + d1 * r0, oo + d1 * r1, oo + d0 * r1, nn, sf); else quad(S, oo + d1 * r0, oo + d0 * r0, oo + d0 * r1, oo + d1 * r1, nn, sf);
      };
      ring(rr * 0.9f, rr + 0.004f, rim, 0.002f);
      ring(0.06f, rr * 0.8f, {hex(0x55585c), 0.35f, MAT_METAL}, -0.035f);
      // tyre lettering: two arcs of text on the sidewall, upright at the top
      if (S.tireText.u1 > 0 && type < 4) {
        float f0 = fmodf(float(k) / N * 2, 1.f), f1 = f0 + 2.f / N;
        if (f0 < 0.72f) {
          float g0 = f0 / 0.72f, g1 = std::min(1.f, f1 / 0.72f);
          const UVRect &t = S.tireText;
          float ua = sx > 0 ? t.u1 + (t.u0 - t.u1) * g0 : t.u0 + (t.u1 - t.u0) * g0, ub = sx > 0 ? t.u1 + (t.u0 - t.u1) * g1 : t.u0 + (t.u1 - t.u0) * g1;
          const Surf st{hex(0xffffff), 0.6f, MAT_STICKER};
          float r0 = rr + 0.022f, r1 = r - 0.02f;
          V3 oo = o + v3(sx * 0.001f, 0, 0);
          uint32_t i0 = addVert(S, oo + d0 * r0, nn, st, ua, t.v1), i1 = addVert(S, oo + d1 * r0, nn, st, ub, t.v1), i2 = addVert(S, oo + d1 * r1, nn, st, ub, t.v0), i3 = addVert(S, oo + d0 * r1, nn, st, ua, t.v0);
          if (sx > 0) S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3}); else S.idx.insert(S.idx.end(), {i1, i0, i3, i1, i3, i2});
        }
      }
    }
  }
  M.wheel.count = uint32_t(S.idx.size()) - M.wheel.first;
  (out ? *out : S.cars).push_back(M);
}
}  // namespace

void buildCarModels(Scene &S) {
  // Silvia (S15-inspired)
  buildCar(S, {4.45f, 1.70f, 0.315f, 0.235f, 1.27f, -1.255f, 0.735f, 4.6f, 5, 2.8f, 0.07f, 0.16f,
               {{-2.225f, 0.79f, 0.31f, 0.80f}, {-2.12f, 0.835f, 0.25f, 0.86f}, {-1.6f, 0.845f, 0.21f, 0.885f}, {-1.1f, 0.85f, 0.2f, 0.9f}, {0, 0.848f, 0.2f, 0.885f},
                {0.72f, 0.84f, 0.2f, 0.86f}, {1.4f, 0.83f, 0.21f, 0.775f}, {1.98f, 0.8f, 0.2f, 0.67f}, {2.225f, 0.73f, 0.22f, 0.57f}},
               {{-1.18f, 0.79f, 0.84f, 0.89f}, {-0.72f, 0.725f, 0.84f, 1.245f}, {-0.2f, 0.72f, 0.84f, 1.285f}, {0.12f, 0.72f, 0.84f, 1.27f}, {0.74f, 0.79f, 0.82f, 0.865f}},
               -0.66f, 0.12f, -0.12f, 1.93f, 2.2f, 0.42f, 0.78f, 1, 0xeeeeea}, 0);
  // GT-R (R34-inspired)
  buildCar(S, {4.60f, 1.785f, 0.33f, 0.255f, 1.32f, -1.345f, 0.77f, 7, 7.5f, 3.6f, 0.07f, 0.12f,
               {{-2.3f, 0.84f, 0.32f, 0.84f}, {-2.16f, 0.875f, 0.26f, 0.925f}, {-1.5f, 0.888f, 0.21f, 0.945f}, {-1.05f, 0.892f, 0.2f, 0.955f}, {0, 0.886f, 0.2f, 0.935f},
                {0.8f, 0.88f, 0.2f, 0.915f}, {1.5f, 0.876f, 0.21f, 0.865f}, {2.05f, 0.865f, 0.2f, 0.795f}, {2.22f, 0.85f, 0.21f, 0.755f}, {2.3f, 0.81f, 0.24f, 0.7f}},
               {{-1.12f, 0.82f, 0.9f, 0.95f}, {-0.78f, 0.75f, 0.9f, 1.315f}, {-0.2f, 0.745f, 0.9f, 1.36f}, {0.2f, 0.745f, 0.9f, 1.345f}, {0.84f, 0.82f, 0.88f, 0.915f}},
               -0.72f, 0.2f, -0.12f, 2.03f, 2.29f, 0.18f, 0.62f, 2, 0x1f5fc8}, 1);
  // Supra (A80-inspired)
  buildCar(S, {4.52f, 1.81f, 0.33f, 0.255f, 1.26f, -1.29f, 0.775f, 3.3f, 3.8f, 2.4f, 0.09f, 0.2f,
               {{-2.26f, 0.8f, 0.31f, 0.79f}, {-2.1f, 0.88f, 0.26f, 0.855f}, {-1.5f, 0.9f, 0.21f, 0.86f}, {-1.0f, 0.905f, 0.2f, 0.86f}, {0, 0.89f, 0.2f, 0.84f},
                {0.68f, 0.88f, 0.2f, 0.82f}, {1.4f, 0.87f, 0.21f, 0.725f}, {2.0f, 0.82f, 0.2f, 0.585f}, {2.26f, 0.7f, 0.24f, 0.49f}},
               {{-1.38f, 0.8f, 0.8f, 0.845f}, {-0.72f, 0.71f, 0.8f, 1.205f}, {-0.12f, 0.705f, 0.8f, 1.275f}, {0.14f, 0.705f, 0.8f, 1.262f}, {0.7f, 0.8f, 0.79f, 0.82f}},
               -0.6f, 0.14f, 0, 1.86f, 2.2f, 0.12f, 0.62f, 3, 0xe86a1a}, 2);
  // Miata (NA-inspired roadster)
  buildCar(S, {3.97f, 1.675f, 0.29f, 0.205f, 1.155f, -1.11f, 0.72f, 3.6f, 3.6f, 2.3f, 0.09f, 0.14f,
               {{-1.985f, 0.75f, 0.31f, 0.75f}, {-1.85f, 0.815f, 0.26f, 0.815f}, {-1.3f, 0.833f, 0.22f, 0.83f}, {-0.6f, 0.835f, 0.2f, 0.805f}, {0.3f, 0.83f, 0.2f, 0.8f},
                {0.9f, 0.82f, 0.2f, 0.765f}, {1.5f, 0.785f, 0.2f, 0.68f}, {1.985f, 0.66f, 0.26f, 0.555f}},
               {{-0.98f, 0.74f, 0.76f, 0.84f}, {-0.6f, 0.665f, 0.76f, 1.17f}, {-0.25f, 0.66f, 0.76f, 1.215f}, {0.0f, 0.66f, 0.76f, 1.2f}, {0.5f, 0.74f, 0.75f, 0.8f}},
               -0.52f, 0.0f, 0, 0, 0, 0, 0, 0, 0xc41d24}, 3);

  // ---- everyday traffic: white paint, recoloured per instance ----
  // taxi / saloon (boxy three-box shape)
  for (int t : {4, 5})
    buildCar(S, {4.7f, 1.7f, 0.31f, 0.2f, 1.4f, -1.4f, 0.73f, 6, 6.f, 3.2f, 0.05f, 0.1f,
                 {{-2.35f, 0.78f, 0.34f, 0.86f}, {-2.2f, 0.83f, 0.27f, 0.95f}, {-1.5f, 0.845f, 0.22f, 0.97f}, {-0.5f, 0.85f, 0.21f, 0.96f}, {0.6f, 0.85f, 0.21f, 0.94f},
                  {1.4f, 0.84f, 0.22f, 0.9f}, {2.1f, 0.82f, 0.24f, 0.84f}, {2.35f, 0.78f, 0.3f, 0.76f}},
                 {{-1.55f, 0.78f, 0.9f, 0.98f}, {-1.05f, 0.74f, 0.9f, 1.44f}, {-0.3f, 0.74f, 0.9f, 1.48f}, {0.25f, 0.74f, 0.9f, 1.46f}, {0.95f, 0.78f, 0.88f, 0.96f}},
                 -0.95f, 0.3f, -0.3f, 2.1f, 2.33f, 0.2f, 0.6f, 0, 0xffffff}, t, &S.npcCars);
  // kei van (tall one-box)
  buildCar(S, {3.4f, 1.48f, 0.27f, 0.16f, 1.15f, -1.15f, 0.62f, 7, 7.f, 4.f, 0.04f, 0.06f,
               {{-1.7f, 0.7f, 0.3f, 1.0f}, {-1.6f, 0.73f, 0.24f, 1.05f}, {0, 0.735f, 0.22f, 1.05f}, {1.2f, 0.73f, 0.22f, 1.0f}, {1.6f, 0.72f, 0.24f, 0.92f}, {1.7f, 0.69f, 0.3f, 0.85f}},
               {{-1.62f, 0.7f, 1.0f, 1.1f}, {-1.5f, 0.69f, 1.0f, 1.82f}, {0.5f, 0.69f, 1.0f, 1.85f}, {0.95f, 0.69f, 1.0f, 1.8f}, {1.5f, 0.7f, 0.95f, 1.02f}},
               -1.45f, 0.95f, 0.2f, 1.5f, 1.69f, 0.25f, 0.6f, 0, 0xffffff}, 6, &S.npcCars);
  // patrol car: the saloon in black over white, with a light bar
  {
    buildCar(S, {4.7f, 1.7f, 0.31f, 0.2f, 1.4f, -1.4f, 0.73f, 6, 6.f, 3.2f, 0.05f, 0.1f,
                 {{-2.35f, 0.78f, 0.34f, 0.86f}, {-2.2f, 0.83f, 0.27f, 0.95f}, {-1.5f, 0.845f, 0.22f, 0.97f}, {-0.5f, 0.85f, 0.21f, 0.96f}, {0.6f, 0.85f, 0.21f, 0.94f},
                  {1.4f, 0.84f, 0.22f, 0.9f}, {2.1f, 0.82f, 0.24f, 0.84f}, {2.35f, 0.78f, 0.3f, 0.76f}},
                 {{-1.55f, 0.78f, 0.9f, 0.98f}, {-1.05f, 0.74f, 0.9f, 1.44f}, {-0.3f, 0.74f, 0.9f, 1.48f}, {0.25f, 0.74f, 0.9f, 1.46f}, {0.95f, 0.78f, 0.88f, 0.96f}},
                 -0.95f, 0.3f, -0.3f, 2.1f, 2.33f, 0.2f, 0.6f, 0, 0xffffff}, 7, &S.npcCars);
    const CarModel &M = S.npcCars.back();
    std::vector<char> seen(S.verts.size(), 0);
    for (uint32_t i = M.body.first; i < M.body.first + M.body.count; i++) {
      uint32_t vi = S.idx[i];
      if (seen[vi]) continue;
      seen[vi] = 1;
      Vertex &v = S.verts[vi];
      if (v.col[0] != 255 || v.col[1] != 255 || v.col[2] != 255) continue;   // paint only
      bool top = v.p[1] > 0.78f;                                              // bonnet, roof, boot and pillars in black; sides in white
      uint8_t c = top ? 10 : 236;
      v.col[0] = v.col[1] = v.col[2] = c;
    }
  }

  // ---- pedestrians: three builds, hinged arms and legs, umbrella ----
  struct Ring { float y, rx, rz, oz; };
  auto ringLoft = [&](const std::vector<Ring> &R, const Surf &sf, int segs = 10) {
    uint32_t base = uint32_t(S.verts.size());
    for (size_t i = 0; i < R.size(); i++) for (int j = 0; j <= segs; j++) {
      float a = float(j) / segs * 2 * float(M_PI), c = cosf(a), sn = sinf(a);
      size_t i0 = i > 0 ? i - 1 : i, i1 = i + 1 < R.size() ? i + 1 : i;
      float slope = (R[i0].rx - R[i1].rx) / std::max(0.01f, R[i1].y - R[i0].y);
      addVert(S, v3(c * R[i].rx, R[i].y, R[i].oz + sn * R[i].rz), simd_normalize(v3(c * R[i].rz, slope * 0.6f, sn * R[i].rx)), sf);
    }
    int W = segs + 1;
    for (size_t i = 0; i + 1 < R.size(); i++) for (int j = 0; j < segs; j++) {
      uint32_t a = base + uint32_t(i) * W + j, b = a + W;
      S.idx.insert(S.idx.end(), {a, b, a + 1, a + 1, b, b + 1});
    }
    for (int end = 0; end < 2; end++) {   // caps
      const Ring &r = end ? R.back() : R.front();
      for (int j = 0; j < segs; j++) {
        float a0 = float(j) / segs * 2 * float(M_PI), a1 = float(j + 1) / segs * 2 * float(M_PI);
        tri(S, v3(0, r.y, r.oz), v3(cosf(a0) * r.rx, r.y, r.oz + sinf(a0) * r.rz), v3(cosf(a1) * r.rx, r.y, r.oz + sinf(a1) * r.rz), v3(0, end ? 1.f : -1.f, 0), sf);
      }
    }
  };
  const Surf coat{hex(0xffffff), 0.85f}, skin{hex(0xc9a083), 0.65f}, hair{hex(0x16110e), 0.55f}, bag{hex(0x1a1c20), 0.7f}, shirt{hex(0xe6e4dc), 0.8f};
  auto head = [&](float y, bool longHair, bool cap) {
    ringLoft({{y - 0.19f, 0.045f, 0.045f, 0}, {y - 0.1f, 0.05f, 0.05f, 0}}, skin, 8);
    sphere(S, v3(0, y, 0.008f), 0.1f, skin, 1.16f);
    sphere(S, v3(0, y + 0.035f, -0.02f), 0.108f, hair, 0.98f);
    if (longHair) ringLoft({{y - 0.34f, 0.085f, 0.035f, -0.075f}, {y - 0.15f, 0.105f, 0.05f, -0.07f}, {y + 0.02f, 0.108f, 0.07f, -0.045f}}, hair, 8);
    if (cap) { ringLoft({{y + 0.06f, 0.112f, 0.112f, 0}, {y + 0.13f, 0.09f, 0.09f, 0}}, bag, 8); box(S, v3(0, y + 0.065f, 0.13f), 0.15f, 0.015f, 0.1f, 0, bag, 0, true); }
  };
  // 0: man in a jacket
  S.pedBody[0].first = uint32_t(S.idx.size());
  ringLoft({{0.84f, 0.165f, 0.11f, 0}, {0.96f, 0.175f, 0.118f, 0}, {1.14f, 0.165f, 0.108f, 0.005f}, {1.33f, 0.2f, 0.115f, 0}, {1.41f, 0.185f, 0.1f, 0}, {1.455f, 0.08f, 0.065f, 0}}, coat);
  box(S, v3(0, 1.32f, 0.108f), 0.07f, 0.2f, 0.02f, 0, shirt, 0, true);
  head(1.63f, false, false);
  S.pedBody[0].count = uint32_t(S.idx.size()) - S.pedBody[0].first;
  // 1: woman in a long coat, long hair, shoulder bag
  S.pedBody[1].first = uint32_t(S.idx.size());
  ringLoft({{0.5f, 0.2f, 0.15f, 0}, {0.75f, 0.175f, 0.125f, 0}, {0.98f, 0.15f, 0.105f, 0}, {1.1f, 0.125f, 0.092f, 0}, {1.3f, 0.172f, 0.1f, 0}, {1.385f, 0.16f, 0.09f, 0}, {1.425f, 0.07f, 0.06f, 0}}, coat);
  box(S, v3(0.2f, 0.95f, 0.02f), 0.09f, 0.22f, 0.28f, 0, {hex(0x6a2a2a), 0.6f}, 0, true);
  head(1.585f, true, false);
  S.pedBody[1].count = uint32_t(S.idx.size()) - S.pedBody[1].first;
  // 2: hoodie, cap and backpack
  S.pedBody[2].first = uint32_t(S.idx.size());
  ringLoft({{0.82f, 0.18f, 0.125f, 0}, {0.94f, 0.19f, 0.13f, 0}, {1.16f, 0.185f, 0.125f, 0}, {1.34f, 0.205f, 0.125f, 0}, {1.42f, 0.19f, 0.115f, -0.01f}, {1.48f, 0.1f, 0.09f, -0.02f}}, coat);
  box(S, v3(0, 1.2f, -0.17f), 0.27f, 0.36f, 0.13f, 0, bag, 0, true);
  head(1.64f, false, true);
  S.pedBody[2].count = uint32_t(S.idx.size()) - S.pedBody[2].first;
  // arm, hinged at the shoulder
  S.pedArm.first = uint32_t(S.idx.size());
  ringLoft({{-0.6f, 0.034f, 0.036f, 0.03f}, {-0.3f, 0.042f, 0.045f, 0}, {0.0f, 0.052f, 0.055f, 0}, {0.05f, 0.03f, 0.03f, 0}}, coat, 8);
  sphere(S, v3(0, -0.64f, 0.035f), 0.042f, skin, 1.2f);
  S.pedArm.count = uint32_t(S.idx.size()) - S.pedArm.first;
  // leg, hinged at the hip (trousers take the instance tint)
  S.pedLeg.first = uint32_t(S.idx.size());
  ringLoft({{-0.8f, 0.045f, 0.05f, 0}, {-0.45f, 0.058f, 0.062f, 0.005f}, {-0.05f, 0.08f, 0.085f, 0}, {0.03f, 0.07f, 0.075f, 0}}, coat, 8);
  box(S, v3(0, -0.835f, 0.045f), 0.1f, 0.075f, 0.26f, 0, {hex(0x0c0c0c), 0.5f}, 0, true);
  S.pedLeg.count = uint32_t(S.idx.size()) - S.pedLeg.first;
  // umbrella: origin at the hand
  S.umbrella.first = uint32_t(S.idx.size());
  box(S, v3(0, 0.45f, 0), 0.016f, 1.0f, 0.016f, 0, bag, 0, true);
  box(S, v3(0, -0.06f, 0.02f), 0.02f, 0.02f, 0.06f, 0, bag, 0, true);
  for (int j = 0; j < 8; j++) {
    float a0 = float(j) / 8 * 2 * float(M_PI), a1 = float(j + 1) / 8 * 2 * float(M_PI), am = (a0 + a1) / 2;
    V3 apex = v3(0, 0.95f, 0), p0 = v3(cosf(a0) * 0.56f, 0.76f, sinf(a0) * 0.56f), p1 = v3(cosf(a1) * 0.56f, 0.76f, sinf(a1) * 0.56f);
    V3 m0 = v3(cosf(a0) * 0.3f, 0.9f, sinf(a0) * 0.3f), m1 = v3(cosf(a1) * 0.3f, 0.9f, sinf(a1) * 0.3f), n = simd_normalize(v3(cosf(am) * 0.4f, 1, sinf(am) * 0.4f));
    tri(S, apex, m1, m0, n, coat);
    quad(S, m0, m1, p1, p0, n, coat);
  }
  S.umbrella.count = uint32_t(S.idx.size()) - S.umbrella.first;

  // ---- level-crossing barrier arm: pivot at the origin, unit length along +x (scaled per crossing) ----
  // ---- breakable street furniture (origin on the ground, at the middle of the base) ----
  {
    auto begin = [&](int k) { S.props[k].first = uint32_t(S.idx.size()); };
    auto end = [&](int k) { S.props[k].count = uint32_t(S.idx.size()) - S.props[k].first; };
    // traffic cones: a round cone on a square rubber foot with two reflective collars (white body: tinted per instance, so there are
    // orange, red, green and blue-and-yellow ones); look 7 is the tall slim post on a weighted base, look 8 a cone carrying a warning lamp
    auto frustum = [&](float y0, float r0, float y1, float r1, const Surf &sf) {
      const int N = 12;
      for (int k = 0; k < N; k++) {
        float a0 = k * 6.2832f / N, a1 = (k + 1) * 6.2832f / N;
        V3 n = simd_normalize(v3(cosf((a0 + a1) / 2), (r0 - r1) / std::max(0.01f, y1 - y0), sinf((a0 + a1) / 2)));
        quad(S, v3(cosf(a0) * r0, y0, sinf(a0) * r0), v3(cosf(a1) * r0, y0, sinf(a1) * r0), v3(cosf(a1) * r1, y1, sinf(a1) * r1), v3(cosf(a0) * r1, y1, sinf(a0) * r1), n, sf);
      }
    };
    const Surf rubber{hex(0x151515), 0.85f}, body{hex(0xffffff), 0.55f}, collar{hex(0xeeeeea), 0.25f, MAT_PLAIN, hex(0xffffff), 0.12f};
    begin(0);
    box(S, v3(0, 0.02f, 0), 0.38f, 0.04f, 0.38f, 0, rubber, 0, true);
    frustum(0.04f, 0.14f, 0.22f, 0.105f, body); frustum(0.22f, 0.105f, 0.32f, 0.088f, collar); frustum(0.32f, 0.088f, 0.42f, 0.07f, body);
    frustum(0.42f, 0.07f, 0.5f, 0.056f, collar); frustum(0.5f, 0.056f, 0.7f, 0.022f, body);
    box(S, v3(0, 0.705f, 0), 0.04f, 0.01f, 0.04f, 0, body, 0, true);
    end(0);
    begin(7);
    frustum(0, 0.2f, 0.07f, 0.17f, rubber); box(S, v3(0, 0.075f, 0), 0.24f, 0.01f, 0.24f, 0, rubber, 0, true);
    frustum(0.07f, 0.045f, 0.45f, 0.04f, body); frustum(0.45f, 0.042f, 0.6f, 0.042f, collar); frustum(0.6f, 0.04f, 0.72f, 0.04f, body);
    frustum(0.72f, 0.042f, 0.85f, 0.042f, collar); frustum(0.85f, 0.04f, 0.98f, 0.03f, body);
    box(S, v3(0, 0.985f, 0), 0.06f, 0.01f, 0.06f, 0, body, 0, true);
    end(7);
    begin(8);
    box(S, v3(0, 0.02f, 0), 0.38f, 0.04f, 0.38f, 0, rubber, 0, true);
    frustum(0.04f, 0.14f, 0.3f, 0.095f, body); frustum(0.3f, 0.095f, 0.42f, 0.075f, collar); frustum(0.42f, 0.075f, 0.66f, 0.03f, body);
    box(S, v3(0, 0.73f, 0), 0.11f, 0.13f, 0.11f, 0, {hex(0x401800), 0.3f, MAT_PLAIN, hex(0xff9a1a), 3.5f}, 0, true);
    end(8);
    begin(1);   // beer crate (white: tinted per instance)
    box(S, v3(0, 0.16f, 0), 0.46f, 0.3f, 0.34f, 0, {hex(0xffffff), 0.7f}, 0, true);
    box(S, v3(0, 0.32f, 0), 0.38f, 0.04f, 0.26f, 0, {hex(0x2a1a0a), 0.6f}, 0, true);
    end(1);
    begin(2);   // oil drum
    for (int k = 0; k < 8; k++) { float a = k * 0.785f; box(S, v3(cosf(a) * 0.24f, 0.44f, sinf(a) * 0.24f), 0.2f, 0.88f, 0.04f, a + 1.5708f, {hex(0xffffff), 0.5f, MAT_METAL}, 0, true); }
    box(S, v3(0, 0.87f, 0), 0.46f, 0.03f, 0.46f, 0.39f, {hex(0x3a3a3c), 0.5f, MAT_METAL}, 0, true);
    end(2);
    begin(3);   // litter bin
    box(S, v3(0, 0.42f, 0), 0.48f, 0.84f, 0.48f, 0, {hex(0xffffff), 0.6f}, 0, true);
    box(S, v3(0, 0.86f, 0), 0.52f, 0.05f, 0.52f, 0, {hex(0x151515), 0.6f}, 0, true);
    end(3);
    for (int k = 0; k < 2; k++) {   // street lamp: post, arm reaching over the road (+z), lamp head
      begin(5 + k);
      const Surf pole{hex(0x50545a), 0.5f, MAT_METAL};
      box(S, v3(0, 3.2f, 0), 0.16f, 6.4f, 0.16f, 0, pole, 0, true);
      box(S, v3(0, 6.35f, 0.95f), 0.1f, 0.1f, 1.9f, 0, pole, 0, true);
      box(S, v3(0, 6.3f, 1.95f), 0.4f, 0.14f, 0.75f, 0, {hex(0x202020), 0.4f, MAT_PLAIN, hex(k ? 0xdfe8ff : 0xffa646), 6.f}, 0, true);
      end(5 + k);
    }
    // A-frame signboards: look 4 is the plain lit board; 11 to 15 carry a shop's own sign from the atlas on both faces
    begin(4);
    for (float sg : {-1.f, 1.f}) box(S, v3(0, 0.45f, sg * 0.11f), 0.55f, 0.92f, 0.03f, 0, {hex(0x202020), 0.5f, MAT_PLAIN, hex(0xfff0d0), 0.9f}, sg * 0.24f, true);
    end(4);
    for (int k = 11; k <= 15; k++) {
      begin(k);
      const uint32_t FRAME[] = {0x202020, 0x7a4a2a, 0xe8e4dc, 0x1d3f8f, 0x8a1a1a};
      for (float sg : {-1.f, 1.f}) {
        box(S, v3(0, 0.45f, sg * 0.11f), 0.55f, 0.92f, 0.03f, 0, {hex(FRAME[k - 11]), 0.6f}, sg * 0.24f, true);
        if (!S.vSigns.empty()) {
          const UVRect &r = S.vSigns[size_t(k * 37 + 5) % S.vSigns.size()];
          float h = 0.78f, w = std::min(0.46f, h * r.aspect), c = cosf(0.24f), sn = sinf(0.24f);
          auto P = [&](float x, float y) { return v3(sg * x, 0.45f + y * c, sg * (0.128f - y * sn)); };   // on the leaning face
          quadUV(S, P(-w / 2, -h / 2), P(w / 2, -h / 2), P(w / 2, h / 2), P(-w / 2, h / 2), v3(0, sn, sg * c), {hex(0xffffff), 0.5f, MAT_SIGN, {1, 1, 1}, 0.8f}, r);
        }
      }
      end(k);
    }
    for (int k : {1, 2, 3, 9, 10}) if (S.propLook[k].count) S.props[k] = S.propLook[k];   // real models where there is one
  }
  S.xingArm.first = uint32_t(S.idx.size());
  for (int k = 0; k < 8; k++) box(S, v3((k + 0.5f) / 8, 0, 0), 0.125f, 0.09f, 0.09f, 0, {hex(k % 2 ? 0x111111 : 0xf2c21a), 0.5f}, 0, true);
  S.xingArm.count = uint32_t(S.idx.size()) - S.xingArm.first;

  // ---- commuter train car: 20 m, origin at rail level, axis along z ----
  S.trainCar.first = uint32_t(S.idx.size());
  {
    const Surf steel{hex(0xc4c8cc), 0.32f, MAT_CARPAINT}, band{hex(0x12a07c), 0.4f}, under{hex(0x1a1b1e), 0.8f}, glow{hex(0x202020), 0.1f, MAT_PLAIN, hex(0xffe6bc), 0.55f}, door{hex(0xb4b8bc), 0.3f, MAT_METAL};
    const float Lc = 19.6f, Wc = 2.9f, y0 = 1.0f, y1 = 3.5f;
    box(S, v3(0, (y0 + y1) / 2, 0), Wc, y1 - y0, Lc, 0, steel, 0, true);
    box(S, v3(0, y1 + 0.12f, 0), Wc - 0.5f, 0.26f, Lc - 0.3f, 0, {hex(0x9a9ea2), 0.5f}, 0, true);   // roof
    for (float sx : {-1.f, 1.f}) {
      float x = sx * (Wc / 2 + 0.012f);
      box(S, v3(x, 3.2f, 0), 0.02f, 0.2f, Lc - 0.1f, 0, band);
      box(S, v3(x, 1.55f, 0), 0.02f, 0.12f, Lc - 0.1f, 0, band);
      // four doors a side, windows between them
      for (int d = 0; d < 4; d++) {
        float dz = -7.2f + d * 4.8f;
        box(S, v3(x, 2.05f, dz), 0.03f, 1.95f, 1.3f, 0, door);
        for (float h : {-0.33f, 0.33f}) box(S, v3(x + sx * 0.01f, 2.45f, dz + h), 0.03f, 0.75f, 0.4f, 0, glow);
      }
      for (int w = 0; w < 5; w++) {
        float wz = -9.6f + w * 4.8f, len = w == 0 || w == 4 ? 1.2f : 2.9f;
        if (w == 0) wz = -8.9f; if (w == 4) wz = 8.9f;
        box(S, v3(x, 2.45f, wz), 0.03f, 0.85f, len, 0, glow);
      }
    }
    for (float sz : {-1.f, 1.f}) {
      box(S, v3(0, 2.5f, sz * (Lc / 2 + 0.01f)), 2.2f, 0.9f, 0.03f, 0, {hex(0x08090b), 0.08f, MAT_METAL});     // cab window
      box(S, v3(0, 3.25f, sz * (Lc / 2 + 0.012f)), 1.2f, 0.26f, 0.03f, 0, {hex(0x101010), 0.3f, MAT_PLAIN, hex(0xffa030), 2.5f});  // destination board
      box(S, v3(0, 1.55f, sz * (Lc / 2 + 0.012f)), Wc - 0.1f, 0.5f, 0.03f, 0, band);
      for (float sx : {-1.f, 1.f}) box(S, v3(sx * 0.95f, 1.25f, sz * (Lc / 2 + 0.03f)), 0.3f, 0.16f, 0.04f, 0, {hex(0x303030), 0.2f, MAT_METAL});
      // bogie with two axles
      box(S, v3(0, 0.55f, sz * 6.6f), 2.3f, 0.5f, 3.2f, 0, under, 0, true);
      for (float az : {-1.05f, 1.05f}) cylX(S, v3(0, 0.43f, sz * 6.6f + az), 0.43f, 1.75f, 14, under, {hex(0x55585c), 0.4f, MAT_METAL});
    }
    box(S, v3(0, 0.82f, 0), 2.5f, 0.42f, 9.5f, 0, under, 0, true);                                     // underfloor gear
    // pantograph
    box(S, v3(0, y1 + 0.35f, 4.0f), 1.2f, 0.12f, 1.6f, 0, under, 0, true);
    for (float sg : {-1.f, 1.f}) box(S, v3(0, y1 + 0.95f, 4.0f + sg * 0.42f), 0.05f, 0.05f, 1.5f, 0, under, sg * 0.95f, true);
    box(S, v3(0, y1 + 1.52f, 4.0f), 1.9f, 0.05f, 0.08f, 0, under, 0, true);
  }
  S.trainCar.count = uint32_t(S.idx.size()) - S.trainCar.first;
}
