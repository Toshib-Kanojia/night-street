// Meshes for the garage: procedural wheels and tyres, brake discs and calipers, and for each of the four cars the parts that
// can be fitted to it (splitters, skirts, wings, exhaust tips, liveries), measured off that car's own bodywork. The body itself
// is also copied into pieces (factory wing, bumpers, the rest) so a wing can be taken off and a broken bumper can hang.
#include "garagekit.h"
#include "meshbuild.h"
#include <unordered_map>
#include <map>
#include <cstring>

using namespace mb;

namespace {
GarageKit K;
const float PI = 3.14159265f;
float gUV = 1;   // metres per mesh unit, for the detail pictures (they are mapped in metres)

struct Mesh {
  Scene &S; uint32_t first;
  explicit Mesh(Scene &s) : S(s), first(uint32_t(s.idx.size())) {}
  MeshRange done() const { return {first, uint32_t(S.idx.size()) - first}; }
};
V3 pol(float x, float r, float a) { return v3(x, r * cosf(a), r * sinf(a)); }
uint32_t vtx(Scene &S, V3 p, V3 n, const Surf &s) {
  float ax = fabsf(n.x), ay = fabsf(n.y), az = fabsf(n.z);
  float tu = (ax > ay && ax > az) ? p.z : p.x, tv = (ay >= ax && ay >= az) ? p.z : p.y;
  return addVert(S, p, n, s, tu * gUV + 0.0013f, tv * gUV + 0.0017f);
}
// flat quad / triangle; the normal is taken from the corners and turned to the side `hint` points to
void face(Scene &S, V3 a, V3 b, V3 c, V3 d, const Surf &s, V3 hint) {
  V3 n = simd_cross(b - a, c - a); float l = simd_length(n);
  if (l < 1e-10f) { n = simd_cross(c - a, d - a); l = simd_length(n); }
  if (l < 1e-10f) return;
  n /= l; if (simd_dot(n, hint) < 0) n = -n;
  uint32_t i0 = vtx(S, a, n, s), i1 = vtx(S, b, n, s), i2 = vtx(S, c, n, s), i3 = vtx(S, d, n, s);
  S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
}
void face3(Scene &S, V3 a, V3 b, V3 c, const Surf &s, V3 hint) {
  V3 n = simd_cross(b - a, c - a); float l = simd_length(n);
  if (l < 1e-10f) return;
  n /= l; if (simd_dot(n, hint) < 0) n = -n;
  uint32_t i0 = vtx(S, a, n, s), i1 = vtx(S, b, n, s), i2 = vtx(S, c, n, s);
  S.idx.insert(S.idx.end(), {i0, i1, i2});
}
struct PR { float x, r; };
// surface of revolution about the x axis through the profile. side +1: the outside is on the left of the direction the profile runs
// (a profile running towards +x at a constant radius then faces outwards)
void lathe(Scene &S, const std::vector<PR> &p, int segs, const Surf &s, float side, bool smooth) {
  size_t n = p.size();
  if (n < 2) return;
  std::vector<simd_float2> bn(n - 1);
  for (size_t i = 0; i + 1 < n; i++) { float dx = p[i + 1].x - p[i].x, dr = p[i + 1].r - p[i].r, l = std::max(1e-6f, hypotf(dx, dr)); bn[i] = simd_make_float2(-dr / l * side, dx / l * side); }
  for (size_t i = 0; i + 1 < n; i++) {
    simd_float2 n0 = bn[i], n1 = bn[i];
    if (smooth) { if (i > 0) n0 = simd_normalize(bn[i - 1] + bn[i]); if (i + 2 < n) n1 = simd_normalize(bn[i] + bn[i + 1]); }
    for (int k = 0; k < segs; k++) {
      float a0 = 2 * PI * k / segs, a1 = 2 * PI * (k + 1) / segs;
      auto N = [](simd_float2 q, float a) { return v3(q.x, q.y * cosf(a), q.y * sinf(a)); };
      uint32_t i0 = vtx(S, pol(p[i].x, p[i].r, a0), N(n0, a0), s), i1 = vtx(S, pol(p[i + 1].x, p[i + 1].r, a0), N(n1, a0), s);
      uint32_t i2 = vtx(S, pol(p[i + 1].x, p[i + 1].r, a1), N(n1, a1), s), i3 = vtx(S, pol(p[i].x, p[i].r, a1), N(n0, a1), s);
      if (p[i].r > 1e-5f) S.idx.insert(S.idx.end(), {i0, i1, i2});
      if (p[i + 1].r > 1e-5f || p[i].r > 1e-5f) S.idx.insert(S.idx.end(), {i0, i2, i3});
    }
  }
}

// ---------------------------------------------------------------- wheels
// A rim of radius 1 and width 1 about the x axis, its face towards +x. Everything painted is pure white, so the instance tint is the rim's colour.
MeshRange buildRim(Scene &S, int design, float &faceOut) {
  Mesh m(S); gUV = 0.25f;
  const Surf rim{hex(0xffffff), 0.27f, MAT_RIM}, lip{hex(0xffffff), 0.13f, MAT_RIM}, nut{hex(0x8f9297), 0.3f, MAT_RIM}, cap{hex(0x18191b), 0.35f, MAT_RIM};
  const int SEG = 40;
  bool dish = design == 4;
  float fc = dish ? 0.02f : design == 2 ? 0.43f : 0.40f, rSp = dish ? 0.735f : 0.905f;
  faceOut = fc;
  // the outer flange, then the inside of the barrel running back behind the spokes
  if (dish) lathe(S, {{0.50f, 1.0f}, {0.53f, 0.975f}, {0.50f, 0.945f}, {0.10f, 0.86f}, {0.05f, 0.75f}, {-0.50f, 0.73f}}, SEG, lip, 1, false);
  else lathe(S, {{0.50f, 1.0f}, {0.53f, 0.975f}, {0.50f, 0.94f}, {fc - 0.04f, 0.915f}, {-0.50f, 0.89f}}, SEG, rim, 1, false);
  auto spoke = [&](float a0, float a1, float r0, float r1, float w0, float w1, float x0, float x1, float depth) {
    V3 c0 = pol(x0, r0, a0), c1 = pol(x1, r1, a1), t0 = v3(0, -sinf(a0), cosf(a0)), t1 = v3(0, -sinf(a1), cosf(a1)), dx = v3(depth, 0, 0);
    V3 A = c0 - t0 * w0, B = c0 + t0 * w0, C = c1 + t1 * w1, D = c1 - t1 * w1;
    // a shallow ridge down the middle of the face catches the light
    V3 M0 = c0 + v3(0.012f, 0, 0), M1 = c1 + v3(0.012f, 0, 0);
    face(S, A, M0, M1, D, rim, v3(1, 0, 0) - t0 * 0.3f); face(S, M0, B, C, M1, rim, v3(1, 0, 0) + t0 * 0.3f);
    face(S, B, B - dx, C - dx, C, rim, t0); face(S, A, A - dx, D - dx, D, rim, -t0);
    face(S, A - dx, B - dx, C - dx, D - dx, rim, v3(-1, 0, 0));
  };
  float xh = fc;   // where the spokes meet the hub
  switch (design) {
    case 0: xh = fc - 0.10f; for (int i = 0; i < 6; i++) { float a = 2 * PI * i / 6; spoke(a, a, 0.20f, rSp, 0.105f, 0.066f, xh, fc, 0.13f); } break;                 // six stout spokes
    case 1: xh = fc - 0.05f; for (int i = 0; i < 10; i++) { float a = 2 * PI * i / 10; spoke(a, a, 0.22f, rSp, 0.05f, 0.036f, xh, fc, 0.10f); } break;                // ten slim ones
    case 2: xh = fc - 0.03f;                                                                                                                                           // cross mesh
      for (int i = 0; i < 12; i++) { float a = 2 * PI * i / 12, d = 2 * PI / 12 * 0.8f; spoke(a, a + d, 0.25f, rSp, 0.024f, 0.021f, xh, fc, 0.07f); spoke(a, a - d, 0.25f, rSp, 0.024f, 0.021f, xh, fc, 0.07f); }
      break;
    case 3: xh = fc - 0.16f; for (int i = 0; i < 5; i++) { float a = 2 * PI * i / 5 + 0.3f; spoke(a, a, 0.18f, rSp, 0.17f, 0.095f, xh, fc, 0.15f); } break;          // five-spoke star, deeply dished in
    case 4: xh = fc - 0.02f; for (int i = 0; i < 6; i++) { float a = 2 * PI * i / 6; spoke(a, a, 0.20f, rSp, 0.12f, 0.10f, xh, fc, 0.12f); } break;                   // deep dish: short spokes far back in a polished barrel
    case 5: xh = fc - 0.08f; for (int i = 0; i < 5; i++) { float a = 2 * PI * i / 5; spoke(a - 0.10f, a - 0.15f, 0.22f, rSp, 0.04f, 0.034f, xh, fc, 0.11f); spoke(a + 0.10f, a + 0.15f, 0.22f, rSp, 0.04f, 0.034f, xh, fc, 0.11f); } break;   // twin five
    default: xh = fc - 0.02f; for (int i = 0; i < 14; i++) { float a = 2 * PI * i / 14; spoke(a, a + 0.55f, 0.25f, rSp, 0.055f, 0.05f, xh, fc, 0.10f); } break;       // turbine
  }
  // hub: centre cap, face, and the collar behind it; five wheel nuts
  lathe(S, {{xh + 0.055f, 0.0f}, {xh + 0.055f, 0.075f}, {xh + 0.02f, 0.095f}}, 20, cap, -1, false);
  lathe(S, {{xh + 0.02f, 0.095f}, {xh + 0.02f, 0.255f}, {xh - 0.16f, 0.28f}}, 24, rim, -1, false);
  for (int i = 0; i < 5; i++) { float a = 2 * PI * i / 5 + 0.2f; cylX(S, pol(xh + 0.035f, 0.17f, a), 0.03f, 0.05f, 6, nut, nut); }
  return m.done();
}
// A tyre of radius 1 and width 1; k = where the rim's bead sits
MeshRange buildTyre(Scene &S, float k) {
  Mesh m(S); gUV = 0.3f;
  const Surf rub{hex(0x1c1c1e), 0.9f, MAT_TYRE};
  float h = 1 - k;
  std::vector<PR> p = {{-0.47f, k - 0.012f}, {-0.50f, k + 0.12f * h}, {-0.51f, k + 0.5f * h}, {-0.50f, k + 0.84f * h}, {-0.47f, 1 - 0.04f * h}, {-0.42f, 1.0f},
                       {-0.17f, 1.0f}, {-0.15f, 0.98f}, {-0.11f, 0.98f}, {-0.09f, 1.0f}, {0.09f, 1.0f}, {0.11f, 0.98f}, {0.15f, 0.98f}, {0.17f, 1.0f},
                       {0.42f, 1.0f}, {0.47f, 1 - 0.04f * h}, {0.50f, k + 0.84f * h}, {0.51f, k + 0.5f * h}, {0.50f, k + 0.12f * h}, {0.47f, k - 0.012f}};
  lathe(S, p, 40, rub, 1, true);
  return m.done();
}
// A brake disc of radius 1 (x in units of its thickness), with the bell that carries it; and the caliper that grips it, in the same units
MeshRange buildDisc(Scene &S) {
  Mesh m(S); gUV = 0.2f;
  const Surf steel{hex(0x8f9297), 0.34f, MAT_RIM}, bell{hex(0x2a2b2e), 0.5f, MAT_RIM};
  lathe(S, {{0.5f, 0.45f}, {0.5f, 1.0f}, {-0.5f, 1.0f}, {-0.5f, 0.45f}}, 36, steel, -1, false);
  lathe(S, {{1.0f, 0.0f}, {1.0f, 0.41f}, {0.5f, 0.45f}}, 24, bell, -1, false);
  return m.done();
}
MeshRange buildCaliper(Scene &S) {
  Mesh m(S); gUV = 0.2f;
  const Surf paint{hex(0xffffff), 0.3f, MAT_CARPAINT};
  const float ac = -PI / 2 - 0.25f, ha = 0.52f, r0 = 0.64f, r1 = 1.13f, hx = 2.4f; const int N = 6;
  for (int i = 0; i < N; i++) {
    float a0 = ac - ha + 2 * ha * i / N, a1 = ac - ha + 2 * ha * (i + 1) / N, am = (a0 + a1) / 2;
    V3 out = pol(0, 1, am);
    for (float sx : {-1.f, 1.f}) face(S, pol(sx * hx, r0, a0), pol(sx * hx, r1, a0), pol(sx * hx, r1, a1), pol(sx * hx, r0, a1), paint, v3(sx, 0, 0));
    face(S, pol(-hx, r1, a0), pol(hx, r1, a0), pol(hx, r1, a1), pol(-hx, r1, a1), paint, out);
    face(S, pol(-hx, r0, a0), pol(hx, r0, a0), pol(hx, r0, a1), pol(-hx, r0, a1), paint, -out);
  }
  for (float e : {-1.f, 1.f}) { float a = ac + e * ha; face(S, pol(-hx, r0, a), pol(hx, r0, a), pol(hx, r1, a), pol(-hx, r1, a), paint, v3(0, -sinf(a), cosf(a)) * e); }
  return m.done();
}

// ---------------------------------------------------------------- what is known about each model file
// One line per model (found by file name, so the order of the cars does not matter; a model with no line gets the first, which
// measures everything). Lists are ';'-separated pieces of the model's own material and node names, in lower case.
struct CarSpec {
  const char *file;
  const char *shell;                    // materials that are the painted shell: every colour on them is paint or the model's own livery
  const char *paintToo;                 // materials with body-coloured parts among trim: their bright or coloured vertices are paint
  const char *wingNode, *wingMat;       // the factory wing: pieces of these nodes / materials ...
  float wingZ, wingY;                   // ... that lie wholly behind wingZ and above wingY (0, 0: found by shape)
  const char *tipMat;                   // the factory exhaust tips (hidden when others are fitted)
  float tipBox[6];                      // ... or every piece wholly inside x0..x1 (mirrored), y0..y1, z0..z1
  int exits; float exitX, exitY, exitZ, exitR, exitGap;   // where the pipes come out, measured on the model: number of exits (1: at +exitX, 2: at both sides), the tip's centre, its end, its radius; exitGap: room beside it for a second tip (0: none)
  unsigned noSplitter, noSkirts, noWing, noExhaust, noLivery;   // values that are not offered on this car (bit n = value n)
  float wingAt, wingUp;                 // fitted wings: distance of the blade ahead of the tail's end, and extra height (0: measured)
  const char *note;
};
const CarSpec SPEC[] = {
    {"", "", "", "", "", 0, 0, "", {0, 0, 0, 0, 0, 0}, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "unknown model: everything measured"},
    {"rx7fd.glb", "body", "", "wing", "", 0, 0, "exhaust", {0, 0, 0, 0, 0, 0}, 2, 0.49f, 0.32f, -2.08f, 0.062f, 0.07f, 6, 6, 0, 0, 0, 0, 0, "splitter, skirts: the model has its own carbon ones"},
    {"skyline.glb", "paint_material1", "coloured_material1", "", "paint_material1;coloured_material1", -1.84f, 0.975f, "", {0, 0, 0, 0, 0, 0}, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "exhaust: one silencer set at an angle under the bumper, no straight exit to sleeve"},
    {"supra.glb", "01_-_default", "05_-_default", "", "05_-_default;08_-_default", -1.75f, 0.76f, "", {0, 0, 0, 0, 0, 0}, 0, 0, 0, 0, 0, 0, 6, 6, 1u << 2, 0, 0, 0, 0, "race body: own splitter, skirts and diffuser; the tail already is a ducktail; side-exit exhaust"},
    {"lancer.glb", "paint gloss white", "", "", "", 0, 0, "", {0, 0, 0, 0, 0, 0}, 0, 0, 0, 0, 0, 0, 6, 6, 0, 0, 0, 0, 0, "time-attack body: own splitter, skirts and diffuser; the exhaust comes out of the bonnet"},
};
const CarSpec &specFor(const char *file) { for (auto &q : SPEC) if (*q.file && !strcmp(q.file, file)) return q; return SPEC[0]; }
bool inList(const char *list, const std::string &name) {
  if (!list || !*list || name.empty()) return false;
  std::string l = list;
  for (size_t i = 0; i <= l.size();) { size_t e = l.find(';', i); if (e == std::string::npos) e = l.size(); if (e > i && name.find(l.substr(i, e - i)) != std::string::npos) return true; i = e + 1; }
  return false;
}

// ---------------------------------------------------------------- the cars' own bodywork
struct BTri { V3 p[3], n; uint32_t at; int8_t mat; bool lamp, glass; int comp = 0, group = 0; const CarSrcRun *src = nullptr; };   // group: 0 core, 1 factory wing, 2 front bumper, 3 rear bumper
std::vector<BTri> bodyTris(const Scene &S, MeshRange r) {
  std::vector<BTri> T(r.count / 3);
  for (size_t t = 0; t < T.size(); t++) {
    BTri &b = T[t]; b.at = r.first + uint32_t(t) * 3;
    const Vertex *v[3];
    for (int k = 0; k < 3; k++) { v[k] = &S.verts[S.idx[b.at + k]]; b.p[k] = v3(v[k]->p[0], v[k]->p[1], v[k]->p[2]); }
    V3 n = simd_cross(b.p[1] - b.p[0], b.p[2] - b.p[0]); float l = simd_length(n);
    V3 vn = v3(v[0]->n[0], v[0]->n[1], v[0]->n[2]) / 127.f;
    b.n = l > 1e-12f ? n / l : vn;
    if (simd_dot(b.n, vn) < 0) b.n = -b.n;
    b.mat = v[0]->mat; b.lamp = v[0]->emi[3] > 0;
    b.glass = v[0]->mat == MAT_GLASS || (v[0]->mat == MAT_PLAIN && v[0]->col[3] < 16 && std::max(v[0]->col[0], std::max(v[0]->col[1], v[0]->col[2])) < 40 && !b.lamp);
  }
  return T;
}
// heights at which the vertical line through (x, z) meets the given triangles, highest first
std::vector<float> column(const std::vector<BTri> &T, const std::vector<uint32_t> &sub, float x, float z, int group = -1) {
  std::vector<float> ys;
  for (uint32_t ti : sub) {
    const BTri &b = T[ti];
    if (group >= 0 && b.group != group) continue;
    float x0 = b.p[0].x, z0 = b.p[0].z, x1 = b.p[1].x, z1 = b.p[1].z, x2 = b.p[2].x, z2 = b.p[2].z;
    if (x < std::min(x0, std::min(x1, x2)) || x > std::max(x0, std::max(x1, x2)) || z < std::min(z0, std::min(z1, z2)) || z > std::max(z0, std::max(z1, z2))) continue;
    float d = (z1 - z2) * (x0 - x2) + (x2 - x1) * (z0 - z2);
    if (fabsf(d) < 1e-12f) continue;
    float u = ((z1 - z2) * (x - x2) + (x2 - x1) * (z - z2)) / d, v = ((z2 - z0) * (x - x2) + (x0 - x2) * (z - z2)) / d, w = 1 - u - v;
    if (u < -1e-4f || v < -1e-4f || w < -1e-4f) continue;
    ys.push_back(u * b.p[0].y + v * b.p[1].y + w * b.p[2].y);
  }
  std::sort(ys.rbegin(), ys.rend());
  return ys;
}
void smooth(std::vector<float> &v, float empty) {
  size_t n = v.size();
  for (int pass = 0; pass < 2; pass++) for (size_t i = 0; i < n; i++) if (v[i] == empty) { if (i > 0 && v[i - 1] != empty) v[i] = v[i - 1]; else for (size_t j = i + 1; j < n; j++) if (v[j] != empty) { v[i] = v[j]; break; } }
  std::vector<float> o = v;
  for (size_t i = 1; i + 1 < n; i++) v[i] = (o[i - 1] + 2 * o[i] + o[i + 1]) / 4;
}

// The paint. On the shell the commonest colour is the car's own paint: it is stored as pure white, so the instance tint repaints
// the car, and the colour it had goes into the model (every car that is drawn untouched is tinted with it). Whatever else is on
// the shell is the model's own livery: it stays paint, in its own colours, and the shader paints over it when the player wants a
// plain car (Instance.fx3.z). Dark trim that the model files under a paint material is taken out of the paint altogether.
// Returns the share of the paint that is livery.
float whiten(Scene &S, CarModel &M, std::vector<BTri> &T, const CarSpec &sp) {
  auto keyOf = [](const Vertex &v) { return uint32_t(v.col[0] >> 4) << 8 | uint32_t(v.col[1] >> 4) << 4 | uint32_t(v.col[2] >> 4); };
  auto shell = [&](const BTri &b) { return b.src && inList(sp.shell, b.src->material); };
  bool anyShell = false; for (auto &b : T) if (shell(b)) { anyShell = true; break; }
  for (auto &b : T) if (anyShell ? shell(b) : false) for (int k = 0; k < 3; k++) { Vertex &v = S.verts[S.idx[b.at + k]]; if (v.emi[3] == 0 && v.mat != MAT_GLASS) v.mat = MAT_CARPAINT; }
  for (auto &b : T) if (!b.lamp && !b.glass && b.src && inList(sp.paintToo, b.src->material)) for (int k = 0; k < 3; k++) {   // body-coloured parts among the trim
    Vertex &v = S.verts[S.idx[b.at + k]];
    int hi = std::max(v.col[0], std::max(v.col[1], v.col[2])), lo = std::min(v.col[0], std::min(v.col[1], v.col[2]));
    if (v.mat == MAT_PLAIN && v.emi[3] == 0 && (hi - lo > 50 || lo > 140)) v.mat = MAT_CARPAINT;
  }
  for (auto &b : T) b.mat = S.verts[S.idx[b.at]].mat;
  std::unordered_map<uint32_t, float> hist;
  for (auto &b : T) if (b.mat == MAT_CARPAINT && (!anyShell || shell(b))) hist[keyOf(S.verts[S.idx[b.at]])] += simd_length(simd_cross(b.p[1] - b.p[0], b.p[2] - b.p[0]));
  uint32_t best = 0, bestC = 0; float area = 0, areaC = 0;   // the commonest colour, and the commonest that is not black (trim and carbon are often filed under paint)
  for (auto &kv : hist) {
    if (kv.second > area) { area = kv.second; best = kv.first; }
    if (std::max(kv.first >> 8, std::max((kv.first >> 4) & 15, kv.first & 15)) >= 3 && kv.second > areaC) { areaC = kv.second; bestC = kv.first; }
  }
  if (area <= 0) return 0;
  if (areaC > 0.25f * area || anyShell) best = areaC > 0 ? bestC : best;
  double sum[3] = {0, 0, 0}; size_t cnt = 0;
  for (auto &b : T) if (b.mat == MAT_CARPAINT) for (int k = 0; k < 3; k++) { const Vertex &v = S.verts[S.idx[b.at + k]]; if (keyOf(v) == best) { for (int c = 0; c < 3; c++) sum[c] += v.col[c]; cnt++; } }
  if (!cnt) return 0;
  int ref[3]; for (int c = 0; c < 3; c++) ref[c] = int(sum[c] / double(cnt) + 0.5);
  for (int c = 0; c < 3; c++) M.paint[c] = powf(ref[c] / 255.f, 2.2f);
  { float top = std::max(M.paint[0], std::max(M.paint[1], M.paint[2])); if (top > 0.64f) for (float &c : M.paint) c *= 0.64f / top; }   // (no paint reflects everything: pure white burns out under the lamps)
  double all = 0, gfx = 0;
  for (auto &b : T) {
    if (b.mat != MAT_CARPAINT) continue;
    bool sh = !anyShell || shell(b), too = b.src && inList(sp.paintToo, b.src->material);
    float a = simd_length(simd_cross(b.p[1] - b.p[0], b.p[2] - b.p[0])); int g = 0;
    for (int k = 0; k < 3; k++) {
      Vertex &v = S.verts[S.idx[b.at + k]];
      if (v.mat != MAT_CARPAINT) continue;
      if (v.col[0] == 255 && v.col[1] == 255 && v.col[2] == 255) continue;
      int hi = std::max(v.col[0], std::max(v.col[1], v.col[2])), lo = std::min(v.col[0], std::min(v.col[1], v.col[2]));
      if (abs(v.col[0] - ref[0]) <= 26 && abs(v.col[1] - ref[1]) <= 26 && abs(v.col[2] - ref[2]) <= 26) v.col[0] = v.col[1] = v.col[2] = 255;
      else if (sh || ((too || !anyShell) && (hi - lo > 50 || lo > 140))) g++;      // the model's own livery
      else v.mat = MAT_PLAIN;                                                      // trim
    }
    all += a; gfx += a * g / 3.f;
  }
  // lettering and small marks in the model's livery cannot be drawn from vertex colours (they come out as smudges): livery is kept
  // only where it fills whole triangles
  {
    auto isRef = [](const Vertex &v) { return v.col[0] == 255 && v.col[1] == 255 && v.col[2] == 255; };
    std::vector<uint32_t> vs; for (auto &b : T) if (b.mat == MAT_CARPAINT || S.verts[S.idx[b.at + 1]].mat == MAT_CARPAINT || S.verts[S.idx[b.at + 2]].mat == MAT_CARPAINT) for (int k = 0; k < 3; k++) vs.push_back(S.idx[b.at + k]);
    std::unordered_map<uint32_t, char> solid;
    for (size_t i = 0; i + 2 < vs.size(); i += 3) {
      bool g = true; for (int k = 0; k < 3; k++) { const Vertex &v = S.verts[vs[i + k]]; if (v.mat != MAT_CARPAINT || isRef(v)) g = false; }
      for (int k = 0; k < 3; k++) { char &f = solid[vs[i + k]]; f = f || g; }
    }
    for (auto &kv : solid) { Vertex &v = S.verts[kv.first]; if (!kv.second && v.mat == MAT_CARPAINT && !isRef(v) && v.emi[3] == 0) v.col[0] = v.col[1] = v.col[2] = 255; }
  }
  for (auto &b : T) b.mat = S.verts[S.idx[b.at]].mat;
  return all > 0 ? float(gfx / all) : 0;
}

// Which triangles are the factory wing: separate pieces of the model that sit behind the rear axle, above the boot lid, with bodywork under them.
void findWing(const CarModel &M, std::vector<BTri> &T, const CarSpec &sp) {
  // connected pieces (corners welded by position)
  std::unordered_map<uint64_t, uint32_t> at; std::vector<uint32_t> par;
  auto find = [&](uint32_t a) { while (par[a] != a) { par[a] = par[par[a]]; a = par[a]; } return a; };
  auto vid = [&](V3 p) {
    uint64_t k = (uint64_t(uint32_t(int(floorf(p.x * 500)) + 100000)) << 42) ^ (uint64_t(uint32_t(int(floorf(p.y * 500)) + 100000)) << 21) ^ uint64_t(uint32_t(int(floorf(p.z * 500)) + 100000));
    auto it = at.find(k);
    if (it != at.end()) return it->second;
    uint32_t id = uint32_t(par.size()); par.push_back(id); at[k] = id; return id;
  };
  std::vector<uint32_t> tv(T.size());
  for (size_t t = 0; t < T.size(); t++) { uint32_t a = vid(T[t].p[0]), b = vid(T[t].p[1]), c = vid(T[t].p[2]); a = find(a); b = find(b); c = find(c); par[b] = a; par[find(c)] = a; tv[t] = a; }
  struct Comp { V3 lo = v3(1e9f, 1e9f, 1e9f), hi = v3(-1e9f, -1e9f, -1e9f); int n = 0; bool bad = false, cand = false; std::vector<uint32_t> tris; };
  std::unordered_map<uint32_t, int> cid; std::vector<Comp> comps;
  for (size_t t = 0; t < T.size(); t++) {
    uint32_t r = find(tv[t]);
    auto it = cid.find(r);
    int c = it == cid.end() ? (cid[r] = int(comps.size()), comps.emplace_back(), int(comps.size()) - 1) : it->second;
    T[t].comp = c; Comp &C = comps[size_t(c)];
    for (auto &p : T[t].p) { C.lo = simd_min(C.lo, p); C.hi = simd_max(C.hi, p); }
    C.n++; if (T[t].lamp || T[t].glass || T[t].mat == MAT_STICKER) C.bad = true;
    if (C.tris.size() < 4000) C.tris.push_back(uint32_t(t));
  }
  bool named = *sp.wingNode || *sp.wingMat;
  if (named) {   // the model says which pieces are the wing
    std::vector<char> is(comps.size(), 1);
    for (auto &b : T) { bool w = b.src && (!*sp.wingNode || inList(sp.wingNode, b.src->node)) && (!*sp.wingMat || inList(sp.wingMat, b.src->material)) && !b.lamp && !b.glass; if (!w) is[size_t(b.comp)] = 0; }
    for (size_t i = 0; i < comps.size(); i++) comps[i].cand = is[i] && (sp.wingZ == 0 || comps[i].hi.z < sp.wingZ) && (sp.wingY == 0 || comps[i].lo.y > sp.wingY);
  } else
  for (auto &C : comps) C.cand = !C.bad && C.n >= 2 && C.hi.z < M.zR + 0.35f && C.lo.y > 0.72f;
  // the boot lid's height: the top of everything else, sampled across the tail
  std::vector<uint32_t> rear; float zEnd = 1e9f;
  for (size_t t = 0; t < T.size(); t++) {
    if (comps[size_t(T[t].comp)].cand) continue;
    float z0 = std::min(T[t].p[0].z, std::min(T[t].p[1].z, T[t].p[2].z));
    if (z0 < M.zR + 0.2f && std::max(T[t].p[0].y, std::max(T[t].p[1].y, T[t].p[2].y)) > 0.6f) { rear.push_back(uint32_t(t)); zEnd = std::min(zEnd, z0); }
  }
  std::vector<float> tops;
  for (float x : {-0.3f, -0.1f, 0.1f, 0.3f}) for (float dz : {0.2f, 0.32f, 0.44f}) { std::vector<float> ys = column(T, rear, x, zEnd + dz); if (!ys.empty()) tops.push_back(ys[0]); }
  std::sort(tops.begin(), tops.end());
  float deck = tops.empty() ? 1e9f : tops[tops.size() / 2];
  int wingTris = 0;
  for (auto &C : comps) {
    if (!C.cand || named) continue;
    V3 e = C.hi - C.lo;
    bool slim = std::min(e.x, std::min(e.y, e.z)) < 0.16f || (e.x < 0.5f && e.y < 0.5f);   // a blade, an end plate, a stand: never a whole panel
    if (getenv("NS_WINGDBG") && C.n > 50) fprintf(stderr, "  wing? n %d box %.2f %.2f %.2f .. %.2f %.2f %.2f slim %d deck %.2f\n", C.n, C.lo.x, C.lo.y, C.lo.z, C.hi.x, C.hi.y, C.hi.z, slim, deck);
    C.cand = slim && C.hi.y > deck + 0.09f && C.lo.y > deck - 0.12f;
  }
  if (const char *e = getenv("NS_KITCOMP")) {   // "zmin,zmax,ymin,ymax,mintris": the pieces whose centre lies in the box
    float q[5] = {-9, 9, -9, 9, 30}; sscanf(e, "%f,%f,%f,%f,%f", &q[0], &q[1], &q[2], &q[3], &q[4]);
    std::vector<std::string> nm(comps.size());
    for (auto &b : T) if (nm[size_t(b.comp)].empty()) nm[size_t(b.comp)] = b.src ? b.src->node.substr(0, 12) + "|" + b.src->material.substr(std::max(0, int(b.src->material.size()) - 22)) : "?";
    for (size_t i = 0; i < comps.size(); i++) { Comp &C = comps[i]; V3 m = (C.lo + C.hi) * 0.5f; if (C.n < q[4] || m.z < q[0] || m.z > q[1] || m.y < q[2] || m.y > q[3]) continue;
      fprintf(stderr, "  comp %4zu n %6d x %.2f..%.2f y %.2f..%.2f z %.2f..%.2f cand %d bad %d %s\n", i, C.n, C.lo.x, C.hi.x, C.lo.y, C.hi.y, C.lo.z, C.hi.z, C.cand, C.bad, nm[i].c_str()); }
  }
  for (auto &b : T) if (comps[size_t(b.comp)].cand) { b.group = 1; wingTris++; }
  if (getenv("NS_DEBUG")) fprintf(stderr, "garage: %zu body pieces, factory wing %d triangles\n", comps.size(), wingTris);
}

// ---------------------------------------------------------------- parts made to measure
const Surf CARBON{hex(0x101011), 0.25f, MAT_CARBON}, PAINTED{hex(0xffffff), 0.28f, MAT_CARPAINT}, ALLOY{hex(0x3a3d42), 0.38f, MAT_RIM};

MeshRange buildSplitter(Scene &S, const CarModel &M, const CarKit &C, const std::vector<BTri> &T, int style) {
  Mesh m(S); gUV = 1;
  const int NB = 30; const float hw = C.halfW;
  std::vector<float> zf(NB + 1, -1e9f);
  for (auto &b : T) if (b.group != 1) for (auto &p : b.p) {
    if (p.y > C.bumpYF + 0.16f || p.z < M.zF) continue;
    int i = int(floorf((p.x + hw) / (2 * hw) * NB + 0.5f));
    if (i >= 0 && i <= NB) zf[size_t(i)] = std::max(zf[size_t(i)], p.z);
  }
  smooth(zf, -1e9f);
  float prot = style == 0 ? 0.045f : 0.13f, yt = C.bumpYF - 0.004f, yb = yt - (style == 0 ? 0.016f : 0.022f), back = 0.22f;
  auto X = [&](int i) { return -hw + 2 * hw * float(i) / NB; };
  for (int i = 0; i < NB; i++) {
    if (zf[size_t(i)] < -1e8f || zf[size_t(i + 1)] < -1e8f) continue;
    float x0 = X(i), x1 = X(i + 1), z0 = zf[size_t(i)], z1 = zf[size_t(i + 1)];
    if (z0 < M.zF + 0.25f && z1 < M.zF + 0.25f) continue;   // (round the corner, into the wheel arch)
    face(S, v3(x0, yt, z0 - back), v3(x1, yt, z1 - back), v3(x1, yt, z1 + prot), v3(x0, yt, z0 + prot), CARBON, v3(0, 1, 0));
    face(S, v3(x0, yb, z0 - back), v3(x1, yb, z1 - back), v3(x1, yb, z1 + prot), v3(x0, yb, z0 + prot), CARBON, v3(0, -1, 0));
    face(S, v3(x0, yb, z0 + prot), v3(x1, yb, z1 + prot), v3(x1, yt, z1 + prot), v3(x0, yt, z0 + prot), CARBON, v3(0, 0, 1));
  }
  if (style == 1) {   // the race splitter: fences at the ends, and two stays up to the bumper
    for (float sx : {-1.f, 1.f}) {
      int i = sx < 0 ? 2 : NB - 2; float x = X(i), z = zf[size_t(i)];
      if (z < -1e8f) continue;
      for (float e : {-0.006f, 0.006f}) face(S, v3(x + e, yt, z - 0.16f), v3(x + e, yt, z + prot), v3(x + e, yt + 0.05f, z + prot), v3(x + e, yt + 0.13f, z - 0.16f), CARBON, v3(e, 0, 0));
      int j = sx < 0 ? NB / 2 - 5 : NB / 2 + 5; float xs = X(j), zs = zf[size_t(j)];
      V3 a = v3(xs, yt, zs + prot - 0.025f), b = v3(xs, yt + 0.17f, zs - 0.005f);
      for (float e : {-0.006f, 0.006f}) { face(S, a + v3(e, 0, -0.006f), a + v3(e, 0, 0.006f), b + v3(e, 0, 0.006f), b + v3(e, 0, -0.006f), ALLOY, v3(e, 0, 0)); face(S, a + v3(-0.006f, 0, e), a + v3(0.006f, 0, e), b + v3(0.006f, 0, e), b + v3(-0.006f, 0, e), ALLOY, v3(0, 0, e)); }
    }
  }
  return m.done();
}
MeshRange buildSkirts(Scene &S, const CarModel &M, const CarKit &C, const std::vector<BTri> &T, int style) {
  Mesh m(S); gUV = 1;
  const int NB = 14; float zA = M.zR + M.wheelR + 0.13f, zB = M.zF - M.wheelR - 0.13f;
  std::vector<float> xs(NB + 1, -1e9f), ys(NB + 1, 1e9f);
  for (auto &b : T) for (auto &p : b.p) {
    if (p.y > 0.42f || p.z < zA - 0.05f || p.z > zB + 0.05f) continue;
    int i = int(floorf((p.z - zA) / (zB - zA) * NB + 0.5f));
    if (i >= 0 && i <= NB) xs[size_t(i)] = std::max(xs[size_t(i)], fabsf(p.x));
  }
  for (auto &b : T) for (auto &p : b.p) {
    if (p.y > 0.42f || p.z < zA - 0.05f || p.z > zB + 0.05f) continue;
    int i = int(floorf((p.z - zA) / (zB - zA) * NB + 0.5f));
    if (i >= 0 && i <= NB && fabsf(p.x) > xs[size_t(i)] - 0.10f) ys[size_t(i)] = std::min(ys[size_t(i)], p.y);
  }
  smooth(xs, -1e9f); smooth(ys, 1e9f);
  const Surf &s = style == 0 ? PAINTED : CARBON;
  float out = style == 0 ? 0.03f : 0.055f, down = style == 0 ? 0.015f : 0.035f;
  for (float sx : {-1.f, 1.f}) {
    auto sec = [&](int i, int k) {
      float x = xs[size_t(i)], y = ys[size_t(i)], z = zA + (zB - zA) * float(i) / NB, kick = style == 1 && i <= 1 ? 0.07f * (2 - i) / 2.f : 0;
      const float px[4] = {x - 0.012f, x + out, x + out, x - 0.05f}, py[4] = {y + 0.085f + kick, y + 0.03f + kick * 0.5f, y - down, y - down};
      return v3(sx * px[k], py[k], z);
    };
    for (int i = 0; i < NB; i++) {
      if (xs[size_t(i)] < -1e8f || xs[size_t(i + 1)] < -1e8f) continue;
      face(S, sec(i, 0), sec(i + 1, 0), sec(i + 1, 1), sec(i, 1), s, v3(sx, 1, 0));
      face(S, sec(i, 1), sec(i + 1, 1), sec(i + 1, 2), sec(i, 2), s, v3(sx, 0, 0));
      face(S, sec(i, 2), sec(i + 1, 2), sec(i + 1, 3), sec(i, 3), s, v3(0, -1, 0));
    }
    for (int i : {0, NB}) if (xs[size_t(i)] > -1e8f) face(S, sec(i, 0), sec(i, 1), sec(i, 2), sec(i, 3), s, v3(0, 0, i ? 1.f : -1.f));
  }
  return m.done();
}
// tube along z from z0 (the open, rear end) forward to z1
void tubeZ(Scene &S, V3 c, float r, float z0, float z1, const Surf &tip, const Surf &mid, const Surf &root) {
  const int N = 18; const Surf inner{hex(0x050505), 0.8f};
  for (int i = 0; i < N; i++) {
    float a0 = 2 * PI * i / N, a1 = 2 * PI * (i + 1) / N;
    auto P = [&](float a, float rr, float z) { return v3(c.x + cosf(a) * rr, c.y + sinf(a) * rr, z); };
    V3 n0 = v3(cosf(a0), sinf(a0), 0), n1 = v3(cosf(a1), sinf(a1), 0);
    float zs[4] = {z0, z0 + (z1 - z0) * 0.3f, z0 + (z1 - z0) * 0.62f, z1}; const Surf *ss[3] = {&tip, &mid, &root};
    for (int b = 0; b < 3; b++) {
      uint32_t i0 = vtx(S, P(a0, r, zs[b]), n0, *ss[b]), i1 = vtx(S, P(a1, r, zs[b]), n1, *ss[b]), i2 = vtx(S, P(a1, r, zs[b + 1]), n1, *ss[b]), i3 = vtx(S, P(a0, r, zs[b + 1]), n0, *ss[b]);
      S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
    }
    face(S, P(a0, r, z0), P(a1, r, z0), P(a1, r * 0.87f, z0), P(a0, r * 0.87f, z0), tip, v3(0, 0, -1));                       // the rolled lip
    face(S, P(a0, r * 0.87f, z0), P(a1, r * 0.87f, z0), P(a1, r * 0.87f, z0 + 0.09f), P(a0, r * 0.87f, z0 + 0.09f), inner, -(n0 + n1));   // sooty bore
    face3(S, P(a0, r * 0.87f, z0 + 0.09f), P(a1, r * 0.87f, z0 + 0.09f), v3(c.x, c.y, z0 + 0.09f), inner, v3(0, 0, -1));
  }
}
// Tips go where the model's own pipes come out (CarSpec: measured on each model), in place of the factory tips. A car whose
// exits are not known gets none: a tip hung under the bumper where no pipe is looks wrong.
MeshRange buildExhaust(Scene &S, const CarSpec &sp, int style) {
  Mesh m(S); gUV = 1;
  if (sp.exits <= 0) return m.done();
  const Surf steel{hex(0xc2c6cc), 0.16f, MAT_RIM}, tiA{hex(0x2f55c8), 0.2f, MAT_RIM}, tiB{hex(0x7a48a8), 0.22f, MAT_RIM}, tiC{hex(0xb89a58), 0.25f, MAT_RIM};
  bool twin = style == 1 || style == 3, ti = style >= 2;
  if (twin && sp.exitGap <= 0) return m.done();
  for (int e = 0; e < sp.exits; e++) {
    float sx = e ? -1.f : 1.f, r = twin ? sp.exitR * 0.78f : sp.exitR * 1.12f;
    for (int k = 0; k < (twin ? 2 : 1); k++) {
      float x = sx * (sp.exitX + (twin ? (k ? 1.f : -1.f) * (r + 0.006f) : 0));
      tubeZ(S, v3(x, sp.exitY, 0), r, sp.exitZ - 0.035f, sp.exitZ + 0.24f, ti ? tiA : steel, ti ? tiB : steel, ti ? tiC : steel);
    }
  }
  return m.done();
}
MeshRange buildWing(Scene &S, const CarModel &M, const CarKit &C, const std::vector<BTri> &T, int style, const CarSpec &sp) {
  Mesh m(S); gUV = 1;
  std::vector<uint32_t> rear;
  for (size_t t = 0; t < T.size(); t++) if (T[t].group != 1 && !T[t].glass && std::min(T[t].p[0].z, std::min(T[t].p[1].z, T[t].p[2].z)) < M.zR + 0.2f && std::max(T[t].p[0].y, std::max(T[t].p[1].y, T[t].p[2].y)) > 0.55f) rear.push_back(uint32_t(t));
  auto deck = [&](float x, float z) { std::vector<float> ys = column(T, rear, x, z); return ys.empty() ? -1.f : ys[0]; };
  float hw = C.halfW, zEnd = C.rearZ, dRef = -1;
  for (float dz = 0.30f; dz < 0.8f && dRef < 0.6f; dz += 0.06f) dRef = deck(0.12f, zEnd + dz);   // the boot lid's height near its trailing edge
  if (dRef < 0.6f) return m.done();
  if (style == 0) {
    // ducktail: a lip that grows out of the boot lid's trailing edge, following its outline
    const int NB = 20; std::vector<float> zr(NB + 1, 1e9f);
    for (uint32_t ti : rear) for (auto &p : T[ti].p) {
      if (p.y < dRef - 0.16f) continue;
      int i = int(floorf((p.x + 0.84f * hw) / (1.68f * hw) * NB + 0.5f));
      if (i >= 0 && i <= NB) zr[size_t(i)] = std::min(zr[size_t(i)], p.z);
    }
    smooth(zr, 1e9f);
    std::vector<V3> A(NB + 1), B(NB + 1), Cc(NB + 1); std::vector<char> ok(NB + 1, 0);
    for (int i = 0; i <= NB; i++) {
      float x = -0.84f * hw + 1.68f * hw * float(i) / NB, z = zr[size_t(i)];
      if (z > 1e8f) continue;
      float y1 = deck(x, z + 0.27f), y0 = deck(x, z + 0.05f);
      if (y1 < dRef - 0.2f || y0 < dRef - 0.25f) continue;
      float tp = 1 - 0.65f * powf(fabsf(x) / (0.84f * hw), 3.f);
      A[size_t(i)] = v3(x, y1 + 0.003f, z + 0.27f); B[size_t(i)] = v3(x, y0 + 0.03f + 0.10f * tp, z - 0.035f); Cc[size_t(i)] = v3(x, y0 - 0.02f, z + 0.015f); ok[size_t(i)] = 1;
    }
    for (int i = 0; i < NB; i++) {
      if (!ok[size_t(i)] || !ok[size_t(i + 1)]) continue;
      face(S, A[size_t(i)], A[size_t(i + 1)], B[size_t(i + 1)], B[size_t(i)], PAINTED, v3(0, 1, -0.3f));
      face(S, B[size_t(i)], B[size_t(i + 1)], Cc[size_t(i + 1)], Cc[size_t(i)], PAINTED, v3(0, -0.2f, -1));
      if (i == 0 || !ok[size_t(i - 1)]) face3(S, A[size_t(i)], B[size_t(i)], Cc[size_t(i)], PAINTED, v3(-1, 0, 0));
      if (i == NB - 1 || !ok[size_t(i + 2)]) face3(S, A[size_t(i + 1)], B[size_t(i + 1)], Cc[size_t(i + 1)], PAINTED, v3(1, 0, 0));
    }
    return m.done();
  }
  // GT wing: an aerofoil on two alloy stands, with end plates. Everything is a closed solid, so no edge shows through.
  bool high = style == 2;
  float zw = zEnd + (sp.wingAt > 0 ? sp.wingAt : 0.26f), H = dRef + (high ? 0.40f : 0.27f) + sp.wingUp, span = std::min((high ? 0.98f : 0.90f) * 2 * hw, 2 * hw - 0.04f), ch = high ? 0.30f : 0.26f;
  // a plate of constant thickness in the y-z plane (the outline runs round once), between x0 and x1
  auto slab = [&](const std::vector<simd_float2> &o, float x0, float x1, const Surf &sf) {
    size_t n = o.size(); V3 mid = v3(0, 0, 0); for (auto &q : o) mid += v3(0, q.y, q.x) / float(n);
    for (size_t k = 0; k < n; k++) { V3 a = v3(x0, o[k].y, o[k].x), b = v3(x0, o[(k + 1) % n].y, o[(k + 1) % n].x), dx = v3(x1 - x0, 0, 0); face(S, a, a + dx, b + dx, b, sf, (a + b) * 0.5f - v3(x0, mid.y, mid.z)); }
    for (size_t k = 1; k + 1 < n; k++) { face3(S, v3(x0, o[0].y, o[0].x), v3(x0, o[k].y, o[k].x), v3(x0, o[k + 1].y, o[k + 1].x), sf, v3(x0 - x1, 0, 0)); face3(S, v3(x1, o[0].y, o[0].x), v3(x1, o[k].y, o[k].x), v3(x1, o[k + 1].y, o[k + 1].x), sf, v3(x1 - x0, 0, 0)); }
  };
  // the blade: a cambered section, nose forward, tail kicked up
  const float az[10] = {0.50f, 0.42f, 0.22f, -0.05f, -0.32f, -0.50f, -0.50f, -0.30f, 0.0f, 0.34f}, ay[10] = {0.02f, 0.075f, 0.105f, 0.115f, 0.15f, 0.215f, 0.19f, 0.07f, 0.0f, -0.01f};
  std::vector<simd_float2> sec; for (int k = 0; k < 10; k++) sec.push_back(simd_make_float2(zw + az[k] * ch, H + ay[k] * ch));
  slab(sec, -span / 2, span / 2, CARBON);
  for (float sx : {-1.f, 1.f}) {
    float xe = sx * span / 2;
    slab(std::vector<simd_float2>{simd_make_float2(zw + 0.56f * ch, H - 0.045f), simd_make_float2(zw + 0.60f * ch, H + 0.06f), simd_make_float2(zw - 0.60f * ch, H + 0.115f), simd_make_float2(zw - 0.60f * ch, H - 0.03f)}, xe - 0.004f, xe + 0.004f, CARBON);
    // a stand: on the boot lid where there is paint under it, a little inboard of the end plates
    float xs = sx * 0.40f * hw, yb = -1;
    for (float k : {0.40f, 0.33f, 0.48f, 0.26f}) { float y = deck(sx * k * hw, zw + 0.02f); if (y > dRef - 0.12f && y < H - 0.08f) { xs = sx * k * hw; yb = y; break; } }
    if (yb < 0) yb = dRef;
    float yf = std::max(deck(xs, zw + 0.11f), yb), yr = std::max(deck(xs, zw - 0.07f), yb - 0.06f);
    slab(std::vector<simd_float2>{simd_make_float2(zw + 0.12f, yf - 0.012f), simd_make_float2(zw + 0.05f, H + 0.004f), simd_make_float2(zw - 0.07f, H + 0.012f), simd_make_float2(zw - 0.08f, yr - 0.012f)}, xs - 0.006f, xs + 0.006f, ALLOY);
  }
  return m.done();
}

// ---------------------------------------------------------------- liveries: decals wrapped onto the paint
struct PV { V3 p, n; };
void clip(std::vector<PV> &poly, int axis, float bound, bool keepGreater) {
  std::vector<PV> out;
  auto val = [&](const PV &q) { float v = axis == 0 ? q.p.x : axis == 1 ? q.p.y : q.p.z; return keepGreater ? v - bound : bound - v; };
  for (size_t i = 0; i < poly.size(); i++) {
    const PV &a = poly[i], &b = poly[(i + 1) % poly.size()];
    float da = val(a), db = val(b);
    if (da >= 0) out.push_back(a);
    if ((da >= 0) != (db >= 0)) { float t = da / (da - db); out.push_back({a.p + (b.p - a.p) * t, simd_normalize(a.n + (b.n - a.n) * t)}); }
  }
  poly.swap(out);
}
// dir: 0 the +x side, 1 the -x side, 2 from above. The rectangle is (z, y) on the sides and (x, z) from above. Only paint takes a decal.
void decal(Scene &S, const std::vector<BTri> &T, int dir, float u0, float u1, float v0, float v1, const Surf &s, const UVRect *r, bool flipU, float off = 0.006f) {
  int ua = dir == 2 ? 0 : 2, va = dir == 2 ? 2 : 1;
  V3 d = dir == 0 ? v3(1, 0, 0) : dir == 1 ? v3(-1, 0, 0) : v3(0, 1, 0);
  for (auto &b : T) {
    if (b.mat != MAT_CARPAINT || b.group != 0 || simd_dot(b.n, d) < 0.3f) continue;
    auto U = [&](V3 p) { return ua == 0 ? p.x : p.z; }; auto Vv = [&](V3 p) { return va == 1 ? p.y : p.z; };
    float lo = std::min(U(b.p[0]), std::min(U(b.p[1]), U(b.p[2]))), hi = std::max(U(b.p[0]), std::max(U(b.p[1]), U(b.p[2])));
    if (hi < u0 || lo > u1) continue;
    lo = std::min(Vv(b.p[0]), std::min(Vv(b.p[1]), Vv(b.p[2]))); hi = std::max(Vv(b.p[0]), std::max(Vv(b.p[1]), Vv(b.p[2])));
    if (hi < v0 || lo > v1) continue;
    std::vector<PV> poly = {{b.p[0], b.n}, {b.p[1], b.n}, {b.p[2], b.n}};
    clip(poly, ua, u0, true); clip(poly, ua, u1, false); clip(poly, va, v0, true); clip(poly, va, v1, false);
    if (poly.size() < 3) continue;
    std::vector<uint32_t> ix;
    for (auto &q : poly) {
      float fu = (U(q.p) - u0) / (u1 - u0), fv = (Vv(q.p) - v0) / (v1 - v0);
      if (flipU) fu = 1 - fu;
      float tu = r ? r->u0 + (r->u1 - r->u0) * fu : q.p.z + 0.01f, tv = r ? r->v1 + (r->v0 - r->v1) * fv : q.p.x + 0.01f;
      ix.push_back(addVert(S, q.p + q.n * off, q.n, s, tu, tv));
    }
    for (size_t k = 1; k + 1 < ix.size(); k++) S.idx.insert(S.idx.end(), {ix[0], ix[k], ix[k + 1]});
  }
}
MeshRange buildLivery(Scene &S, const CarModel &M, const CarKit &C, const std::vector<BTri> &T, int which) {
  Mesh m(S);
  const Surf sticker{hex(0xffffff), 0.4f, MAT_STICKER}, stripe{hex(0xffffff), 0.3f, MAT_CARPAINT};
  float zA = M.zR + M.wheelR + 0.10f, zB = M.zF - M.wheelR - 0.10f, span = zB - zA, zc = (zA + zB) / 2;
  auto side = [&](float z, float y, float w, const UVRect &r, float off) {   // a picture on both flanks, centred at (z, y), w wide
    float h = w / std::max(0.2f, r.aspect);
    decal(S, T, 0, z - w / 2, z + w / 2, y - h / 2, y + h / 2, sticker, &r, true, off);
    decal(S, T, 1, z - w / 2, z + w / 2, y - h / 2, y + h / 2, sticker, &r, false, off);
  };
  auto have = [&](const std::vector<UVRect> &v, size_t n) { return v.size() > n; };
  if (which == 0) {   // twin stripes over the bonnet, roof and boot
    for (float sx : {-1.f, 1.f}) decal(S, T, 2, sx > 0 ? 0.07f : -0.31f, sx > 0 ? 0.31f : -0.07f, C.rearZ - 0.1f, C.frontZ + 0.1f, stripe, nullptr, false, 0.004f);
  } else if (which == 1 && have(S.sideGfx, 0) && have(S.numbers, 0)) {
    side(zc, 0.58f, std::min(span * 0.98f, 0.44f * S.sideGfx[0].aspect), S.sideGfx[0], 0.005f);
    side(zc + span * 0.12f, 0.62f, 0.42f, S.numbers[0], 0.009f);
  } else if (which == 2 && have(S.sideGfx, 1) && have(S.stickers, 2)) {
    side(zc, 0.47f, std::min(span * 0.98f, 0.34f * S.sideGfx[1].aspect), S.sideGfx[1], 0.005f);
    for (int k = 0; k < 3; k++) side(zB - 0.22f - 0.02f * k, 0.80f - 0.085f * k, 0.36f, S.stickers[size_t(k)], 0.008f);
  } else if (which == 3 && have(S.sideGfx, 2) && have(S.numbers, 2)) {
    side(zc, 0.42f, std::min(span * 0.98f, 0.26f * S.sideGfx[2].aspect), S.sideGfx[2], 0.005f);
    side(zc + span * 0.05f, 0.66f, 0.46f, S.numbers[1], 0.009f);
    float zh = M.zF + 0.05f; decal(S, T, 2, -0.26f, 0.26f, zh - 0.26f, zh + 0.26f, sticker, &S.numbers[2], true, 0.006f);
  } else if (which == 4 && have(S.stickers, 9)) {
    for (int k = 0; k < 10; k++) { int col = k / 5, row = k % 5; side(zc + span * 0.22f - col * 0.52f, 0.80f - 0.095f * row, 0.42f, S.stickers[size_t(k)], 0.007f); }
  }
  return m.done();
}

// ---------------------------------------------------------------- one car: its body sorted into pieces, everything measured, every part built
void buildCar(Scene &S, int c) {
  CarModel &M = S.cars[size_t(c)]; CarKit &C = K.car[size_t(c)];
  const CarSpec &sp = specFor(carSourceFile(c));
  const bool dbg = getenv("NS_DEBUG") != nullptr;
  std::vector<BTri> T = bodyTris(S, M.body);
  if (T.empty()) return;
  for (auto &r : carSourceRuns(c)) for (uint32_t t = (r.first - M.body.first) / 3, e = t + r.count / 3; t < e && t < T.size(); t++) T[t].src = &r;
  if (getenv("NS_KITDBG")) {
    fprintf(stderr, "kit: car %d %s\n", c, carSourceFile(c));
    struct St { float n = 0, lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f}; double col[3] = {0, 0, 0}; int mats[32] = {0}; bool tex = false; };
    std::map<std::string, St> st;
    for (auto &r : carSourceRuns(c)) { St &q = st[r.node.substr(0, 14) + " | " + r.material]; q.tex = r.tex;
      for (uint32_t i = r.first; i < r.first + r.count; i++) { const Vertex &v = S.verts[S.idx[i]]; q.n++; for (int k = 0; k < 3; k++) { q.lo[k] = std::min(q.lo[k], v.p[k]); q.hi[k] = std::max(q.hi[k], v.p[k]); q.col[k] += v.col[k]; } q.mats[v.mat & 31]++; } }
    for (auto &kv : st) { const St &q = kv.second; if (q.n < 300) continue; int bm = 0; for (int k = 0; k < 32; k++) if (q.mats[k] > q.mats[bm]) bm = k;
      fprintf(stderr, "  %-60s %6.0f tris x %.2f..%.2f y %.2f..%.2f z %.2f..%.2f col %3.0f %3.0f %3.0f mat %d%s\n", kv.first.c_str(), q.n / 3, q.lo[0], q.hi[0], q.lo[1], q.hi[1], q.lo[2], q.hi[2], q.col[0] / q.n, q.col[1] / q.n, q.col[2] / q.n, bm, q.tex ? " tex" : ""); }
  }
  float gfx = whiten(S, M, T, sp);
  C.graphics = gfx > 0.03f;
  findWing(M, T, sp);
  // the factory exhaust tips
  for (auto &b : T) {
    if (b.group != 0 || !b.src) continue;
    if (*sp.tipMat && inList(sp.tipMat, b.src->material)) b.group = 4;
  }
  C.frontZ = -1e9f; C.rearZ = 1e9f; C.halfW = 0; C.bumpYF = 1e9f; C.bumpYR = 1e9f; C.ground = 1e9f;
  for (auto &b : T) if (b.group != 1) for (auto &p : b.p) { C.frontZ = std::max(C.frontZ, p.z); C.rearZ = std::min(C.rearZ, p.z); C.ground = std::min(C.ground, p.y); if (p.y > 0.3f && p.y < 0.9f) C.halfW = std::max(C.halfW, fabsf(p.x)); }
  for (auto &b : T) if (b.group != 1) for (auto &p : b.p) { if (p.z > C.frontZ - 0.3f) C.bumpYF = std::min(C.bumpYF, p.y); if (p.z < C.rearZ + 0.3f) C.bumpYR = std::min(C.bumpYR, p.y); }
  if (C.halfW < 0.5f) C.halfW = M.W / 2;
  for (auto &b : T) {
    if (b.group != 0) continue;
    float z0 = std::min(b.p[0].z, std::min(b.p[1].z, b.p[2].z)), z1 = std::max(b.p[0].z, std::max(b.p[1].z, b.p[2].z)), y1 = std::max(b.p[0].y, std::max(b.p[1].y, b.p[2].y));
    if (y1 < 0.5f && z0 > M.zF + M.wheelR + 0.10f) b.group = 2; else if (y1 < 0.5f && z1 < M.zR - M.wheelR - 0.10f) b.group = 3;
  }
  // the body again, in pieces
  MeshRange *out[5] = {&C.core, &C.wing, &C.bumpF, &C.bumpR, &C.tips};
  for (int g = 0; g < 5; g++) {
    out[g]->first = uint32_t(S.idx.size());
    for (auto &b : T) if (b.group == g) for (int k = 0; k < 3; k++) { uint32_t ix = S.idx[b.at + k]; S.idx.push_back(ix); }
    out[g]->count = uint32_t(S.idx.size()) - out[g]->first;
    if (out[g]->count) S.rtExtra.push_back(*out[g]);
  }
  C.split = C.core.count > 0;
  for (int s = 0; s < 2; s++) { C.splitter[s] = buildSplitter(S, M, C, T, s); C.skirt[s] = buildSkirts(S, M, C, T, s); }
  for (int s = 0; s < 3; s++) { C.wingPart[s] = buildWing(S, M, C, T, s, sp); if (C.wingPart[s].count) S.rtExtra.push_back(C.wingPart[s]); }
  for (int s = 0; s < 4; s++) C.exhaust[s] = buildExhaust(S, sp, s);
  for (int s = 0; s < 5; s++) C.livery[s] = buildLivery(S, M, C, T, s);
  // the wheel arches: the room over the standard tyre, and how far the arch's lip stands outside the tyre's outer face
  for (int ax = 0; ax < 2; ax++) {
    float z = ax ? M.zR : M.zF, R = M.wheelR, w = std::min(0.27f, std::max(0.2f, M.tireW) * 0.86f), face = M.track + w / 2, top = 1e9f, lip = 0;
    for (auto &b : T) for (auto &p : b.p) {
      if (fabsf(p.z - z) > 0.10f) continue;
      float x = fabsf(p.x);
      if (x > M.track - w / 2 && x < face + 0.02f && p.y > R * 1.3f && p.y < 2 * R + 0.4f) top = std::min(top, p.y);
      if (p.y > R * 1.5f && p.y < 2 * R + 0.25f) lip = std::max(lip, x);
    }
    C.archGap[ax] = top > 1e8f ? 0.3f : top - 2 * R; C.lipOut[ax] = lip - face;
  }
  if (dbg) fprintf(stderr, "garage: car %d arches: gap %.3f %.3f, lip outside tyre %.3f %.3f (wheel r %.3f w %.3f track %.3f)\n", c, C.archGap[0], C.archGap[1], C.lipOut[0], C.lipOut[1], M.wheelR, M.tireW, M.track);
  // what can be chosen on this car
  {
    static const float RIDE_[] = {0, 0.015f, 0.030f, 0.045f, 0.060f}, TRACK_[] = {0, 0.010f, 0.020f, 0.035f};   // (the same steps as garage.cpp's RIDE and TRACKW)
    float lip = std::min(C.lipOut[0], C.lipOut[1]);
    for (int v = 1; v < 5; v++) if (RIDE_[v] > C.ground - 0.045f) C.allow[T_RIDE] &= ~(1u << v);          // the lowest bodywork keeps 45 mm off the road
    for (int v = 1; v < 4; v++) if (TRACK_[v] > lip - 0.004f) C.allow[T_TRACK] &= ~(1u << v);             // spacers only as far as the arch's lip
  }
  if (!C.wing.count) C.allow[T_WING] &= ~1u;                    // no factory wing: "none" is the standard car
  if (!C.graphics) C.allow[T_LIVERY] &= ~1u;                    // no livery of its own: "factory" (value 0) is the plain car (the list starts at -1)
  C.allow[T_SPLITTER] &= ~sp.noSplitter; C.allow[T_SKIRTS] &= ~sp.noSkirts; C.allow[T_WING] &= ~sp.noWing; C.allow[T_EXHAUST] &= ~sp.noExhaust; C.allow[T_LIVERY] &= ~(sp.noLivery << 1);
  for (int s = 0; s < 2; s++) { if (!C.splitter[s].count) C.allow[T_SPLITTER] &= ~(2u << s); if (!C.skirt[s].count) C.allow[T_SKIRTS] &= ~(2u << s); }
  for (int s = 0; s < 3; s++) if (!C.wingPart[s].count) C.allow[T_WING] &= ~(4u << s);
  for (int s = 0; s < 4; s++) if (!C.exhaust[s].count) C.allow[T_EXHAUST] &= ~(2u << s);
  for (int s = 0; s < 5; s++) if (!C.livery[s].count) C.allow[T_LIVERY] &= ~(4u << s);
  if (dbg) fprintf(stderr, "garage: car %d %s paint %.2f %.2f %.2f (own livery %.0f%%), front %.2f rear %.2f half width %.2f ground %.2f, pieces core %u wing %u bumpers %u + %u tips %u tris\n", c, carSourceFile(c), M.paint[0], M.paint[1], M.paint[2], gfx * 100,
                   C.frontZ, C.rearZ, C.halfW, C.ground, C.core.count / 3, C.wing.count / 3, C.bumpF.count / 3, C.bumpR.count / 3, C.tips.count / 3);
}

// ---------------------------------------------------------------- the garage room
MeshRange buildRoom(Scene &S) {
  Mesh m(S); gUV = 1;
  const float hw = ROOM_W / 2, hd = ROOM_D / 2, H = ROOM_H;
  const Surf floorS{hex(0x30333a), 0.11f}, wall{hex(0xffffff), 0.6f}, ceilS{hex(0x1b1c1f), 0.85f}, lamp{hex(0xf2f5ff), 0.4f, MAT_PLAIN, hex(0xe6f0ff), 6.5f}, strip{hex(0xd8e8ff), 0.4f, MAT_PLAIN, hex(0xbfe0ff), 2.6f};
  const Surf dark{hex(0x121316), 0.45f}, line{hex(0xaab0b8), 0.35f}, chest{hex(0x1c2e48), 0.35f}, steel{hex(0x9a9da2), 0.3f, MAT_METAL}, rubber{hex(0x101011), 0.8f};
  quad(S, v3(-hw, 0, hd), v3(hw, 0, hd), v3(hw, 0, -hd), v3(-hw, 0, -hd), v3(0, 1, 0), floorS);
  quad(S, v3(-hw, H, -hd), v3(hw, H, -hd), v3(hw, H, hd), v3(-hw, H, hd), v3(0, -1, 0), ceilS);
  quad(S, v3(-hw, 0, -hd), v3(hw, 0, -hd), v3(hw, H, -hd), v3(-hw, H, -hd), v3(0, 0, 1), wall);
  quad(S, v3(hw, 0, hd), v3(-hw, 0, hd), v3(-hw, H, hd), v3(hw, H, hd), v3(0, 0, -1), wall);
  quad(S, v3(-hw, 0, hd), v3(-hw, 0, -hd), v3(-hw, H, -hd), v3(-hw, H, hd), v3(1, 0, 0), wall);
  quad(S, v3(hw, 0, -hd), v3(hw, 0, hd), v3(hw, H, hd), v3(hw, H, -hd), v3(-1, 0, 0), wall);
  // a dark plinth round the walls, light boxes in the ceiling, a line of light along the back wall
  box(S, v3(0, 0.2f, -hd + 0.03f), ROOM_W, 0.4f, 0.06f, 0, dark); box(S, v3(0, 0.2f, hd - 0.03f), ROOM_W, 0.4f, 0.06f, 0, dark);
  box(S, v3(-hw + 0.03f, 0.2f, 0), 0.06f, 0.4f, ROOM_D, 0, dark); box(S, v3(hw - 0.03f, 0.2f, 0), 0.06f, 0.4f, ROOM_D, 0, dark);
  for (float x : {-8.f, 0.f, 8.f}) for (float z : {-3.4f, 3.4f}) {
    box(S, v3(x, H - 0.09f, z), 5.4f, 0.16f, 1.3f, 0, dark, 0, true);
    quad(S, v3(x - 2.6f, H - 0.172f, z - 0.55f), v3(x + 2.6f, H - 0.172f, z - 0.55f), v3(x + 2.6f, H - 0.172f, z + 0.55f), v3(x - 2.6f, H - 0.172f, z + 0.55f), v3(0, -1, 0), lamp);
  }
  box(S, v3(0, 3.1f, -hd + 0.035f), ROOM_W - 3, 0.045f, 0.03f, 0, strip);
  box(S, v3(0, 1.25f, -hd + 0.035f), ROOM_W - 3, 0.02f, 0.02f, 0, line);
  // painted on the floor: a ring round the middle, and bays
  for (int i = 0; i < 64; i++) {
    float a0 = 2 * PI * i / 64, a1 = 2 * PI * (i + 1) / 64, r0 = 3.25f, r1 = 3.33f;
    quad(S, v3(cosf(a0) * r0, 0.004f, sinf(a0) * r0), v3(cosf(a1) * r0, 0.004f, sinf(a1) * r0), v3(cosf(a1) * r1, 0.004f, sinf(a1) * r1), v3(cosf(a0) * r1, 0.004f, sinf(a0) * r1), v3(0, 1, 0), line);
  }
  // against the back wall: tool chests with steel tops, a bench, a rack of tyres
  for (float x : {-11.2f, -9.4f, 9.6f}) { box(S, v3(x, 0.5f, -hd + 0.42f), 1.6f, 1.0f, 0.62f, 0, chest); box(S, v3(x, 1.02f, -hd + 0.42f), 1.66f, 0.04f, 0.66f, 0, steel); for (int d = 0; d < 4; d++) box(S, v3(x, 0.2f + d * 0.22f, -hd + 0.74f), 1.2f, 0.02f, 0.02f, 0, steel); }
  box(S, v3(11.4f, 0.88f, -hd + 0.45f), 1.9f, 0.06f, 0.75f, 0, steel); for (float lx : {-0.85f, 0.85f}) box(S, v3(11.4f + lx, 0.43f, -hd + 0.45f), 0.06f, 0.86f, 0.7f, 0, dark);
  for (int k = 0; k < 4; k++) for (int j = 0; j < 2; j++) cylX(S, v3(-6.6f + k * 0.32f, 0.34f + j * 0.72f, -hd + 0.42f), 0.33f, 0.24f, 20, rubber, rubber);
  for (int j = 0; j < 2; j++) box(S, v3(-6.12f, 0.01f + j * 0.72f, -hd + 0.42f), 1.5f, 0.03f, 0.7f, 0, steel);
  return m.done();
}
}  // namespace

const GarageKit &garageKit() { return K; }

void buildGarageKit(Scene &S) {
  // wheels
  for (int d = 0; d < 7; d++) { K.rim[d] = buildRim(S, d, K.rimFace[d]); S.rtExtra.push_back(K.rim[d]); }
  for (int k = 0; k < 5; k++) { K.tyre[k] = buildTyre(S, TYRE_K[k]); S.rtExtra.push_back(K.tyre[k]); }
  K.disc = buildDisc(S); K.caliper = buildCaliper(S);
  // the cars
  K.car.assign(S.cars.size(), CarKit());
  for (size_t c = 0; c < S.cars.size(); c++) buildCar(S, int(c));
  // the room: under the town, below a spot with no street lamps over it (its own lamps then have the light grid's cells to themselves)
  K.room = buildRoom(S); S.rtExtra.push_back(K.room);
  {
    float bestN = 1e9f; V3 at = v3((S.x0 + S.x1) / 2, -70, (S.z0 + S.z1) / 2);
    for (float x = S.x0 + 80; x < S.x1 - 80; x += 40) for (float z = S.z0 + 80; z < S.z1 - 80; z += 40) {
      float n = 0;
      for (auto &l : S.lights) if (fabsf(l.posRadius.x - x) < 34 + l.posRadius.w && fabsf(l.posRadius.z - z) < 34 + l.posRadius.w) n++;
      n += hypotf(x - at.x, z - at.z) * 1e-4f;
      if (n < bestN) { bestN = n; K.roomPos = v3(x, -70, z); }
    }
    for (float x : {-8.f, 0.f, 8.f}) for (float z : {-3.4f, 3.4f}) addLight(S, K.roomPos + v3(x, ROOM_H - 0.55f, z), 15.f, hex(0xe6f0ff), 80.f, true);
    for (float x : {-11.f, 11.f}) addLight(S, K.roomPos + v3(x, 1.4f, 6.8f), 12.f, hex(0xd8e6ff), 24.f, false);   // low fill from the front corners
  }
  // the tuning garages' bays are open floor, not building: the generator marked the whole plot as built on
  for (auto &b : S.tuneBays) {
    float c = cosf(b.yaw), sn = sinf(b.yaw), reach = b.hw + b.hd + 4;
    for (int gz = int(floorf(b.z - reach)) - S.occZ0; gz <= int(ceilf(b.z + reach)) - S.occZ0; gz++) for (int gx = int(floorf(b.x - reach)) - S.occX0; gx <= int(ceilf(b.x + reach)) - S.occX0; gx++) {
      if (gx < 0 || gz < 0 || gx >= S.occW || gz >= S.occH) continue;
      float dx = S.occX0 + gx + 0.5f - b.x, dz = S.occZ0 + gz + 0.5f - b.z, lx = dx * c - dz * sn, lz = dx * sn + dz * c;
      uint8_t &o = S.occ[size_t(gz) * S.occW + gx];
      if (o == 4 && fabsf(lx) < b.hw - 0.25f && lz > -b.hd + 0.3f && lz < b.hd + 2.2f) o = 0;
    }
  }
  K.ok = true;
}
