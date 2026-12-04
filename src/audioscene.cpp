// The game side of the sound: turns the scene and the car's physics into the numbers in AudioExt.
// "Is there something overhead?" is answered from the town's own triangles: every large surface that faces down and
// hangs clear of the ground (a tunnel roof, the underside of a bridge or an elevated road, a canopy) is drawn once into
// a 2 m grid of ceiling heights. Nothing has to be registered: whatever the generators build is found.
#include "audioext.h"
#include "physics.h"
#include "sim.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
const float CELL = 2.f;
struct Ceil {
  const Scene *scene = nullptr; size_t nIdx = 0;
  int x0 = 0, z0 = 0, w = 0, h = 0; std::vector<float> y;   // lowest ceiling over each cell (0 = none)
  void build(const Scene &S) {
    scene = &S; nIdx = S.idx.size();
    float minX = 1e9f, minZ = 1e9f, maxX = -1e9f, maxZ = -1e9f;
    for (auto &n : S.nodes) { minX = std::min(minX, n.x); maxX = std::max(maxX, n.x); minZ = std::min(minZ, n.z); maxZ = std::max(maxZ, n.z); }
    for (auto &e : S.edges) for (auto &p : e.pts) { minX = std::min(minX, p.x); maxX = std::max(maxX, p.x); minZ = std::min(minZ, p.z); maxZ = std::max(maxZ, p.z); }
    if (!(maxX > minX) || !(maxZ > minZ)) { w = h = 0; return; }
    x0 = int(floorf(minX)) - 40; z0 = int(floorf(minZ)) - 40;
    w = int((maxX - minX + 80) / CELL) + 1; h = int((maxZ - minZ + 80) / CELL) + 1;
    if (w <= 0 || h <= 0 || double(w) * h > 6e6) { w = h = 0; return; }
    y.assign(size_t(w) * h, 0.f);
    size_t first = S.staticRT.first, count = S.staticRT.count;
    if (count == 0 || first + count > S.idx.size()) { first = 0; count = S.idx.size(); }
    int found = 0;
    for (size_t i = first; i + 2 < first + count; i += 3) {
      const Vertex &a = S.verts[S.idx[i]], &b = S.verts[S.idx[i + 1]], &c = S.verts[S.idx[i + 2]];
      if (a.n[1] > -80) continue;                                           // only surfaces that face the ground
      float ax = a.p[0], az = a.p[2], bx = b.p[0], bz = b.p[2], cx = c.p[0], cz = c.p[2];
      float area2 = (bx - ax) * (cz - az) - (bz - az) * (cx - ax);          // twice the plan area, signed
      if (fabsf(area2) < 8.f) continue;                                     // wires, signal arms, eaves: too small to make an echo
      float lox = std::min({ax, bx, cx}), hix = std::max({ax, bx, cx}), loz = std::min({az, bz, cz}), hiz = std::max({az, bz, cz});
      int i0 = std::max(0, int((lox - x0) / CELL)), i1 = std::min(w - 1, int((hix - x0) / CELL)), j0 = std::max(0, int((loz - z0) / CELL)), j1 = std::min(h - 1, int((hiz - z0) / CELL));
      float inv = 1.f / area2;
      for (int j = j0; j <= j1; j++) for (int ii = i0; ii <= i1; ii++) {
        float px = x0 + (ii + 0.5f) * CELL, pz = z0 + (j + 0.5f) * CELL;
        float u = ((bx - px) * (cz - pz) - (bz - pz) * (cx - px)) * inv, v = ((cx - px) * (az - pz) - (cz - pz) * (ax - px)) * inv, wgt = 1 - u - v;
        if (u < -0.02f || v < -0.02f || wgt < -0.02f) continue;
        float py = u * a.p[1] + v * b.p[1] + wgt * c.p[1];
        if (py < S.height(px, pz) + 2.3f) continue;                         // lower than a car's roof: not a ceiling (bridge skirts, kerbs, the undersides of things on the ground)
        float &q = y[size_t(j) * w + ii];
        if (q == 0 || py < q) { if (q == 0) found++; q = py; }
      }
    }
    if (getenv("NS_AUDIOTRACE")) fprintf(stderr, "audio: ceiling grid %dx%d, %d covered cells\n", w, h, found);
  }
  float at(float x, float z) const {
    int i = int((x - x0) / CELL), j = int((z - z0) / CELL);
    if (i < 0 || j < 0 || i >= w || j >= h) return 0;
    return y[size_t(j) * w + i];
  }
  // clearance above a point, 0 when the sky is open (or the ceiling is too high to matter)
  float over(float x, float yy, float z) const { float c = at(x, z); return c > yy + 0.9f && c < yy + 18.f ? c - yy : 0.f; }
};
Ceil gCeil;
float gPrevSusp[4] = {0, 0, 0, 0}, gPrevTime = -1, gThumpCool = 0, gThumpPower = 0, gHitCool = 0, gHitPower = 0; int gThumps = 0, gPrevDown = 4, gHits = 0;
inline float sat(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
}  // namespace

float audioOverhead(const Scene &S, float x, float y, float z) {
  if (gCeil.scene != &S || gCeil.nIdx != S.idx.size()) gCeil.build(S);
  return gCeil.over(x, y, z);
}

void audioExtFill(AudioState &a, const Scene &S, const PhysCarState *pcs, simd_float3 ear, simd_float3 look, float time) {
  AudioExt &x = a.x;
  if (gCeil.scene != &S || gCeil.nIdx != S.idx.size()) gCeil.build(S);   // (once: the town does not change)
  x.valid = true;
  float dt = gPrevTime < 0 ? 0 : time - gPrevTime; gPrevTime = time;
  simd_float3 dir = look - ear; dir.y = 0;
  float dl = simd_length(dir); dir = dl > 1e-3f ? dir / dl : simd_make_float3(0, 0, 1);
  simd_float3 right = simd_make_float3(-dir.z, 0, dir.x);                 // (matches cross(dir, up) used by the free camera)
  // ---- the car: tyres, knocks ----
  simd_float3 at = ear, fwd = dir; float atY = ear.y - 1.5f;
  if (pcs) {
    auto fin = [](float v) { return std::isfinite(v) ? fabsf(v) : 0.f; };
    x.latF = std::max(fin(pcs->latSlip[0]), fin(pcs->latSlip[1])); x.latR = std::max(fin(pcs->latSlip[2]), fin(pcs->latSlip[3]));
    x.longF = std::max(fin(pcs->longSlip[0]), fin(pcs->longSlip[1])); x.longR = std::max(fin(pcs->longSlip[2]), fin(pcs->longSlip[3]));
    x.grounded = sat(pcs->wheelsDown / 4.f); x.impact = std::isfinite(pcs->impact) ? pcs->impact : 0;
    at = simd_make_float3(pcs->pos[0], pcs->pos[1], pcs->pos[2]); atY = at.y;
    simd_float3 f = simd_make_float3(pcs->fwd[0], 0, pcs->fwd[2]); float fl = simd_length(f); if (fl > 1e-3f) fwd = f / fl;
    if (dt > 1e-4f && dt < 0.1f) {
      // a wheel that moves in its arch faster than the springs alone would move it has hit something: a kerb, a hump, a landing
      float worst = 0;
      for (int k = 0; k < 4; k++) worst = std::max(worst, fabsf(pcs->suspension[k] - gPrevSusp[k]) / dt);
      gThumpCool -= dt;
      float p = sat((worst - 1.1f) / 3.2f);
      if (gPrevDown == 0 && pcs->wheelsDown >= 2) p = std::max(p, sat(0.35f + fabsf(pcs->vel[1]) / 6.f));   // back on the ground
      if (p > 0.04f && gThumpCool <= 0) { gThumps++; gThumpPower = p; gThumpCool = 0.11f; }
      gHitCool -= dt;
      if (x.impact > 0 && (gHitCool <= 0 || x.impact / 12.f > gHitPower * 1.5f)) { gHits++; gHitPower = sat(x.impact / 12.f); gHitCool = 0.16f; }   // a thud for every knock, as loud as the knock was hard
    }
    for (int k = 0; k < 4; k++) gPrevSusp[k] = pcs->suspension[k];
    gPrevDown = pcs->wheelsDown;
    x.gear = pcs->gear;
    simd_float3 to = at - ear; float d = simd_length(to);
    x.carDist = std::isfinite(d) ? d : 6; x.carPan = d > 0.5f ? std::max(-1.f, std::min(1.f, simd_dot(to, right) / d)) : 0;
  }
  // ---- the other vehicles: where each is from the ear, and whether it has been held up behind the player long enough to say so ----
  for (auto &o : x.other) {
    if (o.id < 0) continue;
    simd_float3 to = simd_make_float3(o.x, o.y, o.z) - ear; float d = simd_length(to);
    if (!std::isfinite(d)) { o.id = -1; continue; }
    o.dist = d; o.pan = d > 0.5f ? std::max(-1.f, std::min(1.f, simd_dot(to, right) / d)) : 0;
    if (pcs && o.kind >= 0 && o.stall > 3.f) {
      simd_float3 pv = simd_make_float3(pcs->vel[0], 0, pcs->vel[2]), gap = at - simd_make_float3(o.x, o.y, o.z); gap.y = 0;
      o.honk = simd_length(pv) < 1.5f && simd_length(gap) < 11.f;        // the player is standing in its way
    }
  }
  x.thumps = gThumps; x.thumpPower = gThumpPower; x.hits = gHits; x.hitPower = gHitPower;
  // ---- what is overhead: the spot itself, a ring round it, and a look up and down the road ----
  {
    simd_float3 side = simd_make_float3(-fwd.z, 0, fwd.x);
    float c = gCeil.over(at.x, atY, at.z) > 0 ? 2.f : 0.f, n = 2.f;
    static const float RING[8][2] = {{3, 0}, {-3, 0}, {0, 2.5f}, {0, -2.5f}, {7, 0}, {-7, 0}, {5, 3}, {-5, -3}};
    for (auto &r : RING) { simd_float3 p = at + fwd * r[0] + side * r[1]; c += gCeil.over(p.x, atY, p.z) > 0 ? 1.f : 0.f; n += 1; }
    x.cover = c / n;
    float far = 0;
    for (float d : {-36.f, -22.f, -13.f, 13.f, 22.f, 36.f}) { simd_float3 p = at + fwd * d; far += gCeil.over(p.x, atY + (S.height(p.x, p.z) - S.height(at.x, at.z)), p.z) > 0 ? 1.f : 0.f; }
    x.coverLen = x.cover > 0 ? far / 6.f : 0.f;
  }
  // ---- places that make a sound of their own ----
  x.piyo = x.kakko = x.store = x.pachi = 0; x.xingPan = x.storePan = x.pachiPan = 0;
  float bestX = 0;
  for (auto &s : S.soundSpots) {
    float dx = s.x - ear.x, dz = s.y - ear.z, d2 = dx * dx + dz * dz;
    if (d2 > 90.f * 90.f) continue;
    float d = sqrtf(d2), pan = d > 0.5f ? (dx * right.x + dz * right.z) / d : 0.f;
    int kind = int(s.z);
    if (kind == 2) {            // a signalled junction: the walk signal sings while the lamp for that direction is green (same clock as the lamps in the shader)
      float lvl = sat(1 - d / 60.f); lvl *= lvl;
      float c = fmodf(time + s.w, 16.f);
      bool p0 = c > 0.4f && c < 5.0f, p1 = c > 8.4f && c < 13.0f;
      if (lvl > bestX && (p0 || p1)) { bestX = lvl; x.piyo = p0 ? lvl : 0; x.kakko = p1 ? lvl : 0; x.xingPan = pan; }
    } else if (kind == 0) { float lvl = sat(1 - d / 42.f); lvl *= lvl; if (lvl > x.store) { x.store = lvl; x.storePan = pan; } }
    else if (kind == 1) { float lvl = sat(1 - d / 70.f); lvl *= lvl; if (lvl > x.pachi) { x.pachi = lvl; x.pachiPan = pan; } }
  }
}
