#include "physics.h"
#include "sim.h"
#include "town.h"
#include "crowd.h"
#include "occupants.h"
#include "modes.h"
#include "meshbuild.h"
#include "traffic.h"
#include "crash.h"
#include <string>
#include <unordered_map>
using namespace mb;

namespace {
const float PI = float(M_PI);
float clampf(float v, float a, float b) { return std::min(b, std::max(a, v)); }
float lerpf(float a, float b, float t) { return a + (b - a) * t; }
float rnd() {
  // NS_SEED=n makes a run repeatable (for benchmarks and test frames)
  static const char *seedEnv = getenv("NS_SEED");
  static uint32_t st = seedEnv ? uint32_t(atoi(seedEnv)) * 2654435761u + 1 : 0;
  if (!seedEnv) return float(arc4random()) / 4294967296.0f;
  st += 0x6D2B79F5u; uint32_t t = st; t = (t ^ (t >> 15)) * (t | 1u); t ^= t + (t ^ (t >> 7)) * (t | 61u);
  return float((t ^ (t >> 14)) >> 8) / 16777216.0f;
}
float rndr(float a, float b) { return a + (b - a) * rnd(); }

simd_float4x4 translate(V3 p) { simd_float4x4 m = matrix_identity_float4x4; m.columns[3] = simd_make_float4(p.x, p.y, p.z, 1); return m; }
simd_float4x4 rotYm(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(c, 0, -s, 0), simd_make_float4(0, 1, 0, 0), simd_make_float4(s, 0, c, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 rotXm(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(1, 0, 0, 0), simd_make_float4(0, c, s, 0), simd_make_float4(0, -s, c, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 rotZm(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(c, s, 0, 0), simd_make_float4(-s, c, 0, 0), simd_make_float4(0, 0, 1, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 scalem(float x, float y, float z) { return simd_diagonal_matrix(simd_make_float4(x, y, z, 1)); }
simd_float4x4 operator*(const simd_float4x4 &a, const simd_float4x4 &b) { return simd_mul(a, b); }

// ---------------- route: an endless chain of roads and junction turns ----------------
struct RPt { float x, z, tx, tz, k, w; uint8_t cls = 255; };   // cls: the road's class (255 inside a junction)
struct Frame { V3 pos, tan, side; float k, w; int cls = 1; };

struct Route {
  const Scene *S = nullptr;
  std::vector<RPt> p;   // one point per metre
  double base = 0;      // distance of p[0]
  int edge = 0, endNode = 0;
  float clsW[3] = {1, 1, 1};   // how much this driver likes avenues, streets and lanes (traffic: buses keep to avenues)
  std::vector<int> forced; mutable size_t fi = 0;   // modes: the roads to take, in order (then it chooses for itself again)

  void appendEdge(int ei, int fromNode) {
    const NetEdge &e = S->edges[ei];
    bool fwd = e.a == fromNode;
    size_t n = e.pts.size();
    for (size_t i = 0; i < n; i++) {
      const RoadSample &s = e.pts[fwd ? i : n - 1 - i];
      float w = e.w - 1.f;
      for (auto &b : S->bays) { float d = hypotf(s.x - (b.x - b.nx * b.lat), s.z - (b.z - b.nz * b.lat)); float wn = 2 * (b.lat - 1.45f); if (d < 26) w = std::min(w, wn + (e.w - 1.f - wn) * std::clamp((d - 13) / 13.f, 0.f, 1.f)); }   // parked cars at the kerb
      for (auto &kr : S->kerbRows) { float d = hypotf(s.x - kr.x, s.z - kr.y) - kr.z; if (d < 18) w = std::min(w, kr.w + (e.w - 1.f - kr.w) * std::clamp((d - 5) / 13.f, 0.f, 1.f)); }   // rows of parked cars (traffic.cpp)
      p.push_back({s.x, s.z, 0, 0, 0, w, uint8_t(e.cls)});
    }
    edge = ei;
    endNode = fwd ? e.b : e.a;
  }
  int choose() const {
    if (fi < forced.size()) return forced[fi++];
    const NetNode &n = S->nodes[endNode];
    std::vector<int> opts;
    for (int e : n.edges) if (e != edge && S->edges[e].pts.size() > 6) opts.push_back(e);
    if (opts.empty()) return edge;
    // prefer turns a little (more drifts) and avenues
    const RPt &last = p.back(), &prev = p[p.size() - 2];
    float hx = last.x - prev.x, hz = last.z - prev.z, best = -1;
    int pick = opts[0];
    for (int e : opts) {
      const NetEdge &ne = S->edges[e];
      const RoadSample &f = ne.a == endNode ? ne.pts[3] : ne.pts[ne.pts.size() - 4];
      float dx = f.x - last.x, dz = f.z - last.z, l = hypotf(dx, dz) * hypotf(hx, hz);
      float straight = l > 0 ? (dx * hx + dz * hz) / l : 1;
      float w = (straight < 0.8f ? 1.35f : 1.f) * (ne.cls == 0 ? 1.2f : ne.cls == 2 ? 0.8f : 1.f) * rnd() * clsW[std::clamp(ne.cls, 0, 2)];
      if (std::find(S->towerEdges.begin(), S->towerEdges.end(), e) != S->towerEdges.end()) w *= 2.2f;
      if (std::find(S->coastEdges.begin(), S->coastEdges.end(), e) != S->coastEdges.end()) w *= 2.6f;
      if (std::find(S->hillEdges.begin(), S->hillEdges.end(), e) != S->hillEdges.end()) w *= 3.0f;   // and the mountain road most of all   // and so is the run along the sea   // a lap of the tower is always tempting
      if (w > best) { best = w; pick = e; }
    }
    return pick;
  }
  void extend(double upto) {
    if (!S || p.size() < 2 || !std::isfinite(upto)) return;
    while (base + double(p.size()) < upto) {
      size_t from = p.size();
      int next = choose();
      const NetEdge &ne = S->edges[next];
      bool fwd = ne.a == endNode;
      size_t n = ne.pts.size();
      const RoadSample &f0 = ne.pts[fwd ? 0 : n - 1], &f1 = ne.pts[fwd ? 1 : n - 2];
      // junction turn: cubic Bezier from the end of this road into the start of the next
      const RPt a = p.back(), a0 = p[p.size() - 2];
      float t0x = a.x - a0.x, t0z = a.z - a0.z, l0 = hypotf(t0x, t0z);
      if (l0 < 1e-5f) { t0x = a.tx; t0z = a.tz; l0 = 1; }
      t0x /= l0; t0z /= l0;
      float t1x = f1.x - f0.x, t1z = f1.z - f0.z, l1 = hypotf(t1x, t1z);
      if (l1 < 1e-5f) { t1x = t0x; t1z = t0z; l1 = 1; }
      t1x /= l1; t1z /= l1;
      float gap = hypotf(f0.x - a.x, f0.z - a.z), kk = std::max(2.f, gap * 0.45f);
      float c1x = a.x + t0x * kk, c1z = a.z + t0z * kk, c2x = f0.x - t1x * kk, c2z = f0.z - t1z * kk;
      int steps = std::max(4, int(gap * 1.1f));
      // a real turn cuts across the corner of the junction: the usable width narrows there so nobody clips the kerb
      float dip = 0;   // junctions are now cut back far enough that the full width is usable right through the turn
      for (int i = 1; i < steps; i++) {
        float t = float(i) / steps, u = 1 - t;
        float x = u * u * u * a.x + 3 * u * u * t * c1x + 3 * u * t * t * c2x + t * t * t * f0.x;
        float z = u * u * u * a.z + 3 * u * u * t * c1z + 3 * u * t * t * c2z + t * t * t * f0.z;
        p.push_back({x, z, 0, 0, 0, lerpf(a.w, ne.w - 1.f, t) * (1 - dip * sinf(float(M_PI) * t))});
      }
      appendEdge(next, endNode);
      { float w1 = p[from + size_t(steps) - 1].w; for (int i = 1; i < steps; i++) p[from + size_t(i) - 1].w = lerpf(a.w, w1, float(i) / steps); }   // the turn's width runs smoothly into whatever the next road really starts with
      // tangents + curvature for the new stretch
      size_t lo = from > 3 ? from - 3 : 1;
      for (size_t i = lo; i + 1 < p.size(); i++) {
        float tx = p[i + 1].x - p[i - 1].x, tz = p[i + 1].z - p[i - 1].z, l = hypotf(tx, tz);
        if (l > 1e-5f) { p[i].tx = tx / l; p[i].tz = tz / l; } else { p[i].tx = p[i - 1].tx; p[i].tz = p[i - 1].tz; }   // repeated point: keep the last direction
      }
      p.back().tx = p[p.size() - 2].tx; p.back().tz = p[p.size() - 2].tz;
      for (size_t i = lo; i + 1 < p.size(); i++) {
        float h0 = atan2f(p[i - 1].tx, p[i - 1].tz), h1 = atan2f(p[i + 1].tx, p[i + 1].tz), d = h1 - h0;
        d = atan2f(sinf(d), cosf(d));
        float step = hypotf(p[i + 1].x - p[i - 1].x, p[i + 1].z - p[i - 1].z);
        p[i].k = d / std::max(0.5f, step);
      }
    }
  }
  void start(const Scene *scene, int ei, float along) {
    S = scene;
    const NetEdge &e = S->edges[ei];
    appendEdge(ei, e.a);
    for (size_t i = 1; i + 1 < p.size(); i++) {
      float tx = p[i + 1].x - p[i - 1].x, tz = p[i + 1].z - p[i - 1].z, l = hypotf(tx, tz);
      if (l > 1e-5f) { p[i].tx = tx / l; p[i].tz = tz / l; } else { p[i].tx = p[i - 1].tx; p[i].tz = p[i - 1].tz; }   // repeated point: keep the last direction
    }
    p[0].tx = p[1].tx; p[0].tz = p[1].tz;
    base = -double(along);
  }
  Frame at(double s) {
    extend(s + 170);
    if (p.size() < 2) return Frame{v3(0, 0, 0), v3(0, 0, 1), v3(1, 0, 0), 0, 8};   // (a route that was never started)
    if (s - base > 400) { size_t drop = size_t(s - base - 200); p.erase(p.begin(), p.begin() + drop); base += double(drop); }
    double f = std::max(0.0, s - base);
    size_t i = std::min(p.size() - 2, size_t(f));
    float t = float(f - double(i));
    const RPt &a = p[i], &b = p[i + 1];
    Frame fr;
    fr.pos = v3(lerpf(a.x, b.x, t), 0, lerpf(a.z, b.z, t));
    fr.pos.y = S->height(fr.pos.x, fr.pos.z);
    float tx = lerpf(a.tx, b.tx, t), tz = lerpf(a.tz, b.tz, t), l = hypotf(tx, tz);
    if (l < 1e-5f) { tx = a.tx; tz = a.tz; l = hypotf(tx, tz); if (l < 1e-5f) { tx = 0; tz = 1; l = 1; } }
    fr.tan = v3(tx / l, 0, tz / l);
    fr.side = v3(fr.tan.z, 0, -fr.tan.x);
    // smooth curvature over ±2 m
    float k = 0; int c = 0;
    for (long j = long(i) - 2; j <= long(i) + 2; j++) if (j >= 0 && j < long(p.size())) { k += p[size_t(j)].k; c++; }
    fr.k = k / c;
    fr.w = lerpf(a.w, b.w, t); fr.cls = a.cls;
    return fr;
  }
};

struct Drive { float vmax, accel, brake, aLat, driftMax; };
// Silvia: big angle. GT-R: grips. Supra: long slides. Miata: light and quick.
const Drive DRIVE[4] = {{27, 7.5f, 11, 11, 0.95f}, {31, 9.5f, 13, 14, 0.42f}, {30, 8.5f, 12, 11.5f, 0.82f}, {24, 6.5f, 12, 13, 0.62f}};
const float TRAIN_LEN = 6 * 20.2f, TRAIN_V = 21.f;

float a2x(const NetEdge &e, float s) { return e.pts[std::min(e.pts.size() - 2, size_t(std::max(0.f, s)))].x; }
float smooth01(float a, float b, float x) { float t = clampf((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }

// ---- the four cars are four different drives ----
struct Persona { float easy, bite, traction, calm, catchGrip; const char *name, *blurb; float power, vmax, gripF, gripR, steerRate, steerMax, keep, hbGrip, inertia, assist, yawDamp, brake, scrub, offroad, throttleRate, rev, shift, lean; int engine; float sPower, sGrip, sDrift, sWeight; };
const Persona PERSONA[4] = {
    // RX-7: light and nervous. Quick steering, revs for ever, steps out the moment you ask and needs a firm hand to hold.
    {1.0f, 0.162f, 0.40f, 2.6f, 0.55f, "MAZDA RX-7", "Light, quick, loves to rotate. Easy to throw, busy to hold.", 8.4f, 45, 12.2f, 11.2f, 9.5f, 0.56f, 0.70f, 0.26f, 1.25f, 0.62f, 1.5f, 13.5f, 2.4f, 0.78f, 9.f, 6.5f, 0.10f, 1.1f, 0, 0.62f, 0.66f, 0.92f, 0.35f},
    // GT-R: four-wheel drive and planted. The fastest out of a corner, the hardest to unstick, calm when it does go.
    {0.95f, 0.140f, 0.35f, 3.1f, 0.35f, "NISSAN SKYLINE GT-R", "Grips, launches, forgives. The safe pair of hands.", 10.4f, 49, 12.6f, 13.0f, 7.5f, 0.50f, 0.88f, 0.34f, 1.65f, 0.80f, 2.2f, 14.5f, 3.0f, 0.86f, 7.f, 5.f, 0.14f, 0.85f, 1, 0.84f, 0.95f, 0.52f, 0.75f},
    // GR Supra: big power in a long, heavy car. Slow to turn in, then slides for ever on the throttle.
    {1.1f, 0.142f, 0.38f, 2.8f, 0.6f, "TOYOTA GR SUPRA GT", "Huge power, long lazy slides. Commit early and steer with your right foot.", 11.4f, 53, 12.0f, 11.6f, 6.5f, 0.48f, 0.64f, 0.30f, 1.9f, 0.66f, 1.7f, 14.f, 2.2f, 0.76f, 5.5f, 4.2f, 0.16f, 1.0f, 2, 1.0f, 0.74f, 1.0f, 0.95f},
    // Evo: rally car. Darts into corners, pulls itself straight, and is the only one happy off the tarmac.
    {0.95f, 0.158f, 0.35f, 2.8f, 0.45f, "MITSUBISHI LANCER EVO", "Sharp, grippy, pulls itself straight. At home on any surface.", 9.6f, 44, 13.0f, 12.6f, 10.5f, 0.58f, 0.82f, 0.24f, 1.35f, 0.86f, 2.0f, 14.f, 2.8f, 0.95f, 8.f, 5.5f, 0.12f, 0.9f, 3, 0.74f, 0.9f, 0.6f, 0.55f},
};

// ---- NS_SCRIPT: test driving by numbers. Each manoeuvre gets the car to NS_V (m/s, default 22), does one thing, and prints what the car did. ----
struct Script {
  std::string name; float V = 22; float t0 = -1, tEnd = 0; bool done = false; int n = 0;
  float yrPeak = 0, betaPeak = 0, rollPeak = 0, pitchPeak = 0, ySum = 0, bSum = 0, aSum = 0; int ssN = 0; float t50 = -1, t90 = -1, x0 = 0, z0 = 0, dist = 0, spinT = 0, tLaunch = -1, vAtLift = 0, betaAfter = 0; std::vector<float> yr, tr; float lastCourse = 0, turnG = 0;
  Script() { if (const char *e = getenv("NS_SCRIPT")) name = e; if (const char *e = getenv("NS_V")) V = float(atof(e)); }
  bool on() const { return !name.empty(); }
  template <class In, class C> void input(In &I, const C &r, float time, int) {
    float sp = hypotf(r.pvx, r.pvz); I = In();
    if (name == "launch") { if (t0 < 0) t0 = time; I.throttle = 1; if (tLaunch < 0 && sp >= 27.78f) tLaunch = time - t0; return; }
    if (t0 < 0) { I.throttle = sp < V ? 1.f : 0.f; I.steer = 0; if (sp >= V) { t0 = time; x0 = r.pos.x; z0 = r.pos.z; } return; }
    float t = time - t0, hold = sp < V ? 0.75f : 0.f;   // (a steady foot, not a stab: stabs are a drift gesture)
    if (name == "step") { I.steer = 1; I.throttle = hold; tEnd = 4; }
    else if (name == "half") { I.steer = 0.5f; I.throttle = hold; tEnd = 4; }
    else if (name == "lift") { I.steer = 1; I.throttle = t < 2.5f ? hold : 0; tEnd = 5.5f; }
    else if (name == "power") { I.steer = 0.6f; I.throttle = t < 1.5f ? hold : 1; tEnd = 5; }
    else if (name == "brake") { I.brake = 1; tEnd = 6; }
    else if (name == "trail") { I.steer = 0.7f; I.brake = t < 1.0f ? 0.6f : 0; I.throttle = t < 1 ? 0 : hold; tEnd = 4; }
    else if (name == "slalom") { I.steer = sinf(t * 6.2832f * 0.5f) > 0 ? 1.f : -1.f; I.throttle = hold; tEnd = 8; }
    else if (name == "flick") { if (t < 0.55f) { I.steer = 1; I.handbrake = true; I.throttle = 0.3f; } else if (t < 3.3f) { I.throttle = 1; I.steer = 0.35f; } else I.throttle = 0.25f; tEnd = 6; }
    else if (name == "kick") { I.manual = true; I.steer = 0.7f; I.throttle = 1; I.clutch = t > 0.6f && t < 0.9f ? 1.f : 0.f; tEnd = 4; }   // clutch kick: revs up on the pedal, then dumped into the rear tyres
    else if (name == "props") { I.throttle = hold; tEnd = 9; }
    else if (name == "easy") { I.steer = t < 3.4f ? 1.f : 0.25f; I.throttle = t < 0.5f ? hold : (t < 0.62f || (t > 0.74f && t < 0.86f)) ? 0.f : t < 5.0f ? 1.f : 0.f; tEnd = 7; }   // the beginner's drift: turn, double-tap the throttle and keep it down; then lift off
    else if (name == "feint") { I.steer = 1; I.throttle = t < 4 ? 1.f : 0.f; I.brake = t > 0.4f && t < 0.6f ? 1.f : 0.f; tEnd = 6; }   // or: throttle held, a dab of brake
    else if (name == "hbhold") { I.steer = 1; I.handbrake = t < 1.6f; I.throttle = t < 1.6f ? 0.f : 1.f; if (t > 3.2f) I.steer = 0.3f; tEnd = 5; }   // the way most people do it: wheel over, handbrake HELD through the bend, then power
    else if (name == "catch") { if (t < 0.5f) { I.steer = 1; I.handbrake = true; } else { I.steer = 0; I.throttle = 0.4f; } tEnd = 5; }   // throw it, then hands off: does it come back?
  }
  template <class P> void log(const P &c, float time, float dt) {
    if (done) return;
    float sp = hypotf(c.vel[0], c.vel[2]), fl = hypotf(c.fwd[0], c.fwd[2]) + 1e-6f, lx = c.fwd[2] / fl, lz = -c.fwd[0] / fl;
    float roll = asinf(clampf(c.up[0] * lx + c.up[2] * lz, -1, 1)) * 57.3f, pitch = asinf(clampf(c.fwd[1], -1, 1)) * 57.3f;
    float beta = sp > 1.5f ? atan2f(c.vel[0] * lx + c.vel[2] * lz, c.vel[0] * c.fwd[0] / fl + c.vel[2] * c.fwd[2] / fl) * 57.3f : 0;
    float course = atan2f(c.vel[0], c.vel[2]), dcr = atan2f(sinf(course - lastCourse), cosf(course - lastCourse)); lastCourse = course; turnG += ((sp > 3 ? sp * dcr / std::max(dt, 1e-4f) / 9.81f : 0) - turnG) * 0.15f;   // how hard the path itself is bending (g), smoothed
    if (name == "launch") {
      if (std::max(fabsf(c.longSlip[2]), fabsf(c.longSlip[3])) > 0.3f) spinT += dt;
      pitchPeak = std::max(pitchPeak, fabsf(pitch));
      if (tLaunch >= 0 || time - t0 > 14) { fprintf(stderr, "SCRIPT launch: 0-100 km/h %.2f s, wheelspin %.2f s, squat %.1f deg, gear %d at %.0f km/h\n", tLaunch, spinT, pitchPeak, c.gear, sp * 3.6f); done = true; }
      return;
    }
    if (t0 < 0 || tEnd <= 0) return;
    float t = time - t0;
    yr.push_back(c.yawRate); tr.push_back(t);
    yrPeak = std::max(yrPeak, fabsf(c.yawRate)); betaPeak = std::max(betaPeak, fabsf(beta)); rollPeak = std::max(rollPeak, fabsf(roll)); pitchPeak = std::max(pitchPeak, fabsf(pitch));
    if (t > tEnd - 1) { ySum += fabsf(c.yawRate); bSum += fabsf(beta); aSum += sp * fabsf(c.yawRate); ssN++; }
    if (name == "lift" && t > 2.5f) betaAfter = std::max(betaAfter, fabsf(beta));
    if (name == "brake") { if (sp > 1.5f && n == 0) { dist = hypotf(c.pos[0] - x0, c.pos[2] - z0); spinT = t; } else n = 1; }
    if ((getenv("NS_ST") || name == "hbhold" || name == "easy" || name == "feint" || name == "props" || name == "kick" || name == "power" || name == "flick" || name == "catch" || name == "slalom" || name == "lift") && (++n % (getenv("NS_ST") ? 6 : 15)) == 0) fprintf(stderr, "  t %.2f v %5.1f km/h beta %6.1f path %5.2f g yaw %5.2f slipR %.2f\n", t, sp * 3.6f, beta, turnG, c.yawRate, std::max(fabsf(c.longSlip[2]), fabsf(c.longSlip[3])));
    if (t >= tEnd) {
      done = true; float ys = ySum / std::max(1, ssN);
      for (size_t i = 0; i < yr.size(); i++) { if (t50 < 0 && fabsf(yr[i]) >= 0.5f * ys) t50 = tr[i]; if (t90 < 0 && fabsf(yr[i]) >= 0.9f * ys) t90 = tr[i]; }
      if (name == "brake") fprintf(stderr, "SCRIPT brake from %.0f km/h: %.1f m in %.2f s (%.2f g), dive %.1f deg\n", V * 3.6f, dist, spinT, (V * V - 2.25f) / (2 * std::max(1.f, dist)) / 9.81f, pitchPeak);
      else fprintf(stderr, "SCRIPT %s at %.0f km/h: yaw rate to 50%% %.2f s, 90%% %.2f s, peak %.2f steady %.2f rad/s (overshoot %.0f%%), lateral %.2f g, slip angle peak %.1f steady %.1f deg, roll %.1f deg, end speed %.0f km/h%s\n", name.c_str(), V * 3.6f, t50, t90, yrPeak, ys, (yrPeak / std::max(0.01f, ys) - 1) * 100, aSum / std::max(1, ssN) / 9.81f, betaPeak, bSum / std::max(1, ssN), rollPeak, sp * 3.6f, name == "lift" ? (std::string(", after lift peak slip ") + std::to_string(int(betaAfter)) + " deg").c_str() : "");
    }
  }
};

struct Car {
  Route route;
  const CarModel *model = nullptr;
  Drive p{};
  bool npc = false;
  simd_float4 tint = {1, 1, 1, 1};
  double s = 0;
  float v = 10, bias = 0, pass = 0, offset = 0, prevOffset = 0, heading = 0, lastV = 10, roll = 0, squat = 0, kappa = 0, pitch = 0;
  float kS = 0, kAhead = 0, kLook = 0, kFar = 0, slide = 0, latV = 0, wantS = 0, dodgeS = 0, pedLim = 99;
  float stall = 0, go = 0; int why = 0;
  float targetS = 0, passSide = 0, noAhead = 9, oncomingT = 0; bool aimed = false;   // steady aim point across the road; overtaking side is held, not re-decided every frame   // how long the car has been stationary, and what is holding it (diagnostics + deadlock breaker)   // filtered curvature / lateral speed / slip demand: no frame-to-frame jumps
  float beta = 0, betaV = 0, feint = 0, feintCool = 0;   // body slip angle (drift), its rate, the flick before turn-in
  float steer = 0, spinF = 0, spinR = 0, pop = 0, lastAcc = 0, hit = 0, bump = 0, rollKick = 0;
  V3 pos = {0, 0, 0}, prevRear[2];
  bool hasPrev = false;
  bool police = false, hidden = false, spin = false;
  int scripted = 0;   // modes: 1 = an activity's car keeping to a fixed route, 2 = parked by an activity
  bool player = false; float pvx = 0, pvz = 0, yawP = 0, yawRate = 0, steerS = 0;   // the player's car: free physics, not on a route
  // stunts: 1 full 360 at speed, 2 reverse entry + J-turn, 3 burnout and donuts, 4 drift parking (scripted, off the route)
  int stunt = 0, stPhase = 0, lotSeen = -1; float stT = 0, stCool = 12, stSign = 1, lotT = -99, slipA = 0, stU = 0, stLen = 1, stV0 = 0, stYaw = 0; double stExit = 0;
  V3 stP[4]; bool dark = false, stHide = false;   // patrol car: off-stage until a chase starts; spin = it has lost it
  float calmS = 1, latDisp = 0, rollGeo = 0, heave = 0, heaveV = 0, bodyY = 0, capV = 1e9f, followG = 0;
  int tk = -1, rt = 2; float lane = 1, laneT = 2.6f, ind = 0, brakeT = 0, blinkP = 0, leanS = 0, skirt = 0, skirtT = 0; bool sign = false;   // everyday traffic (traffic_sim.inc): its type, ray-tracing level, lane, indicator, brake lamps
  int crash = 0;   // crash_sim.inc: struck, and in the hands of the physics until it has come to rest (2: a test's parked car, not yet placed)
  float yaw() const { return heading + beta; }
  V3 fwd() const { return v3(sinf(yaw()), 0, cosf(yaw())); }
  V3 dir() const { return v3(sinf(heading), 0, cosf(heading)); }   // direction of travel
};

struct Part { V3 p, v; float life, max, size, grow, kind; simd_float4 col; };
struct Halo { V3 p; V3 c; float size; };
struct Mark { V3 a, b; float life; };
struct Ped {
  bool agent = false;
  int edge = 0, body = 0;
  float s = 0, side = 1, lane = 0, v = 0, phase = 0, h = 1, face = 0, speed = 1.3f;
  V3 p = {0, 0, 0}, tgt = {0, 0, 0}, flee = {0, 0, 0};
  float ox = 0, oz = 0, panic = 0, urg = 0, heading = 0, cyc = 0;
  float pause = 0, cheer = 0, lookX = 0, lookZ = 0;   // window-shopping stop; reacting to a racer
  int act = 0;                                         // 1 clap, 2 jump
  bool jog = false, fan = false, settled = false;
  int look = 0, stander = -1, walker = -1;
  float temp = 0;   // > 0: came out to watch a burnout; goes home (and is forgotten) when this runs out   // stander: one of the bystander figures, with its own idle loop
  simd_float4 tint, legTint, umbTint;
  bool umb = false;
  crowd::Agent an;   // motion-capture animation state (crowd.cpp)
  bool seat = false; // sitting on a bench (p: where, face: which way)
  // crash_sim.inc: knocked down by the car (rag: the trunk's body in the physics, -1 on their feet), how long ago, and how long they have been staring at a car coming at them
  int rag = -1; float downT = 0, ragStill = 0, react = 0; bool crTest = false, ran = false; simd_float4x4 ragXf = matrix_identity_float4x4;
};
}  // namespace

struct World::Impl {
  const Scene &S;
  std::vector<Car> cars;      // racers first, then traffic
  int nRacers = 0;
  std::vector<Ped> peds;
  std::vector<V3> pedPos;     // where people were last frame (cars brake and steer for them)
  bool carNearScramble = false;
  std::vector<V3> corners;    // pavement corners of the scramble crossing
  V3 scramble = {0, 0, 0};
  float scrambleR = 0;
  std::vector<simd_float4x4> prevModel;
  // director
  int car = 0, shotXing = 0;
  std::string kind = "chase";
  float timer = 0, duration = 12, camDist = 8.5f, camLift = 0, camFov = 58, sideSign = 1, eventCool = 6, shake = 0, driftCut = 5;
  bool snap = true, locked = false;
  V3 camPos = {0, 0, 0}, camLook = {0, 0, 0}, fixed = {0, 0, 0};
  double apexS = 0;
  float time = 0; double timeD = 0;
  // slow motion
  float timeScale = 1, slowT = 0, slowCool = 4;
  bool wasSliding = false;
  float orbitA = 0, blockT = 0, focusS = 10, blurS = 0;
  std::vector<std::pair<std::string, float>> seq;   // the shots still to come in the current sequence (kind, seconds)
  size_t seqI = 0; bool inSeq = false;   // slow motion is a treat: one slide in ten
  struct { bool active = false; V3 pos = {0, 1e6f, 0}, tan = {0, 0, 1}; float half = 5, cool = 25, scatter = 0; } show;
  // ---- the game ----
  bool play = false; int playerIdx = -1, camMode = 0; PlayerInput in;
  std::vector<uint8_t> surf; int sX0 = 0, sZ0 = 0, sW = 0, sH = 0;   // 0.5 m cells: 0 open ground, 1 road, 2 pavement, 3 solid
  float score = 0, combo = 0, comboT = 0, bestCombo = 0, camYaw = 0, crashT = 0; V3 spawn = {0, 0, 0}; float spawnYaw = 0;
  Route autoRoute; double autoS = 8; bool autoDrive = false; float autoPace = 1, autoStuck = 0, autoBack = 0;   // pace: 1 = brisk and tidy, less is gentler
  struct Prop { V3 p, v; float yaw, tilt, wy, wt, life, scale; int type; bool loose; simd_float4 tint; int body = -1; float hy = 0.2f; bool frag = false, broken = false; simd_float4x4 xf = matrix_identity_float4x4; int look = -1; };   // look: which mesh is drawn (-1 = the type's own)
  std::vector<Prop> lamps;
  int lastHidden = -1; size_t lastCars = 0;
  Garage gar;   // tuning, wear and the garage screens (tune.h)
  std::unique_ptr<Physics> phys; PhysCarState pcs; std::vector<int> obst; simd_float4x4 pBody = matrix_identity_float4x4, pWheel[4]; float airT = 0;
  std::vector<Prop> props;
  int gear = 1, carSel = 1, crashes = 0, smashes = 0, pops = 0, shifts = 0; float rpm = 0.15f, shiftT = 0, lastThr = 0, crashPower = 0, bannerT = 0, thrS = 0; std::string banner; bool playJump = false; std::vector<V3> fallen;
  int mult = 1;   // a car doing burnouts for a crowd
  // police chase
  int policeIdx = -1;
  struct { int state = 0, target = -1; float t = 0, wait = 30, dur = 20, held = 0; bool shown = false; } chase;
  // railway
  struct { bool active = false; float z = 0, dir = 1, wait = 14; } train;   // (the train nearest the camera: the timetable itself is in town)
  Town town{S};   // trains, level crossings, fuel, car wash, shop bays, street life (town.h)
  std::vector<float> armAngle;
  // effects
  std::vector<Part> parts;
  std::vector<Mark> marks;
  std::vector<Halo> halos;
  float rain = 0;
  Weather wx;   // the clock, the weather and the season

#include "traffic_sim.inc"
#include "crash_sim.inc"

  explicit Impl(const Scene &scene) : S(scene) {
    int start = 0; size_t best = 0;
    for (size_t i = 0; i < S.edges.size(); i++) if (S.edges[i].cls == 0 && S.edges[i].pts.size() > best) { best = S.edges[i].pts.size(); start = int(i); }
    std::vector<int> longEdges;
    for (size_t i = 0; i < S.edges.size(); i++) if (S.edges[i].cls != 2 && S.edges[i].pts.size() > 70) longEdges.push_back(int(i));
    const int NDRIFT = 9;   // four cars, nine drivers
    for (int i = 0; i < NDRIFT; i++) {
      Car r;
      r.model = &S.cars[size_t(i) % S.cars.size()];
      r.p = DRIVE[std::clamp(r.model->type, 0, 3)];
      r.p.vmax *= 0.95f + rnd() * 0.08f;
      r.p.aLat *= 0.95f + rnd() * 0.1f;
      r.bias = (rnd() - 0.5f) * 1.2f;
      cars.push_back(r);
      if (i < 4 || longEdges.empty()) { cars.back().route.start(&S, start, 0); cars.back().s = std::max(4.0, double(best) * 0.6 - i * 17.0); }
      else { cars.back().route.start(&S, longEdges[size_t(i * 7) % longEdges.size()], 0); cars.back().s = 12; }   // the rest start out around the town
    }
    nRacers = int(cars.size());
    // everyday traffic keeping to the left lane
    RNG R(31337);
    const uint32_t TAXI[] = {0x101012, 0x0f3a2a, 0xe8b800, 0xd8601a, 0xe8e8e4}, SALOON[] = {0xe8e8e4, 0xa8acb0, 0x15161a, 0x1c2a4a, 0x6a1418}, VAN[] = {0xe8e8e4, 0xa8acb0, 0xcfc4a8, 0x3a5a7a};
    if (!trafficSpawn() && !S.npcCars.empty()) for (int i = 0; i < 11; i++) {
      int ei = 0;
      for (int tries = 0; tries < 40; tries++) { ei = R.irange(0, int(S.edges.size()) - 1); if (S.edges[size_t(ei)].cls != 2 && S.edges[size_t(ei)].pts.size() > 40) break; }
      Car c;
      int m = i % 5 < 2 ? 0 : i % 5 < 4 ? 1 : 2;
      c.model = &S.npcCars[size_t(m) % S.npcCars.size()];
      c.npc = true;
      c.p = {R.range(8.5f, 12.5f), 3.2f, 10.5f, 3.6f, 0};
      Col tc = hex(m == 0 ? R.pick(TAXI) : m == 1 ? R.pick(SALOON) : R.pick(VAN));
      c.tint = simd_make_float4(tc.r, tc.g, tc.b, 1);
      c.v = 8;
      cars.push_back(c);
      cars.back().route.start(&S, ei, 0);
      cars.back().s = R.range(6, float(S.edges[size_t(ei)].pts.size()) - 10);
    }
    for (int i = 0; i < 7; i++) {   // delivery scooters and the route bus join the traffic (their models are the town package's: town.h)
      const TownMeshes &TM = townMeshes(); const bool bus = i == 6;
      int mi = bus ? TM.bus : TM.scooter, ei = 0;
      if (mi < 0 || size_t(mi) >= S.npcCars.size()) continue;
      for (int tries = 0; tries < 60; tries++) { ei = R.irange(0, int(S.edges.size()) - 1); if ((bus ? S.edges[size_t(ei)].cls == 0 : S.edges[size_t(ei)].cls != 2) && S.edges[size_t(ei)].pts.size() > 40) break; }
      if (bus && getenv("NS_PLACE") && !strncmp(getenv("NS_PLACE"), "bus", 3)) if (!town.stops.empty()) { float bd = 1e9f; for (size_t k = 0; k < S.edges.size(); k++) for (auto &q : S.edges[k].pts) { float dd = hypotf(q.x - town.stops[0].p.x, q.z - town.stops[0].p.z); if (dd < bd) { bd = dd; ei = int(k); } } }   // tests: on the road of the first stop
      static const uint32_t SCOOT[] = {0xc81e1e, 0xe8e8e4, 0x1c4fb0, 0xf0c010, 0x1a8a4a, 0x15161a};
      Car c;
      c.model = &S.npcCars[size_t(mi)]; c.npc = true;
      c.p = bus ? Drive{9.5f, 1.5f, 7.f, 2.2f, 0} : Drive{R.range(9.5f, 12.5f), 3.6f, 10.5f, 4.2f, 0};
      Col tc = bus ? Col{1, 1, 1} : hex(SCOOT[i % 6]);
      c.tint = simd_make_float4(tc.r, tc.g, tc.b, 1); c.v = 6;
      cars.push_back(c);
      cars.back().route.start(&S, ei, 0);
      cars.back().s = bus ? 6 : R.range(6, float(S.edges[size_t(ei)].pts.size()) - 10);
    }
    if (const char *xt = getenv("NS_PLACE")) if (!strncmp(xt, "xing", 4) && !S.crossings.empty()) {   // tests: send some traffic slowly toward that crossing, to be caught by the barriers
      const Crossing &xc = S.crossings[size_t(strchr(xt, ':') ? atoi(strchr(xt, ':') + 1) : 0) % S.crossings.size()];
      for (size_t k = 0; k < S.edges.size(); k++) for (size_t q = 1; q < S.edges[k].pts.size(); q++) {
        const RoadSample &a = S.edges[k].pts[q - 1], &b = S.edges[k].pts[q];
        if ((a.x - RAIL_X) * (b.x - RAIL_X) > 0 || fabsf(a.z - xc.z) > 3) continue;
        for (int j = 0; j < 4 && size_t(nRacers + j * 4) < cars.size(); j++) { Car &c = cars[size_t(nRacers + j * 4)]; c.p.vmax = 2.4f; c.v = 2; c.route = Route(); c.route.start(&S, int(k), 0); c.s = std::max(4.0, double(q) - 58 - 11 * j); }
      }
    }
    if (S.npcCars.size() > 3 && !getenv("NS_NOPOLICE")) {
      Car c;
      c.model = &S.npcCars[3];
      c.police = true; c.hidden = true;
      c.p = {31, 9.5f, 12, 12.5f, 0.5f};
      c.pos = v3(1e6f, 0, 1e6f); c.v = 0;
      policeIdx = int(cars.size());
      cars.push_back(c);
      cars.back().route.start(&S, start, 0);
      cars.back().s = 5;
      if (getenv("NS_POLICE")) chase.wait = 2;
    }
    for (auto &lp : S.lampPosts) {   // street lamps are drawn from here (in the game they can be knocked down)
      Prop q{v3(lp.x, S.height(lp.x, lp.y) + 0.16f, lp.y), v3(0, 0, 0), lp.z, 0, 0, 0, 0, 1, lp.w > 0.5f ? 6 : 5, false, simd_make_float4(1, 1, 1, 1)};
      q.hy = 3.2f;
      lamps.push_back(q);
    }
    armAngle.assign(S.crossings.size(), 1.4f);
    if (getenv("NS_TRAIN")) train.wait = 1;
    if (getenv("NS_DEBUG")) for (auto &c : S.crossings) fprintf(stderr, "crossing %.0f %.0f tangent %.2f %.2f\n", c.x, c.z, c.tx, c.tz);

    for (auto &l : S.lights) if (l.color.w > 0.5f) {
      float m = std::max(l.color.x, std::max(l.color.y, l.color.z));
      halos.push_back({v3(l.posRadius.x, l.posRadius.y, l.posRadius.z), v3(l.color.x / m, l.color.y / m, l.color.z / m) * 0.55f, 0.9f});
    }
    wx.init(S);

    // pedestrians on the pavements
    const uint32_t COATS[] = {0x1b1d22, 0x2a2f3a, 0x3a3a3a, 0x5a1a1a, 0x1f3a5a, 0xd8d4cc, 0x6a5a40, 0x2f4a2f, 0xb04060, 0x111111, 0x8a8f98, 0xa33a3a, 0x3a6ea5, 0xf2f2ee, 0x7a8a5a, 0xd9a441, 0x5b4a8a};
    const uint32_t LEGS[] = {0x15161a, 0x1a2338, 0x2a2a2c, 0x3a3428, 0x0c0c0e};
    const uint32_t UMB[] = {0xe8eef2, 0xe8eef2, 0xe8eef2, 0x15161a, 0x1c3a8a, 0xb01828, 0xe8c020};
    auto dress = [&](Ped &p) {
      Col c = hex(R.pick(COATS)), l = hex(R.pick(LEGS)), u = hex(R.pick(UMB));
      p.tint = simd_make_float4(c.r, c.g, c.b, 1); p.legTint = simd_make_float4(l.r, l.g, l.b, 1); p.umbTint = simd_make_float4(u.r, u.g, u.b, 1);
      p.look = R.irange(0, 3); p.cyc = R.f();
      p.body = R.irange(0, 2); p.h = (p.body == 1 ? 0.95f : 1.0f) * R.range(0.94f, 1.07f); p.phase = R.range(0, 6.28f); p.umb = R.chance(0.7f);
    };
    for (size_t ei = 0; ei < S.edges.size(); ei++) {
      const NetEdge &e = S.edges[ei];
      if (std::find(S.hillEdges.begin(), S.hillEdges.end(), int(ei)) != S.hillEdges.end()) continue;   // nobody walks the mountain roads at night: they have no pavements
      float gapm = e.cls == 0 ? 26.f : e.cls == 2 ? 30.f : 60.f;
      for (float side : {1.f, -1.f}) for (float s = 3; s < float(e.pts.size()) - 3; s += R.range(0.5f, 1.5f) * gapm) {
        bool standing = R.chance(e.cls == 1 ? 0.12f : 0.22f);
        int n = standing ? R.irange(2, 3) : 1;
        for (int k = 0; k < n; k++) {
          Ped p;
          p.edge = int(ei); p.s = s + k * 1.0f; p.side = side;
          p.lane = e.cls == 2 ? 0.35f * e.walk + (k % 2) * 0.3f : std::min(e.walk - 0.7f, R.range(0.5f, 0.82f) * e.walk + (k % 2) * 0.45f);   // inside of the kerbside trees and posts
          // strollers, brisk walkers and the odd jogger; standing groups face each other as if talking
          p.jog = !standing && R.chance(0.07f);
          p.v = standing ? 0 : (p.jog ? R.range(2.9f, 3.5f) : R.range(0.8f, 1.75f)) * (R.chance(0.5f) ? 1 : -1);
          const RoadSample &q = e.pts[std::min(e.pts.size() - 1, size_t(s))];
          p.face = atan2f(q.tx, q.tz) + (k % 2 ? PI : 0) + R.range(-0.5f, 0.5f);
          p.fan = R.chance(0.65f);
          dress(p);
          if (!standing && !p.jog && !S.walkers.empty() && R.chance(getenv("NS_WALKERS") ? 1.f : 0.4f)) { p.walker = R.irange(0, int(S.walkers.size()) - 1); p.h = R.range(0.97f, 1.03f); }
          if (standing && !S.standers.empty() && R.chance(0.7f)) { p.stander = R.irange(0, int(S.standers.size()) - 1); p.h = R.range(0.97f, 1.03f); }
          if (crowd::ready()) {   // a real character: what they are doing, how tall they are and how fast their own stride carries them
            crowd::spawn(p.an, uint32_t(peds.size()) * 31u + 7u, standing ? crowd::K_GROUP : p.jog ? crowd::K_JOGGER : crowd::K_WALKER, standing ? uint32_t(peds.size()) - uint32_t(k) + 1u : 0u, k, n);
            p.h = p.an.scale; p.walker = p.stander = -1;
            if (!standing) p.v = p.v < 0 ? -p.an.speed : p.an.speed;
            else if (p.an.role == crowd::R_TALK) { p.s = s + (k == 2 ? 0.45f : k * 0.9f); p.lane = std::clamp(0.62f * e.walk + (k == 2 ? -0.8f : 0.f), 0.3f, std::max(0.3f, e.walk - 0.5f)); }   // a knot of people, not a queue
            else if (p.an.role == crowd::R_PHOTO || p.an.role == crowd::R_POSE) { p.s = s + k * 2.4f; p.lane = 0.6f * e.walk; }
            else { p.s = s + k * 1.7f; p.face = atan2f(-q.tz * side, q.tx * side) + R.range(-0.7f, 0.7f); }   // waiting on their own, looking out at the street
          }
          if (p.stander >= 0 && getenv("NS_DEBUG")) { float o = p.side * (e.w / 2 + 0.35f + p.lane); fprintf(stderr, "stander %d at %.1f %.1f road dir %.2f %.2f side %.0f\n", p.stander, q.x + q.tz * o, q.z - q.tx * o, q.tx, q.tz, p.side); }
          peds.push_back(p);
        }
      }
    }
    if (crowd::ready()) for (size_t bi = 0; bi < S.benches.size(); bi++) for (int k = 0; k < 2; k++) if (R.chance(k ? 0.45f : 0.8f)) {   // someone resting on each bench, sometimes two
      Ped p; const simd_float4 &b = S.benches[bi];
      p.agent = p.seat = true; p.face = b.w;
      crowd::spawn(p.an, 70000u + uint32_t(bi) * 2u + uint32_t(k), crowd::K_SITTER);
      float along = k ? 0.42f : -0.38f;
      p.p = v3(b.x + cosf(b.w) * along - sinf(b.w) * 0.02f, b.y - 0.475f * p.an.scale, b.z - sinf(b.w) * along - cosf(b.w) * 0.02f);
      peds.push_back(p);
    }
    // the scramble: a crowd crossing in every direction, all the time
    if (S.scrambleNode >= 0) {
      const NetNode &n = S.nodes[size_t(S.scrambleNode)];
      scramble = v3(n.x, 0, n.z); scrambleR = n.r;
      std::vector<float> ang;
      for (int ei : n.edges) {
        const NetEdge &e = S.edges[size_t(ei)];
        if (e.pts.empty()) continue;
        const RoadSample &q = e.a == S.scrambleNode ? e.pts.front() : e.pts.back();
        ang.push_back(atan2f(q.z - n.z, q.x - n.x));
      }
      std::sort(ang.begin(), ang.end());
      for (size_t i = 0; i < ang.size(); i++) {
        float a0 = ang[i], a1 = i + 1 < ang.size() ? ang[i + 1] : ang[0] + 2 * PI, mid = (a0 + a1) / 2;
        corners.push_back(v3(n.x + cosf(mid) * (n.r + 2.6f), 0, n.z + sinf(mid) * (n.r + 2.6f)));
      }
      if (corners.size() >= 2) for (int i = 0; i < 34; i++) {
        Ped p;
        p.agent = true;
        int a = R.irange(0, int(corners.size()) - 1), b = (a + R.irange(1, int(corners.size()) - 1)) % int(corners.size());
        V3 from = corners[size_t(a)] + v3(R.range(-2.5f, 2.5f), 0, R.range(-2.5f, 2.5f));
        p.tgt = corners[size_t(b)] + v3(R.range(-2.5f, 2.5f), 0, R.range(-2.5f, 2.5f));
        p.p = from + (p.tgt - from) * R.f();
        p.speed = R.range(1.1f, 1.7f);
        p.edge = b;
        dress(p);
        if (crowd::ready()) { crowd::spawn(p.an, 9000u + uint32_t(i), crowd::K_CROSSER); p.h = p.an.scale; p.speed = p.an.speed; }
        peds.push_back(p);
      }
    }
  }

  // ---- railway ----
  // time until the train's nose reaches z, and until its tail has cleared; false when nothing is coming
  bool trainWindow(float z, float &tA, float &tB) const {
    return town.window(z, tA, tB);
  }
  void updateTrain(float dt) {
    town.update(dt);
    const Town::Train *t = town.nearTrain(camPos);
    train.active = t != nullptr; if (t) { train.z = t->z; train.dir = t->dir; }
  }

  // ---- the patrol car: turns up behind a racer, gives chase, loses it in a corner, and is gone ----
  void updatePolice(float dt) {
    if (policeIdx < 0) return;
    Car &P = cars[size_t(policeIdx)];
    if (chase.state == 0) {
      chase.wait -= dt;
      if (chase.wait > 0) return;
      Car &T = cars[size_t(car)];
      double ps = T.s - 55;
      if (ps < T.route.base + 5 || T.v < 14 || T.stunt != 0) return;   // (never opens a chase on a car in the middle of a trick)
      Frame f = T.route.at(ps);
      V3 fwd = simd_normalize(camLook - camPos), to = f.pos - camPos;
      if (simd_dot(fwd, to) > 0 && simd_length(to) < 160) return;        // only ever appears out of shot
      for (auto &o : cars) if (!o.hidden && simd_distance(o.pos, f.pos) < 16) return;
      Car fresh;
      fresh.model = P.model; fresh.p = P.p; fresh.police = true;
      P = fresh;
      P.route = T.route; P.s = ps; P.v = T.v + 4; P.pos = f.pos; P.heading = atan2f(f.tan.x, f.tan.z);
      chase.state = 1; chase.target = car; chase.t = 0; chase.dur = rndr(17, 26); chase.shown = false;
      if (getenv("NS_STATS")) fprintf(stderr, "POLICE t=%.1f chasing racer %d\n", time, car);
      return;
    }
    Car &T = cars[size_t(chase.target)];
    chase.t += dt;
    if (chase.state == 1) {
      P.route = T.route;   // same road ahead as the car it is after
      float gapS = float(T.s - P.s);
      P.followG = 7.2f + 1.6f * sinf(chase.t * 0.9f);
      for (auto &b : S.bays) {   // with somewhere to disappear coming up, the patrol car is allowed to drop back
        V3 Eb = v3(b.x - b.nx * b.lat, 0, b.z - b.nz * b.lat);
        float d = simd_distance(Eb, T.pos);
        if (d < 120 && d > 15 && simd_dot(Eb - T.pos, T.dir()) > 0.9f * d && fabsf(T.dir().x * b.tx + T.dir().z * b.tz) > 0.9f) P.followG = 46;
      }
      P.capV = std::max(6.f, T.v + (gapS - P.followG) * 1.4f);
      if (!chase.shown && gapS < 24 && !locked) { chase.shown = true; cut(chase.target, rnd() < 0.55f ? "front" : "chaseHigh"); duration = 12; eventCool = std::max(eventCool, 14.f); }
      bool corner = P.v * P.v * fabsf(P.kLook) / P.p.aLat > 0.75f && fabsf(P.beta) > 0.12f;
      if (gapS > 90 || (chase.t > chase.dur && (corner || chase.t > chase.dur + 9))) {
        chase.state = 2; chase.held = 0; P.spin = true; P.capV = 1e9f;
        if (fabsf(P.beta) < 0.05f) P.beta = P.kLook >= 0 ? 0.06f : -0.06f;
        if (!locked && chase.shown) { if (car != chase.target || (kind != "front" && kind != "chaseHigh" && kind != "wide")) cut(chase.target, "front"); duration = std::max(duration, timer + 5); slowT = 1.6f; slowCool = 10; }
      }
    } else if (chase.state == 3) {
      // the car it was after has vanished into a car park: it charges on down the road and out of the story
      chase.held += dt;
      V3 fwd = simd_normalize(camLook - camPos), to = P.pos - camPos;
      bool seen = simd_dot(fwd, to) > 0 && simd_length(to) < 150;
      if ((chase.held > 5 && !seen) || chase.held > 16) { P.hidden = true; P.pos = v3(1e6f, 0, 1e6f); P.v = 0; P.beta = 0; P.hasPrev = false; chase.state = 0; chase.wait = rndr(40, 75); }
    } else {
      // spun to a stop with the lights still going; it slips away once nobody is looking
      chase.held += dt;
      V3 fwd = simd_normalize(camLook - camPos), to = P.pos - camPos;
      bool seen = simd_dot(fwd, to) > 0 && simd_length(to) < 150;
      if ((P.v < 0.5f && chase.held > 4 && !seen) || chase.held > 30) {   // (thirty seconds is the limit whatever it is doing)
        P.hidden = true; P.spin = false; P.pos = v3(1e6f, 0, 1e6f); P.v = 0; P.beta = 0; P.hasPrev = false;
        chase.state = 0; chase.wait = rndr(40, 75);
      }
    }
  }

  float planned(Car &r) {
    float vt = r.p.vmax, prevX = r.pos.x;
    for (float d = 0; d <= 90; d += 2) {
      Frame f = r.route.at(r.s + d);
      float k = fabsf(f.k);
      if (k > 1e-4f) { float vc = sqrtf(r.p.aLat * (r.npc ? 1.f : 1.22f) / k), allowed = sqrtf(vc * vc + 2 * r.p.brake * d); vt = std::min(vt, allowed); }
      // level crossing ahead: traffic waits; a racer goes only if it clearly beats the barriers
      if (d > 0 && (prevX - RAIL_X) * (f.pos.x - RAIL_X) <= 0 && S.hillAt(f.pos.x, f.pos.z) < 0.5f) {
        float tA, tB, dC = d - 1;
        if (dC > 10.5f && trainWindow(f.pos.z, tA, tB)) {
          bool go = !r.npc && dC / std::max(r.v, 6.f) + 0.4f < tA - 2.6f;
          if (r.npc ? tA < 8 : !go) { vt = std::min(vt, sqrtf(2 * r.p.brake * 0.8f * std::max(0.f, dC - 10.5f - r.model->L / 2))); r.why |= 8; }
        }
      }
      prevX = f.pos.x;
    }
    return vt;
  }

  float along(const Car &r, const Car &o) const {
    float fx = sinf(r.heading), fz = cosf(r.heading), dx = o.pos.x - r.pos.x, dz = o.pos.z - r.pos.z;
    float lat = fabsf(dx * fz - dz * fx);
    bool same = sinf(o.heading) * fx + cosf(o.heading) * fz > 0.5f;
    return same && lat < 4 ? dx * fx + dz * fz : NAN;
  }

  // ---------------- the player's car ----------------
  uint8_t surfAt(float x, float z) const {
    if (!(std::isfinite(x) && std::isfinite(z))) return 3;
    int gx = int(floorf((x - sX0) * 2)), gz = int(floorf((z - sZ0) * 2));
    return (gx < 0 || gz < 0 || gx >= sW || gz >= sH) ? 3 : surf[size_t(gz) * sW + gx];
  }
  float groundAt(float x, float z) const { return S.height(x, z) + (surfAt(x, z) == 2 ? 0.16f : 0.f); }
  bool blocked(const Car &r, V3 p, float yaw) const {
    V3 f = v3(sinf(yaw), 0, cosf(yaw)), sd = v3(f.z, 0, -f.x);
    for (float az : {0.46f, 0.f, -0.46f}) for (float ax : {-0.42f, 0.42f}) { V3 q = p + f * (az * r.model->L) + sd * (ax * r.model->W); if (surfAt(q.x, q.z) == 3) return true; }
    return false;
  }
  void buildSurface() {
    sX0 = S.occX0; sZ0 = S.occZ0; sW = S.occW * 2; sH = S.occH * 2;
    surf.assign(size_t(sW) * sH, 0);
    auto disc = [&](float x, float z, float rad, uint8_t v, bool over) {
      int x0 = int(floorf((x - rad - sX0) * 2)), x1 = int(ceilf((x + rad - sX0) * 2)), z0 = int(floorf((z - rad - sZ0) * 2)), z1 = int(ceilf((z + rad - sZ0) * 2));
      for (int gz = std::max(0, z0); gz <= std::min(sH - 1, z1); gz++) for (int gx = std::max(0, x0); gx <= std::min(sW - 1, x1); gx++) {
        float dx = sX0 + (gx + 0.5f) * 0.5f - x, dz = sZ0 + (gz + 0.5f) * 0.5f - z;
        uint8_t &c = surf[size_t(gz) * sW + gx];
        if (dx * dx + dz * dz <= rad * rad && (over || c == 0)) c = v;
      }
    };
    for (auto &e : S.edges) for (auto &p : e.pts) disc(p.x, p.z, e.w / 2 + e.walk, 2, false);
    for (auto &n : S.nodes) disc(n.x, n.z, n.r + 2.5f, 2, false);
    for (auto &e : S.edges) for (auto &p : e.pts) disc(p.x, p.z, e.w / 2, 1, true);
    for (auto &n : S.nodes) disc(n.x, n.z, n.r, 1, true);
    for (size_t k = 0; k < S.hillRows.size() && k < S.hillEdges.size(); k++) { const NetEdge &e = S.edges[size_t(S.hillEdges[k])]; for (size_t i = 0; i < e.pts.size() && i < S.hillRows[k].size(); i++) { const auto &r = S.hillRows[k][i]; const RoadSample &p = e.pts[i]; float c = (r.wl - r.wr) / 2; if (r.wl + r.wr > e.w + 0.2f) disc(p.x + p.tz * c, p.z - p.tx * c, (r.wl + r.wr) / 2, 1, true); } }   // mountain roads: the widened insides of hairpins, lay-bys
    for (auto &pd : S.pads) {   // raised pavement corners at junctions
      float x0 = 1e9f, x1 = -1e9f, z0 = 1e9f, z1 = -1e9f;
      for (int k = 0; k < 5; k++) { x0 = std::min(x0, pd[size_t(k) * 2]); x1 = std::max(x1, pd[size_t(k) * 2]); z0 = std::min(z0, pd[size_t(k) * 2 + 1]); z1 = std::max(z1, pd[size_t(k) * 2 + 1]); }
      for (float z = floorf(z0 * 2) / 2 + 0.25f; z < z1; z += 0.5f) for (float x = floorf(x0 * 2) / 2 + 0.25f; x < x1; x += 0.5f) {
        bool in = false;
        for (int k = 0, m = 4; k < 5; m = k++) {
          float xk = pd[size_t(k) * 2], zk = pd[size_t(k) * 2 + 1], xm = pd[size_t(m) * 2], zm = pd[size_t(m) * 2 + 1];
          if ((zk > z) != (zm > z) && x < (xm - xk) * (z - zk) / (zm - zk + 1e-9f) + xk) in = !in;
        }
        int gx = int(floorf((x - sX0) * 2)), gz = int(floorf((z - sZ0) * 2));
        if (in && gx >= 0 && gz >= 0 && gx < sW && gz < sH) surf[size_t(gz) * sW + gx] = 2;
      }
    }
    for (auto &pp : S.posts) { int gx = int(floorf((pp.x - sX0) * 2)), gz = int(floorf((pp.y - sZ0) * 2)); if (gx >= 0 && gz >= 0 && gx < sW && gz < sH && surf[size_t(gz) * sW + gx] != 1) surf[size_t(gz) * sW + gx] = 3; }   // lamp posts, poles, trees (never one that would stand in a carriageway)
    for (int gz = 0; gz < sH; gz++) for (int gx = 0; gx < sW; gx++) {
      uint8_t &c = surf[size_t(gz) * sW + gx];
      float x = sX0 + (gx + 0.5f) * 0.5f;
      bool built = S.occ[size_t(gz / 2) * S.occW + size_t(gx / 2)] == 4;
      bool canal = (fabsf(x - CANAL_X) < CANAL_W / 2 + 0.3f || fabsf(x - RIVER_X) < RIVER_W / 2 + 0.3f) && S.hillAt(x, sZ0 + (gz + 0.5f) * 0.5f) < 0.3f;
      if ((built || canal) && c != 1) c = 3;     // buildings, the sea, and the canal away from its bridges
      if (gx < 6 || gz < 6 || gx > sW - 7 || gz > sH - 7) c = 3;
    }
  }
  static simd_float4x4 toMat(const float *m) { simd_float4x4 r; for (int c = 0; c < 4; c++) r.columns[c] = simd_make_float4(m[c * 4], m[c * 4 + 1], m[c * 4 + 2], m[c * 4 + 3]); return r; }
  Script script;
  std::unordered_map<int64_t, std::vector<V3>> covers; bool coversBuilt = false; float surfGrip[4] = {1, 1, 1, 1};   // manhole covers by 4 m cell; grip under each tyre this step
  float kickT = 0, thrOffT = 9, thrOnT = 9; bool thrWas = false;   // drift help: time left on a throttle-stab kick, and how long the throttle has been off
  float leanR = 0, leanRv = 0, leanP = 0, leanPv = 0, lvx = 0, lvz = 0;   // the bodywork's roll and pitch on its springs, and last step's velocity
  CarTune tune;
  PhysCarSetup carSetup(const Car &r) const {
    // what each car is underneath: weight, torque, rev limit, which wheels are driven, how the tyres and springs are set
    static const float MASS[4] = {1260, 1560, 1520, 1410}, TORQUE[4] = {480, 660, 780, 570}, REV[4] = {8800, 7600, 7200, 7600}, GF[4] = {1.00f, 1.05f, 0.98f, 1.07f}, GR[4] = {1.13f, 1.24f, 1.13f, 1.20f}, HB[4] = {0.21f, 0.30f, 0.24f, 0.23f}, PW[4] = {0.62f, 0.76f, 0.58f, 0.72f};
    static const float SF[4] = {1.85f, 1.80f, 1.60f, 1.95f}, DAMP[4] = {0.52f, 0.58f, 0.5f, 0.56f}, ROLL[4] = {1400, 2200, 1500, 2000}; static const bool AWD[4] = {false, true, false, true};
    const CarModel &M = *r.model; int c = carSel & 3;
    PhysCarSetup s;
    s.L = M.L; s.W = M.W; s.wheelR = M.wheelR; s.wheelW = std::max(0.2f, M.tireW); s.zF = M.zF; s.zR = M.zR; s.track = M.track;
    s.mass = MASS[c]; s.torque = TORQUE[c]; s.maxRPM = REV[c]; s.gripF = GF[c]; s.gripR = GR[c]; s.suspFreqF = SF[c]; s.suspFreqR = SF[c] * 0.95f; s.suspDamp = DAMP[c]; s.antiRoll = ROLL[c]; s.awd = AWD[c];
    s.maxSteer = PERSONA[c].steerMax + 0.04f; s.hbGrip = HB[c]; s.powerGrip = PW[c];
    static const float COMH[4] = {0.46f, 0.50f, 0.49f, 0.52f}, TRAVEL[4] = {0.19f, 0.20f, 0.21f, 0.22f}, FB[4] = {0.67f, 0.68f, 0.67f, 0.69f};
    s.comH = COMH[c]; s.travel = TRAVEL[c]; s.frontBrake = FB[c];
    s.brakeTorque = s.mass * 9.81f * 1.45f * s.wheelR * 0.5f;   // brakes sized to the car: the same stop from the heavy ones as the light ones, front wheels just short of locking
    if (const char *e = getenv("NS_GR")) s.gripR *= float(atof(e));
    s.torque *= 0.88f;   // (the engines were stronger than the cars they belong to)
    // the player's tuning, a step at a time
    s.torque *= 1 + 0.10f * tune.power;
    float g = 1 + 0.045f * tune.grip; s.gripF *= g; s.gripR *= g; s.powerGrip = std::min(0.98f, s.powerGrip * g); s.hbGrip *= g;
    s.maxSteer *= 1 + 0.06f * tune.steering;
    s.suspFreqF *= 1 + 0.10f * tune.suspension; s.suspFreqR *= 1 + 0.10f * tune.suspension; s.antiRoll *= 1 + 0.18f * tune.suspension;
    applyTune(s, gar.tune[c]);   // the garage's parts and set-up, on top of whatever the standard car is
    return s;
  }
  void resetPlayer(Car &r) { phys->placeCar(spawn.x, spawn.y, spawn.z, spawnYaw); r.pos = spawn; r.yawP = spawnYaw; r.pvx = r.pvz = 0; r.yawRate = 0; r.heading = spawnYaw; r.beta = 0; r.steerS = 0; thrS = 0; combo = 0; mult = 1; comboT = 0; airT = 0; }
  void say(const char *t) { banner = t; bannerT = 2.2f; }
  void updatePlayer(Car &r, float dt) {
    const Persona &C = PERSONA[size_t(carSel) % 4];
    PlayerInput I = in;
    if (autoDrive) {   // test pilot: follows a route with the same controls a person has
      float sp = hypotf(r.pvx, r.pvz), look = 7 + sp * 0.55f;
      while (simd_distance(autoRoute.at(autoS).pos, r.pos) < look) autoS += 0.5;
      V3 to = autoRoute.at(autoS).pos - r.pos;
      float want = atan2f(to.x, to.z), err = atan2f(sinf(want - r.yawP), cosf(want - r.yawP));
      // the bend ahead sets the speed: look further the faster it is going, and be down to cornering speed before turning in
      float vmax = 34 * autoPace;
      for (float d = 0; d < 12 + sp * 2.6f; d += 4) { V3 a0 = autoRoute.at(autoS + d - 5).pos, a1 = autoRoute.at(autoS + d).pos, a2 = autoRoute.at(autoS + d + 5).pos; float h0 = atan2f(a1.x - a0.x, a1.z - a0.z), h1 = atan2f(a2.x - a1.x, a2.z - a1.z); float k = fabsf(atan2f(sinf(h1 - h0), cosf(h1 - h0))) / 5.f; float vc = sqrtf(8.5f * autoPace * autoPace / std::max(k, 0.0015f)); vmax = std::min(vmax, sqrtf(vc * vc + 2 * 7.5f * std::max(0.f, d - 6))); }
      { V3 fw = v3(sinf(r.yawP), 0, cosf(r.yawP));   // and whatever is in the way: slow to the speed of a car ahead in the same lane
        for (const Car &o : cars) { if (&o == &r || o.hidden) continue; V3 dd = o.pos - r.pos; float ah = dd.x * fw.x + dd.z * fw.z, sdw = fabsf(dd.x * fw.z - dd.z * fw.x); if (ah > 1 && ah < 8 + sp * 1.5f && sdw < 1.7f) vmax = std::min(vmax, std::max(0.f, o.v + (ah - 8) * 0.6f)); } }
      I.steer = clampf(-err * 3.2f - r.yawRate * 0.12f, -1, 1);
      I.throttle = sp < vmax - 0.5f ? 1.f : sp < vmax + 0.5f ? 0.35f : 0.f; I.brake = sp > vmax + 1.5f ? clampf((sp - vmax) * 0.25f, 0.2f, 1.f) : 0; I.handbrake = false;
      autoStuck = sp < 1.2f && time > 3 ? autoStuck + dt : std::max(0.f, autoStuck - dt * 0.5f);
      if (autoStuck > 1.5f) autoBack = 1.6f;   // nose against something: back out with the wheels turned the other way
      if (autoBack > 0) { autoBack -= dt; autoStuck = 0; I.throttle = 0; I.brake = 0.7f; I.steer = -I.steer; }
      if (getenv("NS_DEBUG")) { static float nt = 0; if (time > nt) { nt = time + 5; fprintf(stderr, "auto t %.0f v %.0f km/h target %.0f crashes %d s %.0f\n", time, sp * 3.6f, vmax * 3.6f, crashes, autoS); } }
    }
    town.testInput(I.throttle, I.brake, hypotf(r.pvx, r.pvz));
    if (mh) mh->steer(r, I, dt);   // modes: start-line hold, and the activities' test pilot
    gar.pilot(S, r.pos, r.yawP, hypotf(r.pvx, r.pvz), I.steer, I.throttle, I.brake, I.handbrake);   // (test hook NS_BAYDRIVE: drives into a tuning garage)
    if (script.on()) script.input(I, r, time, gear);   // NS_SCRIPT=<manoeuvre>: scripted test driving, measured (see struct Script)
    if (I.reset || !(std::isfinite(r.pos.x) && std::isfinite(r.pos.y) && std::isfinite(r.pos.z) && std::isfinite(r.pvx) && std::isfinite(r.pvz) && std::isfinite(r.yawP) && std::isfinite(r.yawRate)) || r.pos.y < -30) resetPlayer(r);
    V3 f = v3(sinf(r.yawP), 0, cosf(r.yawP)), sd = v3(f.z, 0, -f.x);   // sd = left of the car
    float vf = r.pvx * f.x + r.pvz * f.z, vl = r.pvx * sd.x + r.pvz * sd.z, speed = hypotf(vf, vl);
    // ---- the driver's hands and feet ----
    thrS += (I.throttle - thrS) * (1 - expf(-dt * C.throttleRate));
    float sRate = C.steerRate * (1 - 0.35f * clampf(speed / 45.f, 0, 1));
    if ((I.steer - r.steerS) * r.yawRate > 0) sRate *= 1 - std::min(0.8f, 0.26f * C.calm) * smooth01(13.f, 25.f, speed) * smooth01(0.1f, 0.35f, fabsf(r.yawRate));   // hands unwind a turn no faster than the car can follow: flicking the wheel across at speed does not throw the tail
    r.steerS += (I.steer - r.steerS) * (1 - expf(-dt * sRate * (1 + 0.12f * tune.steering)));         // +1 = full right
    // The front wheels are steered like a good driver steers them, not like a key press. At walking pace the wheel goes where it is put.
    // At speed the wheels follow the way the front of the car is actually travelling, and the driver's input is how far the tyres are
    // turned past that: full input is the angle where the tyre grips best, never the scrubbing lock beyond it. So turning in bites at
    // once, the car does not plough on at speed, and in a slide the wheels come round to point down the road by themselves.
    float bodySlip = atan2f(vl, std::max(fabsf(vf), 3.f));                      // positive: sliding to its left
    float steerMax = C.steerMax + 0.04f, w = smooth01(3.f, 15.f, speed) * (vf > 0 ? 1.f : 0.f);
    float travelL = atan2f(vl + r.model->zF * 0.85f * r.yawRate, std::max(fabsf(vf), 3.f));   // (following the nose's swing only part of the way leaves the front tyres resisting it: that is what keeps the car straight and calm)   // direction the front axle is moving, to the left of the nose
    float follow = w * clampf(0.78f + 0.22f * C.assist + 0.05f * tune.assist, 0.f, 1.f); if (getenv("NS_NOFOLLOW")) follow = 0;
    float bite = lerpf(steerMax, C.bite * (1 + 0.05f * tune.steering), w);            // radians of tyre slip that full input asks for
    float right = clampf((r.steerS * bite - travelL * follow) / steerMax, -1, 1);
    float fwdIn = thrS, brakeIn = 0;
    phys->gearbox(I.manual, I.shift, I.clutch); in.shift = 0;
    if (I.brake > 0 && I.throttle > 0.5f && vf > 8) { brakeIn = I.brake * 0.25f; }   // both pedals at once: the brake only brushes (that is the drift dab, not a stop)
    else if (I.manual) brakeIn = I.brake;   // with a gear lever the brake pedal is only ever a brake: reverse is a gear
    else if (I.brake > 0) {   // brake; from a standstill the same pedal reverses; rolling backwards with the throttle down, it brakes again
      if (vf > 1.0f) brakeIn = I.brake;
      else if (vf < -1.0f && I.throttle > 0.1f) { brakeIn = 1; fwdIn = 0; }
      else fwdIn = -I.brake;
    } else if (!I.manual && vf < -1.0f && I.throttle > 0.1f) { brakeIn = I.throttle; fwdIn = 0; }   // going backwards and asking for forwards: stop first
    float over = smooth01(0.85f, 1.25f, fabsf(r.beta)) * (vf > 3 ? 1.f : 0.f);
    if (fwdIn > 0 && !I.handbrake) { float pull = (carSel & 1) ? 0.86f : 0.62f; fwdIn *= pull + (1 - pull) * smooth01(1.5f, 17.f, vf); }        // pulling away: the power comes in as the car gathers speed, not all at once
    if (fwdIn > 0 && !I.handbrake) {   // a sensitive right foot: spinning wheels are eased back unless the driver is plainly asking for a slide
      float rs = std::max(fabsf(pcs.longSlip[2]), fabsf(pcs.longSlip[3]));
      fwdIn *= 1 - (kickT > 0 ? 0.f : C.traction) * smooth01(0.16f, 0.40f, rs) * smooth01(1.5f, 5.f, speed) * (1 - smooth01(0.08f, 0.26f, fabsf(r.beta))) * (1 - 0.9f * smooth01(0.3f, 0.7f, fabsf(I.steer)) * smooth01(6.f, 12.f, speed));
    }
    if (fwdIn > 0) fwdIn *= 1 - 0.55f * over;                                              // the driver breathes off the throttle as the angle gets silly
    fwdIn = town.throttle(fwdIn, speed);                                                   // a dry tank leaves only a crawl
    float hold = smooth01(21.f, 31.f, speed) * smooth01(0.05f, 0.2f, fabsf(r.beta)) * C.calm;   // at motorway speeds a snap of the tail is steadied before it builds (below about 80 km/h the car is left free to slide)
    {   // what each tyre is standing on: dry tarmac grips best, wet a little less, verges and grass much less, and a wet manhole cover is glass
      if (!coversBuilt) { coversBuilt = true; for (auto &ps : S.propSpots) if (ps.kind == Scene::P_MANHOLE) covers[(int64_t(floorf(ps.x / 4)) << 32) ^ uint32_t(int32_t(floorf(ps.z / 4)))].push_back(v3(ps.x, ps.y, ps.z)); }
      float g4[4];
      for (int k = 0; k < 4; k++) {
        simd_float4 wp = pWheel[k].columns[3]; uint8_t su = wp.y > 300 ? 1 : surfAt(wp.x, wp.z);   // (the test slab in the sky counts as road)
        float g = (1.07f - 0.07f * rain) * (su == 1 ? 1.f : su == 2 ? 0.96f : 0.86f * C.offroad);
        for (int ox = -1; ox <= 1 && g > 0.7f; ox++) for (int oz = -1; oz <= 1; oz++) {
          auto it = covers.find((int64_t(floorf(wp.x / 4) + ox) << 32) ^ uint32_t(int32_t(floorf(wp.z / 4) + oz)));
          if (it != covers.end()) for (const V3 &c : it->second) if (hypotf(c.x - wp.x, c.z - wp.z) < 0.42f) g *= 0.9f - 0.3f * rain;
        }
        g4[k] = g; surfGrip[k] = g;
      }
      phys->surface(g4);
    }
    float hbCap = I.handbrake ? 9.f * smooth01(0.50f, 0.85f, fabsf(r.beta)) * (vf > 3 ? 1.f : 0.f) : 0.f;   // handbrake held: the tail swings out to a drift angle and stays there; it does not go on round into a spin
    phys->yawDamp(r.beta * r.yawRate > 0 ? std::max(hbCap, I.handbrake ? 0.f : std::max(5.f * over, 0.9f * hold)) : 0.f);              // and the rotation is checked before it becomes a spin
    phys->drive(fwdIn, right, brakeIn, I.handbrake ? 1.f : 0.f);
    {   // ---- drifting made approachable ----
      // The tail is let go on purpose, three ways, and held out while the driver stays on the power:
      //  a stab of throttle with the wheel turned (the keyboard's clutch kick), a dab of brake while turning in (the weight goes
      //  forward and the rear goes light), and the handbrake as before. Once the car is sliding and the throttle is down the rear
      //  tyres keep a little less bite, so the angle stays; lift, and they bite again and the car comes straight.
      float ease = C.easy * (1 + 0.12f * tune.assist);
      // Two deliberate gestures start a slide (ordinary lifting and braking for a corner never does):
      //   a double tap of the throttle with the wheel turned, or a dab of brake while the throttle is still down.
      bool thrOn = I.throttle > 0.8f;
      if (thrOn && !thrWas) { if (thrOffT > 0.07f && thrOffT < 0.38f && thrOnT < 0.4f && fabsf(I.steer) > 0.5f && vf > 8 && vf < 45 && !I.handbrake) kickT = 0.8f; thrOnT = 0; }
      if (thrOn) { thrOnT += dt; thrOffT = 0; } else thrOffT += dt;
      thrWas = thrOn;
      if (I.brake > 0.3f && I.throttle > 0.5f && fabsf(I.steer) > 0.5f && vf > 8 && vf < 45 && !I.handbrake) kickT = 0.8f;
      kickT = std::max(0.f, kickT - dt);
      float g = 1;
      g *= 1 - std::min(0.8f, 0.72f * ease) * std::min(1.f, kickT / 0.4f);
      g *= 1 - 0.34f * ease * smooth01(0.13f, 0.30f, fabsf(r.beta)) * smooth01(0.3f, 0.8f, thrS) * (vf > 5 ? 1.f : 0.f);
      g *= 1 + C.catchGrip * smooth01(0.55f, 0.98f, fabsf(r.beta)) * (vf > 3 && !I.handbrake ? 1.f : 0.f);   // past about 50 degrees the rear tyres dig in: a big angle can be held, a spin has to be asked for
      phys->rearGrip(g);
      // The arc. A sliding car on its own carries straight on while it turns, which is true to life and no fun: the tail is out
      // but the car is still heading for the outside of the bend. Here the car is pulled sideways across its own direction of
      // travel, toward where the nose points, in proportion to the angle it is at. So a drift bends round the corner with the
      // nose leading it, tighter with more angle and more throttle, and the handbrake swings the car onto a new line instead of
      // sending it on down the old one. It adds no speed and takes none away.
      float cx = 0, cz = 0;
      if (pcs.wheelsDown >= 3 && speed > 6 && fabsf(r.beta) < 1.45f) {
        float ux = r.pvx / speed, uz = r.pvz / speed, fx = sinf(r.yawP), fz = cosf(r.yawP), dn = fx * ux + fz * uz;
        float px = fx - dn * ux, pz = fz - dn * uz;                                    // the nose's direction, less the part along the travel: length sin(angle)
        float k = smooth01(0.09f, 0.22f, fabsf(r.beta)) * smooth01(6.f, 12.f, speed) * (I.handbrake ? 9.5f : 2.0f + 5.6f * thrS) * C.easy * (getenv("NS_NOCARVE") ? 0.f : 1.f);
        cx = px * k; cz = pz * k;
      }
      phys->carve(cx, cz);
    }
    // ---- everything else that moves, then the world takes a step ----
    for (size_t i = 0; i < cars.size() && i < obst.size(); i++) {
      const Car &o = cars[i];
      if (obst[i] < 0 || o.player) continue;
      if (o.hidden) phys->moveObstacle(obst[i], 0, -200, 0, 0, dt); else phys->moveObstacle(obst[i], o.pos.x, o.pos.y + 0.62f, o.pos.z, o.yaw(), dt);
    }
    town.moveRail(*phys, dt);
    phys->step(dt);
    pcs = phys->car();
    if (gar.drive(S, carSel, dt, pcs, brakeIn, rain, surfAt(pcs.pos[0], pcs.pos[2]) != 1, v3(pcs.vel[0] - r.pvx, 0, pcs.vel[2] - r.pvz))) {}   // wear and dirt (stopping in a tuning shop's bay no longer opens the garage: it is entered from the menu)
    phys->tyreGrip(gar.grip(carSel));
    r.pos = v3(pcs.pos[0], pcs.pos[1], pcs.pos[2]);
    r.yawP = atan2f(pcs.fwd[0], pcs.fwd[2]); r.pvx = pcs.vel[0]; r.pvz = pcs.vel[2]; r.yawRate = pcs.yawRate;
    pBody = toMat(pcs.body);
    {   // weight transfer you can see: the body rolls onto its outside springs in a corner, dives under braking and squats under power
      V3 f2 = v3(pcs.fwd[0], 0, pcs.fwd[2]); float fl = std::max(1e-4f, hypotf(f2.x, f2.z)); f2 = f2 * (1 / fl); V3 l2 = v3(f2.z, 0, -f2.x);
      float ax = (pcs.vel[0] - lvx) / std::max(dt, 1e-4f), az = (pcs.vel[2] - lvz) / std::max(dt, 1e-4f); lvx = pcs.vel[0]; lvz = pcs.vel[2];
      float aL = clampf(ax * l2.x + az * l2.z, -16, 16), aF = clampf(ax * f2.x + az * f2.z, -16, 16), on = pcs.wheelsDown >= 3 ? 1.f : 0.f;
      float wantR = 0.0040f * C.lean * aL * on, wantP = -(aF < 0 ? 0.0021f : 0.0026f) * C.lean * aF * on;   // radians per m/s2: about 2.3 degrees a g of roll, 1.2 of dive, 1.5 of squat
      const float K = 62, D = 9.5f;   // a spring a little under-damped, so the body settles with one small overshoot
      leanRv += (K * (wantR - leanR) - D * leanRv) * dt; leanR = clampf(leanR + leanRv * dt, -0.09f, 0.09f);
      leanPv += (K * (wantP - leanP) - D * leanPv) * dt; leanP = clampf(leanP + leanPv * dt, -0.06f, 0.06f);
      pBody = pBody * translate(v3(0, 0.22f, 0)) * rotZm(leanR) * rotXm(leanP) * translate(v3(0, -0.22f, 0));
    }
    if (script.on()) script.log(pcs, time, dt);
    for (int k = 0; k < 4; k++) pWheel[k] = toMat(pcs.wheel[k]);
    // what the rest of the world (and the effects) see
    f = v3(sinf(r.yawP), 0, cosf(r.yawP));
    vf = r.pvx * f.x + r.pvz * f.z; speed = hypotf(r.pvx, r.pvz);
    bool fwdGoing = vf > -0.5f, grounded = pcs.wheelsDown >= 2;
    r.heading = speed > 1.5f && fwdGoing ? atan2f(r.pvx, r.pvz) : r.yawP;
    r.beta = atan2f(sinf(r.yawP - r.heading), cosf(r.yawP - r.heading));
    r.v = speed; r.lastV = speed; r.lastAcc = brakeIn > 0.1f ? -8.f : 0; r.kappa = 0;
    float spinSlip = std::max(fabsf(pcs.longSlip[2]), fabsf(pcs.longSlip[3]));
    bool burnout = spinSlip > 0.5f && speed < 6 && thrS > 0.5f;
    r.slipA = !grounded ? 0 : burnout ? 0.7f : speed > 4 ? std::min(1.15f, std::max(fabsf(r.beta), std::min(0.5f, spinSlip * 0.6f))) : 0;
    r.hit = std::max(0.f, r.hit - dt);
    // revs and gears straight from the drivetrain
    if (pcs.gear != gear) { gear = pcs.gear; shifts++; }
    rpm = clampf(pcs.rpm, 0.1f, 1);
    if (lastThr > 0.6f && I.throttle < 0.1f && rpm > 0.55f) pops += 1 + int(rnd() * 3);
    lastThr = I.throttle;
    town.drive({r.pos, r.yawP, speed, clampf(thrS * (0.35f + 0.65f * rpm), 0, 1), r.model->L / 2, r.model->W / 2}, dt);   // fuel, pumps, car wash, shop bays
    if (town.say) { say(town.say); town.say = nullptr; }
    // hits: anything that stops the car harder than its tyres could
    crashT -= dt; bannerT -= dt;
    if (pcs.impact > 0 && crashT <= 0.25f) {
      float pw = clampf(pcs.impact / 12.f, 0.2f, 1);
      combo = 0; mult = 1; crashT = 0.6f; shake = std::max(shake, pw * 0.9f); crashes++; crashPower = pw;
      if (autoDrive && getenv("NS_DEBUG")) { float nd = 1e9f; for (const Car &o : cars) if (&o != &r && !o.hidden) nd = std::min(nd, simd_distance(o.pos, r.pos)); V3 rp = autoRoute.at(autoS - (7 + speed * 0.55f)).pos; fprintf(stderr, "autocrash t %.0f at %.0f %.0f v %.0f km/h impact %.1f nearest car %.1f m, off route %.1f m, surface %d\n", time, r.pos.x, r.pos.z, speed * 3.6f, pcs.impact, nd, hypotf(rp.x - r.pos.x, rp.z - r.pos.z), int(surfAt(r.pos.x, r.pos.z))); }
      V3 at = r.pos + f * (r.model->L * 0.4f) + v3(0, 0.45f, 0);
      for (int k = 0; k < int(12 + pw * 26); k++)
        parts.push_back({at + v3(rndr(-0.5f, 0.5f), 0, rndr(-0.5f, 0.5f)), v3(rndr(-5, 5), rndr(0.5f, 5), rndr(-5, 5)), 0, rndr(0.25f, 0.6f), 0.02f, 0, 5, simd_make_float4(4.5f, rndr(1.4f, 2.6f), 0.4f, 0)});
      for (int k = 0; k < int(8 + pw * 16); k++)
        parts.push_back({at + v3(rndr(-0.6f, 0.6f), rndr(0, 0.6f), rndr(-0.6f, 0.6f)), v3(rndr(-4, 4), rndr(1, 6), rndr(-4, 4)), 0, rndr(0.6f, 1.3f), 0.03f, 0, 5, simd_make_float4(0.5f, 0.5f, 0.52f, 0)});
      for (int k = 0; k < 3; k++) parts.push_back({at, v3(rndr(-1.5f, 1.5f), rndr(0.5f, 1.6f), rndr(-1.5f, 1.5f)), 0, rndr(1.0f, 2.0f), 0.4f, 1.4f, 0, simd_make_float4(0.3f, 0.29f, 0.28f, 0.18f)});
    }
    // a hard hit on a street lamp shears it off at the base and it comes down
    if (pcs.impact > 2.5f || (pcs.impact > 0 && speed > 9)) for (auto &q : lamps) {
      if (q.loose) continue;
      V3 rel = v3(q.p.x - r.pos.x, 0, q.p.z - r.pos.z);
      if (fabsf(simd_dot(rel, f)) > r.model->L * 0.5f + 0.35f || fabsf(rel.x * f.z - rel.z * f.x) > r.model->W * 0.5f + 0.35f) continue;   // the post must be against the bodywork, not merely nearby
      q.loose = true;
      V3 vdir = speed > 1 ? v3(r.pvx, 0, r.pvz) / speed : f;
      V3 axis = v3(vdir.z, 0, -vdir.x);   // falls the way the car was going
      phys->snap(q.body, r.pvx * 0.35f, 1.2f, r.pvz * 0.35f, axis.x * 1.6f, rndr(-0.4f, 0.4f), axis.z * 1.6f);
      fallen.push_back(q.p); smashes++; crashPower = 1; score += 150; say("LAMP DOWN"); shake = std::max(shake, 0.8f);
      for (int k = 0; k < 30; k++)
        parts.push_back({q.p + v3(rndr(-0.2f, 0.2f), rndr(0.1f, 0.8f), rndr(-0.2f, 0.2f)), v3(rndr(-5, 5), rndr(1, 7), rndr(-5, 5)), 0, rndr(0.3f, 0.8f), 0.02f, 0, 5, simd_make_float4(4.5f, rndr(1.6f, 3.0f), 0.5f, 0)});
    }
    for (auto &q : lamps) if (q.loose) { float m[16], sp2; if (phys->box(q.body, m, sp2)) q.xf = toMat(m); }
    // air time
    if (pcs.wheelsDown == 0 && speed > 6 && pcs.up[1] > 0.5f) airT += dt;   // (sliding on its roof is not flying)
    else { if (airT > 0.45f && pcs.up[1] > 0.5f) { score += std::min(airT, 3.f) * 400; say(airT > 1.1f ? "HUGE AIR" : "AIR"); } airT = 0; }
    // drift score: angle x speed while it lasts; linking slides raises the multiplier; banked when straight, lost on a crash
    if (fabsf(r.beta) > 0.2f && speed > 8 && fwdGoing && grounded && crashT <= 0) { if (combo == 0 && bannerT < 1.0f) say("DRIFT"); combo += fabsf(r.beta) * speed * dt * 12 * mult; comboT = 1.3f; if (combo > 600.f * mult && mult < 5) { mult++; say(mult == 2 ? "GREAT DRIFT" : mult == 3 ? "AWESOME DRIFT" : mult == 4 ? "ULTIMATE DRIFT" : "DRIFT KING"); } }
    else if ((comboT -= dt) <= 0 && combo > 0) { score += combo; bestCombo = std::max(bestCombo, combo); if (combo > 150 && bannerT < 1.0f) say("BANKED"); combo = 0; mult = 1; }
    { static const bool pt = getenv("NS_PTRACE") != nullptr; static int fc = 0; if (pt && ++fc % 60 == 0) fprintf(stderr, "PL t=%.0f pos %.0f %.0f y %.2f v %.1f beta %.2f yawrate %.2f gear %d rpm %.2f wheels %d susp %.2f %.2f %.2f %.2f impact %.1f score %.0f\n", time, r.pos.x, r.pos.z, r.pos.y, speed, r.beta, r.yawRate, gear, rpm, pcs.wheelsDown, pcs.suspension[0], pcs.suspension[1], pcs.suspension[2], pcs.suspension[3], pcs.impact, score); }
    { // NS_HILLDRIVE=1: is the ground under the wheels the ground that is drawn? Logs, on the mountain, every jolt of the suspension, every wheel off the ground, and the gap between each tyre and the scene's surface
      static const bool hd = getenv("NS_HILLDRIVE") != nullptr; static float ps[4] = {0, 0, 0, 0}, mxJ = 0, mxGap = 0, nextT = 0, dist = 0; static int air = 0, jolts = 0, fr = 0, airAll = 0, joltAll = 0; static bool had = false;
      if (hd && S.hillAt(r.pos.x, r.pos.z) > 0.3f) {
        float j = 0; for (int k = 0; k < 4; k++) { if (had) j = std::max(j, fabsf(pcs.suspension[k] - ps[k])); ps[k] = pcs.suspension[k]; } had = true; fr++; dist += speed * dt;
        float gap = 0; for (int k = 0; k < 4; k++) { simd_float4 wp = pWheel[k].columns[3]; gap = std::max(gap, fabsf(wp.y - r.model->wheelR - S.height(wp.x, wp.z))); }
        if (0) mxGap = gap;
        { static const char *vt = getenv("NS_HILLDRIVE_T"); static float t0 = vt ? float(atof(vt)) : -1; if (t0 >= 0 && time >= t0 && time < t0 + 1.2f) fprintf(stderr, "HILLDRIVE step t=%.3f pos %.2f %.2f %.2f vel %.2f %.2f %.2f yaw %.2f impact %.2f wheels %d susp %.3f %.3f %.3f %.3f\n", time, pcs.pos[0], pcs.pos[1], pcs.pos[2], pcs.vel[0], pcs.vel[1], pcs.vel[2], r.yawP, pcs.impact, pcs.wheelsDown, pcs.suspension[0], pcs.suspension[1], pcs.suspension[2], pcs.suspension[3]); }
        static float hitT = -9; static int byCar = 0; float nd = 1e9f; for (const Car &o : cars) if (&o != &r && !o.hidden) nd = std::min(nd, simd_distance(o.pos, r.pos));
        if (nd < 7 || pcs.impact > 0.5f || surfAt(r.pos.x, r.pos.z) != 1) hitT = time;   // (touching another car or a barrier, or off the tarmac: what follows for two seconds is the crash, not the road)
        bool clean = time - hitT > 2.0f;
        if (j > 0.035f) { if (clean) { jolts++; joltAll++; } else byCar++; if (clean && joltAll <= 40) fprintf(stderr, "HILLDRIVE jolt t=%.1f at %.1f %.1f y %.2f v %.1f m/s: suspension moved %.3f m in one step (wheels down %d, nearest car %.0f m)\n", time, r.pos.x, r.pos.z, r.pos.y, speed, j, pcs.wheelsDown, std::min(nd, 999.f)); }
        if (pcs.wheelsDown < 4) { if (clean) { air++; airAll++; } else byCar++; if (clean && (airAll <= 40 || airAll % 50 == 0)) fprintf(stderr, "HILLDRIVE wheel off the ground t=%.1f at %.1f %.1f y %.2f v %.1f m/s: %d wheels down, tyre-to-surface gap %.3f m (nearest car %.0f m)\n", time, r.pos.x, r.pos.z, r.pos.y, speed, pcs.wheelsDown, gap, std::min(nd, 999.f)); }
        if (!clean) gap = 0;
        mxJ = std::max(mxJ, clean ? j : 0.f); mxGap = std::max(mxGap, gap);
        if (time > nextT) { nextT = time + 4; fprintf(stderr, "HILLDRIVE t=%.0f at %.0f %.0f y %.1f v %.0f km/h | since last: steps %d, biggest suspension step %.3f m, jolts %d, steps with a wheel up %d, biggest tyre-to-surface gap %.3f m | totals: %.0f m driven on the hill, jolts %d, wheel-up steps %d (on clean road; %d more steps during a crash or off the tarmac), crashes %d\n", time, r.pos.x, r.pos.z, r.pos.y, speed * 3.6f, fr, mxJ, jolts, air, mxGap, dist, joltAll, airAll, byCar, crashes); mxJ = mxGap = 0; jolts = air = fr = 0; }
      } else had = false;
    }
    updateProps(r, dt);
  }
  // ---- street furniture that breaks when you drive through it ----
  void placeProps() {
    RNG R(2468);
    static const uint32_t CRATE[] = {0xd8b020, 0xb02820, 0x2050a0, 0x2f7a3a, 0xe8e4dc, 0x1a1a1c}, DRUM[] = {0x2a4a7a, 0xa03020, 0x77756f, 0xd8b020, 0x2f5a35, 0xe8e4dc}, BIN[] = {0x9aa0a8, 0x8a8d90, 0xb8b4a8},
                          CONE[] = {0xff5a14, 0xff5a14, 0xff5a14, 0xe02a1a, 0x1c9a3a, 0x2a5ad0, 0xf0c010};
    for (auto &e : S.edges) {
      if (e.pts.size() < 20) continue;
      if (std::find(S.hillEdges.begin(), S.hillEdges.end(), int(&e - &S.edges[0])) != S.hillEdges.end()) continue;   // (no kerbside clutter on the mountain roads)
      for (float side : {1.f, -1.f}) for (size_t i = 5; i + 5 < e.pts.size(); i += size_t(R.irange(5, 13))) {
        const RoadSample &q = e.pts[i];
        if (bridgeY(q.x) > 0.01f || fabsf(q.x - RAIL_X) < 14) continue;
        bool atWall = R.chance(0.6f);
        float o = side * (atWall ? e.w / 2 + e.walk + 0.55f : e.w / 2 + 0.55f);
        V3 base = v3(q.x + q.tz * o, 0, q.z - q.tx * o);
        if (surfAt(base.x, base.z) == 3) continue;
        int type = atWall ? (R.chance(0.45f) ? 1 : R.chance(0.5f) ? 4 : 3) : (R.chance(0.7f) ? 0 : 2);
        int n = type == 1 ? R.irange(2, 4) : type == 0 ? R.irange(1, 3) : 1;
        Col c = type == 0 ? hex(R.pick(CONE)) : type == 1 ? hex(R.pick(CRATE)) : type == 2 ? hex(R.pick(DRUM)) : type == 3 ? hex(R.pick(BIN)) : Col{1, 1, 1};
        // one run of furniture shares a look: a row of the same cones, a stack of the same crates
        int look = type == 0 ? (R.chance(0.2f) ? 7 : R.chance(0.15f) ? 8 : -1) : type == 1 ? (R.chance(0.3f) ? 9 : -1) : type == 3 ? (R.chance(0.4f) ? 10 : -1) : type == 4 ? (R.chance(0.8f) ? 11 + R.irange(0, 4) : -1) : -1;
        if (look >= 0 && !S.props[look].count) look = -1;
        if (look == 9) c = Col{0.85f, 0.8f, 0.72f};
        for (int k = 0; k < n; k++) {
          V3 p = type == 1 ? base + v3(0, k * 0.31f, 0) : base + v3(q.tx, 0, q.tz) * (k * 0.9f);
          props.push_back({p, v3(0, 0, 0), R.range(0, 6.28f) * (type == 1 ? 0.05f : 1.f) + atan2f(q.tx, q.tz), 0, 0, 0, 0, 1, type, false, simd_make_float4(c.r, c.g, c.b, 1)});
          props.back().look = look;
        }
      }
    }
  }
  void updateProps(Car &r, float dt) {
    float carSpeed = hypotf(r.pvx, r.pvz);
    size_t n0 = props.size();
    std::vector<Prop> frags;   // new pieces are added after the loop: adding to `props` here would invalidate `q`
    for (size_t i = 0; i < n0; i++) {
      Prop &q = props[i];
      if (q.body < 0) continue;
      float m[16], speed = 0;
      if (!phys->box(q.body, m, speed)) continue;            // has never been touched
      q.xf = toMat(m);
      V3 at = v3(m[12], m[13], m[14]);
      if (!q.loose) {
        q.loose = true;
        if (simd_distance(at, r.pos) < 4.5f) { smashes++; score += 25; shake = std::max(shake, 0.2f); if (bannerT < 1.2f) say("SMASH"); }
        for (int k = 0; k < 6; k++)
          parts.push_back({at + v3(rndr(-0.2f, 0.2f), rndr(0, 0.4f), rndr(-0.2f, 0.2f)), v3(rndr(-3, 3) + r.pvx * 0.4f, rndr(1, 4), rndr(-3, 3) + r.pvz * 0.4f), 0, rndr(0.5f, 1.0f), 0.03f, 0, 5, simd_make_float4(q.tint.x * 0.9f, q.tint.y * 0.9f, q.tint.z * 0.9f, 0)});
      }
      bool shatters = (q.type == 1 || q.type == 3 || q.type == 4) && !q.frag && !q.broken;
      if (shatters && speed > 3.2f && carSpeed > 5) {
        // wood and plastic come apart: the piece is replaced by its fragments, each a body of its own
        q.broken = true;
        static const float HX[5] = {0.19f, 0.23f, 0.24f, 0.24f, 0.28f}, HY[5] = {0.3f, 0.15f, 0.44f, 0.42f, 0.45f}, HZ[5] = {0.19f, 0.17f, 0.24f, 0.24f, 0.14f};
        for (int k = 0; k < 4; k++) {
          Prop c = q;
          c.frag = true; c.scale = rndr(0.34f, 0.5f); c.hy = HY[q.type] * c.scale; c.life = rndr(6, 10);
          V3 cp = at + v3(rndr(-0.18f, 0.18f), rndr(0, 0.3f), rndr(-0.18f, 0.18f));
          c.body = phys->addBox(HX[q.type] * c.scale, HY[q.type] * c.scale, HZ[q.type] * c.scale, cp.x, cp.y, cp.z, rndr(0, 6.28f), 1.2f);
          if (c.body < 0) continue;
          phys->kick(c.body, r.pvx * 0.7f + rndr(-3, 3), rndr(1.5f, 5), r.pvz * 0.7f + rndr(-3, 3), rndr(-9, 9), rndr(-9, 9), rndr(-9, 9));
          frags.push_back(c);
        }
        for (int k = 0; k < 12; k++)
          parts.push_back({at + v3(rndr(-0.2f, 0.2f), rndr(0, 0.4f), rndr(-0.2f, 0.2f)), v3(rndr(-4, 4) + r.pvx * 0.5f, rndr(1, 5), rndr(-4, 4) + r.pvz * 0.5f), 0, rndr(0.5f, 1.1f), 0.03f, 0, 5, simd_make_float4(q.tint.x * 0.9f, q.tint.y * 0.9f, q.tint.z * 0.9f, 0)});
        phys->removeBox(q.body); q.body = -1; q.life = 0;
      }
      if (q.frag && (q.life -= dt) <= 0) { phys->removeBox(q.body); q.body = -1; }
    }
    props.erase(std::remove_if(props.begin(), props.end(), [](const Prop &q) { return q.body < 0 && (q.frag || q.broken); }), props.end());
    props.insert(props.end(), frags.begin(), frags.end());
  }
  // ---- the collision world: ground with its kerbs and hills, buildings and water as walls, posts, and a body for every prop ----
  void buildPhysics(Car &player) {
    phys.reset();   // (never two physics worlds alive at once)
    phys = std::make_unique<Physics>();
    int n = ((std::max(S.occW, S.occH) + 8) / 4 + 1) * 4;
    std::vector<float> hts(size_t(n) * n, 0.f);
    for (int z = 0; z < n; z++) for (int x = 0; x < n; x++) {
      float wx = float(sX0 + x), wz = float(sZ0 + z);
      if (x < S.occW + 2 && z < S.occH + 2) {   // the sample is a corner shared by four surface cells: its kerb height is their average
        float up = 0;
        for (float ox : {-0.25f, 0.25f}) for (float oz : {-0.25f, 0.25f}) up += surfAt(wx + ox, wz + oz) == 2 ? 0.04f : 0.f;
        hts[size_t(z) * n + x] = S.height(wx, wz) + up;
      }
    }
    std::vector<PhysBox> solids;
    auto solid = [&](int x, int z) {
      if (x < 0 || z < 0 || x >= S.occW || z >= S.occH) return false;
      float wx = sX0 + x + 0.5f, wz = sZ0 + z + 0.5f;
      bool allRoad = true;   // a metre cell is four surface cells: it is open only if every one of them is road
      for (float ox : {-0.25f, 0.25f}) for (float oz : {-0.25f, 0.25f}) if (surfAt(wx + ox, wz + oz) != 1) allRoad = false;
      if (allRoad) return false;
      return S.occ[size_t(z) * S.occW + x] == 4 || ((fabsf(wx - CANAL_X) < CANAL_W / 2 + 0.3f || fabsf(wx - RIVER_X) < RIVER_W / 2 + 0.3f) && S.hillAt(wx, wz) < 0.3f);
    };
    for (int z = 0; z < S.occH; z++) for (int x = 0; x < S.occW;) {
      if (!solid(x, z)) { x++; continue; }
      int x1 = x; while (x1 < S.occW && solid(x1, z)) x1++;
      float gy = S.height(sX0 + (x + x1) * 0.5f, sZ0 + z + 0.5f);
      solids.push_back({sX0 + (x + x1) * 0.5f, gy + 6.f, sZ0 + z + 0.5f, (x1 - x) * 0.5f, 7.f, 0.5f});
      x = x1;
    }
    crashClaim();
    if (trafficTypes().empty()) for (auto &pk : S.parking) {   // cars parked at the kerb and in the car parks (with the traffic package they are bodies that can be shunted: crash_sim.inc)
      size_t pki = size_t(&pk - &S.parking[0]);
      const CarModel &pm = trafficTypes().empty() ? S.cars[size_t(pk.w) % S.cars.size()] : S.npcCars[size_t(trafficParked(S)[pki].model)]; float c = fabsf(cosf(pk.z)), sn = fabsf(sinf(pk.z));
      if (pm.kind == TK_SCOOTER) continue;   // a parked scooter stops nobody
      solids.push_back({pk.x, S.height(pk.x, pk.y) + 0.7f, pk.y, pm.W * 0.5f * c + pm.L * 0.47f * sn, 0.7f, pm.W * 0.5f * sn + pm.L * 0.47f * c});
    }
    {   // the edge of the world: nothing to drive on beyond the map
      float x0 = float(sX0), z0 = float(sZ0), x1 = x0 + S.occW, z1 = z0 + S.occH, cx = (x0 + x1) / 2, cz = (z0 + z1) / 2;
      solids.push_back({x0 - 1, 20, cz, 1, 40, (z1 - z0) / 2 + 2}); solids.push_back({x1 + 1, 20, cz, 1, 40, (z1 - z0) / 2 + 2});
      solids.push_back({cx, 20, z0 - 1, (x1 - x0) / 2 + 2, 40, 1}); solids.push_back({cx, 20, z1 + 1, (x1 - x0) / 2 + 2, 40, 1});
    }
    for (auto &pp : S.posts) { if (surfAt(pp.x, pp.y) == 1 || crashOwns(pp.x, pp.y)) continue; float gy = S.height(pp.x, pp.y); float hr = clampf(pp.z, 0.08f, 0.35f); if (pp.z > 0.27f && pp.z < 0.31f) hr = 0.17f; /* a street tree: the trunk itself, not a pillar round it */ solids.push_back({pp.x, gy + 3.f, pp.y, hr, 3.f, hr}); }   // lamp posts, poles, tree trunks
    town.solids(solids);
    phys->buildWorld(hts, n, float(sX0), float(sZ0), 1.f, solids);
    static const float HX[5] = {0.19f, 0.23f, 0.24f, 0.24f, 0.28f}, HY[5] = {0.3f, 0.15f, 0.44f, 0.42f, 0.45f}, HZ[5] = {0.19f, 0.17f, 0.24f, 0.24f, 0.14f}, MASS[5] = {3, 7, 24, 9, 6};
    crashBuild();   // street lamps, the rest of the breakable street furniture and the parked cars: fixed or asleep until something hits them (crash_sim.inc)
    for (auto &q : props) {
      float gy = groundAt(q.p.x, q.p.z);
      q.hy = HY[q.type]; q.p.y += gy;
      q.body = phys->addBox(HX[q.type], HY[q.type], HZ[q.type], q.p.x, q.p.y + q.hy, q.p.z, q.yaw, MASS[q.type]);
    }
    obst.assign(cars.size(), -1);
    // (the other vehicles' bodies are made and moved by crash_sim.inc: they have weight)
    town.railBodies(*phys);
    phys->createCar(carSetup(player), spawn.x, spawn.y, spawn.z, spawnYaw);
    if (getenv("NS_DEBUG")) fprintf(stderr, "physics: %d x %d ground samples, %zu solid blocks, %zu props\n", n, n, solids.size(), props.size());
  }

  void playCamera(float dt, FrameData &out) {
    Car &r = cars[size_t(playerIdx)];
    float speed = hypotf(r.pvx, r.pvz);
    float want = speed > 3 ? atan2f(sinf(r.yawP) * 0.55f + r.pvx / speed * 0.45f, cosf(r.yawP) * 0.55f + r.pvz / speed * 0.45f) : r.yawP;   // between where the car points and where it is going: slides are seen from outside
    camYaw += atan2f(sinf(want - camYaw), cosf(want - camYaw)) * (1 - expf(-dt * 5));
    V3 d = v3(sinf(camYaw), 0, cosf(camYaw));
    float dist = camMode == 1 ? 4.2f : camMode == 2 ? 9.5f : 5.6f, h = camMode == 1 ? 1.15f : camMode == 2 ? 4.2f : 1.85f;   // default: close behind, a little above the roof
    V3 wantP = r.pos - d * dist + v3(0, h, 0);
    // keep the camera out of walls: pull it in until the spot is clear
    for (int k = 0; k < 6 && surfAt(wantP.x, wantP.z) == 3; k++) { dist *= 0.75f; wantP = r.pos - d * dist + v3(0, h + (5.6f - dist) * 0.35f, 0); }
    wantP.y = std::max(wantP.y, groundAt(wantP.x, wantP.z) + 1.1f);   // on a slope the ground behind the car can be higher than the car
    V3 look = r.pos + d * 3.5f + v3(0, 0.9f, 0);
    bool bad = !(std::isfinite(camPos.x) && std::isfinite(camPos.y) && std::isfinite(camPos.z) && std::isfinite(camLook.x) && std::isfinite(camLook.y) && std::isfinite(camLook.z));
    if (!(std::isfinite(wantP.x) && std::isfinite(wantP.y) && std::isfinite(wantP.z) && std::isfinite(look.x) && std::isfinite(look.y) && std::isfinite(look.z))) { wantP = spawn + v3(0, 3, -8); look = spawn; bad = true; }
    if (bad || playJump || simd_distance(camPos, wantP) > 40) { playJump = false; camPos = wantP; camLook = look; out.cut = true; } else out.cut = false;
    camPos += (wantP - camPos) * (1 - expf(-dt * 9)); camLook += (look - camLook) * (1 - expf(-dt * 12));
    shake *= expf(-dt * 4);
    out.cam.pos = camPos + v3(sinf(time * 47) * shake * 0.1f, sinf(time * 53) * shake * 0.08f, 0);
    out.cam.target = camLook;
    camFov += (60 + std::min(16.f, speed * 0.36f) - camFov) * (1 - expf(-dt * 3));
    out.cam.fovY = camFov; out.cam.roll = clampf(-r.yawRate * 0.012f, -0.03f, 0.03f);
    out.cam.focus = simd_distance(out.cam.pos, r.pos); out.cam.blur = 0.25f;
    out.timeScale = 1; timeScale = 1;
  }

  void updateCar(Car &r, float dt) {
    if (!r.npc && !r.police && !r.scripted) { if (r.stunt == 4) { updatePark(r, dt); return; } maybeStunt(r, dt); if (r.stunt == 4) { updatePark(r, dt); return; } }
    // patience: a car that has sat still for a few seconds (not for a train or a person) stops giving way and edges through
    bool pushing = r.go > 0;
    r.go -= dt;
    r.why = 0;
    float vt = planned(r);
    float fx = sinf(r.heading), fz = cosf(r.heading), f0w = r.route.at(r.s).w;
    const Car *ahead = nullptr; float gap = 1e9f;
    bool oncoming = false;
    float oncD = 1e9f, oncV = 0;   // the nearest car coming the other way: how far off, how fast
    float dodge = 0, calm01 = 1;   // calm01: how much angle the driver dares with other cars close by
    for (auto &o : cars) {
      if (&o == &r || o.hidden) continue;
      float dx = o.pos.x - r.pos.x, dz = o.pos.z - r.pos.z;
      if (fabsf(dx) > 80 || fabsf(dz) > 80) continue;
      float al = dx * fx + dz * fz, lat = dx * fz - dz * fx, d = hypotf(dx, dz);
      float hd = sinf(o.heading) * fx + cosf(o.heading) * fz;
      bool same = hd > 0.6f;
      const float ext = r.npc ? std::max(0.f, (r.model->L + o.model->L) * 0.5f - 4.7f) : 0;   // buses and trucks: every distance below is between car-sized things
      if (al > 0) al = std::max(0.01f, al - ext);
      // Look ahead along both cars' own routes: if they would meet within three seconds, one of them gives way.
      // Whoever is behind yields to the car in front; otherwise traffic yields to the patrol car and both to racers; anything
      // (nearly) stopped is an obstacle for everybody. The other car just moves over.
      if (d < 75 && !pushing && (r.v > 0.5f || o.v > 0.5f)) {
        int pr = r.npc ? 0 : r.police ? 1 : 2, po = o.npc ? 0 : o.police ? 1 : 2;
        for (float t = 0.3f; t < 3.05f; t += 0.3f) {
          Frame a = r.route.at(r.s + double(r.v * t));
          V3 pa = a.pos + a.side * (r.offset + r.latDisp), pb = o.pos;
          if (o.player) pb = o.pos + v3(o.pvx, 0, o.pvz) * t;
          else if (o.v >= 1 && o.stunt != 4 && !o.crash) { Frame b = o.route.at(o.s + double(o.v * t)); pb = b.pos + b.side * (o.offset + o.latDisp); }
          // the same car-shaped test the contact check uses (long and narrow, in this car's frame), with a margin and room for a swinging tail
          float ex = pb.x - pa.x, ez = pb.z - pa.z, pal = ex * a.tan.x + ez * a.tan.z, plat = ex * a.tan.z - ez * a.tan.x;
          float swing = (fabsf(r.beta) + fabsf(o.beta)) * 1.2f;
          if (fabsf(pal) > 4.9f + ext + swing * 0.5f || fabsf(plat) > 2.2f + swing) continue;
          // a car already at the meeting point keeps going (stopping there would block it); the one still on its way waits
          float mine = r.v * t, theirs = o.v * t;
          bool yield = o.v < 3 || (same ? al > 0 : (mine > 7 ? (theirs <= 7 || pr < po || (pr == po && &r > &o)) : (theirs <= 7 && mine > theirs + 1)));   // both nearly there: the one further away waits
          float u = clampf((t - 0.6f) / 2.4f, 0, 1);
          if (!yield && !same && t < 1.0f && theirs > 3) { vt = std::min(vt, r.v * 0.6f); r.why |= 32; }   // too late for manners: both lift
          if (!same && d < 34 && al > -3) calm01 = std::min(calm01, 0.3f);
          if (yield) { vt = std::min(vt, std::max(same && o.v >= 3 ? o.v * 0.9f : 0.f, r.v * u)); r.why |= 32; }
          if (!same && !r.npc) dodge -= (ex * a.tan.z - ez * a.tan.x >= 0 ? 1.f : -1.f) * 2.5f;
          break;
        }
      }
      float look = r.npc ? 16.f : clampf(12 + (r.v - o.v) * 1.7f, 16, 48);
      if (same && al > 0 && al < look && fabsf(lat) < (r.npc ? 2.f : 2.6f + fabsf(r.beta) * 1.5f) + al * 0.07f && al < gap) { gap = al; ahead = &o; }
      if (r.npc) {
        // give way to crossing traffic and to anything racing through
        bool crossing = fabsf(hd) <= 0.6f && al > 0 && al < 10 && fabsf(lat) < 5 && (!o.npc || &o < &r);
        bool racer = !o.npc && !same && al > -2 && al < 22 && fabsf(lat) < 4.5f && o.v > 6;
        if (!pushing && (crossing || racer)) { vt = std::min(vt, 1.0f); r.why |= 2; }
        if (!o.npc && same && al < 0 && al > -45 && fabsf(lat) < 6) r.why |= 16;   // something quick coming up behind: tuck in
        if (!pushing && !same && al > 0 && al < 7.5f && fabsf(lat) < 2.8f && (!o.npc || &o < &r)) { vt = 0; r.why |= 2; trafficBlocked(r, o, vt); }   // right in front, and it has priority: wait
      } else {
        if (d < 4.8f && al > 0) vt = std::min(vt, o.v * 0.9f + 0.5f);
        if (hd < -0.5f && al > 0 && d < 160 && fabsf(lat) < 8 + al * 0.3f && d < oncD) { oncD = d; oncV = o.v; }
        if (hd < -0.5f && al > -4 && d < 65 && fabsf(lat) < 8 + std::max(0.f, al) * 0.3f) { oncoming = true; if (d < 45) calm01 = std::min(calm01, 0.25f + 0.75f * smooth01(22, 45, d)); }
        if (fabsf(al) < 7 && fabsf(lat) < 4.4f && fabsf(lat) > 1.0f) calm01 = std::min(calm01, 0.25f);   // alongside something: keep it tidy
        if (fabsf(al) < 5.2f && fabsf(lat) < 2.4f) dodge -= (lat >= 0 ? 1.f : -1.f) * (2.4f - fabsf(lat)) * 3.5f;   // door to door: make room
      }
    }
    if (r.npc) crashBlock(r, vt);   // a wreck or a shunted parked car standing in the road (crash_sim.inc)
    if (ahead) {
      r.why |= 4;
      if (r.npc) { vt = std::min(vt, clampf((gap - (pushing ? 4.5f : 7.f)) * 1.1f, 0, r.p.vmax)); trafficBlocked(r, *ahead, vt); }
      else {
        // pull out to whichever side has more road, by a full car's width from the car ahead
        // the side is chosen once (the one we are already on, else the roomier one) and kept until the pass is over
        // Overtake only where it is safe: slow traffic on a road with room and nothing coming. Behind another racer the car
        // sits on its tail instead (a tandem), and only goes by on a clear straight when it is clearly quicker.
        // Traffic is there to be passed. The racer goes as soon as the road is wide enough and the pass will be finished before
        // anything coming the other way arrives; on an avenue there is room to go through the middle regardless.
        bool wideRoad = f0w > 10.5f;
        float passTime = (gap + 10) / std::max(3.f, r.p.vmax * 0.8f - ahead->v);
        bool oncSafe = wideRoad || oncD > 1e8f || oncD / std::max(1.f, r.v + oncV) > passTime + 0.8f;
        bool room = f0w / 2 - 1.1f > 1.9f && oncSafe;
        bool calm = fabsf(r.kLook) < 0.03f && fabsf(r.beta) < 0.3f && fabsf(ahead->beta) < 0.3f;
        if (r.passSide != 0 && !room && gap > 8) r.passSide = 0;   // something has appeared coming the other way before we are alongside: tuck back in
        bool mayPass = r.passSide != 0 || (ahead->npc || ahead->v < 4 ? room || (ahead->v < 1 && oncSafe) : room && calm && r.p.vmax > ahead->v + 2.5f);
        if (r.police && !ahead->npc && !ahead->police) mayPass = false;
        if (!mayPass) {
          float G = r.followG > 0 ? r.followG : ahead->npc ? 9.5f : 8.5f + (fabsf(r.beta) + fabsf(ahead->beta)) * 1.5f;
          vt = std::min(vt, std::max(0.f, ahead->v + (gap - G) * 1.3f));
          r.pass *= expf(-dt * 0.6f);
        } else {
        // where the car ahead sits across the road; the player follows no route, so that one is measured, not read
        float aOff = ahead->offset, aLat = ahead->latDisp;
        if (ahead->player) { aOff = r.offset + r.latDisp + simd_dot(ahead->pos - r.pos, r.route.at(r.s).side); aLat = 0; }
        if (r.passSide == 0) r.passSide = fabsf(r.offset - aOff) > 0.6f ? (r.offset > aOff ? 1.f : -1.f) : (aOff > 0 ? -1.f : 1.f);
        float wantPass = clampf(aOff + r.passSide * (3.3f + fabsf(r.beta) * 1.5f) - (r.bias + clampf(r.kS * 22.f - r.kAhead * 14.f, -1, 1) * std::max(0.f, f0w / 2 - 1.1f) * 0.55f), -5, 5);
        r.pass += (wantPass - r.pass) * (1 - expf(-dt * 2.5f));
        r.noAhead = 0;
        float clearLat = fabsf(r.offset + r.latDisp - aOff - aLat);
        if (!pushing && clearLat < 2.5f) vt = std::min(vt, ahead->v + std::max(0.f, gap - 6.5f) * 1.6f);   // close up while pulling out; once clear of its flank, go
        if (gap < 5.6f && clearLat < 2.5f) vt = std::min(vt, std::max(!pushing ? 0.f : ahead->v > 0.5f ? 2.5f : 1.2f, ahead->v * 0.8f));   // never shoves a car that is standing still
        }
      }
    } else if (!r.npc) { r.noAhead += dt; if (r.noAhead > 1.5f) r.passSide = 0; r.pass *= expf(-dt * 0.6f); if (fabsf(r.pass) < 0.05f) r.pass = 0; }
    // people in the way: brake to a stop short of them and ease around
    float pedNow = 99;
    for (auto &q : pedPos) {
      float dx = q.x - r.pos.x, dz = q.z - r.pos.z;
      if (!(fabsf(dx) <= 45 && fabsf(dz) <= 45)) continue;
      float ah = dx * fx + dz * fz, lat = dx * fz - dz * fx, stop = r.v * r.v / (2 * r.p.brake * 0.8f) + 5, hw = 1.35f + fabsf(r.beta) * 0.8f;
      if (ah < 0.5f || ah > stop || fabsf(lat) > hw) continue;
      pedNow = std::min(pedNow, sqrtf(2 * r.p.brake * 0.8f * std::max(0.f, ah - 3.2f)));
      dodge -= (lat >= 0 ? 1.f : -1.f) * 1.4f * (1 - ah / stop);
    }
    r.pedLim = std::min(pedNow, r.pedLim + 9 * dt);
    if (r.pedLim < vt) r.why |= 1;
    vt = std::min(vt, r.pedLim);
    // quick to give room, slow to drift back: repeated nudges merge into one smooth shift instead of a wiggle
    float dz = clampf(dodge, -2.5f, 2.5f);
    float dRate = dz * r.dodgeS < 0 ? 1.5f : fabsf(dz) > fabsf(r.dodgeS) ? 3.0f : 0.4f;
    r.dodgeS += (dz - r.dodgeS) * (1 - expf(-dt * dRate));
    r.hit = std::max(0.f, r.hit - dt);
    if (r.hit > 0.4f) vt = std::min(vt, r.v);   // off the throttle for a moment after contact
    vt = std::min(vt, r.capV);
    if (r.spin) vt = 0;
    if (r.stunt == 1) vt = std::min(vt, r.v);
    if (r.stunt == 2) vt = std::min(vt, r.stPhase == 1 ? 15.f : r.v);
    if (r.stunt == 3) vt = r.stPhase == 2 && r.stT < 0.32f ? 3.2f : 0;

    r.v = r.v < vt ? std::min(vt, r.v + r.p.accel * dt) : std::max(vt, r.v - r.p.brake * (ahead && gap < 10 ? 1.7f : 1.f) * dt);
    r.stall = r.v < 0.4f ? r.stall + dt : 0;
    if (r.stall > 2.5f && !(r.why & 9)) r.go = 4;
    r.s += r.v * dt;
    Frame f = r.route.at(r.s);
    r.kappa = f.k;
    float maxOff = std::max(0.f, f.w / 2 - 1.1f), target;
    float maxOffT = std::min(maxOff, std::max(0.f, r.route.at(r.s + std::max(8.f, r.v * 0.7f)).w / 2 - 1.1f));   // where the road narrows ahead, move over early
    // curvature is sampled per metre and is noisy: everything below works from distance-filtered copies
    float ka = 1 - expf(-std::max(r.v, 2.f) * dt / 6.f);
    r.kS += (f.k - r.kS) * ka;
    r.kAhead += (r.route.at(r.s + 20).k - r.kAhead) * ka;
    r.kLook += (r.route.at(r.s + std::max(6.f, r.v * 0.95f)).k - r.kLook) * ka;   // the driver sets the car up a full second before the corner
    r.kFar += (r.route.at(r.s + std::max(14.f, r.v * 2.0f)).k - r.kFar) * ka;
    if (r.npc) target = std::min(maxOffT, trafficLane(r, f) + (r.why & 16 ? 1.2f : 0));          // Japan drives on the left
    else {
      float line = clampf(r.kS * 22.f - r.kAhead * 14.f, -1, 1) * maxOff * 0.55f * r.calmS;   // outside on entry, inside at the apex (gently)
      target = clampf(line + r.bias + r.pass, -maxOffT, maxOffT);
      r.oncomingT = oncoming ? 1.0f : r.oncomingT - dt;                            // keep left a moment longer rather than snapping back
      if (r.oncomingT > 0 && r.passSide == 0) target = std::max(target, std::min(maxOffT, std::max(1.8f, maxOffT - 0.4f)));   // something is coming: over to our own side (unless committed to a pass)
      target = clampf(target + r.dodgeS, -maxOffT, maxOffT);
    }
    // one steady line: the aim point itself moves slowly, small differences are ignored, and the car crosses the road at a capped rate
    bool avoiding = fabsf(r.dodgeS) > 0.5f || (ahead && !r.npc);   // only real avoidance and overtakes move the car briskly
    if (!r.aimed) { r.targetS = target; r.aimed = true; }
    r.targetS += (target - r.targetS) * (1 - expf(-dt * (avoiding ? 2.6f : 1.1f)));
    float err = r.targetS - r.offset;
    if (fabsf(err) < 0.3f) err = 0;
    float rate = clampf(err * 1.6f, -1.7f, 1.7f) * (avoiding ? 1.5f : 1.f) + r.bump;
    r.latV += (rate - r.latV) * (1 - expf(-dt * 5));
    r.offset = clampf(r.offset + r.latV * dt, -maxOff - 0.6f, maxOff + 0.6f);
    r.bump *= expf(-dt * 3.5f);

    // ---- drift: the body's slip angle is a damped spring chasing what the corner demands ----
    // The driver turns in early (looks ahead), flicks the tail the other way first, lets the rear step out,
    // holds it on the throttle, then the car comes straight with one small correction on the way out.
    float kd = fabsf(r.kLook) > fabsf(r.kS) ? r.kLook : r.kS;
    float load = r.v * r.v * fabsf(kd) / r.p.aLat;                       // lateral demand ÷ grip
    r.calmS += (calm01 - r.calmS) * (1 - expf(-dt * (calm01 < r.calmS ? 4.f : 1.2f)));
    float want = r.npc || r.v < 6 ? 0 : (kd > 0 ? 1.f : -1.f) * r.p.driftMax * smooth01(0.6f, 1.0f, load) * r.calmS;
    // another corner coming up: keep the car sideways and link the two instead of straightening in between
    bool linked = !r.npc && r.v * r.v * fabsf(r.kFar) / r.p.aLat > 0.6f;
    float up = dt * 2.6f, down = dt * (linked ? 0.6f : 1.4f);
    r.wantS += clampf(want - r.wantS, fabsf(want) > fabsf(r.wantS) ? -up : -down, fabsf(want) > fabsf(r.wantS) ? up : down);
    r.feintCool -= dt;
    if (fabsf(r.wantS) > 0.12f && fabsf(r.beta) < 0.05f && r.feint <= 0 && r.feintCool <= 0 && !r.stunt) { r.feint = 0.3f; r.feintCool = 4; }   // the flick: tail out the wrong way first
    float tgt = r.wantS;
    if (r.feint > 0) { r.feint -= dt; tgt = -0.10f * (r.wantS > 0 ? 1.f : -1.f); }
    if (r.spin) tgt = (r.beta >= 0 ? 1.f : -1.f) * 2.5f;   // the patrol car overcooks it and goes round
    float bvMax = 2.4f;
    if (r.stunt) {
      const float TAU = 2 * PI;
      r.stT += dt;
      bool done = false;
      if (r.stunt == 1) { tgt = r.stSign * TAU; bvMax = 4.4f; done = fabsf(r.beta) > TAU - 0.22f; }
      else if (r.stunt == 2) {
        bvMax = 3.8f;
        if (r.stPhase == 0) { tgt = r.stSign * PI; if (fabsf(r.beta) > PI - 0.15f) { r.stPhase = 1; r.stT = 0; } }
        else if (r.stPhase == 1) { tgt = r.stSign * PI; if (r.stT > 2.3f || fabsf(r.kLook) > 0.02f || ahead) r.stPhase = 2; }   // flat out backwards
        else { tgt = r.stSign * TAU; done = fabsf(r.beta) > TAU - 0.22f; }
      } else if (r.stunt == 3) {
        bvMax = 3.0f;
        if (r.stPhase == 0) { tgt = 0; if (r.v < 0.3f) { r.stPhase = 1; r.stT = 0; show.active = true; show.pos = r.pos; show.tan = r.dir(); show.half = (f.w + 1) / 2; audience(r.pos); } }
        else if (r.stPhase == 1) { tgt = 0.06f * sinf(r.stT * 11); if (r.stT > 6.2f) { r.stPhase = 2; r.stT = 0; show.scatter = 1.3f; show.active = false; } }   // sat on the brakes, rears lit up, crowd closing in
        else { tgt = 0; done = r.stT > 1.5f; }   // a blip of throttle, the car jumps a metre, everybody runs; then it is gone
        if (done) show.cool = rndr(35, 60);
      }
      if (done) { r.beta -= TAU * roundf(r.beta / TAU); r.betaV *= 0.25f; r.wantS = 0; r.stunt = 0; r.stPhase = 0; r.stCool = rndr(14, 28); tgt = 0; }
    }
    r.slipA = r.stunt == 3 && r.stPhase >= 1 ? 1.f : r.stunt ? fabsf(sinf(r.beta)) : fabsf(r.beta);
    bool exiting = fabsf(tgt) < fabsf(r.beta);
    float w0 = exiting ? 3.6f : 4.8f, zeta = exiting ? 0.8f : 0.86f;   // snaps in with a little overshoot, one clear counter-swing on the way out
    r.betaV += (w0 * w0 * (tgt - r.beta) - 2 * zeta * w0 * r.betaV) * dt;
    r.betaV = clampf(r.betaV, -bvMax, bvMax);
    float bMax = r.stunt ? 14.f : r.spin ? 2.6f : 1.05f;
    r.beta = clampf(r.beta + r.betaV * dt, -bMax, bMax);
    float sb = sinf(r.beta);
    r.v = std::max(0.f, r.v - (r.spin ? 9.f : 4.5f) * sb * sb * dt);                      // sliding tyres scrub speed

    // a sliding car runs wide: the whole car drifts toward the outside of the corner as the angle builds
    r.slide += (clampf((r.stunt ? sinf(r.beta) * 0.5f : r.beta) * 1.4f, -1.5f, 1.5f) * r.calmS - r.slide) * (1 - expf(-dt * 3));
    float lateral = clampf(r.offset - r.slide, -maxOff - 0.9f, maxOff + 0.9f);
    V3 path = f.pos + f.side * lateral;
    r.heading = atan2f(f.tan.x, f.tan.z) + atan2f(r.latV, std::max(r.v, 9.f)) * 0.8f * smooth01(1, 7, r.v);   // the nose points the way the car is moving across the road (left is positive for both)   // no wriggling at a crawl
    // the nose stays near the line while the tail swings wide
    V3 T = r.dir(), Fb = r.fwd();
    r.pos = path + (T - Fb) * (0.85f * r.model->zF);   // pivots about the front axle: the rear does the swinging
    {
      const CarModel &M = *r.model;
      V3 Fw = r.fwd(), Sd = v3(Fw.z, 0, -Fw.x);
      // every corner of the car stays on the carriageway, however far the tail is out
      float lim = f.w / 2 + 0.3f, over = 0, under = 0;
      for (float cz : {M.L / 2, -M.L / 2}) for (float cx : {M.W / 2, -M.W / 2}) {
        float lat = simd_dot(r.pos + Fw * cz + Sd * cx - f.pos, f.side);
        over = std::max(over, lat - lim); under = std::max(under, -lat - lim);
      }
      r.pos += f.side * (under - over);
      r.latDisp = simd_dot(r.pos - f.pos, f.side) - r.offset;
      // the car sits on its four wheels: height and pitch from the road under each axle, roll from side to side
      float yF = S.height(r.pos.x + Fw.x * M.zF, r.pos.z + Fw.z * M.zF), yR = S.height(r.pos.x + Fw.x * M.zR, r.pos.z + Fw.z * M.zR);
      r.pos.y = yR + (yF - yR) * (-M.zR) / (M.zF - M.zR);
      r.pitch = -atan2f(yF - yR, M.zF - M.zR);
      r.rollGeo = atan2f(S.height(r.pos.x + Sd.x * M.track, r.pos.z + Sd.z * M.track) - S.height(r.pos.x - Sd.x * M.track, r.pos.z - Sd.z * M.track), 2 * M.track);
      // the body rides the bumps on its springs: it lags the wheels, compresses into a rise and floats over a crest
      if (fabsf(r.bodyY - r.pos.y) > 0.5f) { r.bodyY = r.pos.y; r.heaveV = 0; }
      r.heaveV += (300.f * (r.pos.y - r.bodyY) - 36.f * r.heaveV) * dt;   // stiff and fully damped: follows the road, no bobbing
      r.bodyY += r.heaveV * dt;
      r.heave = clampf(r.bodyY - r.pos.y, -0.012f, 0.022f);   // the body may float up over a crest but never drops onto its wheels
    }
    // front wheels point where the car is going: counter-steer against the slide
    float wantSteer = clampf(atanf((r.model->zF - r.model->zR) * f.k) - atan2f(sinf(r.beta), cosf(r.beta)) * 0.92f, -0.5f, 0.5f);   // full lock, but the tyre stays inside the wing
    r.steer += (wantSteer - r.steer) * (1 - expf(-dt * 14));
    r.spinF = fmodf(r.spinF + r.v * dt / r.model->wheelR, 2 * PI); r.spinR = fmodf(r.spinR, 2 * PI);   // (wrapped: after hours a bare sum turns in visible steps)
    r.spinR += (r.v * (1 + std::min(1.6f, r.slipA * 2.4f)) + (r.stunt == 3 && r.stPhase >= 1 ? 26.f : 0.f)) * dt / r.model->wheelR;   // rears spin up in the slide
    r.rollKick *= expf(-dt * 5);
    r.roll = lerpf(r.roll, clampf(-f.k * r.v * r.v * 0.008f - r.beta * 0.075f, -0.045f, 0.045f), 1 - expf(-dt * 3.2f));   // settles onto the outside springs once and stays there   // leans hard onto the outside springs
    float acc = (r.v - r.lastV) / std::max(dt, 1e-3f);
    r.lastV = r.v;
    if (!r.npc && acc < -4 && r.lastAcc > -1 && r.v > 15 && r.model->type != 3) r.pop = rndr(0.12f, 0.3f);
    r.lastAcc = acc;
    r.squat = lerpf(r.squat, clampf(-acc * 0.0045f, -0.016f, 0.018f), 1 - expf(-dt * 3.5f));   // dives on the brakes and as it is thrown in, sits back under power
    // NS_TRACE=n records car n every frame: time, speed, target speed, lane offset, travel heading, slip, wanted slip, load, contact, x, z
    static const char *tr = getenv("NS_TRACE");
    static const long trI = tr ? strtol(tr, nullptr, 10) : -1;
    if (trI >= 0 && size_t(trI) < cars.size() && &r == &cars[size_t(trI)]) fprintf(stderr, "TR %.3f %.2f %.2f %.3f %.4f %.4f %.3f %.2f %.2f %.2f %.2f %.3f %.3f %.3f %.3f %d %.3f\n", time, r.v, vt, r.offset, r.heading, r.beta, want, load, r.hit, r.pos.x, r.pos.z, target, r.pass, r.dodgeS, r.slide, int(oncoming), maxOff);
  }

  // ---- showing off: when the road ahead is straight and empty a racer throws in a trick ----
  void maybeStunt(Car &r, float dt) {
    static const char *forceEnv = getenv("NS_STUNT");
    int force = forceEnv && &r == &cars[0] ? atoi(forceEnv) : 0;
    r.stCool -= dt;
    if (r.stunt || r.hit > 0) return;
    bool chased = policeIdx >= 0 && chase.state == 1 && chase.target >= 0 && &r == &cars[size_t(chase.target)];
    // drift parking: a 180 on the handbrake, sliding sideways into the one gap between two cars parked at the kerb.
    // With the police behind it is only tried when they are well back or still round the corner, so they never see it.
    V3 T = r.dir();
    for (size_t bi = 0; bi < S.bays.size(); bi++) {
      const Scene::Bay &B = S.bays[bi];
      V3 E = v3(B.x - B.nx * B.lat, 0, B.z - B.nz * B.lat), N = v3(B.nx, 0, B.nz);
      float dx = E.x - r.pos.x, dz = E.z - r.pos.z, al = dx * T.x + dz * T.z, lat = dx * T.z - dz * T.x;
      if (al < 19 || al > 23.5f || fabsf(lat) > B.lat || fabsf(T.x * B.tx + T.z * B.tz) < 0.96f) continue;
      if (r.lotSeen == int(bi) && time - r.lotT < 20) continue;
      r.lotSeen = int(bi); r.lotT = time;
      if (chased) {
        const Car &P = cars[size_t(policeIdx)];
        bool far = float(r.s - P.s) > 30, corner = simd_dot(P.dir(), T) < 0.75f && simd_distance(P.pos, r.pos) > 22;   // round the corner AND not right behind
        if (!far && !corner) continue;
      } else if (!(force == 4 || (!force && r.stCool <= 0 && rnd() < 0.4f))) continue;   // (not straight after another stunt)
      if (r.v < 8 || r.v > 27 || fabsf(r.beta) > 0.5f) continue;
      bool busy = false;
      for (auto &o : cars) {
        if (&o == &r || o.hidden || o.police) continue;
        float d = simd_distance(o.pos, r.pos);
        if (d < 28 || (d < 85 && simd_dot(o.dir(), T) < -0.5f && simd_dot(o.pos - r.pos, T) > 0)) busy = true;   // nobody near, nothing coming
      }
      if (busy) continue;
      // leg 1: settle onto a line a car's width out from the parked cars, easing down to handbrake speed
      V3 G = v3(B.x, 0, B.z), Q0 = G - T * 5.f - N * 2.7f;
      r.stP[0] = r.pos; r.stP[1] = r.pos + T * 6.5f; r.stP[2] = Q0 - T * 6.5f; r.stP[3] = Q0;
      r.stunt = 4; r.stPhase = 0; r.stU = 0; r.stT = 0; r.stV0 = std::min(r.v, 15.f); r.stYaw = atan2f(T.x, T.z);
      r.stSign = T.x * N.z - T.z * N.x > 0 ? -1.f : 1.f;   // which way the nose turns to face the kerb
      r.stExit = r.s + double(al) + 0.4;
      r.stHide = chased;
      parkLeg(r, r.stP[0], r.stP[1], r.stP[2], r.stP[3]);
      if (chased) { chase.state = 3; chase.held = 0; Car &P = cars[size_t(policeIdx)]; P.capV = 1e9f; P.followG = 0; }
      if (!locked && (chased || int(&r - &cars[0]) == car || rnd() < 0.6f)) { cut(int(&r - &cars[0]), rnd() < 0.6f ? "bay" : "chaseHigh"); duration = 9; eventCool = std::max(eventCool, 12.f); }
      if (getenv("NS_STATS")) fprintf(stderr, "STUNT t=%.1f racer %d drift-parks%s\n", time, int(&r - &cars[0]), chased ? " (hiding from the police)" : "");
      return;
    }
    if (r.stCool > 0 && !(force && force != 4 && r.stCool < 20)) return;
    if (force == 4) return;
    // an empty straight
    if (r.v < 14 || fabsf(r.beta) > 0.08f || fabsf(r.kS) > 0.008f || fabsf(r.kLook) > 0.008f || fabsf(r.kFar) > 0.008f || r.passSide != 0) return;
    for (float d : {55.f, 75.f, 95.f}) if (fabsf(r.route.at(r.s + d).k) > 0.012f) return;
    if (S.height(r.pos.x, r.pos.z) > 0.01f || fabsf(r.pos.x - RAIL_X) < 45 || simd_distance(r.pos, scramble) < scrambleR + 35) return;
    for (auto &o : cars) if (&o != &r && !o.hidden && simd_distance(o.pos, r.pos) < 27) return;
    if (!force && rnd() > dt * 0.9f) return;
    Frame f = r.route.at(r.s);
    // a burnout needs an audience and a clear stretch of street, not a junction; when the place is right it is the first choice
    int crowd = 0;
    V3 spot = r.pos + r.dir() * 14.f;
    for (auto &pd : peds) {   // (everyone on the nearby pavements, whether or not the camera is on them yet)
      if (pd.agent || pd.stander >= 0) continue;
      const NetEdge &pe = S.edges[size_t(pd.edge)];
      const RoadSample &a = pe.pts[std::min(pe.pts.size() - 2, size_t(std::max(0.f, pd.s)))];
      float o = pd.side * (pe.w / 2 + 0.35f + pd.lane);
      if (hypotf(a.x + a.tz * o - spot.x, a.z - a.tx * o - spot.z) < 27) crowd++;
    }
    bool junction = false;
    for (auto &n : S.nodes) if (hypotf(n.x - r.pos.x, n.z - r.pos.z) < n.r + 20) junction = true;
    bool canShow = !show.active && (show.cool <= 0 || force) && f.w >= 9 && chase.state == 0 && !junction;
    for (auto &o : cars) if (o.stunt == 3) canShow = false;   // one show at a time, counting a car still braking for its own
    if (getenv("NS_STUNTDBG")) fprintf(stderr, "SD t=%.1f active %d cool %.0f w %.1f chased %d crowd %d junction %d\n", time, int(show.active), show.cool, f.w, int(chased), crowd, int(junction));
    if (chased && !force) return;   // no showing off with the police on its tail
    float k = rnd();
    int pick = force ? force : canShow && k < 0.7f ? 3 : rnd() < 0.6f ? 1 : 2;
    if (pick == 3 && !canShow) return;
    r.stunt = pick; r.stPhase = 0; r.stT = 0; r.stSign = rnd() < 0.5f ? 1.f : -1.f; r.stCool = 30;
    int idx = int(&r - &cars[0]);
    if (pick == 3 && !locked && chase.state == 0) { cut(idx, rnd() < 0.5f ? "wide" : "chaseHigh"); duration = 11; eventCool = std::max(eventCool, 14.f); }
    if (getenv("NS_STATS")) fprintf(stderr, "STUNT t=%.1f racer %d %s\n", time, idx, pick == 1 ? "360 spin" : pick == 2 ? "reverse entry and J-turn" : "burnout for a crowd");
  }
  // word gets round: people come out of the shops and bars on both sides to watch
  void audience(V3 at) {
    int be = -1; size_t bi = 0; float bd = 1e9f;
    for (size_t ei = 0; ei < S.edges.size(); ei++) for (size_t i = 2; i + 2 < S.edges[ei].pts.size(); i += 2) {
      float d = hypotf(S.edges[ei].pts[i].x - at.x, S.edges[ei].pts[i].z - at.z);
      if (d < bd) { bd = d; be = int(ei); bi = i; }
    }
    if (be < 0 || bd > 12) return;
    const NetEdge &e = S.edges[size_t(be)];
    static const uint32_t COATS[] = {0x1b1d22, 0x2a2f3a, 0x5a1a1a, 0x1f3a5a, 0xd8d4cc, 0x6a5a40, 0xb04060, 0xa33a3a, 0x3a6ea5, 0xf2f2ee, 0xd9a441, 0x5b4a8a};
    for (int k = 0; k < 11; k++) {
      Ped p;
      p.edge = be; p.side = k % 2 ? 1.f : -1.f;
      p.s = clampf(float(bi) + rndr(-15, 17), 3, float(e.pts.size()) - 4);
      p.lane = std::max(0.4f, e.walk - 0.5f - rnd() * 0.9f);
      p.v = 0; p.fan = true; p.temp = 40;
      const RoadSample &q = e.pts[size_t(p.s)];
      p.face = atan2f(-q.tz * p.side, q.tx * p.side);
      Col c = hex(COATS[int(rnd() * 12) % 12]);
      p.tint = simd_make_float4(c.r, c.g, c.b, 1); p.legTint = simd_make_float4(0.02f, 0.02f, 0.03f, 1); p.umbTint = simd_make_float4(0.9f, 0.93f, 0.95f, 1);
      p.look = int(rnd() * 4) % 4; p.cyc = rnd(); p.body = int(rnd() * 3) % 3; p.h = rndr(0.94f, 1.06f); p.phase = rndr(0, 6.28f); p.umb = rnd() < 0.5f;
      if (!S.walkers.empty() && rnd() < 0.45f) p.walker = int(rnd() * float(S.walkers.size())) % int(S.walkers.size());
      if (crowd::ready()) { crowd::spawn(p.an, uint32_t(rnd() * 1e6f), crowd::K_AUDIENCE); p.h = p.an.scale; }
      peds.push_back(p);
    }
  }
  static V3 bez(const V3 *P, float u) { float w = 1 - u; return P[0] * (w * w * w) + P[1] * (3 * w * w * u) + P[2] * (3 * w * u * u) + P[3] * (u * u * u); }
  static V3 bezTan(const V3 *P, float u) { float w = 1 - u; return (P[1] - P[0]) * (3 * w * w) + (P[2] - P[1]) * (6 * w * u) + (P[3] - P[2]) * (3 * u * u); }

  // Handbrake parallel park, the way stunt drivers do it: run straight past the first parked car about a car's width out,
  // then full lock toward the kerb and the handbrake as the nose reaches the gap. The front tyres bite and become the pivot,
  // the tail swings right round, and the slide carries the car into the space in one move, facing back the way it came.
  void parkLeg(Car &r, V3 p0, V3 p1, V3 p2, V3 p3) {
    r.stP[0] = p0; r.stP[1] = p1; r.stP[2] = p2; r.stP[3] = p3;
    r.stLen = 0; V3 pp = p0;
    for (int k = 1; k <= 24; k++) { V3 q = bez(r.stP, k / 24.f); r.stLen += simd_distance(pp, q); pp = q; }
    r.stU = 0;
  }
  void updatePark(Car &r, float dt) {
    const CarModel &M = *r.model;
    const Scene::Bay &B = S.bays[size_t(r.lotSeen)];
    V3 N = v3(B.nx, 0, B.nz), T0 = v3(sinf(r.stYaw), 0, cosf(r.stYaw)), G = v3(B.x, 0, B.z);
    const float VH = 10.5f;   // about 38 km/h when the handbrake goes on
    float spd = 0, yaw = r.stYaw, smoke = 0;
    r.stT += dt;
    if (r.stPhase == 0) {            // the run-in: straight, steady, close to the parked cars
      float v1 = std::min(r.stV0, VH);
      spd = r.stV0 + (v1 - r.stV0) * smooth01(0, 1, r.stU);
      r.stU = std::min(1.f, r.stU + spd * dt / r.stLen);
      if (r.stU >= 1) { r.stPhase = 1; r.stV0 = v1; parkLeg(r, r.stP[3], r.stP[3] + T0 * 3.2f, G - N * 1.2f - T0 * 0.3f, G); }
    } else if (r.stPhase == 1) {     // lock and handbrake: one slide, 180 degrees, straight into the space
      spd = std::max(0.5f, r.stV0 * sqrtf(std::max(0.f, 1 - r.stU)));
      r.stU = std::min(1.f, r.stU + spd * dt / r.stLen);
      yaw += r.stSign * PI * smooth01(0, 1, r.stU);
      smoke = 1;
      if (r.stU >= 0.995f) { r.stU = 1; r.stPhase = 2; r.stT = 0; spd = 0; if (r.stHide) r.dark = true; }
    } else if (r.stPhase == 2) {     // parked, facing back the way it came
      yaw += r.stSign * PI;
      bool policeNear = r.stHide && chase.state == 3 && policeIdx >= 0 && simd_distance(cars[size_t(policeIdx)].pos, r.pos) < 60;
      bool clear = true;
      for (auto &o : cars) if (&o != &r && !o.hidden && simd_distance(o.pos, r.pos) < 22 && o.v > 2) clear = false;   // wait for a gap in the traffic
      if (r.stT > 2.6f && !(policeNear && r.stT < 13) && (clear || r.stT > 16)) {
        // out again: front wheels on full lock, rears spinning, the tail swings out round the nose until the car points up the road
        r.stPhase = 3; r.dark = false;
        parkLeg(r, G, G - T0 * 0.9f - N * 0.9f, G - T0 * 0.8f - N * 2.2f, G + T0 * 0.4f - N * 2.9f);
      }
    } else {
      spd = 1.8f + 3.6f * r.stU;
      r.stU = std::min(1.f, r.stU + spd * dt / r.stLen);
      yaw += r.stSign * PI * (1 - smooth01(0, 0.92f, r.stU));
      smoke = 1;
    }
    float uu = r.stU;
    V3 p = r.stPhase == 2 ? G : bez(r.stP, uu), tn = bezTan(r.stP, std::clamp(uu, 0.03f, 0.97f));
    r.heading = atan2f(tn.x, tn.z);
    r.beta = atan2f(sinf(yaw - r.heading), cosf(yaw - r.heading));
    if (r.stPhase == 2) { r.heading = yaw; r.beta = 0; }
    r.betaV = 0; r.slipA = smoke;
    r.pos = v3(p.x, bridgeY(p.x), p.z);
    r.v = spd; r.lastV = spd; r.lastAcc = r.stPhase <= 1 ? -5.f : 0; r.kappa = 0;
    r.pitch = 0; r.rollGeo = 0; r.heave = 0; r.bodyY = r.pos.y; r.heaveV = 0; r.squat = 0;
    r.roll += (clampf(-sinf(r.beta) * 0.05f, -0.045f, 0.045f) - r.roll) * (1 - expf(-dt * 4));
    float lock = r.stPhase == 1 ? 0.5f * r.stSign * (1 - smooth01(0.7f, 1, r.stU)) : r.stPhase == 3 ? -0.5f * r.stSign * (1 - smooth01(0.7f, 1, r.stU)) : 0;   // into the kerb going in, away from it coming out
    r.steer += (lock - r.steer) * (1 - expf(-dt * 14));
    r.spinF = fmodf(r.spinF + spd * dt / M.wheelR, 2 * PI); r.spinR = fmodf(r.spinR, 2 * PI);
    r.spinR += (r.stPhase == 1 ? 0.f : r.stPhase == 3 ? spd + 14.f : spd) * dt / M.wheelR;   // rears locked on the handbrake going in, spinning coming out
    r.stall = 0; r.why = 0; r.hit = std::max(0.f, r.hit - dt); r.bump = 0;   // (a shove taken while parked is not saved up for later)
    if (r.stPhase == 3 && r.stU >= 1) {   // back on the route
      Frame fe = r.route.at(r.stExit);
      r.s = r.stExit; r.offset = simd_dot(r.pos - fe.pos, fe.side); r.targetS = r.offset; r.latV = 0; r.slide = 0; r.latDisp = 0; r.pass = 0; r.passSide = 0; r.dodgeS = 0;
      r.beta = 0; r.wantS = 0; r.kS = r.kAhead = r.kLook = r.kFar = fe.k; r.heading = atan2f(fe.tan.x, fe.tan.z);
      r.stunt = 0; r.stPhase = 0; r.stCool = rndr(14, 28); r.slipA = 0;
    }
  }

  // ---- contact between cars: sparks, a shove, a wobble ----
  void collisions() {
    for (size_t i = 0; i < cars.size(); i++) for (size_t j = i + 1; j < cars.size(); j++) {
      Car &a = cars[i], &b = cars[j];
      if ((a.npc && b.npc) || a.hit > 0 || b.hit > 0) continue;
      if (phys && (a.player || b.player || a.crash || b.crash)) continue;   // real bodies meet in the physics (crash_sim.inc)
      V3 rel = b.pos - a.pos;
      if (fabsf(rel.x) > 6 || fabsf(rel.z) > 6) continue;
      V3 Fa = a.fwd(), Sa = v3(Fa.z, 0, -Fa.x);
      float al = simd_dot(rel, Fa), lat = simd_dot(rel, Sa);
      if (fabsf(al) > (a.model->L + b.model->L) * 0.46f || fabsf(lat) > (a.model->W + b.model->W) * 0.47f) continue;
      float closing = simd_length(a.dir() * a.v - b.dir() * b.v);
      float sg = lat >= 0 ? 1.f : -1.f, same = simd_dot(a.dir(), b.dir()) >= 0 ? 1.f : -1.f;
      if (a.player || b.player) {
        Car &P = a.player ? a : b; const Car &O = a.player ? b : a;
        V3 n = simd_normalize(v3(P.pos.x - O.pos.x, 0, P.pos.z - O.pos.z) + v3(1e-4f, 0, 0));
        V3 vrel = v3(P.pvx, 0, P.pvz) - O.dir() * O.v;
        float vn = simd_dot(vrel, n);
        if (vn < 0) { P.pvx -= n.x * vn * 1.4f; P.pvz -= n.z * vn * 1.4f; }
        P.pvx += n.x * 1.5f; P.pvz += n.z * 1.5f; P.yawRate += sg * 0.6f;
        if (closing >= 6.f) { if (crashT <= 0.3f) { crashes++; crashPower = clampf(closing / 20.f, 0.2f, 1); } combo = 0; mult = 1; crashT = 0.6f; }   // a scrape does not cost the combo
        shake = std::max(shake, closing >= 6.f ? std::min(0.8f, closing * 0.08f) : closing * 0.02f);
      }
      if (closing < 6.f) {   // a slow nudge: ease apart, no drama
        a.bump -= sg * 0.8f; b.bump += sg * 0.8f * same; a.hit = b.hit = 0.25f;
        continue;
      }
      if (getenv("NS_STATS")) fprintf(stderr, "HIT t=%.1f %s%zu v%.1f  %s%zu v%.1f  along %.1f lat %.1f headingdot %.2f beta %.2f %.2f\n", time, a.npc ? "npc" : "racer", i, a.v, b.npc ? "npc" : "racer", j, b.v, al, lat, simd_dot(a.dir(), b.dir()), a.beta, b.beta);
      a.bump -= sg * 2.6f; b.bump += sg * 2.6f * same;
      if (fabsf(al) > fabsf(lat) * 2.2f) { Car &rear = al > 0 ? a : b, &front = al > 0 ? b : a; if (same > 0) { rear.v = std::max(std::min(rear.v, front.v * 0.8f), rear.v - 4.f); front.v += 1.0f; } else { a.v *= 0.7f; b.v *= 0.7f; } }   // shunt from behind, or head-on: both lose speed
      else { a.v *= 0.88f; b.v *= 0.88f; }
      a.betaV -= sg * 0.9f; b.betaV += sg * 0.9f * same;
      a.rollKick = -sg * 0.05f; b.rollKick = sg * 0.05f;
      a.hit = b.hit = 0.9f;
      if (int(i) == car || int(j) == car) shake = 0.7f;
      V3 at = a.pos + rel * 0.5f + v3(0, 0.45f, 0), carry = (a.dir() * a.v + b.dir() * b.v) * 0.3f;
      int n = 22 + int(std::min(30.f, closing * 2));
      for (int k = 0; k < n; k++)
        parts.push_back({at + v3(rndr(-0.3f, 0.3f), rndr(-0.2f, 0.2f), rndr(-0.3f, 0.3f)), carry + v3(rndr(-5, 5), rndr(0.5f, 5.5f), rndr(-5, 5)), 0, rndr(0.25f, 0.7f), 0.02f, 0, 5,
                         simd_make_float4(4.5f, rndr(1.4f, 2.6f), 0.4f, 0)});
      for (int k = 0; k < 5; k++)
        parts.push_back({at, carry * 0.5f + v3(rndr(-1, 1), rndr(0.4f, 1.4f), rndr(-1, 1)), 0, rndr(0.8f, 1.6f), 0.3f, 1.2f, 0, simd_make_float4(0.22f, 0.21f, 0.2f, 0.16f)});
    }
  }

  // ---- is a car about to run through this spot? ----
  bool threat(V3 pos, int id, bool wide, V3 &flee, float &urg, V3 home = v3(0, 0, 0)) const {
    urg = 0;
    for (auto &c : cars) {
      float veff = c.stall > 1.5f && (c.why & 1) ? 3.f : c.v;   // a car held up by people nudges them out of the way
      if (!(veff >= 2.5f) || !std::isfinite(c.heading) || !std::isfinite(c.pos.x)) continue;
      V3 rel = pos - c.pos;
      if (fabsf(S.height(pos.x, pos.z) - c.pos.y) > 3.5f) continue;   // a car on the hillside above is no danger to people in the street below (callers pass positions without a height)
      float reach = veff * 1.3f + 5;
      if (fabsf(rel.x) > reach + 3 || fabsf(rel.z) > reach + 3) continue;
      V3 T = c.dir();
      if (c.player && hypotf(c.pvx, c.pvz) > 1) T = simd_normalize(v3(c.pvx, 0, c.pvz));   // the way the player's car is really going (backwards, sideways)
      V3 Sd = v3(T.z, 0, -T.x);
      float ah = simd_dot(rel, T), lat = simd_dot(rel, Sd);
      float halfw = 1.6f + std::min(1.1f, c.slipA) * 2.6f + (wide ? 0.9f + std::max(0.f, ah) * 0.05f : 0);
      if (ah < -2 || ah > reach || fabsf(lat) > halfw) continue;
      float u = 0.35f + 0.65f * (1 - std::max(0.f, ah) / reach);
      if (u > urg) {
        urg = u;
        // out of the car's path by the shortest way: square to its line, toward the side they are already on. Someone right in
        // its path makes for their own pavement, or failing that whichever side their feet say (never along the car's line)
        float sg = lat > 0.45f ? 1.f : lat < -0.45f ? -1.f : 0.f;
        if (sg == 0) { float hs = simd_dot(home, Sd); sg = fabsf(hs) > 0.15f ? (hs > 0 ? 1.f : -1.f) : ((uint32_t(id) * 2654435761u >> 16) & 1) ? 1.f : -1.f; }
        flee = Sd * sg;
      }
    }
    return urg > 0;
  }

  // ---- director ----
  void cut(int carIndex = -1, const std::string &k = "") {
    if (!inSeq) { seq.clear(); seqI = 0; }   // anything else that cuts (an event, a fresh pick) ends the sequence
    if (carIndex < 0) carIndex = chase.state == 1 && rnd() < 0.7f ? chase.target : (car + 1 + int(rnd() * float(nRacers - 1))) % nRacers;
    if (carIndex >= nRacers) carIndex = 0;   // only the drifters are filmed
    car = carIndex;
    static const char *MENU[] = {"chase", "chase", "chase", "chaseHigh", "low", "low", "low", "wide", "heli", "front", "front", "side", "side", "trackside", "trackside", "trackside", "orbit", "orbit", "crane"};
    kind = k.empty() ? MENU[int(rnd() * 19) % 19] : k;
    orbitA = rnd() * 6.28f;
    if (k.empty() && chase.state == 1 && car == chase.target) { static const char *PURSUIT[] = {"front", "chaseHigh", "wide", "front", "side"}; kind = PURSUIT[int(rnd() * 5) % 5]; }
    duration = kind == "heli" ? 8 : kind == "orbit" ? 9 : 6 + rnd() * 7;
    timer = 0; snap = true; sideSign = rnd() < 0.5f ? 1.f : -1.f;
    if (kind == "side") sideSign = cars[size_t(car)].offset > 0 ? -1.f : 1.f;   // from the far side of the road, so the car has room
    Car &r = cars[size_t(car)];
    if (kind == "trackside") {
      float bestD = -1, bk = 0.045f;
      for (float d = 30; d < 110; d += 1) { float kk = fabsf(r.route.at(r.s + d).k); if (kk > bk) { bk = kk; bestD = d; } }
      if (bestD < 0) { kind = "chase"; return; }
      Frame fa = r.route.at(r.s + bestD), f = r.route.at(r.s + bestD - 6);
      float outer = fa.k > 0 ? -1.f : 1.f;
      fixed = f.pos + f.side * (outer * (f.w / 2 + 3.2f)) + v3(0, 1.35f + rnd() * 0.8f, 0);
      apexS = r.s + bestD;
      duration = 14;
    }
    if (kind == "front") {
      float g = 1e9f;
      for (auto &o : cars) if (&o != &r) { float a = along(r, o); if (a > 0) g = std::min(g, a); }
      if (g < 30 && chase.state == 0) kind = "chase";
    }
    if (kind == "crossing") {
      if (S.crossings.empty()) { kind = "chase"; return; }
      float bd = 1e9f;
      for (size_t i = 0; i < S.crossings.size(); i++) { float d = fabsf(S.crossings[i].z - r.pos.z) + fabsf(S.crossings[i].x - r.pos.x); if (d < bd) { bd = d; shotXing = int(i); } }
      const Crossing &c = S.crossings[size_t(shotXing)];
      float sd = r.pos.x < RAIL_X ? -1.f : 1.f;
      fixed = v3(c.x + c.tx * sd * 15 - c.tz * (c.halfW + 1.8f), 1.5f, c.z + c.tz * sd * 15 + c.tx * (c.halfW + 1.8f));
      duration = 6.5f;   // long enough to see the barriers and the dash across, no longer
    }
    if (kind == "bay") {   // across the road from the parking gap, a little way past it, at standing height
      if (r.lotSeen < 0 || S.bays.empty()) { kind = "chase"; return; }
      const Scene::Bay &B = S.bays[size_t(r.lotSeen)];
      V3 Td = r.dir();
      fixed = v3(B.x, S.height(B.x, B.z), B.z) - v3(B.nx, 0, B.nz) * 7.5f + Td * 9.f + v3(0, 1.7f, 0);
      duration = 9;
    }
    if (kind == "crane") {   // high over the road ahead, looking back down as the car comes through underneath
      Frame f = r.route.at(r.s + 50);
      fixed = f.pos + v3(0, 15.5f, 0);
      apexS = r.s + 50;
      duration = 9;
    }
    if (kind == "drone") { if (S.tower.y < 0) { kind = "chase"; return; } duration = 11; }
    if (kind == "tower") {   // from the far kerb, low, with the tower filling the sky behind the car
      Frame f = r.route.at(r.s + 34);
      V3 away = f.pos - S.tower; away.y = 0;
      float sd = simd_dot(away, f.side) >= 0 ? 1.f : -1.f;
      fixed = f.pos + f.side * (sd * (f.w / 2 + 2.6f)) + v3(0, 0.9f, 0);
      apexS = r.s + 34;
      duration = 12;
    }
    if (kind == "scramble") {
      if (corners.empty()) { kind = "chase"; return; }
      V3 best = corners[0]; float bd = -1;
      for (auto &c : corners) { float d = simd_distance(c, r.pos); if (d > bd) { bd = d; best = c; } }   // look at the car across the crowd
      V3 out = simd_normalize(best - scramble);
      fixed = scramble + out * (scrambleR + 2.5f) + v3(0, 4.6f, 0);   // above the pavement corner, clear of the buildings
      duration = 10;
    }
  }

  void director(float dt, FrameData &out) {
    timer += dt;
    eventCool -= dt;
    Car &r = cars[size_t(car)];
    float tA = 0, tB = 0;
    bool passed = (kind == "trackside" && r.s - apexS > 28) || (kind == "tower" && r.s - apexS > 30) || (kind == "crane" && r.s - apexS > 6);
    if (kind == "crossing" && timer > 4 && !trainWindow(S.crossings[size_t(shotXing)].z, tA, tB)) passed = true;
    if (kind == "scramble" && timer > 3 && simd_distance(r.pos, scramble) > scrambleR + 45) passed = true;
    if (!locked && slowT <= 0 && (timer > duration || passed)) {
      if (seqI < seq.size()) {
        auto st = seq[seqI++];
        inSeq = true; cut(car, st.first); inSeq = false;
        duration = st.second;
        if (seqI == 1 && fabsf(cars[size_t(car)].wantS) > 0.35f && rnd() < 0.2f && slowCool <= 0) { slowT = 2.0f; slowCool = 12; }   // now and then the apex is held
      } else {
        cut();
        // A corner coming up is filmed as a small story: see the street and the car arriving, go in close for the slide, ride out behind it.
        Car &h = cars[size_t(car)];
        float bestD = -1;
        for (float d = 45; d < 115; d += 1) if (fabsf(h.route.at(h.s + d).k) > 0.045f) { bestD = d; break; }
        if (bestD > 0 && chase.state == 0 && h.v > 12 && rnd() < 0.55f) {
          static const char *WIDE[] = {"crane", "wide", "heli", "chaseHigh"}, *CLOSE[] = {"side", "low", "orbit", "side"};
          inSeq = true; cut(car, WIDE[int(rnd() * 4) % 4]); inSeq = false;
          duration = clampf((bestD - 22) / std::max(h.v, 10.f), 2.4f, 4.6f);
          seq = {{CLOSE[int(rnd() * 4) % 4], 4.6f}, {"chase", 4.2f}};
          seqI = 0;
        }
      }
    }
    // set pieces: a train about to cross near a racer, or a racer heading into the scramble
    if (!locked && eventCool <= 0 && slowT <= 0 && kind != "crossing" && kind != "scramble" && kind != "tower") {
      if (S.tower.y >= 0) for (int i = 0; i < nRacers; i++) {
        Car &q = cars[size_t(i)];
        V3 to = S.tower - q.pos; to.y = 0;
        if (simd_length(to) < 95 && q.v > 12 && std::find(S.towerEdges.begin(), S.towerEdges.end(), q.route.edge) == S.towerEdges.end()) continue;
        if (simd_length(to) < 80 && q.v > 12) { cut(i, rnd() < 0.4f ? "drone" : "tower"); eventCool = 30; break; }
      }
      for (size_t ci = 0; ci < S.crossings.size() && eventCool <= 0; ci++) {
        const Crossing &c = S.crossings[ci];
        if (!trainWindow(c.z, tA, tB) || tA < 2.5f || tA > 7) continue;
        for (int i = 0; i < nRacers; i++) if (fabsf(cars[size_t(i)].pos.z - c.z) < 60 && fabsf(cars[size_t(i)].pos.x - c.x) < 110) { cut(i, "crossing"); eventCool = 50; break; }
      }
      // two racers sliding nose to tail: show the pair
      for (int i = 0; i < nRacers && eventCool <= 0; i++) for (int j = 0; j < nRacers; j++) {
        if (i == j) continue;
        Car &a = cars[size_t(i)], &b = cars[size_t(j)];
        float al = along(a, b);
        if (al < 0 && al > -13 && fabsf(a.beta) > 0.3f && fabsf(b.beta) > 0.3f) { cut(i, rnd() < 0.5f ? "chaseHigh" : "wide"); duration = 9; eventCool = 28; break; }
      }
      if (eventCool <= 0 && !corners.empty()) for (int i = 0; i < nRacers; i++) {
        Car &q = cars[size_t(i)];
        V3 to = scramble - q.pos; float d = simd_length(to);
        if (d < scrambleR + 55 && d > scrambleR + 15 && simd_dot(q.dir(), to) > 0.8f * d) { cut(i, "scramble"); eventCool = 26; break; }
      }
    }
    // when the car on camera throws it sideways, cut to an angle that shows the slide
    driftCut -= dt;
    {
      Car &q = cars[size_t(car)];
      bool behind = kind == "chase" || kind == "chaseHigh" || kind == "heli";
      if (!locked && behind && slowT <= 0 && driftCut <= 0 && fabsf(q.wantS) > 0.45f && fabsf(q.beta) < 0.3f) {
        static const char *ANGLES[] = {"side", "low", "wide", "side", "front"};
        driftCut = 16;
        if (rnd() < 0.6f) cut(car, ANGLES[int(rnd() * 5) % 5]);
      }
    }
    Car &t = cars[size_t(car)];
    // slow motion on a big slide seen from outside the car, or when a racer darts across in front of the train
    slowCool -= dt;
    bool slidingNow = fabsf(t.beta) > 0.42f, slideBegan = slidingNow && !wasSliding;
    wasSliding = slidingNow;   // tracked every frame, so only the start of a slide can trigger slow motion
    if (slowT > 0) slowT -= dt;
    else if (slowCool <= 0) {
      bool outside = kind == "orbit" || kind == "side" || kind == "trackside" || kind == "low" || kind == "front" || kind == "wide" || kind == "scramble" || kind == "chaseHigh";
      bool slide = outside && slideBegan && rnd() < 0.1f;   // decided once, as the slide begins
      bool rail = false;
      for (int i = 0; i < nRacers; i++) { Car &q = cars[size_t(i)]; if ((i == car || kind == "crossing") && fabsf(q.pos.x - RAIL_X) < 15 && q.v > 8 && trainWindow(q.pos.z, tA, tB) && tA < 5 && tA > -1) rail = true; }
      if (slide || rail) { slowT = rail ? 2.4f : 2.2f; slowCool = rail ? 40 : 10; }
    }
    timeScale += ((slowT > 0 ? 0.25f : 1.f) - timeScale) * (1 - expf(-dt * 7));

    bool reSnap = false;   // a cut made while this frame's shot was already worked out takes effect cleanly on the next frame
    struct Shot { float dist, height, look, ahead, fov, lag; };
    Shot sh = kind == "chaseHigh" ? Shot{12, 4.6f, 0.8f, 6, 52, 4} : kind == "low" ? Shot{6.2f, 1.05f, 0.9f, 3, 64, 6} : kind == "wide" ? Shot{16, 6.5f, 0.6f, 8, 46, 3} : kind == "heli" ? Shot{24, 17, 0, 14, 40, 1.6f} : Shot{8.5f, 2.4f, 1.0f, 4, 58, 5};
    V3 want, look; float fov = sh.fov, lag = sh.lag; float kap = 0;
    V3 carPos = t.pos;
    if (kind == "front") {
      Frame f = t.route.at(t.s + 11 + sinf(timer * 0.4f) * 1.5f);
      want = f.pos + v3(0, 1.5f, 0); look = carPos + v3(0, 0.7f, 0); fov = 50; lag = 3;
      // traffic in the way: rise over it, and if it stays there find another angle
      float nearD = 99;
      for (auto &o : cars) if (&o != &t && !o.hidden) nearD = std::min(nearD, simd_distance(o.pos, f.pos));
      if (nearD < 7) { want.y += (7 - nearD) * 0.55f; blockT += dt; if (blockT > 0.8f && !locked && chase.state == 0) { cut(car, "chaseHigh"); blockT = 0; reSnap = true; } } else blockT = 0;
    } else if (kind == "side") {
      Frame f = t.route.at(t.s + 1.5);
      want = f.pos + f.side * (sideSign * (f.w / 2 - 0.3f)) + v3(0, 0.7f, 0); look = carPos + v3(0, 0.5f, 0); fov = 52; lag = 4;   // on the road edge, inside the railings, low
    } else if (kind == "trackside") {
      want = fixed; look = carPos + v3(0, 0.6f, 0);
      fov = clampf(simd_distance(want, carPos) * 0.9f, 26, 55); lag = 50;
    } else if (kind == "crossing") {
      const Crossing &c = S.crossings[size_t(shotXing)];
      V3 mid = v3(c.x, 1.4f, c.z);
      float d = simd_distance(carPos, mid);
      want = fixed; look = d < 45 ? mid + (carPos + v3(0, 0.6f, 0) - mid) * 0.6f : mid; fov = 52; lag = 50;
    } else if (kind == "orbit") {   // a slow circle round the car, long lens
      Frame f = t.route.at(t.s);
      orbitA += dt * 0.42f * sideSign;
      float across = std::min(f.w / 2 + 1.0f, 5.5f);
      want = carPos + f.tan * (cosf(orbitA) * 7.5f) + f.side * (sinf(orbitA) * across) + v3(0, 1.0f + 0.5f * sinf(orbitA * 0.5f), 0);
      look = carPos + v3(0, 0.6f, 0); fov = 44; lag = 9;
    } else if (kind == "bay") {
      const Scene::Bay &B = S.bays[size_t(std::max(0, t.lotSeen))];
      want = fixed; look = (carPos + v3(B.x, S.height(B.x, B.z), B.z)) * 0.5f + v3(0, 0.5f, 0); fov = 50; lag = 50;
    } else if (kind == "crane") {
      want = fixed; look = carPos + v3(0, 0.5f, 0); fov = clampf(simd_distance(want, carPos) * 1.1f, 30, 58); lag = 50;
    } else if (kind == "drone") {   // circling the tower, the car a moving light below
      orbitA += dt * 0.11f * sideSign;
      want = S.tower + v3(cosf(orbitA) * 78, 46, sinf(orbitA) * 78);
      look = (S.tower + v3(0, 30, 0)) * 0.55f + carPos * 0.45f; fov = 52; lag = 50;
    } else if (kind == "tower") {
      want = fixed; look = carPos + v3(0, 2.2f + clampf(simd_distance(want, carPos) * 0.12f, 0, 6), 0); fov = 66; lag = 50;
    } else if (kind == "scramble") {
      want = fixed; look = scramble + (carPos - scramble) * 0.6f + v3(0, 0.8f, 0); fov = 54; lag = 50;
    } else {
      float chaser = 0;
      for (auto &o : cars) if (&o != &t) { float a = along(t, o); if (a < 0 && -a < sh.dist + 3) chaser = std::max(chaser, -a); }
      float wantDist = chaser > 0 && kind != "heli" ? std::max(sh.dist, chaser + 7.5f) : sh.dist, wantLift = chaser > 0 && kind != "heli" ? 2.6f : 0;
      float k0 = 1 - expf(-dt * 1.5f);
      camDist = snap ? wantDist : lerpf(camDist, wantDist, k0);
      camLift = snap ? wantLift : lerpf(camLift, wantLift, k0);
      Frame f = t.route.at(std::max(t.route.base + 1, t.s - double(camDist)));
      kap = f.k;
      want = f.pos + f.side * (t.offset * 0.7f) + v3(0, sh.height + camLift, 0);
      Frame fa = t.route.at(t.s + sh.ahead);
      V3 la = fa.pos + fa.side * t.offset;
      look = carPos + (la - carPos) * 0.35f;
      look.y = carPos.y + sh.look;
      if (kind != "heli") fov += clampf((t.v - 14) * 0.55f, 0, 9);   // the lens opens up with speed
    }
    out.cut = snap;
    float cdt = dt * (0.35f + 0.65f * timeScale);   // the camera eases off too, but less than the world
    if (snap) { camPos = want; camLook = look; camFov = fov; snap = reSnap; }
    else {
      camPos += (want - camPos) * (1 - expf(-cdt * lag));
      camLook += (look - camLook) * (1 - expf(-cdt * (kind == "trackside" ? 6.f : kind == "chase" || kind == "low" || kind == "chaseHigh" ? 5.5f : 9.f)));   // the operator is always a beat behind the car
      camFov += (fov - camFov) * (1 - expf(-dt * 2));
    }
    shake *= expf(-dt * 4);
    out.cam.pos = camPos + v3(sinf(time * 1.3f) * 0.03f + sinf(time * 47) * shake * 0.12f, sinf(time * 1.7f) * 0.03f + sinf(time * 53) * shake * 0.1f, 0);
    out.cam.target = camLook;
    {   // lens: long-lens shots hold the car and let the street fall soft; wide and aerial shots keep everything sharp
      float want = kind == "orbit" || kind == "side" ? 1.0f : kind == "low" || kind == "front" || kind == "trackside" || kind == "tower" ? 0.75f : kind == "chase" || kind == "scramble" || kind == "crossing" ? 0.35f : kind == "chaseHigh" || kind == "wide" ? 0.2f : 0.f;
      float fd = simd_distance(out.cam.pos, cars[size_t(car)].pos + v3(0, 0.6f, 0));
      if (snap || out.cut) { focusS = fd; blurS = want; }
      focusS += (fd - focusS) * (1 - expf(-dt * 6)); blurS += (want - blurS) * (1 - expf(-dt * 3));
      out.cam.focus = focusS; out.cam.blur = blurS;
    }
    out.cam.fovY = camFov - (1 - timeScale) * 4;
    out.cam.roll = clampf(-kap * 0.6f, -0.04f, 0.04f) + sinf(time * 61) * shake * 0.01f;
    out.timeScale = timeScale;
  }

  static void sprite(FrameData &out, V3 c, V3 ax, V3 ay, float kind, simd_float4 col) {
    static const float Q[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    for (auto &q : Q) {
      V3 p = c + ax * q[0] + ay * q[1];
      out.particles.push_back({{p.x, p.y, p.z}, kind, {q[0] * 0.5f + 0.5f, q[1] * 0.5f + 0.5f}, {0, 0}, {col.x, col.y, col.z, col.w}});
    }
  }

  void effects(float dt, FrameData &out) {
    out.particles.clear();
    V3 cam = out.cam.pos, fwRaw = out.cam.target - cam;
    V3 fw = simd_length(fwRaw) > 1e-4f ? simd_normalize(fwRaw) : v3(0, 0, 1);
    V3 rRaw = simd_cross(fw, v3(0, 1, 0));
    V3 right = simd_length(rRaw) > 1e-4f ? simd_normalize(rRaw) : v3(1, 0, 0), up = simd_cross(right, fw);   // (a camera looking straight down still has a usable frame)
    wx.update(dt); out.env = wx.env; out.rain = rain = wx.env.rain;
    const float lampsOn = wx.env.lightsOn, damp = std::max(rain, wx.env.fog);   // lamps are lit from dusk until after dawn; their glow hangs in rain and fog

    // tyre marks laid down by sliding rear wheels (drawn first, under everything else)
    for (auto &r : cars) {
      bool sliding = r.slipA > 0.2f && (r.v > 5 || r.stunt == 3);
      V3 f = r.fwd(), sd = v3(f.z, 0, -f.x);
      for (int k = 0; k < 2; k++) {
        V3 wp = r.pos + f * r.model->zR + sd * ((k ? 1.f : -1.f) * r.model->track);
        wp.y = S.height(wp.x, wp.z) + 0.045f;
        if (sliding && r.hasPrev) { float d = simd_distance(wp, r.prevRear[k]); if (d > 0.05f && d < 3) marks.push_back({r.prevRear[k], wp, 45}); }
        r.prevRear[k] = wp;
      }
      r.hasPrev = sliding;
    }
    marks.erase(std::remove_if(marks.begin(), marks.end(), [](const auto &m) { return m.life <= 0; }), marks.end());   // faded ones go first
    if (marks.size() > 3600) marks.erase(marks.begin(), marks.begin() + long(marks.size() - 3600));
    for (auto &m : marks) {
      m.life -= dt;
      if (m.life <= 0) continue;
      V3 c = (m.a + m.b) * 0.5f, d = m.b - m.a;
      if (simd_distance_squared(c, cam) > 110 * 110) continue;
      float a = 0.4f * std::min(1.f, m.life / 10);
      sprite(out, c, d * 0.6f, simd_normalize(simd_cross(v3(0, 1, 0), d)) * (0.11f + 0.02f * sinf(m.a.x * 3)), 4, simd_make_float4(0, 0, 0, a));
    }

    // light halos: street lamps, then car lamps facing the camera
    for (auto &h : halos) {
      V3 d = h.p - cam; float dist = simd_length(d);
      if (dist > 170 || simd_dot(d, fw) < 0) continue;
      { bool down = false; for (auto &fp : fallen) if (hypotf(fp.x - h.p.x, fp.z - h.p.z) < 2.6f) down = true; if (down) continue; }   // no glow left hanging where a lamp was knocked down
      float sz = h.size * (1.25f + dist * 0.014f), a = clampf(1.2f - dist / 170, 0, 1) * (0.8f + 0.4f * damp) * lampsOn;
      sprite(out, h.p - d * (0.5f / dist), right * sz, up * sz, 3, simd_make_float4(h.c.x * a, h.c.y * a, h.c.z * a, 0));
      if (h.p.y > 4.5f && dist < 80) {   // the lamp's light hanging in the damp air beneath it
        float b = a * (0.05f + 0.09f * damp) * clampf(dist / 12.f, 0, 1);
        sprite(out, h.p - v3(0, 2.7f, 0) - d * (0.5f / dist), right * 1.7f, v3(0, 2.9f, 0), 3, simd_make_float4(h.c.x * b, h.c.y * b, h.c.z * b, 0));
      }
    }
    for (auto &r : cars) {
      if (simd_distance_squared(r.pos, cam) > 150 * 150) continue;
      const CarModel &M = *r.model;
      V3 f = r.fwd(), sd = v3(f.z, 0, -f.x);
      V3 toCam = simd_normalize(cam - r.pos);
      float facing = simd_dot(f, toCam);
      for (float sx : {-1.f, 1.f}) {
        // Small, hot points sitting on the lamps themselves; the wide glow round them comes from the bloom, which is applied
        // after the picture is assembled and so never trails behind a moving car.
        if (r.dark) continue;   // lights off, hiding
        bool hk = M.head[1] > 0, tk = M.tail[1] > 0;
        V3 up3 = v3(0, 1, 0);
        if (facing > 0.1f) {
          float a = powf(facing, 2) * lampsOn, sz = 0.13f + 0.07f * a;
          V3 hp = r.pos + f * ((hk ? M.head[2] : M.L / 2 - 0.12f) + 0.015f) + sd * (sx * (hk ? M.head[0] : M.W * 0.34f)) + up3 * (hk ? M.head[1] : 0.62f);
          sprite(out, hp, right * sz, up * sz, 3, simd_make_float4(7.f * a, 6.4f * a, 5.2f * a, 0) * (r.player ? gar.headColour(carSel) : simd_make_float4(1, 1, 1, 1)));
        } else if (facing < -0.1f) {
          bool braking = (r.lastAcc < -3 && r.v > 1) || (r.tk >= 0 && (int(r.tint.w) & TL_BRAKE));
          float a = powf(-facing, 1.5f) * (braking ? 2.6f : lampsOn), sz = braking ? 0.2f : 0.15f;
          V3 tp = r.pos + f * ((tk ? M.tail[2] : -M.L / 2 + 0.1f) - 0.015f) + sd * (sx * (tk ? M.tail[0] : M.W * 0.34f)) + up3 * (tk ? M.tail[1] : 0.72f);
          sprite(out, tp, right * sz, up * sz * 0.7f, 3, simd_make_float4(4.5f * a, 0.25f * a, 0.12f * a, 0));
        }
      }
      if (r.player && gar.glowColour(carSel).w > 0) { simd_float4 g = gar.glowColour(carSel); sprite(out, r.pos + v3(0, 0.05f, 0), sd * (M.W * 0.95f), f * (M.L * 0.62f), 3, simd_make_float4(g.x, g.y, g.z, 0)); }   // the player's under-glow, if fitted
      if (&r == &cars[1]) {   // neon under the Skyline: a pool of blue on the road, spilling out past the sills
        V3 gp = r.pos + v3(0, 0.05f, 0);
        sprite(out, gp, sd * (M.W * 0.95f), f * (M.L * 0.62f), 3, simd_make_float4(0.10f, 0.55f, 1.4f, 0));
      }
      // hard on the brakes: the front discs glow
      if (!r.npc && !r.player && r.lastAcc < -6.5f && r.v > 10) for (float sx : {-1.f, 1.f}) {   // (the player's discs heat and cool for real: tune.h)
        float k = clampf((-r.lastAcc - 6.5f) / 4.f, 0.2f, 1);
        sprite(out, r.pos + f * M.zF + sd * (sx * (M.track + 0.03f)) + v3(0, M.wheelR, 0), right * 0.17f, up * 0.17f, 3, simd_make_float4(2.6f * k, 0.8f * k, 0.12f * k, 0));
      }
      // traffic signals its turns
      if (r.npc && !r.hidden && (r.tk >= 0 ? (int(r.tint.w) & (TL_LEFT | TL_RIGHT)) != 0 : fabsf(r.kAhead) > 0.035f && r.v < 11 && (int(time * 2.7f) & 1))) {
        float sg = r.tk >= 0 ? ((int(r.tint.w) & TL_LEFT) ? 1.f : -1.f) : r.kAhead > 0 ? 1.f : -1.f;
        for (float e : {1.f, -1.f}) sprite(out, r.pos + f * (e * M.L * 0.47f) + sd * (sg * M.W * 0.44f) + v3(0, 0.62f, 0), right * 0.13f, up * 0.13f, 3, simd_make_float4(3.2f, 1.5f, 0.1f, 0));
      }
      // tyre smoke pours off the rear wheels in proportion to the slide
      float slip = std::min(1.15f, r.slipA) * (r.stunt == 3 ? 0.3f : 1.f);   // a burnout smokes steadily; it must not bury the car
      if (slip > 0.12f && (r.v > 5 || r.stunt == 3)) {
        float rate = (slip - 0.08f) * 230.f * dt;
        int n = int(rate) + (rnd() < rate - floorf(rate) ? 1 : 0);
        for (int i = 0; i < n; i++) {
          float sx = rnd() < 0.5f ? -1.f : 1.f;
          V3 wp = r.pos + f * M.zR + sd * (sx * M.track) + v3(rndr(-0.15f, 0.15f), 0.12f, rndr(-0.15f, 0.15f));
          V3 vel = r.dir() * (r.v * 0.2f) + v3(rndr(-0.6f, 0.6f), rndr(0.5f, 1.3f), rndr(-0.6f, 0.6f));
          parts.push_back({wp, vel, 0, rndr(3.2f, 5.6f), rndr(0.35f, 0.6f), rndr(1.1f, 1.9f), 0, simd_make_float4(0.27f, 0.26f, 0.27f, rndr(0.11f, 0.2f))});   // hangs in the air long after the car has gone
        }
      }
      if (r.pop > 0) {
        r.pop -= dt;
        float popRate = 120.f * dt;   // particles per second, whatever the frame rate
        for (int i = 0, pn = int(popRate) + (rnd() < popRate - floorf(popRate) ? 1 : 0); i < pn; i++) {
          V3 ep = r.pos - f * (M.L / 2 + 0.05f) + sd * (M.W * 0.27f) + v3(0, 0.3f, 0);
          parts.push_back({ep, f * (r.v * 0.75f - rndr(1.5f, 4)) + v3(rndr(-0.3f, 0.3f), rndr(-0.1f, 0.4f), rndr(-0.3f, 0.3f)), 0, rndr(0.07f, 0.14f), rndr(0.1f, 0.2f), -0.4f, 3,
                           simd_make_float4(3.2f, rndr(0.9f, 1.6f), 0.25f, 0)});
        }
      }
    }
    if (policeIdx >= 0 && !cars[size_t(policeIdx)].hidden) {
      const Car &P = cars[size_t(policeIdx)];
      V3 f = P.fwd(), sd = v3(f.z, 0, -f.x);
      int on = int(time * 7) & 1;
      for (int k = 0; k < 2; k++) {
        float b = k == on ? 1.f : 0.12f, sz = 0.3f + 0.5f * b;
        sprite(out, P.pos + sd * ((k ? 1.f : -1.f) * 0.36f) + v3(0, 1.6f, 0), right * sz, up * sz, 3, simd_make_float4(2.6f * b, 0.08f * b, 0.05f * b, 0));
      }
    }
    // the lighthouse: two beams sweeping the bay
    if (S.lighthouse.y > 0 && simd_distance_squared(S.lighthouse, cam) < 900 * 900) {
      float a = time * 0.55f;
      for (float sg : {1.f, -1.f}) {
        V3 d = v3(cosf(a), 0, sinf(a)) * sg;
        float toward = powf(std::max(0.f, simd_dot(d, simd_normalize(cam - S.lighthouse))), 24);
        sprite(out, S.lighthouse + d * 60.f, d * 60.f, v3(0, 1.6f, 0), 3, simd_make_float4(0.10f, 0.095f, 0.075f, 0));
        float fl = 2.0f + 8.f * toward;
        sprite(out, S.lighthouse, right * fl, up * fl, 3, simd_make_float4(1.0f, 0.95f, 0.75f, 0) * (0.25f + 2.2f * toward));
      }
    }
    // kitchen vents breathe steam into the street
    for (auto &sp : S.steam) {
      if (simd_distance_squared(sp, cam) > 65 * 65) continue;
      if (rnd() < dt * 7)
        parts.push_back({sp + v3(rndr(-0.1f, 0.1f), 0, rndr(-0.1f, 0.1f)), v3(rndr(-0.25f, 0.25f), rndr(0.6f, 1.1f), rndr(-0.25f, 0.25f)), 0, rndr(2.6f, 4.2f), rndr(0.2f, 0.3f), rndr(0.45f, 0.7f), 0, simd_make_float4(0.6f, 0.58f, 0.56f, rndr(0.05f, 0.09f))});
    }
    // traffic streaming along the expressway: white one way, red the other
    if (S.expressY > 0 && fabsf(cam.z - S.expressZ) < 260) {
      float span = S.expressX1 - S.expressX0;
      for (int i = 0; i < 16; i++) {
        float dirn = i % 2 ? 1.f : -1.f, ph = fmodf(time * (22 + (i % 5) * 1.7f) + i * span / 16.f + (i * 37 % 11) * 9.f, span);
        float x = dirn > 0 ? S.expressX0 + ph : S.expressX1 - ph, z = S.expressZ + dirn * (i % 4 < 2 ? 1.6f : 3.6f);
        V3 p = v3(x, S.expressY + 0.75f, z);
        if (simd_distance_squared(p, cam) > 280 * 280) continue;
        bool coming = (cam.x - x) * dirn > 0;
        for (float o : {-0.6f, 0.6f}) sprite(out, p + v3(0, 0, o), right * 0.22f, up * 0.22f, 3, coming ? simd_make_float4(2.4f, 2.2f, 1.8f, 0) : simd_make_float4(1.8f, 0.1f, 0.06f, 0));
      }
    }
    // train lamps, level-crossing warning lights, car-wash spray, taxi lamps
    town.sprites(out, right, up, dt);

    // live particles
    size_t w = 0;
    for (size_t i = 0; i < parts.size(); i++) {
      Part &q = parts[i];
      q.life += dt;
      if (q.life >= q.max) continue;
      if (q.kind == 5) { q.v.y -= 11 * dt; if (q.p.y < 0.05f && q.v.y < 0) { q.v.y = -q.v.y * 0.35f; q.v.x *= 0.6f; q.v.z *= 0.6f; } }
      q.p += q.v * dt;
      q.v = q.v * expf(-dt * (q.kind == 0 ? 1.4f : 0.5f));
      float t = q.life / q.max, sz = q.size + q.grow * q.life;
      float fade = q.kind == 0 ? std::min(1.f, t * 8) * (1 - t) * (1 - t) : 1 - t;
      simd_float4 c = q.col;
      if (q.kind == 5) {            // spark: a short streak along its velocity
        V3 vn = simd_normalize(q.v + v3(0, 1e-3f, 0));
        V3 ax = simd_normalize(simd_cross(vn, fw) + v3(1e-4f, 0, 0)) * 0.014f;
        sprite(out, q.p, ax, vn * (0.05f + simd_length(q.v) * 0.022f), 2, simd_make_float4(c.x * fade, c.y * fade, c.z * fade, 0));
      } else {
        if (q.kind == 0) c = simd_make_float4(c.x * c.w * fade, c.y * c.w * fade, c.z * c.w * fade, c.w * fade + float(i % 7) * 1e-4f);
        else c = simd_make_float4(c.x * fade, c.y * fade, c.z * fade, 0);
        sprite(out, q.p, right * sz, up * sz, q.kind, c);
      }
      parts[w++] = q;
    }
    parts.resize(w);
    if (parts.size() > 2600) parts.erase(parts.begin(), parts.begin() + long(parts.size() - 2600));

    wx.particles(out, time, dt);   // petals or leaves, rain or snow, manhole steam, lightning (weather.cpp)
  }
#include "modes_host.inc"
};

World::World(const Scene &scene) : d(new Impl(scene)) { d->gar.init(scene); dirt = d->gar.dirtSeen = d->gar.wear[d->carSel & 3].dirt; }
World::~World() = default;
Modes *World::modes() { return d->modes.get(); }
void World::setRain(float a) { d->wx.setRain(a); d->rain = a; }
Weather &World::weather() { return d->wx; }
void World::forceShot(int car, const std::string &kind) { if (d->play) return; d->cut(car, kind); d->locked = true; }
void World::setTune(const CarTune &t) { d->tune = t; }
void World::setInput(const PlayerInput &in) {
  Impl &W = *d;
  if (!W.play) return;
  W.in = in;
  if (in.nextCamera) W.camMode = (W.camMode + 1) % 3;
  if (in.car >= 0 && in.car < 4 && in.car != W.carSel && in.car < int(W.S.cars.size())) { Car &pc = W.cars[size_t(W.playerIdx)]; pc.model = &W.S.cars[size_t(in.car)]; W.carSel = in.car; W.say(PERSONA[in.car].name); W.phys->createCar(W.carSetup(pc), pc.pos.x, pc.pos.y, pc.pos.z, pc.yawP); W.phys->setVelocity(pc.pvx, 0, pc.pvz); }   // the new car keeps rolling
}
std::string World::hud() const {
  const Impl &W = *d;
  if (!W.play) return "";
  const Car &r = W.cars[size_t(W.playerIdx)];
  char b[200];
  snprintf(b, sizeof b, "%3.0f km/h   ·   drift %d%s   ·   score %d   ·   best drift %d", double(hypotf(r.pvx, r.pvz) * 3.6f), int(W.combo), W.combo > 0 ? " !" : "", int(W.score), int(W.bestCombo));
  return b;
}
const CarInfo &carInfo(int i) {
  static CarInfo info[4];
  int k = ((i % 4) + 4) % 4;
  const Persona &P = PERSONA[k];
  info[k] = {P.name, P.blurb, P.sPower, P.sGrip, P.sDrift, P.sWeight};
  return info[k];
}
bool World::playing() const { return d->play; }
int World::garage() const { return d->gar.mode; }
int World::garageCar() const { return d->gar.car; }
GaragePanel World::garagePanel() const { return d->gar.panel(d->S); }
int World::carCount() const { return std::min(int(d->S.cars.size()), d->gar.count()); }
void World::garageSetups(PhysCarSetup &fitted, PhysCarSetup &shown) const {
  Impl &W = *d; int keep = W.carSel, c = W.gar.car; Tune keepT = W.gar.tune[c];
  Car tmp; tmp.model = &W.S.cars[size_t(c) % W.S.cars.size()];
  W.carSel = c; fitted = W.carSetup(tmp);
  if (W.gar.mode == 1) W.gar.tune[c] = W.gar.edit;
  shown = W.carSetup(tmp);
  W.gar.tune[c] = keepT; W.carSel = keep;
}
void World::garageOpen(int mode, int car) { d->gar.open(mode, car < 0 ? d->carSel : car); }
int World::garageKey(int key) {
  Impl &W = *d;
  int ev = W.gar.key(key);
  if (ev) W.playJump = true;
  if (W.play && W.phys && ((ev == 3 && W.gar.car == W.carSel) || (ev == 2 && W.gar.car != W.carSel))) {   // new parts on the car being driven, or another car from the home garage: build it where the old one stands
    Car &pc = W.cars[size_t(W.playerIdx)];
    if (ev == 2) { W.carSel = W.gar.car; pc.model = &W.S.cars[size_t(W.carSel) % W.S.cars.size()]; W.say(PERSONA[W.carSel].name); }
    W.phys->createCar(W.carSetup(pc), pc.pos.x, pc.pos.y, pc.pos.z, pc.yawP);
  }
  return ev;
}
HudState World::hudState() const {
  const Impl &W = *d;
  HudState h;
  h.playing = W.play;
  if (!W.play) return h;
  const Car &r = W.cars[size_t(W.playerIdx)];
  h.speedKmh = hypotf(r.pvx, r.pvz) * 3.6f; h.rpm = W.rpm; h.gear = W.gear; h.combo = W.combo; h.mult = W.mult; h.score = W.score; h.best = W.bestCombo;
  h.manual = W.in.manual;
  h.fuel = W.town.fuel; h.litres = W.town.litres; h.card = W.town.card; h.cardSub = W.town.cardSub;
  h.x = r.pos.x; h.z = r.pos.z; h.yaw = r.yawP; h.car = PERSONA[size_t(W.carSel) % 4].name; h.banner = W.banner; h.bannerT = W.bannerT; h.env = W.wx.env; h.weather = W.wx.weatherName();
  for (auto &c : W.cars) if (!c.player && !c.hidden) { h.dots.push_back(c.pos.x); h.dots.push_back(c.pos.z); h.dots.push_back(c.npc ? 1.f : 0.f); }
  return h;
}
AudioState World::audioState() const {
  const Impl &W = *d;
  AudioState a;
  a.play = W.play; a.rain = W.wx.env.season == WINTER ? 0.f : W.rain;   // snow falls silently
  V3 ear = W.camPos;
  a.sea = clampf(1 - (ear.z + 300) / 140.f, 0, 1);                      // the coast is along the north edge
  a.city = clampf(1 - a.sea * 0.7f, 0.3f, 1);
  float tA, tB;
  for (auto &c : W.S.crossings) if (W.trainWindow(c.z, tA, tB) && tA < 7.5f) a.bell = std::max(a.bell, clampf(1 - simd_distance(v3(c.x, 0, c.z), ear) / 110.f, 0, 1));
  if (W.train.active) a.train = clampf(1 - hypotf(RAIL_X - ear.x, clampf(ear.z, W.train.z - TRAIN_LEN / 2, W.train.z + TRAIN_LEN / 2) - ear.z) / 120.f, 0, 1);
  if (W.show.active) a.cheer = clampf(1 - simd_distance(W.show.pos, ear) / 60.f, 0, 1);
  struct N { float d, rpm; };
  N best[3] = {{999, 0}, {999, 0}, {999, 0}};
  for (auto &c : W.cars) {
    if (c.player || c.hidden) continue;
    float dd = simd_distance(c.pos, ear);
    N n{dd, clampf(0.2f + c.v / (c.npc ? 30.f : 34.f) + (c.npc ? 0.f : std::min(0.25f, c.slipA * 0.3f)), 0.15f, 1)};
    for (int k = 0; k < 3; k++) if (n.d < best[k].d) std::swap(n, best[k]);
  }
  for (int k = 0; k < 3; k++) { a.otherDist[k] = best[k].d; a.otherRpm[k] = best[k].rpm; }
  {   // the nearest six, with their kind and place, for the recorded traffic sounds (audioext.h)
    const int NO = int(sizeof a.x.other / sizeof a.x.other[0]); float od[8]; for (int k = 0; k < NO; k++) od[k] = 160;
    for (size_t i = 0; i < W.cars.size(); i++) {
      const Car &c = W.cars[i]; if (c.player || c.hidden) continue;
      float dd = simd_distance(c.pos, ear); int k = NO - 1; if (!(dd < od[k])) continue;
      while (k > 0 && dd < od[k - 1]) { od[k] = od[k - 1]; a.x.other[k] = a.x.other[k - 1]; k--; }
      od[k] = dd; AudioExt::Other &o = a.x.other[k]; o.id = int(i); o.kind = c.tk; o.x = c.pos.x; o.y = c.pos.y; o.z = c.pos.z; o.speed = fabsf(c.v); o.stall = c.stall;
    }
  }
  if (W.play) {
    const Car &r = W.cars[size_t(W.playerIdx)];
    a.engine = PERSONA[size_t(W.carSel) % 4].engine; a.rpm = W.rpm; a.throttle = W.shiftT > 0 ? 0 : W.thrS; a.speed = hypotf(r.pvx, r.pvz);
    a.slip = a.speed > 4 ? clampf(fabsf(r.beta) * 1.6f, 0, 1) : (r.slipA > 0.5f ? 0.8f : 0);
    a.skid = W.in.handbrake && a.speed > 3 ? 1.f : 0.f;
    a.offroad = W.surfAt(r.pos.x, r.pos.z) == 1 ? 0.f : clampf(a.speed / 15.f, 0, 1);
  }
  a.crashes = W.crashes; a.smashes = W.smashes; a.pops = W.pops; a.shifts = W.shifts; a.crashPower = W.crashPower;
  audioExtFill(a, W.S, W.play ? &W.pcs : nullptr, W.camPos, W.camLook, W.time);
  return a;
}
void World::enablePlay(int carModel) {
  Impl &W = *d;
  if (W.play) return;
  if (W.policeIdx >= 0 && W.policeIdx < int(W.cars.size())) { Car &pc = W.cars[size_t(W.policeIdx)]; pc.hidden = true; pc.pos = v3(1e6f, 0, 1e6f); pc.v = 0; pc.beta = 0; pc.spin = false; pc.hasPrev = false; }   // a chase in the film ends here
  for (auto &c : W.cars) { c.capV = 1e9f; c.followG = 0; }
  W.chase.state = 0; W.chase.target = -1; W.chase.t = 0;
  W.play = true; W.locked = true; W.policeIdx = -1;   // (no patrol car yet in the game)
  W.carSel = std::clamp(carModel, 0, 3);
  W.buildSurface();
  W.placeProps();
  W.timeScale = 1; W.slowT = 0; W.shake = 0; W.seq.clear(); W.seqI = 0; W.inSeq = false; W.playJump = true;
  int start = 0; size_t best = 0;
  for (size_t i = 0; i < W.S.edges.size(); i++) if (W.S.edges[i].cls == 0 && W.S.edges[i].pts.size() > best) { best = W.S.edges[i].pts.size(); start = int(i); }
  size_t startAt = W.S.edges[size_t(start)].pts.size() / 4;
  if (W.S.meet.y >= 0) {   // a drive begins on the expressway beside the parking-area meet spot
    float bd = 1e9f;
    for (size_t i = 0; i < W.S.edges.size(); i++) { const NetEdge &ce = W.S.edges[i]; if (ce.cls != 0) continue; for (size_t k = 8; k + 8 < ce.pts.size(); k += 4) { float dd = hypotf(ce.pts[k].x - W.S.meet.x, ce.pts[k].z - W.S.meet.z); if (dd < bd) { bd = dd; start = int(i); startAt = k; } } }
  }
  const NetEdge &e = W.S.edges[size_t(start)];
  const RoadSample &q = e.pts[startAt];
  W.modesInit();
  Car p;
  p.player = true;
  p.model = &W.S.cars[size_t(std::clamp(carModel, 0, int(W.S.cars.size()) - 1))];
  p.p = DRIVE[1];
  W.spawn = v3(q.x + q.tz * 2.2f, W.S.height(q.x, q.z), q.z - q.tx * 2.2f); W.spawnYaw = atan2f(q.tx, q.tz);   // on the left of the centre line: the town drives on the left
  p.pos = W.spawn; p.yawP = p.heading = W.spawnYaw; p.bodyY = p.pos.y; p.v = 0; p.stCool = 1e9f;
  W.camYaw = W.spawnYaw;
  W.playerIdx = int(W.cars.size());
  W.cars.push_back(p);
  W.car = W.playerIdx;
  W.buildPhysics(W.cars.back());
  W.autoDrive = getenv("NS_AUTODRIVE") != nullptr;
  if (const char *ap = getenv("NS_AUTOPACE")) W.autoPace = clampf(float(atof(ap)), 0.3f, 1.5f);   // tests: how hard the pilot drives (1 = brisk)
  if (W.autoDrive) { W.autoRoute.start(&W.S, start, 0); W.autoS = double(e.pts.size() / 4) + 6; }
  if (getenv("NS_HILLSTART") && !W.S.hillEdges.empty()) {   // tests: begin at the foot of the mountain road
    int he = W.S.hillEdges[size_t(std::clamp(atoi(getenv("NS_HILLSTART")), 0, int(W.S.hillEdges.size()) - 1))];   // (NS_HILLSTART=n: the n-th hill road; 0 or any word: the West Pass)
    const NetEdge &h = W.S.edges[size_t(he)];
    const RoadSample &hq = h.pts[6];
    W.spawn = v3(hq.x, W.S.height(hq.x, hq.z), hq.z); W.spawnYaw = atan2f(hq.tx, hq.tz);
    Car &pc = W.cars[size_t(W.playerIdx)];
    pc.pos = W.spawn; pc.yawP = pc.heading = W.spawnYaw; pc.bodyY = pc.pos.y; W.camYaw = W.spawnYaw;
    W.phys->placeCar(W.spawn.x, W.spawn.y, W.spawn.z, W.spawnYaw);
    if (W.autoDrive) { W.autoRoute = Route(); W.autoRoute.start(&W.S, he, 0); W.autoS = 12; }
  }
  if (getenv("NS_SKIDPAD")) {   // a flat slab high above the town, for measuring the car with nothing to hit
    W.spawn = v3(0, 400, 0); W.spawnYaw = 0; Car &pc = W.cars[size_t(W.playerIdx)];
    pc.pos = W.spawn; pc.yawP = pc.heading = 0; pc.bodyY = 400; W.camYaw = 0; W.phys->placeCar(0, 400, 0, 0);
    if (getenv("NS_PADPROPS")) for (int i = 0; i < 24; i++) W.phys->addBox(0.22f, 0.4f, 0.22f, (i % 2 ? 0.7f : -0.6f), 400.4f, 150 + i * 7.f, 0, i % 3 == 0 ? 3.f : i % 3 == 1 ? 18.f : 30.f);   // cones, crates and drums in the car's path, off centre
  }
  if (W.town.testSpawn(W.spawn, W.spawnYaw)) {   // tests: begin at a pump, a car wash, a shop, a level crossing...
    Car &pc = W.cars[size_t(W.playerIdx)];
    pc.pos = W.spawn; pc.yawP = pc.heading = W.spawnYaw; pc.bodyY = pc.pos.y; W.camYaw = W.spawnYaw;
    W.phys->placeCar(W.spawn.x, W.spawn.y, W.spawn.z, W.spawnYaw);
  }
  if (W.gar.baySpawn(W.S, W.spawn, W.spawnYaw)) {   // tests (NS_BAY=n): begin in front of a tuning garage
    Car &pc = W.cars[size_t(W.playerIdx)];
    pc.pos = W.spawn; pc.yawP = pc.heading = W.spawnYaw; pc.bodyY = pc.pos.y; W.camYaw = W.spawnYaw;
    W.phys->placeCar(W.spawn.x, W.spawn.y, W.spawn.z, W.spawnYaw);
  }
  if (const char *g = getenv("NS_GARAGE")) W.gar.open(atoi(g), getenv("NS_GCAR") ? atoi(getenv("NS_GCAR")) : W.carSel);   // tests: straight to a garage screen
  if (const char *ks = getenv("NS_GKEYS")) for (const char *q = ks; *q; q++) if (*q >= '0' && *q <= '7') garageKey(*q - '0');   // tests: keys pressed there (Garage::key's numbers)
  W.crashTestInit();   // tests: NS_CRASH, NS_CRASHAT (crash_sim.inc)
  W.camPos = W.spawn - v3(sinf(W.spawnYaw), 0, cosf(W.spawnYaw)) * 7.6f + v3(0, 2.5f, 0); W.camLook = W.spawn;
}

// (also called on its own when the camera is moved after the frame was made: photo mode, test shots)
void World::treesFor(const Camera &cam, FrameData &out) {
  if (out.baseInst == 0 || out.baseInst > out.inst.size() || out.baseDraws > out.draws.size()) return;
  out.inst.resize(out.baseInst); out.draws.resize(out.baseDraws);
  // ---- trees and shrubs as real models, wherever the camera is close enough to tell (their picture cards stand in beyond) ----
  if (!d->S.plantInst.empty()) {
    const Scene &S = d->S;
    const float C = 40.f, NEAR = 82.f;
    static std::vector<std::vector<uint32_t>> grid; static int gw = 0, gh = 0;
    if (grid.empty()) {
      gw = int((S.x1 - S.x0 + 800) / C) + 1; gh = int((S.z1 - S.z0 + 1600) / C) + 1; grid.resize(size_t(gw) * gh);
      for (size_t i = 0; i < S.plantInst.size(); i++) { int gx = int((S.plantInst[i].x - S.x0 + 400) / C), gz = int((S.plantInst[i].z - S.z0 + 800) / C); if (gx >= 0 && gz >= 0 && gx < gw && gz < gh) grid[size_t(gz) * gw + gx].push_back(uint32_t(i)); }
    }
    static std::vector<std::vector<InstanceData>> by;
    by.resize(S.models.size()); for (auto &v : by) v.clear();
    simd_float3 cp = cam.pos, fw = simd_normalize(cam.target - cam.pos);
    int cx = int((cp.x - S.x0 + 400) / C), cz = int((cp.z - S.z0 + 800) / C), rr = int(NEAR / C) + 1;
    for (int gz = cz - rr; gz <= cz + rr; gz++) for (int gx = cx - rr; gx <= cx + rr; gx++) {
      if (gx < 0 || gz < 0 || gx >= gw || gz >= gh) continue;
      for (uint32_t i : grid[size_t(gz) * gw + gx]) {
        const Scene::PlantInst &t = S.plantInst[i];
        simd_float3 rel = simd_make_float3(t.x - cp.x, 0, t.z - cp.z);
        float d2 = rel.x * rel.x + rel.z * rel.z, reach = S.models[size_t(t.model)].radius * t.scale + 3;
        if (d2 > NEAR * NEAR || rel.x * fw.x + rel.z * fw.z < -reach) continue;   // too far, or wholly behind the camera
        float c = cosf(t.yaw) * t.scale, sn = sinf(t.yaw) * t.scale;
        simd_float4x4 m = simd_matrix(simd_make_float4(c, 0, -sn, 0), simd_make_float4(t.lean[0] * t.scale, t.scale, t.lean[1] * t.scale, 0), simd_make_float4(sn, 0, c, 0), simd_make_float4(t.x, t.y, t.z, 1));
        by[size_t(t.model)].push_back({m, m, simd_make_float4(t.tint[0], t.tint[1], t.tint[2], 1)});
      }
    }
    for (size_t m = 0; m < by.size(); m++) {
      if (by[m].empty()) continue;
      uint32_t first = uint32_t(out.inst.size());
      out.inst.insert(out.inst.end(), by[m].begin(), by[m].end());
      for (const MeshRange &part : S.models[m].parts) out.draws.push_back({part, first, uint32_t(by[m].size()), false});
    }
    if (getenv("NS_TREESTAT")) { size_t ni = 0, nt = 0, nm = 0; for (size_t m = 0; m < by.size(); m++) if (!by[m].empty()) { nm++; ni += by[m].size(); for (auto &p : S.models[m].parts) nt += size_t(p.count) / 3 * by[m].size(); } fprintf(stderr, "treestat: %zu model kinds, %zu instances, %zuk triangles\n", nm, ni, nt / 1000); }
  }
}

void World::update(float realDt, FrameData &out) {
  Impl &W = *d;
  // the car's grime is kept by the garage; World::dirt is the same number for whoever else wants it (the car wash sets it to 0)
  struct DirtSync { World &w; Garage &g; int c; DirtSync(World &w_, Garage &g_, int c_) : w(w_), g(g_), c(c_) { if (w.dirt != g.dirtSeen) g.wear[c].dirt = w.dirt; } ~DirtSync() { w.dirt = g.dirtSeen = g.wear[c].dirt; } } dirtSync(*this, W.gar, W.carSel & 3);
  if (W.gar.mode) { W.gar.frame(W.S, realDt, out); return; }   // a garage screen is up: the street waits
  float dt = realDt * W.timeScale;   // the world's clock; the camera keeps (mostly) real time
  W.timeD += double(dt); W.time = float(W.timeD);   // summed in double: a float clock runs 3% slow after a day
  out.inst.clear(); out.draws.clear(); out.spots.clear();
  InstanceData ident{matrix_identity_float4x4, matrix_identity_float4x4, simd_make_float4(1, 1, 1, 1)};
  out.inst.push_back(ident);
  W.updateTrain(dt);
  W.show.cool -= dt; W.show.scatter -= dt;
  W.updatePolice(dt);
  W.trafficTick(dt);
  W.crashPre(dt);   // every vehicle near the player gets a body with its weight for this step (crash_sim.inc)
  for (auto &r : W.cars) {
    if (r.hidden || r.scripted == 2) continue;
    if (r.crash) continue;   // struck: the physics has it
    if (r.player) { W.updatePlayer(r, dt); if (W.town.washed) dirt = 0; continue; }
    if (W.town.busModel(r.model)) r.capV = W.town.busCap(r.pos, r.dir(), r.v, dt);   // the bus pulls up at its stops
    W.updateCar(r, dt);
    W.trafficCar(r, dt);
    // safety net: a car whose state has gone invalid is put back on a road instead of poisoning everything around it
    if (!r.player && !(std::isfinite(r.heading) && std::isfinite(r.pos.x) && std::isfinite(r.pos.z) && std::isfinite(r.v) && std::isfinite(r.offset) && std::isfinite(r.beta))) {
      if (getenv("NS_STATS")) fprintf(stderr, "RESET t=%.1f %s\n", W.time, r.npc ? "npc" : "racer");
      int ei = 0;
      for (int tries = 0; tries < 60; tries++) { ei = int(rnd() * float(W.S.edges.size())) % int(W.S.edges.size()); if (W.S.edges[size_t(ei)].cls != 2 && W.S.edges[size_t(ei)].pts.size() > 40) break; }
      Car fresh;
      fresh.model = r.model; fresh.p = r.p; fresh.npc = r.npc; fresh.police = r.police; fresh.tint = r.tint; fresh.bias = r.bias; fresh.v = 6; fresh.tk = r.tk; fresh.lane = r.lane; fresh.sign = r.sign; fresh.route.clsW[0] = r.route.clsW[0]; fresh.route.clsW[1] = r.route.clsW[1]; fresh.route.clsW[2] = r.route.clsW[2];
      if (r.stunt == 3 && W.show.active) { W.show.active = false; W.show.cool = 45; }   // its burnout ends with it
      if (r.police) { fresh.hidden = true; fresh.pos = v3(1e6f, 0, 1e6f); fresh.v = 0; W.chase.state = 0; W.chase.target = -1; }   // a broken patrol car just ends its chase
      r = fresh;
      if (r.police) continue;
      r.route.start(&W.S, ei, 0);
      r.s = 8;
      { Frame f0 = r.route.at(8); r.pos = f0.pos + f0.side * r.offset; r.heading = atan2f(f0.tan.x, f0.tan.z); }   // (placed at once, not left at the origin for a frame)
    }
  }
  W.collisions();
  W.crashPost(dt);   // what was knocked loose or struck in this step (crash_sim.inc)
  if (W.modes) W.modes->update(dt);
  if (W.play) W.playCamera(realDt, out); else W.director(realDt, out);
  W.trafficCamera(out);

  // last frame's transforms are remembered by slot; when a car appears or vanishes every later slot shifts, so that frame carries no history
  int hiddenNow = 0;
  for (size_t ci = 0; ci < W.cars.size(); ci++) hiddenNow += W.cars[ci].hidden ? int(ci * 7 + 1) : 0;   // (which cars, not just how many: traffic comes and goes)
  bool slotsMoved = hiddenNow != W.lastHidden || W.cars.size() != W.lastCars;
  W.lastHidden = hiddenNow; W.lastCars = W.cars.size();
  auto push = [&](const simd_float4x4 &m, simd_float4 tint) {
    size_t i = out.inst.size();
    if (W.prevModel.size() <= i) W.prevModel.resize(i + 1, m);
    out.inst.push_back({m, out.cut || slotsMoved ? m : W.prevModel[i], tint});
    W.prevModel[i] = m;
    return uint32_t(i);
  };
  const simd_float4 white = simd_make_float4(1, 1, 1, 1);
  V3 cam = out.cam.pos;
  struct Near { float d; const Car *c; };
  std::vector<Near> npcNear;
  for (auto &r : W.cars) {
    if (r.hidden) continue;
    const CarModel &M = *r.model;
    simd_float4x4 car = translate(r.pos + v3(0, 0.02f, 0)) * rotYm(r.yaw()) * rotXm(r.pitch) * rotZm(r.rollGeo);
    simd_float4x4 body = car * translate(v3(0, r.heave, 0)) * rotZm(r.roll) * rotXm(r.squat);
    if (r.player && W.phys) body = W.pBody;
    if (r.crash && size_t(&r - &W.cars[0]) < W.crCar.size()) car = body = W.crCar[size_t(&r - &W.cars[0])].xf * translate(v3(0, 0.02f, 0));   // struck: where the physics has it
    bool own = r.player && W.phys && W.gar.drawPlayer(out, push, W.S, W.carSel, W.pBody, W.pWheel, W.time);   // the player's car as tuned, worn and dented
    int show = W.trafficShow(r, out.cam);   // traffic out of the picture keeps its instance slots but is not drawn (0), far off it is drawn without wheels (1)
    if (!own) { uint32_t bi = push(body, r.npc || r.police ? r.tint : simd_make_float4(M.paint[0], M.paint[1], M.paint[2], 1)); if (show) out.draws.push_back({M.body, bi, 1, r.rt > 0}); }   // (the racers' paint is stored white: see garagekit.cpp)
    // the people aboard (occupants.inc): always drawn from the body's own matrix, so they go wherever the vehicle goes
    if (r.player && W.phys) occupants::player(W.carSel, body, r.steerS, r.yawRate * hypotf(r.pvx, r.pvz), hypotf(r.pvx, r.pvz), dt);
    else if (show && r.scripted != 2) { int key = r.tk >= 0 ? trafficTypes()[size_t(r.tk)].model : (&M >= W.S.cars.data() && &M < W.S.cars.data() + W.S.cars.size()) ? occupants::PLAYER + int(&M - W.S.cars.data()) : -1; if (key >= 0) occupants::vehicle(key, uint32_t(r.blinkP * 65521.f) * 31u + uint32_t(&r - W.cars.data()), uint32_t(out.inst.size()) - 1); }
    uint32_t w0 = 0;
    int k = 0;
    if (!own && M.wheel.count) for (float z : {M.zF, M.zR}) for (float sx : {-1.f, 1.f}) {
      bool turned = M.mirrorWheel && sx < 0;   // a one-sided wheel mesh is spun round for the far side
      float spin = (z > 0 ? r.spinF : r.spinR) * (turned ? -1.f : 1.f);
      simd_float4x4 m = car * translate(v3(sx * M.track, M.wheelR, z)) * rotYm((z > 0 ? r.steer : 0) + (turned ? PI : 0)) * rotZm((turned ? -sx : sx) * 0.05f) * rotXm(spin);
      if (r.player && W.phys) m = W.pWheel[k] * rotYm(turned ? PI : 0.f);
      uint32_t wi = push(m, white);
      if (k++ == 0) w0 = wi;
    }
    if (!own && M.wheel.count && show > 1) out.draws.push_back({M.wheel, w0, 4, r.rt > 1});
    if (!r.npc && !r.dark) {
      // low-beam headlight: one wide spot per racer, aimed slightly down
      V3 fwd = r.fwd(), hp = r.pos + fwd * ((M.head[1] > 0 ? M.head[2] : M.L / 2) + 0.05f) + v3(0, M.head[1] > 0 ? M.head[1] : 0.62f, 0), dir = simd_normalize(fwd + v3(0, -0.035f, 0));
      { Spot beam{simd_make_float4(hp.x, hp.y, hp.z, 70), simd_make_float4(dir.x, dir.y, dir.z, cosf(0.62f)), simd_make_float4(1.0f, 0.93f, 0.82f, 0) * (r.player ? W.gar.headColour(W.carSel) * 1.5f : simd_make_float4(1, 1, 1, 1)) * 900.f};
        if (r.player) out.spots.insert(out.spots.begin(), beam); else out.spots.push_back(beam); }   // only eight beams reach the picture: the driver's own is always one of them
      if (r.police) {   // the red beacon sweeps the street
        float a = W.time * 9.f;
        V3 bd = simd_normalize(v3(cosf(a), -0.55f, sinf(a)));
        out.spots.push_back({simd_make_float4(r.pos.x, r.pos.y + 1.75f, r.pos.z, 30), simd_make_float4(bd.x, bd.y, bd.z, cosf(0.75f)), simd_make_float4(1.0f, 0.04f, 0.02f, 0) * 520.f});
      }
    } else if (r.npc) npcNear.push_back({simd_distance_squared(r.pos, cam), &r});   // (a car hiding with its lights off gets no beam)
  }
  // a soft, cool fill from beside the camera keeps the featured car readable against the dark (the film crew's light)
  {
    const Car &hero = W.cars[size_t(W.car)];
    V3 to = hero.pos + v3(0, 0.6f, 0) - cam; float d = simd_length(to);
    if (d > 2 && d < 34) {
      V3 fp = cam + v3(0, 1.6f, 0), fd = simd_normalize(hero.pos + v3(0, 0.5f, 0) - fp);
      float k = clampf(d / 9.f, 0.5f, 2.2f);
      out.spots.push_back({simd_make_float4(fp.x, fp.y, fp.z, 40), simd_make_float4(fd.x, fd.y, fd.z, cosf(0.42f)), simd_make_float4(0.72f, 0.82f, 1.0f, 0) * (95.f * k * k)});
    }
  }
  // the nearest traffic gets real headlights too (eight spots in all)
  std::sort(npcNear.begin(), npcNear.end(), [](const Near &a, const Near &b) { return a.d < b.d; });
  for (size_t i = 0; i < npcNear.size() && out.spots.size() < 8; i++) {
    const Car &r = *npcNear[i].c;
    V3 fwd = r.fwd(), hp = r.pos + fwd * (r.model->L / 2 + 0.05f) + v3(0, 0.62f, 0), dir = simd_normalize(fwd + v3(0, -0.05f, 0));
    out.spots.push_back({simd_make_float4(hp.x, hp.y, hp.z, 45), simd_make_float4(dir.x, dir.y, dir.z, cosf(0.6f)), simd_make_float4(1.0f, 0.9f, 0.76f, 0) * 520.f});
  }
  // parked cars in the coin car parks
  if (!W.trafficDrawParked(out)) for (auto &pk : W.S.parking) {
    // ordinary cars in the car parks: the racers' liveries belong on the road
    static const uint32_t PARKED[] = {0xe8e8e4, 0xa8acb0, 0x15161a, 0x1c2a4a, 0x6a1418, 0xcfc4a8, 0x3a5a7a, 0x2f3a33};
    const std::vector<CarModel> &pool = W.S.npcCars.empty() ? W.S.cars : W.S.npcCars;
    int pi = int(pk.w + fabsf(pk.x) * 0.37f);
    const CarModel &M = pool[size_t(pi % 3 == 0 ? 2 : 1) % pool.size()];
    Col pc = hex(PARKED[size_t(pi) % 8]);
    simd_float4x4 car = translate(v3(pk.x, 0.05f, pk.y)) * rotYm(pk.z);
    out.draws.push_back({M.body, push(car, simd_make_float4(pc.r, pc.g, pc.b, 1)), 1, true});
    uint32_t w0 = 0; int k = 0;
    for (float z : {M.zF, M.zR}) for (float sx : {-1.f, 1.f}) {
      bool turned = M.mirrorWheel && sx < 0;
      uint32_t wi = push(car * translate(v3(sx * M.track, M.wheelR, z)) * rotYm((z > 0 ? 0.3f : 0) + (turned ? PI : 0.f)), white);
      if (k++ == 0) w0 = wi;
    }
    out.draws.push_back({M.wheel, w0, 4, true});
  }

  // trains, barriers, car-wash brushes, taxis, birds (after everything that keeps its transform history by slot)
  for (auto &c : W.cars) if (!c.hidden && c.v > 2.5f) W.town.movers.push_back(c.pos);
  W.town.draw(out, dt);
  bells = W.town.bells;
  // street lamps, and the breakable props of the game
  {
    std::vector<InstanceData> byType[16];
    for (auto &q : W.lamps) {
      float dx = q.p.x - cam.x, dz = q.p.z - cam.z;
      if (dx * dx + dz * dz > 170 * 170) continue;
      simd_float4x4 m = q.loose ? q.xf * translate(v3(0, -q.hy, 0)) : translate(q.p) * rotYm(q.yaw);
      byType[q.type].push_back({m, m, q.tint});
    }
    for (auto &q : W.props) {
      float dx = q.p.x - cam.x, dz = q.p.z - cam.z;
      if (dx * dx + dz * dz > 110 * 110) continue;
      simd_float4x4 m = q.loose ? q.xf * translate(v3(0, -q.hy, 0)) * scalem(q.scale, q.scale, q.scale) : translate(q.p) * rotYm(q.yaw);
      byType[q.look >= 0 ? q.look : q.type].push_back({m, m, q.tint});
    }
    for (int t = 0; t < 16; t++) if (!byType[t].empty() && W.S.props[t].count) {
      uint32_t first = uint32_t(out.inst.size());
      out.inst.insert(out.inst.end(), byType[t].begin(), byType[t].end());
      out.draws.push_back({W.S.props[t], first, uint32_t(byType[t].size()), false});
    }
    W.crashDraw(out);   // the street furniture that can be knocked down, standing or lying (crash_sim.inc)
  }
  // ---- people: walk, cross, and get out of the way of cars ----
  std::vector<InstanceData> bodies[3], legs, arms, umbs;
  std::unordered_map<uint32_t, std::pair<MeshRange, std::vector<InstanceData>>> figures;
  W.pedPos.clear();
  W.carNearScramble = false;
  for (auto &c : W.cars) {
    V3 to = W.scramble - c.pos; float dd = simd_length(to);
    if (c.v > 3 && (dd < W.scrambleR + 4 || (dd < W.scrambleR + 38 && simd_dot(c.dir(), to) > 0.5f * dd))) W.carNearScramble = true;
  }
  bool wet = W.rain > 0.25f;
  {
    V3 cf = simd_normalize(out.cam.target - cam);
    size_t keep = 0;
    for (size_t i = 0; i < W.peds.size(); i++) {
      Ped &p = W.peds[i];
      if (p.temp > 0) {
        if (!W.show.active) p.temp = std::max(0.01f, p.temp - dt);
        const NetEdge &e = W.S.edges[size_t(p.edge)];
        const RoadSample &a = e.pts[std::min(e.pts.size() - 2, size_t(std::max(0.f, p.s)))];
        V3 to = v3(a.x, 0, a.z) - cam;
        bool unseen = simd_dot(to, cf) < 0 || simd_length(to) > 85;
        if (p.temp < 28 && hypotf(p.ox, p.oz) < 0.3f && unseen) continue;   // gone back inside
      }
      if (keep != i) W.peds[keep] = p;
      keep++;
    }
    W.peds.resize(keep);
  }
  int id = 0;
  crowd::begin(out.cam, W.time);
  for (auto &p : W.peds) {
    id++;
    V3 pos;
    float moveSpeed = 0, heading, metric = 1;
    bool backing = false, kerb = false;
    if (p.rag >= 0 && W.crashPedDown(p, dt, wet)) continue;   // knocked down, lying where they were thrown (crash_sim.inc)
    if (p.crTest) { if (!W.crashPedHit(p, p.p, p.heading, id)) { crowd::Frame cf; cf.pos = p.p; cf.heading = p.heading; cf.dt = dt; crowd::pose(p.an, cf); } continue; }   // (a test's bystander)
    if (p.seat) {   // on a bench: nothing to decide
      static const bool everyone = getenv("NS_PEDALL") != nullptr;
      if (everyone || simd_distance_squared(p.p, cam) < 95 * 95) { crowd::Frame cf; cf.pos = p.p; cf.heading = p.face; cf.dt = dt; cf.wet = wet; crowd::pose(p.an, cf); }
      continue;
    }
    if (p.agent) pos = p.p;
    else {
      const NetEdge &e = W.S.edges[size_t(p.edge)];
      size_t i = std::min(e.pts.size() - 2, size_t(std::max(0.f, p.s)));
      RoadSample a = e.pts[i];
      float o = p.side * (e.w / 2 + 0.35f + p.lane);
      if (crowd::ready()) {   // between the road's samples, not on them; and how far one sample is along this person's own line
        const RoadSample &b = e.pts[i + 1]; float fr = clampf(p.s - float(i), 0, 1);
        metric = std::max(0.3f, hypotf(b.x + b.tz * o - a.x - a.tz * o, b.z - b.tx * o - a.z + a.tx * o));
        a.x += (b.x - a.x) * fr; a.z += (b.z - a.z) * fr; a.tx += (b.tx - a.tx) * fr; a.tz += (b.tz - a.tz) * fr;
      }
      pos = v3(a.x + a.tz * o + p.ox, 0, a.z - a.tx * o + p.oz);
      float dx = pos.x - cam.x, dz = pos.z - cam.z;
      static const bool pedAll = getenv("NS_PEDALL") != nullptr;   // diagnostics: draw everyone (for free-camera shots)
      if (dx * dx + dz * dz > 95 * 95 && !pedAll) {   // people further away than this are a few pixels tall: not drawn, and whoever had run into the road drifts home
        if (p.temp <= 0) { float k = expf(-dt * 1.2f); p.ox *= k; p.oz *= k; p.panic = 0; }
        continue;
      }
      // (was) people further away than this are a few pixels tall
      heading = p.v != 0 ? atan2f(a.tx, a.tz) + (p.v < 0 ? PI : 0) : crowd::groupFacing(p.an, pos, p.face);
    }
    V3 flee; float urg;
    // which way is their own pavement (someone caught right in a car's path makes for it)
    V3 home = v3(0, 0, 0);
    if (p.agent) { float bd = 1e9f; for (auto &cn : W.corners) { float dd = simd_distance_squared(cn, pos); if (dd < bd) { bd = dd; home = cn - pos; } } }
    else { const NetEdge &he = W.S.edges[size_t(p.edge)]; const RoadSample &hs = he.pts[std::min(he.pts.size() - 2, size_t(std::max(0.f, p.s)))]; home = v3(hs.tz, 0, -hs.tx) * p.side; }
    if (p.stander < 0 && W.threat(pos, id, p.agent, flee, urg, home)) {
      // people take a moment to see what is coming, and some are slow about it (on the phone, or simply frozen): now and then one does not get clear
      uint32_t hs = uint32_t(id) * 2246822519u; hs ^= hs >> 15;
      float slow = 0.08f + 0.3f * float(hs & 255) / 255.f + (crowd::ready() && (p.an.carry == crowd::C_PHONE || p.an.carry == crowd::C_TEXT || p.an.role == crowd::R_PHONE || p.an.role == crowd::R_TEXT) ? 0.55f : 0.f) + ((hs >> 8) % 16 == 0 ? 0.9f : 0.f);
      p.react += dt;
      if (p.react > slow) { p.flee = flee; p.urg = urg; p.panic = std::min(1.f, p.panic + dt * 7); }
    } else { p.react = std::max(0.f, p.react - dt * 2); p.panic = std::max(0.f, p.panic - dt * (p.agent ? 1.6f : 0.9f)); }
    bool running = p.panic > 0.25f;
    if (running && !p.ran && p.urg > 0.4f) W.crFled++;   // (statistics: people who ran from a car)
    p.ran = running;
    W.crashPedReact(p, pos, running);   // somebody has just been knocked down nearby: look, step back
    if (W.crashPedHit(p, v3(pos.x, 0, pos.z), p.agent || p.settled ? p.heading : heading, id)) { W.crashPedDown(p, 0, wet); continue; }   // too slow: the car has got to them
    if (p.agent) {
      V3 to = p.tgt - p.p; float dist = simd_length(to);
      if (dist < 1.2f) {   // reached the far pavement: turn round and cross to another corner
        int nb = (p.edge + 1 + int(rnd() * float(W.corners.size() - 1))) % int(W.corners.size());
        p.edge = nb; p.tgt = W.corners[size_t(nb)] + v3(rndr(-2.5f, 2.5f), 0, rndr(-2.5f, 2.5f));
        to = p.tgt - p.p; dist = simd_length(to);
      }
      V3 vel = running ? p.flee * (2.6f + 3.6f * p.urg) : to * (p.speed / std::max(dist, 0.01f));
      // wait on the kerb while a car is coming through, like a red man
      kerb = !running && W.carNearScramble && simd_dot(to, W.scramble - p.p) > 0 && simd_distance(p.p, W.scramble) > W.scrambleR - (crowd::ready() && p.an.state != crowd::S_WALK && p.an.state != crowd::S_START ? 2.6f : 0.8f);
      if (crowd::ready() && !running) { float tn, d = crowd::walk(p.an, dt, !kerb, 0, &tn); vel = to * (d / std::max(dt, 1e-4f) / std::max(dist, 0.01f)); }   // the stride sets the pace, and slows to a stop at the kerb
      else if (kerb) vel = v3(0, 0, 0);
      p.p += vel * dt;
      pos = p.p; moveSpeed = simd_length(vel);
      float wantH = moveSpeed > 0.05f ? atan2f(vel.x, vel.z) : atan2f(to.x, to.z), dh = atan2f(sinf(wantH - p.heading), cosf(wantH - p.heading));
      p.heading += dh * (1 - expf(-dt * (running ? 14.f : 6.f)));
      heading = p.heading;
    } else {
      const NetEdge &e = W.S.edges[size_t(p.edge)];
      V3 basePos = pos - v3(p.ox, 0, p.oz);
      bool gather = W.show.active && !running && p.stander < 0 && simd_distance(basePos, W.show.pos) < 27;
      if (W.show.scatter > 0 && simd_distance(pos, W.show.pos) < 15) {   // the car lurches: everybody jumps back and runs up the street
        V3 radial = pos - W.show.pos; radial.y = 0; float rl = std::max(0.1f, simd_length(radial));
        p.flee = simd_normalize(radial / rl + W.show.tan * (simd_dot(radial, W.show.tan) > 0 ? 0.2f : -1.3f));
        p.urg = 0.75f; p.panic = 1; running = true; gather = false;
      }
      if (gather) {   // a ragged ring round the car, open in front of it
        uint32_t hs = uint32_t(id) * 2654435761u;
        float h1 = float(hs & 1023) / 1023.f, h2 = float((hs >> 10) & 1023) / 1023.f;
        V3 sideV = v3(W.show.tan.z, 0, -W.show.tan.x);
        float sdg = simd_dot(basePos - W.show.pos, sideV) >= 0 ? 1.f : -1.f, ang = (0.62f + h1 * 2.35f) * sdg, rad = 5.6f + h2 * 2.6f + 0.5f * sinf(h1 * 40);
        V3 tgtP = W.show.pos + W.show.tan * (cosf(ang) * rad - 1.2f) + sideV * (sinf(ang) * rad);
        V3 dv = tgtP - pos; dv.y = 0; float dl = simd_length(dv);
        if (dl > 0.2f) { float st = std::min(dl, 3.1f * dt); p.ox += dv.x / dl * st; p.oz += dv.z / dl * st; moveSpeed = 3.1f; heading = atan2f(dv.x, dv.z); }
        else { heading = atan2f(W.show.pos.x - pos.x, W.show.pos.z - pos.z); p.cheer = 1.0f; p.act = (hs >> 20) % 3 == 0 ? 2 : 1; p.lookX = W.show.pos.x; p.lookZ = W.show.pos.z; }
      } else if (running) {
        float sp = 2.4f + 3.2f * p.urg;
        backing = crowd::ready() && p.urg < 0.5f && W.show.scatter <= 0;   // a car still some way off: step back from the kerb, keeping an eye on it
        if (backing) sp = 1.0f;
        float lBefore = hypotf(p.ox, p.oz);
        p.ox += p.flee.x * sp * dt; p.oz += p.flee.z * sp * dt;
        // people run at most a few metres from their spot (further when scattering from a burnout), and are never snapped back
        float l = hypotf(p.ox, p.oz), lim = std::max(lBefore, W.show.scatter > 0 || simd_distance(pos, W.show.pos) < 20 ? 22.f : 4.5f);   // never below where they already stand: no snapping inward
        if (l > lim) { p.ox *= lim / l; p.oz *= lim / l; }
        moveSpeed = sp; heading = backing ? atan2f(-p.flee.x, -p.flee.z) : atan2f(p.flee.x, p.flee.z);
      } else {
        float l = hypotf(p.ox, p.oz);
        if (l > 0.02f) { float back = l > 5 ? 2.0f : 1.3f, st = std::min(l, back * dt); p.ox -= p.ox / l * st; p.oz -= p.oz / l * st; moveSpeed = back; heading = atan2f(-p.ox, -p.oz); }
        else if (p.v != 0 && crowd::ready()) {
          // walking comes from the motion capture: it says how far this frame carries the person, slows them to a stop
          // before the end of the pavement or a shop window, and turns them round on the spot
          float hi = float(e.pts.size()) - 3;
          bool shortE = hi < 12, end = !shortE && (p.v > 0 ? p.s > hi - 1.5f : p.s < 3.5f);
          if (end && crowd::standing(p.an)) { p.v = -p.v; end = false; heading += PI; }
          if (p.pause > 0) p.pause -= dt;
          if (p.pause > 0 && crowd::standing(p.an)) { float out = (id & 3) ? 1.f : -1.f; const RoadSample &w = e.pts[std::min(e.pts.size() - 2, size_t(std::max(0.f, p.s)))]; heading = atan2f(w.tz * p.side * out, -w.tx * p.side * out); }
          float turned, d = crowd::walk(p.an, dt, p.pause <= 0 && !end, p.settled ? atan2f(sinf(heading - p.heading), cosf(heading - p.heading)) : 0, &turned);
          p.heading += turned;
          p.s += (p.v > 0 ? d : -d) / metric;
          if (shortE && (p.s > hi || p.s < 2)) { p.v = -p.v; p.s = clampf(p.s, 2, hi); }
          moveSpeed = d / std::max(dt, 1e-4f);
          if (!p.jog && p.pause <= 0 && rnd() < dt * 0.008f) p.pause = rndr(9, 18);
          static const float testPause = getenv("NS_PEDPAUSE") ? float(atof(getenv("NS_PEDPAUSE"))) : -1;   // diagnostics: everybody stops at a shop window at this moment
          if (testPause >= 0 && W.time >= testPause && W.time < testPause + dt) p.pause = 9;
        } else if (p.v != 0) {
          if (p.pause > 0) {   // stopped to look in a shop window (or back at the street)
            p.pause -= dt;
            const RoadSample &w = e.pts[std::min(e.pts.size() - 2, size_t(std::max(0.f, p.s)))];
            float out = (id & 3) ? 1.f : -1.f;
            heading = atan2f(w.tz * p.side * out, -w.tx * p.side * out);
          } else {
            { const RoadSample &nx = e.pts[size_t(clampf(p.s + (p.v > 0 ? 2.f : -2.f), 0, float(e.pts.size() - 1)))]; if (!W.town.pedHold(pos.x, pos.z, pos.x + nx.x - a2x(e, p.s))) p.s += p.v * dt; }   // nobody walks round a closed barrier
            float hi = float(e.pts.size()) - 3;
            if (p.s > hi || p.s < 2) { p.v = -p.v; p.s = clampf(p.s, 2, hi); }
            moveSpeed = fabsf(p.v);
            if (!p.jog && rnd() < dt * 0.03f) p.pause = rndr(3, 8);
          }
        }
      }
    }
    // anyone standing still turns to watch a racer go by; the fans among them clap, or jump when it is sideways
    if (!running && moveSpeed < 0.05f) {
      const Car *near = nullptr; float bd = 32 * 32;
      for (auto &c : W.cars) { if (c.npc || c.hidden || c.police) continue; float d2 = simd_distance_squared(c.pos, pos); if (c.v > 8 && d2 < bd) { bd = d2; near = &c; } }   // drifters, and the player
      if (near) { if (p.cheer <= 0) p.act = !p.fan ? 0 : (fabsf(near->beta) > 0.3f && id % 3 == 0) ? 2 : 1; p.cheer = 1.8f; p.lookX = near->pos.x; p.lookZ = near->pos.z; }
    }
    if (p.cheer > 0) { p.cheer -= dt; if (moveSpeed < 0.05f && !running) heading = atan2f(p.lookX - pos.x, p.lookZ - pos.z); }
    if (!p.agent) {   // turn smoothly rather than snapping round
      if (!p.settled) { p.heading = heading; p.settled = true; }
      if (crowd::ready() && p.v == 0 && !running && moveSpeed < 0.05f) { float turned; crowd::walk(p.an, dt, false, atan2f(sinf(heading - p.heading), cosf(heading - p.heading)), &turned); p.heading += turned; }   // someone standing turns round with their feet
      if (!crowd::turning(p.an)) p.heading += atan2f(sinf(heading - p.heading), cosf(heading - p.heading)) * (1 - expf(-dt * (running ? 14.f : 7.f)));
      heading = p.heading;
    }
    p.phase = fmodf(p.phase + moveSpeed * dt * (running ? 3.4f : 5.2f), 128 * PI);
    float walk = p.phase;   // (no added bob or forward lean: the motion capture carries its own)
    float ground = p.agent ? lerpf(0.03f, 0.16f, smooth01(W.scrambleR + 0.2f, W.scrambleR + 1.4f, simd_distance(pos, W.scramble) * 1.0f)) : 0.16f;
    if (!p.agent && simd_distance(pos, W.show.pos) < 45) {
      float latS = fabsf((pos.x - W.show.pos.x) * W.show.tan.z - (pos.z - W.show.pos.z) * W.show.tan.x);
      ground = lerpf(0.03f, 0.16f, smooth01(W.show.half - 0.25f, W.show.half + 0.15f, latS));
    }
    simd_float4x4 m = translate(v3(pos.x, ground + W.S.height(pos.x, pos.z), pos.z)) * rotYm(heading) * scalem(p.h, p.h, p.h);
    if (!(std::isfinite(pos.x) && std::isfinite(pos.z))) continue;
    W.pedPos.push_back(pos);
    if (crowd::ready()) {   // a real character on a real skeleton (crowd.cpp skins and draws them)
      crowd::Frame cf;
      cf.pos = v3(pos.x, ground + W.S.height(pos.x, pos.z), pos.z); cf.heading = heading; cf.speed = moveSpeed; cf.dt = dt;
      cf.running = running; cf.backward = backing; cf.wet = wet; cf.kerb = kerb; cf.cheer = p.cheer > 0 && moveSpeed < 0.05f && !running ? p.act : 0;
      float bd = 15 * 15;   // a car passing close, or anything fast and loud a little further off, draws a look
      for (auto &c : W.cars) { if (c.hidden || fabsf(c.v) < 2.5f) continue; float d2 = simd_distance_squared(c.pos, pos) * (c.npc ? 2.2f : fabsf(c.v) > 14 ? 0.3f : 1.f); if (d2 < bd) { bd = d2; cf.hasLook = true; cf.look = c.pos; } }
      crowd::pose(p.an, cf);
      continue;
    }
    if (!W.S.people.empty()) {
      // open-source rigged figure: pick the baked frame for this point in the stride
      const PedModel &pm = W.S.people[size_t(p.look) % W.S.people.size()];
      auto frame = [&](const std::vector<MeshRange> &v, float rate) { p.cyc += rate * dt; p.cyc -= floorf(p.cyc); return v[size_t(p.cyc * float(v.size())) % v.size()]; };
      MeshRange fr = pm.idle;
      if (p.walker >= 0) {   // low-poly townsfolk on the move (they hurry rather than sprint when a car comes)
        const auto &v = W.S.walkers[size_t(p.walker)];
        if (moveSpeed >= 0.05f) { p.cyc += dt * moveSpeed / 1.5f; p.cyc -= floorf(p.cyc); }
        MeshRange sf = moveSpeed >= 0.05f ? v[size_t(p.cyc * float(v.size())) % v.size()] : W.S.standers[size_t(p.walker)][0];
        simd_float4x4 sm = translate(v3(pos.x, ground + W.S.height(pos.x, pos.z), pos.z)) * rotYm(heading) * scalem(p.h, p.h, p.h);
        auto &slot = figures[sf.first];
        slot.first = sf; slot.second.push_back({sm, sm, simd_make_float4(1, 1, 1, 1)});
        continue;
      }
      if (p.stander >= 0) {
        static const bool walkTest = getenv("NS_WALKTEST") != nullptr;   // diagnostics: show the generated stride on the standing groups
        const auto &v = walkTest ? W.S.walkers[size_t(p.stander)] : W.S.standers[size_t(p.stander)];
        p.cyc += dt / 6.67f; p.cyc -= floorf(p.cyc);
        MeshRange sf = v[size_t(p.cyc * float(v.size())) % v.size()];
        simd_float4x4 sm = translate(v3(pos.x, ground + W.S.height(pos.x, pos.z), pos.z)) * rotYm(heading) * scalem(p.h, p.h, p.h);
        auto &slot = figures[sf.first];
        slot.first = sf; slot.second.push_back({sm, sm, simd_make_float4(1, 1, 1, 1)});
        continue;
      }
      if (running || moveSpeed > 2.4f) fr = frame(pm.run, moveSpeed / 2.7f);                 // fleeing, or out for a jog
      else if (moveSpeed >= 0.05f) fr = frame(pm.walk, moveSpeed / 1.45f);
      else if (p.cheer > 0 && p.act == 2 && !pm.jump.empty()) fr = frame(pm.jump, 1.0f);
      else if (p.cheer > 0 && p.act == 1 && !pm.clap.empty()) fr = frame(pm.clap, 1.5f);
      simd_float4x4 fm = translate(v3(pos.x, ground + W.S.height(pos.x, pos.z), pos.z)) * rotYm(heading) * scalem(p.h, p.h, p.h);
      auto &slot = figures[fr.first];
      slot.first = fr; slot.second.push_back({fm, fm, p.tint});
      if (wet && p.umb && !running) { simd_float4x4 um = fm * translate(v3(-0.2f, 0.98f, 0.14f)) * rotXm(-0.06f); umbs.push_back({um, um, p.umbTint}); }
      continue;
    }
    bodies[p.body].push_back({m, m, p.tint});
    float swing = moveSpeed > 0 ? sinf(walk) * (running ? 0.95f : 0.55f) : 0;
    float sh = p.body == 1 ? 1.33f : 1.38f, sw = p.body == 1 ? 0.2f : p.body == 2 ? 0.235f : 0.225f;
    bool umb = wet && p.umb && !running;
    for (float sg : {1.f, -1.f}) {
      simd_float4x4 lm = m * translate(v3(sg * 0.085f, 0.86f, 0)) * rotXm(swing * sg);
      legs.push_back({lm, lm, p.legTint});
      float ax = running ? -2.5f + sinf(walk * 2 + sg) * 0.35f : (umb && sg < 0) ? -1.0f : -swing * sg * 0.8f;
      simd_float4x4 am = m * translate(v3(sg * sw, sh, 0)) * rotZm(sg * (running ? 0.35f : 0.07f)) * rotXm(ax);
      arms.push_back({am, am, p.tint});
    }
    if (umb) { simd_float4x4 um = m * translate(v3(-0.2f, 1.1f, 0.3f)) * rotXm(-0.08f); umbs.push_back({um, um, p.umbTint}); }
  }
  auto flush = [&](std::vector<InstanceData> &v, MeshRange range) {
    if (v.empty() || !range.count) return;
    uint32_t first = uint32_t(out.inst.size());
    out.inst.insert(out.inst.end(), v.begin(), v.end());
    out.draws.push_back({range, first, uint32_t(v.size()), false});
  };
  static const bool noPeds = getenv("NS_NOPEDS") != nullptr, stats = getenv("NS_STATS") != nullptr;
  if (!noPeds) {
    crowd::flush(W.S, out);
    occupants::flush(W.S, out);
    for (auto &kv : figures) flush(kv.second.second, kv.second.first);
    for (int b = 0; b < 3; b++) flush(bodies[b], W.S.pedBody[b]);
    flush(legs, W.S.pedLeg); flush(arms, W.S.pedArm); flush(umbs, W.S.umbrella);
  }
  if (W.wx.env.season == SUMMER && W.S.festival.count) out.draws.push_back({W.S.festival, 0, 1, false});   // festival week (instance 0: the town's own frame)
  out.baseInst = out.inst.size(); out.baseDraws = out.draws.size();
  treesFor(out.cam, out);
  if (getenv("NS_NOSPOTS") && out.spots.size() > 4) out.spots.resize(4);
  for (auto &sp : out.spots) sp.color *= W.wx.env.lightsOn;   // headlights go off with the street lamps after dawn
  static int fc = 0;
  if (stats && fc % 600 == 300) {
    for (size_t i = 0; i < W.cars.size(); i++) if (W.cars[i].stall > 6 && !W.cars[i].police) fprintf(stderr, "STALL t=%.0f %s%zu for %.0fs why=%d at %.0f %.0f\n", W.time, W.cars[i].npc ? "npc" : "racer", i, W.cars[i].stall, W.cars[i].why, W.cars[i].pos.x, W.cars[i].pos.z);
  }
  if (stats && ++fc % 120 == 0 && getenv("NS_VERBOSE")) {
    float sb = 0; int sliding = 0;
    for (auto &c : W.cars) { sb += fabsf(c.beta); if (fabsf(c.beta) > 0.12f) sliding++; }
    fprintf(stderr, "t=%.1f peds drawn %zu, parts %zu, marks %zu, sliding cars %d, mean |beta| %.2f, racer v %.1f %.1f %.1f %.1f beta %.2f %.2f %.2f %.2f\n", W.time, legs.size() / 2, W.parts.size(), W.marks.size(), sliding, sb / W.cars.size(),
            W.cars[0].v, W.cars[1].v, W.cars[2].v, W.cars[3].v, W.cars[0].beta, W.cars[1].beta, W.cars[2].beta, W.cars[3].beta);
  }

  static const bool noFx = getenv("NS_NOFX") != nullptr;
  if (noFx) out.particles.clear(); else { W.effects(dt, out); if (W.modes) W.modes->effects(out); }
}
