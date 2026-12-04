// Things to do: every activity's rules, scoring and saved bests. See modes.h for how this meets the rest of the game.
//
// Test hooks (all offline, with --shot):
//   NS_MODETEST=drift:N | touge | loop | delivery:N | meet | race:N | hunts | hunt:N   start that activity at once, driven by the test pilot
//   NS_MODETEST=marker:N  drive up to marker N and stop on it (the real way in)      NS_MODEESC=5  abandon five seconds into the run
//   NS_MODEAI=0.7         scales the rivals' pace (to see the winning side of each result)
//   NS_MODEPACE=1.0       the test pilot's pace          NS_CLOCK=1:30   the time of night (the meet runs 0:00 to 4:00)
//   NS_SAVE=path          where bests are kept (default: nightstreet_save.txt beside the executable)
//   NS_MODEDEBUG=1        print the courses as built
// The course guide, WRONG WAY, the rivals and the race itself are in modes_race.inc (with their own test hooks).
#include "modes.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <queue>
#include <mach-o/dyld.h>

namespace {
const float PI = 3.14159265f;
float clampf(float v, float a, float b) { return std::min(b, std::max(a, v)); }
float wrapPi(float a) { return atan2f(sinf(a), cosf(a)); }
std::string fmt(const char *f, ...) { char b[256]; va_list ap; va_start(ap, f); vsnprintf(b, sizeof b, f, ap); va_end(ap); return b; }
std::string stopwatch(float t) { if (!(t >= 0)) t = 0; int m = int(t / 60); return fmt("%d:%05.2f", m, double(t - m * 60)); }
std::string commas(double v) {
  char b[32]; snprintf(b, sizeof b, "%lld", (long long)floor(v + 0.5));
  std::string s = b, o; int n = 0;
  for (size_t i = s.size(); i-- > 0;) { o.insert(o.begin(), s[i]); if (++n % 3 == 0 && i > 0 && s[i - 1] != '-') o.insert(o.begin(), ','); }
  return o;
}

// ---- tuning: everything a play-tester will want to change is here ----
const float DWELL = 1.0f, MARK_R = 4.5f;                 // stop this long, this close to a marker, to start
const float STOP_V = 4.0f;                               // 'stopped' means under 14 km/h: the cars creep at about 10 with no pedal pressed, and only the handbrake holds them still
const float DRIFT_MIN_SLIP = 0.17f, DRIFT_MIN_V = 7.f;   // a slide counts from about 10 degrees at 25 km/h
const float DRIFT_STRAIGHT = 1.4f;                       // seconds without sliding before the chain is banked
const float WALL_NEAR = 2.2f;                            // proximity bonus starts this far from a wall or barrier (m)
const float TOUGE_VMAX = 35.f;                           // the rival's top speed on the pass (m/s); TOUGE_PACE scales its cornering and acceleration
const float TOUGE_PACE = 0.86f, TOUGE_GAP = 30.f, TOUGE_BREAK = 90.f;   // chaser wins inside 30 m at the top; leader wins outright at 90 m
const float LOOP_TRAP_KMH = 140.f, LOOP_TRAP_BONUS = 0.02f, LOOP_NEAR_BONUS = 0.75f;   // seconds off per km/h over the trap speed; per near miss
const float MEET_PACE = 0.9f, MEET_VMAX = 37.f;           // the parked car you challenge
const float RACE_PACE = 0.84f, RACE_VMAX = 36.f;         // the slowest AI car; each one further up the grid is a little quicker
struct CargoKind { const char *name, *key; float g0, rate, impact; };
const CargoKind CARGO[3] = {{"Ramen", "ramen", 0.30f, 1.0f, 0.6f}, {"Cake", "cake", 0.42f, 0.6f, 2.0f}, {"Flowers", "flowers", 0.62f, 0.35f, 1.0f}};
const char *KIND_NAME[7] = {"DRIFT ZONE", "TOUGE BATTLE", "MIDNIGHT LOOP", "DELIVERY", "CAR MEET", "RACE", ""};
}  // namespace

// ---------------------------------------------------------------- paths
float MPath::dist(float s) const {
  if (d.empty()) return 0;
  if (s <= 0) return 0;
  size_t i = size_t(s);
  if (i + 1 >= d.size()) return d.back();
  return d[i] + (d[i + 1] - d[i]) * (s - float(i));
}
void MPath::at(float s, float &x, float &z, float &tx, float &tz) const {
  if (p.empty()) { x = z = 0; tx = 0; tz = 1; return; }
  s = clampf(s, 0, float(p.size() - 1));
  size_t i = std::min(p.size() - 1, size_t(s)), j = std::min(p.size() - 1, i + 1); float t = s - float(i);
  x = p[i].x + (p[j].x - p[i].x) * t; z = p[i].z + (p[j].z - p[i].z) * t; tx = p[i].tx; tz = p[i].tz;
}
float MPath::project(float x, float z, float hint, float *lateral) const {
  int n = int(p.size());
  if (n < 2) { if (lateral) *lateral = 0; return 0; }
  int h = std::clamp(int(hint), 0, n - 1), best = h; float bd = 1e18f;
  auto scan = [&](int a, int b, int step) { for (int i = std::max(0, a); i <= std::min(n - 1, b); i += step) { float dx = p[size_t(i)].x - x, dz = p[size_t(i)].z - z, dd = dx * dx + dz * dz; if (dd < bd) { bd = dd; best = i; } } };
  scan(h - 12, h + 70, 1);
  if (bd > 40 * 40) {   // lost: look further afield (a circuit: within half a lap either way, so laps are not confused)
    int win = lapLen > 0 ? int(lapLen * 0.45f) : n;
    scan(h - win, h + win, 3); int c = best; scan(c - 3, c + 3, 1);
  }
  int i = std::min(best, n - 2);
  auto seg = [&](int a, float &t, float &dd) { float ax = p[size_t(a)].x, az = p[size_t(a)].z, bx = p[size_t(a) + 1].x - ax, bz = p[size_t(a) + 1].z - az, l2 = bx * bx + bz * bz; t = l2 > 1e-6f ? clampf(((x - ax) * bx + (z - az) * bz) / l2, 0, 1) : 0; float qx = ax + bx * t - x, qz = az + bz * t - z; dd = qx * qx + qz * qz; };
  float t0, d0, t1 = 0, d1 = 1e18f; seg(i, t0, d0);
  if (i > 0) seg(i - 1, t1, d1);
  float s = d1 < d0 ? float(i - 1) + t1 : float(i) + t0;
  if (lateral) { const P &q = p[size_t(best)]; *lateral = (x - q.x) * q.tz - (z - q.z) * q.tx; }   // positive: left of the course
  return s;
}

// ---------------------------------------------------------------- the activities
struct Modes::Impl {
  ModeHost &H; const Scene &S;
  ModeHud hud; std::vector<ModeMarker> marks;
  std::map<std::string, double> sv; std::string savePath;

  struct Zone { std::string name, key; MPath path; bool barrier = false; };
  struct Course { std::string name, key; MPath path; int laps = 0, nAI = 4; };
  struct Drop { std::string name; float x, z; };
  struct Spot { float x, z; std::string name; };
  std::vector<Zone> zones; std::vector<Course> courses; std::vector<Drop> drops; std::vector<Spot> rests;
  MPath tougeUp, tougeDown, loopPath, sprintPath;
  struct Mk { float x, z; int kind, idx; std::string name; };
  std::vector<Mk> mk;

  // state
  bool started = false, test = false, page = false, swept = false, trainSeen = false; std::string testName; int testIdx = 0; float testPace = 1, aiK = 1;
  int act = -1, idx = 0, phase = 0, lockMk = -1, promptMk = -1, frame = 0;
  float t = 0, count = 0, dwell = 0, hint = 0, offT = 0, cardT = 0, cardX = 0, cardZ = 0, clearT = 0, now = 0, clockMin = 150, flashT = 0, aLong = 0, aLat = 0, msgT = 0;
  MPlayer P, P0; std::string msg;
  enum { PH_COUNT, PH_RUN, PH_INTER };
  struct { float score = 0, chain = 0, chainT = 0, straightT = 0, wall = 9, angle = 0, bestChain = 0, hitT = 0; int mult = 1; } dr;
  struct { int round = 0, wins = 0, slot = 8; bool lead = false; float gap = 0, endGap[2] = {0, 0}, passT = 0, interT = 0; bool won[2] = {false, false}; const MPath *path = nullptr; } tg;
  struct { float bonus = 0, top = 0, trapV[4] = {0, 0, 0, 0}, pendT = 0; int traps = 0, near = 0; bool pend = false; std::map<int, float> prev; } lp;
  struct { int cargo = 0, dest = 0, hits = 0, jobs = 0; float spill = 0, par = 0, g = 0, worst = 0, stopT = 0, lostT = 0; MPath path; } dl;
  struct Tuned { float x, z, yaw; int model, slot; simd_float4 tint; };
  struct { bool on = false; std::vector<Tuned> cars; int rival = -1; float flashBack = 0; bool won = false; } mt;
  struct Hunt { const char *key, *name, *hint; };
  static constexpr int NHUNT = 12;
  const Hunt HUNTS[NHUNT] = {
      {"sakura", "Under the cherry trees", "Your car among the blossom"},
      {"scramble", "Scramble in the rain", "At the big crossing while it rains"},
      {"fuel", "Fill her up", "Your car on a petrol station forecourt"},
      {"train", "Night train", "Your car and a passing train in one frame"},
      {"summit", "Top of the pass", "Your car at the summit lookout"},
      {"lighthouse", "Lighthouse Cape", "The lighthouse behind your car"},
      {"wheel", "The big wheel", "The bay's big wheel in the frame"},
      {"port", "Dockside", "Your car among the cranes at the port"},
      {"pagoda", "Old Town pagoda", "The pagoda in the frame, from close by"},
      {"bridge", "River bridge", "Your car on the cable-stayed bridge"},
      {"tower", "Tower Park", "The broadcasting tower above your car"},
      {"meet", "The meet", "Three tuned cars in one frame at the parking area"}};
  float routeS0 = 0, testSkill = 0.6f, wrongAt = -1; int wrongStage = 0;
#include "modes_race.inc"

  Impl(ModeHost &h, const Scene &s) : H(h), S(s) {
    if (const char *e = getenv("NS_SAVE")) savePath = e;
    else { char buf[2048]; uint32_t n = sizeof buf; if (_NSGetExecutablePath(buf, &n) == 0) { std::string p = buf; size_t k = p.rfind('/'); savePath = (k == std::string::npos ? std::string(".") : p.substr(0, k)) + "/nightstreet_save.txt"; } }
    load();
    build();
    if (const char *c = getenv("NS_CLOCK")) { int hh = 0, mm = 0; sscanf(c, "%d:%d", &hh, &mm); clockMin = float(((hh + 3) % 24) * 60 + mm); }   // minutes since 21:00
    if (const char *e = getenv("NS_MODETEST")) { test = true; testName = e; size_t k = testName.find(':'); if (k != std::string::npos) { testIdx = atoi(testName.c_str() + k + 1); testName = testName.substr(0, k); } }
    if (const char *e = getenv("NS_MODEPACE")) testPace = float(atof(e));
    if (const char *e = getenv("NS_MODEAI")) aiK = float(atof(e));
    if (const char *e = getenv("NS_PILOTSKILL")) testSkill = float(atof(e));
    if (const char *e = getenv("NS_MODEWRONG")) wrongAt = float(atof(e));
    diff = std::clamp(int(get("difficulty", 1)), 0, 2);
    if (const char *e = getenv("NS_DIFFICULTY")) diff = std::clamp(atoi(e), 0, 2);
  }

  // ---- saved bests: a plain text file, one "key value" per line ----
  void load() { FILE *f = fopen(savePath.c_str(), "r"); if (!f) return; char k[128]; double v; while (fscanf(f, "%127s %lf", k, &v) == 2) sv[k] = v; fclose(f); }
  void store() { FILE *f = fopen(savePath.c_str(), "w"); if (!f) return; for (auto &kv : sv) fprintf(f, "%s %.3f\n", kv.first.c_str(), kv.second); fclose(f); }
  double get(const std::string &k, double def = 0) const { auto it = sv.find(k); return it == sv.end() ? def : it->second; }
  bool has(const std::string &k) const { return sv.count(k) > 0; }
  bool better(const std::string &k, double v, bool lower) { bool b = !has(k) || (lower ? v < sv[k] : v > sv[k]); if (b) { sv[k] = v; store(); } return b; }

  // ---- the road network ----
  int nodeNear(float x, float z) const { int b = 0; float bd = 1e18f; for (size_t i = 0; i < S.nodes.size(); i++) { if (S.nodes[i].edges.empty()) continue; float d = hypotf(S.nodes[i].x - x, S.nodes[i].z - z); if (d < bd) { bd = d; b = int(i); } } return b; }
  bool route(int a, int b, std::vector<int> &out) const {   // shortest way from junction a to junction b, as a list of roads
    std::vector<float> dist(S.nodes.size(), 1e18f); std::vector<int> via(S.nodes.size(), -1);
    typedef std::pair<float, int> QE; std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
    dist[size_t(a)] = 0; q.push({0, a});
    while (!q.empty()) {
      auto [dd, n] = q.top(); q.pop();
      if (dd > dist[size_t(n)]) continue;
      if (n == b) break;
      for (int ei : S.nodes[size_t(n)].edges) {
        const NetEdge &e = S.edges[size_t(ei)];
        if (e.pts.size() < 7) continue;
        int o = e.a == n ? e.b : e.a; float nd = dd + float(e.pts.size()) * (e.cls == 2 ? 1.25f : 1.f);
        if (nd < dist[size_t(o)]) { dist[size_t(o)] = nd; via[size_t(o)] = ei; q.push({nd, o}); }
      }
    }
    if (a != b && via[size_t(b)] < 0) return false;
    std::vector<int> rev;
    for (int n = b; n != a;) { int ei = via[size_t(n)]; rev.push_back(ei); const NetEdge &e = S.edges[size_t(ei)]; n = e.a == n ? e.b : e.a; }
    out.insert(out.end(), rev.rbegin(), rev.rend());
    return true;
  }
  // the points of a course along these roads, laid out exactly as an AI car's route lays them (so its distance and ours agree)
  void lay(MPath &m) const {
    m.p.clear(); m.d.clear();
    int from = m.startNode;
    for (size_t k = 0; k < m.edges.size(); k++) {
      const NetEdge &e = S.edges[size_t(m.edges[k])];
      bool fwd = e.a == from; size_t n = e.pts.size();
      if (k > 0 && m.p.size() >= 2 && n >= 2) {
        const RoadSample &f0 = e.pts[fwd ? 0 : n - 1], &f1 = e.pts[fwd ? 1 : n - 2];
        MPath::P a = m.p.back(), a0 = m.p[m.p.size() - 2];
        float t0x = a.x - a0.x, t0z = a.z - a0.z, l0 = hypotf(t0x, t0z); if (l0 < 1e-5f) { t0x = 0; t0z = 1; l0 = 1; } t0x /= l0; t0z /= l0;
        float t1x = f1.x - f0.x, t1z = f1.z - f0.z, l1 = hypotf(t1x, t1z); if (l1 < 1e-5f) { t1x = t0x; t1z = t0z; l1 = 1; } t1x /= l1; t1z /= l1;
        float gap = hypotf(f0.x - a.x, f0.z - a.z), kk = std::max(2.f, gap * 0.45f);
        float c1x = a.x + t0x * kk, c1z = a.z + t0z * kk, c2x = f0.x - t1x * kk, c2z = f0.z - t1z * kk;
        int steps = std::max(4, int(gap * 1.1f));
        for (int i = 1; i < steps; i++) {
          float t = float(i) / steps, u = 1 - t;
          m.p.push_back({u * u * u * a.x + 3 * u * u * t * c1x + 3 * u * t * t * c2x + t * t * t * f0.x, u * u * u * a.z + 3 * u * u * t * c1z + 3 * u * t * t * c2z + t * t * t * f0.z, 0, 0, 0, e.w});
        }
      }
      for (size_t i = 0; i < n; i++) { const RoadSample &s = e.pts[fwd ? i : n - 1 - i]; m.p.push_back({s.x, s.z, 0, 0, 0, e.w}); }
      from = fwd ? e.b : e.a;
    }
    size_t n = m.p.size();
    if (n < 2) return;
    for (size_t i = 0; i < n; i++) {
      const MPath::P &a = m.p[i > 0 ? i - 1 : 0], &b = m.p[i + 1 < n ? i + 1 : n - 1];
      float tx = b.x - a.x, tz = b.z - a.z, l = hypotf(tx, tz);
      if (l > 1e-5f) { m.p[i].tx = tx / l; m.p[i].tz = tz / l; } else if (i > 0) { m.p[i].tx = m.p[i - 1].tx; m.p[i].tz = m.p[i - 1].tz; } else { m.p[i].tx = 0; m.p[i].tz = 1; }
    }
    for (size_t i = 1; i + 1 < n; i++) {
      float d = wrapPi(atan2f(m.p[i + 1].tx, m.p[i + 1].tz) - atan2f(m.p[i - 1].tx, m.p[i - 1].tz));
      m.p[i].k = d / std::max(0.5f, hypotf(m.p[i + 1].x - m.p[i - 1].x, m.p[i + 1].z - m.p[i - 1].z));
    }
    m.d.resize(n); m.d[0] = 0;
    for (size_t i = 1; i < n; i++) m.d[i] = m.d[i - 1] + hypotf(m.p[i].x - m.p[i - 1].x, m.p[i].z - m.p[i - 1].z);
  }
  MPath through(const std::vector<simd_float2> &way, int laps = 0) const {   // laps > 0: the waypoints close a circuit (last = first)
    MPath m;
    std::vector<int> nodes; for (auto &w : way) nodes.push_back(nodeNear(w.x, w.y));
    m.startNode = nodes[0];
    std::vector<int> lap;
    for (size_t k = 0; k + 1 < nodes.size(); k++) if (!route(nodes[k], nodes[k + 1], lap)) { m.edges.clear(); return m; }
    if (laps > 0) {
      MPath one; one.startNode = m.startNode; one.edges = lap; one.edges.push_back(lap[0]); lay(one);
      m.lapLen = float(one.p.size() - S.edges[size_t(lap[0])].pts.size());   // points from the start of one lap to the start of the next
      for (int l = 0; l <= laps; l++) m.edges.insert(m.edges.end(), lap.begin(), lap.end());
    } else m.edges = lap;
    lay(m);
    return m;
  }
  bool snapRoad(float x, float z, float &ox, float &oz, int *edge = nullptr, int *index = nullptr) const {
    float bd = 1e18f; bool ok = false;
    for (size_t ei = 0; ei < S.edges.size(); ei++) { const NetEdge &e = S.edges[ei]; if (e.pts.size() < 24) continue; for (size_t i = 8; i + 8 < e.pts.size(); i += 2) { float d = hypotf(e.pts[i].x - x, e.pts[i].z - z); if (d < bd) { bd = d; ox = e.pts[i].x; oz = e.pts[i].z; if (edge) *edge = int(ei); if (index) *index = int(i); ok = true; } } }
    return ok;
  }
  MPath wayTo(float fx, float fz, float tx, float tz) const {   // by road from one point to another, ending at the point itself
    MPath best; float sx, sz, ex, ez; int se = 0, si = 0, ee = 0, ei = 0;
    if (!snapRoad(fx, fz, sx, sz, &se, &si) || !snapRoad(tx, tz, ex, ez, &ee, &ei)) return best;
    const NetEdge &A = S.edges[size_t(se)], &B = S.edges[size_t(ee)];
    float bl = 1e18f;
    for (int sa : {A.a, A.b}) for (int eb : {B.a, B.b}) {
      MPath m; m.startNode = sa == A.a ? A.b : A.a;   // begins with the road we are on, towards its chosen end
      m.edges.push_back(se);
      if (!route(sa, eb, m.edges)) continue;
      if (m.edges.back() != ee) m.edges.push_back(ee);
      if (m.edges.size() >= 2 && m.edges[0] == m.edges[1]) continue;   // (would double back along the first road)
      lay(m);
      // trim to the two points themselves
      float s1 = 0, bd = 1e18f; for (size_t i = m.p.size(); i-- > 0 && i + 400 > m.p.size();) { float d = hypotf(m.p[i].x - ex, m.p[i].z - ez); if (d < bd) { bd = d; s1 = float(i); } }
      if (bd > 6) continue;
      float s0 = 0; bd = 1e18f; for (size_t i = 0; i < m.p.size() && i < 400; i++) { float d = hypotf(m.p[i].x - sx, m.p[i].z - sz); if (d < bd) { bd = d; s0 = float(i); } }
      if (s1 <= s0 + 20) continue;
      float len = m.dist(s1) - m.dist(s0);
      if (len < bl) { bl = len; m.p.resize(size_t(s1) + 1); m.d.resize(size_t(s1) + 1); m.lapLen = -s0; best = m; }   // (lapLen < 0 holds where we join it)
    }
    return best;
  }

  void build() {
    auto W = [](float x, float z) { return simd_make_float2(x, z); };
    auto zone = [&](const char *name, const char *key, std::vector<simd_float2> way, bool barrier) { Zone z; z.name = name; z.key = key; z.barrier = barrier; z.path = through(way); if (!z.path.empty()) zones.push_back(z); };
    // the passes are named by the scene (Scene::passes: the junctions at the foot, half way and the summit), so the courses follow the roads wherever the mountain puts them
    auto NP = [&](int n) { return simd_make_float2(S.nodes[size_t(n)].x, S.nodes[size_t(n)].z); };
    const bool hasW = S.passes.size() > 0 && S.passes[0].mid >= 0, hasE = S.passes.size() > 1 && S.passes[1].mid >= 0;
    if (hasW) { zone("West Pass · Lower", "drift_west_lower", {NP(S.passes[0].foot), NP(S.passes[0].mid)}, true); zone("West Pass · Upper", "drift_west_upper", {NP(S.passes[0].mid), NP(S.passes[0].top)}, true); }
    if (hasE) { zone("East Pass · Lower", "drift_east_lower", {NP(S.passes[1].foot), NP(S.passes[1].mid)}, true); zone("East Pass · Upper", "drift_east_upper", {NP(S.passes[1].mid), NP(S.passes[1].top)}, true); }
    zone("Port Yard", "drift_port", {W(-800, -545), W(-800, -400), W(-960, -400), W(-960, -545), W(-800, -545)}, false);
    zone("Coast Zig-zag", "drift_coast", {W(-480, -682), W(-320, -748), W(-155, -690), W(10, -752), W(215, -694)}, false);
    zone("River Bends", "drift_river", {W(760, -600), W(700, -515), W(752, -425), W(712, -335), W(756, -243), W(712, -150)}, false);
    zone("Downtown Junctions", "drift_downtown", {W(120, -335), W(120, -150), W(310, -150), W(310, -335)}, false);
    if (hasW) { tougeUp = through({NP(S.passes[0].foot), NP(S.passes[0].mid), NP(S.passes[0].top)}); tougeDown = through({NP(S.passes[0].top), NP(S.passes[0].mid), NP(S.passes[0].foot)}); }
    loopPath = through({W(562, -508), W(562, -335), W(562, -150), W(562, 20), W(562, 71), W(492, 141), W(310, 141), W(-260, 141), W(-460, 141), W(-530, 71), W(-530, 20), W(-530, -150), W(-530, -425),
                        W(-530, -508), W(-460, -578), W(-155, -578), W(215, -578), W(492, -578), W(562, -508)}, 1);
    sprintPath = through({W(215, -578), W(492, -578), W(562, -508), W(562, -335), W(562, -150)});
    auto course = [&](const char *name, const char *key, std::vector<simd_float2> way, int laps, int nAI) { Course c; c.name = name; c.key = key; c.laps = laps; c.nAI = nAI; c.path = through(way, laps); if (!c.path.empty()) courses.push_back(c); };
    // (race: the Coast Dash used to run the whole sea front, over the level crossing at the station line, where a passing train
    //  decided the race. It now runs the eastern sea front and turns inland along the river: no railway on any race course.)
    course("Coast Dash", "race_coast", {W(215, -694), W(400, -756), W(560, -698), W(700, -742), W(800, -760), W(760, -600), W(700, -515), W(752, -425)}, 0, 4);
    course("River Run", "race_river", {W(760, -600), W(700, -515), W(752, -425), W(712, -335), W(756, -243), W(712, -150), W(760, -66), W(712, 20), W(752, 88), W(760, 150), W(562, 226), W(310, 215)}, 0, 3);
    course("Port Circuit", "race_port", {W(-960, -545), W(-640, -545), W(-640, -400), W(-960, -400), W(-960, -545)}, 3, 5);
    course("Downtown Loop", "race_downtown", {W(120, -150), W(500, -150), W(500, -425), W(120, -425), W(120, -150)}, 2, 4);
    for (auto &c : courses) buildLine(c.path);
    for (MPath *m : {&tougeUp, &tougeDown, &loopPath, &sprintPath}) buildLine(*m);
    // restaurants, and the addresses they deliver to
    for (auto &q : S.pois) if (q.kind == 0) { float dx = q.x - q.rx, dz = q.z - q.rz, l = std::max(1.f, hypotf(dx, dz)); rests.push_back({q.rx + dx / l * 2.6f, q.rz + dz / l * 2.6f, fmt("Restaurant %zu", rests.size() + 1)}); }
    if (rests.empty()) for (auto &q : S.pois) if (q.kind == 2 && rests.size() < 4) { float dx = q.x - q.rx, dz = q.z - q.rz, l = std::max(1.f, hypotf(dx, dz)); rests.push_back({q.rx + dx / l * 2.6f, q.rz + dz / l * 2.6f, fmt("Kitchen %zu", rests.size() + 1)}); }
    if (rests.empty()) for (auto q : {W(-210, -240), W(330, -240), W(200, 20)}) { float x, z; if (snapRoad(q.x, q.y, x, z)) rests.push_back({x, z, fmt("Kitchen %zu", rests.size() + 1)}); }
    const Drop D[] = {{"Port office", -880, -470}, {"West Side house", -890, -100}, {"Neon Quarter bar", -210, -290}, {"Downtown tower", 360, -290}, {"Old Town inn", 250, -20}, {"Farm house", 960, -240},
                      {"Beach pier", -215, -700}, {"Station taxi rank", -30, -245}, {"Foothill shrine", 0, 218}, {"Riverside flats", 600, -60}};
    for (auto &q : D) { Drop o = q; if (snapRoad(q.x, q.z, o.x, o.z)) drops.push_back(o); }
    // start markers
    auto startOf = [&](const MPath &m, float s, int kind, int idx, const std::string &name) { if (m.empty()) return; float x, z, tx, tz; m.at(s, x, z, tx, tz); mk.push_back({x, z, kind, idx, name}); };
    for (size_t i = 0; i < zones.size(); i++) startOf(zones[i].path, 8, MK_DRIFT, int(i), zones[i].name);
    startOf(tougeUp, 60, MK_TOUGE, 0, "West Pass");
    startOf(loopPath, 16, MK_LOOP, 0, "Expressway loop");
    for (size_t i = 0; i < rests.size(); i++) mk.push_back({rests[i].x, rests[i].z, MK_DELIVERY, int(i), rests[i].name});
    if (S.meet.y >= 0) mk.push_back({S.meet.x, S.meet.z + 4, MK_MEET, 0, "Parking area"});
    for (size_t i = 0; i < courses.size(); i++) startOf(courses[i].path, 14, MK_RACE, int(i), courses[i].name);
    if (getenv("NS_MODEDEBUG")) {
      for (auto &z : zones) fprintf(stderr, "MODES zone %-22s %5.0f m, %zu roads, from %.0f %.0f\n", z.name.c_str(), z.path.length(), z.path.edges.size(), z.path.p[0].x, z.path.p[0].z);
      fprintf(stderr, "MODES touge %.0f m up, %.0f m down; loop %.0f m (lap %.0f points); meet sprint %.0f m\n", tougeUp.length(), tougeDown.length(), loopPath.length(), loopPath.lapLen, sprintPath.length());
      for (auto &c : courses) {
        fprintf(stderr, "MODES course %-16s %5.0f m, laps %d, lap points %.0f\n", c.name.c_str(), c.path.length(), c.laps, c.path.lapLen);
        float s0 = 14, s1 = c.laps > 0 ? s0 + c.laps * c.path.lapLen : float(c.path.p.size()) - 10, kmax = 0; for (float k : c.path.lk) kmax = std::max(kmax, fabsf(k));
        fprintf(stderr, "MODES   racing line: tightest radius %.0f m; a GT-R at 60 / 75 / 90 / 100%% of its grip: %.1f / %.1f / %.1f / %.1f s\n", 1 / std::max(1e-4f, kmax), estimate(c.path, s0, s1, racePerf(1), 0.60f, 0.6f, 0.9f), estimate(c.path, s0, s1, racePerf(1), 0.75f, 0.7f, 0.95f), estimate(c.path, s0, s1, racePerf(1), 0.90f, 0.85f, 1), estimate(c.path, s0, s1, racePerf(1), 1, 1, 1));
      }
      fprintf(stderr, "MODES %zu restaurants, %zu drops, %zu markers, %zu pois, save %s\n", rests.size(), drops.size(), mk.size(), S.pois.size(), savePath.c_str());
    }
  }

  // ---- shared ----
  void say(const std::string &s) { H.banner(s.c_str()); }
  void note(const std::string &s) { msg = s; msgT = 3.5f; }
  void toGrid(const MPath &m, float s, float offset) { float x, z, tx, tz; m.at(s, x, z, tx, tz); H.place(x + tz * offset, z - tx * offset, atan2f(tx, tz)); hint = s; }
  void countdown() { phase = PH_COUNT; count = 3.4f; H.hold(true); }
  bool counting(float dt) {   // true while the lights are still red
    if (phase != PH_COUNT) return false;
    count -= dt;
    if (count > 0.4f) return true;
    phase = PH_RUN; t = 0; H.hold(false); go();
    return false;
  }
  void go() {   // the moment the countdown ends
    if (act == MK_TOUGE) H.cap(tg.slot, -1);
    if (act == MK_RACE) for (int i = 0; i < rc.nAI; i++) H.cap(8 + i, -1);
    if (act == MK_MEET && mt.rival >= 0) H.cap(mt.cars[size_t(mt.rival)].slot, -1);
    if (test) pilotOn();
  }
  void pilotOn() {
    const MPath *m = act == MK_DRIFT ? &zones[size_t(idx)].path : act == MK_TOUGE ? tg.path : act == MK_LOOP ? &loopPath : act == MK_DELIVERY ? &dl.path : act == MK_MEET ? &sprintPath : act == MK_RACE ? &courses[size_t(idx)].path : nullptr;
    bool racing = act == MK_TOUGE || act == MK_LOOP || act == MK_MEET || act == MK_RACE;   // (the stand-in driver of modes_host.inc, with its skill)
    H.pilot(m, racing ? testSkill : testPace, act == MK_DRIFT ? 1 : act == MK_DELIVERY ? 2 : racing ? 3 : 0);
  }
  void clearSlots() { for (int i = 8; i < H.slots(); i++) H.remove(i); }
  void card(const std::string &title, const std::string &sub, std::vector<ModeHud::Row> rows, int tone) {
    hud.card = true; hud.cardTitle = title; hud.cardSub = sub; hud.cardRows = std::move(rows); hud.cardTone = tone; hud.cardFoot = "Drive on to continue";
    cardT = 9; cardX = P.x; cardZ = P.z;
    if (test) { fprintf(stderr, "MODE RESULT (at %.1f s) %s | %s", now, title.c_str(), sub.c_str()); for (auto &r : hud.cardRows) fprintf(stderr, " | %s %s", r.k.c_str(), r.v.c_str()); fprintf(stderr, "\n"); }
  }
  void leave() {   // back to the open town
    int was = act;
    if (was == MK_RACE) for (auto &R : rv) H.rival(R.slot, 16, 4, 7, 0);   // the rivals ease off and drive on
    guideOff(); H.traffic(nullptr, 1, 0);
    act = -1; phase = 0; H.hold(false); H.pilot(nullptr, 1, 0);
    if (test) H.pilotTo(P.x + P.vx * 1.2f, P.z + P.vz * 1.2f);   // (the test pilot pulls up instead of coasting off into the night)
    if (was == MK_RACE || was == MK_TOUGE || was == MK_LOOP) clearT = 12; else if (was != MK_MEET) clearSlots(); else if (mt.rival >= 0) { const Tuned &T = mt.cars[size_t(mt.rival)]; H.park(T.slot, T.x, T.z, T.yaw, T.model, T.tint, false); mt.rival = -1; }   // (the rival is back in its bay)
    lockMk = nearestMk(30); dwell = 0; hud.route.clear();
  }
  int nearestMk(float within) const { int b = -1; float bd = within; for (size_t i = 0; i < mk.size(); i++) { float d = hypotf(mk[i].x - P.x, mk[i].z - P.z); if (d < bd) { bd = d; b = int(i); } } return b; }
  void abandon(const char *why) {
    if (act < 0) return;
    if (test) fprintf(stderr, "MODE ABANDONED %s (%s) at t=%.1f\n", KIND_NAME[act], why, t);
    note(std::string(KIND_NAME[act]) + " abandoned"); leave();
  }
  // off the course for too long (or much too far) ends an activity
  bool strayed(const MPath &m, float dt, float allow) {
    float lat; hint = m.project(P.x, P.z, hint, &lat);
    if (gd.m == &m) return guideUpdate(dt, allow);   // a course with a guide: warnings and "hold R" first, abandoned only when hopeless
    float x, z, tx, tz; m.at(hint, x, z, tx, tz);
    float d = hypotf(P.x - x, P.z - z);
    offT = d > allow ? offT + dt : 0;
    return offT > 5 || d > allow * 3;
  }
  void routeFrom(const MPath &m, float s0, float s1) { hud.route.clear(); routeS0 = std::max(0.f, s0); for (float s = std::max(0.f, s0); s <= std::min(s1, float(m.p.size() - 1)); s += 5) { hud.route.push_back(m.p[size_t(s)].x); hud.route.push_back(m.p[size_t(s)].z); } }

  void start(int kind, int i) {
    if (test) fprintf(stderr, "MODE START (at %.1f s) %s %d\n", now, KIND_NAME[kind], i);
    if (clearT > 0) { clearT = 0; clearSlots(); }
    act = kind; idx = i; t = 0; offT = 0; hint = 0; phase = PH_RUN; hud.card = false; cardT = 0; page = false; lockMk = -1; resultsUp = false; hud.nav.results = false; wrongStage = 0;
    switch (kind) {
      case MK_DRIFT: { dr = {}; hint = 6; routeFrom(zones[size_t(i)].path, 0, 1e9f); say("DRIFT ZONE"); if (test) pilotOn(); break; }
      case MK_TOUGE: { tg = {}; tg.slot = 8; tougeRound(0); break; }
      case MK_LOOP: {
        lp = {}; toGrid(loopPath, 16, 0); routeFrom(loopPath, 0, loopPath.lapLen + 20); guideBuild(loopPath, 16, 16 + loopPath.lapLen, false);
        const uint32_t TC[] = {0xe8e8e4, 0xa8acb0, 0x15161a, 0x1c2a4a, 0x6a1418, 0xcfc4a8, 0x3a5a7a, 0xe8b800};
        int n = std::min(8, H.slots() - 8);
        for (int k = 0; k < n; k++) { uint32_t c = TC[k % 8]; H.drive(8 + k, loopPath, 220 + (loopPath.lapLen - 300) * float(k) / n, 0, k % 3, true, simd_make_float4(powf(((c >> 16) & 255) / 255.f, 2.2f), powf(((c >> 8) & 255) / 255.f, 2.2f), powf((c & 255) / 255.f, 2.2f), 1), 1, 17.f + (k * 5 % 7)); }
        countdown(); break; }
      case MK_DELIVERY: {
        dl.spill = 0; dl.hits = 0; dl.worst = 0; dl.g = 0; dl.stopT = 0; dl.cargo = test ? testIdx % 3 : dl.jobs % 3;
        // an address a sensible distance away by road (a different one each job)
        MPath bestP; int bestD = -1;
        for (size_t k = 0; k < drops.size(); k++) { size_t di = (k + size_t(dl.jobs) * 3 + size_t(i)) % drops.size(); MPath m = wayTo(P.x, P.z, drops[di].x, drops[di].z); if (m.empty()) continue; float len = m.length() + m.lapLen; if (len > 450 && len < 1500) { bestP = m; bestD = int(di); break; } if (bestD < 0 || len > 450) { bestP = m; bestD = int(di); } }
        if (bestD < 0) { act = -1; note("No delivery available"); return; }
        dl.path = bestP; dl.dest = bestD; hint = -dl.path.lapLen; dl.path.lapLen = 0; dl.jobs++;
        dl.par = (dl.path.length() - dl.path.dist(hint)) / 12.5f + 12; dl.lostT = 0;
        routeFrom(dl.path, hint, 1e9f); guideBuild(dl.path, hint, float(dl.path.p.size() - 1), true);
        say(std::string(CARGO[dl.cargo].name) + " ON BOARD"); if (test) pilotOn(); break; }
      case MK_RACE: raceStart(i); break;
      default: break;
    }
  }

  // ---------------- 1. drift zones ----------------
  float wallDist(bool barrier) const {
    float fx = sinf(P.yaw), fz = cosf(P.yaw), lx = fz, lz = -fx, best = 9;
    for (float az : {0.5f, -0.5f}) for (float sx : {1.f, -1.f}) {
      float cx = P.x + fx * az * P.L + lx * sx * P.W * 0.5f, cz = P.z + fz * az * P.L + lz * sx * P.W * 0.5f;
      for (float d = 0.25f; d <= 2.5f; d += 0.25f) { int sf = H.surface(cx + lx * sx * d, cz + lz * sx * d); if (sf == 3 || (barrier && sf != 1 && d > 0.4f)) { best = std::min(best, barrier && sf != 3 ? d + 0.4f : d); break; } }
    }
    for (float d = 0.25f; d <= 2.5f; d += 0.25f) { int sf = H.surface(P.x - fx * (P.L * 0.5f + d), P.z - fz * (P.L * 0.5f + d)); if (sf == 3) { best = std::min(best, d); break; } }   // the tail swinging at a wall
    return best;
  }
  void bank() { if (dr.chain > 0) { dr.score += dr.chain; dr.bestChain = std::max(dr.bestChain, dr.chain); } dr.chain = 0; dr.mult = 1; dr.chainT = 0; }
  void updateDrift(float dt) {
    Zone &Z = zones[size_t(idx)];
    if (strayed(Z.path, dt, 28)) { abandon("left the zone"); return; }
    float slip = fabsf(P.beta);
    bool sliding = slip > DRIFT_MIN_SLIP && slip < 2.0f && P.speed > DRIFT_MIN_V && P.grounded;   // measured slip: no assumptions about how the car is set up
    dr.hitT -= dt; dr.angle = sliding ? slip * 57.3f : 0;
    if (P.impact > 0 && dr.hitT <= 0) { if (dr.chain > 0) say("CHAIN LOST"); dr.chain = 0; dr.mult = 1; dr.chainT = 0; dr.hitT = 0.8f; }   // a hit throws the chain away
    else if (sliding && dr.hitT <= 0) {
      dr.wall = wallDist(Z.barrier);
      float prox = dr.wall < WALL_NEAR ? clampf((WALL_NEAR - dr.wall) / (WALL_NEAR - 0.5f), 0, 1) : 0;
      dr.chainT += dt; dr.straightT = 0;
      dr.mult = std::min(5, 1 + int(dr.chainT / 3.f));                                    // the multiplier is earned by keeping it going
      dr.chain += std::min(slip, 1.05f) / 0.52f * (P.speed / 15.f) * 100.f * dt * dr.mult * (1 + 0.6f * prox);   // 30 degrees at 54 km/h = 100 a second
    } else { dr.wall = 9; dr.straightT += dt; if (dr.straightT > DRIFT_STRAIGHT) bank(); }   // a straight ends the chain and banks it
    if (hint >= float(Z.path.p.size()) - 4) {
      bank();
      bool nb = better(Z.key, dr.score, false);
      card("DRIFT ZONE", Z.name, {{"Score", commas(dr.score), nb ? 1 : 0}, {"Best chain", commas(dr.bestChain)}, {"Zone best", commas(get(Z.key)), nb ? 1 : 0}, {"Time", stopwatch(t)}}, nb ? 1 : 0);
      if (nb) say("NEW ZONE BEST");
      leave();
    }
  }

  // ---------------- 2. touge battle ----------------
  void tougeRound(int r) {
    tg.round = r; tg.lead = r == 1; tg.path = r == 0 ? &tougeUp : &tougeDown; tg.passT = 0; offT = 0;
    const MPath &m = *tg.path;
    float sP = tg.lead ? 38.f : 26.f, sA = tg.lead ? 26.f : 38.f;   // round one: the rival leads up the pass; round two: you lead back down
    toGrid(m, sP, 0);
    H.drive(tg.slot, m, sA, 0, (P.car + 2) % 4, false, simd_make_float4(0.75f, 0.76f, 0.80f, 1), aiK * TOUGE_PACE * (tg.lead ? 1.04f : 1.f), aiK * TOUGE_VMAX); H.cap(tg.slot, 0);
    routeFrom(m, 0, 1e9f); guideBuild(m, sP, float(m.p.size()) - 12, false); H.traffic(&m, TRAFFIC_ROUTED, 1); H.sweep(m, 0, 160); countdown();
  }
  void tougeEnd(bool won, const char *how) {
    tg.won[tg.round] = won; tg.endGap[tg.round] = tg.gap;
    if (test) fprintf(stderr, "MODE touge round %d: %s (%s), gap %.1f m, t=%.1f\n", tg.round + 1, won ? "won" : "lost", how, tg.gap, t);
    H.pilot(nullptr, 1, 0);
    if (tg.round == 0) { phase = PH_INTER; tg.interT = 4; note(std::string("Round 1 ") + (won ? "won" : "lost") + " · " + how); return; }
    int w = int(tg.won[0]) + int(tg.won[1]);
    // one round each: the closer chase takes it (your gap as the chaser against the rival's as the chaser)
    bool win = w == 2 || (w == 1 && fabsf(tg.endGap[0]) < fabsf(tg.endGap[1]));
    float margin = fabsf(tg.endGap[1]) - fabsf(tg.endGap[0]);
    if (win) sv["touge_wins"] = get("touge_wins") + 1;
    sv["touge_runs"] = get("touge_runs") + 1; bool nb = better("touge_margin", margin, false); store();
    card(win ? "TOUGE WON" : "TOUGE LOST", "West Pass", {{"Round 1 · chase", tg.won[0] ? "Won" : "Lost", tg.won[0] ? 1 : 2}, {"  gap at the top", fmt("%.0f m", fabsf(tg.endGap[0]))}, {"Round 2 · lead", tg.won[1] ? "Won" : "Lost", tg.won[1] ? 1 : 2}, {"  gap at the foot", fmt("%.0f m", fabsf(tg.endGap[1]))},
                                                        {"Battles won", fmt("%.0f of %.0f", get("touge_wins"), get("touge_runs"))}, {"Best margin", fmt("%+.0f m", get("touge_margin")), nb ? 1 : 0}}, win ? 1 : 2);
    leave();
  }
  void updateTouge(float dt) {
    const MPath &m = *tg.path;
    if (phase == PH_INTER) { tg.interT -= dt; if (tg.interT <= 0) tougeRound(1); return; }
    if (counting(dt)) return;
    if (strayed(m, dt, 35)) { abandon("left the pass"); return; }
    MCar a; if (!H.car(tg.slot, a)) { abandon("no rival"); return; }
    float dP = m.dist(hint), dA = m.dist(a.s);
    if (test && frame % 60 == 0 && getenv("NS_MODEDEBUG")) fprintf(stderr, "MODE touge dbg t=%.1f player s %.0f v %.1f | rival s %.0f v %.1f at %.0f %.0f\n", t, hint, P.speed, a.s, a.v, a.x, a.z);
    tg.gap = tg.lead ? dP - dA : dA - dP;   // leader minus chaser, in metres along the road
    float end = float(m.p.size()) - 12;
    bool leaderHome = (tg.lead ? hint : a.s) >= end;
    tg.passT = tg.gap < -4 ? tg.passT + dt : 0;
    if (tg.passT > 1.0f) return tougeEnd(!tg.lead, "overtaken");                                  // the chaser got by: round to the chaser
    if (tg.gap > TOUGE_BREAK) return tougeEnd(tg.lead, "pulled away");                            // out of sight: round to the leader
    if (leaderHome) return tougeEnd(tg.lead ? tg.gap > TOUGE_GAP : tg.gap <= TOUGE_GAP, tg.gap <= TOUGE_GAP ? "chaser stayed in touch" : "leader pulled a gap");
  }

  // ---------------- 3. midnight loop ----------------
  void updateLoop(float dt) {
    if (counting(dt)) return;
    if (strayed(loopPath, dt, 40)) { abandon("left the expressway"); return; }
    lp.top = std::max(lp.top, P.speed * 3.6f);
    if (test && frame % 600 == 0 && getenv("NS_MODEDEBUG")) { fprintf(stderr, "MODE loop dbg t=%.0f player s %.0f |", t, hint); for (int k = 8; k < H.slots(); k++) { MCar a; if (H.car(k, a)) fprintf(stderr, " %d: s %.0f v %.0f", k, a.s, a.v); } fprintf(stderr, "\n"); }
    float lap = loopPath.lapLen;
    for (int k = lp.traps; k < 4; k++) {   // speed traps, a quarter of a lap apart
      float gate = 16 + lap * (0.09f + 0.25f * k);
      if (hint < gate) break;
      lp.trapV[k] = P.speed * 3.6f; lp.traps = k + 1;
      float b = std::max(0.f, lp.trapV[k] - LOOP_TRAP_KMH) * LOOP_TRAP_BONUS; lp.bonus += b;
      say(fmt("SPEED TRAP  %.0f KM/H", lp.trapV[k]));
      if (test) fprintf(stderr, "MODE loop trap %d: %.0f km/h (bonus %.2f s) at t=%.1f\n", k + 1, lp.trapV[k], b, t);
    }
    // near misses: passing another car closely, at speed, without touching it
    std::vector<MCar> cs; H.cars(cs);
    float sp = std::max(P.speed, 0.1f), dx = P.vx / sp, dz = P.vz / sp;
    for (auto &c : cs) {
      float rx = c.x - P.x, rz = c.z - P.z;
      if (fabsf(rx) > 40 || fabsf(rz) > 40) { lp.prev.erase(c.id); continue; }
      float al = rx * dx + rz * dz, lat = fabsf(rx * dz - rz * dx);
      int id = c.id;
      auto it = lp.prev.find(id);
      if (it != lp.prev.end() && it->second > 0 && al <= 0 && P.speed > 20 && lat < (P.W + c.W) * 0.5f + 1.6f && fabsf(P.speed - c.v) > 5 && !lp.pend) { lp.pend = true; lp.pendT = 0.35f; }
      lp.prev[id] = al;
    }
    if (P.impact > 0) lp.pend = false;   // touched it: no bonus
    if (lp.pend && (lp.pendT -= dt) <= 0) { lp.pend = false; lp.near++; lp.bonus += LOOP_NEAR_BONUS; say("NEAR MISS"); if (test) fprintf(stderr, "MODE loop near miss %d at t=%.1f\n", lp.near, t); }
    if (hint >= 16 + lap) {
      float adj = std::max(0.f, t - lp.bonus);
      bool nb = better("loop_time", adj, true); better("loop_top", lp.top, false);
      card("MIDNIGHT LOOP", "Expressway loop", {{"Time", stopwatch(adj), nb ? 1 : 0}, {"  on the clock", stopwatch(t)}, {"  bonuses", fmt("-%.2f s", lp.bonus)}, {"Near misses", fmt("%d", lp.near)}, {"Speed traps", fmt("%.0f · %.0f · %.0f · %.0f km/h", lp.trapV[0], lp.trapV[1], lp.trapV[2], lp.trapV[3])},
                                                 {"Top speed", fmt("%.0f km/h", lp.top)}, {"Best", stopwatch(float(get("loop_time"))), nb ? 1 : 0}}, nb ? 1 : 0);
      if (nb) say("NEW BEST LAP");
      leave();
    }
  }

  // ---------------- 4. deliveries ----------------
  void updateDelivery(float dt) {
    const CargoKind &C = CARGO[dl.cargo];
    if (strayed(dl.path, dt, 110)) { abandon("wandered off"); return; }   // (any road will do, within reason)
    {   // gone another way: after a couple of seconds on some other road, the route is drawn again from where the car is
      float x, z, tx, tz; dl.path.at(hint, x, z, tx, tz);
      dl.lostT = hypotf(P.x - x, P.z - z) > 26 && H.surface(P.x, P.z) == 1 && P.speed > 3 ? dl.lostT + dt : 0;
      if (dl.lostT > 2) {
        dl.lostT = -3;
        MPath m = wayTo(P.x, P.z, drops[size_t(dl.dest)].x, drops[size_t(dl.dest)].z);
        if (!m.empty()) { dl.path = m; hint = -dl.path.lapLen; dl.path.lapLen = 0; routeFrom(dl.path, hint, 1e9f); guideBuild(dl.path, hint, float(dl.path.p.size() - 1), true); if (test) { fprintf(stderr, "MODE delivery: route redrawn from %.0f %.0f, %.0f m to go\n", P.x, P.z, dl.path.length() - dl.path.dist(hint)); pilotOn(); } }
      }
    }
    float g = hypotf(aLong, aLat) / 9.81f;
    dl.g = g; dl.worst = std::max(dl.worst, g);
    float over = std::max(0.f, g - C.g0);
    dl.spill += 45.f * C.rate * over * over * dt;                                                // hard driving slops it about...
    if (P.impact > 0 && dr.hitT <= 0) { dl.spill += C.impact * clampf(P.impact / 8.f, 0.3f, 1.f) * 25.f; dl.hits++; dr.hitT = 0.6f; say(dl.cargo == 0 ? "SPLASH" : dl.cargo == 1 ? "SQUASHED" : "PETALS EVERYWHERE"); }   // ...and a knock does real damage
    dr.hitT -= dt;
    if (dl.spill >= 100) {
      dl.spill = 100;
      card("DELIVERY FAILED", std::string(C.name) + " · " + drops[size_t(dl.dest)].name, {{"Cargo", "Ruined", 2}, {"Knocks", fmt("%d", dl.hits)}, {"Hardest", fmt("%.2f g", dl.worst)}, {"Time", stopwatch(t)}}, 2);
      leave(); return;
    }
    const Drop &D = drops[size_t(dl.dest)];
    float dd = hypotf(P.x - D.x, P.z - D.z);
    dl.stopT = dd < 9 && P.speed < STOP_V ? dl.stopT + dt : 0;
    if (dl.stopT >= DWELL) {
      float smooth = 100 - dl.spill, timeK = clampf(dl.par / std::max(1.f, t), 0.5f, 1.f), total = smooth * (0.55f + 0.45f * timeK);
      const char *grade = total >= 92 ? "S" : total >= 80 ? "A" : total >= 62 ? "B" : total >= 40 ? "C" : "D";
      std::string key = std::string("delivery_") + C.key;
      bool nb = better(key, total, false); sv["deliveries"] = get("deliveries") + 1; store();
      card("DELIVERED", std::string(C.name) + " · " + D.name, {{"Rating", grade, total >= 80 ? 1 : 0}, {"Smoothness", fmt("%.0f%%", smooth)}, {"Time", stopwatch(t) + "  (par " + stopwatch(dl.par) + ")", t <= dl.par ? 1 : 0}, {"Knocks", fmt("%d", dl.hits), dl.hits ? 2 : 0}, {"Hardest", fmt("%.2f g", dl.worst)},
                                                              {std::string("Best ") + C.name, fmt("%.0f", get(key)), nb ? 1 : 0}}, total >= 62 ? 1 : 0);
      leave();
    }
  }

  // ---------------- 5. the car meet ----------------
  bool meetHour() const { return clockMin >= 180 && clockMin < 420; }   // midnight to four
  void fillMeet() {
    if (S.meet.y < 0) return;
    const float mx = S.meet.x, mz = S.meet.z;
    const uint32_t TINT[] = {0xd8d8dc, 0x101014, 0xb01828, 0x1c3a8a, 0xe8c020, 0x2f7a3a, 0x7a3a9a, 0xe8e8e4};
    mt.cars.clear();
    std::vector<simd_float4> who;
    int n = 0;
    auto add = [&](float x, float z, float yaw) {
      if (n >= 8) return;
      for (auto &pk : S.parking) if (hypotf(pk.x - x, pk.y - z) < 3.2f) return;   // an ordinary car already stands in that bay
      uint32_t c = TINT[n % 8];
      Tuned T{x, z, yaw, (n * 3 + 1) % 4, n, simd_make_float4(powf(((c >> 16) & 255) / 255.f, 2.2f), powf(((c >> 8) & 255) / 255.f, 2.2f), powf((c & 255) / 255.f, 2.2f), 1)};
      H.park(T.slot, x, z, yaw, T.model, T.tint, false);
      mt.cars.push_back(T); n++;
      // its owner and a friend, standing by the nose
      float fx = sinf(yaw), fz = cosf(yaw);
      who.push_back(simd_make_float4(x + fx * 3.4f + fz * 0.9f, z + fz * 3.4f - fx * 0.9f, yaw + PI, float(n)));
      if (n % 2) who.push_back(simd_make_float4(x + fx * 3.9f - fz * 0.7f, z + fz * 3.9f + fx * 0.7f, yaw + PI + 0.5f, float(n + 3)));
    };
    for (int k = 0; k < 15 && n < 5; k++) add(mx - 43.5f + 6.f * float((k * 4 + 1) % 15), mz - 15.5f, 0);          // nose out along the marked row
    for (int k = 0; k < 4; k++) add(mx - 27.f + 18.f * k, mz + 13.5f, PI + (k % 2 ? 0.35f : -0.3f));             // and a looser line across the open side
    for (int g = 0; g < 2; g++) for (int k = 0; k < 3; k++) { float a = k * 2.1f + g; float cx = mx - 14 + 30 * g, cz = mz - 1; who.push_back(simd_make_float4(cx + cosf(a) * 1.1f, cz + sinf(a) * 1.1f, atan2f(-cosf(a), -sinf(a)), float(g * 3 + k + 11))); }   // two knots of people talking
    H.crowd(who);
    mt.on = true; mt.rival = -1;
  }
  void emptyMeet() { for (auto &c : mt.cars) H.remove(c.slot); mt.cars.clear(); H.crowd({}); mt.on = false; mt.rival = -1; }
  void updateMeetCrowd() {
    if (S.meet.y < 0 || act == MK_MEET) return;
    bool away = hypotf(P.x - S.meet.x, P.z - S.meet.z) > 150 || !started;
    if (meetHour() && !mt.on && away) fillMeet();
    if (!meetHour() && mt.on && away) emptyMeet();
  }
  void challenge(int k) {
    if (clearT > 0) { clearT = 0; clearSlots(); }
    act = MK_MEET; idx = k; t = 0; offT = 0; mt.rival = k; mt.flashBack = 1.2f; mt.won = false; hud.card = false; cardT = 0;
    const Tuned &T = mt.cars[size_t(k)];
    toGrid(sprintPath, 96, -2.4f);
    H.drive(T.slot, sprintPath, 96, 2.4f, T.model, false, T.tint, aiK * MEET_PACE, aiK * MEET_VMAX); H.cap(T.slot, 0);
    routeFrom(sprintPath, 90, 1e9f); guideBuild(sprintPath, 96, float(sprintPath.p.size()) - 12, false); H.traffic(&sprintPath, TRAFFIC_ROUTED, 1); H.sweep(sprintPath, 80, 300);
    say("SPRINT"); countdown();
  }
  void updateMeetSprint(float dt) {
    if (counting(dt)) return;
    if (strayed(sprintPath, dt, 35)) { abandon("left the sprint"); return; }
    MCar a; if (!H.car(mt.cars[size_t(mt.rival)].slot, a)) { abandon("no rival"); return; }
    float end = float(sprintPath.p.size()) - 12;
    bool me = hint >= end, them = a.s >= end;
    if (me || them) {
      bool win = me && !(them && a.s > hint);
      float gap = fabsf(sprintPath.dist(hint) - sprintPath.dist(a.s));
      if (win) { sv["meet_wins"] = get("meet_wins") + 1; }
      sv["meet_sprints"] = get("meet_sprints") + 1; bool nb = win && better("meet_time", t, true); store();
      card(win ? "SPRINT WON" : "SPRINT LOST", "Parking area to the east interchange", {{"Time", stopwatch(t), nb ? 1 : 0}, {"Margin", fmt("%.0f m", gap), win ? 1 : 2}, {"Sprints won", fmt("%.0f of %.0f", get("meet_wins"), get("meet_sprints"))}, {"Best", has("meet_time") ? stopwatch(float(get("meet_time"))) : "-"}}, win ? 1 : 2);
      leave();
    }
  }

  // ---------------- 6. photo hunts ----------------
  struct View { simd_float3 pos, f, r, u; float tanH, aspect; };
  static bool inFrame(const View &V, simd_float3 q, float margin = 0.94f) {
    simd_float3 v = q - V.pos; float z = simd_dot(v, V.f);
    if (z < 0.8f) return false;
    return fabsf(simd_dot(v, V.r) / (z * V.tanH * V.aspect)) < margin && fabsf(simd_dot(v, V.u) / (z * V.tanH)) < margin;
  }
  bool clearTo(const View &V, simd_float3 q) const {   // nothing solid between the camera and a thing at street level
    float dx = q.x - V.pos.x, dz = q.z - V.pos.z, l = hypotf(dx, dz);
    if (V.pos.y - S.height(V.pos.x, V.pos.z) > 14) return true;
    for (float d = 2.5f; d < l - 3.f; d += 1.f) if (H.surface(V.pos.x + dx / l * d, V.pos.z + dz / l * d) == 3) return false;
    return true;
  }
  bool huntSeen(int h, const View &V) const {
    simd_float3 car = simd_make_float3(P.x, P.y + 0.6f, P.z);
    float cd = simd_distance(car, V.pos);
    bool carIn = inFrame(V, car, 0.9f) && cd < 70 && clearTo(V, car);
    auto seen = [&](simd_float3 q, float within) { return q.y >= 0 && inFrame(V, q) && simd_distance(q, V.pos) < within; };
    switch (h) {
      case 0: {   // blossom: the planted cherry trees, and the rows along both banks of the canal
        int n = 0, in = 0;
        for (auto &tsp : S.treeSpots) if (tsp.z < 0.5f && hypotf(tsp.x - P.x, tsp.y - P.z) < 16) { n++; if (inFrame(V, simd_make_float3(tsp.x, S.height(tsp.x, tsp.y) + 4, tsp.y), 1.1f)) in++; }
        if (fabsf(P.x - CANAL_X) < 24 && P.z > -650 && P.z < 250) for (float sg : {-1.f, 1.f}) for (float dz : {-14.f, -5.f, 5.f, 14.f}) { n++; if (inFrame(V, simd_make_float3(CANAL_X + sg * (CANAL_W / 2 + 2.3f), 4, P.z + dz), 1.1f)) in++; }
        return carIn && n >= 2 && in >= 1; }
      case 1: { if (S.scrambleNode < 0) return false; const NetNode &n = S.nodes[size_t(S.scrambleNode)]; return carIn && H.rain() > 0.25f && hypotf(P.x - n.x, P.z - n.z) < n.r + 14; }
      case 2: { for (auto &q : S.pois) if (q.kind == 1 && hypotf(P.x - q.x, P.z - q.z) < 15) return carIn; return false; }
      case 3: { float x, z0, z1; if (!H.train(x, z0, z1)) return false; for (float z = z0; z <= z1; z += 10) { simd_float3 q = simd_make_float3(x, 2.2f, z); if (inFrame(V, q) && simd_distance(q, V.pos) < 160 && clearTo(V, q)) return carIn; } return false; }
      case 4: return carIn && S.summit.y >= 0 && hypotf(P.x - S.summit.x, P.z - S.summit.z) < 45;
      case 5: return carIn && seen(S.lighthouse, 420);
      case 6: return carIn && seen(simd_make_float3(-330, 37, -655), 380);
      case 7: return carIn && P.x < CANAL_X - 40 && P.z < -390 && P.z > -700;
      case 8: return carIn && S.pagoda.y >= 0 && seen(simd_make_float3(S.pagoda.x, 12, S.pagoda.z), 170);
      case 9: return carIn && fabsf(P.x - RIVER_X) < 34 && fabsf(P.z + 335) < 16;
      case 10: return carIn && S.tower.y >= 0 && seen(simd_make_float3(S.tower.x, 40, S.tower.z), 320);
      case 11: { if (!mt.on) return false; int n = 0; for (auto &c : mt.cars) { simd_float3 q = simd_make_float3(c.x, 0.7f, c.z); if (inFrame(V, q) && simd_distance(q, V.pos) < 60) n++; } return n >= 3; }
    }
    return false;
  }
  std::string photo(const Camera &cam, float aspect) {
    View V; V.pos = cam.pos; simd_float3 fw = cam.target - cam.pos;
    V.f = simd_length(fw) > 1e-4f ? simd_normalize(fw) : simd_make_float3(0, 0, 1);
    simd_float3 r0 = simd_cross(V.f, simd_make_float3(0, 1, 0)); r0 = simd_length(r0) > 1e-4f ? simd_normalize(r0) : simd_make_float3(1, 0, 0);
    simd_float3 u0 = simd_cross(r0, V.f);
    V.r = r0 * cosf(cam.roll) + u0 * sinf(cam.roll); V.u = u0 * cosf(cam.roll) - r0 * sinf(cam.roll);
    V.tanH = tanf(cam.fovY * PI / 360.f); V.aspect = aspect;
    P = H.player();
    std::string out; int found = 0;
    for (int h = 0; h < NHUNT; h++) {
      std::string key = std::string("hunt_") + HUNTS[h].key;
      if (get(key) > 0) { found++; continue; }
      if (!huntSeen(h, V)) continue;
      sv[key] = 1; found++;
      out += (out.empty() ? "" : " · ") + std::string(HUNTS[h].name);
    }
    if (out.empty()) return out;
    store();
    out = "Photo hunt: " + out + fmt("  (%d of %d)", found, NHUNT);
    fprintf(stderr, "MODE %s\n", out.c_str());
    return out;
  }

  // ---------------- 7. races: see modes_race.inc ----------------

  // ---------------- the open town: markers, the wait on a marker, the test hooks ----------------
  void roam(float dt) {
    promptMk = -1; float bd = 34;
    for (size_t i = 0; i < mk.size(); i++) { if (mk[i].kind == MK_MEET && !mt.on) continue; float d = hypotf(mk[i].x - P.x, mk[i].z - P.z); if (int(i) == lockMk) { if (d > 18) lockMk = -1; continue; } if (d < bd) { bd = d; promptMk = int(i); } }
    bool onIt = promptMk >= 0 && mk[size_t(promptMk)].kind != MK_MEET && bd < MARK_R && P.speed < STOP_V;
    dwell = onIt ? dwell + dt : 0;
    if (test && testName == "marker" && frame % 60 == 0) fprintf(stderr, "MODE roam t=%.0f nearest marker %d at %.1f m, speed %.1f, dwell %.2f, locked %d\n", now, promptMk, bd, P.speed, dwell, lockMk);
    if (onIt && dwell >= DWELL) { int k = promptMk; promptMk = -1; dwell = 0; start(mk[size_t(k)].kind, mk[size_t(k)].idx); }
  }
  void beginTest() {
    lockMk = nearestMk(18);   // whatever marker the drive begins on does nothing until we have left it once
    if (!test) return;
    auto put = [&](const MPath &m, float s) { toGrid(m, s, 0); };
    if (testName == "drift" && !zones.empty()) { idx = testIdx % int(zones.size()); put(zones[size_t(idx)].path, 8); start(MK_DRIFT, idx); }
    else if (testName == "touge") start(MK_TOUGE, 0);
    else if (testName == "loop") start(MK_LOOP, 0);
    else if (testName == "delivery" && !rests.empty()) { int r = testIdx % int(rests.size()); H.place(rests[size_t(r)].x, rests[size_t(r)].z, 0); P = H.player(); start(MK_DELIVERY, r); }
    else if (testName == "race" && !courses.empty()) start(MK_RACE, testIdx % int(courses.size()));
    else if (testName == "meet") { clockMin = 240; fillMeet(); if (!mt.cars.empty()) { const Tuned &T = mt.cars[size_t(testIdx) % mt.cars.size()]; float fx = sinf(T.yaw), fz = cosf(T.yaw); H.place(T.x + fx * 13, T.z + fz * 13, T.yaw + PI); } }
    else if (testName == "hunt") huntPlace(testIdx);
    else if (testName == "marker") {   // start a little way up the road from the marker, and drive onto it
      int m = testIdx % int(mk.size()), e = 0, i = 0; float x, z;
      if (snapRoad(mk[size_t(m)].x, mk[size_t(m)].z, x, z, &e, &i)) { const NetEdge &E = S.edges[size_t(e)]; const RoadSample &q = E.pts[size_t(i >= 26 ? i - 16 : i + 16)]; H.place(q.x, q.z, atan2f(mk[size_t(m)].x - q.x, mk[size_t(m)].z - q.z)); }
      H.pilotTo(mk[size_t(m)].x, mk[size_t(m)].z); lockMk = -1; }
    P = H.player();
  }
  // where to stand for each hunt (tests): false if the town has no such place
  bool huntSpot(int h, float &x, float &z, float &yaw) const {
    yaw = 0;
    auto face = [&](float tx, float tz) { yaw = atan2f(tx - x, tz - z); };
    switch (h) {
      case 0: { if (S.canalCross.empty()) return false; x = CANAL_X - 17; z = S.canalCross[S.canalCross.size() / 2].x + 2; yaw = PI / 2; return true; }
      case 1: { if (S.scrambleNode < 0) return false; x = S.nodes[size_t(S.scrambleNode)].x; z = S.nodes[size_t(S.scrambleNode)].z; return true; }
      case 2: { for (auto &q : S.pois) if (q.kind == 1) { x = q.x + (q.rx - q.x) * 0.45f; z = q.z + (q.rz - q.z) * 0.45f; face(q.x, q.z); return true; } return false; }
      case 3: { if (S.crossings.empty()) return false; const Crossing &c = S.crossings[S.crossings.size() / 2]; x = c.x - 26; z = c.z + 3; yaw = PI / 2; return true; }
      case 4: { if (S.summit.y < 0) return false; snapRoad(S.summit.x - 30, S.summit.z, x, z); face(S.summit.x, S.summit.z - 30); return true; }
      case 5: { if (S.lighthouse.y < 0) return false; snapRoad(S.lighthouse.x - 90, S.lighthouse.z + 60, x, z); face(S.lighthouse.x, S.lighthouse.z); return true; }
      case 6: { snapRoad(-330, -578, x, z); face(-330, -655); return true; }
      case 7: { snapRoad(-880, -545, x, z); yaw = PI / 2; return true; }
      case 8: { if (S.pagoda.y < 0) return false; snapRoad(S.pagoda.x, S.pagoda.z + 60, x, z); face(S.pagoda.x, S.pagoda.z); return true; }
      case 9: { x = RIVER_X - 14; z = -335 + 2.5f; yaw = PI / 2; return true; }
      case 10: { if (S.tower.y < 0) return false; snapRoad(S.tower.x + 70, S.tower.z + 70, x, z); face(S.tower.x, S.tower.z); return true; }
      case 11: { if (S.meet.y < 0) return false; x = S.meet.x - 30; z = S.meet.z - 2; yaw = PI / 2 + 0.25f; return true; }
    }
    return false;
  }
  void huntPlace(int h) { float x, z, yaw; if (h == 11) { clockMin = 240; fillMeet(); } if (huntSpot(h % NHUNT, x, z, yaw)) H.place(x, z, yaw); }
  void huntSweep() {   // stand at each spot in turn and take the picture the chase camera would take (weather and train as they are)
    clockMin = 240; fillMeet();
    for (int h = 0; h < NHUNT; h++) {
      float x, z, yaw;
      if (!huntSpot(h, x, z, yaw)) { fprintf(stderr, "MODE hunt %2d %-24s NO SUCH PLACE\n", h, HUNTS[h].name); continue; }
      H.place(x, z, yaw); P = H.player();
      Camera c; c.pos = simd_make_float3(P.x - sinf(yaw) * 6.5f, P.y + 2.4f, P.z - cosf(yaw) * 6.5f); c.target = simd_make_float3(P.x + sinf(yaw) * 4, P.y + 1.6f, P.z + cosf(yaw) * 4); c.fovY = 62;
      View V; V.pos = c.pos; V.f = simd_normalize(c.target - c.pos); V.r = simd_normalize(simd_cross(V.f, simd_make_float3(0, 1, 0))); V.u = simd_cross(V.r, V.f); V.tanH = tanf(c.fovY * PI / 360.f); V.aspect = 1.6f;
      fprintf(stderr, "MODE hunt %2d %-24s at %6.0f %6.0f: %s\n", h, HUNTS[h].name, x, z, huntSeen(h, V) ? "DETECTED" : "not detected");
    }
  }

  void update(float dt) {
    P0 = P; P = H.player(); now += dt; frame++;
    if (!started) { P0 = P; beginTest(); started = true; }
    if (!getenv("NS_CLOCK") && testName.empty()) clockMin = fmodf(H.hour() + 3, 24) * 60;   // minutes since 21:00, from the town's own clock (the weather keeps it)
    // what the cargo feels: the car's acceleration along and across itself, smoothed over a fifth of a second
    if (dt > 1e-4f) {
      float ax = (P.vx - P0.vx) / dt, az = (P.vz - P0.vz) / dt, fx = sinf(P.yaw), fz = cosf(P.yaw), k = 1 - expf(-dt / 0.2f);
      if (hypotf(P.x - P0.x, P.z - P0.z) > 3) ax = az = 0;   // (put somewhere else: not a manoeuvre)
      aLong += (clampf(ax * fx + az * fz, -30, 30) - aLong) * k; aLat += (clampf(ax * fz - az * fx, -30, 30) - aLat) * k;
    }
    flashT -= dt; mt.flashBack -= dt; msgT -= dt;
    if (clearT > 0 && (clearT -= dt) <= 0) clearSlots();   // the other cars drive on for a few seconds after the flag, then are gone
    updateMeetCrowd();
    if (act >= 0) t += dt;
    if (test && act >= 0 && phase == PH_RUN) { static const float escT = getenv("NS_MODEESC") ? float(atof(getenv("NS_MODEESC"))) : -1; if (escT > 0 && t > escT) abandon("Esc"); }   // tests: NS_MODEESC=seconds presses Esc that far into the run
    switch (act) {
      case MK_DRIFT: updateDrift(dt); break;
      case MK_TOUGE: updateTouge(dt); break;
      case MK_LOOP: updateLoop(dt); break;
      case MK_DELIVERY: updateDelivery(dt); break;
      case MK_MEET: updateMeetSprint(dt); break;
      case MK_RACE: updateRace(dt); break;
      default: roam(dt); break;
    }
    if (test && testName == "meet" && act < 0 && now > 1.5f && now < 1.5f + dt * 1.5f) flashLights();
    if (test && testName == "hunts" && now >= float(testIdx) && !swept) { swept = true; huntSweep(); float x, z, yaw; if (huntSpot(3, x, z, yaw)) H.place(x, z, yaw); }
    if (test && testName == "hunts" && swept && frame % 30 == 0 && !trainSeen) {   // then wait at the level crossing for a train to come through
      float yaw = PI / 2; Camera c; c.pos = simd_make_float3(P.x - sinf(yaw) * 6.5f, P.y + 2.4f, P.z - cosf(yaw) * 6.5f); c.target = simd_make_float3(P.x + sinf(yaw) * 4, P.y + 1.6f, P.z + cosf(yaw) * 4); c.fovY = 62;
      View V; V.pos = c.pos; V.f = simd_normalize(c.target - c.pos); V.r = simd_normalize(simd_cross(V.f, simd_make_float3(0, 1, 0))); V.u = simd_cross(V.r, V.f); V.tanH = tanf(c.fovY * PI / 360.f); V.aspect = 1.6f;
      float tx, z0, z1; bool tr = H.train(tx, z0, z1);
      if (huntSeen(3, V)) { trainSeen = true; fprintf(stderr, "MODE hunt  3 Night train: DETECTED at t=%.1f (train at z %.0f..%.0f, car at %.0f %.0f)\n", now, z0, z1, P.x, P.z); }
      else if (frame % 300 == 0) fprintf(stderr, "MODE hunt  3 waiting t=%.0f: train %s z %.0f..%.0f, car at %.0f %.0f\n", now, tr ? "running" : "none", tr ? z0 : 0, tr ? z1 : 0, P.x, P.z);
    }
    if (hud.card) { cardT -= dt; if (cardT <= 0 || (!resultsUp && hypotf(P.x - cardX, P.z - cardZ) > 60)) hud.card = false; }   // (a race's results stay up until answered)
    if (!hud.card && resultsUp) { resultsUp = false; hud.nav.results = false; }
    if (test && wrongAt > 0 && act >= 0 && phase == PH_RUN && gd.m && !gd.soft) {   // tests: NS_MODEWRONG=seconds turns the stand-in driver round; six seconds later it holds R
      if (wrongStage == 0 && t > wrongAt) { float x, z, tx, tz; gd.m->at(hint - 90, x, z, tx, tz); H.pilotTo(x, z); wrongStage = 1; }
      if (wrongStage == 1 && t > wrongAt + (getenv("NS_MODEWRONGHOLD") ? float(atof(getenv("NS_MODEWRONGHOLD"))) : 7.f)) { gd.rHeld = true; wrongStage = 2; }
    }
    if (frame % 6 == 0 || hud.count != countText()) refresh();   // ten times a second is plenty for text, and keeps the redraws cheap
    if (test && act >= 0 && frame % 120 == 0) { fprintf(stderr, "MODE t=%5.1f %s [%s] %s %s", t, hud.title.c_str(), hud.count.c_str(), hud.big.c_str(), hud.tag.c_str()); for (auto &r : hud.rows) fprintf(stderr, " | %s %s", r.k.c_str(), r.v.c_str()); for (auto &m : hud.meters) fprintf(stderr, " | %s %.2f", m.label.c_str(), m.v); fprintf(stderr, " | v %.0f km/h slip %.0f deg\n", P.speed * 3.6f, fabsf(P.beta) * 57.3f); }
  }

  int lightsNow() const { if (act < 0 || !(act == MK_TOUGE || act == MK_LOOP || act == MK_RACE || act == MK_MEET)) return -1; if (phase == PH_COUNT) return count > 2.4f ? 1 : count > 1.4f ? 2 : count > 0.4f ? 3 : 4; return phase == PH_RUN && t < 0.9f ? 4 : -1; }
  std::string countText() const { if (act < 0 || phase != PH_COUNT) return (act >= 0 && phase == PH_RUN && t < 0.9f && (act == MK_TOUGE || act == MK_LOOP || act == MK_RACE || act == MK_MEET)) ? "GO" : ""; return count > 2.4f ? "3" : count > 1.4f ? "2" : count > 0.4f ? "1" : "GO"; }
  std::string clockText() const { int m = int(clockMin) + 21 * 60; return fmt("%02d:%02d", (m / 60) % 24, m % 60); }

  // ---- everything the display shows, rebuilt a few times a second ----
  void refresh() {
    ModeHud &h = hud;
    h.active = act >= 0; h.kind = std::max(0, act); h.title = act >= 0 ? KIND_NAME[act] : ""; h.sub.clear(); h.big.clear(); h.tag.clear(); h.rows.clear(); h.meters.clear(); h.prompt.clear(); h.promptT = -1;
    h.count = countText(); h.clock = clockText(); h.page = page;
    { ModeHud::Nav &n = h.nav; n.race = false; n.gates.clear(); n.dots.clear(); n.split.clear(); n.lights = lightsNow(); guideHud(n);
      if (n.on && act != MK_RACE && !gd.soft && gd.m) { float x, z, tx, tz; gd.m->at(gd.s1, x, z, tx, tz); n.gates.push_back({x, z, 2}); } }
    marks.clear();
    auto target = [&](const MPath &m, float s, const char *name) { if (m.empty()) return; float x, z, tx, tz; m.at(s, x, z, tx, tz); marks.push_back({x, z, MK_TARGET, 1, name}); };
    switch (act) {
      case MK_DRIFT: {
        const Zone &Z = zones[size_t(idx)];
        h.sub = Z.name; h.big = commas(dr.score + dr.chain); if (dr.mult > 1) h.tag = fmt("×%d", dr.mult);
        h.rows.push_back({"Chain", commas(dr.chain), dr.chain > 0 ? 3 : 0});
        if (dr.chain > 0 && dr.wall < WALL_NEAR) h.rows.push_back({"Wall", fmt("%.1f m  +%.0f%%", dr.wall, 60 * clampf((WALL_NEAR - dr.wall) / (WALL_NEAR - 0.5f), 0, 1)), 1});
        h.rows.push_back({"Zone best", commas(get(Z.key))});
        h.meters.push_back({"ANGLE", "0°", "60°", clampf(dr.angle / 60.f, 0, 1), -1, 3});
        h.meters.push_back({"ZONE", "", "", clampf(hint / float(Z.path.p.size() - 4), 0, 1), -1, 0});
        target(Z.path, float(Z.path.p.size()) - 4, "Zone end");
        break; }
      case MK_TOUGE: {
        h.sub = fmt("West Pass · Round %d of 2 · %s", tg.round + 1, tg.round == 0 ? "you chase" : "you lead");
        h.big = phase == PH_INTER ? (tg.won[0] ? "1 – 0" : "0 – 1") : fmt("%.0f m", fabsf(tg.gap));
        h.rows.push_back({tg.lead ? "Pull out" : "Stay within", fmt("%.0f m", TOUGE_GAP)});
        if (tg.round == 1) h.rows.push_back({"Round 1", tg.won[0] ? "Won" : "Lost", tg.won[0] ? 1 : 2});
        h.rows.push_back({"Battles won", fmt("%.0f of %.0f", get("touge_wins"), get("touge_runs"))});
        bool good = tg.lead ? tg.gap > TOUGE_GAP : tg.gap <= TOUGE_GAP;
        h.meters.push_back({"GAP", "0", fmt("%.0f m", TOUGE_BREAK), clampf(fabsf(tg.gap) / TOUGE_BREAK, 0, 1), TOUGE_GAP / TOUGE_BREAK, good ? 1 : 2});
        if (tg.path) { h.meters.push_back({tg.round == 0 ? "TO THE SUMMIT" : "TO THE FOOT", "", "", clampf(hint / float(tg.path->p.size() - 12), 0, 1), -1, 0}); target(*tg.path, float(tg.path->p.size()) - 12, "Finish"); }
        break; }
      case MK_LOOP: {
        h.sub = "Expressway · one lap through traffic"; h.big = stopwatch(phase == PH_RUN ? t : 0);
        h.rows.push_back({"Bonus", fmt("-%.2f s", lp.bonus), lp.bonus > 0 ? 1 : 0});
        h.rows.push_back({"Near misses", fmt("%d", lp.near)});
        h.rows.push_back({"Speed trap", lp.traps ? fmt("%d of 4 · %.0f km/h", lp.traps, lp.trapV[lp.traps - 1]) : std::string("0 of 4")});
        h.rows.push_back({"Best", has("loop_time") ? stopwatch(float(get("loop_time"))) : std::string("-")});
        h.meters.push_back({"LAP", "", "", clampf((hint - 16) / loopPath.lapLen, 0, 1), -1, 0});
        if (lp.traps < 4) target(loopPath, 16 + loopPath.lapLen * (0.09f + 0.25f * lp.traps), "Speed trap"); else target(loopPath, 16 + loopPath.lapLen, "Finish");
        break; }
      case MK_DELIVERY: {
        const CargoKind &C = CARGO[dl.cargo]; const Drop &D = drops[size_t(dl.dest)];
        h.sub = std::string(C.name) + " to " + D.name; h.big = stopwatch(t);
        float left = dl.path.length() - dl.path.dist(hint);
        h.rows.push_back({"Distance", left > 950 ? fmt("%.1f km", left / 1000) : fmt("%.0f m", left)});
        h.rows.push_back({"Par", stopwatch(dl.par), t <= dl.par ? 0 : 2});
        h.rows.push_back({"Knocks", fmt("%d", dl.hits), dl.hits ? 2 : 0});
        h.meters.push_back({dl.cargo == 0 ? "SPILLED" : dl.cargo == 1 ? "DAMAGE" : "WILTED", "", "", clampf(dl.spill / 100.f, 0, 1), -1, dl.spill > 60 ? 2 : 0});
        h.meters.push_back({"G-FORCE", "0", "1 g", clampf(dl.g, 0, 1), C.g0, dl.g > C.g0 ? 2 : 1});
        marks.push_back({D.x, D.z, MK_TARGET, 1, D.name});
        if (frame % 30 == 0 || h.route.empty()) routeFrom(dl.path, hint, 1e9f);
        if (hypotf(P.x - D.x, P.z - D.z) < 30) { h.prompt = "Stop here to hand it over"; h.promptT = dl.stopT / DWELL; }
        break; }
      case MK_MEET: {
        h.title = "MEET SPRINT"; h.sub = "To the east interchange"; h.big = stopwatch(phase == PH_RUN ? t : 0);
        MCar a; float gap = 0; if (mt.rival >= 0 && H.car(mt.cars[size_t(mt.rival)].slot, a)) gap = sprintPath.dist(hint) - sprintPath.dist(a.s);
        h.rows.push_back({gap >= 0 ? "Ahead by" : "Behind by", fmt("%.0f m", fabsf(gap)), gap >= 0 ? 1 : 2});
        h.rows.push_back({"Sprints won", fmt("%.0f of %.0f", get("meet_wins"), get("meet_sprints"))});
        h.meters.push_back({"SPRINT", "", "", clampf((hint - 96) / (float(sprintPath.p.size()) - 108), 0, 1), -1, 0});
        target(sprintPath, float(sprintPath.p.size()) - 12, "Finish");
        break; }
      case MK_RACE: {
        const Course &c = courses[size_t(idx)];
        h.sub = c.name + (c.laps > 0 ? " · circuit" : " · sprint") + " · " + DIFF_NAME[diff]; h.big = fmt("P%d", rc.pos); h.tag = fmt("/ %d", rc.nAI + 1);
        if (c.laps > 0) h.rows.push_back({"Lap", fmt("%d / %d", rc.lap, c.laps), 3});
        h.rows.push_back({"Time", stopwatch(phase == PH_RUN ? t : 0)});
        if (c.laps > 0) { h.rows.push_back({"This lap", stopwatch(phase == PH_RUN ? t - rc.lapStart : 0)}); h.rows.push_back({"Best lap", rc.bestLap > 0 ? stopwatch(rc.bestLap) : std::string("-")}); }
        if (!rc.ahead.empty()) h.rows.push_back({"Ahead · " + rc.aheadName, rc.ahead + " s", 2});
        if (!rc.behind.empty()) h.rows.push_back({"Behind · " + rc.behindName, rc.behind + " s", 1});
        h.rows.push_back({"Checkpoint", fmt("%d / %zu", std::min(rc.cp + 1, int(rc.cps.size())), rc.cps.size())});
        if (rc.splitT > 0) h.rows.push_back({"Split", rc.split, rc.splitTone});
        h.rows.push_back({"Course best", has(c.key + "_time") ? stopwatch(float(get(c.key + "_time"))) : std::string("-")});
        h.meters.push_back({"RACE", "", "", clampf((hint - rc.s0) / std::max(1.f, rc.finish - rc.s0), 0, 1), -1, 0});
        ModeHud::Nav &n = h.nav; n.race = true; n.pos = rc.pos; n.of = rc.nAI + 1; n.lap = c.laps > 0 ? rc.lap : 0; n.laps = c.laps;
        n.split = rc.splitT > 0 ? rc.split : std::string(); n.splitTone = rc.splitTone;
        n.gates.clear(); n.dots.clear();
        for (int j = rc.cp; j < int(rc.cps.size()); j++) { float x, z, tx, tz; c.path.at(rc.cps[size_t(j)], x, z, tx, tz); if (c.laps > 0 && rc.cps[size_t(j)] - hint > c.path.lapLen) break; n.gates.push_back({x, z, j + 1 == int(rc.cps.size()) ? 2 : j == rc.cp ? 1 : 0}); }
        { std::vector<const Rival *> o; for (auto &R : rv) o.push_back(&R); std::sort(o.begin(), o.end(), [](const Rival *a, const Rival *b) { return a->dist > b->dist; }); int pp = 1; float dP = c.path.dist(hint); for (auto *R : o) { if (pp == rc.pos && R->dist < dP) pp++; n.dots.push_back({R->x, R->z, pp++}); } }
        if (rc.cp < int(rc.cps.size())) target(c.path, rc.cps[size_t(rc.cp)], rc.cp + 1 == int(rc.cps.size()) ? "Finish" : "Checkpoint");
        break; }
      default: {
        for (size_t i = 0; i < mk.size(); i++) { if (mk[i].kind == MK_MEET && !mt.on) continue; marks.push_back({mk[i].x, mk[i].z, mk[i].kind, int(i) == promptMk ? 1 : 0, mk[i].name}); }
        if (promptMk >= 0) {
          const Mk &m = mk[size_t(promptMk)];
          if (m.kind == MK_MEET) h.prompt = "CAR MEET  ·  flash your lights at a car (L) to challenge it to a sprint";
          else { h.prompt = std::string(KIND_NAME[m.kind]) + "  ·  " + m.name + "  ·  stop on the marker to start" + (m.kind == MK_RACE ? std::string("  ·  ") + DIFF_NAME[diff] + " (F changes)" : std::string()); h.promptT = dwell / DWELL; }
        } else if (mt.on && S.meet.y >= 0 && hypotf(P.x - S.meet.x, P.z - S.meet.z) < 55) h.prompt = "CAR MEET  ·  flash your lights at a car (L) to challenge it to a sprint";
        break; }
    }
    if (act >= 0 && phase == PH_COUNT && h.prompt.empty()) h.prompt = "Esc abandons";
    if (msgT > 0 && act < 0 && h.prompt.empty()) h.prompt = msg;
    if (page) {
      h.checks.clear(); h.bests.clear();
      for (int k = 0; k < NHUNT; k++) h.checks.push_back({HUNTS[k].name, HUNTS[k].hint, get(std::string("hunt_") + HUNTS[k].key) > 0});
      for (auto &z : zones) h.bests.push_back({"Drift · " + z.name, has(z.key) ? commas(get(z.key)) : std::string("-")});
      h.bests.push_back({"Touge battles won", fmt("%.0f of %.0f", get("touge_wins"), get("touge_runs"))});
      h.bests.push_back({"Midnight loop", has("loop_time") ? stopwatch(float(get("loop_time"))) : std::string("-")});
      for (auto &c : CARGO) { std::string k = std::string("delivery_") + c.key; h.bests.push_back({std::string("Delivery · ") + c.name, has(k) ? fmt("%.0f / 100", get(k)) : std::string("-")}); }
      h.bests.push_back({"Meet sprints won", fmt("%.0f of %.0f", get("meet_wins"), get("meet_sprints"))});
      for (auto &c : courses) h.bests.push_back({"Race · " + c.name, has(c.key + "_time") ? stopwatch(float(get(c.key + "_time"))) : std::string("-")});
    }
    // a stamp of what is on show, so the display redraws only when something has changed
    uint32_t s = 2166136261u;
    auto mix = [&](const std::string &q) { for (char ch : q) s = (s ^ uint8_t(ch)) * 16777619u; s = (s ^ 0x1f) * 16777619u; };
    mix(h.title); mix(h.sub); mix(h.big); mix(h.tag); mix(h.prompt); mix(h.count); mix(h.clock); mix(h.cardTitle);
    for (auto &r : h.rows) { mix(r.k); mix(r.v); }
    for (auto &m : h.meters) { mix(m.label); s = (s ^ uint32_t(m.v * 200) ^ uint32_t(m.tone << 12)) * 16777619u; }
    { const ModeHud::Nav &n = h.nav; mix(n.turnNote); mix(n.warnLine); mix(n.split); mix(n.resTitle);
      s = (s ^ uint32_t(n.turnDist + 2) ^ uint32_t((n.turnDir + 2) << 14) ^ uint32_t(n.warn << 17) ^ uint32_t((n.warnArrow + 2) << 20) ^ (n.flash ? 0x800000u : 0) ^ uint32_t((n.lights + 2) << 24)) * 16777619u;
      s = (s ^ uint32_t(n.returnT * 50 + 3) ^ uint32_t(n.pos << 9) ^ uint32_t(n.lap << 13) ^ (n.results ? 0x20000u : 0) ^ (n.on ? 0x40000u : 0)) * 16777619u; }
    s = (s ^ uint32_t(h.promptT * 40 + 2) ^ (h.card ? 0x100u : 0) ^ (h.page ? 0x200u : 0) ^ (h.active ? 0x400u : 0) ^ uint32_t(marks.size() << 12)) * 16777619u;
    h.stamp = s;
  }

  void flashLights() {
    flashT = 0.5f;
    if (act >= 0 || !mt.on) return;
    float fx = sinf(P.yaw), fz = cosf(P.yaw); int best = -1; float bd = 32;
    for (size_t k = 0; k < mt.cars.size(); k++) {
      float dx = mt.cars[k].x - P.x, dz = mt.cars[k].z - P.z, d = hypotf(dx, dz);
      if (d < 3 || d > bd || (dx * fx + dz * fz) / d < 0.9f) continue;   // in the beam: within about 25 degrees of straight ahead
      bd = d; best = int(k);
    }
    if (test) fprintf(stderr, "MODE meet flash: %s\n", best >= 0 ? "a parked car answers" : "nobody in the beam");
    if (best >= 0 && !sprintPath.empty()) challenge(best);
  }

  // ---- glowing ground markers (flat additive sprites: no new shader) ----
  static void sprite(FrameData &out, simd_float3 c, simd_float3 ax, simd_float3 ay, simd_float4 col) {
    static const float Q[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    for (auto &q : Q) { simd_float3 p = c + ax * q[0] + ay * q[1]; out.particles.push_back({{p.x, p.y, p.z}, 3, {q[0] * 0.5f + 0.5f, q[1] * 0.5f + 0.5f}, {0, 0}, {col.x, col.y, col.z, col.w}}); }
  }
  // ---- the guide's colours in the world (linear light; the display's are in modes_ui.mm) ----
  static constexpr simd_float3 GUIDE_GATE = {1.0f, 0.78f, 0.30f}, GUIDE_FINISH = {0.95f, 0.97f, 1.0f}, GUIDE_TURN = {1.0f, 0.62f, 0.10f}, GUIDE_SHUT = {1.0f, 0.10f, 0.08f};
  static simd_float3 tone(int kind) {
    switch (kind) {
      case MK_DRIFT: return simd_make_float3(1.0f, 0.30f, 0.55f);
      case MK_TOUGE: return simd_make_float3(0.85f, 0.90f, 1.0f);
      case MK_LOOP: return simd_make_float3(0.25f, 0.55f, 1.0f);
      case MK_DELIVERY: return simd_make_float3(0.25f, 1.0f, 0.62f);
      case MK_MEET: return simd_make_float3(0.65f, 0.45f, 1.0f);
      case MK_RACE: return simd_make_float3(1.0f, 0.88f, 0.5f);
      default: return simd_make_float3(0.55f, 0.85f, 1.0f);
    }
  }
  void effects(FrameData &out) const {
    simd_float3 cam = out.cam.pos, fw = out.cam.target - cam; fw = simd_length(fw) > 1e-4f ? simd_normalize(fw) : simd_make_float3(0, 0, 1);
    simd_float3 right = simd_cross(fw, simd_make_float3(0, 1, 0)); right = simd_length(right) > 1e-4f ? simd_normalize(right) : simd_make_float3(1, 0, 0);
    const simd_float3 X = simd_make_float3(1, 0, 0), Z = simd_make_float3(0, 0, 1), Y = simd_make_float3(0, 1, 0);
    for (auto &m : marks) {
      float dx = m.x - cam.x, dz = m.z - cam.z, d2 = dx * dx + dz * dz;
      if (d2 > 260 * 260 || m.kind == MK_MEET) continue;
      float y = S.height(m.x, m.z) + 0.07f, pulse = 0.8f + 0.2f * sinf(now * 3.2f), far = clampf(1.3f - sqrtf(d2) / 260.f, 0.15f, 1), k = (m.state ? 1.25f : 0.8f) * pulse * far;
      simd_float3 c = tone(m.kind) * k, at = simd_make_float3(m.x, y, m.z);
      float R = m.kind == MK_TARGET ? 5.0f : 3.4f;
      for (int i = 0; i < 36; i++) {   // the ring, a soft pool inside it, and a thin column of light that can be seen from down the road
        float a = (float(i) + now * 0.4f) * (2 * PI / 36), ca = cosf(a), sa = sinf(a);
        sprite(out, at + simd_make_float3(ca * R, 0, sa * R), simd_make_float3(-sa, 0, ca) * 0.5f, simd_make_float3(ca, 0, sa) * 0.13f, simd_make_float4(c.x * 1.7f, c.y * 1.7f, c.z * 1.7f, 0));
      }
      sprite(out, at, X * (R * 1.05f), Z * (R * 1.05f), simd_make_float4(c.x * 0.22f, c.y * 0.22f, c.z * 0.22f, 0));
      sprite(out, at + Y * 7.f, right * 0.22f, Y * 7.f, simd_make_float4(c.x * 0.9f, c.y * 0.9f, c.z * 0.9f, 0));
      if (m.kind == MK_TARGET && m.state) sprite(out, at + Y * 14.f, right * 0.8f, Y * 14.f, simd_make_float4(c.x * 0.25f, c.y * 0.25f, c.z * 0.25f, 0));
    }
    guideEffects(out, right, simd_cross(right, fw));
    // main beams: the player's flash, and a parked car answering
    auto beams = [&](float x, float y, float z, float yaw, float L, float W, float a) {
      float fx = sinf(yaw), fz = cosf(yaw);
      simd_float3 up = simd_cross(right, fw);
      for (float sx : {-1.f, 1.f}) { simd_float3 q = simd_make_float3(x + fx * (L * 0.5f - 0.1f) + fz * sx * W * 0.34f, y + 0.62f, z + fz * (L * 0.5f - 0.1f) - fx * sx * W * 0.34f); sprite(out, q, right * 0.55f, up * 0.55f, simd_make_float4(9 * a, 9.5f * a, 11 * a, 0)); }
      sprite(out, simd_make_float3(x + fx * 9, y + 0.06f, z + fz * 9), simd_make_float3(fz, 0, -fx) * 2.6f, simd_make_float3(fx, 0, fz) * 7.f, simd_make_float4(0.9f * a, 0.95f * a, 1.1f * a, 0));
    };
    if (flashT > 0 && fmodf(flashT, 0.25f) > 0.09f) beams(P.x, P.y, P.z, P.yaw, P.L, P.W, 1);
    if (mt.flashBack > 0 && mt.rival >= 0 && fmodf(mt.flashBack, 0.3f) > 0.12f) { MCar a; if (H.car(mt.cars[size_t(mt.rival)].slot, a)) beams(a.x, a.y, a.z, a.yaw, a.L, a.W, 1); }
  }
};

Modes::Modes(ModeHost &host, const Scene &scene) : d(new Impl(host, scene)) {}
Modes::~Modes() = default;
// NS_MODEDEBUG also reports what the activities cost each frame (update + marker sprites), averaged over ten seconds
static double gCost = 0, gWorst = 0; static int gCostN = 0;
static void cost(std::chrono::steady_clock::time_point t0) {
  static const bool on = getenv("NS_MODEDEBUG") != nullptr; if (!on) return;
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  gCost += ms; gWorst = std::max(gWorst, ms);
  if (++gCostN == 1200) { fprintf(stderr, "MODES cost %.4f ms a frame (update + effects), worst call %.3f ms\n", gCost / 600, gWorst); gCost = gWorst = 0; gCostN = 0; }
}
void Modes::update(float dt) { auto t0 = std::chrono::steady_clock::now(); d->update(dt); cost(t0); }
void Modes::effects(FrameData &out) const { auto t0 = std::chrono::steady_clock::now(); d->effects(out); cost(t0); }
const std::vector<ModeMarker> &Modes::markers() const { return d->marks; }
const ModeHud &Modes::hud() const { return d->hud; }
bool Modes::escape() {
  if (d->page) { d->page = false; d->refresh(); return true; }
  if (d->act >= 0) { d->abandon("Esc"); d->refresh(); return true; }
  if (d->hud.card) { d->hud.card = false; d->refresh(); }
  return false;
}
void Modes::flashLights() { d->flashLights(); d->refresh(); }
void Modes::togglePage() { d->page = !d->page; d->refresh(); }
bool Modes::key(int keyCode, bool down, bool repeat) { bool used = d->key(keyCode, down, repeat); if (used) d->refresh(); return used; }
int Modes::difficulty() const { return d->diff; }
void Modes::setDifficulty(int v) { d->setDiff(v); }
std::string Modes::photo(const Camera &cam, float aspect) { std::string s = d->photo(cam, aspect); d->refresh(); return s; }

// ---- the menu's event list (ui package): what there is, the best so far, and starting one from its start line ----
std::vector<ModeEvent> Modes::events() const {
  const Impl &M = *d; std::vector<ModeEvent> out;
  auto add = [&](int kind, int idx, const std::string &name, const std::string &best, const std::string &note, bool done) { ModeEvent e; e.kind = kind; e.idx = idx; e.name = name; e.best = best; e.note = note; e.done = done; out.push_back(e); };
  for (size_t i = 0; i < M.zones.size(); i++) add(MK_DRIFT, int(i), M.zones[i].name, M.has(M.zones[i].key) ? commas(M.get(M.zones[i].key)) : "", M.zones[i].barrier ? "Mountain road, barriers both sides" : "Open streets", M.has(M.zones[i].key));
  if (!M.tougeUp.empty()) add(MK_TOUGE, 0, "West Pass", fmt("%.0f of %.0f won", M.get("touge_wins"), M.get("touge_runs")), "Two runs against one rival: lead, then chase", M.get("touge_wins") > 0);
  if (!M.loopPath.empty()) add(MK_LOOP, 0, "Expressway loop", M.has("loop_time") ? stopwatch(float(M.get("loop_time"))) : "", "One lap of the ring through the traffic", M.has("loop_time"));
  { double db = -1; for (auto &c : CARGO) { std::string k = std::string("delivery_") + c.key; if (M.has(k)) db = std::max(db, M.get(k)); }
    for (size_t i = 0; i < M.rests.size(); i++) add(MK_DELIVERY, int(i), M.rests[i].name, db >= 0 ? fmt("%.0f / 100", db) : "", "Ramen, cake or flowers: get it there without spilling", db >= 0); }
  if (M.S.meet.y >= 0) add(MK_MEET, 0, "Parking area", fmt("%.0f of %.0f won", M.get("meet_wins"), M.get("meet_sprints")), "Midnight to 4:00. Flash your lights (L) at a parked car to race it", M.get("meet_wins") > 0);
  for (size_t i = 0; i < M.courses.size(); i++) { const Impl::Course &c = M.courses[i]; add(MK_RACE, int(i), c.name, M.has(c.key + "_time") ? stopwatch(float(M.get(c.key + "_time"))) : "", c.laps > 0 ? fmt("Circuit, %d laps, %d rivals", c.laps, c.nAI) : fmt("Point to point, %d rivals", c.nAI), M.has(c.key + "_time")); }
  for (int k = 0; k < Impl::NHUNT; k++) { bool got = M.get(std::string("hunt_") + M.HUNTS[k].key) > 0; add(MK_HUNT, k, M.HUNTS[k].name, got ? "Taken" : "", M.HUNTS[k].hint, got); }
  return out;
}
bool Modes::begin(int kind, int i) {
  Impl &M = *d;
  M.P = M.P0 = M.H.player();
  if (!M.started) { M.started = true; M.lockMk = -1; }
  if (M.act >= 0) M.abandon("menu");
  M.hud.card = false; M.page = false; M.dwell = 0;
  bool ok = true;
  switch (kind) {
    case MK_DRIFT: if (i < 0 || i >= int(M.zones.size())) { ok = false; break; } M.toGrid(M.zones[size_t(i)].path, 8, 0); M.P = M.H.player(); M.start(MK_DRIFT, i); break;
    case MK_TOUGE: if (M.tougeUp.empty()) { ok = false; break; } M.start(MK_TOUGE, 0); break;
    case MK_LOOP: if (M.loopPath.empty()) { ok = false; break; } M.start(MK_LOOP, 0); break;
    case MK_DELIVERY: { if (i < 0 || i >= int(M.rests.size())) { ok = false; break; } float x = M.rests[size_t(i)].x, z = M.rests[size_t(i)].z, yaw = 0; int e = 0, pi = 0; float rx, rz;
      if (M.snapRoad(x, z, rx, rz, &e, &pi)) { const RoadSample &q = M.S.edges[size_t(e)].pts[size_t(pi)]; yaw = atan2f(q.tx, q.tz); }   // facing along the road outside
      M.H.place(x, z, yaw); M.P = M.H.player(); M.start(MK_DELIVERY, i); break; }
    case MK_MEET: { float x, z, yaw; if (!M.huntSpot(11, x, z, yaw)) { ok = false; break; } M.H.place(x, z, yaw); M.P = M.H.player(); M.lockMk = -1; break; }   // (the caller sets the clock: the meet gathers from midnight)
    case MK_RACE: if (i < 0 || i >= int(M.courses.size())) { ok = false; break; } M.start(MK_RACE, i); break;
    case MK_HUNT: { float x, z, yaw; if (i < 0 || i >= Impl::NHUNT || !M.huntSpot(i, x, z, yaw)) { ok = false; break; } M.H.place(x, z, yaw); M.P = M.H.player(); M.lockMk = M.nearestMk(18); M.note(std::string("Photo hunt: ") + M.HUNTS[i].hint + "  (P: photo mode)"); break; }
    default: ok = false;
  }
  M.refresh();
  return ok;
}
