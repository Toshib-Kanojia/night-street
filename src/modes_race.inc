// Races you can read, and rivals you can race. Included inside Modes::Impl (modes.cpp).
//
//   the course guide   every routed activity (race, touge, midnight loop, meet sprint, delivery) gets a Guide: its turns (for the
//                      chevron boards and the "300 m, left" arrow), the junction exits that are not the way (closed off with
//                      flashing lights, never with walls), and places to put the car back
//   WRONG WAY          the car is projected on the course every frame: driving against it, losing ground, or leaving it raises
//                      the warning; a few seconds of that and "hold R" puts the car back at rest at the last place it was right
//   the rivals         each has a skill and a car. Its speed everywhere comes from the curvature of the course's racing line and
//                      the grip, brakes and engine that car has in the player's own hands (RacePerf, modes.h), scaled by skill;
//                      see driveRivals for the rubber band and its limits
//   the stand-in pilot is in modes_host.inc (style 3): NS_PILOTSKILL=0..1
//
// Test hooks: NS_PILOTSKILL=0.6 (how good the stand-in driver is), NS_DIFFICULTY=0|1|2, NS_MODEWRONG=8 (eight seconds into the run
// the stand-in turns round and drives the wrong way; six seconds later it holds R), NS_RACELOG=1 (positions twice a second)

// ---- tuning: the course guide ----
static constexpr float LINE_EDGE = 1.9f;            // the racing line keeps this far from the edge of the road (m)
static constexpr float LINE_SLEW = 0.055f;          // and crosses the road no faster than this (m per m travelled), so that the rivals can follow it
static constexpr float TURN_K = 0.010f, TURN_ANGLE = 0.42f;   // a turn worth a sign: tighter than 100 m radius, through more than 24 degrees
static constexpr float WW_AGAINST = 1.0f;           // seconds driving against the course before WRONG WAY
static constexpr float WW_BACK = 30.f;              // or this many metres of ground lost
static constexpr float WW_OFF = 1.2f, WW_MARGIN = 7.f;   // seconds further than this beyond the road's edge before OFF COURSE
static constexpr float WW_OFFER = 3.5f, WW_HOLD = 0.8f, WW_GIVEUP = 20.f;   // "hold R" is offered after this long; R held this long does it; this long off the course ends the activity
static constexpr float RESPAWN_EVERY = 180.f;       // places to put the car back, metres apart
// ---- tuning: the race ----
static constexpr float GRID_STEP = 4.5f, GRID_SIDE = 2.4f;   // a staggered grid: each car this far behind the last, on alternate sides
static constexpr float CP_EVERY = 220.f;            // checkpoints, metres apart
// how much of its car's grip the slowest and the fastest rival use, by difficulty; brakes and throttle follow the same spread
static constexpr float RIVAL_GRIP[3][2] = {{0.56f, 0.70f}, {0.63f, 0.78f}, {0.71f, 0.86f}};
static constexpr float RIVAL_BRAKE[2] = {0.52f, 0.76f}, RIVAL_THROTTLE[2] = {0.82f, 0.95f};
// the rubber band, as a fraction of speed: a rival more than RB_DEAD seconds ahead of the player eases by up to RB_EASE, one that
// far behind pushes by up to RB_PUSH, reached at RB_FULL seconds; it changes over about two seconds, never in a step
static constexpr float RB_EASE[3] = {0.060f, 0.045f, 0.020f}, RB_PUSH[3] = {0.020f, 0.030f, 0.030f};
static constexpr float RB_DEAD = 1.5f, RB_FULL = 7.f;
static constexpr float DEFEND_MOVE = 1.5f;          // a rival with the player on its tail moves this far across to cover, once
static constexpr float TRAFFIC_SPRINT = 0.35f, TRAFFIC_CIRCUIT = 0.25f, TRAFFIC_ROUTED = 0.6f;   // share of the usual traffic during a sprint, a circuit race, any other course
const char *DIFF_NAME[3] = {"EASY", "NORMAL", "HARD"};
const char *RIVAL_NAME[6] = {"Aoki", "Kuroda", "Hayashi", "Mori", "Sato", "Ishida"};
const char *CAR_SHORT[4] = {"RX-7", "GT-R", "Supra", "Evo"};

int diff = 1;
uint32_t rseed = 12345;
float rnd01() { rseed = rseed * 1664525u + 1013904223u; return float((rseed >> 8) & 0xffff) / 65535.f; }
static float smooth(float a, float b, float x) { float t = std::min(1.f, std::max(0.f, (x - a) / (b - a))); return t * t * (3 - 2 * t); }

// ---------------- the racing line ----------------
// The line that makes each bend as wide as the road allows: the points are slid across the road until the path through them
// bends as little as possible (coarse to fine), kept clear of the kerbs and of cars parked at them.
void buildLine(MPath &m) const {
  size_t n = m.p.size();
  m.lo.assign(n, 0.f); m.lk.assign(n, 0.f);
  if (n < 80) return;
  std::vector<float> lim(n);
  for (size_t i = 0; i < n; i++) {
    const MPath::P &q = m.p[i]; float w = q.w - 1.f;
    for (auto &b : S.bays) { float bx = b.x - b.nx * b.lat, bz = b.z - b.nz * b.lat; if (fabsf(q.x - bx) > 26 || fabsf(q.z - bz) > 26) continue; float d = hypotf(q.x - bx, q.z - bz), wn = 2 * (b.lat - 1.45f); if (d < 26) w = std::min(w, wn + (q.w - 1.f - wn) * clampf((d - 13) / 13.f, 0, 1)); }
    for (auto &kr : S.kerbRows) { if (fabsf(q.x - kr.x) > kr.z + 18 || fabsf(q.z - kr.y) > kr.z + 18) continue; float d = hypotf(q.x - kr.x, q.z - kr.y) - kr.z; if (d < 18) w = std::min(w, kr.w + (q.w - 1.f - kr.w) * clampf((d - 5) / 13.f, 0, 1)); }
    lim[i] = std::max(0.f, (w + 1.f) / 2 - LINE_EDGE);
  }
  m.lh = lim;
  std::vector<float> &o = m.lo;
  auto X = [&](size_t i) { return m.p[i].x + m.p[i].tz * o[i]; };
  auto Z = [&](size_t i) { return m.p[i].z - m.p[i].tx * o[i]; };
  for (size_t h : {size_t(24), size_t(12), size_t(6), size_t(3)})
    for (int it = 0; it < 90; it++)
      for (size_t i = 2 * h; i + 2 * h < n; i++) {
        float qx = (-X(i - 2 * h) + 4 * X(i - h) + 4 * X(i + h) - X(i + 2 * h)) / 6, qz = (-Z(i - 2 * h) + 4 * Z(i - h) + 4 * Z(i + h) - Z(i + 2 * h)) / 6;
        float want = (qx - m.p[i].x) * m.p[i].tz - (qz - m.p[i].z) * m.p[i].tx;
        o[i] += (clampf(want, -lim[i], lim[i]) - o[i]) * 0.6f;
      }
  for (int pass = 0; pass < 2; pass++) { std::vector<float> c = o; for (size_t i = 4; i + 4 < n; i++) { float a = 0; for (size_t j = i - 4; j <= i + 4; j++) a += c[j]; o[i] = clampf(a / 9, -lim[i], lim[i]); } }
  for (size_t i = 1; i < n; i++) o[i] = clampf(o[i], o[i - 1] - LINE_SLEW, o[i - 1] + LINE_SLEW);
  for (size_t i = n - 1; i-- > 0;) o[i] = clampf(o[i], o[i + 1] - LINE_SLEW, o[i + 1] + LINE_SLEW);
  std::vector<float> k(n, 0.f);
  const size_t g = 4;
  for (size_t i = 2 * g; i + 2 * g < n; i++) {
    float a0 = atan2f(X(i) - X(i - 2 * g), Z(i) - Z(i - 2 * g)), a1 = atan2f(X(i + 2 * g) - X(i), Z(i + 2 * g) - Z(i));
    k[i] = wrapPi(a1 - a0) / std::max(1.f, hypotf(X(i + g) - X(i - g), Z(i + g) - Z(i - g)));
  }
  for (size_t i = 3; i + 3 < n; i++) { float a = 0; for (size_t j = i - 3; j <= i + 3; j++) a += k[j]; m.lk[i] = a / 7; }
}
// how long a car takes over a stretch at a given share of its grip (the same sums the rivals drive by): for the debug print-out
float estimate(const MPath &m, float s0, float s1, const RacePerf &Q, float grip, float brake, float thr) const {
  int a = std::max(0, int(s0)), b = std::min(int(m.p.size()) - 1, int(s1)); if (b <= a) return 0;
  std::vector<float> v(size_t(b - a + 1));
  for (int i = a; i <= b; i++) { float k = fabsf(m.lk.empty() ? m.p[size_t(i)].k : m.lk[size_t(i)]); v[size_t(i - a)] = std::min(Q.vt * 0.97f, k > 1e-4f ? sqrtf(Q.aLat * grip / k) : 1e3f); }
  for (int i = b - 1; i >= a; i--) { float ds = m.d[size_t(i) + 1] - m.d[size_t(i)]; v[size_t(i - a)] = std::min(v[size_t(i - a)], sqrtf(v[size_t(i - a) + 1] * v[size_t(i - a) + 1] + 2 * Q.brake * brake * ds)); }
  float t = 0, u = 0.5f;
  for (int i = a; i < b; i++) {
    float ds = m.d[size_t(i) + 1] - m.d[size_t(i)], acc = Q.a0 * thr * std::max(0.02f, 1 - u / Q.vt) * (u < 15 ? Q.launch + (1 - Q.launch) * u / 15 : 1.f);
    float un = std::min(v[size_t(i - a) + 1], sqrtf(u * u + 2 * acc * ds));
    t += 2 * ds / std::max(0.5f, u + un); u = un;
  }
  return t;
}

// ---------------- the course guide ----------------
struct Turn { float s, sIn, sOut, ang; int dir; };       // dir: +1 left, -1 right
struct Shut { float x, z, ax, az, half; };               // a junction exit that is not the way: where, the direction across it, half its width
struct Guide {
  const MPath *m = nullptr; float s0 = 0, s1 = 0; bool soft = false;   // soft: a delivery (any road will do: no warnings, no closed exits)
  std::vector<Turn> turns; std::vector<Shut> shut; std::vector<float> rs;
  float against = 0, off = 0, bad = 0, holdR = 0, best = 0, flashT = 0, zoom = 1, stuck = 0; int warn = 0, arrow = 0, resets = 0; bool rHeld = false;
} gd;
void guideOff() { gd = Guide(); }
void guideBuild(const MPath &m, float s0, float s1, bool soft) {
  gd = Guide(); gd.m = &m; gd.s0 = s0; gd.s1 = std::min(s1, float(m.p.size() - 1)); gd.soft = soft; gd.best = s0;
  int a = std::max(5, int(s0)), b = std::min(int(m.p.size()) - 6, int(gd.s1));
  auto ks = [&](int i) { float q = 0; for (int j = i - 4; j <= i + 4; j++) q += m.p[size_t(j)].k; return q / 9; };
  // turns: stretches of one-way curvature that add up to a real change of direction
  int st = -1, sg = 0, quiet = 0, peak = 0; float ang = 0, pk = 0;
  auto close = [&](int end) { if (st >= 0 && fabsf(ang) > TURN_ANGLE) gd.turns.push_back({float(peak), float(st), float(end), ang, ang > 0 ? 1 : -1}); st = -1; ang = 0; pk = 0; quiet = 0; };
  for (int i = a; i <= b; i++) {
    float k = ks(i), ds = m.d[size_t(i) + 1] - m.d[size_t(i)];
    if (st >= 0 && fabsf(k) > TURN_K && (k > 0 ? 1 : -1) != sg) close(i);
    if (st < 0) { if (fabsf(k) > TURN_K) { st = i; sg = k > 0 ? 1 : -1; ang = k * ds; pk = fabsf(k); peak = i; quiet = 0; } continue; }
    ang += k * ds;
    if (fabsf(k) > pk) { pk = fabsf(k); peak = i; }
    quiet = fabsf(k) < TURN_K * 0.6f ? quiet + 1 : 0;
    if (quiet > 10) close(i - 10);
  }
  close(b);
  // junction exits that are not the course
  if (!soft) {
    std::vector<char> used(S.edges.size(), 0); for (int e : m.edges) used[size_t(e)] = 1;
    std::vector<std::pair<int, int>> seen;
    int from = m.startNode;
    for (size_t k = 0; k + 1 < m.edges.size(); k++) {
      const NetEdge &e = S.edges[size_t(m.edges[k])]; int node = e.a == from ? e.b : e.a; from = node;
      for (int e2 : S.nodes[size_t(node)].edges) {
        if (used[size_t(e2)] || std::find(seen.begin(), seen.end(), std::make_pair(node, e2)) != seen.end()) continue;
        seen.push_back({node, e2});
        const NetEdge &o = S.edges[size_t(e2)]; size_t np = o.pts.size(); if (np < 4) continue;
        size_t j = std::min<size_t>(5, np - 1); const RoadSample &q = o.pts[o.a == node ? j : np - 1 - j];
        gd.shut.push_back({q.x, q.z, q.tz, -q.tx, o.w / 2});
      }
    }
  }
  // places to put the car back: on the straighter bits, every so often
  float next = m.dist(s0);
  for (int i = a; i <= b; i++) if (m.d[size_t(i)] >= next && fabsf(ks(i)) < 0.006f) { gd.rs.push_back(float(i)); next = m.d[size_t(i)] + RESPAWN_EVERY; }
  if (gd.rs.empty()) gd.rs.push_back(s0);
  if (getenv("NS_MODEDEBUG")) {
    fprintf(stderr, "MODE guide: %zu turns, %zu closed exits, %zu return points |", gd.turns.size(), gd.shut.size(), gd.rs.size());
    for (auto &q : gd.turns) fprintf(stderr, " %s%.0f@%.0fm", q.dir > 0 ? "L" : "R", fabsf(q.ang) * 57.3f, m.dist(q.sIn) - m.dist(s0));
    fprintf(stderr, "\n");
  }
}
// the car against the course, once a frame (hint and lat are fresh from the projection). True: the activity should be abandoned.
bool guideUpdate(float dt, float allow) {
  const MPath &m = *gd.m;
  float x, z, tx, tz; m.at(hint, x, z, tx, tz);
  float d = hypotf(P.x - x, P.z - z), w = m.p[size_t(clampf(hint, 0, float(m.p.size() - 1)))].w;
  bool onRoad = d < w / 2 + WW_MARGIN;
  float vAlong = P.vx * tx + P.vz * tz, hAlong = sinf(P.yaw) * tx + cosf(P.yaw) * tz;
  if (gd.soft) { gd.warn = 0; gd.off = onRoad ? 0 : gd.off + dt; return d > allow * 3; }
  gd.against = (P.speed > 2.5f && vAlong < -0.35f * P.speed && hAlong < 0) ? gd.against + dt : std::max(0.f, gd.against - 3 * dt);
  gd.off = onRoad ? 0 : gd.off + dt;
  bool lost = onRoad && m.dist(gd.best) - m.dist(hint) > WW_BACK && hAlong < 0.3f;
  int warn = gd.against > WW_AGAINST || lost ? 1 : gd.off > WW_OFF ? 2 : (act == MK_RACE && rc.missed) ? 3 : 0;
  if (warn == 0 && onRoad && phase == PH_RUN) gd.best = std::max(gd.best, hint);
  if (warn && phase != PH_RUN) warn = 0;
  // which way to go: round, if the course is behind the car; otherwise towards the road a little way on (or the gate that was missed)
  float gx, gz, gtx, gtz; m.at(warn == 3 && rc.cp < int(rc.cps.size()) ? rc.cps[size_t(rc.cp)] : hint + 25, gx, gz, gtx, gtz);
  float rel = wrapPi(atan2f(gx - P.x, gz - P.z) - P.yaw);
  gd.arrow = warn == 1 || fabsf(rel) > 2.2f ? 0 : fabsf(rel) < 0.3f ? 2 : rel > 0 ? 1 : -1;
  if (warn != gd.warn && test) fprintf(stderr, "MODE guide (t=%.1f): %s (against %.1f s, off %.1f s, %.0f m from the course, lost %.0f m)\n", t, warn == 1 ? "WRONG WAY" : warn == 2 ? "OFF COURSE" : warn == 3 ? "MISSED CHECKPOINT" : "back on course", gd.against, gd.off, d, m.dist(gd.best) - m.dist(hint));
  gd.warn = warn; gd.bad = warn ? gd.bad + dt : 0; gd.flashT += dt;
  gd.holdR = gd.rHeld && phase == PH_RUN ? gd.holdR + dt : 0;
  if (test) {   // the stand-in driver does what a person would: takes the offer when it comes, and asks for it when stuck fast
    gd.stuck = P.speed < 2.5f && phase == PH_RUN && t > 4 ? gd.stuck + dt : 0;
    if ((gd.bad > WW_OFFER + 0.6f || gd.stuck > 3.5f) && wrongStage != 1) { gd.resets++; fprintf(stderr, "MODE pilot: holds R (return %d) at t=%.1f\n", gd.resets, t); gd.holdR = WW_HOLD; }
  }
  if (gd.holdR >= WW_HOLD) { backOnTrack(); return false; }
  return d > allow * 3 || (gd.off > WW_GIVEUP && !gd.rHeld);
}
void backOnTrack() {
  const MPath &m = *gd.m;
  float s = gd.rs[0]; for (float q : gd.rs) if (q <= gd.best + 1) s = q;
  float off = m.lo.empty() ? 0 : m.lo[size_t(s)];
  toGrid(m, s, off); P = H.player(); P0 = P;
  gd.against = gd.off = gd.bad = gd.holdR = gd.stuck = 0; gd.warn = 0; gd.rHeld = false; gd.best = s; offT = 0; rc.missed = false;
  say("BACK ON TRACK");
  if (test) { fprintf(stderr, "MODE guide (t=%.1f): put back on the course at point %.0f (%.0f %.0f)\n", t, s, P.x, P.z); pilotOn(); }
}
// what the display needs of the guide
void guideHud(ModeHud::Nav &n) {
  if (!gd.m || act < 0) { n.on = false; n.warn = 0; n.turnDir = 0; n.turnDist = -1; n.turnNote.clear(); n.returnT = -1; n.zoom = 1; return; }
  const MPath &m = *gd.m;
  n.on = true;
  // the ribbon: a circuit shows the lap being driven
  float lap = m.lapLen > 0 ? m.lapLen : 0, base = gd.s0, hl = hint;
  if (lap > 0) { float laps = floorf(std::max(0.f, hint - gd.s0) / lap); hl = hint - laps * lap; }
  n.done = clampf((hl - routeS0) / 5.f, 0, float(hud.route.size() / 2));
  (void)base;
  // the next turn
  n.turnDir = 0; n.turnDist = -1; n.turnNote.clear();
  float dH = m.dist(hint);
  for (auto &q : gd.turns) {
    if (q.s < hint - 2) continue;
    float dd = m.dist(q.sIn) - dH; if (dd > 900) break;
    n.turnDir = q.dir; n.turnDist = std::max(0.f, dd); break;
  }
  float toEnd = m.dist(gd.s1) - dH;
  if (n.turnDir == 0 || toEnd < n.turnDist) { n.turnDir = 0; n.turnDist = std::max(0.f, toEnd); n.turnNote = act == MK_DELIVERY ? "ARRIVE" : "FINISH"; if (toEnd > 1500) n.turnDist = -1; }
  if (n.turnDist > 0) n.turnDist = n.turnDist < 150 ? roundf(n.turnDist / 10) * 10 : n.turnDist < 1000 ? roundf(n.turnDist / 50) * 50 : roundf(n.turnDist / 100) * 100;
  n.warn = gd.warn; n.warnArrow = gd.arrow; n.flash = fmodf(gd.flashT, 0.5f) < 0.3f;
  n.warnLine = gd.warn == 1 ? "Turn round" : gd.warn == 2 ? "Back to the road" : gd.warn == 3 ? "Go back through the gate" : "";
  n.returnT = gd.bad > WW_OFFER || gd.holdR > 0 ? clampf(gd.holdR / WW_HOLD, 0, 1) : -1;
  float zw = clampf(1.32f - P.speed / 50.f * 0.5f, 0.86f, 1.32f);
  if (fabsf(zw - gd.zoom) > 0.04f) gd.zoom = roundf(zw * 25) / 25;
  n.zoom = gd.zoom;
}

// ---------------- the rivals ----------------
struct Rival {
  int slot = 0, model = 0; std::string name; simd_float4 tint;
  float grip = 0.7f, brake = 0.6f, thr = 0.9f, react = 0.3f, lane = 0, rb = 0, finT = -1, grid = 0, gridS = 0;
  float errAt = 0, errT = 0, errSide = 0, defT = 0, defMove = 0, defCool = 0, dist = 0, v = 0, x = 0, z = 0, lat = 0, passT = 0, passTo = 0; int errs = 0;
};
std::vector<Rival> rv;
// One rival, one frame. Its speed limit is the least, over the road ahead, of what its grip allows on the racing line there
// and what its brakes can lose in the distance: v = sqrt(grip / |k| + 2 * brake * d). Nothing else sets its pace.
void driveRival(Rival &R, const MPath &m, float finish, float dt, float playerD, float playerLat) {
  MCar a; if (!H.car(R.slot, a)) return;
  const RacePerf &Q = racePerf(R.model);
  float n = float(m.p.size() - 1), s = clampf(a.s, 0, n);
  R.dist = m.dist(s); R.v = a.v; R.x = a.x; R.z = a.z; m.project(a.x, a.z, s, &R.lat);
  if (R.finT < 0 && a.s >= finish) R.finT = t;
  if (R.finT >= 0) { H.rival(R.slot, 16, 4, 7, 0); return; }   // over the line: it eases off and drives on
  // the rubber band: seconds ahead of the player (+) or behind (-), turned into a small, slow change of pace
  float gapT = (R.dist - playerD) / std::max(12.f, std::max(a.v, P.speed));
  float want = gapT > RB_DEAD ? -RB_EASE[diff] * smooth(RB_DEAD, RB_FULL, gapT) : gapT < -RB_DEAD ? RB_PUSH[diff] * smooth(RB_DEAD, RB_FULL, -gapT) : 0;
  R.rb += (want - R.rb) * (1 - expf(-dt * 0.5f));
  float pace = 1 + R.rb;
  // a mistake now and then: in too hot, the car runs wide on the way out and the driver has to wait for it
  R.errT -= dt;
  float kHere = m.lk[size_t(std::min(n, s + 8))];
  if (R.errT <= 0 && R.dist > R.errAt && fabsf(kHere) > 0.018f && a.v > 12) { R.errT = 2.4f; R.errSide = kHere > 0 ? -1.f : 1.f; R.errAt = R.dist + 350 + 700 * rnd01() * (0.5f + R.grip); R.errs++; if (test && getenv("NS_RACELOG")) fprintf(stderr, "MODE rival %s runs wide at %.0f m (t=%.1f)\n", R.name.c_str(), R.dist, t); }
  float err = R.errT > 0 ? smooth(0, 0.5f, R.errT) * smooth(0, 0.6f, 2.4f - R.errT) : 0;
  float g = Q.aLat * R.grip * pace * pace * (1 - 0.34f * err), b = Q.brake * R.brake * pace;
  float cap = Q.vt * 0.97f * (1 + 0.5f * R.rb);
  for (float d = 0; d < a.v * a.v / (2 * b) + 30; d += 2) {
    float q = s + d; if (q >= n) break;
    float k = fabsf(m.lk[size_t(q)]); if (k > 1e-4f) cap = std::min(cap, sqrtf(g / k + 2 * b * d));
  }
  { float gap = playerD - R.dist;   // the player ahead in its tracks: it brakes for the player as it would for a corner, and does not drive through
    if (gap > 0 && gap < a.v * a.v / (2 * b) + 25 && fabsf(playerLat - R.lat) < 2.3f && R.passT <= 0) cap = std::min(cap, sqrtf(P.speed * P.speed + 2 * b * std::max(0.f, gap - 7.5f))); }
  if (t < R.react) cap = 0;   // its reaction to the lights
  float acc = std::max(0.4f, Q.a0 * R.thr * pace * (1 - a.v / Q.vt) * (a.v < 15 ? Q.launch + (1 - Q.launch) * a.v / 15 : 1.f));
  // where across the road: the racing line a little way ahead (the car's aim is slow to follow), its grid lane for the first
  // seconds, a step to the outside while it is in trouble, and one move to cover the player on its tail
  float ahead = std::min(n, s + 4 + a.v * 0.8f), line = m.lo[size_t(ahead)];
  line += R.grid * smooth(7, 2, t) + R.lane * smooth(4, 9, t) + R.errSide * 1.7f * err;
  R.defT -= dt; R.defCool -= dt;
  float behind = R.dist - playerD;   // the player this far behind
  if (R.defT <= 0 && R.defCool <= 0 && behind > 3 && behind < 16 && P.speed > a.v + 1 && fabsf(kHere) < 0.006f) {
    float mine = m.lo[size_t(s)], dl = playerLat - mine;
    if (fabsf(dl) > 0.8f) { R.defMove = clampf(dl, -DEFEND_MOVE, DEFEND_MOVE); R.defT = 2.5f; R.defCool = 7; }
  }
  if (R.defT > 0) line += R.defMove * smooth(0, 0.6f, R.defT);
  // overtaking: close behind another car in its tracks, the rival takes the lane beside it (whichever side has the road) and
  // holds it until it is by. Without this the cars queue: each follows the one ahead at nine tenths of its speed (updateCar).
  {
    float lim = m.lh[size_t(s)] + 0.2f, bestD = 22, oLat = 0; bool found = false;
    auto see = [&](float d, float l) { float dd = d - R.dist; if (dd > 1.5f && dd < bestD && fabsf(l - R.lat) < 3.0f) { bestD = dd; oLat = l; found = true; } };
    for (auto &O : rv) if (&O != &R && O.finT < 0) see(O.dist, O.lat);
    see(playerD, playerLat);
    if (found && lim > 2.2f) {
      if (R.passT <= 0) R.passTo = fabsf(R.lat - oLat) > 0.7f ? (R.lat > oLat ? 1.f : -1.f) : (oLat > 0 ? -1.f : 1.f);
      float to = oLat + R.passTo * 3.0f; if (fabsf(to) > lim) { R.passTo = -R.passTo; to = oLat + R.passTo * 3.0f; }
      if (fabsf(to) <= lim + 0.3f) { R.passT = 1.2f; R.defMove = clampf(to, -lim, lim); }
    }
    if (R.passT > 0) { R.passT -= dt; line = R.defMove; }
  }
  H.rival(R.slot, cap, acc, b, line);
}

// ---------------- the race ----------------
struct RaceState {
  int lap = 1, pos = 1, cp = 0, nAI = 0, knocks = 0; float lapStart = 0, bestLap = 0, lastLap = 0, s0 = 14, finish = 0, splitT = 0, hitT = 0;
  std::vector<float> cps, cpT; bool missed = false; std::string split; int splitTone = 0;
  std::string ahead, behind, aheadName, behindName;
} rc;
int lastRace = -1; bool resultsUp = false;
void raceStart(int i) {
  const Course &c = courses[size_t(i)]; rc = RaceState(); rv.clear(); lastRace = i; resultsUp = false; hud.nav.results = false;
  int n = std::min(c.nAI, H.slots() - 8);
  if (getenv("NS_RACESOLO")) n = 0;   // tests: no rivals (the stand-in driver's own time)
  rc.nAI = n; rc.pos = n + 1; rc.s0 = 14; rc.finish = c.laps > 0 ? rc.s0 + c.laps * c.path.lapLen : float(c.path.p.size()) - 10;
  for (float dd = c.path.dist(rc.s0) + CP_EVERY * 0.8f; dd < c.path.dist(rc.finish) - 60; dd += CP_EVERY) { float s = rc.s0; while (s < rc.finish && c.path.dist(s) < dd) s += 1; rc.cps.push_back(s); }
  rc.cps.push_back(rc.finish);
  // the grid: staggered, two abreast, the quickest rival on pole and the player at the back
  toGrid(c.path, rc.s0, n % 2 ? -GRID_SIDE : GRID_SIDE);
  H.traffic(&c.path, c.laps > 0 ? TRAFFIC_CIRCUIT : TRAFFIC_SPRINT, 0);   // no traffic on a race course at all: a rival stuck behind a kei truck for a whole sprint is not a race (the rest of town keeps a share of its traffic)
  H.sweep(c.path, 0, std::min(float(c.path.p.size() - 1), rc.s0 + 420));
  const uint32_t RCOL[] = {0xd8d8dc, 0x1c2a4a, 0xb01828, 0xe8c020, 0x2f7a3a};
  rseed = 977u * uint32_t(i + 1) + uint32_t(get("races_run")) * 131u;
  for (int k = 0; k < n; k++) {   // k = 0 is the slowest
    Rival R; float u = n > 1 ? float(k) / float(n - 1) : 0.6f; int g = n - 1 - k;   // grid slot, 0 = pole
    R.slot = 8 + k; R.model = (k + 1 + P.car) % 4; R.name = RIVAL_NAME[(k * 5 + i) % 6];
    uint32_t col = RCOL[k % 5]; R.tint = simd_make_float4(powf(((col >> 16) & 255) / 255.f, 2.2f), powf(((col >> 8) & 255) / 255.f, 2.2f), powf((col & 255) / 255.f, 2.2f), 1);
    R.grip = RIVAL_GRIP[diff][0] + (RIVAL_GRIP[diff][1] - RIVAL_GRIP[diff][0]) * u + 0.012f * (rnd01() - 0.5f);
    R.brake = RIVAL_BRAKE[0] + (RIVAL_BRAKE[1] - RIVAL_BRAKE[0]) * u + 0.04f * float(diff - 1);
    R.thr = RIVAL_THROTTLE[0] + (RIVAL_THROTTLE[1] - RIVAL_THROTTLE[0]) * u + 0.02f * float(diff - 1);
    R.react = 0.18f + 0.34f * rnd01(); R.lane = (rnd01() - 0.5f) * 1.2f;
    R.errAt = c.path.dist(rc.s0) + 250 + 600 * rnd01();
    float side = (g % 2) ? -GRID_SIDE : GRID_SIDE;
    R.gridS = rc.s0 + GRID_STEP * float(n - g); R.grid = side - c.path.lo[size_t(R.gridS)];
    H.drive(R.slot, c.path, R.gridS, side, R.model, false, R.tint, 1, 30); H.cap(R.slot, 0);
    rv.push_back(R);
  }
  routeFrom(c.path, 0, c.laps > 0 ? c.path.lapLen + 20 : 1e9f);
  guideBuild(c.path, rc.s0, rc.finish, false);
  countdown();
}
void raceSplit(const Course &c) {   // through a checkpoint: the time against the best run's
  int j = rc.cp - 1; rc.cpT.push_back(t);
  std::string key = c.key + fmt("_d%d_cp%d", diff, j);
  if (j + 1 < int(rc.cps.size())) {
    if (has(key)) { float dlt = t - float(get(key)); rc.split = fmt("%s%.2f", dlt < 0 ? "-" : "+", fabsf(dlt)); rc.splitTone = dlt <= 0 ? 1 : 2; } else { rc.split = stopwatch(t); rc.splitTone = 0; }
    rc.splitT = 3.5f;
    if (test) fprintf(stderr, "MODE race split %d of %zu at t=%.2f: %s  P%d\n", j + 1, rc.cps.size(), t, rc.split.c_str(), rc.pos);
  }
}
void raceOrder(const Course &c) {   // who is where, and the gaps to the cars either side
  float dP = c.path.dist(hint); int ahead = 0; float gA = 1e9f, gB = 1e9f; const Rival *ra = nullptr, *rb = nullptr;
  for (auto &R : rv) {
    float dd = R.dist - dP;
    if (dd > 0) { ahead++; if (dd < gA) { gA = dd; ra = &R; } } else if (-dd < gB) { gB = -dd; rb = &R; }
  }
  rc.pos = 1 + ahead;
  rc.ahead = ra ? fmt("+%.1f", gA / std::max(8.f, P.speed)) : std::string(); rc.aheadName = ra ? ra->name : std::string();
  rc.behind = rb ? fmt("-%.1f", gB / std::max(8.f, rb->v)) : std::string(); rc.behindName = rb ? rb->name : std::string();
}
void raceFinish(const Course &c) {
  if (c.laps > 0) { rc.lastLap = t - rc.lapStart; rc.bestLap = rc.bestLap > 0 ? std::min(rc.bestLap, rc.lastLap) : rc.lastLap; }
  std::string dk = fmt("_d%d", diff);
  bool nb = better(c.key + "_time", t, true); better(c.key + "_pos", rc.pos, true);
  if (!has(c.key + dk + "_time") || t < get(c.key + dk + "_time")) { sv[c.key + dk + "_time"] = t; for (size_t j = 0; j < rc.cpT.size(); j++) sv[c.key + fmt("_d%d_cp%zu", diff, j)] = rc.cpT[j]; }   // the splits to beat are the best run's at this difficulty
  if (c.laps > 0) better(c.key + "_lap", rc.bestLap, true);
  sv["races_run"] = get("races_run") + 1; if (rc.pos == 1) sv["races_won"] = get("races_won") + 1; store();
  // the table: rivals already home have their times; the rest are given the time their pace so far will bring them in at
  struct E { std::string name, car; float time; bool you, est; };
  std::vector<E> es; es.push_back({"YOU", CAR_SHORT[P.car & 3], t, true, false});
  float dF = c.path.dist(rc.finish);
  for (auto &R : rv) { bool home = R.finT >= 0; float left = std::max(0.f, dF - R.dist), avg = std::max(8.f, (R.dist - c.path.dist(R.gridS)) / std::max(1.f, t)); es.push_back({R.name, CAR_SHORT[R.model & 3], home ? R.finT : t + std::max(0.05f, left / avg), false, !home}); }
  std::stable_sort(es.begin(), es.end(), [](const E &a, const E &b) { return a.time < b.time; });
  ModeHud::Nav &n = hud.nav; n.res.clear(); n.resRows.clear();
  const char *ord[] = {"1st", "2nd", "3rd", "4th", "5th", "6th"};
  for (size_t k = 0; k < es.size(); k++) n.res.push_back({es[k].name, es[k].car, stopwatch(es[k].time), k == 0 ? std::string() : fmt("+%.2f", es[k].time - es[0].time), es[k].you});
  n.resTitle = rc.pos == 1 ? "RACE WON" : fmt("FINISHED %s", ord[std::min(5, rc.pos - 1)]); n.resSub = c.name + (c.laps > 0 ? fmt(" · %d laps", c.laps) : " · sprint") + " · " + DIFF_NAME[diff];
  if (c.laps > 0) n.resRows.push_back({"Best lap", stopwatch(rc.bestLap)});
  n.resRows.push_back({"Course best", stopwatch(float(get(c.key + "_time"))), nb ? 1 : 0});
  n.resRows.push_back({"Best finish", ord[std::min(5, int(get(c.key + "_pos", 1)) - 1)]});
  n.resFoot = "RETURN  race again        ESC  close";
  std::vector<ModeHud::Row> rows = {{"Finished", fmt("%s of %d", ord[std::min(5, rc.pos - 1)], rc.nAI + 1), rc.pos == 1 ? 1 : 0}, {"Time", stopwatch(t), nb ? 1 : 0}};
  for (auto &e : es) if (!e.you) rows.push_back({e.name + " (" + e.car + ")", fmt("%+.2f%s", e.time - t, e.est ? " est" : "")});
  rows.push_back({"Knocks", fmt("%d", rc.knocks)}); if (test) rows.push_back({"Returns", fmt("%d", gd.resets)});
  card(n.resTitle, n.resSub, rows, rc.pos == 1 ? 1 : 0);
  n.results = true; resultsUp = true; cardT = 40;
  if (nb) say("NEW COURSE BEST");
  leave();
}
void updateRace(float dt) {
  const Course &c = courses[size_t(idx)];
  if (counting(dt)) return;
  if (strayed(c.path, dt, 45)) { abandon("left the course"); return; }
  // checkpoints must be taken in order, on the road
  float lat; c.path.project(P.x, P.z, hint, &lat);
  rc.missed = false;
  while (rc.cp < int(rc.cps.size()) && hint >= rc.cps[size_t(rc.cp)]) {
    if (fabsf(lat) > 20) { rc.missed = true; hint = std::min(hint, rc.cps[size_t(rc.cp)] + 25); break; }
    rc.cp++; raceSplit(c);
  }
  rc.splitT -= dt; rc.hitT -= dt;
  if (P.impact > 2 && rc.hitT <= 0) { rc.knocks++; rc.hitT = 1; if (test && getenv("NS_RACELOG")) fprintf(stderr, "MODE knock %d at t=%.1f: %.0f m along, %.1f m left of centre (line %.1f, road %.1f wide), %.0f km/h, impact %.1f, at %.0f %.0f\n", rc.knocks, t, c.path.dist(hint), lat, c.path.lo[size_t(hint)], c.path.p[size_t(hint)].w, P.speed * 3.6f, P.impact, P.x, P.z); }
  if (c.laps > 0) {
    int lap = 1 + int(std::max(0.f, hint - rc.s0) / c.path.lapLen);
    if (lap > rc.lap && lap <= c.laps) { rc.lastLap = t - rc.lapStart; rc.bestLap = rc.bestLap > 0 ? std::min(rc.bestLap, rc.lastLap) : rc.lastLap; rc.lapStart = t; rc.lap = lap; say(lap == c.laps ? fmt("FINAL LAP  ·  %s", stopwatch(rc.lastLap).c_str()) : fmt("LAP %d  ·  %s", lap, stopwatch(rc.lastLap).c_str())); }
  }
  float dP = c.path.dist(hint);
  for (auto &R : rv) driveRival(R, c.path, rc.finish, dt, dP, lat);
  raceOrder(c);
  if (test && getenv("NS_RACELOG") && frame % 30 == 0) { fprintf(stderr, "RACE t=%5.1f P%d you %.0fm %.0fkm/h |", t, rc.pos, dP, P.speed * 3.6f); for (auto &R : rv) fprintf(stderr, " %s %+.0fm %.0fkm/h rb%+.3f", R.name.c_str(), R.dist - dP, R.v * 3.6f, R.rb); fprintf(stderr, "\n"); }
  if (hint >= rc.finish && rc.cp >= int(rc.cps.size())) raceFinish(c);
}

// ---------------- keys ----------------
bool key(int k, bool down, bool repeat) {
  if (k == 15) {   // R: held, it puts the car back on the course (and never throws it back to the grid mid-race)
    if (act >= 0 && gd.m && !gd.soft) { gd.rHeld = down; return true; }
    gd.rHeld = false; return false;
  }
  if (!down || repeat) return false;
  if (k == 36 && act < 0 && resultsUp && hud.card && lastRace >= 0) { hud.card = false; start(MK_RACE, lastRace); return true; }   // Return on the results: race again
  if (k == 3 && act < 0) { setDiff((diff + 1) % 3); note(std::string("Race difficulty  ·  ") + DIFF_NAME[diff]); return true; }      // F: difficulty
  return false;
}
void setDiff(int d) { diff = std::clamp(d, 0, 2); sv["difficulty"] = diff; store(); }

// ---------------- what the guide puts in the world (flat additive sprites, like the markers) ----------------
static void quad(FrameData &out, simd_float3 c, simd_float3 ax, simd_float3 ay, simd_float3 col, float kind) {
  static const float Q[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
  for (auto &q : Q) { simd_float3 p = c + ax * q[0] + ay * q[1]; out.particles.push_back({{p.x, p.y, p.z}, kind, {q[0] * 0.5f + 0.5f, q[1] * 0.5f + 0.5f}, {0, 0}, {col.x, col.y, col.z, 0}}); }
}
// a bar of light from a to b, as wide as hw, lying in the plane that holds wv
static void beam(FrameData &out, simd_float3 a, simd_float3 b, simd_float3 wv, float hw, simd_float3 col) { quad(out, (a + b) * 0.5f, (b - a) * 0.5f, simd_normalize(wv) * hw, col, 4); }
// a chevron in the upright plane across the road at c: h is "left" there; dir +1 points left
static void chevron(FrameData &out, simd_float3 c, simd_float3 h, float size, int dir, simd_float3 col) {
  const simd_float3 Y = simd_make_float3(0, 1, 0); float d = float(dir);
  simd_float3 tip = c + h * (d * size * 0.45f), top = c - h * (d * size * 0.35f) + Y * (size * 0.62f), bot = c - h * (d * size * 0.35f) - Y * (size * 0.62f);
  simd_float3 up1 = simd_normalize(top - tip), up2 = simd_normalize(bot - tip);
  beam(out, tip, top, simd_cross(up1, simd_cross(h, Y)), size * 0.13f, col);
  beam(out, tip, bot, simd_cross(up2, simd_cross(h, Y)), size * 0.13f, col);
}
void guideEffects(FrameData &out, simd_float3 right, simd_float3 up) const {
  if (!gd.m || act < 0) return;
  const MPath &m = *gd.m; const simd_float3 Y = simd_make_float3(0, 1, 0);
  const float n = float(m.p.size() - 1);
  auto frame = [&](float s, simd_float3 &c, simd_float3 &tan, simd_float3 &left, float &w) { s = clampf(s, 0, n); float x, z, tx, tz; m.at(s, x, z, tx, tz); c = simd_make_float3(x, S.height(x, z), z); tan = simd_make_float3(tx, 0, tz); left = simd_make_float3(tz, 0, -tx); w = m.p[size_t(s)].w; };
  float dH = m.dist(hint);
  // ---- gates: two pillars of light and a bar across, with a beacon above that shows over the rooftops ----
  auto gate = [&](float s, int kind) {
    simd_float3 c, tan, left; float w; frame(s, c, tan, left, w);
    float far = simd_distance(c, out.cam.pos); if (far > 900) return;
    float half = w / 2 + 1.0f, H0 = 7.5f, k = kind == 0 ? 0.45f : 1.f, pulse = kind == 1 ? 0.85f + 0.15f * sinf(now * 5) : 1.f;
    simd_float3 col = (kind == 2 ? GUIDE_FINISH : GUIDE_GATE) * (k * pulse);
    for (float sd : {-1.f, 1.f}) {
      simd_float3 foot = c + left * (sd * half);
      beam(out, foot, foot + Y * H0, right, 0.28f, col * 2.2f);
      beam(out, foot + Y * H0, foot + Y * (kind == 0 ? 22.f : 60.f), right, 0.5f + far * 0.004f, col * 0.42f);   // the beacon: it widens with distance so it never thins to nothing
      sprite(out, foot + Y * H0, right * 0.9f, up * 0.9f, simd_make_float4(col.x * 2, col.y * 2, col.z * 2, 0));
    }
    int segs = kind == 2 ? 10 : 1;
    for (int q = 0; q < segs; q++) {   // the finish is chequered: alternate blocks, two rows
      simd_float3 a = c + left * (half * (-1 + 2.f * q / segs)) + Y * H0, b = c + left * (half * (-1 + 2.f * (q + 1) / segs)) + Y * H0;
      if (kind == 2) { beam(out, a + Y * (q % 2 ? 0.35f : -0.35f), b + Y * (q % 2 ? 0.35f : -0.35f), Y, 0.35f, col * 2.4f); }
      else beam(out, a, b, Y, 0.30f, col * 2.0f);
    }
    beam(out, c - left * half + Y * 0.06f, c + left * half + Y * 0.06f, tan, 0.5f, col * 0.9f);   // and a line on the road
  };
  if (act == MK_RACE) { for (int j = rc.cp; j < std::min(int(rc.cps.size()), rc.cp + 2); j++) gate(rc.cps[size_t(j)], j + 1 == int(rc.cps.size()) ? 2 : j == rc.cp ? 1 : 0); }
  else if (!gd.soft) gate(gd.s1, 2);
  // ---- turns: chevron boards round the outside of the bend, and three big arrows in the air on the way in ----
  int shown = 0;
  for (auto &q : gd.turns) {
    if (q.sOut < hint - 4) continue;
    float dd = m.dist(q.sIn) - dH; if (dd > 330 || shown >= 2) break;
    shown++;
    float fade = smooth(330, 250, dd);
    int nb = std::clamp(int(fabsf(q.ang) / 0.3f) + 2, 3, 8);
    for (int j = 0; j < nb; j++) {
      float s = q.sIn + (q.sOut - q.sIn) * (float(j) + 0.5f) / float(nb);
      simd_float3 c, tan, left; float w; frame(s, c, tan, left, w);
      simd_float3 at = c - left * (float(q.dir) * (w / 2 + 2.0f)) + Y * 1.45f;
      float wave = 0.55f + 0.45f * powf(0.5f + 0.5f * sinf(now * 7.f - float(j) * 0.9f), 2.f);
      simd_float3 col = GUIDE_TURN * (2.6f * wave * fade);
      chevron(out, at, left, 1.9f, q.dir, col);
      chevron(out, at - left * (float(q.dir) * 0.85f), left, 1.9f, q.dir, col * 0.7f);
    }
    for (int j = 0; j < 3; j++) {
      float back = 14.f + 20.f * float(j), s = q.sIn; while (s > 1 && m.dist(q.sIn) - m.dist(s) < back) s -= 1;
      if (s < hint + 6) continue;
      simd_float3 c, tan, left; float w; frame(s, c, tan, left, w);
      float wave = 0.5f + 0.5f * powf(0.5f + 0.5f * sinf(now * 6.f + float(j) * 1.1f), 2.f);
      simd_float3 col = GUIDE_TURN * (2.2f * wave * fade), at = c + Y * 4.6f;
      for (int e = -1; e <= 1; e++) chevron(out, at + left * (float(q.dir) * (1.5f * float(e) + fmodf(now * 1.2f, 1.f) * 0.5f)), left, 2.6f, q.dir, col * (e == 0 ? 1.f : 0.6f));
    }
  }
  // ---- exits that are not the way: a row of flashing red lights across each, and a dim bar (nothing solid) ----
  for (auto &q : gd.shut) {
    float dx = q.x - P.x, dz = q.z - P.z, d2 = dx * dx + dz * dz; if (d2 > 190 * 190) continue;
    float fade = smooth(190, 150, sqrtf(d2));
    simd_float3 c = simd_make_float3(q.x, S.height(q.x, q.z), q.z), ax = simd_make_float3(q.ax, 0, q.az);
    int nl = std::max(3, int(q.half * 2 / 1.5f));
    beam(out, c - ax * q.half + Y * 1.0f, c + ax * q.half + Y * 1.0f, Y, 0.10f, GUIDE_SHUT * (0.9f * fade));
    beam(out, c - ax * q.half + Y * 0.45f, c + ax * q.half + Y * 0.45f, Y, 0.07f, GUIDE_SHUT * (0.5f * fade));
    for (int j = 0; j <= nl; j++) {
      bool lit = ((int(now * 4) + j) & 1) != 0;
      simd_float3 at = c + ax * (q.half * (-1 + 2.f * float(j) / float(nl))) + Y * 1.0f, col = GUIDE_SHUT * ((lit ? 5.f : 0.6f) * fade);
      sprite(out, at, right * 0.42f, up * 0.42f, simd_make_float4(col.x, col.y, col.z, 0));
    }
    simd_float3 mid = c + Y * 1.9f;   // a cross above the middle
    beam(out, mid - ax * 0.8f - Y * 0.7f, mid + ax * 0.8f + Y * 0.7f, simd_cross(simd_normalize(ax * 0.8f + Y * 0.7f), simd_cross(ax, Y)), 0.14f, GUIDE_SHUT * (2.2f * fade));
    beam(out, mid - ax * 0.8f + Y * 0.7f, mid + ax * 0.8f - Y * 0.7f, simd_cross(simd_normalize(ax * 0.8f - Y * 0.7f), simd_cross(ax, Y)), 0.14f, GUIDE_SHUT * (2.2f * fade));
  }
}
