// Everyday traffic, the moving side. This file is included inside World::Impl (sim.cpp), so it sees the cars, the routes and the
// scene; the vehicle table itself is in traffic.h / traffic.cpp.
//
// The town is far too big to fill, so traffic lives in a bubble round the camera: every vehicle of the table has a slot in `cars`
// (its type never changes, so its collision box never does either); a vehicle that falls far behind is taken off the road and put
// back on a road near the camera, out of sight, if that road is one its type belongs on. What you meet therefore depends on where
// you are: taxis round the station and the bars, trucks at the port, kei cars and scooters in the lanes, buses on avenues only.
//
// Test hooks (environment):
//   NS_TRAFFIC=1.5        scale the number of vehicles
//   NS_TLIST=20           at that time (s), print where up to three vehicles of each type are
//   NS_TFOLLOW=bus_blue[,dist,height,angle]   the camera stays with the first vehicle of that type (or kind number)
//   NS_TCAM=x,y,z,tx,ty,tz                    a fixed camera (set inside the simulation, so the traffic bubble follows it)
//   NS_TSHOW=x,z[,yaw]    one parked example of every model, side by side, starting there
//   NS_STATS              every 20 s: vehicles on the road, how many are standing, how many had to be taken off a jam

struct TfEdge { int e; float x, z, half; };
std::vector<TfEdge> tfEdges;
std::vector<int> tfCars, tfNear;      // slots in `cars`; edges near the camera
V3 tfCam = {0, 0, 0}, tfFwd = {0, 0, 1}, tfLast = {0, 0, 0};
bool tfHaveCam = false, tfWarm = false;
float tfTick = 0, tfStat = 0, tfStuckTime = 0, tfActiveTime = 0;
int tfRecycled = 0, tfFollow = -2, tfMaxStuck = 0;
std::vector<simd_float4x4> tfParkM;
std::vector<std::vector<InstanceData>> tfBody[2], tfWheel;

bool trafficSpawn() {
  const auto &types = trafficTypes();
  if (types.empty()) return false;
  for (size_t ei = 0; ei < S.edges.size(); ei++) {
    const NetEdge &e = S.edges[ei];
    if (e.pts.size() < 44) continue;
    const RoadSample &m = e.pts[e.pts.size() / 2];
    tfEdges.push_back({int(ei), m.x, m.z, float(e.pts.size()) / 2});
  }
  if (tfEdges.empty()) return false;
  static const float scale = getenv("NS_TRAFFIC") ? float(atof(getenv("NS_TRAFFIC"))) : 1.f;
  uint32_t seed = 1;
  for (size_t ti = 0; ti < types.size(); ti++) {
    const TrafficType &t = types[ti];
    int n = std::max(1, int(roundf(float(t.count) * scale)));
    for (int k = 0; k < n; k++) {
      Car c;
      c.model = &S.npcCars[size_t(t.model)];
      c.npc = true; c.tk = int(ti);
      c.p = {t.vmax * rndr(0.86f, 1.06f), t.accel, t.brake, t.aLat, 0};
      c.tint = trafficColour(int(ti), seed++ * 97u + uint32_t(rnd() * 65536.f));
      c.lane = rnd() < 0.5f ? 1.f : -1.f;
      c.blinkP = rnd();
      c.sign = t.kind == TK_TAXI && rnd() < 0.6f;   // for hire
      c.hidden = true; c.pos = v3(1e6f, 0, 1e6f); c.v = 0;
      tfCars.push_back(int(cars.size()));
      cars.push_back(c);
    }
  }
  return true;
}

// where a traffic car wants to be across the road (to the left of the centre line)
float trafficLane(Car &r, const Frame &f) {
  if (r.tk < 0) return (f.w + 1) * 0.25f;
  if (r.skirtT > 0) return r.skirt;                      // pulling out round something standing in the road
  if (f.cls == 255) return r.laneT;                      // through a junction: hold the line
  const TrafficType &t = trafficTypes()[size_t(r.tk)];
  float x = (f.w + 1) * 0.25f;
  if (f.cls == 0) x = r.model->W > 1.9f ? 3.7f : t.bike ? 5.2f : r.lane > 0 ? 4.9f : 1.65f;   // an avenue has two lanes each way
  else if (t.bike) x += 0.7f;
  return r.laneT = x;
}

// Something that is not traffic (the player's car, a racer, the patrol car) is standing in the lane. Traffic waits a moment, then
// pulls out round it on whichever side has room, at walking pace, and goes back to its lane afterwards.
void trafficBlocked(Car &r, const Car &o, float &vt) {
  if (r.tk < 0 || (o.npc && !o.crash) || o.v > 0.6f || r.stall < 2.5f) return;   // (o.crash: a wreck, whoever it was)
  Frame f = r.route.at(r.s);
  float across = fabsf(sinf(o.yaw()) * f.side.x + cosf(o.yaw()) * f.side.z);   // 0 = standing along the road, 1 = across it
  float half = o.model->W / 2 * (1 - across) + o.model->L / 2 * across, need = half + r.model->W / 2 + 0.9f;
  float at = simd_dot(o.pos - f.pos, f.side), lim = f.w / 2 + 0.3f - r.model->W / 2;
  if (at - need > -lim) r.skirt = at - need; else if (at + need < lim) r.skirt = at + need; else return;   // (no way round: it waits)
  r.skirtT = 6;
  vt = std::max(vt, 1.2f);
}

void trafficStart(Route &rt, int ei, bool rev) {
  rt = Route();
  rt.S = &S;
  const NetEdge &e = S.edges[size_t(ei)];
  rt.appendEdge(ei, rev ? e.b : e.a);
  for (size_t i = 1; i + 1 < rt.p.size(); i++) {
    float tx = rt.p[i + 1].x - rt.p[i - 1].x, tz = rt.p[i + 1].z - rt.p[i - 1].z, l = hypotf(tx, tz);
    if (l > 1e-5f) { rt.p[i].tx = tx / l; rt.p[i].tz = tz / l; } else { rt.p[i].tx = rt.p[i - 1].tx; rt.p[i].tz = rt.p[i - 1].tz; }
  }
  rt.p[0].tx = rt.p[1].tx; rt.p[0].tz = rt.p[1].tz;
  rt.base = 0;
}

void trafficHide(Car &r) { r.hidden = true; r.pos = v3(1e6f, 0, 1e6f); r.v = 0; r.stall = 0; r.hasPrev = false; }

bool trafficPlace(Car &r, bool warm) {
  if (tfNear.empty()) return false;
  const TrafficType &t = trafficTypes()[size_t(r.tk)];
  for (int tries = 0; tries < 5; tries++) {
    const TfEdge &te = tfEdges[size_t(tfNear[size_t(rnd() * float(tfNear.size())) % tfNear.size()])];
    const NetEdge &e = S.edges[size_t(te.e)];
    int n = int(e.pts.size()), i = 14 + int(rnd() * float(n - 28));
    const RoadSample &q = e.pts[size_t(i)];
    float dx = q.x - tfCam.x, dz = q.z - tfCam.z, dist = hypotf(dx, dz);
    if (dist > 250 || dist < (warm ? 40.f : 85.f)) continue;
    if (!warm && (dx * tfFwd.x + dz * tfFwd.z) / dist > 0.35f && dist < 190) continue;   // never pops up in front of the camera
    // each vehicle has its own fixed threshold, so a district keeps a steady share of every type (a taxi that does not belong
    // in the suburbs never turns up there, however long it waits)
    if (fabsf(q.x - RAIL_X) < 16 || fmodf(r.blinkP * 7.31f, 1.f) >= trafficZoneWeight(r.tk, q.x, q.z, e.cls)) continue;
    bool clear = true; int near = 0;
    for (auto &o : cars) {
      if (o.hidden || &o == &r) continue;
      float dd = hypotf(o.pos.x - q.x, o.pos.z - q.z);
      if (dd < 15 + (o.model->L + r.model->L) / 2) clear = false;
      if (dd < 70) near++;
    }
    if (!clear || near > 7) continue;
    bool rev = rnd() < 0.5f;
    if (mh && !mh->spawnOK(r, te.e, rev, q.x, q.z)) continue;   // race: a course in use takes little or no traffic (modes_host.inc)
    Car c;
    c.model = r.model; c.p = r.p; c.npc = true; c.tk = r.tk; c.tint = r.tint; c.lane = rnd() < 0.5f ? 1.f : -1.f; c.blinkP = r.blinkP; c.sign = r.sign; c.rt = 0;
    trafficStart(c.route, te.e, rev);
    TrafficKind k = t.kind;
    float cw[3] = {1, 1, 0.35f};
    if (k == TK_BUS) { cw[1] = 0.03f; cw[2] = 0.f; } else if (k == TK_TRUCK) { cw[1] = 0.7f; cw[2] = 0.02f; } else if (k == TK_KEI || k == TK_SCOOTER || k == TK_KEITRUCK || k == TK_KEIVAN) { cw[0] = 0.8f; cw[2] = 1.2f; } else if (k == TK_TAXI) cw[2] = 0.5f;
    for (int j = 0; j < 3; j++) c.route.clsW[j] = cw[j];
    c.s = double(rev ? n - 1 - i : i);
    Frame f0 = c.route.at(c.s);
    c.offset = c.targetS = std::min(std::max(0.f, f0.w / 2 - 1.1f), trafficLane(c, f0)); c.aimed = true;
    c.pos = f0.pos + f0.side * c.offset; c.heading = atan2f(f0.tan.x, f0.tan.z);
    c.v = c.lastV = std::min(c.p.vmax, 8.f); c.kS = c.kAhead = c.kLook = c.kFar = f0.k; c.bodyY = c.pos.y;
    r = c;
    return true;
  }
  return false;
}

// four times a second: who has fallen out of the bubble, who can come back, who is near enough to be ray traced
void trafficTick(float dt) {
  if (tfCars.empty()) return;
  if (!tfHaveCam) { const Car &lead = cars[size_t(play && playerIdx >= 0 ? playerIdx : 0)]; tfCam = lead.pos; tfFwd = lead.fwd(); }
  if (simd_distance(tfCam, tfLast) > 120) tfWarm = false;   // the camera has cut to another part of town: fill the streets there at once
  tfLast = tfCam;
  tfTick -= dt;
  int active = 0, stuck = 0;
  for (int ci : tfCars) { const Car &r = cars[size_t(ci)]; if (r.hidden) continue; active++; if (r.stall > 12 && !(r.why & 9)) stuck++; }
  tfActiveTime += active * dt; tfStuckTime += stuck * dt; tfMaxStuck = std::max(tfMaxStuck, stuck);
  static const bool stats = getenv("NS_STATS") != nullptr;
  if (stats && (tfStat -= dt) <= 0) {
    tfStat = 20;
    int kinds[TK_KINDS] = {0};
    for (int ci : tfCars) if (!cars[size_t(ci)].hidden) kinds[trafficTypes()[size_t(cars[size_t(ci)].tk)].kind]++;
    fprintf(stderr, "TRAFFIC t=%.0f on the road %d of %zu, standing over 12 s: %d (worst %d), taken off a jam so far: %d, zone %d |", time, active, tfCars.size(), stuck, tfMaxStuck, tfRecycled, trafficZone(tfCam.x, tfCam.z));
    for (int k = 0; k < TK_KINDS; k++) fprintf(stderr, " %s %d", trafficKindName(k), kinds[k]);
    fprintf(stderr, "\n");
  }
  static const float listAt = getenv("NS_TLIST") ? float(atof(getenv("NS_TLIST"))) : -1;
  static bool listed = false;
  if (listAt >= 0 && time >= listAt && !listed) {
    listed = true;
    std::vector<int> seen(trafficTypes().size(), 0);
    for (int ci : tfCars) { const Car &r = cars[size_t(ci)]; if (r.hidden || seen[size_t(r.tk)]++ >= 3) continue; fprintf(stderr, "TLIST %s car %d at %.1f %.1f %.1f heading %.2f v %.1f\n", trafficTypes()[size_t(r.tk)].name, ci, r.pos.x, r.pos.y, r.pos.z, r.heading, r.v); }
  }
  if (tfTick > 0 && tfWarm) return;
  tfTick = 0.25f;
  tfNear.clear();
  for (size_t i = 0; i < tfEdges.size(); i++) if (hypotf(tfEdges[i].x - tfCam.x, tfEdges[i].z - tfCam.z) < 250 + tfEdges[i].half) tfNear.push_back(int(i));
  struct D { float d; int ci; };
  std::vector<D> order;
  for (int ci : tfCars) {
    Car &r = cars[size_t(ci)];
    if (r.hidden) continue;
    float dx = r.pos.x - tfCam.x, dz = r.pos.z - tfCam.z, d = hypotf(dx, dz);
    bool unseen = d > 170 || (dx * tfFwd.x + dz * tfFwd.z < 0 && d > 60);
    // out of the bubble; or stuck for half a minute where nobody can see (the last resort after the patience rules of updateCar)
    if (d > 290) { trafficHide(r); continue; }
    if (r.stall > 30 && unseen && !(r.why & 9)) { trafficHide(r); tfRecycled++; continue; }
    if (unseen && ci != tfFollow && trafficTypes()[size_t(r.tk)].kind == TK_BUS && r.route.at(r.s).cls != 0 && r.route.at(r.s).cls != 255) { trafficHide(r); continue; }   // a bus that had no avenue to turn into
    order.push_back({d, ci});
  }
  std::sort(order.begin(), order.end(), [](const D &a, const D &b) { return a.d < b.d; });
  for (size_t i = 0; i < order.size(); i++) cars[size_t(order[i].ci)].rt = i < 14 ? 2 : i < 36 ? 1 : 0;
  int placed = 0, budget = tfWarm ? 3 : 100000;
  if (mh) budget = std::min(budget, mh->trafficRoom(active));   // race: fewer vehicles while a course is in use (modes_host.inc)
  size_t start = size_t(rnd() * float(tfCars.size()));
  for (size_t k = 0; k < tfCars.size() && placed < budget; k++) {
    Car &r = cars[size_t(tfCars[(start + k) % tfCars.size()])];
    if (r.hidden && trafficPlace(r, !tfWarm)) placed++;
  }
  tfWarm = true;
}

// after updateCar: lamps, and the lean of a two-wheeler
void trafficCar(Car &r, float dt) {
  if (r.tk < 0) return;
  const TrafficType &t = trafficTypes()[size_t(r.tk)];
  if (r.lastAcc < -1.2f || r.v < 0.3f) r.brakeT = 0.3f; else r.brakeT -= dt;
  r.skirtT -= dt;
  Frame a = r.route.at(r.s + 2), b = r.route.at(r.s + 30);
  float dh = atan2f(b.tan.x * a.tan.z - b.tan.z * a.tan.x, b.tan.x * a.tan.x + b.tan.z * a.tan.z);
  if (fabsf(dh) > 0.5f) r.ind = dh > 0 ? 1.f : -1.f; else if (fabsf(dh) < 0.15f && fabsf(r.kS) < 0.02f) r.ind = 0;
  if (r.skirtT > 0 && r.ind == 0 && fabsf(r.skirt - r.offset) > 0.4f) r.ind = r.skirt > r.offset ? 1.f : -1.f;   // (signals as it pulls out; the flag is cleared again above)
  bool blink = fmodf(time * 1.4f + r.blinkP, 1.f) < 0.5f;
  int flags = TL_ON | (r.brakeT > 0 ? TL_BRAKE : 0) | (r.ind > 0 && blink ? TL_LEFT : 0) | (r.ind < 0 && blink ? TL_RIGHT : 0) | (r.sign ? TL_SIGN : 0);
  r.tint.w = float(flags);
  if (t.bike) {
    r.leanS += (clampf(r.kS * r.v * r.v / 9.8f, -0.5f, 0.5f) - r.leanS) * (1 - expf(-dt * 4));
    r.roll = r.leanS; r.squat = 0;
  }
}

// is a traffic car in the picture? 0 no (behind the camera or too far to see), 1 only its body (too far for wheels to matter), 2 all of it
int trafficShow(const Car &r, const Camera &cam) const {
  if (r.tk < 0) return 2;
  V3 d = r.pos - cam.pos, f = cam.target - cam.pos;
  float dist = simd_length(d), fl = simd_length(f);
  if (dist > 300) return 0;
  if (dist > 22 + r.model->L && fl > 1e-4f && simd_dot(d, f) / (dist * fl) < 0.2f) return 0;
  return dist > 150 ? 1 : 2;
}

// the cars standing still: drawn in batches by model; the nearest are ray traced
bool trafficDrawParked(FrameData &out) {
  if (trafficTypes().empty()) return false;
  const auto &P = trafficParked(S);
  if (tfParkM.size() != P.size()) {
    tfParkM.clear();
    for (auto &p : P) tfParkM.push_back(translate(v3(p.x, p.y, p.z)) * rotYm(p.yaw));
  }
  size_t nm = S.npcCars.size();
  for (auto &v : tfBody) { v.resize(nm); for (auto &q : v) q.clear(); }
  tfWheel.resize(nm);
  for (auto &q : tfWheel) q.clear();
  V3 cam = out.cam.pos, fwd = simd_normalize(out.cam.target - out.cam.pos);
  bool blink = fmodf(time * 1.4f, 1.f) < 0.5f;
  int rtLeft = 26;
  for (size_t i = 0; i < P.size(); i++) {
    const TrafficParked &p = P[i];
    float dx = p.x - cam.x, dz = p.z - cam.z, d2 = dx * dx + dz * dz;
    if (d2 > 290 * 290 || (d2 > 30 * 30 && dx * fwd.x + dz * fwd.z < -8)) continue;
    simd_float4 tint = p.tint;
    if (p.hazard) tint.w = float(TL_ON | (blink ? TL_LEFT | TL_RIGHT : 0));
    const simd_float4x4 &m = tfParkM[i];
    bool rt = d2 < 60 * 60 && rtLeft > 0;
    if (rt) rtLeft--;
    tfBody[rt ? 1 : 0][size_t(p.model)].push_back({m, m, tint});
    { static const char *people = getenv("NS_TSHOW") ? getenv("NS_TSHOWPEOPLE") : nullptr; if (people && p.hazard) occupants::vehicleAt(p.model, uint32_t(i) * 131u + uint32_t(atoi(people)), m); }   // (test line-ups: the seats filled)
    const CarModel &M = S.npcCars[size_t(p.model)];
    if (M.wheel.count && d2 < 170 * 170) for (float z : {M.zF, M.zR}) for (float sx : {-1.f, 1.f}) {
      simd_float4x4 w = m * translate(v3(sx * M.track, M.wheelR, z)) * rotYm((z > 0 ? (i % 3 == 0 ? 0.25f : 0.f) : 0.f) + (M.mirrorWheel && sx < 0 ? PI : 0.f));
      tfWheel[size_t(p.model)].push_back({w, w, simd_make_float4(1, 1, 1, 1)});
    }
  }
  for (size_t m = 0; m < nm; m++) {
    for (int rt = 0; rt < 2; rt++) if (!tfBody[rt][m].empty()) {
      uint32_t first = uint32_t(out.inst.size());
      out.inst.insert(out.inst.end(), tfBody[rt][m].begin(), tfBody[rt][m].end());
      out.draws.push_back({S.npcCars[m].body, first, uint32_t(tfBody[rt][m].size()), rt == 1});
    }
    if (!tfWheel[m].empty()) {
      uint32_t first = uint32_t(out.inst.size());
      out.inst.insert(out.inst.end(), tfWheel[m].begin(), tfWheel[m].end());
      out.draws.push_back({S.npcCars[m].wheel, first, uint32_t(tfWheel[m].size()), false});
    }
  }
  static const bool stats = getenv("NS_STATS") != nullptr;
  static float next = 10;
  if (stats && time >= next) {   // what traffic costs to draw this frame: every draw of a traffic model, moving or parked
    next = time + 20;
    size_t draws = 0, tris = 0, rtInst = 0, parkedNow = 0, moving = 0;
    for (auto &d : out.draws) for (size_t m = 4; m < nm; m++) if (d.range.first == S.npcCars[m].body.first || (S.npcCars[m].wheel.count && d.range.first == S.npcCars[m].wheel.first)) { draws++; tris += size_t(d.range.count / 3) * d.instanceCount; if (d.rt) rtInst += d.instanceCount; }
    for (size_t m = 0; m < nm; m++) parkedNow += tfBody[0][m].size() + tfBody[1][m].size();
    for (int ci : tfCars) if (!cars[size_t(ci)].hidden) moving++;
    fprintf(stderr, "TDRAW t=%.0f traffic draws %zu, triangles %zuk, ray-traced instances %zu (moving %zu, parked in range %zu of %zu)\n", time, draws, tris / 1000, rtInst, moving, parkedNow, P.size());
  }
  return true;
}

// test cameras; and remember where the camera is for the next tick
void trafficCamera(FrameData &out) {
  static const char *follow = getenv("NS_TFOLLOW"), *fixed = getenv("NS_TCAM");
  if (follow && !tfCars.empty()) {
    static char name[64]; static float dist = 7.5f, hgt = 2.0f, ang = 155;
    static bool parsed = false;
    if (!parsed) { parsed = true; name[0] = 0; sscanf(follow, "%63[^,],%f,%f,%f", name, &dist, &hgt, &ang); }
    if (!strcmp(name, "player") && playerIdx >= 0) tfFollow = playerIdx;   // NS_TFOLLOW=player,...: the same camera on the player's own car
    else if (tfFollow < 0 || cars[size_t(tfFollow)].hidden) {
      tfFollow = -1;
      int want = trafficType(name), kind = want < 0 && name[0] >= '0' && name[0] <= '9' ? atoi(name) : -1;
      float best = 1e9f;
      for (int ci : tfCars) {
        const Car &r = cars[size_t(ci)];
        if (r.hidden || (want >= 0 ? r.tk != want : trafficTypes()[size_t(r.tk)].kind != kind)) continue;
        float d = simd_distance(r.pos, tfCam);
        if (d < best) { best = d; tfFollow = ci; }
      }
      if (tfFollow < 0) for (int ci : tfCars) {   // none on the road: put one there
        Car &r = cars[size_t(ci)];
        if (!(want >= 0 ? r.tk == want : trafficTypes()[size_t(r.tk)].kind == kind) || !r.hidden) continue;
        for (int k = 0; k < 200 && r.hidden; k++) trafficPlace(r, true);
        if (!r.hidden) { tfFollow = ci; break; }
      }
      out.cut = true;
    }
    if (tfFollow >= 0) {
      const Car &r = cars[size_t(tfFollow)];
      static const bool stats = getenv("NS_STATS") != nullptr;
      static float next = 0;
      if (stats && time >= next) { next = time + 0.5f; fprintf(stderr, "TFOLLOW t=%.1f car %d lamps %d v %.1f at %.0f %.0f lean %.2f\n", time, tfFollow, int(r.tint.w), r.v, r.pos.x, r.pos.z, r.roll); }
      float a = r.yaw() + ang * PI / 180;
      out.cam.pos = r.pos + v3(sinf(a) * dist, hgt, cosf(a) * dist);
      out.cam.target = r.pos + v3(0, std::min(1.4f, r.model->L * 0.16f + 0.3f), 0);
      out.cam.fovY = 50; out.cam.roll = 0; out.cam.focus = dist; out.cam.blur = 0;
    }
  }
  if (fixed) {
    static float c[6]; static bool ok = sscanf(fixed, "%f,%f,%f,%f,%f,%f", &c[0], &c[1], &c[2], &c[3], &c[4], &c[5]) == 6;
    if (ok) { out.cam.pos = v3(c[0], c[1], c[2]); out.cam.target = v3(c[3], c[4], c[5]); out.cam.fovY = 55; out.cam.roll = 0; out.cam.blur = 0; out.cut = !tfHaveCam; }
  }
  tfCam = out.cam.pos;
  V3 f = out.cam.target - out.cam.pos; f.y = 0;
  float l = simd_length(f);
  if (l > 1e-4f) tfFwd = f / l;
  tfHaveCam = true;
}
