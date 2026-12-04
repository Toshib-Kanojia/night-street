// What the activities (modes.cpp) may see and do in the world. Included inside World::Impl by sim.cpp.
// An activity's own cars are ordinary route-following cars (the same driver as the town's drifters and traffic, with a pace
// setting) that keep to a fixed list of roads, or stand parked. There is one physics car, the player's; the test pilot below
// drives it along a course with the same inputs a person has.
struct MH : ModeHost {
  Impl &W;
  std::vector<int> slot;   // which entries of W.cars the activities own
  bool holdOn = false, pilOn = false, pilPoint = false;
  MPath pil; float pilPace = 1, pilS = 0, pilT = 0, pilLat = 0, shiftS = 0, stuckN = 0, stuckT = 0, revT = 0, flickT = 0, flickCool = 0, flickDir = 0; int pilStyle = 0; V3 pilTgt = {0, 0, 0};
  explicit MH(Impl &w) : W(w) {}
  Car &pc() const { return W.cars[size_t(W.playerIdx)]; }
  MPlayer player() const override {
    MPlayer p; if (W.playerIdx < 0) return p;
    const Car &r = pc();
    p.x = r.pos.x; p.y = r.pos.y; p.z = r.pos.z; p.yaw = r.yawP; p.vx = r.pvx; p.vz = r.pvz; p.speed = hypotf(r.pvx, r.pvz); p.beta = r.beta; p.yawRate = r.yawRate;
    p.impact = W.pcs.impact; p.grounded = W.pcs.wheelsDown >= 2; p.car = W.carSel; p.L = r.model->L; p.W = r.model->W;
    return p;
  }
  int surface(float x, float z) const override { return W.surfAt(x, z); }
  static MCar info(const Car &c, int id, int sl) {
    MCar m; m.x = c.pos.x; m.y = c.pos.y; m.z = c.pos.z; m.yaw = c.yaw(); m.v = c.v; m.s = float(c.s); m.L = c.model->L; m.W = c.model->W; m.kind = c.scripted ? 2 : c.npc ? 1 : 0; m.slot = sl; m.id = id; m.model = c.model->type; m.hit = c.hit > 0;
    return m;
  }
  void cars(std::vector<MCar> &out) const override { for (size_t i = 0; i < W.cars.size(); i++) { const Car &c = W.cars[i]; if (c.player || c.hidden) continue; out.push_back(info(c, int(i), -1)); } }
  void place(float x, float z, float yaw) override {
    if (W.playerIdx < 0) return;
    W.spawn = v3(x, W.groundAt(x, z) + 0.05f, z); W.spawnYaw = yaw;
    W.resetPlayer(pc()); W.phys->setVelocity(0, 0, 0); W.camYaw = yaw; W.playJump = true; pilS = 0;
  }
  void hold(bool on) override { holdOn = on; }
  void pilot(const MPath *path, float pace, int style) override { pilOn = path && !path->empty(); pilPoint = false; if (pilOn) { pil = *path; pilPace = pace; pilStyle = style; pilS = pil.project(pc().pos.x, pc().pos.z, 0); } shiftS = stuckT = revT = flickT = pilT = 0; }
  void pilotTo(float x, float z) override { pilOn = pilPoint = true; pilTgt = v3(x, 0, z); }
  int slots() const override { return int(slot.size()); }
  void drive(int sl, const MPath &path, float s, float offset, int model, bool traffic, simd_float4 tint, float pace, float vmax) override {
    if (sl < 0 || sl >= int(slot.size()) || path.edges.empty()) return;
    Car n;
    n.scripted = 1; n.npc = traffic; n.tint = tint; n.stCool = 1e9f;
    n.model = traffic && !W.S.npcCars.empty() ? &W.S.npcCars[size_t(model) % std::min<size_t>(3, W.S.npcCars.size())] : &W.S.cars[size_t(model) % W.S.cars.size()];
    if (traffic) n.p = {vmax, 3.2f, 10.5f, 3.6f, 0};
    else { n.p = DRIVE[std::clamp(n.model->type, 0, 3)]; n.p.vmax = vmax > 0 ? vmax : n.p.vmax * pace; n.p.accel *= pace; n.p.aLat *= pace * pace; n.p.brake *= pace; }
    Route &rt = n.route;   // (as Route::start, but from either end of the first road, and then along the listed roads only)
    rt.S = &W.S; rt.appendEdge(path.edges[0], path.startNode);
    for (size_t i = 1; i + 1 < rt.p.size(); i++) { float tx = rt.p[i + 1].x - rt.p[i - 1].x, tz = rt.p[i + 1].z - rt.p[i - 1].z, l = hypotf(tx, tz); if (l > 1e-5f) { rt.p[i].tx = tx / l; rt.p[i].tz = tz / l; } else { rt.p[i].tx = rt.p[i - 1].tx; rt.p[i].tz = rt.p[i - 1].tz; } }
    if (rt.p.size() > 1) { rt.p[0].tx = rt.p[1].tx; rt.p[0].tz = rt.p[1].tz; }
    rt.forced.assign(path.edges.begin() + 1, path.edges.end());
    n.s = s; n.offset = offset; n.targetS = offset; n.aimed = true; n.bias = traffic ? 0 : offset * 0.3f; n.v = 0; n.lastV = 0;
    Frame f = rt.at(s);
    n.pos = f.pos + f.side * offset; n.heading = atan2f(f.tan.x, f.tan.z); n.bodyY = n.pos.y;
    W.cars[size_t(slot[size_t(sl)])] = n;
  }
  void park(int sl, float x, float z, float yaw, int model, simd_float4 tint, bool lights) override {
    if (sl < 0 || sl >= int(slot.size())) return;
    Car n;
    n.scripted = 2; n.tint = tint; n.stCool = 1e9f; n.model = &W.S.cars[size_t(model) % W.S.cars.size()]; n.p = DRIVE[0];
    n.pos = v3(x, W.groundAt(x, z), z); if (W.surfAt(x, z) != 1) n.pos.y = W.S.height(x, z) + 0.17f;
    n.heading = yaw; n.v = 0; n.lastV = 0; n.dark = !lights; n.bodyY = n.pos.y;
    W.cars[size_t(slot[size_t(sl)])] = n;
  }
  void cap(int sl, float v) override { if (sl >= 0 && sl < int(slot.size())) W.cars[size_t(slot[size_t(sl)])].capV = v < 0 ? 1e9f : v; }
  void remove(int sl) override { if (sl < 0 || sl >= int(slot.size())) return; Car &c = W.cars[size_t(slot[size_t(sl)])]; c.hidden = true; c.scripted = 2; c.v = 0; c.hasPrev = false; c.pos = v3(2e6f + 100.f * sl, 0, 2e6f); }
  bool car(int sl, MCar &out) const override { if (sl < 0 || sl >= int(slot.size())) return false; const Car &c = W.cars[size_t(slot[size_t(sl)])]; if (c.hidden) return false; out = info(c, slot[size_t(sl)], sl); return true; }
  void crowd(const std::vector<simd_float4> &who) override {
    W.peds.erase(std::remove_if(W.peds.begin(), W.peds.end(), [](const Ped &p) { return p.agent && p.speed == 0; }), W.peds.end());
    const uint32_t COATS[] = {0x1b1d22, 0x2a2f3a, 0x5a1a1a, 0x1f3a5a, 0xd8d4cc, 0x2f4a2f, 0x8a8f98, 0x3a6ea5, 0xf2f2ee, 0x5b4a8a};
    for (auto &q : who) {
      Ped p; int k = int(q.w);
      p.agent = true; p.speed = 0; p.p = v3(q.x, 0, q.y); p.tgt = p.p + v3(sinf(q.z), 0, cosf(q.z)) * 3.f; p.heading = q.z; p.edge = 0;
      Col c = hex(COATS[size_t(k) % 10]); p.tint = simd_make_float4(c.r, c.g, c.b, 1); p.legTint = simd_make_float4(0.02f, 0.02f, 0.03f, 1); p.umbTint = simd_make_float4(0.8f, 0.85f, 0.9f, 1);
      p.look = k % 4; p.body = k % 3; p.h = 0.96f + 0.03f * float(k % 4); p.cyc = float(k % 7) / 7.f; p.umb = k % 3 == 0; p.fan = true;
      if (!W.S.standers.empty() && k % 4 != 3) p.stander = k % int(W.S.standers.size());
      W.peds.push_back(p);
    }
  }
  float rain() const override { return W.rain; }
  float hour() const override { return W.wx.env.hour; }
  bool train(float &x, float &z0, float &z1) const override { if (!W.train.active) return false; x = RAIL_X + W.train.dir * TRACK_OFF; z0 = W.train.z - TRAIN_LEN / 2; z1 = W.train.z + TRAIN_LEN / 2; return true; }
  void banner(const char *text) override { W.say(text); }

  // ---- race: a racing rival takes its orders a frame at a time ----
  void rival(int sl, float cap, float accel, float brake, float line) override {
    if (sl < 0 || sl >= int(slot.size())) return;
    Car &c = W.cars[size_t(slot[size_t(sl)])];
    if (c.hidden || c.scripted != 1) return;
    // the speed limit is the activity's (worked out from its racing line), so the car's own cornering limit is set out of the
    // way, and with it the slide a drifter would put on: a rival races on grip
    c.capV = cap; c.p.vmax = 120; c.p.accel = accel; c.p.brake = brake; c.p.aLat = 60; c.p.driftMax = 0;
    // updateCar adds its own line through a bend ("outside on entry, inside at the apex") to the bias; that is taken back out
    // here, so `line` is where the car really aims (keep in step with updateCar in sim.cpp)
    Frame f = c.route.at(c.s);
    float maxOff = std::max(0.f, f.w / 2 - 1.1f), own = clampf(c.kS * 22.f - c.kAhead * 14.f, -1, 1) * maxOff * 0.55f * c.calmS;
    c.bias = line - own;
  }

  // ---- race: everyday traffic while a course is in use ----
  std::vector<int8_t> crsDir;                 // by road: 0 not on the course, +1 the course runs a to b, -1 b to a
  const MPath *crs = nullptr; float tfDensity = 1, tfT = 0, tfPolice = 0; int tfOn = -1;   // tfOn: -1 no course in use
  std::vector<Car> bench; std::vector<int> benchIdx;   // the town's drifters, off the road for the duration
  void traffic(const MPath *course, float density, int onCourse) override {
    if (!course || course->edges.empty()) { tfOn = -1; tfDensity = 1; crs = nullptr; crsDir.clear(); return; }   // (the drifters come back when nobody is looking: house())
    crs = course; crsDir.assign(W.S.edges.size(), 0);
    int from = course->startNode;
    for (int ei : course->edges) { const NetEdge &e = W.S.edges[size_t(ei)]; bool fwd = e.a == from; crsDir[size_t(ei)] = fwd ? 1 : -1; from = fwd ? e.b : e.a; }
    tfDensity = density; tfOn = onCourse; tfT = 0;
    for (size_t i = 0; i < W.cars.size(); i++) {
      Car &c = W.cars[i];
      if (c.player || c.npc || c.scripted || c.police || c.hidden || std::find(benchIdx.begin(), benchIdx.end(), int(i)) != benchIdx.end()) continue;
      bench.push_back(c); benchIdx.push_back(int(i));
      c.hidden = true; c.pos = v3(2e6f + 100.f * float(i), 0, -2e6f); c.v = 0; c.hasPrev = false;
    }
    // thin the traffic to the new density, the farthest vehicles first
    std::vector<std::pair<float, int>> on;
    for (int ci : W.tfCars) { const Car &c = W.cars[size_t(ci)]; if (!c.hidden) on.push_back({simd_distance(c.pos, pc().pos), ci}); }
    std::sort(on.rbegin(), on.rend());
    int keep = int(float(W.tfCars.size()) * density);
    for (size_t k = 0; k < on.size() && int(on.size() - k) > keep; k++) W.trafficHide(W.cars[size_t(on[k].second)]);
  }
  bool onCourse(float x, float z, float margin) const {
    if (!crs) return false;
    for (size_t i = 0; i < crs->p.size(); i += 4) { const MPath::P &q = crs->p[i]; float dx = q.x - x, dz = q.z - z, lim = q.w / 2 + margin + 2; if (dx * dx + dz * dz < lim * lim) return true; }
    return false;
  }
  void sweep(const MPath &m, float s0, float s1) override {
    int a = std::max(0, int(s0)), b = std::min(int(m.p.size()) - 1, int(s1)), n = 0;
    for (int ci : W.tfCars) {
      Car &c = W.cars[size_t(ci)]; if (c.hidden) continue;
      for (int i = a; i <= b; i += 3) { const MPath::P &q = m.p[size_t(i)]; float lim = q.w / 2 + 5 + c.model->L / 2; if ((q.x - c.pos.x) * (q.x - c.pos.x) + (q.z - c.pos.z) * (q.z - c.pos.z) < lim * lim) { W.trafficHide(c); n++; break; } }
    }
    if (getenv("NS_MODEDEBUG")) fprintf(stderr, "MODE traffic: %d vehicles taken off the first %d m of the course\n", n, b - a);
  }
  // (traffic_sim.inc asks these two before it puts a vehicle on the road)
  int trafficRoom(int active) const { return tfOn < 0 ? 100000 : std::max(0, int(float(W.tfCars.size()) * tfDensity) - active); }
  bool spawnOK(const Car &r, int edge, bool rev, float x, float z) const {
    if (tfOn < 0 || crsDir.empty()) return true;
    if (!crsDir[size_t(edge)]) return !onCourse(x, z, 70);                       // nothing starts on a side road close enough to pull out across the course
    if (tfOn == 0) return false;                                                 // a circuit: the course is closed to traffic
    if (r.model->L > 5.6f || r.model->W > 1.95f) return false;                     // no bus or truck on the course
    if ((rev ? -1 : 1) != crsDir[size_t(edge)] && tfT < 30) return false;        // nothing head-on in the first half minute
    for (auto &o : W.cars) if (!o.hidden && o.npc && hypotf(o.pos.x - x, o.pos.z - z) < 80) return false;   // light and well spaced
    return true;
  }
  int trafficOn() const { int n = 0; for (int ci : W.tfCars) n += W.cars[size_t(ci)].hidden ? 0 : 1; return n; }
  void house(float dt) {   // once a frame
    tfT += dt;
    if (tfOn == 0 && (tfPolice -= dt) <= 0) {   // a circuit: whatever turns onto the course from a side road is taken off again where nobody sees it go
      tfPolice = 0.5f;
      V3 f = v3(sinf(pc().yawP), 0, cosf(pc().yawP));
      for (int ci : W.tfCars) { Car &c = W.cars[size_t(ci)]; if (c.hidden) continue; V3 d = c.pos - pc().pos; float l = simd_length(d); if ((l > 150 || (simd_dot(d, f) < 0 && l > 40)) && onCourse(c.pos.x, c.pos.z, 0)) W.trafficHide(c); }
    }
    if (tfOn < 0 && !bench.empty()) {   // the race is over: each drifter is back the moment its place is out of sight
      for (size_t k = bench.size(); k-- > 0;) {
        if (simd_distance(bench[k].pos, pc().pos) < 220) continue;
        Car &c = W.cars[size_t(benchIdx[k])]; c = bench[k]; c.hasPrev = false;
        bench.erase(bench.begin() + long(k)); benchIdx.erase(benchIdx.begin() + long(k));
      }
    }
  }

  int wedged = 0;
  // the test pilot: follows a course (or heads for a point) with the player's own controls, at a pace
  void steer(Car &r, PlayerInput &I, float dt) {
    { static const bool perf = getenv("NS_PERFLOG") != nullptr; static float pt = 0; if (perf && (pt += dt) >= 0.5f) { pt = 0; fprintf(stderr, "PERF t %.1f v %.2f\n", W.time, hypotf(r.pvx, r.pvz)); } }   // tests: the car's speed twice a second (with NS_SCRIPT=launch on NS_SKIDPAD: its acceleration curve)
    house(dt);
    if (holdOn) { I.throttle = 0; I.brake = 0; I.steer = 0; I.handbrake = true; pilT = 0; return; }
    if (!pilOn) return;
    float sp = hypotf(r.pvx, r.pvz), vWant = 0, turn = 0;
    V3 tgt, side = v3(0, 0, 0);
    bool race = !pilPoint && pilStyle == 3 && pil.lk.size() == pil.p.size();
    if (race) {
      // The stand-in for a person racing. It knows the course's racing line and plans its speed from that line's curvature,
      // like the rivals do, but it has to make the real car do it: pedals and wheel only. Skill 0..1 sets how much of the
      // car it dares use: a novice corners at half the grip and brakes early, an expert is close to what the tyres have.
      const RacePerf &Q = racePerf(W.carSel);
      const float sk = clampf(pilPace, 0, 1), grip = Q.aLat * (0.50f + 0.40f * sk), brake = Q.brake * (0.40f + 0.42f * sk), n = float(pil.p.size() - 1);
      pilS = pil.project(r.pos.x, r.pos.z, pilS); pilT += dt;
      vWant = 95;
      for (float d = 0; d < sp * sp / (2 * brake) + 40; d += 2) {
        float s = pilS + d; if (s >= n) break;
        float k = fabsf(pil.lk[size_t(s)]); if (k > 1e-4f) vWant = std::min(vWant, sqrtf(grip / k + 2 * brake * std::max(0.f, d - 3 - sp * (0.34f - 0.2f * sk))));   // (the less sure driver is on the brakes earlier)
      }
      float look = 7.f + sp * 0.6f, sa = std::min(n, pilS + look), x, z, tx, tz;
      pil.at(sa, x, z, tx, tz); side = v3(tz, 0, -tx);
      float lo = pil.lo[size_t(sa)], lim = pil.lh[size_t(sa)] + 0.2f;
      // other cars: go round on the side with more road, or sit behind until there is room
      V3 f = v3(sinf(r.yawP), 0, cosf(r.yawP));
      float want = lo, near = 1e9f;
      for (auto &o : W.cars) {
        if (o.player || o.hidden) continue;
        V3 rel = o.pos - r.pos; float al = simd_dot(rel, f), dist = simd_length(rel);
        if (al < 1 || dist > 150) continue;
        bool same = sinf(o.heading) * f.x + cosf(o.heading) * f.z > 0;
        float closing = sp - (same ? o.v : -o.v), reach = 10 + std::max(0.f, closing) * (1.3f + 0.5f * (1 - sk));
        if (al > reach || al > near) continue;
        float os = pil.project(o.pos.x, o.pos.z, pilS + al), ox, oz, otx, otz; pil.at(os, ox, oz, otx, otz);
        float oLat = (o.pos.x - ox) * otz - (o.pos.z - oz) * otx, hw = (o.model->W + r.model->W) / 2 + 0.9f, olim = pil.lh[size_t(os)] + 0.4f;
        if (fabsf(oLat) > olim + 2.5f || fabsf(oLat - pil.lo[size_t(os)] - shiftS) > hw + 1.2f) continue;   // not on the road, or not in our way
        near = al;
        float L = oLat + hw, R = oLat - hw; bool okL = L <= olim, okR = R >= -olim;
        if (okL && okR) want = fabsf(L - (lo + shiftS)) < fabsf(R - (lo + shiftS)) ? L : R; else if (okL) want = L; else if (okR) want = R;
        else want = lo;
        if ((!okL && !okR) || (fabsf(oLat - (pil.lo[size_t(pilS)] + pilLat)) < hw - 0.3f && al < 6 + closing * 0.9f)) vWant = std::min(vWant, std::max(0.f, (same ? o.v : 0.f) + (al - 7) * 0.8f));   // still in its tracks: do not run into it
      }
      shiftS += (clampf(want - lo, -2 * lim, 2 * lim) - shiftS) * (1 - expf(-dt * (near < 1e8f ? 3.5f : 1.2f)));
      float off = clampf(lo + shiftS, -lim - 0.2f, lim + 0.2f);
      tgt = v3(x + side.x * off, 0, z + side.z * off);
      { float cx, cz, ctx, ctz; pil.at(pilS, cx, cz, ctx, ctz); pilLat = (r.pos.x - cx) * ctz - (r.pos.z - cz) * ctx - pil.lo[size_t(pilS)];   // how far off its line the car is: well off it, the driver gathers it up before pressing on
        if (fabsf(pilLat - shiftS) > 3.5f) vWant = std::min(vWant, std::max(9.f, sp - 2)); }
      if (pilT < 0.22f + 0.5f * (1 - sk)) vWant = 0;   // reaction to the lights
      if (W.train.active) for (float d = 4; d < sp * sp / (2 * brake) + 30; d += 3) {   // a train on the level crossing ahead: stop short of the barriers
        size_t i = size_t(std::min(n, pilS + d)), j = size_t(std::min(n, pilS + d + 3));
        if ((pil.p[i].x - RAIL_X) * (pil.p[j].x - RAIL_X) <= 0 && W.S.hillAt(pil.p[i].x, pil.p[i].z) < 0.5f && fabsf(W.train.z - pil.p[i].z) < TRAIN_LEN / 2 + 160) { vWant = std::min(vWant, sqrtf(2 * brake * std::max(0.f, d - 14))); break; }
      }
      turn = pil.lk[size_t(sa)];
    } else if (pilPoint) { tgt = pilTgt; float dd = hypotf(tgt.x - r.pos.x, tgt.z - r.pos.z); vWant = dd < 3.5f ? 0 : std::min(9.f, dd * 0.5f); }
    else {
      pilS = pil.project(r.pos.x, r.pos.z, pilS);
      float n = float(pil.p.size() - 1), x, z, tx, tz;
      float kn = 0; for (float d = 0; d < 14; d += 2) kn = std::max(kn, fabsf(pil.p[size_t(std::min(n, pilS + d))].k));
      pil.at(std::min(n, pilS + (kn > 0.05f ? 3.5f + sp * 0.2f : 6 + sp * 0.5f)), x, z, tx, tz);   // a tight bend is followed closely, not cut
      tgt = v3(x, 0, z); side = v3(tz, 0, -tx);
      float aLat = (pilStyle == 1 ? 10.f : pilStyle == 2 ? 1.8f : 7.f) * pilPace * pilPace, brake = pilStyle == 2 ? 1.6f : 5.5f;   // style 2: a careful driver with something fragile on the seat
      vWant = (pilStyle == 2 ? 15.f : 50.f) * pilPace;
      for (float d = 0; d < sp * sp / (2 * brake) + 30; d += 2) {
        float s = pilS + d; if (s >= n) { vWant = std::min(vWant, sqrtf(2 * brake * std::max(0.f, d - 1.5f))); break; }   // the course ends: stop there
        float k = fabsf(pil.p[size_t(s)].k); if (k > 1e-4f) vWant = std::min(vWant, sqrtf(aLat / k + 2 * brake * d));
      }
      turn = pil.p[size_t(std::min(n, pilS + 4 + sp * 0.8f))].k;
    }
    // room for whatever is ahead: move over, and do not run into the back of it
    V3 f = v3(sinf(r.yawP), 0, cosf(r.yawP)), left = v3(f.z, 0, -f.x);
    float shift = 0, near = 1e9f;
    if (!race) for (auto &o : W.cars) {
      if (o.player || o.hidden) continue;
      V3 rel = o.pos - r.pos; float al = simd_dot(rel, f), lat = simd_dot(rel, left);
      if (al > 1 && al < 12 + sp * 1.3f && fabsf(lat) < 2.6f && al < near) { near = al; shift = lat >= 0 ? -3.0f : 3.0f; if (al < 9 + sp * 0.4f && fabsf(lat) < 1.6f) vWant = std::min(vWant, o.v + 2); }
    }
    if (!race) shiftS += (shift - shiftS) * (1 - expf(-dt * 2.5f));
    static const float lane = getenv("NS_PILOTLANE") ? float(atof(getenv("NS_PILOTLANE"))) : 0;   // tests: metres left of the centre line (traffic keeps about 3.7 m left)
    if (!race) tgt += side * (shiftS + lane);
    V3 to = tgt - r.pos;
    float err = atan2f(sinf(atan2f(to.x, to.z) - r.yawP), cosf(atan2f(to.x, to.z) - r.yawP));
    I.steer = clampf(-err * 2.2f, -1, 1);
    float dv = vWant - sp;
    I.throttle = clampf(dv * 0.5f, 0, 1); I.brake = dv < -1.5f && sp > 2 ? clampf(-dv * 0.3f, 0, 1) : 0; I.handbrake = vWant < 0.2f && sp < 2;
    if (race) {
      // the wheel: the curve that reaches the aim point (pure pursuit) needs a sideways acceleration; at speed full input
      // asks the tyres for all they have, so the input is that acceleration as a share of the car's grip. Slowly, the wheel
      // simply points where it is put.
      // (the tyres answer a small input with much more than its share, a = aMax * (1 - (1 - x)^2.8) as measured, so the
      //  input is found by turning that round; and the car's own turning is fed back, which steadies the loop)
      float dist = std::max(4.f, simd_length(to)), kappa = 2 * sinf(err) / dist, wsp = smooth01(4.f, 14.f, sp);
      float yawWant = sp * kappa, acc = sp * (yawWant + 0.7f * (yawWant - r.yawRate)), share = clampf(fabsf(acc) / (racePerf(W.carSel).aLat * 1.02f), 0, 1);
      float fast = (acc >= 0 ? 1.f : -1.f) * (1 - powf(1 - share, 1 / 2.8f)), slow = atanf(kappa * 2.7f) / 0.5f;
      I.steer = clampf(-(slow + (fast - slow) * wsp), -1, 1);
      I.throttle = clampf(dv * 0.8f + 0.15f, 0, 1); I.brake = dv < -0.7f && sp > 2 ? clampf(-dv * 0.45f, 0.1f, 1) : 0;
      if (I.brake > 0) I.throttle = 0;
      if (fabsf(r.beta) > 0.22f && sp > 8) I.throttle = std::min(I.throttle, 0.25f);   // sliding: off the power until it grips
      I.handbrake = false;
      if (getenv("NS_PILOTDBG")) { static int fc = 0; static const int every = atoi(getenv("NS_PILOTDBG")) > 1 ? atoi(getenv("NS_PILOTDBG")) : 30; if (++fc % every == 0) fprintf(stderr, "RPILOT s %.0f sp %.1f vWant %.1f thr %.2f brk %.2f steer %.2f lat %.1f shift %.1f k %.4f err %.3f yawRate %.2f beta %.2f\n", pilS, sp, vWant, I.throttle, I.brake, I.steer, pilLat, shiftS, turn, err, r.yawRate, r.beta); }
    }
    if (getenv("NS_PILOTDBG")) { static int fc = 0; if (++fc % 30 == 0) fprintf(stderr, "PILOT sp %.1f vWant %.1f thr %.2f brk %.2f hb %d steer %.2f point %d\n", sp, vWant, I.throttle, I.brake, int(I.handbrake), I.steer, int(pilPoint)); }
    if (pilPoint && vWant < 0.2f) { static const int how = getenv("NS_PILOTSTOP") ? atoi(getenv("NS_PILOTSTOP")) : 2; I.steer = 0; I.throttle = 0; I.brake = how == 1 ? 1.f : 0.f; I.handbrake = how == 2; }   // tests: 0 lift off, 1 brake pedal, 2 handbrake
    if (pilStyle == 2) { I.throttle = clampf(dv * 0.12f, 0, 0.3f); I.brake = dv < -0.6f && sp > 1.5f ? clampf(-dv * 0.08f, 0.04f, 0.3f) : 0; }
    if (pilStyle == 1) {   // throw it in on the handbrake before each bend, then hold the slide on the throttle
      flickCool -= dt;
      if (fabsf(turn) > 0.02f && sp > 10 && flickCool <= 0 && fabsf(r.beta) < 0.2f) { flickT = 0.4f; flickCool = 2.4f; flickDir = turn > 0 ? -1.f : 1.f; }
      if (flickT > 0) { flickT -= dt; I.handbrake = true; I.steer = flickDir; I.throttle = 0.3f; I.brake = 0; }
      else if (fabsf(r.beta) > 0.12f && sp > 5 && flickCool > 0.4f) { I.throttle = fabsf(r.beta) < 0.7f && sp < vWant + 5 ? 1.f : 0.3f; I.brake = 0; I.steer = clampf(I.steer + flickDir * 0.3f, -1, 1); }
    }
    // stuck against something: back off and try again
    stuckT = sp < 0.8f && vWant > 2 ? stuckT + dt : 0;
    stuckN = std::max(0.f, stuckN - dt / 12.f);
    if (stuckT > 1.2f) { revT = 2.6f; stuckT = 0; stuckN += 1; }
    if (stuckN > 3 && !pilPoint) {   // wedged for good: a marshal puts the car back on the road (and says so)
      float x, z, tx, tz; pil.at(pilS + 4, x, z, tx, tz); float ks = pilS; place(x, z, atan2f(tx, tz)); pilS = ks; stuckN = 0; revT = 0;
      fprintf(stderr, "MODE pilot: wedged, put back on the course at %.0f %.0f\n", x, z); wedged++;
    }
    if (revT > 0) { revT -= dt; I.throttle = 0; I.brake = revT > 0.5f ? 1.f : 0.f; I.steer = err > 0 ? 1.f : -1.f; I.handbrake = false; flickT = 0; flickCool = 3; }   // backs away, swinging the nose towards the course
  }
};
std::unique_ptr<MH> mh; std::unique_ptr<Modes> modes;
void modesInit() {   // (before the player's car is added, so that these cars get their collision bodies along with everyone else)
  mh = std::make_unique<MH>(*this);
  for (int i = 0; i < 16; i++) { Car c; c.model = &S.cars[size_t(i) % S.cars.size()]; c.p = DRIVE[0]; c.scripted = 2; c.hidden = true; c.stCool = 1e9f; c.pos = v3(2e6f + 100.f * i, 0, 2e6f); mh->slot.push_back(int(cars.size())); cars.push_back(c); }
  modes = std::make_unique<Modes>(*mh, S);
}
