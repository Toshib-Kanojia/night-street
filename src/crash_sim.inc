// Crashes, the moving side. This file is included inside World::Impl (sim.cpp), like traffic_sim.inc.
//
// Street furniture (crash.h, Scene::breakables, and the street lamps): every piece has a fixed body in the physics; when the
//   player's car (or a vehicle it has shoved) meets one fast enough the piece comes loose and is thrown, and from then on it is
//   drawn where its body is. Pieces lie where they fell for a while and are stood up again once nobody is looking.
// Vehicles: every other vehicle has a body with its real weight. The traffic AI drives it until it is struck; then the physics
//   has it (Car::crash) until it has come to rest, after which it either drives on (if it is still the right way up, on its road
//   and roughly along it), or stays where it is with its hazard lamps going until it is out of sight and can be recycled.
//   Parked cars are bodies asleep at the kerb.
// People: someone the car reaches before they are out of the way is knocked down: a body for the trunk in the physics, limbs
//   that hang and swing from it (crowd.cpp), people nearby turning to look and backing off.
//
// Caps: at most CR_AWAKE loose pieces of furniture simulated at once (older ones are put to sleep where they lie), CR_WRECKS
// traffic vehicles out of the AI's hands (the oldest is frozen where it stands), CR_RAGS people down.
//
// Test hooks (environment):
//   NS_CRASH=<thing>[,angle deg[,offset m]]   with NS_SKIDPAD=1 and NS_PUSH=<m/s>: the thing is stood on the test slab in the
//       car's path and the meeting is measured (CRASHTEST lines). Things: pipe piperun bollard sign signal vending bike fence
//       shelter pole bigsign hilllamp lamp | parked kei saloon_head saloon_rear saloon_side saloon_cross bus bus_head truck scooter | ped pedrow
//   NS_CRASHAT=x,z,yawDeg     begin the drive there (with NS_PUSH: at that speed)
//   NS_STATS                  every 5 s: bodies awake, loose pieces, wrecks, people down, cost of the physics step
//   NS_INVENTORY              at start: what can be hit, by kind
//   NS_NOBREAK                build the town with nothing breakable (as before)

static constexpr int CR_AWAKE = 40, CR_WRECKS = 12, CR_RAGS = 6;

struct CrItem {
  int kind = 0, body = -1, tile = -1, lamp = -1;
  MeshRange range;
  simd_float4x4 restInv = matrix_identity_float4x4, stand = matrix_identity_float4x4, xf = matrix_identity_float4x4, prev = matrix_identity_float4x4;
  V3 c = {0, 0, 0};
  bool loose = false, awake = false, extra = false, fresh = false;
  float t = 0, rad = 0.3f, hh = 0.3f, ride = 0; bool pass = false;   // rad: its reach sideways
};
std::vector<CrItem> crItems;          // the town's own pieces in the order of Scene::breakables, then the street lamps, then test pieces
std::vector<int> crLooseList, crTileLoose, crExtra;
std::vector<Prop> crLamps;
std::unordered_map<int64_t, char> crOwn;   // half-metre cells that hold a breakable piece (Scene::posts entries there are not also made solid)
bool crBuilt = false;
int crBroken = 0, crPedHits = 0, crVehHits = 0, crFled = 0;
float crStatT = 0;

struct CrCar { int veh = -1; float t = 0, rest = 0, lastYaw = 0; simd_float4x4 xf = matrix_identity_float4x4; bool awake = false, frozen = false; const CarModel *model = nullptr; };
std::vector<CrCar> crCar;             // one per slot of `cars`
struct CrPark { int veh = -1; bool moved = false, awake = false; float rest = 0; simd_float4x4 home = matrix_identity_float4x4; V3 pos = {0, 0, 0}; float yaw = 0; };
std::vector<CrPark> crPark;           // one per Scene::parking entry
std::vector<simd_float4> crHot;       // where the loose vehicles are (x, z, speed): traffic near them must have weight
std::vector<Car> crGhost;             // parked cars knocked into the road, as the traffic AI sees them
struct CrShock { V3 p; float t; };
std::vector<CrShock> crShock;         // somebody has just been knocked down here: people nearby look, and step back
int crRags = 0;

static int64_t crKey(float x, float z) { return (int64_t(floorf(x * 2)) << 32) ^ uint32_t(int32_t(floorf(z * 2))); }
bool crashOwns(float x, float z) const { if (crOwn.empty()) return false; for (float ox : {-0.25f, 0.25f}) for (float oz : {-0.25f, 0.25f}) if (crOwn.count(crKey(x + ox, z + oz))) return true; return false; }
float crGround(float x, float y, float z) const { return y > 300 ? 400.f : groundAt(x, z); }   // (the test slab in the sky)

struct CrSpec { float mass, hy; bool bike; };
CrSpec crSpec(const CarModel *m) const {
  int k = m->kind;
  const TownMeshes &TM = townMeshes();
  if (town.busModel(m)) k = TK_BUS;
  else if (TM.scooter >= 0 && size_t(TM.scooter) < S.npcCars.size() && m == &S.npcCars[size_t(TM.scooter)]) k = TK_SCOOTER;
  switch (k) {
    case TK_KEI: return {850, 0.72f, false};
    case TK_KEITRUCK: return {800, 0.8f, false};
    case TK_KEIVAN: return {950, 0.85f, false};
    case TK_HATCH: return {1100, 0.68f, false};
    case TK_SALOON: return {1400, 0.66f, false};
    case TK_ESTATE: return {1500, 0.68f, false};
    case TK_MINIVAN: return {1850, 0.85f, false};
    case TK_TAXI: return {1450, 0.68f, false};
    case TK_VAN: return {2000, 0.95f, false};
    case TK_TRUCK: return {5500, 1.3f, false};
    case TK_BUS: return {12000, 1.45f, false};
    case TK_SCOOTER: return {170, 0.62f, true};    // with its rider
    case TK_MOTO: return {280, 0.64f, true};
    default: return {1400, 0.62f, false};
  }
}
int crAddVehicle(const CarModel *m) { CrSpec sp = crSpec(m); return phys->addVehicle(sp.bike ? 0.27f : m->W * 0.5f, sp.hy, m->L * 0.47f, sp.mass, std::max(0.4f, (m->zF - m->zR) * 0.5f), sp.bike); }

int crAddItem(int kind, V3 c, float yaw, float hx, float hy, float hz, MeshRange range, bool own) {
  const BrkInfo &info = brkInfo(kind);
  // a piece drawn sunk into the pavement stands on it as far as the physics goes (or it would be spat out of the ground when it comes loose)
  float gy = crGround(c.x, c.y, c.z), bottom = c.y - hy;
  if (bottom < gy + 0.02f && hy > 0.2f) { float top = c.y + hy; bottom = gy + 0.02f; c.y = (top + bottom) / 2; hy = std::max(0.05f, (top - bottom) / 2); }
  float mass = info.mass;
  if (kind == BK_FENCE || kind == BK_PIPE) mass *= clampf(std::max(hx, hz) / 1.2f, 0.5f, 2.5f);
  CrItem it;
  it.kind = kind; it.c = c; it.range = range; it.rad = std::max(hx, hz); it.hh = hy;
  it.body = phys->addBreakable(hx, hy, hz, c.x, c.y, c.z, yaw, mass, info.breakSpeed, info.give);
  it.restInv = simd_inverse(translate(c) * rotYm(yaw));
  if (own) for (float ox = -hx; ox <= hx + 0.01f; ox += 0.5f) for (float oz = -hz; oz <= hz + 0.01f; oz += 0.5f) crOwn[crKey(c.x + ox * cosf(yaw) + oz * sinf(yaw), c.z - ox * sinf(yaw) + oz * cosf(yaw))] = 1;
  crItems.push_back(it);
  return int(crItems.size()) - 1;
}
// (before the solid world is built: which Scene::posts are breakable pieces now)
void crashClaim() {
  crOwn.clear();
  for (auto &b : S.breakables) for (float ox = -b.hx; ox <= b.hx + 0.01f; ox += 0.5f) for (float oz = -b.hz; oz <= b.hz + 0.01f; oz += 0.5f) crOwn[crKey(b.x + ox * cosf(b.yaw) + oz * sinf(b.yaw), b.z - ox * sinf(b.yaw) + oz * cosf(b.yaw))] = 1;
}
// (after the solid world is built) a body for every piece of furniture, every street lamp and every parked car
void crashBuild() {
  crItems.clear(); crLooseList.clear(); crExtra.clear(); crCar.clear(); crPark.clear(); crHot.clear(); crShock.clear(); crGhost.clear();
  crItems.reserve(S.breakables.size() + lamps.size() + 64);
  for (size_t i = 0; i < S.breakables.size(); i++) { const Scene::Breakable &b = S.breakables[i]; crAddItem(b.kind, v3(b.x, b.y, b.z), b.yaw, b.hx, b.hy, b.hz, b.range, false); }
  crTileLoose.assign(S.brkTiles.size(), 0);
  for (size_t t = 0; t < S.brkTiles.size(); t++) for (uint32_t k = 0; k < S.brkTiles[t].count; k++) crItems[S.brkTiles[t].first + k].tile = int(t);
  // the street lamps: the simulation drew them already (one mesh, many places); here they become pieces like the rest
  if (crLamps.empty()) { crLamps = lamps; lamps.clear(); }
  for (size_t i = 0; i < crLamps.size(); i++) {
    Prop &q = crLamps[i];
    q.loose = false;
    int id = crAddItem(BK_LAMP, q.p + v3(0, 3.2f, 0), q.yaw, 0.09f, 3.2f, 0.09f, S.props[q.type], false);
    CrItem &it = crItems[size_t(id)];
    it.lamp = int(i); it.extra = true; it.stand = translate(q.p) * rotYm(q.yaw); it.restInv = translate(v3(0, -3.2f, 0));
    crExtra.push_back(id);
  }
  if (!trafficTypes().empty()) {
    const auto &P = trafficParked(S);
    crPark.resize(P.size());
    for (size_t i = 0; i < P.size(); i++) {
      const CarModel &pm = S.npcCars[size_t(P[i].model)];
      float gy = S.height(P[i].x, P[i].z);
      crPark[i].veh = crAddVehicle(&pm);
      crPark[i].pos = v3(P[i].x, gy, P[i].z); crPark[i].yaw = P[i].yaw;
      crPark[i].home = translate(v3(P[i].x, P[i].y, P[i].z)) * rotYm(P[i].yaw);
      phys->vehiclePark(crPark[i].veh, P[i].x, gy, P[i].z, P[i].yaw);
    }
  }
  crBuilt = true;
  if (const char *bl = getenv("NS_BRKLIST")) {   // tests: where some pieces of a kind stand, and the road beside each
    int want = atoi(bl), n = 0;
    for (size_t i = 0; i < S.breakables.size() && n < 14; i += 7) { const Scene::Breakable &b = S.breakables[i]; if (b.kind != want) continue; float bd = 1e9f, tx = 0, tz = 1, rx = 0, rz = 0; for (auto &e : S.edges) for (auto &q : e.pts) { float d = hypotf(q.x - b.x, q.z - b.z); if (d < bd) { bd = d; tx = q.tx; tz = q.tz; rx = q.x; rz = q.z; } } fprintf(stderr, "BRK %s at %.1f %.1f %.1f yaw %.2f half %.2f %.2f %.2f road %.1f %.1f tangent %.2f %.2f dist %.1f\n", brkInfo(b.kind).name, b.x, b.y, b.z, b.yaw, b.hx, b.hy, b.hz, rx, rz, tx, tz, bd); n++; }
    if (want == BK_LAMP) for (size_t i = 0; i < crLamps.size() && i < 40; i += 4) fprintf(stderr, "BRK lamp at %.1f %.1f yaw %.2f\n", crLamps[i].p.x, crLamps[i].p.z, crLamps[i].yaw);
    if (want == 98) { fprintf(stderr, "BRK scramble at %.1f %.1f radius %.1f\n", scramble.x, scramble.z, scrambleR); if (S.scrambleNode >= 0) for (int ei : S.nodes[size_t(S.scrambleNode)].edges) { const NetEdge &e = S.edges[size_t(ei)]; const RoadSample &q = e.pts[e.a == S.scrambleNode ? std::min(e.pts.size() - 1, size_t(60)) : e.pts.size() - 1 - std::min(e.pts.size() - 1, size_t(60))]; fprintf(stderr, "BRK scramble approach from %.1f %.1f (road %d, %zu samples)\n", q.x, q.z, ei, e.pts.size()); } }
    if (want == 99) { const auto &P = trafficParked(S); for (size_t i = 0; i < P.size() && i < 400; i += 23) fprintf(stderr, "BRK parked %s at %.1f %.1f yaw %.2f\n", trafficKindName(S.npcCars[size_t(P[i].model)].kind), P[i].x, P[i].z, P[i].yaw); }
  }
  if (getenv("NS_DEBUG") || getenv("NS_INVENTORY")) {
    int n[BK_KINDS] = {0};
    for (auto &it : crItems) n[it.kind]++;
    fprintf(stderr, "crash: %zu breakable bodies (", crItems.size());
    for (int k = 0; k < BK_KINDS; k++) if (n[k]) fprintf(stderr, "%s %d, ", brkInfo(k).name, n[k]);
    fprintf(stderr, "), %zu parked vehicles as sleeping bodies, %zu vehicle slots\n", crPark.size(), cars.size());
  }
}

// ------------------------------------------------------------------ before the cars move: give every vehicle near the player its weight
void crashPre(float dt) {
  if (!play || !phys || !crBuilt || playerIdx < 0) return;
  const Car &pl = cars[size_t(playerIdx)];
  float pv = hypotf(pl.pvx, pl.pvz);
  if (crCar.size() < cars.size()) crCar.resize(cars.size());
  for (size_t i = 0; i < cars.size(); i++) {
    Car &r = cars[i];
    if (r.player) continue;
    CrCar &c = crCar[i];
    if (c.veh < 0 || c.model != r.model) {   // a new slot (or a slot given another kind of vehicle): its body
      if (c.veh >= 0) phys->vehicleRelease(c.veh);
      c = CrCar(); c.veh = crAddVehicle(r.model); c.model = r.model; c.lastYaw = r.yaw();
      if (r.crash == 2) { phys->vehiclePark(c.veh, r.pos.x, r.pos.y, r.pos.z, r.yaw()); r.crash = 1; c.rest = -1e6f; }   // (tests: stood there as a parked car)
    }
    if (r.crash && r.hidden) { r.crash = 0; }
    if (!r.crash && phys->vehicleFree(c.veh)) { phys->vehicleRelease(c.veh); c.t = c.rest = 0; c.frozen = false; }   // the traffic has taken the slot back
    if (r.crash) continue;
    if (r.hidden || !std::isfinite(r.pos.x) || !std::isfinite(r.pos.z) || !std::isfinite(r.heading)) { phys->vehiclePose(c.veh, 0, -200 - 4.f * float(i), 0, 0, 0, 0, 0, dt, false); continue; }
    float yaw = r.yaw(), wy = clampf(atan2f(sinf(yaw - c.lastYaw), cosf(yaw - c.lastYaw)) / std::max(dt, 1e-3f), -3, 3);
    c.lastYaw = yaw;
    V3 dir = r.dir(), vel = dir * r.v;
    float d = hypotf(r.pos.x - pl.pos.x, r.pos.z - pl.pos.z);
    bool armed = fabsf(r.pos.y - pl.pos.y) < 6 && d < 9 + 0.5f * (pv + fabsf(r.v)) + r.model->L * 0.5f;
    if (!armed) for (auto &h : crHot) if (hypotf(r.pos.x - h.x, r.pos.z - h.y) < 8 + 0.5f * (h.z + fabsf(r.v)) + r.model->L * 0.5f) { armed = true; break; }
    // (the cars before the player's in the list have not moved yet this frame: this is where they will be when the physics steps)
    phys->vehiclePose(c.veh, r.pos.x + vel.x * dt, r.pos.y, r.pos.z + vel.z * dt, yaw, vel.x, vel.z, wy, dt, armed);
  }
}

void crSparks(V3 at, V3 carry, int n, float spread = 5) {
  for (int k = 0; k < n; k++)
    parts.push_back({at + v3(rndr(-0.25f, 0.25f), rndr(-0.15f, 0.15f), rndr(-0.25f, 0.25f)), carry + v3(rndr(-spread, spread), rndr(0.5f, spread + 0.5f), rndr(-spread, spread)), 0, rndr(0.25f, 0.7f), 0.02f, 0, 5, simd_make_float4(4.5f, rndr(1.4f, 2.6f), 0.4f, 0)});
}
void crDebris(V3 at, V3 carry, int n, simd_float4 col) {
  for (int k = 0; k < n; k++)
    parts.push_back({at + v3(rndr(-0.3f, 0.3f), rndr(0, 0.5f), rndr(-0.3f, 0.3f)), carry + v3(rndr(-3, 3), rndr(1, 5), rndr(-3, 3)), 0, rndr(0.5f, 1.1f), 0.03f, 0, 5, col});
}
bool crUnseen(V3 p, float farD = 150, float behindD = 55) const {
  float dx = p.x - tfCam.x, dz = p.z - tfCam.z, d = hypotf(dx, dz);
  return d > farD || (dx * tfFwd.x + dz * tfFwd.z < 0 && d > behindD);
}
// back onto a road somewhere else (a racer that has been punted off and is out of sight)
void crRespawn(Car &r) {
  int ei = 0;
  for (int tries = 0; tries < 60; tries++) { ei = int(rnd() * float(S.edges.size())) % int(S.edges.size()); if (S.edges[size_t(ei)].cls != 2 && S.edges[size_t(ei)].pts.size() > 40) break; }
  Car fresh;
  fresh.model = r.model; fresh.p = r.p; fresh.npc = r.npc; fresh.police = r.police; fresh.tint = r.tint; fresh.bias = r.bias; fresh.v = 6; fresh.tk = r.tk; fresh.lane = r.lane; fresh.sign = r.sign;
  for (int k = 0; k < 3; k++) fresh.route.clsW[k] = r.route.clsW[k];
  r = fresh;
  r.route.start(&S, ei, 0);
  r.s = 8;
  Frame f0 = r.route.at(8); r.pos = f0.pos + f0.side * r.offset; r.heading = atan2f(f0.tan.x, f0.tan.z);
}
// can this vehicle simply drive on from where it has stopped?
bool crResume(Car &r, const simd_float4x4 &xf) {
  if (r.scripted) return xf.columns[1].y > 0.92f;                  // an activity's car goes back to whatever the activity wants of it
  if (xf.columns[1].y < 0.92f || r.route.p.empty()) return false;    // on its side, or leaning on something
  V3 pos = v3(xf.columns[3].x, xf.columns[3].y, xf.columns[3].z);
  float yaw = atan2f(xf.columns[2].x, xf.columns[2].z);
  double bs = r.s; float bd = 1e9f;
  for (double s = std::max(1.0, r.s - 10); s < r.s + 26; s += 0.5) { Frame f = r.route.at(s); float d = hypotf(f.pos.x - pos.x, f.pos.z - pos.z); if (d < bd) { bd = d; bs = s; } }
  Frame f = r.route.at(bs);
  float lat = simd_dot(pos - f.pos, f.side), th = atan2f(f.tan.x, f.tan.z), dy = atan2f(sinf(yaw - th), cosf(yaw - th));
  if (fabsf(lat) > f.w / 2 - r.model->W * 0.5f + 0.2f || fabsf(dy) > 0.6f || fabsf(pos.y - f.pos.y) > 0.6f) return false;
  r.s = bs; r.offset = r.targetS = lat; r.prevOffset = lat; r.aimed = true; r.latDisp = 0; r.slide = 0; r.latV = 0;
  r.heading = th; r.beta = dy; r.betaV = 0; r.v = r.lastV = 0; r.stall = 0; r.go = 0; r.hasPrev = false; r.bodyY = pos.y; r.pos = pos;
  r.kS = r.kAhead = r.kLook = r.kFar = f.k;
  return true;
}

// ------------------------------------------------------------------ after the physics step
void crashPost(float dt) {
  if (!play || !phys || !crBuilt || playerIdx < 0) return;
  Car &pl = cars[size_t(playerIdx)];
  V3 pvel = v3(pl.pvx, 0, pl.pvz);
  static const bool stats = getenv("NS_STATS") != nullptr;
  // ---- what happened in this step
  for (const Physics::Event &e : phys->takeEvents()) {
    V3 at = v3(e.p[0], e.p[1], e.p[2]), ev = v3(e.v[0], 0, e.v[2]);
    if (e.kind == 0) {   // a piece of furniture has come loose
      if (e.id < 0 || e.id >= int(crItems.size())) continue;
      CrItem &it = crItems[size_t(e.id)];
      if (it.loose) continue;
      it.loose = true; it.fresh = true; it.t = 0; it.awake = true;
      crLooseList.push_back(e.id);
      if (it.tile >= 0) crTileLoose[size_t(it.tile)]++;
      const BrkInfo &info = brkInfo(it.kind);
      crBroken++; smashes++; score += float(info.score);
      bool metal = it.kind != BK_BIKE && it.kind != BK_VENDING;
      crSparks(at, ev * 0.4f, it.kind == BK_LAMP || it.kind == BK_HILLLAMP || it.kind == BK_SIGNAL || it.kind == BK_POLE ? 26 : metal ? 10 : 6, 4);
      crDebris(at, ev * 0.45f, it.kind == BK_VENDING || it.kind == BK_SHELTER ? 14 : 5, it.kind == BK_PIPE ? simd_make_float4(0.8f, 0.8f, 0.78f, 0) : simd_make_float4(0.45f, 0.46f, 0.48f, 0));
      shake = std::max(shake, info.mass > 100 ? 0.4f : 0.15f);
      if (it.lamp >= 0) { crLamps[size_t(it.lamp)].loose = true; fallen.push_back(crLamps[size_t(it.lamp)].p); }
      if (bannerT < 1.0f) say(it.kind == BK_LAMP || it.kind == BK_HILLLAMP ? "LAMP DOWN" : it.kind == BK_VENDING ? "VENDING MACHINE" : it.kind == BK_SIGNAL ? "SIGNAL DOWN" : it.kind == BK_POLE ? "POLE DOWN" : "SMASH");
      if (stats) fprintf(stderr, "BREAK t=%.2f %s at %.1f %.1f by %.1f m/s\n", time, info.name, at.x, at.z, e.power);
    } else if (e.kind == 1 || e.kind == 2) {   // a vehicle was struck (1) or rubbed (2)
      if (e.kind == 1) {
        crVehHits++;
        int n = int(clampf(e.power * 5, 6, 44));
        crSparks(at, (pvel + ev) * 0.3f, n);
        for (int k = 0; k < std::min(5, n / 6); k++) parts.push_back({at, (pvel + ev) * 0.2f + v3(rndr(-1, 1), rndr(0.4f, 1.4f), rndr(-1, 1)), 0, rndr(0.8f, 1.6f), 0.3f, 1.2f, 0, simd_make_float4(0.22f, 0.21f, 0.2f, 0.16f)});
        if (e.power > 2.5f) crDebris(at, (pvel + ev) * 0.3f, 8, simd_make_float4(0.7f, 0.75f, 0.8f, 0));   // glass
        shake = std::max(shake, clampf(e.power * 0.07f, 0.1f, 0.8f));
        if (stats) fprintf(stderr, "VEHHIT t=%.2f vehicle %d knocked by %.1f m/s at %.1f %.1f\n", time, e.id, e.power, at.x, at.z);
      } else if (rnd() < 0.5f) crSparks(at, pvel * 0.5f, 2, 2);
    }
  }
  // ---- furniture lying about
  int awakeN = 0;
  for (size_t k = 0; k < crLooseList.size();) {
    CrItem &it = crItems[size_t(crLooseList[k])];
    float m[16]; bool awake = false;
    it.t += dt;
    bool has = phys->breakable(it.body, m, awake);
    V3 at = has ? v3(m[12], m[13], m[14]) : it.c;
    bool gone = !has || at.y < -40 || !std::isfinite(at.x) || !std::isfinite(at.y);
    if (gone || (it.t > 45 && !awake && crUnseen(at) && crUnseen(it.c)) || it.t > 600 || hypotf(at.x - pl.pos.x, at.z - pl.pos.z) > 420) {   // stood up again, quietly
      phys->restoreBreakable(it.body);
      it.loose = false; it.awake = false; it.xf = it.prev = matrix_identity_float4x4; it.ride = 0; it.pass = false;
      if (it.tile >= 0) crTileLoose[size_t(it.tile)]--;
      if (it.lamp >= 0) { Prop &q = crLamps[size_t(it.lamp)]; q.loose = false; fallen.erase(std::remove_if(fallen.begin(), fallen.end(), [&](const V3 &f) { return hypotf(f.x - q.p.x, f.z - q.p.z) < 0.1f; }), fallen.end()); }
      crLooseList[k] = crLooseList.back(); crLooseList.pop_back();
      continue;
    }
    it.prev = it.fresh ? toMat(m) * it.restInv : it.xf; it.fresh = false;
    it.xf = toMat(m) * it.restInv; it.awake = awake;
    if (awake) awakeN++;
    {   // nothing rides along on the car's nose or wedges under it: whatever is against the bodywork is shouldered off to the side it is nearer
      V3 f = v3(sinf(pl.yawP), 0, cosf(pl.yawP)), sd = v3(f.z, 0, -f.x), rel = at - pl.pos;
      float al = simd_dot(rel, f), lat = simd_dot(rel, sd), ps = simd_length(pvel), up = at.y - pl.pos.y;
      bool light = brkInfo(it.kind).mass < 70 || it.pass;
      if (ps > 2.5f && fabsf(al) < pl.model->L * 0.5f + 0.5f + (light ? 0.f : it.rad * 0.7f) && fabsf(lat) < pl.model->W * 0.5f + 0.2f + (light ? 0.f : it.rad * 0.8f) && up < 1.5f + (light ? 0.f : it.hh) && (awake || up > 0.3f)) {
        float sg = fabsf(lat) > 0.12f ? (lat > 0 ? 1.f : -1.f) : (it.body & 1) ? 1.f : -1.f;
        if (light) { V3 nv = pvel * 1.04f + sd * (sg * (3.f + 0.16f * ps)) + v3(0, 1.2f + 0.05f * ps, 0); phys->pushBreakable(it.body, nv.x, nv.y, nv.z, f.x * sg * -10 * dt, 0, f.z * sg * -10 * dt, true); }
        else if (awake) { if ((it.ride += dt) > 0.6f) { it.pass = true; phys->passBreakable(it.body, true); }   // still on the nose: from now on the car goes through it, and it is shouldered off
          V3 dv = sd * (sg * (3.f + 0.16f * ps)) * (dt * 9) + v3(0, 3.f * dt, 0); phys->pushBreakable(it.body, dv.x, dv.y, dv.z, f.x * sg * -8 * dt, 0, f.z * sg * -8 * dt); }
      }
    }
    k++;
  }
  if (awakeN > CR_AWAKE) {   // too much flying about at once: the pieces that have been loose longest lie still where they are
    std::vector<std::pair<float, int>> old;
    for (int id : crLooseList) if (crItems[size_t(id)].awake) old.push_back({-crItems[size_t(id)].t, id});
    std::sort(old.begin(), old.end());
    for (int k = 0; k < awakeN - CR_AWAKE && k < int(old.size()); k++) phys->restBreakable(crItems[size_t(old[size_t(k)].second)].body);
  }
  // ---- vehicles the physics has
  crHot.clear();
  int wrecks = 0, oldest = -1; float oldT = -1;
  for (size_t i = 0; i < cars.size() && i < crCar.size(); i++) {
    Car &r = cars[i]; CrCar &c = crCar[i];
    if (r.player || c.veh < 0 || r.hidden) continue;
    float m[16], v[3]; bool awake = false;
    if (!phys->vehicle(c.veh, m, v, awake)) { if (r.crash) r.crash = 0; continue; }
    if (!r.crash) { r.crash = 1; c.t = 0; c.rest = 0; c.frozen = false; r.beta = 0; r.betaV = 0; r.slide = 0; r.roll = r.squat = r.pitch = r.rollGeo = 0; r.heave = 0; r.steer = 0; }
    c.xf = toMat(m); c.awake = awake; c.t += dt;
    float sp = hypotf(v[0], v[2]);
    r.pos = v3(m[12], m[13], m[14]);
    r.heading = atan2f(m[8], m[10]); r.beta = 0; r.v = r.lastV = sp; r.kappa = 0; r.hasPrev = false; r.bodyY = r.pos.y;
    r.stall += dt; r.why = 0; r.ind = 0; r.lastAcc = -8;
    bool blink = fmodf(time * 1.6f + r.blinkP, 1.f) < 0.5f;
    r.tint.w = float(TL_ON | (sp > 0.5f ? TL_BRAKE : 0) | (c.t > 0.8f && blink && m[5] > 0.3f ? TL_LEFT | TL_RIGHT : 0) | (r.sign ? TL_SIGN : 0));   // hazard lamps
    if (!std::isfinite(r.pos.x) || !std::isfinite(r.pos.z) || r.pos.y < -30) { phys->vehicleRelease(c.veh); r.crash = 0; if (r.tk >= 0) trafficHide(r); else crRespawn(r); continue; }
    if (awake) crHot.push_back(simd_make_float4(r.pos.x, r.pos.z, sp, 0));
    c.rest = (!awake || sp < 0.25f) ? c.rest + dt : 0;
    if (c.rest < 0) continue;   // (a test's parked car: it stays)
    bool unseen = crUnseen(r.pos, 170, 60);
    if (c.rest > 2.5f && !c.frozen && hypotf(r.pos.x - pl.pos.x, r.pos.z - pl.pos.z) > 3.5f + r.model->L * 0.5f && crResume(r, c.xf)) { phys->vehicleRelease(c.veh); r.crash = 0; c.t = c.rest = 0; continue; }   // nothing broken: the driver pulls himself together and goes on
    if (c.rest > 3 && unseen) {   // out of sight: taken off the road, to come back as ordinary traffic somewhere else
      phys->vehicleRelease(c.veh); r.crash = 0; c.t = c.rest = 0; c.frozen = false;
      if (r.tk >= 0) trafficHide(r); else crRespawn(r);
      continue;
    }
    if (!c.frozen) { wrecks++; if (c.t > oldT) { oldT = c.t; oldest = int(i); } }
  }
  if (wrecks > CR_WRECKS && oldest >= 0) { phys->vehicleFreeze(crCar[size_t(oldest)].veh); crCar[size_t(oldest)].frozen = true; }
  // ---- parked cars that have been shunted
  size_t ghosts = 0;
  for (size_t i = 0; i < crPark.size(); i++) {
    CrPark &p = crPark[i];
    if (!p.moved && fabsf(p.pos.x - pl.pos.x) + fabsf(p.pos.z - pl.pos.z) > 90) { bool near = false; for (auto &h : crHot) if (fabsf(p.pos.x - h.x) + fabsf(p.pos.z - h.y) < 30) near = true; if (!near) continue; }
    float m[16], v[3]; bool awake = false;
    if (!phys->vehicle(p.veh, m, v, awake)) continue;
    if (!p.moved && !awake) continue;
    V3 at = v3(m[12], m[13], m[14]);
    p.moved = true; p.awake = awake;
    if (i < tfParkM.size()) tfParkM[i] = toMat(m);
    float sp = hypotf(v[0], v[2]);
    if (awake) crHot.push_back(simd_make_float4(at.x, at.z, sp, 0));
    p.rest = awake ? 0 : p.rest + dt;
    bool bad = !std::isfinite(at.x) || at.y < -30;
    if (bad || (p.rest > 30 && crUnseen(at) && crUnseen(p.pos))) {   // back in its bay once nobody is looking
      phys->vehiclePark(p.veh, p.pos.x, p.pos.y, p.pos.z, p.yaw);
      p.moved = false; p.rest = 0; if (i < tfParkM.size()) tfParkM[i] = p.home;
      continue;
    }
    // standing in a road now: the traffic has to see it
    if (!awake && surfAt(at.x, at.z) == 1 && simd_distance(at, pl.pos) < 160 && ghosts < 8) {
      if (crGhost.size() <= ghosts) crGhost.emplace_back();
      Car &g = crGhost[ghosts++];
      g.model = &S.npcCars[size_t(trafficParked(S)[i].model)]; g.pos = at; g.heading = atan2f(m[8], m[10]); g.beta = 0; g.v = 0; g.npc = false; g.crash = 1;
    }
  }
  crGhost.resize(ghosts);
  for (auto &s : crShock) s.t -= dt;
  crShock.erase(std::remove_if(crShock.begin(), crShock.end(), [](const CrShock &s) { return s.t <= 0; }), crShock.end());
  crashTest(dt);
  if (stats && (crStatT -= dt) <= 0) {
    crStatT = 5;
    Physics::Stats st = phys->stats();
    int la = 0, wa = 0, pm = 0;
    for (int id : crLooseList) la += crItems[size_t(id)].awake;
    for (auto &c : crCar) wa += c.awake;
    for (auto &p : crPark) pm += p.moved;
    fprintf(stderr, "CRASH t=%.0f bodies %d awake %d | furniture loose %zu (awake %d, broken so far %d) | wrecks %d (awake %d) parked moved %d | people down %d (hit so far %d, ran clear %d) | step %.2f ms avg %.2f max %.2f\n",
            time, st.bodies, st.active, crLooseList.size(), la, crBroken, wrecks, wa, pm, crRags, crPedHits, crFled, st.stepMs, st.avgMs, st.maxMs);
  }
}

// a wreck or a shunted parked car standing in this vehicle's way: it stops, then finds a way round (traffic_sim.inc)
void crashBlock(Car &r, float &vt) {
  if (crGhost.empty() || r.tk < 0) return;
  float fx = sinf(r.heading), fz = cosf(r.heading);
  for (const Car &g : crGhost) {
    float dx = g.pos.x - r.pos.x, dz = g.pos.z - r.pos.z;
    if (fabsf(dx) > 30 || fabsf(dz) > 30) continue;
    float al = dx * fx + dz * fz, lat = dx * fz - dz * fx;
    if (al < 0.5f || al > 9 + r.model->L * 0.5f || fabsf(lat) > 2.5f) continue;
    vt = std::min(vt, clampf((al - 5.5f - r.model->L * 0.5f) * 1.1f, 0, 3)); r.why |= 2;
    trafficBlocked(r, g, vt);
  }
}

// ------------------------------------------------------------------ drawing
void crashDraw(FrameData &out) {
  if (!crBuilt) return;
  V3 cam = out.cam.pos, fwd = out.cam.target - out.cam.pos; fwd.y = 0;
  float fl = simd_length(fwd); if (fl > 1e-4f) fwd = fwd / fl;
  const simd_float4 white = simd_make_float4(1, 1, 1, 1);
  for (size_t t = 0; t < S.brkTiles.size(); t++) {
    const Scene::BrkTile &T = S.brkTiles[t];
    float dx = T.x - cam.x, dz = T.z - cam.z, d2 = dx * dx + dz * dz;
    if (d2 > 240 * 240 || (d2 > 70 * 70 && dx * fwd.x + dz * fwd.z < -40)) continue;
    if (!crTileLoose[t]) { out.draws.push_back({T.range, 0, 1, d2 < 110 * 110}); continue; }
    MeshRange run{0, 0};
    for (uint32_t k = 0; k < T.count; k++) {
      CrItem &it = crItems[T.first + k];
      if (!it.loose) { if (!run.count) run.first = it.range.first; run.count += it.range.count; continue; }
      if (run.count) { out.draws.push_back({run, 0, 1, false}); run.count = 0; }
      uint32_t first = uint32_t(out.inst.size());
      out.inst.push_back({it.xf, out.cut ? it.xf : it.prev, white});
      out.draws.push_back({it.range, first, 1, false});
    }
    if (run.count) out.draws.push_back({run, 0, 1, false});
  }
  // the pieces that share a mesh (street lamps; a test's stand-ins): one batch a mesh
  std::unordered_map<uint32_t, std::pair<MeshRange, std::vector<InstanceData>>> by;
  for (int id : crExtra) {
    CrItem &it = crItems[size_t(id)];
    V3 at = it.loose ? v3(it.xf.columns[3].x, 0, it.xf.columns[3].z) : it.c;
    float dx = at.x - cam.x, dz = at.z - cam.z;
    if (dx * dx + dz * dz > 170 * 170 || !it.range.count) continue;
    auto &slot = by[it.range.first];
    slot.first = it.range;
    simd_float4x4 m = it.loose ? it.xf : it.stand;
    slot.second.push_back({m, it.loose && !out.cut ? it.prev : m, white});
  }
  for (auto &kv : by) {
    uint32_t first = uint32_t(out.inst.size());
    out.inst.insert(out.inst.end(), kv.second.second.begin(), kv.second.second.end());
    out.draws.push_back({kv.second.first, first, uint32_t(kv.second.second.size()), false});
  }
}

// ------------------------------------------------------------------ people
// (called for every person on foot, once their position this frame is known) true: the car has got to them
bool crashPedHit(Ped &p, V3 pos, float heading, int id) {
  if (!play || !phys || playerIdx < 0 || p.rag >= 0 || p.stander >= 0) return false;
  const Car &pl = cars[size_t(playerIdx)];
  float sp = hypotf(pl.pvx, pl.pvz);
  V3 rel = pos - pl.pos;
  if (fabsf(rel.x) > 4 || fabsf(rel.z) > 4) return false;
  float gy = crGround(pos.x, pl.pos.y, pos.z);
  if (fabsf(gy - pl.pos.y) > 1.5f) return false;
  V3 f = v3(sinf(pl.yawP), 0, cosf(pl.yawP)), sd = v3(f.z, 0, -f.x);
  float al = simd_dot(rel, f), lat = simd_dot(rel, sd), hl = pl.model->L * 0.5f + 0.18f, hw = pl.model->W * 0.5f + 0.16f;
  if (fabsf(al) > hl || fabsf(lat) > hw) return false;
  V3 vel = v3(pl.pvx, 0, pl.pvz) + v3(-rel.z, 0, rel.x) * pl.yawRate * -1.f;   // the bodywork's own speed at that spot (a swinging tail counts)
  float vs = simd_length(vel);
  if (vs < 4.f || crRags >= CR_RAGS) {   // a nudge: they are shouldered aside, on their feet
    float out = hw + 0.12f - fabsf(lat), sg = lat >= 0 ? 1.f : -1.f;
    V3 push = sd * (sg * std::min(out, 3.f * (1 / 60.f) + 0.02f));
    if (p.agent) p.p += push; else { p.ox += push.x; p.oz += push.z; }
    p.panic = 1; p.flee = sd * sg; p.urg = 0.6f;
    return false;
  }
  // knocked down. The trunk becomes a body the physics throws; the limbs hang from it (crowd.cpp)
  float h = 0.82f * p.h * (crowd::ready() ? p.an.scale : 1.f);
  p.rag = phys->addRagdoll(0.2f, h, 0.13f, pos.x, gy + h + 0.03f, pos.z, heading, 72);
  if (p.rag < 0) return false;
  V3 dir = vel / vs, side = v3(dir.z, 0, -dir.x);
  float off = clampf(simd_dot(rel, side) / hw, -1, 1);
  V3 v = vel * 0.82f + side * (off * (1.2f + 0.05f * vs)) + v3(0, clampf(1.6f + 0.09f * vs, 1.6f, 4.6f), 0);
  // struck below the hips: the legs go with the car, the head comes back toward it
  V3 w = side * -clampf(1.2f + 0.16f * vs, 1.5f, 6.5f) * (simd_dot(rel, dir) >= -0.5f ? 1.f : -0.5f) + v3(0, rndr(-2.5f, 2.5f) + off * 2, 0);
  phys->kick(p.rag, v.x, v.y, v.z, w.x, w.y, w.z);
  phys->carImpulse(-pl.pvx * 0.022f, 0, -pl.pvz * 0.022f);   // a person weighs a twentieth of the car
  p.downT = 0; p.panic = 0; p.cheer = 0; p.ragXf = translate(v3(pos.x, gy, pos.z)) * rotYm(heading); p.ragStill = 0;
  crRags++; crPedHits++;
  crShock.push_back({pos, 7.f});
  shake = std::max(shake, 0.3f); combo = 0; mult = 1; comboT = 0;
  if (getenv("NS_STATS")) fprintf(stderr, "PEDHIT t=%.2f person %d at %.1f %.1f by %.1f m/s (car %.0f km/h)\n", time, id, pos.x, pos.z, vs, sp * 3.6f);
  return true;
}
// someone lying where they were thrown. Returns false when they are back on their feet (out of sight)
bool crashPedDown(Ped &p, float dt, bool wet) {
  if (p.rag < 0) return false;
  float m[16], speed = 0;
  bool has = phys && phys->box(p.rag, m, speed);
  p.downT += dt;
  if (has) {
    float hy = 0.82f * p.h * (crowd::ready() ? p.an.scale : 1.f);
    p.ragXf = toMat(m) * translate(v3(0, -hy, 0));
    p.ragStill = speed < 0.05f ? p.ragStill + dt : 0;
  }
  V3 at = v3(p.ragXf.columns[3].x, p.ragXf.columns[3].y, p.ragXf.columns[3].z);
  bool bad = !has || !std::isfinite(at.x) || at.y < -30;
  if (bad || (p.downT > 9 && p.ragStill > 2 && crUnseen(at, 110, 30)) || p.downT > 75) {   // picked themselves up while nobody was looking
    if (phys) phys->removeBox(p.rag);
    p.rag = -1; crRags = std::max(0, crRags - 1);
    p.panic = 0; p.react = 0;
    if (p.agent) { if (std::isfinite(at.x)) p.p = v3(at.x, p.p.y, at.z); } else { p.ox = p.oz = 0; }
    if (crowd::ready()) { p.an.rag = 0; p.an.posed = false; }
    return false;
  }
  pedPos.push_back(at);
  if (crowd::ready()) {
    crowd::Frame cf;
    cf.pos = at; cf.dt = dt; cf.wet = wet; cf.thrown = true; cf.xf = p.ragXf; cf.ground = crGround(at.x, at.y, at.z);
    crowd::pose(p.an, cf);
  }
  return true;
}
// somebody has just been knocked down near this person: they look; the nearest step back
void crashPedReact(Ped &p, V3 pos, bool &running) {
  if (crShock.empty() || p.stander >= 0) return;
  for (auto &s : crShock) {
    float d = hypotf(pos.x - s.p.x, pos.z - s.p.z);
    if (d > 16 || d < 0.3f) continue;
    p.cheer = std::max(p.cheer, 0.6f); p.act = 0; p.lookX = s.p.x; p.lookZ = s.p.z;
    if (!p.agent && p.pause < 2) p.pause = 3;                                   // whoever was walking by stops
    if (d < 6.5f && s.t > 5.6f && p.panic < 0.9f && !running) { p.flee = v3(pos.x - s.p.x, 0, pos.z - s.p.z) / d; p.urg = 0.3f; p.panic = std::max(p.panic, 0.6f); running = true; }   // a step or two back, eyes on it
  }
}

// ------------------------------------------------------------------ tests (see the top of the file)
struct CrTest {
  std::string what; float ang = 0, off = 0, V = 16.7f;
  int phase = 0, item = -1, slot = -1, nItems = 0, ped0 = -1, nPeds = 0;
  float t0 = 0, tc = -1, v0 = 0, yaw0 = 0, x0 = 0, yawPeak = 0, impPeak = 0, tv = 0, tvx = 0, tvz = 0, tyaw0 = 0, vLast = 0, yawLast = 0;
  V3 tp0 = {0, 0, 0}; bool l25 = false, l1 = false, l2 = false;
  V3 tvel = {0, 0, 0}; float theading = 0, vMin = 1e9f, H = 0; bool town = false;
} crT;
void crashTestInit() {
  const char *e = getenv("NS_CRASH");
  if (const char *at = getenv("NS_CRASHAT")) {
    float x, z, yd;
    if (sscanf(at, "%f,%f,%f", &x, &z, &yd) == 3) {
      Car &pc = cars[size_t(playerIdx)];
      spawn = v3(x, S.height(x, z) + 0.05f, z); spawnYaw = yd * PI / 180;
      pc.pos = spawn; pc.yawP = pc.heading = spawnYaw; pc.bodyY = pc.pos.y; camYaw = spawnYaw;
      phys->placeCar(spawn.x, spawn.y, spawn.z, spawnYaw);
      if (const char *pu = getenv("NS_PUSH")) { float V = float(atof(pu)); phys->setVelocity(sinf(spawnYaw) * V, 0, cosf(spawnYaw) * V); }
    }
  }
  if (!e || (!getenv("NS_SKIDPAD") && !getenv("NS_CRASHAT"))) return;
  char name[64] = {0};
  sscanf(e, "%63[^,],%f,%f", name, &crT.ang, &crT.off);
  crT.what = name; crT.ang *= PI / 180;
  if (const char *pu = getenv("NS_PUSH")) crT.V = float(atof(pu));
  crT.phase = -1;   // the car is held at its speed for a moment (the gearbox finds its gear), then the thing is stood in its path
  if (!getenv("NS_SKIDPAD")) { crT.town = true; return; }
  Car &pc0 = cars[size_t(playerIdx)];
  phys->placeCar(0, 400, 0, 0); phys->setVelocity(0, 0, crT.V);
  pc0.pos = v3(0, 400, 0); pc0.yawP = pc0.heading = 0; pc0.pvz = crT.V;
}
void crashTestSpawn() {
  const Car &pl0 = cars[size_t(playerIdx)];
  crT.off += pl0.pos.x;
  const float D = pl0.pos.z + crT.V * 1.0f + 10;   // the meeting point, down the slab
  // (in the town the same lay-out is turned to lie along the car's heading, and stands on the ground there)
  const V3 O = pl0.pos; const float H = crT.town ? pl0.yawP : 0; crT.H = H;
  auto Wp = [&](V3 a) { V3 w = v3(O.x, 0, O.z) + rotYm(H).columns[0].xyz * (a.x - O.x) + rotYm(H).columns[2].xyz * (a.z - O.z); w.y = crT.town ? groundAt(w.x, w.z) : 400.f; return w; };
  auto furniture = [&](int kind, V3 at, float yaw) {
    at = Wp(at); yaw += H; const float Y = at.y;
    if (kind == BK_LAMP) {
      Prop q{v3(at.x, Y, at.z), v3(0, 0, 0), yaw, 0, 0, 0, 0, 1, 6, false, simd_make_float4(1, 1, 1, 1)}; q.hy = 3.2f;
      crLamps.push_back(q);
      int id = crAddItem(BK_LAMP, q.p + v3(0, 3.2f, 0), yaw, 0.09f, 3.2f, 0.09f, S.props[6], false);
      CrItem &it = crItems[size_t(id)];
      it.lamp = int(crLamps.size()) - 1; it.extra = true; it.stand = translate(q.p) * rotYm(yaw); it.restInv = translate(v3(0, -3.2f, 0));
      crExtra.push_back(id);
      return id;
    }
    for (auto &b : S.breakables) if (b.kind == kind) {   // one of the town's own, stood up here as well
      simd_float4x4 Ro = translate(v3(b.x, b.y, b.z)) * rotYm(b.yaw);
      float gy = groundAt(b.x, b.z), lift = b.y - b.hy - gy;   // how it sits on its own ground
      V3 c = v3(at.x, Y + b.hy + std::max(lift, 0.f), at.z);
      int id = crAddItem(kind, c, yaw, b.hx, b.hy, b.hz, b.range, false);
      CrItem &it = crItems[size_t(id)];
      it.extra = true; it.restInv = simd_inverse(Ro); it.stand = translate(c) * rotYm(yaw) * it.restInv;
      crExtra.push_back(id);
      return id;
    }
    return -1;
  };
  static const struct { const char *n; int kind; } F[] = {{"pipe", BK_PIPE}, {"piperun", BK_PIPE}, {"bollard", BK_BOLLARD}, {"sign", BK_SIGN}, {"signal", BK_SIGNAL}, {"vending", BK_VENDING}, {"bike", BK_BIKE}, {"fence", BK_FENCE}, {"shelter", BK_SHELTER}, {"pole", BK_POLE}, {"bigsign", BK_BIGSIGN}, {"hilllamp", BK_HILLLAMP}, {"lamp", BK_LAMP}};
  for (auto &f : F) if (crT.what == f.n) {
    if (crT.what == "piperun") { for (int k = 0; k < 12; k++) { int id = furniture(BK_PIPE, v3(crT.off + 0.45f, 0, D + k * 2.0f), 0); if (k == 0) crT.item = id; crT.nItems++; } }
    else { crT.item = furniture(f.kind, v3(crT.off, 0, D), crT.ang); crT.nItems = 1; }
    if (crT.item >= 0) crT.tp0 = crItems[size_t(crT.item)].c;
  }
  auto vehicle = [&](int kind, V3 at, float heading, float v, bool parked) {
    int mi = -1;
    const auto &types = trafficTypes();
    for (size_t t = 0; t < types.size() && mi < 0; t++) if (types[t].kind == kind) mi = types[t].model;
    if (mi < 0) { const TownMeshes &TM = townMeshes(); mi = kind == TK_BUS ? TM.bus : kind == TK_SCOOTER ? TM.scooter : 1; }
    if (mi < 0 || size_t(mi) >= S.npcCars.size()) return;
    Car c;
    c.model = &S.npcCars[size_t(mi)]; c.npc = true; c.scripted = 2; c.tint = simd_make_float4(0.75f, 0.76f, 0.78f, float(TL_ON));
    at = Wp(at); heading += H; const float Y = at.y;
    c.pos = v3(at.x, Y, at.z); c.heading = heading; c.v = v; c.bodyY = Y; c.crash = parked ? 2 : 0; c.stCool = 1e9f;
    crT.slot = int(cars.size()); crT.tvel = v3(sinf(heading), 0, cosf(heading)) * v; crT.theading = heading; crT.tp0 = c.pos;
    cars.push_back(c);
  };
  float T = 1.0f + 10 / crT.V;   // seconds to the meeting point
  const float wP = cars[size_t(playerIdx)].model->W * 0.5f;
  if (crT.what == "parked") vehicle(TK_KEI, v3(crT.off, 0, D), crT.ang, 0, true);
  else if (crT.what == "kei") vehicle(TK_KEI, v3(crT.off, 0, D), crT.ang, 0, false);
  else if (crT.what == "saloon_head") { float v = 11; vehicle(TK_SALOON, v3(crT.off + 0.35f, 0, D + v * T), PI, v, false); }
  else if (crT.what == "saloon_rear") { float v = crT.V * 0.45f; vehicle(TK_SALOON, v3(crT.off, 0, D + v * T), 0, v, false); }
  else if (crT.what == "saloon_side") { float v = crT.V, a = -0.07f; vehicle(TK_SALOON, v3(crT.off + wP + 0.87f - sinf(a) * v * T, 0, pl0.pos.z + 0.4f), a, v, false); }   // alongside at the same speed, closing door to door at four degrees
  else if (crT.what == "saloon_cross") { float v = 9; vehicle(TK_SALOON, v3(crT.off - v * T, 0, D), PI / 2, v, false); }
  else if (crT.what == "bus") vehicle(TK_BUS, v3(crT.off, 0, D + 4.f * T), 0, 4.f, false);
  else if (crT.what == "bus_head") vehicle(TK_BUS, v3(crT.off, 0, D + 6.f * T), PI, 6.f, false);
  else if (crT.what == "truck") vehicle(TK_TRUCK, v3(crT.off, 0, D + 6.f * T), 0, 6.f, false);
  else if (crT.what == "scooter") { float v = 8; vehicle(TK_SCOOTER, v3(crT.off + 0.3f, 0, D + v * T), 0, v, false); }
  if (crT.what == "ped" || crT.what == "pedrow") {
    int n = crT.what == "ped" ? 1 : 5;
    crT.ped0 = int(peds.size()); crT.nPeds = n;
    for (int k = 0; k < n; k++) {
      Ped p; p.crTest = true; p.agent = true; p.p = Wp(v3(crT.off + (n > 1 ? (k - 2) * 0.4f : 0.f), 0, D + (n > 1 ? (k * 3 % 5) : 0) * 6.f)); p.face = p.heading = H + crT.ang + k * 1.3f; p.h = 1; p.tint = p.legTint = p.umbTint = simd_make_float4(0.5f, 0.5f, 0.55f, 1);
      if (crowd::ready()) crowd::spawn(p.an, uint32_t(977 + k * 131), crowd::K_WALKER);
      peds.push_back(p);
    }
    crT.tp0 = Wp(v3(crT.off, 0, D));
  }
  crT.phase = 1;
  fprintf(stderr, "CRASHTEST %s: set up at x %.1f z %.1f, car at %.0f km/h\n", crT.what.c_str(), crT.off, D, crT.V * 3.6f);
}
void crashTest(float dt) {
  if (crT.phase == 0) return;
  if (crT.phase < 0) { const Car &p0 = cars[size_t(playerIdx)]; if (time < (crT.town ? 0.3f : 1.6f)) { phys->setVelocity(sinf(p0.yawP) * crT.V, 0, cosf(p0.yawP) * crT.V); return; } crashTestSpawn(); }
  Car &pl = cars[size_t(playerIdx)];
  float sp = hypotf(pl.pvx, pl.pvz);
  if (crT.phase == 2 && time - crT.tc < 0.6f) crT.vMin = std::min(crT.vMin, sp);
  // the test's own vehicle keeps its line until it is hit
  if (crT.slot >= 0 && crT.slot < int(cars.size())) {
    Car &tc = cars[size_t(crT.slot)];
    if (tc.crash) crT.tvel = v3(0, 0, 0);
    else if (simd_length(crT.tvel) > 0 || true) { tc.pos += crT.tvel * dt; tc.heading = crT.theading; tc.v = simd_length(crT.tvel); tc.tint.w = float(TL_ON); }
  }
  V3 tp = crT.tp0; float tspeed = 0, tyaw = 0, tup = 1; bool moved = false;
  if (crT.item >= 0) { const CrItem &it = crItems[size_t(crT.item)]; if (it.loose) { simd_float4x4 b = it.xf * simd_inverse(it.restInv); tp = v3(b.columns[3].x, b.columns[3].y, b.columns[3].z); tup = b.columns[1].y; tyaw = atan2f(b.columns[2].x, b.columns[2].z); moved = true; } }
  else if (crT.slot >= 0) { const Car &tc = cars[size_t(crT.slot)]; tp = tc.pos; tyaw = tc.heading; if (tc.crash && crT.slot < int(crCar.size())) { tup = crCar[size_t(crT.slot)].xf.columns[1].y; moved = crCar[size_t(crT.slot)].rest > -1e5f || simd_distance(tp, crT.tp0) > 0.02f; } }
  else if (crT.ped0 >= 0) { const Ped &p = peds[size_t(crT.ped0)]; if (p.rag >= 0) { tp = v3(p.ragXf.columns[3].x, p.ragXf.columns[3].y, p.ragXf.columns[3].z); tup = p.ragXf.columns[1].y; moved = true; } }
  static V3 lastTp = tp; tspeed = simd_distance(tp, lastTp) / std::max(dt, 1e-4f); lastTp = tp;
  if (crT.phase == 1) {
    if (!moved) { crT.v0 = crT.vLast; crT.yaw0 = crT.yawLast; crT.x0 = pl.pos.x; crT.vLast = sp; crT.yawLast = pl.yawP; if (crT.slot >= 0 && !cars[size_t(crT.slot)].crash) { crT.tv = cars[size_t(crT.slot)].v; crT.tp0 = tp; crT.tyaw0 = tyaw; } return; }
    crT.phase = 2; crT.tc = time;
    if (crT.item < 0 && crT.slot < 0) crT.tp0 = tp;
    fprintf(stderr, "CRASHTEST %s at %.0f km/h: contact t=%.2f, car before %.1f km/h heading %.1f deg%s\n", crT.what.c_str(), crT.V * 3.6f, time, crT.v0 * 3.6f, crT.yaw0 * 57.3f, crT.slot >= 0 ? (std::string(", other vehicle before ") + std::to_string(crT.tv * 3.6f).substr(0, 4) + " km/h").c_str() : "");
  }
  float t = time - crT.tc, dyaw = atan2f(sinf(pl.yawP - crT.yaw0), cosf(pl.yawP - crT.yaw0)) * 57.3f;
  crT.yawPeak = std::max(crT.yawPeak, fabsf(pl.yawRate)); crT.impPeak = std::max(crT.impPeak, pcs.impact);
  auto line = [&](const char *when) {
    fprintf(stderr, "CRASHTEST %s at %.0f km/h: %s car %.1f km/h (%+.1f, lowest %.1f), heading %+.1f deg, sideways %+.2f m, peak yaw rate %.2f rad/s, impact %.1f | other: %.1f m/s, moved %.1f m, turned %+.0f deg, upright %.2f\n", crT.what.c_str(), crT.V * 3.6f, when, sp * 3.6f, (sp - crT.v0) * 3.6f, crT.vMin * 3.6f, dyaw, pl.pos.x - crT.x0, crT.yawPeak, crT.impPeak,
            tspeed, simd_distance(tp, crT.tp0 + (crT.slot >= 0 ? crT.tvel * 0.f : v3(0, 0, 0))), atan2f(sinf(tyaw - crT.tyaw0), cosf(tyaw - crT.tyaw0)) * 57.3f, tup);
  };
  if (!crT.l25 && t >= 0.25f) { crT.l25 = true; line("+0.25 s"); }
  if (!crT.l1 && t >= 1.0f) { crT.l1 = true; line("+1 s"); }
  if (!crT.l2 && t >= 3.0f) {
    crT.l2 = true; line("+3 s");
    if (crT.nItems > 1) { int n = 0; for (int id : crExtra) if (crItems[size_t(id)].loose && crItems[size_t(id)].kind == BK_PIPE) n++; fprintf(stderr, "CRASHTEST %s: %d of %d sections broken off\n", crT.what.c_str(), n, crT.nItems); }
    if (crT.nPeds > 1) { int n = 0; for (int k = 0; k < crT.nPeds; k++) if (peds[size_t(crT.ped0 + k)].rag >= 0) n++; fprintf(stderr, "CRASHTEST %s: %d of %d people knocked down\n", crT.what.c_str(), n, crT.nPeds); }
  }
}
