// Crashes, the physics side (included twice by physics.cpp: CRASH_PART 1 before Physics::Impl, CRASH_PART 2 after Physics::step).
//
// Street furniture ("breakables"): each piece is a fixed body until something heavy meets it faster than its breaking speed. The
// contact that would have stopped the car is then switched off (the listener turns it into a sensor), and straight after the step
// the piece becomes a loose body in the PROP layer, thrown by the blow; the car pays for the momentum it handed over, nothing more.
//
// Vehicles: every other vehicle has a body. While the game drives it, it is kinematic; near the player it is "armed" (a dynamic
// body of the right mass that the game still places every frame), so the first contact is already a real exchange of momentum.
// A vehicle that has been struck is left to the physics: it slides on its tyres (sideways grip, locked-wheel drag), can be spun,
// shunted into the next one, or (two wheels) knocked flat.

#if CRASH_PART == 1
namespace {
enum { T_NONE = 0, T_BRK = 1, T_VEH = 2, T_RAG = 3 };
enum { V_AI = 0, V_ARMED = 1, V_FREE = 2, V_FROZEN = 3, V_PARKED = 4 };   // PARKED: asleep at the kerb, nothing to the traffic until the player (or something he has sent flying) touches it
inline uint64 crashTag(int type, int state, int idx) { return (uint64(type) << 40) | (uint64(state) << 32) | uint32(idx); }
struct BrkRec {
  BodyID id; float mass = 10, breakSpeed = 2, give = 0.8f; RVec3 rest; Quat restQ;
  std::atomic<bool> pending{false}; bool loose = false;
};
struct VehRec {
  BodyID id; float mass = 1200, hx = 0.8f, hy = 0.6f, hz = 2, axle = 1.3f, comH = 0.45f; bool bike = false;
  int state = V_AI; std::atomic<int> hit{0}; float cp[3] = {0, 0, 0}; Vec3 setV = Vec3::sZero(), prevV = Vec3::sZero(); float contactT = 0, setW = 0;
};
struct BreakHit { int idx; RVec3 point; Vec3 vel; BodyID by; };
}  // namespace

struct CrashContacts final : ContactListener {
  Body **car = nullptr;
  std::deque<BrkRec> *brks = nullptr; std::deque<VehRec> *vehs = nullptr;
  std::mutex mx; std::vector<BreakHit> hits;
  void fix(const Body &a, const Body &b, const ContactManifold &m, ContactSettings &cs) {
    if (!car) return;
    const Body *B[2] = {&a, &b};
    int type[2], st[2], idx[2]; bool isCar[2], heavy[2], ai[2];
    for (int k = 0; k < 2; k++) {
      uint64 u = B[k]->GetUserData();
      type[k] = int((u >> 40) & 0xff); st[k] = int((u >> 32) & 0xff); idx[k] = int(u & 0xffffffffu);
      isCar[k] = *car && B[k] == *car; heavy[k] = isCar[k] || type[k] == T_VEH; ai[k] = type[k] == T_VEH && st[k] <= V_ARMED;
    }
    // A cone, a crate, a bin, a sheared-off lamp weighs nothing next to a vehicle: in a contact between them the vehicle is (almost)
    // immovable. The loose thing is thrown, the car loses a breath of speed and is not turned at all.
    if (heavy[0] && b.GetObjectLayer() == Layers::PROP) { cs.mInvMassScale1 = 0.06f; cs.mInvInertiaScale1 = 0; }
    else if (heavy[1] && a.GetObjectLayer() == Layers::PROP) { cs.mInvMassScale2 = 0.06f; cs.mInvInertiaScale2 = 0; }
    for (int k = 0; k < 2; k++) {
      int o = 1 - k;
      // a light piece that has come loose (a length of rail, a bollard, a bicycle) is nothing to the player's car at all: it cannot
      // wedge under the floor or ride on the nose. The game shoulders it out of the way (crash_sim.inc)
      if (type[k] == T_BRK && st[k] == 1 && isCar[o] && !B[k]->IsStatic()) { cs.mIsSensor = true; continue; }
      if (type[k] == T_RAG && isCar[o]) { cs.mIsSensor = true; continue; }   // somebody knocked down never stops the car or rides on it
      if (type[k] == T_BRK && B[k]->IsStatic() && brks) {   // furniture still standing
        if (ai[o]) { cs.mIsSensor = true; continue; }        // (traffic the game is driving does not knock things over)
        if (!B[o]->IsDynamic()) continue;
        if (!heavy[o] && B[o]->GetMotionProperties()->GetInverseMass() > 1.f / 150) continue;   // something light bounces off it
        RVec3 pt = k == 0 ? m.GetWorldSpaceContactPointOn1(0) : m.GetWorldSpaceContactPointOn2(0);
        Vec3 v = B[o]->GetPointVelocity(pt), n = k == 1 ? m.mWorldSpaceNormal : -m.mWorldSpaceNormal;
        BrkRec &r = (*brks)[size_t(idx[k])];
        if (v.Dot(n) > r.breakSpeed || v.Length() > r.breakSpeed * 2.5f) {
          cs.mIsSensor = true;   // it gives way: this contact never pushes back on the car
          if (!r.pending.exchange(true)) { std::lock_guard<std::mutex> l(mx); hits.push_back({idx[k], pt, v, B[o]->GetID()}); }
        }
      }
      if (type[k] == T_VEH && vehs) {
        VehRec &r = (*vehs)[size_t(idx[k])];
        // (a wreck that has come to rest is not something that knocks the next car out of its driver's hands: only one still on the move is)
        bool real = isCar[o] || (type[o] == T_VEH && st[o] == V_FREE && B[o]->IsActive() && B[o]->GetLinearVelocity().LengthSq() > 1.5f * 1.5f);
        if (st[k] <= V_ARMED) {
          if (!real && B[o]->GetObjectLayer() != Layers::PROP) { cs.mIsSensor = true; continue; }   // the ground, walls and other traffic are its driver's business
          if (!real) continue;
        } else if (st[k] == V_PARKED) {
          if (ai[o]) { cs.mIsSensor = true; continue; }   // traffic passing a parked car is not a collision
          if (!real) continue;
        } else if (st[k] != V_FREE || !isCar[o]) continue;
        if (!r.hit.exchange(isCar[o] ? 2 : 1)) {
          RVec3 pt = k == 0 ? m.GetWorldSpaceContactPointOn1(0) : m.GetWorldSpaceContactPointOn2(0);
          std::lock_guard<std::mutex> l(mx); r.cp[0] = float(pt.GetX()); r.cp[1] = float(pt.GetY()); r.cp[2] = float(pt.GetZ());
        }
      }
    }
  }
  void OnContactAdded(const Body &a, const Body &b, const ContactManifold &m, ContactSettings &cs) override { fix(a, b, m, cs); }
  void OnContactPersisted(const Body &a, const Body &b, const ContactManifold &m, ContactSettings &cs) override { fix(a, b, m, cs); }
};
#endif

#if CRASH_PART == 2
// ------------------------------------------------------------------ street furniture
int Physics::addBreakable(float hx, float hy, float hz, float x, float y, float z, float yaw, float mass, float breakSpeed, float give) {
  hx = std::max(hx, 0.04f); hy = std::max(hy, 0.04f); hz = std::max(hz, 0.04f);
  BodyCreationSettings bs(new BoxShape(Vec3(hx, hy, hz), std::min(0.03f, std::min(hx, std::min(hy, hz)) * 0.5f)), RVec3(x, y, z), Quat::sRotation(Vec3::sAxisY(), yaw), EMotionType::Static, Layers::MOVING);
  bs.mAllowDynamicOrKinematic = true;
  bs.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia; bs.mMassPropertiesOverride.mMass = mass;
  bs.mFriction = 0.55f; bs.mRestitution = 0.12f; bs.mAngularDamping = 0.25f; bs.mLinearDamping = 0.08f;
  int idx = int(d->brks.size());
  bs.mUserData = crashTag(T_BRK, mass < 70 ? 1 : 0, idx);
  BodyID id = d->sys.GetBodyInterfaceNoLock().CreateAndAddBody(bs, EActivation::DontActivate);
  if (id.IsInvalid()) return -1;
  d->brks.emplace_back();
  BrkRec &r = d->brks.back();
  r.id = id; r.mass = mass; r.breakSpeed = breakSpeed; r.give = give; r.rest = RVec3(x, y, z); r.restQ = Quat::sRotation(Vec3::sAxisY(), yaw);
  d->worldDirty = true;
  return idx;
}
bool Physics::breakable(int id, float m[16], bool &awake) const {
  if (id < 0 || id >= int(d->brks.size()) || !d->brks[size_t(id)].loose) return false;
  const BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  toFloats(bi.GetWorldTransform(d->brks[size_t(id)].id), m);
  awake = bi.IsActive(d->brks[size_t(id)].id);
  return true;
}
void Physics::restoreBreakable(int id) {
  if (id < 0 || id >= int(d->brks.size())) return;
  BrkRec &r = d->brks[size_t(id)];
  if (!r.loose) return;
  BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  bi.SetMotionType(r.id, EMotionType::Static, EActivation::DontActivate);
  bi.SetObjectLayer(r.id, Layers::MOVING);
  bi.SetPositionAndRotation(r.id, r.rest, r.restQ, EActivation::DontActivate);
  r.loose = false; r.pending = false;
  bi.SetUserData(r.id, crashTag(T_BRK, r.mass < 70 ? 1 : 0, id));
}
void Physics::pushBreakable(int id, float dvx, float dvy, float dvz, float dwx, float dwy, float dwz, bool set) {
  if (id < 0 || id >= int(d->brks.size()) || !d->brks[size_t(id)].loose) return;
  BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  BodyID b = d->brks[size_t(id)].id;
  bi.ActivateBody(b);
  if (set) bi.SetLinearAndAngularVelocity(b, Vec3(dvx, dvy, dvz), bi.GetAngularVelocity(b) + Vec3(dwx, dwy, dwz));
  else bi.SetLinearAndAngularVelocity(b, bi.GetLinearVelocity(b) + Vec3(dvx, dvy, dvz), bi.GetAngularVelocity(b) + Vec3(dwx, dwy, dwz));
}
void Physics::passBreakable(int id, bool pass) {
  if (id < 0 || id >= int(d->brks.size())) return;
  d->sys.GetBodyInterfaceNoLock().SetUserData(d->brks[size_t(id)].id, crashTag(T_BRK, pass || d->brks[size_t(id)].mass < 70 ? 1 : 0, id));
}
void Physics::restBreakable(int id) {
  if (id < 0 || id >= int(d->brks.size()) || !d->brks[size_t(id)].loose) return;
  d->sys.GetBodyInterfaceNoLock().DeactivateBody(d->brks[size_t(id)].id);
}

// ------------------------------------------------------------------ vehicles
int Physics::addVehicle(float hx, float hy, float hz, float mass, float axle, bool bike) {
  int idx = int(d->vehs.size());
  float comH = bike ? hy : std::min(hy, 0.2f + 0.42f * hy);
  RefConst<Shape> shape = OffsetCenterOfMassShapeSettings(Vec3(0, comH - hy, 0), new BoxShape(Vec3(hx, hy, hz), std::min(0.05f, std::min(hx, hy) * 0.4f))).Create().Get();
  BodyCreationSettings bs(shape, RVec3(0, -100 - 4.f * idx, 0), Quat::sIdentity(), EMotionType::Kinematic, Layers::MOVING);
  bs.mAllowDynamicOrKinematic = true;
  bs.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia; bs.mMassPropertiesOverride.mMass = mass;
  bs.mFriction = bike ? 0.5f : 0.02f;   // (a car's grip on the road is its tyres: crashPre; the low figure is body against body, paint on paint)
  bs.mRestitution = 0.1f; bs.mLinearDamping = 0.03f; bs.mAngularDamping = bike ? 0.4f : 0.35f;
  bs.mUserData = crashTag(T_VEH, V_AI, idx);
  BodyID id = d->sys.GetBodyInterfaceNoLock().CreateAndAddBody(bs, EActivation::DontActivate);
  if (id.IsInvalid()) return -1;
  d->vehs.emplace_back();
  VehRec &r = d->vehs.back();
  r.id = id; r.mass = mass; r.hx = hx; r.hy = hy; r.hz = hz; r.axle = axle; r.bike = bike; r.comH = comH;
  return idx;
}
static void vehState(BodyInterface &bi, VehRec &r, int idx, int state) { r.state = state; bi.SetUserData(r.id, crashTag(T_VEH, state, idx)); }
void Physics::vehiclePose(int id, float x, float y, float z, float yaw, float vx, float vz, float wy, float dt, bool armed) {
  if (id < 0 || id >= int(d->vehs.size())) return;
  VehRec &r = d->vehs[size_t(id)];
  if (r.state >= V_FREE) return;
  BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  RVec3 p(x, y + r.hy + 0.03f, z); Quat q = Quat::sRotation(Vec3::sAxisY(), yaw);
  if (armed && r.state == V_AI) { bi.SetMotionType(r.id, EMotionType::Dynamic, EActivation::Activate); vehState(bi, r, id, V_ARMED); r.contactT = 0; }
  else if (!armed && r.state == V_ARMED) { bi.SetMotionType(r.id, EMotionType::Kinematic, EActivation::Activate); vehState(bi, r, id, V_AI); }
  if (r.state == V_ARMED) {
    bi.SetPositionAndRotation(r.id, p, q, EActivation::Activate);
    r.setV = Vec3(vx, 0, vz); r.setW = wy;
    bi.SetLinearAndAngularVelocity(r.id, r.setV, Vec3(0, wy, 0));
  } else if ((bi.GetPosition(r.id) - p).LengthSq() > 25.f * 25.f) { bi.SetPositionAndRotation(r.id, p, q, EActivation::Activate); bi.SetLinearAndAngularVelocity(r.id, Vec3::sZero(), Vec3::sZero()); }
  else bi.MoveKinematic(r.id, p, q, std::max(dt, 1e-3f));
}
void Physics::vehiclePark(int id, float x, float y, float z, float yaw) {
  if (id < 0 || id >= int(d->vehs.size())) return;
  VehRec &r = d->vehs[size_t(id)];
  BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  bi.SetMotionType(r.id, EMotionType::Dynamic, EActivation::DontActivate);
  bi.SetPositionAndRotation(r.id, RVec3(x, y + r.hy + 0.01f, z), Quat::sRotation(Vec3::sAxisY(), yaw), EActivation::DontActivate);
  bi.SetLinearAndAngularVelocity(r.id, Vec3::sZero(), Vec3::sZero());
  bi.DeactivateBody(r.id);
  vehState(bi, r, id, V_PARKED); r.hit = 0; r.prevV = Vec3::sZero();
}
bool Physics::vehicleFree(int id) const { return id >= 0 && id < int(d->vehs.size()) && d->vehs[size_t(id)].state >= V_FREE; }
bool Physics::vehicle(int id, float m[16], float v[3], bool &awake) const {
  if (id < 0 || id >= int(d->vehs.size()) || d->vehs[size_t(id)].state < V_FREE) return false;
  const VehRec &r = d->vehs[size_t(id)];
  const BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  toFloats(bi.GetWorldTransform(r.id) * RMat44::sTranslation(Vec3(0, -r.hy, 0)), m);
  awake = r.state != V_FROZEN && bi.IsActive(r.id);
  Vec3 lv = awake ? bi.GetLinearVelocity(r.id) : Vec3::sZero();
  v[0] = lv.GetX(); v[1] = lv.GetY(); v[2] = lv.GetZ();
  return true;
}
void Physics::vehicleRelease(int id) {
  if (id < 0 || id >= int(d->vehs.size())) return;
  VehRec &r = d->vehs[size_t(id)];
  BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  bi.SetMotionType(r.id, EMotionType::Kinematic, EActivation::Activate);
  bi.SetPositionAndRotation(r.id, RVec3(0, -100 - 4.f * id, 0), Quat::sIdentity(), EActivation::Activate);
  bi.SetLinearAndAngularVelocity(r.id, Vec3::sZero(), Vec3::sZero());
  vehState(bi, r, id, V_AI); r.hit = 0;
}
void Physics::vehicleFreeze(int id) {
  if (id < 0 || id >= int(d->vehs.size()) || d->vehs[size_t(id)].state != V_FREE) return;
  VehRec &r = d->vehs[size_t(id)];
  BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  bi.SetMotionType(r.id, EMotionType::Static, EActivation::DontActivate);
  vehState(bi, r, id, V_FROZEN);
}
int Physics::addRagdoll(float hx, float hy, float hz, float x, float y, float z, float yaw, float mass) {
  int id = addBox(hx, hy, hz, x, y, z, yaw, mass);
  if (id >= 0) { BodyInterface &bi = d->sys.GetBodyInterfaceNoLock(); bi.SetUserData(d->boxes[size_t(id)], crashTag(T_RAG, 0, id)); bi.SetFriction(d->boxes[size_t(id)], 0.8f); bi.SetRestitution(d->boxes[size_t(id)], 0.05f); }
  return id;
}
void Physics::carImpulse(float dvx, float dvy, float dvz) {
  if (!d->carBody) return;
  Vec3 v = d->carBody->GetLinearVelocity() + Vec3(dvx, dvy, dvz);
  d->sys.GetBodyInterfaceNoLock().SetLinearVelocity(d->carBody->GetID(), v);
  d->lastVel += Vec3(dvx, dvy, dvz);
}
std::vector<Physics::Event> Physics::takeEvents() { std::vector<Event> e; e.swap(d->events); return e; }
Physics::Stats Physics::stats() const {
  Stats s; s.active = int(d->sys.GetNumActiveBodies(EBodyType::RigidBody)); s.bodies = int(d->sys.GetNumBodies());
  s.stepMs = d->stepMs; s.avgMs = d->stepN ? float(d->stepSum / double(d->stepN)) : 0; s.maxMs = d->stepMax;
  return s;
}

// before the step: the tyres of every vehicle that is loose
void Physics::Impl::crashPre(float dt) {
  Impl *d = this;
  if (d->worldDirty) { d->worldDirty = false; d->sys.OptimizeBroadPhase(); }
  BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  for (size_t i = 0; i < d->vehs.size(); i++) {
    VehRec &r = d->vehs[i];
    if ((r.state != V_FREE && r.state != V_PARKED) || !bi.IsActive(r.id)) continue;
    Quat q = bi.GetRotation(r.id);
    Vec3 up = q * Vec3::sAxisY(), fw = q * Vec3::sAxisZ(), v = bi.GetLinearVelocity(r.id);
    r.prevV = v;
    if (r.bike) continue;   // (a fallen scooter slides on its side: plain friction does it)
    RVec3 com = bi.GetCenterOfMassPosition(r.id);
    float N = r.mass * 9.81f * dt;
    if (up.GetY() < 0.55f) {   // on its side or its roof: bodywork scraping along the road
      Vec3 vh(v.GetX(), 0, v.GetZ()); float sp = vh.Length();
      if (sp > 0.02f) bi.AddImpulse(r.id, vh * (-std::min(sp * r.mass, 0.55f * N) / sp));
      continue;
    }
    Vec3 fh(fw.GetX(), 0, fw.GetZ()), rh(fw.GetZ(), 0, -fw.GetX());
    float fl = fh.Length(); if (fl < 1e-3f) continue;
    fh /= fl; rh /= fl;
    for (float s : {1.f, -1.f}) {
      RVec3 p = com + fw * (s * r.axle) - up * (r.comH * 0.5f);
      Vec3 vp = bi.GetPointVelocity(r.id, p);
      float vl = vp.Dot(rh), vf = vp.Dot(fh);
      // sideways the tyres hold on hard; along the car they are braked wheels (a driver stands on the pedal after a shunt)
      float jl = -std::copysign(std::min(std::fabs(vl) * r.mass * 0.25f, 0.9f * 0.5f * N), vl), jf = -std::copysign(std::min(std::fabs(vf) * r.mass * 0.25f, 0.55f * 0.5f * N), vf);
      bi.AddImpulse(r.id, rh * jl + fh * jf, p);
    }
  }
}

// after the step: what gave way, what was struck
void Physics::Impl::crashPost(float dt) {
  Impl *d = this;
  BodyInterface &bi = d->sys.GetBodyInterfaceNoLock();
  std::vector<BreakHit> hits;
  { std::lock_guard<std::mutex> l(d->contacts.mx); hits.swap(d->contacts.hits); }
  for (auto &h : hits) {
    BrkRec &r = d->brks[size_t(h.idx)];
    if (r.loose) continue;
    r.loose = true;
    bi.SetMotionType(r.id, EMotionType::Dynamic, EActivation::Activate);
    bi.SetObjectLayer(r.id, Layers::PROP);
    // thrown by the blow: the point that was struck leaves at (a share of) the speed of what struck it; the rest follows from where
    // on the piece that point is: a post hit at the foot goes over, a rail hit at one end swings round
    Vec3 hv(h.vel.GetX(), 0, h.vel.GetZ()); float sp = hv.Length();
    if (sp > 0.3f) {
      RVec3 com = bi.GetCenterOfMassPosition(r.id);
      Vec3 hd = hv / sp, sideways(hd.GetZ(), 0, -hd.GetX());
      // a little up, and off to the side of the car's nose it stands on (so that it leaves the car's path instead of riding along)
      float lat = Vec3(com - bi.GetCenterOfMassPosition(h.by)).Dot(sideways);
      Vec3 dir = (hd + Vec3(0, 0.22f, 0) + sideways * std::min(0.45f, std::max(-0.45f, lat * 0.5f))).Normalized();
      RVec3 point = h.point;
      { float base = float(r.rest.GetY()) - 0.5f * float(bi.GetShape(r.id)->GetLocalBounds().GetSize().GetY()); if (float(point.GetY()) > base + 0.5f) point = RVec3(point.GetX(), base + 0.5f, point.GetZ()); }   // (a bumper strikes low: a tall thing goes over, it is not pushed along upright)
      Vec3 rr = Vec3(point - com);
      Mat44 invI = bi.GetInverseInertia(r.id);
      float w = 1.f / r.mass + (invI.Multiply3x3(rr.Cross(dir))).Cross(rr).Dot(dir);
      float J = std::min(r.give * sp / std::max(w, 1e-6f), r.mass * sp * 0.9f);
      bi.AddImpulse(r.id, dir * J, point);
      Vec3 av = bi.GetAngularVelocity(r.id); float al = av.Length();
      const float maxW = 7.f;
      if (al > maxW) bi.SetAngularVelocity(r.id, av * (maxW / al));
      // what the piece took, the vehicle lost (as a push through its middle: it is slowed a little, never turned)
      if (d->carBody && h.by == d->carBody->GetID()) { Vec3 dv = hv * (-J / (sp * d->setup.mass)); bi.SetLinearVelocity(h.by, d->carBody->GetLinearVelocity() + dv); }
      else if (bi.GetMotionType(h.by) == EMotionType::Dynamic) bi.AddImpulse(h.by, hv * (-J / sp));
    }
    Physics::Event e{}; e.kind = 0; e.id = h.idx;
    e.p[0] = float(h.point.GetX()); e.p[1] = float(h.point.GetY()); e.p[2] = float(h.point.GetZ()); e.v[0] = h.vel.GetX(); e.v[1] = h.vel.GetY(); e.v[2] = h.vel.GetZ(); e.power = sp;
    d->events.push_back(e);
  }
  for (size_t i = 0; i < d->vehs.size(); i++) {
    VehRec &r = d->vehs[i];
    int hit = r.hit.exchange(0);
    if (r.state == V_ARMED) r.contactT = hit ? r.contactT + dt : 0;
    if (!hit || r.state == V_FROZEN) continue;
    Vec3 v = bi.GetLinearVelocity(r.id), dv = v - (r.state == V_FREE ? r.prevV : r.setV);
    float dvh = std::hypot(dv.GetX(), dv.GetZ());
    Physics::Event e{}; e.id = int(i); e.power = dvh;
    { std::lock_guard<std::mutex> l(d->contacts.mx); e.p[0] = r.cp[0]; e.p[1] = r.cp[1]; e.p[2] = r.cp[2]; }
    e.v[0] = v.GetX(); e.v[1] = v.GetY(); e.v[2] = v.GetZ();
    if (r.state == V_PARKED) { vehState(bi, r, int(i), V_FREE); e.kind = dvh > 0.25f ? 1 : 2; }
    else if (r.state == V_AI) { bi.SetMotionType(r.id, EMotionType::Dynamic, EActivation::Activate); vehState(bi, r, int(i), V_FREE); r.prevV = v; e.kind = 1; }   // (caught unarmed: it was a wall for one step, never again)
    else if (r.state == V_ARMED) {
      // a rub leaves its driver in charge; a real knock (or being leant on) takes the vehicle out of his hands
      if (dvh > 0.45f || std::fabs(bi.GetAngularVelocity(r.id).GetY() - r.setW) > 0.5f || r.contactT > 0.35f) { vehState(bi, r, int(i), V_FREE); r.prevV = v; e.kind = 1; }
      else e.kind = 2;
    } else e.kind = hit == 2 ? (dvh > 0.25f ? 1 : 2) : -1;
    if (e.kind == 1 && r.bike && r.state == V_FREE) {   // two wheels do not stay up after a knock: over it goes, away from the blow
      Quat q = bi.GetRotation(r.id); Vec3 fw = q * Vec3::sAxisZ(), rt = q * Vec3::sAxisX();
      float side = Vec3(e.p[0] - float(bi.GetPosition(r.id).GetX()), 0, e.p[2] - float(bi.GetPosition(r.id).GetZ())).Dot(rt) > 0 ? -1.f : 1.f;
      bi.SetAngularVelocity(r.id, bi.GetAngularVelocity(r.id) + fw * (-side * 5.5f) + Vec3(0, side * 2.0f, 0));
      bi.SetLinearVelocity(r.id, bi.GetLinearVelocity(r.id) + rt * (side * 3.0f) + Vec3(0, 0.8f, 0));
    }
    if (e.kind >= 0) d->events.push_back(e);
  }
}
#endif
