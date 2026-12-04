#include "physics.h"
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <thread>
#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>

using namespace JPH;

namespace {
namespace Layers { constexpr ObjectLayer STATIC = 0, MOVING = 1, PROP = 2, WHEEL = 3, COUNT = 4; }   // PROP: loose street furniture (the car goes through it like a real car through a cone). WHEEL: what the tyres feel, which is the ground only
namespace BP { constexpr BroadPhaseLayer STATIC(0), MOVING(1); constexpr uint COUNT = 2; }
struct BPInterface final : BroadPhaseLayerInterface {
  uint GetNumBroadPhaseLayers() const override { return BP::COUNT; }
  BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer l) const override { return l == Layers::STATIC ? BP::STATIC : BP::MOVING; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char *GetBroadPhaseLayerName(BroadPhaseLayer) const override { return "layer"; }
#endif
};
struct ObjVsBP final : ObjectVsBroadPhaseLayerFilter {
  bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == Layers::WHEEL ? b == BP::STATIC : a != Layers::STATIC || b == BP::MOVING; }
};
struct ObjVsObj final : ObjectLayerPairFilter {
  bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { if (a == Layers::WHEEL || b == Layers::WHEEL) return a == Layers::STATIC || b == Layers::STATIC; return a != Layers::STATIC || b != Layers::STATIC; }
};
void trace(const char *fmt, ...) { va_list l; va_start(l, fmt); vfprintf(stderr, fmt, l); va_end(l); fputc('\n', stderr); }
void toFloats(RMat44Arg m, float out[16]) { for (int c = 0; c < 4; c++) { Vec4 v = m.GetColumn4(c); out[c * 4] = v.GetX(); out[c * 4 + 1] = v.GetY(); out[c * 4 + 2] = v.GetZ(); out[c * 4 + 3] = v.GetW(); } }
const float BODY_H = 0.30f;      // half height of the car's collision box
const float BODY_Y = 0.64f;      // height of its centre above the road when the car sits at rest
}  // namespace

// The contact listener (loose props weigh nothing next to a car; furniture that gives way; vehicles that are struck) is in physics_crash.inc
#define CRASH_PART 1
#include "physics_crash.inc"
#undef CRASH_PART
struct Physics::Impl {
  BPInterface bpi; ObjVsBP ovb; ObjVsObj ovo; CrashContacts contacts;
  std::unique_ptr<TempAllocatorImpl> temp;
  std::unique_ptr<JobSystemThreadPool> jobs;
  PhysicsSystem sys;
  Body *carBody = nullptr;
  Ref<VehicleConstraint> vehicle;
  PhysCarSetup setup;
  std::vector<BodyID> boxes, obstacles;
  std::vector<char> boxMoved;
  float fwd = 0, right = 0, brake = 0, hand = 0, impact = 0, rearBoost = 1, yawDampK = 0, surf[4] = {1, 1, 1, 1};
  float carveX = 0, carveZ = 0;
  bool manual = false; int shiftReq = 0; float pedal = 0, shiftT = 0, relT = 0, latT = 0;
  Vec3 lastVel = Vec3::sZero();
  LinearCurve latCurve[4], longCurve[4]; float gripScale = 1, boost = 0;   // the tyres as built (tyreGrip scales them), and the turbo's boost
  // crashes (physics_crash.inc)
  std::deque<BrkRec> brks; std::deque<VehRec> vehs; std::vector<Physics::Event> events; bool worldDirty = false;
  float stepMs = 0, stepMax = 0; double stepSum = 0; long stepN = 0;
  void crashPre(float dt); void crashPost(float dt);
};

Physics::Physics() : d(new Impl) {
  static bool once = false;   // Jolt's allocator, factory and type tables are process-wide: set up one time only
  if (!once) { once = true; RegisterDefaultAllocator(); Trace = trace; Factory::sInstance = new Factory(); RegisterTypes(); }
  d->temp = std::make_unique<TempAllocatorImpl>(48 * 1024 * 1024);
  d->jobs = std::make_unique<JobSystemThreadPool>(cMaxPhysicsJobs, cMaxPhysicsBarriers, int(std::min(6u, std::thread::hardware_concurrency() > 2 ? std::thread::hardware_concurrency() - 2 : 1u)));
  d->sys.Init(40000, 0, 24000, 12000, d->bpi, d->ovb, d->ovo);
  d->contacts.car = &d->carBody; d->contacts.brks = &d->brks; d->contacts.vehs = &d->vehs; d->sys.SetContactListener(&d->contacts);
}
Physics::~Physics() {
  // the physics system only holds raw pointers to the vehicle: unhook it before either goes away
  BodyInterface &bi = d->sys.GetBodyInterface();
  if (d->vehicle) { d->sys.RemoveStepListener(d->vehicle.GetPtr()); d->sys.RemoveConstraint(d->vehicle.GetPtr()); d->vehicle = nullptr; }
  if (d->carBody) { bi.RemoveBody(d->carBody->GetID()); bi.DestroyBody(d->carBody->GetID()); d->carBody = nullptr; }
}

void Physics::buildWorld(const std::vector<float> &heights, int n, float x0, float z0, float cell, const std::vector<PhysBox> &solids) {
  BodyInterface &bi = d->sys.GetBodyInterface();
  {
    HeightFieldShapeSettings hs(heights.data(), Vec3(x0, 0, z0), Vec3(cell, 1, cell), uint32(n));
    hs.mBlockSize = 4;
    auto res = hs.Create();
    if (res.HasError()) { fprintf(stderr, "physics: ground: %s\n", res.GetError().c_str()); return; }
    BodyCreationSettings bs(res.Get(), RVec3::sZero(), Quat::sIdentity(), EMotionType::Static, Layers::STATIC);
    bs.mFriction = 1.0f;
    bi.CreateAndAddBody(bs, EActivation::DontActivate);
  }
  if (getenv("NS_SKIDPAD")) {
    BodyCreationSettings bs(new BoxShape(Vec3(4000, 0.5f, 4000)), RVec3(0, 399.5f, 0), Quat::sIdentity(), EMotionType::Static, Layers::STATIC);
    bs.mFriction = 1.0f; bi.CreateAndAddBody(bs, EActivation::DontActivate);
  }
  if (!solids.empty()) {
    StaticCompoundShapeSettings cs;
    for (auto &b : solids) cs.AddShape(Vec3(b.x, b.y, b.z), Quat::sIdentity(), new BoxShape(Vec3(std::max(0.06f, b.hx), std::max(0.06f, b.hy), std::max(0.06f, b.hz)), 0.02f));
    auto res = cs.Create();
    if (res.HasError()) { fprintf(stderr, "physics: buildings: %s\n", res.GetError().c_str()); return; }
    BodyCreationSettings bs(res.Get(), RVec3::sZero(), Quat::sIdentity(), EMotionType::Static, Layers::STATIC);
    bs.mFriction = 0.35f; bs.mRestitution = 0.12f;
    bi.CreateAndAddBody(bs, EActivation::DontActivate);
  }
  d->sys.OptimizeBroadPhase();
}

void Physics::createCar(const PhysCarSetup &s, float x, float y, float z, float yaw) {
  BodyInterface &bi = d->sys.GetBodyInterface();
  if (d->vehicle) { d->sys.RemoveStepListener(d->vehicle); d->sys.RemoveConstraint(d->vehicle); d->vehicle = nullptr; }
  if (d->carBody) { bi.RemoveBody(d->carBody->GetID()); bi.DestroyBody(d->carBody->GetID()); d->carBody = nullptr; }
  d->setup = s;
  // bodywork: a low box with its weight carried low down, like a real car
  RefConst<Shape> shape = OffsetCenterOfMassShapeSettings(Vec3(0, s.comH - BODY_Y, 0), new BoxShape(Vec3(s.W * 0.5f, BODY_H, s.L * 0.47f))).Create().Get();
  BodyCreationSettings bs(shape, RVec3(x, y + BODY_Y, z), Quat::sRotation(Vec3::sAxisY(), yaw), EMotionType::Dynamic, Layers::MOVING);
  bs.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
  bs.mMassPropertiesOverride.mMass = s.mass;
  bs.mFriction = 0.35f; bs.mRestitution = 0.08f; bs.mLinearDamping = 0; bs.mAngularDamping = 0.25f; bs.mAllowSleeping = false;
  bs.mMotionQuality = EMotionQuality::LinearCast;   // never tunnels through a wall at speed
  d->carBody = bi.CreateBody(bs);
  if (!d->carBody) { fprintf(stderr, "physics: no room for the car body\n"); return; }
  bi.AddBody(d->carBody->GetID(), EActivation::Activate);

  VehicleConstraintSettings vs;
  vs.mMaxPitchRollAngle = DegreesToRadians(62.0f);
  const float susMin = 0.05f, susMax = susMin + s.travel;
  for (int i = 0; i < 4; i++) {
    bool front = i < 2; float sx = (i & 1) ? 1.f : -1.f;
    float f = front ? s.suspFreqF : s.suspFreqR, sag = 9.81f / ((6.2832f * f) * (6.2832f * f)) * 1.0f;
    float rest = std::min(susMax - 0.02f, std::max(susMin + 0.02f, susMax - sag));   // spring length with the car's weight on it
    WheelSettingsWV *w = new WheelSettingsWV;
    w->mPosition = Vec3(sx * s.track, s.wheelR - BODY_Y + rest, front ? s.zF : s.zR);
    w->mSuspensionDirection = Vec3(0, -1, 0); w->mSteeringAxis = Vec3(0, 1, 0); w->mWheelUp = Vec3(0, 1, 0); w->mWheelForward = Vec3(0, 0, 1);
    w->mSuspensionMinLength = susMin; w->mSuspensionMaxLength = susMax;
    w->mSuspensionSpring.mFrequency = f; w->mSuspensionSpring.mDamping = s.suspDamp;
    w->mRadius = s.wheelR; w->mWidth = s.wheelW;
    w->mMaxSteerAngle = front ? s.maxSteer : 0;
    w->mMaxBrakeTorque = s.brakeTorque * (front ? s.frontBrake : 1 - s.frontBrake);
    w->mMaxHandBrakeTorque = front ? 0 : s.handbrakeTorque;
    // tyres: grip builds quickly with slip angle, peaks, then falls away as the tyre lets go. The rears fall further, so the tail can be hung out and held.
    float g = front ? s.gripF : s.gripR;
    w->mLateralFriction.Clear();
    w->mLateralFriction.AddPoint(0, 0); w->mLateralFriction.AddPoint(4, 1.32f * g); w->mLateralFriction.AddPoint(12, 1.18f * g); w->mLateralFriction.AddPoint(30, (front ? 1.05f : 1.0f) * g); w->mLateralFriction.AddPoint(90, (front ? 0.95f : 0.92f) * g);
    w->mLongitudinalFriction.Clear();
    w->mLongitudinalFriction.AddPoint(0, 0); w->mLongitudinalFriction.AddPoint(0.07f, 1.3f); w->mLongitudinalFriction.AddPoint(0.25f, 1.2f); w->mLongitudinalFriction.AddPoint(1.0f, 1.08f);   // (past the peak it falls gently: the anti-lock brakes and a careful foot are in the curve)
    vs.mWheels.push_back(w);
  }
  WheeledVehicleControllerSettings *c = new WheeledVehicleControllerSettings;
  vs.mController = c;
  c->mEngine.mMaxTorque = s.torque; c->mEngine.mMinRPM = 950; c->mEngine.mMaxRPM = s.maxRPM; c->mEngine.mInertia = 0.28f;
  c->mTransmission.mMode = ETransmissionMode::Manual;   // the gearbox is ours (see step): the library's automatic keeps the engine pushing against the brakes
  c->mTransmission.mGearRatios = {3.2f, 2.05f, 1.45f, 1.1f, 0.87f, 0.7f};
  c->mTransmission.mShiftUpRPM = s.maxRPM * 0.9f; c->mTransmission.mShiftDownRPM = s.maxRPM * 0.42f;
  c->mTransmission.mSwitchTime = 0.14f; c->mTransmission.mClutchReleaseTime = 0.1f; c->mTransmission.mSwitchLatency = 0.25f;
  c->mDifferentials.resize(s.awd ? 2 : 1);
  c->mDifferentials[0].mLeftWheel = s.awd ? 0 : 2; c->mDifferentials[0].mRightWheel = s.awd ? 1 : 3;
  c->mDifferentials[0].mDifferentialRatio = 3.9f; c->mDifferentials[0].mLimitedSlipRatio = 1.5f;
  if (s.awd) {
    c->mDifferentials[1] = c->mDifferentials[0]; c->mDifferentials[1].mLeftWheel = 2; c->mDifferentials[1].mRightWheel = 3;
    c->mDifferentials[0].mEngineTorqueRatio = 0.38f; c->mDifferentials[1].mEngineTorqueRatio = 0.62f;
  }
  {   // the garage's tuning, on top of the standard car
    for (size_t g = 0; g < c->mTransmission.mGearRatios.size(); g++) c->mTransmission.mGearRatios[g] *= s.gearScale[std::min(g, size_t(5))];
    for (auto &df : c->mDifferentials) { df.mDifferentialRatio *= s.finalDrive; if (s.diffSlip > 0) df.mLimitedSlipRatio = s.diffSlip; }
    for (size_t i = 0; i < vs.mWheels.size(); i++) { WheelSettingsWV *w = static_cast<WheelSettingsWV *>(vs.mWheels[i].GetPtr()); w->mMaxBrakeTorque *= i < 2 ? s.brakeF : s.brakeR; w->mPosition += Vec3(0, s.rideDrop, 0); }
  }
  vs.mAntiRollBars.resize(2);
  vs.mAntiRollBars[0].mLeftWheel = 0; vs.mAntiRollBars[0].mRightWheel = 1; vs.mAntiRollBars[0].mStiffness = s.antiRoll;
  vs.mAntiRollBars[1].mLeftWheel = 2; vs.mAntiRollBars[1].mRightWheel = 3; vs.mAntiRollBars[1].mStiffness = s.antiRoll * 0.8f;
  d->vehicle = new VehicleConstraint(*d->carBody, vs);
  {
    // A tyre has one budget of grip. A rear wheel that is locked by the handbrake, or spun up by the engine, has little left
    // for holding the car sideways: that is what lets the tail be thrown out and kept out on the throttle.
    float hb = s.hbGrip, pw = s.powerGrip; const float *boost = &d->rearBoost, *hand = &d->hand, *surf = d->surf;
    static_cast<WheeledVehicleController *>(d->vehicle->GetController())->SetTireMaxImpulseCallback(
        [hb, pw, boost, hand, surf](uint wheel, float &outLong, float &outLat, float susp, float longF, float latF, float longSlip, float, float) {
          float sg = surf[wheel & 3]; outLong = longF * susp * sg * (wheel >= 2 && *hand > 0.5f ? 0.42f : 1.f);   // (a handbrake turn is for swinging the tail, not for stopping: locked rear tyres drag the car down gently)
          float sl = std::min(1.f, std::fabs(longSlip)), t = std::min(1.f, std::max(0.f, (sl - 0.12f) / 0.5f));
          t = t * t * (3 - 2 * t);
          float floor = wheel >= 2 ? (*hand > 0.5f ? hb : pw) : 0.8f;   // (Jolt reports slip without a sign, so locked versus spinning is told from the handbrake)
          outLat = latF * susp * sg * (1 - (1 - floor) * t) * (wheel >= 2 ? *boost : 1.f);
        });
  }
  d->vehicle->SetVehicleCollisionTester(new VehicleCollisionTesterCastCylinder(Layers::WHEEL, 0.05f));
  d->sys.AddConstraint(d->vehicle);
  d->sys.AddStepListener(d->vehicle);
  d->lastVel = Vec3::sZero();
  for (uint i = 0; i < 4; i++) { const WheelSettingsWV *w = static_cast<const WheelSettingsWV *>(d->vehicle->GetWheel(i)->GetSettings()); d->latCurve[i] = w->mLateralFriction; d->longCurve[i] = w->mLongitudinalFriction; }
  d->gripScale = 1; d->boost = 0;
}
void Physics::tyreGrip(float scale) {
  if (!d->vehicle || std::fabs(scale - d->gripScale) < 0.002f) return;
  d->gripScale = scale;
  for (uint i = 0; i < 4; i++) {
    WheelSettingsWV *w = const_cast<WheelSettingsWV *>(static_cast<const WheelSettingsWV *>(d->vehicle->GetWheel(i)->GetSettings()));
    w->mLateralFriction = d->latCurve[i]; w->mLongitudinalFriction = d->longCurve[i];
    for (auto &p : w->mLateralFriction.mPoints) p.mY *= scale;
    for (auto &p : w->mLongitudinalFriction.mPoints) p.mY *= scale;
  }
}
void Physics::placeCar(float x, float y, float z, float yaw) {
  if (!d->carBody) return;
  BodyInterface &bi = d->sys.GetBodyInterface();
  bi.SetPositionAndRotation(d->carBody->GetID(), RVec3(x, y + BODY_Y + 0.15f, z), Quat::sRotation(Vec3::sAxisY(), yaw), EActivation::Activate);
  bi.SetLinearAndAngularVelocity(d->carBody->GetID(), Vec3::sZero(), Vec3::sZero());
  d->lastVel = Vec3::sZero();
  if (d->vehicle) for (uint i = 0; i < 4; i++) d->vehicle->GetWheel(i)->SetAngularVelocity(0);
}
void Physics::rearGrip(float scale) { d->rearBoost = scale; }
void Physics::surface(const float g[4]) { for (int i = 0; i < 4; i++) d->surf[i] = g[i]; }
void Physics::yawDamp(float perSecond) { d->yawDampK = perSecond; }
void Physics::carve(float ax, float az) { d->carveX = ax; d->carveZ = az; }
void Physics::gearbox(bool manual, int shift, float clutchPedal) { d->manual = manual; if (shift) d->shiftReq = shift; d->pedal = std::min(1.f, std::max(0.f, clutchPedal)); }
void Physics::drive(float forward, float right, float brake, float handbrake) { d->fwd = forward; d->right = right; d->brake = brake; d->hand = handbrake; }

int Physics::addBox(float hx, float hy, float hz, float x, float y, float z, float yaw, float mass) {
  BodyCreationSettings bs(new BoxShape(Vec3(hx, hy, hz), std::min(0.03f, std::min(hx, std::min(hy, hz)) * 0.5f)), RVec3(x, y, z), Quat::sRotation(Vec3::sAxisY(), yaw), EMotionType::Dynamic, Layers::PROP);
  bs.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia; bs.mMassPropertiesOverride.mMass = mass;
  bs.mFriction = 0.6f; bs.mRestitution = 0.25f; bs.mAngularDamping = 0.2f;
  BodyID id = d->sys.GetBodyInterface().CreateAndAddBody(bs, EActivation::DontActivate);
  if (id.IsInvalid()) return -1;
  d->boxes.push_back(id); d->boxMoved.push_back(0);
  return int(d->boxes.size()) - 1;
}
int Physics::addPost(float hx, float hy, float hz, float x, float y, float z, float yaw, float mass) {
  BodyCreationSettings bs(new BoxShape(Vec3(hx, hy, hz), 0.03f), RVec3(x, y, z), Quat::sRotation(Vec3::sAxisY(), yaw), EMotionType::Static, Layers::MOVING);
  bs.mAllowDynamicOrKinematic = true;
  bs.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia; bs.mMassPropertiesOverride.mMass = mass;
  bs.mFriction = 0.5f; bs.mRestitution = 0.15f; bs.mAngularDamping = 0.15f;
  BodyID id = d->sys.GetBodyInterface().CreateAndAddBody(bs, EActivation::DontActivate);
  if (id.IsInvalid()) return -1;
  d->boxes.push_back(id); d->boxMoved.push_back(0);
  return int(d->boxes.size()) - 1;
}
void Physics::snap(int id, float vx, float vy, float vz, float wx, float wy, float wz) {
  if (id < 0 || id >= int(d->boxes.size()) || d->boxes[size_t(id)].IsInvalid()) return;
  BodyInterface &bi = d->sys.GetBodyInterface();
  bi.SetMotionType(d->boxes[size_t(id)], EMotionType::Dynamic, EActivation::Activate);
  bi.SetLinearAndAngularVelocity(d->boxes[size_t(id)], Vec3(vx, vy, vz), Vec3(wx, wy, wz));
  d->boxMoved[size_t(id)] = 1;
}
bool Physics::box(int id, float m[16], float &speed) const {
  if (id < 0 || id >= int(d->boxes.size()) || d->boxes[size_t(id)].IsInvalid()) return false;
  const BodyInterface &bi = d->sys.GetBodyInterface();
  bool active = bi.IsActive(d->boxes[size_t(id)]);
  if (active) d->boxMoved[size_t(id)] = 1;
  if (!d->boxMoved[size_t(id)]) return false;
  toFloats(bi.GetWorldTransform(d->boxes[size_t(id)]), m);
  speed = active ? bi.GetLinearVelocity(d->boxes[size_t(id)]).Length() : 0;
  return true;
}
void Physics::kick(int id, float vx, float vy, float vz, float wx, float wy, float wz) {
  if (id < 0 || id >= int(d->boxes.size()) || d->boxes[size_t(id)].IsInvalid()) return;
  BodyInterface &bi = d->sys.GetBodyInterface();
  bi.ActivateBody(d->boxes[size_t(id)]);
  bi.SetLinearAndAngularVelocity(d->boxes[size_t(id)], Vec3(vx, vy, vz), Vec3(wx, wy, wz));
  d->boxMoved[size_t(id)] = 1;
}
void Physics::removeBox(int id) {
  if (id < 0 || id >= int(d->boxes.size()) || d->boxes[size_t(id)].IsInvalid()) return;
  BodyInterface &bi = d->sys.GetBodyInterface();
  bi.RemoveBody(d->boxes[size_t(id)]); bi.DestroyBody(d->boxes[size_t(id)]);
  d->boxes[size_t(id)] = BodyID();
}
int Physics::addObstacle(float hx, float hy, float hz) {
  BodyCreationSettings bs(new BoxShape(Vec3(hx, hy, hz)), RVec3(0, -100, 0), Quat::sIdentity(), EMotionType::Kinematic, Layers::MOVING);
  bs.mFriction = 0.3f; bs.mRestitution = 0.1f;
  d->obstacles.push_back(d->sys.GetBodyInterface().CreateAndAddBody(bs, EActivation::Activate));
  return int(d->obstacles.size()) - 1;
}
void Physics::moveObstacle(int id, float x, float y, float z, float yaw, float dt) {
  if (id < 0 || id >= int(d->obstacles.size()) || d->obstacles[size_t(id)].IsInvalid()) return;
  BodyInterface &bi = d->sys.GetBodyInterface();
  RVec3 p(x, y, z); Quat q = Quat::sRotation(Vec3::sAxisY(), yaw);
  if ((bi.GetPosition(d->obstacles[size_t(id)]) - p).LengthSq() > 25.f * 25.f) bi.SetPositionAndRotation(d->obstacles[size_t(id)], p, q, EActivation::Activate);   // teleport (first frame, respawn)
  else bi.MoveKinematic(d->obstacles[size_t(id)], p, q, std::max(dt, 1e-3f));
}

void Physics::step(float dt) {
  if (!(dt > 0)) return;          // also rejects NaN
  dt = std::min(dt, 1.f / 15);    // a long hitch is not simulated as one giant step
  if (d->carBody && d->vehicle) {
    {   // gearbox and clutch
      WheeledVehicleController *wc = static_cast<WheeledVehicleController *>(d->vehicle->GetController());
      VehicleTransmission &tr = wc->GetTransmission(); int g = tr.GetCurrentGear(), want = g; float rpm = wc->GetEngine().GetCurrentRPM();
      float vfwd = d->carBody->GetLinearVelocity().Dot(d->carBody->GetRotation() * Vec3::sAxisZ());
      float rs = std::max(std::fabs(static_cast<WheelWV *>(d->vehicle->GetWheel(2))->mLongitudinalSlip), std::fabs(static_cast<WheelWV *>(d->vehicle->GetWheel(3))->mLongitudinalSlip));
      d->latT = std::max(0.f, d->latT - dt);
      if (d->manual) {
        if (d->shiftReq > 0) want = std::min(6, g + 1);
        else if (d->shiftReq < 0) want = g > 1 ? g - 1 : (g == 1 ? 0 : (vfwd < 2 ? -1 : g));
        d->shiftReq = 0;
      } else {
        if (d->fwd < -0.01f) want = -1;
        else if (g <= 0) { if (d->fwd > 0.01f || vfwd > 1) want = 1; }
        else if (d->latT <= 0) {
          if (rpm > d->setup.maxRPM * 0.9f && g < 6 && (rs < 0.35f || g >= 3)) want = g + 1;
          else if (rpm < d->setup.maxRPM * 0.42f && g > 1) want = g - 1;
        }
      }
      if (want != g) { d->shiftT = g == 0 || want == 0 ? 0 : d->setup.shiftTime * (d->manual ? 0.7f : 1.f); d->relT = 0.1f; d->latT = 0.3f; g = want; }
      float clutch = 1;
      if (d->shiftT > 0) { d->shiftT = std::max(0.f, d->shiftT - dt); clutch = 0; }
      else if (d->relT > 0) { d->relT = std::max(0.f, d->relT - dt); clutch = 1 - d->relT / 0.1f; }
      float thr = d->fwd;
      if (d->manual) clutch *= 1 - d->pedal;
      else {
        thr *= clutch;                                                       // the automatic lifts for its own shifts
        if (d->brake > 0.1f && std::fabs(d->fwd) < 0.01f) clutch = 0;        // and frees the engine while the driver is on the brakes
        if (std::fabs(d->fwd) < 0.01f && std::fabs(vfwd) < 2.2f) clutch = 0;   // feet off at walking pace: it rolls to a stop instead of creeping along at tick-over
      }
      tr.Set(g, clutch);
      wc->SetDriverInput(thr, d->right, d->brake, d->hand);
    }
    if (d->setup.turbo > 0) {   // turbo: nothing below the knee, then boost builds with the revs while the throttle is down, and bleeds away quickly when it is lifted
      VehicleEngine &e = static_cast<WheeledVehicleController *>(d->vehicle->GetController())->GetEngine();
      float rf = e.GetCurrentRPM() / d->setup.maxRPM, x = std::min(1.f, std::max(0.f, (rf - d->setup.turboKnee + 0.12f) / 0.3f)), want = std::fabs(d->fwd) > 0.2f ? x * x * (3 - 2 * x) : 0.f;
      d->boost += (want - d->boost) * (1 - std::exp(-dt * (want > d->boost ? d->setup.turboSpool : 7.f)));
      e.mMaxTorque = d->setup.torque * (1 - 0.3f * d->setup.turbo + 1.3f * d->setup.turbo * d->boost);   // a big turbine costs torque off boost
    }
    // air: drag against the direction of travel and downforce pressing the car into the road, both rising with the square of speed
    Vec3 v = d->carBody->GetLinearVelocity(); float sp = v.Length();
    if (d->carveX != 0 || d->carveZ != 0) d->carBody->AddForce(Vec3(d->carveX, 0, d->carveZ) * d->setup.mass);
    if (d->yawDampK > 0) { Vec3 upv = d->carBody->GetRotation() * Vec3::sAxisY(); float wy = d->carBody->GetAngularVelocity().Dot(upv); float invI = (d->carBody->GetMotionProperties()->GetInverseInertiaForRotation(Mat44::sRotation(d->carBody->GetRotation())) * upv).Dot(upv); if (invI > 1e-9f) d->carBody->AddAngularImpulse(upv * (-wy * std::min(1.f, d->yawDampK * dt) / invI)); }
    if (sp > 0.5f) {
      Vec3 up = d->carBody->GetRotation() * Vec3::sAxisY();
      d->carBody->AddForce(v * (-0.5f * 1.2f * d->setup.dragArea * sp) - up * (0.5f * 1.2f * d->setup.downforce * sp * sp));
    }
  }
  int steps = dt > 1.f / 45 ? 3 : dt > 1.f / 75 ? 2 : 1;
  d->crashPre(dt);
  auto t0 = std::chrono::steady_clock::now();
  d->sys.Update(dt, steps, d->temp.get(), d->jobs.get());
  d->stepMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count(); d->stepSum += d->stepMs; d->stepN++; d->stepMax = std::max(d->stepMax, d->stepMs);
  if (d->carBody) {
    Vec3 v = d->carBody->GetLinearVelocity();
    Vec3 dv = v - d->lastVel - Vec3(0, -9.81f * dt, 0);
    // anything beyond what tyres and brakes can do is a hit: the speed lost in this step, less what 14 m/s2 of grip could account for.
    // (A wall takes the speed away within one step whatever its length, so this reads the same at 60 and 120 Hz.)
    float jolt = dv.Length() - 14.f * dt;
    d->impact = jolt > 1.2f ? jolt : 0;
    d->lastVel = v;
  }
  d->crashPost(dt);
  if (d->carBody) d->lastVel = d->carBody->GetLinearVelocity();   // (what the furniture took from the car is not a hit)
}
#define CRASH_PART 2
#include "physics_crash.inc"
#undef CRASH_PART

PhysCarState Physics::car() const {
  PhysCarState s{};
  if (!d->carBody || !d->vehicle) return s;
  RMat44 xf = d->carBody->GetWorldTransform();
  toFloats(xf * RMat44::sTranslation(Vec3(0, -BODY_Y, 0)), s.body);
  for (int i = 0; i < 4; i++) {
    toFloats(d->vehicle->GetWheelWorldTransform(uint(i), Vec3::sAxisX(), Vec3::sAxisY()), s.wheel[i]);
    const WheelWV *w = static_cast<const WheelWV *>(d->vehicle->GetWheel(uint(i)));
    s.suspension[i] = w->GetSuspensionLength(); s.latSlip[i] = w->mLateralSlip; s.longSlip[i] = w->mLongitudinalSlip;
    if (w->HasContact()) s.wheelsDown++;
  }
  Vec3 p = Vec3(xf * Vec3(0, -BODY_Y, 0)), v = d->carBody->GetLinearVelocity(), f = d->carBody->GetRotation() * Vec3::sAxisZ(), u = d->carBody->GetRotation() * Vec3::sAxisY();
  s.pos[0] = p.GetX(); s.pos[1] = p.GetY(); s.pos[2] = p.GetZ();
  s.vel[0] = v.GetX(); s.vel[1] = v.GetY(); s.vel[2] = v.GetZ();
  s.fwd[0] = f.GetX(); s.fwd[1] = f.GetY(); s.fwd[2] = f.GetZ();
  s.up[0] = u.GetX(); s.up[1] = u.GetY(); s.up[2] = u.GetZ();
  const WheeledVehicleController *c = static_cast<const WheeledVehicleController *>(d->vehicle->GetController());
  s.rpm = c->GetEngine().GetCurrentRPM() / d->setup.maxRPM; s.gear = c->GetTransmission().GetCurrentGear();
  s.yawRate = d->carBody->GetAngularVelocity().Dot(u);
  s.impact = d->impact; s.boost = d->boost;
  return s;
}

void Physics::setVelocity(float vx, float vy, float vz) {
  if (!d->carBody) return;
  d->sys.GetBodyInterface().SetLinearVelocity(d->carBody->GetID(), Vec3(vx, vy, vz));
  d->lastVel = Vec3(vx, vy, vz);   // (so the change is not read as an impact)
  if (d->vehicle) { float fs = Vec3(vx, vy, vz).Dot(d->carBody->GetRotation().RotateAxisZ()); for (uint i = 0; i < 4; i++) d->vehicle->GetWheel(i)->SetAngularVelocity(fs / std::max(0.1f, d->setup.wheelR)); }   // wheels already turning
}
