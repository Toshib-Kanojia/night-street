#include "carstats.h"
#include "physics.h"
#include <algorithm>
#include <cmath>

namespace {
const float GEAR[6] = {3.2f, 2.05f, 1.45f, 1.1f, 0.87f, 0.7f}, FINAL = 3.9f, EFF = 0.88f, RHO = 1.2f, G = 9.81f, MU_LONG = 1.25f, MU_LAT = 1.32f * 0.78f;
// the engine's torque across the revs (the physics library's standard curve), 0..1 of the peak
float curve(float rf) { rf = std::clamp(rf, 0.f, 1.f); return rf < 0.66f ? 0.8f + 0.2f * rf / 0.66f : 1.0f - 0.2f * (rf - 0.66f) / 0.34f; }
// torque at the flywheel at full throttle, turbo spooled as far as the revs allow
float torqueAt(const PhysCarSetup &s, float rpm) {
  float rf = rpm / s.maxRPM, boost = 0;
  if (s.turbo > 0) { float x = std::clamp((rf - s.turboKnee + 0.12f) / 0.3f, 0.f, 1.f); boost = x * x * (3 - 2 * x); }
  return s.torque * (1 - 0.3f * s.turbo + 1.3f * s.turbo * boost) * curve(rf);
}
}  // namespace

CarStats carStats(const PhysCarSetup &s) {
  CarStats c; c.kg = s.mass;
  for (float rpm = 1500; rpm <= s.maxRPM; rpm += 100) c.ps = std::max(c.ps, torqueAt(s, rpm) * rpm * 2 * 3.14159265f / 60 / 735.5f);
  float aero100 = 0.5f * RHO * s.downforce * 27.8f * 27.8f / (s.mass * G);   // downforce at 100 km/h, as a share of the car's weight
  c.grip = MU_LAT * 0.5f * (s.gripF + s.gripR) * (1 + aero100);
  // a standing start, flat out through the gears
  float ratio[6]; for (int g = 0; g < 6; g++) ratio[g] = GEAR[g] * s.gearScale[g] * FINAL * s.finalDrive;
  float v = 0, t = 0, driven = s.awd ? 1.f : 0.56f, grip = MU_LONG * std::min(1.12f, s.awd ? 0.5f * (s.gripF + s.gripR) : s.gripR);
  int g = 0; float shift = 0;
  const float dt = 0.01f;
  for (; t < 90; t += dt) {
    float rpm = std::max(1500.f, v / s.wheelR * ratio[g] * 60 / (2 * 3.14159265f));
    if (rpm > s.maxRPM * 0.97f && g < 5) { g++; shift = s.shiftTime + 0.12f; continue; }
    const bool shifting = shift > 0;
    float F = shifting ? 0 : rpm > s.maxRPM * 0.995f ? 0 : torqueAt(s, rpm) * ratio[g] * EFF / s.wheelR;
    shift -= dt;
    float down = 0.5f * RHO * s.downforce * v * v;
    F = std::min(F, grip * (s.mass * G * (driven + (s.awd ? 0 : 0.10f * std::min(1.f, F / (s.mass * G)))) + down * driven));   // what the driven tyres can put down (weight goes rearward under power)
    float drag = 0.5f * RHO * s.dragArea * v * v + s.mass * G * 0.014f;
    float a = (F - drag) / (s.mass * 1.06f);
    if (c.t100 == 0 && v >= 27.78f) c.t100 = t;
    if (a < 0.02f && !shifting && t > 3) break;
    v = std::max(0.f, v + a * dt);
  }
  if (c.t100 == 0) c.t100 = 30;
  c.top = v * 3.6f;
  return c;
}
