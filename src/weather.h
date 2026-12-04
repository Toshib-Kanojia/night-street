// Time of day, weather and seasons.
//
// Env is the one small state every other system may read (the frame carries a copy: FrameData::env, and the world hands
// it out through World::weather().env). Weather owns it and moves it on: the clock runs dusk -> night -> dawn -> a short
// overcast day and round again; rain fronts build and clear over minutes; the road soaks, then dries; fog gathers before
// dawn; snow lies in winter.
#pragma once
#include <simd/simd.h>
#include <vector>

struct Scene;
struct FrameData;

enum Season { SPRING = 0, SUMMER = 1, AUTUMN = 2, WINTER = 3 };
const char *seasonName(int s);

struct Env {
  // ---- the state ----
  float hour = 21.f;      // 0..24
  float rain = 0;         // 0..1: what is falling now (snow, in winter)
  float wetness = 0.6f;   // 0 dry .. 1 soaked: lags the rain, dries afterwards
  float fog = 0;          // 0..1: low fog
  int season = SPRING;
  float snow = 0;         // 0..1: snow lying on the ground
  // ---- what follows from it (kept up to date by Weather) ----
  float puddles = 0.5f;   // 0..1: how full the hollows in the road are (they outlast the wet surface)
  float lightsOn = 1;     // 0..1: street lamps, signs and headlights (on from dusk until after dawn)
  float windows = 1;      // 0..1: how many of the evening's lit windows are still lit
  float daylight = 0;     // 0 night .. 1 full (overcast) day
  float lightning = 0;    // 0..1: a flash, now
  float boltAz = 0;       // bearing of the storm (radians)
  float drying = 0;       // 0..1: traffic is drying its wheel tracks (wet road, no rain)
  float litter = 0;       // 0..1: petals (spring) or leaves (autumn) lying on the road
  float shoreZ = -1e4f;   // where the sea begins (fog gathers over water)
  bool snowing() const { return season == WINTER && rain > 0.02f; }
};

struct Weather {
  Env env;
  void init(const Scene &S);                 // call once the town exists (manholes, the shore)
  void update(float dt);                     // move the clock and the weather on
  // drifting petals / leaves, rain or snow, manhole steam, lightning: appended to the frame's sprites
  void particles(FrameData &out, float time, float dt);
  // controls (keys and tests)
  void setRain(float a);                     // pin the rain (and soak the road to match)
  void skipHours(float h);                   // jump the clock
  void nextSeason();
  void nextWeather();                        // clear -> rain -> storm -> fog -> back to the weather's own devices
  const char *weatherName() const;

  // ---- internals ----
  const Scene *S = nullptr;
  bool pinHour = false, pinRain = false, pinWet = false, pinFog = false, pinSnow = false, pinPuddles = false, pinFlash = false;
  float speed = 1, rainTarget = 0, frontT = 75, flashT = 9, flashAge = 9, flashLen = 0.3f, logT = 0, clockT = 0;
  int manual = 0;                            // nextWeather(): 0 automatic, 1 clear, 2 rain, 3 storm, 4 fog
  uint32_t seed = 0x9e3779b9u;
  float rnd();
  struct Puff { simd_float3 p, v; float life, max, size, grow, a; };
  std::vector<simd_float3> petals, drops, vents;
  std::vector<Puff> puffs;
  simd_float3 bolt[12]; int boltN = 0;
};

// flags: --hour 18.5  --season spring|summer|autumn|winter  --wet 0..1  --fog 0..1  --snow 0..1  --puddles 0..1
//        --storm  --flash 0..1  --wxspeed N (time-lapse: N times faster)      (--rain is the game's own flag)
void weatherArgs(int argc, const char **argv);
// the look that goes with a state, packed for the shaders (see the E_* names in shaders.metal)
void envUniforms(const Env &e, float time, simd_float4 &keyDirWet, simd_float4 out[12]);
