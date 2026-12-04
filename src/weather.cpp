// Time of day, weather and seasons: the state (Env), what moves it (Weather), its sprites, and the look that goes with it.
#include "weather.h"
#include "scene.h"
#include "meshbuild.h"
#include <CoreFoundation/CoreFoundation.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using mb::V3;
using mb::v3;
static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
static inline float sstep(float a, float b, float x) { float t = clampf((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }
static inline float toward(float v, float target, float step) { return v + clampf(target - v, -step, step); }
static const float PI = 3.14159265f;

const char *seasonName(int s) { static const char *N[] = {"Spring", "Summer", "Autumn", "Winter"}; return N[s & 3]; }

// ---------------------------------------------------------------- flags
static struct { float cam[6]; bool hasCam = false; float hour = -1, wet = -1, fog = -1, snow = -1, puddles = -1, flash = -1, speed = 1; int season = -1; bool storm = false; } gCfg;
void weatherArgs(int argc, const char **argv) {
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() { return i + 1 < argc ? float(atof(argv[++i])) : 0.f; };
    if (a == "--hour") gCfg.hour = fmodf(val() + 240.f, 24.f);
    else if (a == "--wet") gCfg.wet = val();
    else if (a == "--fog") gCfg.fog = val();
    else if (a == "--snow") gCfg.snow = val();
    else if (a == "--puddles") gCfg.puddles = val();
    else if (a == "--flash") gCfg.flash = val();
    else if (a == "--wxspeed") gCfg.speed = std::max(0.f, val());
    else if (a == "--storm") gCfg.storm = true;
    else if (a == "--cam" && i + 1 < argc) gCfg.hasCam = sscanf(argv[++i], "%f,%f,%f,%f,%f,%f", &gCfg.cam[0], &gCfg.cam[1], &gCfg.cam[2], &gCfg.cam[3], &gCfg.cam[4], &gCfg.cam[5]) == 6;   // (test shots: the sprites follow the test camera)
    else if (a == "--season" && i + 1 < argc) {
      std::string s = argv[++i];
      gCfg.season = s == "summer" || s == "1" ? SUMMER : s == "autumn" || s == "fall" || s == "2" ? AUTUMN : s == "winter" || s == "3" ? WINTER : SPRING;
    }
  }
}
// the season is remembered between runs (a flag overrides it, and is not saved)
static int savedSeason() {
  CFPropertyListRef v = CFPreferencesCopyAppValue(CFSTR("season"), kCFPreferencesCurrentApplication);
  int s = -1;
  if (v) { if (CFGetTypeID(v) == CFNumberGetTypeID()) CFNumberGetValue((CFNumberRef)v, kCFNumberIntType, &s); CFRelease(v); }
  return s >= 0 && s <= 3 ? s : -1;
}
static void saveSeason(int s) {
  CFNumberRef n = CFNumberCreate(nullptr, kCFNumberIntType, &s);
  CFPreferencesSetAppValue(CFSTR("season"), n, kCFPreferencesCurrentApplication);
  CFPreferencesAppSynchronize(kCFPreferencesCurrentApplication);
  CFRelease(n);
}

// ---------------------------------------------------------------- sun and moon
// The sun rises in the east (+x) at six, stands 50 degrees up in the south at noon and sets at six in the evening.
static V3 sunAt(float hour) {
  float th = (hour - 6.f) / 12.f * PI;
  return simd_normalize(v3(cosf(th), sinf(th) * 0.766f, sinf(th) * 0.643f));
}
// The moon rises at half past six in the evening and sets twelve hours later. Its path is laid through the place where it
// has always hung over this town at nine o'clock, so the evening the game opens on is lit exactly as before.
static V3 moonAt(float hour) {
  static V3 A, B; static bool made = false;
  if (!made) {
    const V3 M0 = simd_normalize(v3(-0.55f, 0.5f, -0.65f));
    const float th0 = (21.f - 18.5f) / 12.f * PI, c0 = cosf(th0), s0 = sinf(th0);
    float by = M0.y / s0, bh = sqrtf(std::max(0.f, 1 - by * by)), mh = hypotf(M0.x, M0.z);
    float phi = atan2f(s0 * bh, c0), mx = M0.x / mh, mz = M0.z / mh;
    // (of the two paths through that place, the one that sets furthest from where the sun comes up)
    float ax = mx * cosf(-phi) - mz * sinf(-phi), az = mx * sinf(-phi) + mz * cosf(-phi), sg = 1;
    float ax2 = mx * cosf(phi) - mz * sinf(phi), az2 = mx * sinf(phi) + mz * cosf(phi);
    if (fabsf(ax2) < fabsf(ax)) { ax = ax2; az = az2; sg = -1; }
    A = v3(ax, 0, az); B = v3(-az * bh * sg, by, ax * bh * sg);
    made = true;
  }
  float h = hour < 12 ? hour + 24 : hour, th = (h - 18.5f) / 12.f * PI;
  return simd_normalize(A * cosf(th) + B * sinf(th));
}
// how many of the evening's lit windows are still lit, by the hour
static float windowsAt(float hour) {
  static const float T[][2] = {{0, 0.72f}, {1, 0.55f}, {2.5f, 0.36f}, {4, 0.27f}, {5.5f, 0.30f}, {6.5f, 0.48f}, {8, 0.30f}, {10, 0.22f}, {15.5f, 0.24f}, {17, 0.5f}, {18.3f, 0.85f}, {19.3f, 1}, {23, 1}, {24, 0.72f}};
  const int n = int(sizeof(T) / sizeof(T[0]));
  for (int i = 0; i + 1 < n; i++) if (hour <= T[i + 1][0]) return T[i][1] + (T[i + 1][1] - T[i][1]) * (hour - T[i][0]) / (T[i + 1][0] - T[i][0]);
  return T[n - 1][1];
}

// ---------------------------------------------------------------- the state, moving
float Weather::rnd() { seed += 0x6D2B79F5u; uint32_t t = seed; t = (t ^ (t >> 15)) * (t | 1u); t ^= t + (t ^ (t >> 7)) * (t | 61u); return float(t ^ (t >> 14)) / 4294967296.0f; }

void Weather::init(const Scene &scene) {
  S = &scene;
  // one manhole in three has a steam main under it
  for (size_t i = 0; i < scene.propSpots.size(); i++) {
    const Scene::PropSpot &p = scene.propSpots[i];
    if (p.kind == Scene::P_MANHOLE && (i * 2654435761u >> 8) % 3 == 0) vents.push_back(v3(p.x, scene.height(p.x, p.z) + 0.03f, p.z));
  }
  float sz = 1e9f;
  for (int ei : scene.coastEdges) for (auto &q : scene.edges[size_t(ei)].pts) sz = std::min(sz, q.z);
  env.shoreZ = sz < 1e8f ? sz - 12.f : scene.z0 - 400.f;
  for (int i = 0; i < 420; i++) petals.push_back(v3(-26 + 52 * rnd(), 15 * rnd(), -26 + 52 * rnd()));
  for (int i = 0; i < 1800; i++) drops.push_back(v3(-16 + 32 * rnd(), 18 * rnd(), -16 + 32 * rnd()));
  puffs.reserve(700);
  int ss = savedSeason();
  if (ss >= 0) env.season = ss;
  if (gCfg.season >= 0) env.season = gCfg.season;
  if (gCfg.hour >= 0) { env.hour = gCfg.hour; pinHour = true; }
  if (gCfg.wet >= 0) { env.wetness = gCfg.wet; pinWet = true; }
  if (gCfg.fog >= 0) { env.fog = gCfg.fog; pinFog = true; }
  if (gCfg.puddles >= 0) { env.puddles = gCfg.puddles; pinPuddles = true; }
  if (gCfg.flash >= 0) { env.lightning = gCfg.flash; pinFlash = true; env.boltAz = 0.6f; }
  if (gCfg.storm) setRain(1);
  if (env.season == WINTER) env.snow = 0.6f;
  if (gCfg.snow >= 0) { env.snow = gCfg.snow; pinSnow = true; }
  speed = gCfg.speed;
  env.litter = env.season == SPRING ? 0.45f : env.season == AUTUMN ? 0.6f : 0;
  if (getenv("NS_WXLOG")) fprintf(stderr, "weather: %zu steaming manholes, shore z %.0f, season %s\n", vents.size(), env.shoreZ, seasonName(env.season));
  if (getenv("NS_WXLOG")) for (size_t i = 0; i < vents.size() && i < 12; i++) fprintf(stderr, "  vent %.1f %.1f %.1f\n", vents[i].x, vents[i].y, vents[i].z);
  if (getenv("NS_WXLOG")) for (size_t k = 0; k < scene.hillEdges.size() && k < 4; k++) { auto &pts = scene.edges[size_t(scene.hillEdges[k])].pts; if (pts.size() > 12) { auto &q = pts[pts.size() / 2], &r = pts[pts.size() / 2 + 10]; fprintf(stderr, "  hill road %.0f %.0f %.0f -> %.0f %.0f %.0f\n", q.x, scene.height(q.x, q.z), q.z, r.x, scene.height(r.x, r.z), r.z); } }
  update(0);
}

void Weather::setRain(float a) {
  env.rain = rainTarget = clampf(a, 0, 1); pinRain = true;
  if (!pinWet && a > 0.05f) env.wetness = std::max(env.wetness, 0.6f + 0.4f * a);   // it has been raining a while
  if (!pinPuddles && a > 0.05f) env.puddles = std::max(env.puddles, 0.5f + 0.5f * a);
}
void Weather::skipHours(float h) { env.hour = fmodf(env.hour + h + 24.f, 24.f); update(0); }
void Weather::nextSeason() {
  env.season = (env.season + 1) & 3; saveSeason(env.season);
  if (!pinSnow) env.snow = env.season == WINTER ? 0.6f : 0;
  env.litter = env.season == SPRING ? 0.45f : env.season == AUTUMN ? 0.6f : 0;
  update(0);
}
void Weather::nextWeather() {
  manual = (manual + 1) % 5; pinRain = false;
  if (manual == 1) rainTarget = 0; else if (manual == 2) rainTarget = 0.6f; else if (manual == 3) rainTarget = 1; else if (manual == 4) rainTarget = 0; else frontT = 120;
}
const char *Weather::weatherName() const {
  const bool snow = env.season == WINTER;
  if (env.rain > 0.8f) return snow ? "Heavy snow" : env.lightning > 0 || !snow ? "Storm" : "Storm";
  if (env.rain > 0.45f) return snow ? "Snow" : "Rain";
  if (env.rain > 0.04f) return snow ? "Light snow" : "Drizzle";
  if (env.fog > 0.4f) return "Fog";
  if (env.fog > 0.15f) return "Mist";
  if (env.daylight > 0.5f) return "Overcast";
  return env.wetness > 0.45f ? "Clear, wet roads" : "Clear";
}

void Weather::update(float dt) {
  dt *= speed;
  Env &e = env;
  // ---- the clock: dusk and dawn take two and a half minutes each, the night nine, the day two ----
  if (!pinHour) {
    const float h = e.hour, rate = (h >= 16.5f && h < 19.5f) || (h >= 4.5f && h < 7.5f) ? 3.f / 150.f : (h >= 7.5f && h < 16.5f) ? 9.f / 120.f : 9.f / 540.f;
    e.hour = fmodf(h + rate * dt, 24.f);
  }
  const float s = sunAt(e.hour).y;
  e.daylight = sstep(-0.05f, 0.30f, s);
  e.lightsOn = 1 - sstep(0.02f, 0.14f, s);
  e.windows = windowsAt(e.hour);
  const bool winter = e.season == WINTER;

  // ---- rain fronts: a few minutes of clear sky, then drizzle, rain or a storm that builds, holds and clears ----
  if (!pinRain) {
    if (manual == 0) {
      frontT -= dt;
      if (frontT < 0) {
        if (rainTarget > 0) { rainTarget = 0; frontT = 150 + 180 * rnd(); }
        else { float r = rnd(); rainTarget = r < 0.3f ? 0.35f : r < 0.7f ? 0.65f : 1.f; frontT = 100 + 140 * rnd(); }
      }
    }
    e.rain = toward(e.rain, rainTarget, dt * (rainTarget > e.rain ? 0.011f : 0.008f));
  }
  // ---- the road soaks quickly and dries slowly (faster in summer, on a warm day; hardly at all in the cold) ----
  if (!pinWet) {
    const float dryTo = winter ? 0.5f : 0.12f + 0.13f * (1 - e.daylight), dryRate = (e.season == SUMMER ? 0.0036f : winter ? 0.0012f : 0.0022f) * (1 + e.daylight);
    if (e.rain > 0.03f) e.wetness = toward(e.wetness, std::max(e.wetness, 0.55f + 0.45f * e.rain), dt * (0.01f + 0.03f * e.rain));
    else e.wetness = toward(e.wetness, std::min(e.wetness, dryTo), dt * dryRate);
  }
  if (!pinPuddles) {
    if (e.rain > 0.25f) e.puddles = toward(e.puddles, 0.35f + 0.65f * e.rain, dt * 0.008f * e.rain);
    else if (e.rain < 0.05f) e.puddles = toward(e.puddles, 0.f, dt * (0.0016f + 0.0014f * e.daylight));
  }
  // tyres carry the water off the wheel tracks once the rain has stopped; the first shower fills them again
  e.drying = toward(e.drying, e.rain < 0.05f && e.wetness < 0.92f ? 1.f : 0.f, dt * (e.rain < 0.05f ? 0.012f : 0.12f));
  if (pinWet) e.drying = e.rain < 0.05f && e.wetness < 0.92f && e.wetness > 0.2f ? 1.f : 0.f;
  // ---- fog: it gathers in the small hours and lifts after sunrise; a little hangs about after rain at night ----
  if (!pinFog) {
    float h = e.hour, dawn = sstep(2.5f, 5.f, h) * (1 - sstep(6.6f, 8.2f, h)) * 0.8f;
    float after = e.rain < 0.05f && e.wetness > 0.5f ? 0.3f * (1 - e.daylight) * sstep(0.5f, 0.62f, e.puddles) : 0.f;   // (only after real rain)
    float target = manual == 4 ? 1.f : std::max(dawn, after) * (e.rain > 0.5f ? 0.4f : 1.f) + (winter ? 0.08f : 0.f);
    e.fog = toward(e.fog, target, dt * 0.006f);
    if (pinHour && dt == 0) e.fog = target;   // (a pinned hour shows that hour's weather straight away)
  }
  // ---- snow lies in winter, deepens while it falls, and thaws a little between showers ----
  if (!pinSnow) {
    if (!winter) e.snow = toward(e.snow, 0, dt * 0.02f);
    else if (e.rain > 0.05f) e.snow = toward(e.snow, 1, dt * 0.006f * e.rain);
    else e.snow = toward(e.snow, 0.5f, dt * 0.0008f);
  }
  // ---- what has fallen from the trees: petals pile up slowly; heavy rain washes most of them to the gutters ----
  { float target = e.season == SPRING ? 0.6f - 0.25f * e.rain : e.season == AUTUMN ? 0.75f - 0.2f * e.rain : 0.f;
    e.litter = toward(e.litter, target, dt * (target > e.litter ? 0.0025f : 0.006f)); }
  // ---- lightning: now and then, a long way off, while a storm is overhead ----
  if (!pinFlash) {
    flashAge += dt / std::max(speed, 1e-3f);   // (a flash lasts as long as a flash lasts, even in a time-lapse)
    if (e.rain > 0.8f && !winter) {
      flashT -= dt;
      if (flashT < 0) { flashT = 5 + 14 * rnd(); flashAge = 0; flashLen = 0.25f + 0.4f * rnd(); e.boltAz = rnd() * 2 * PI; boltN = 0; }
    }
    float a = flashAge;
    e.lightning = a < flashLen ? expf(-a * 5.f) * (0.35f + 0.65f * powf(0.5f + 0.5f * sinf(a * 61.f + 1.3f), 2)) : 0.f;
  }
  if (getenv("NS_WXLOG") && dt > 0) {
    clockT += dt; logT -= dt;
    if (logT <= 0) { logT = float(atof(getenv("NS_WXLOG"))); if (logT <= 0) logT = 30;
      fprintf(stderr, "wx t=%5.0fs  %02d:%02d  rain %.2f  wet %.2f  puddles %.2f  drying %.2f  fog %.2f  snow %.2f  lamps %.2f  windows %.2f  day %.2f  flash %.2f  litter %.2f  (%s)\n", clockT, int(e.hour), int(fmodf(e.hour, 1) * 60),
              e.rain, e.wetness, e.puddles, e.drying, e.fog, e.snow, e.lightsOn, e.windows, e.daylight, e.lightning, e.litter, weatherName()); }
  }
}

// ---------------------------------------------------------------- sprites
static void sprite(FrameData &out, V3 c, V3 ax, V3 ay, float kind, simd_float4 col) {
  static const float Q[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
  for (auto &q : Q) {
    V3 p = c + ax * q[0] + ay * q[1];
    out.particles.push_back({{p.x, p.y, p.z}, kind, {q[0] * 0.5f + 0.5f, q[1] * 0.5f + 0.5f}, {0, 0}, {col.x, col.y, col.z, col.w}});
  }
}
void Weather::particles(FrameData &out, float time, float dt) {
  const Env &e = env;
  V3 cam = out.cam.pos, fwRaw = out.cam.target - cam;
  if (gCfg.hasCam) { cam = v3(gCfg.cam[0], gCfg.cam[1], gCfg.cam[2]); fwRaw = v3(gCfg.cam[3], gCfg.cam[4], gCfg.cam[5]) - cam; }
  V3 fw = simd_length(fwRaw) > 1e-4f ? simd_normalize(fwRaw) : v3(0, 0, 1);
  V3 rRaw = simd_cross(fw, v3(0, 1, 0));
  V3 right = simd_length(rRaw) > 1e-4f ? simd_normalize(rRaw) : v3(1, 0, 0), up = simd_cross(right, fw);
  auto wrap = [](float v, float c, float h) { float d = fmodf(v - c + h, 2 * h); if (d < 0) d += 2 * h; return c - h + d; };
  const float lit = 0.35f + 0.65f * std::max(e.lightsOn, e.daylight);   // things in the air are seen by the lamps at night, by the sky by day

  // ---- steam from the manholes: more of it when the night is cold and the road is wet ----
  if (S) {
    const float want = clampf(0.35f + 0.5f * std::max(e.wetness - 0.3f, 0.f) + (e.season == WINTER ? 0.45f : e.season == SUMMER ? -0.15f : 0.f) + 0.3f * e.rain - 0.25f * e.daylight, 0.12f, 1.f);
    for (size_t i = 0; i < vents.size(); i++) {
      const V3 &vp = vents[i];
      float dx = vp.x - cam.x, dz = vp.z - cam.z;
      if (dx * dx + dz * dz > 60 * 60) continue;
      float gust = 0.6f + 0.4f * sinf(time * 0.7f + float(i) * 2.1f);   // it comes in breaths
      float rate = dt * 26.f * want * gust;
      for (int k = int(rate) + (rnd() < rate - floorf(rate) ? 1 : 0); k > 0 && puffs.size() < 700; k--)
        puffs.push_back({vp + v3(-0.25f + 0.5f * rnd(), 0, -0.25f + 0.5f * rnd()), v3(-0.15f + 0.3f * rnd() + 0.2f, 1.1f + 0.8f * rnd(), -0.15f + 0.3f * rnd()), 0, 3.0f + 2.4f * rnd(), 0.20f + 0.12f * rnd(), 0.22f + 0.2f * rnd(), (0.24f + 0.14f * rnd()) * (0.6f + 0.6f * want)});
    }
    size_t w = 0;
    for (size_t i = 0; i < puffs.size(); i++) {
      Puff &q = puffs[i];
      q.life += dt;
      if (q.life >= q.max) continue;
      q.p += q.v * dt;
      q.v = q.v * expf(-dt * 0.4f) + v3(0.22f, 0, 0.05f) * dt;   // the rise slows; the air carries it down the street
      float t = q.life / q.max, sz = q.size + q.grow * q.life, a = q.a * std::min(1.f, t * 6) * powf(1 - t, 1.3f);
      float g = 0.85f * lit;
      sprite(out, q.p, right * sz, up * sz, 0, simd_make_float4(g * a, g * 0.98f * a, g * 0.96f * a, a + float(i % 7) * 1e-4f));
      puffs[w++] = q;
    }
    puffs.resize(w);
  }

  // ---- what falls from the trees: cherry petals in spring, leaves in autumn ----
  if (e.season == SPRING || e.season == AUTUMN) {
    const bool leaves = e.season == AUTUMN;
    const size_t n = leaves ? 150 : petals.size();
    V3 centre = cam + fw * 14.f;
    for (size_t i = 0; i < n; i++) {
      V3 &q = petals[i];
      float ph = float(i) * 1.7f;
      q.x += (0.9f + sinf(time * 0.7f + ph) * 0.8f) * dt; q.z += cosf(time * 0.5f + ph * 1.3f) * 0.6f * dt;
      q.y -= (0.55f + 0.25f * sinf(ph)) * (leaves ? 1.7f : 1.f) * dt;
      q.x = wrap(q.x, centre.x, 26); q.z = wrap(q.z, centre.z, 26); q.y = wrap(q.y, 7.5f, 7.4f);
      float a = time * (1.5f + fmodf(ph, 1.3f)) + ph, flip = cosf(time * 2.3f + ph);
      float sz = leaves ? 1.7f : 1.f;
      V3 ax = (right * cosf(a) + up * sinf(a)) * (0.045f * sz), ay = (up * cosf(a) - right * sinf(a)) * (0.03f * sz * flip);
      float b = (0.55f + 0.45f * fabsf(flip)) * (0.55f + 0.45f * lit) / 0.9f;
      if (leaves) { float k = fmodf(ph * 0.37f, 1.f); sprite(out, q, ax, ay, 1, simd_make_float4((0.30f + 0.14f * k) * b, (0.13f + 0.12f * k) * b, 0.035f * b, 1)); }
      else sprite(out, q, ax, ay, 1, simd_make_float4(0.42f * b, 0.27f * b, 0.32f * b, 1));
    }
  }
  // ---- rain, or in winter snow ----
  if (e.rain > 0.02f) {
    const bool snow = e.season == WINTER;
    size_t n = size_t(float(drops.size()) * e.rain);
    V3 c2 = cam + fw * 9.f;
    if (snow) {
      for (size_t i = 0; i < drops.size(); i++) {
        V3 &q = drops[i];
        float ph = float(i) * 2.3f;
        q += v3(-0.5f + 0.5f * sinf(time * 0.6f + ph), -(1.0f + 0.5f * fmodf(ph, 1.f)), 0.25f + 0.4f * cosf(time * 0.45f + ph * 1.7f)) * dt;
        q.x = wrap(q.x, c2.x, 16); q.z = wrap(q.z, c2.z, 16); q.y = wrap(q.y, cam.y + 4, 9);
        if (i < n) {
          float d = simd_distance(q, cam), near = clampf((d - 0.8f) / 2.5f, 0, 1), sz = 0.016f + 0.012f * fmodf(ph, 1.f) + d * 0.0012f;
          float b = (0.30f + 0.28f * lit) * near;
          sprite(out, q, right * sz, up * sz, 3, simd_make_float4(b * 0.92f, b * 0.96f, b, 0));
        }
      }
    } else {
      float gust = e.rain > 0.8f ? 1.2f * sinf(time * 0.35f) + 0.6f * sinf(time * 0.9f + 1.f) : 0.f;   // a storm drives it sideways
      V3 vel = v3(-2.2f - 2.2f * gust, -15.f, 1.0f + 1.2f * gust), vn = simd_normalize(vel);
      V3 ax = simd_normalize(simd_cross(vn, fw)) * 0.008f, ay = vn * 0.42f;
      for (size_t i = 0; i < drops.size(); i++) {
        V3 &q = drops[i];
        q += vel * dt;
        q.x = wrap(q.x, c2.x, 16); q.z = wrap(q.z, c2.z, 16); q.y = wrap(q.y, cam.y + 4, 9);
        if (i < n) {
          float near = clampf((simd_distance(q, cam) - 1.5f) / 4.f, 0, 1);
          sprite(out, q, ax, ay, 2, simd_make_float4(0.22f * near, 0.25f * near, 0.30f * near, 0));
        }
      }
    }
  }
  // ---- the bolt itself: a jagged line far beyond the town, there for the first instant of the flash ----
  if (e.lightning > 0.25f && e.rain > 0.5f && e.season != WINTER) {
    if (boltN == 0) {
      V3 d = v3(cosf(e.boltAz), 0, sinf(e.boltAz)), side = v3(-d.z, 0, d.x), p = d * 1500.f + v3(0, 620, 0);
      for (boltN = 0; boltN < 12; boltN++) { bolt[boltN] = p; p += v3(0, -52, 0) + side * (-45.f + 90.f * rnd()); }
    }
    float b = e.lightning * 7.f;
    for (int i = 0; i + 1 < boltN; i++) {
      V3 a = bolt[i] + v3(cam.x, 0, cam.z), c = bolt[i + 1] + v3(cam.x, 0, cam.z), mid = (a + c) * 0.5f, ay = (c - a) * 0.5f;
      V3 ax = simd_normalize(simd_cross(ay, mid - cam)) * 5.f;
      sprite(out, mid, ax, ay * 1.08f, 2, simd_make_float4(0.75f * b, 0.85f * b, 1.0f * b, 0));
    }
  }
}

// ---------------------------------------------------------------- the look
void envUniforms(const Env &e, float time, simd_float4 &keyDirWet, simd_float4 out[12]) {
  (void)time;
  const V3 sun = sunAt(e.hour), moon = moonAt(e.hour);
  const float s = sun.y, day = e.daylight;
  const float night = 1 - sstep(-0.22f, -0.02f, s);                       // 1 = the night sky as it has always been
  const float twi = std::max(0.f, expf(-(s / 0.17f) * (s / 0.17f)) - 0.01f);   // dusk and dawn
  const float rain = e.rain, storm = sstep(0.6f, 1.f, rain);
  const float cover = clampf(std::max(std::max(day * 0.85f, rain * 0.95f), e.fog * 0.5f) + (e.snowing() ? 0.3f : 0.f), 0, 1);   // an overcast day; cloud comes in with the rain
  const float dim = 1 - 0.38f * rain - 0.12f * storm;                      // daylight under rain cloud

  // key light: the sun by day (weak, through cloud), the moon by night, neither in the blue hour between
  const float sunI = sstep(0.0f, 0.22f, s) * (1 - 0.6f * cover) * dim, moonI = night * sstep(0.02f, 0.18f, moon.y) * (1 - 0.65f * cover * night);
  const bool useSun = s > -0.03f;
  V3 key = useSun ? sun : moon;
  if (key.y < 0.03f) { key.y = 0.03f; key = simd_normalize(key); }
  const float warm = sstep(0.0f, 0.4f, s);                                  // low sun: a little warmer, never orange
  V3 keyCol = useSun ? v3(1.0f, 0.86f + 0.10f * warm, 0.74f + 0.16f * warm) * (1.25f * sunI) : v3(0.50f, 0.68f, 1.0f) * (1.7f * moonI);
  keyDirWet = simd_make_float4(key.x, key.y, key.z, e.wetness);

  // the day and twilight sky (added to the night sky, which fades out as the sun comes up)
  V3 zen = v3(0.30f, 0.37f, 0.46f) * (day * dim) + v3(0.030f, 0.070f, 0.150f) * twi;
  V3 hor = v3(0.56f, 0.62f, 0.66f) * (day * dim) + v3(0.105f, 0.190f, 0.250f) * twi;
  V3 amb = v3(0.50f, 0.58f, 0.68f) * (day * dim * 1.15f) + v3(0.060f, 0.105f, 0.170f) * twi;
  V3 glow = v3(0.34f, 0.25f, 0.24f) * (twi * (1 - 0.7f * rain));           // over the sun: pale rose, kept under the blue
  // haze: the night's own colour while the lamps are on, daylight grey by day; fog and lamp-lit rain brighten it
  V3 fogc = v3(0.040f, 0.064f, 0.105f) * ((0.25f + 0.75f * e.lightsOn) * night * (1 + 0.9f * e.fog) + 0.0f) + v3(0.50f, 0.57f, 0.63f) * (day * dim * 0.92f) + v3(0.070f, 0.120f, 0.170f) * twi;
  fogc += v3(0.35f, 0.42f, 0.60f) * (e.lightning * 0.14f);
  const float fogDensity = 1 + 1.28f * rain + 2.6f * e.fog + (e.snowing() ? 1.2f * rain : 0.f);

  out[0] = simd_make_float4(sun.x, sun.y, sun.z, sstep(-0.03f, 0.05f, s) * (1 - 0.8f * cover));
  out[1] = simd_make_float4(moon.x, moon.y, moon.z, night);
  out[2] = simd_make_float4(keyCol.x, keyCol.y, keyCol.z, e.lightsOn);
  out[3] = simd_make_float4(zen.x, zen.y, zen.z, night * night * (1 - cover));
  out[4] = simd_make_float4(hor.x, hor.y, hor.z, cover);
  out[5] = simd_make_float4(amb.x, amb.y, amb.z, e.windows);
  out[6] = simd_make_float4(fogc.x, fogc.y, fogc.z, fogDensity);
  out[7] = simd_make_float4(e.puddles, e.snow, float(e.season), e.lightning);
  out[8] = simd_make_float4(glow.x, glow.y, glow.z, e.fog);
  out[9] = simd_make_float4(e.litter, e.boltAz, e.drying, e.season == WINTER ? 0.f : 0.25f + 0.75f * sstep(0.02f, 0.5f, rain));
  out[10] = simd_make_float4(e.shoreZ, 0.25f + 0.75f * e.lightsOn * (1 - day), 1 + day * 13.f * dim + twi * 2.5f, day);
  out[11] = simd_make_float4(0, 0, 0, 0);
}

// ---------------------------------------------------------------- summer festival week
// Strings of paper lanterns across the shopping streets (found by their kitchen vents) and a few stalls on the pavement.
// It is one mesh of its own, drawn only in summer; the lanterns are lit with the street lamps.
void buildFestival(Scene &S) {
  using namespace mb;
  const uint32_t first = uint32_t(S.idx.size());
  RNG R(7707);
  const Surf cord{hex(0x16161a), 0.8f}, pole{hex(0x8a2a22), 0.6f}, wood{hex(0x6b4a2c), 0.8f, MAT_WOOD}, cap{hex(0x141414), 0.6f};
  const Surf paperR{hex(0xa81f1a), 0.85f, MAT_PLAIN, hex(0xf23a26), 1.7f}, paperW{hex(0xe9e2d0), 0.85f, MAT_PLAIN, hex(0xffe0b8), 1.9f};
  const uint32_t AWN[] = {0xb3261e, 0x1d4f91, 0xd8a514, 0x2f7d4f};
  int streets = 0, stalls = 0;
  for (size_t ei = 0; ei < S.edges.size() && streets < 14; ei++) {
    const NetEdge &e = S.edges[ei];
    if (e.cls == 0 || e.pts.size() < 24) continue;
    const float hw = e.w / 2, reach = hw + e.walk + 4.f;
    int shops = 0;
    for (auto &sp : S.steam) for (size_t i = 4; i + 4 < e.pts.size(); i += 4) if (fabsf(sp.x - e.pts[i].x) < reach && fabsf(sp.z - e.pts[i].z) < reach) { shops++; break; }
    if (shops < 3 || S.hillAt(e.pts[e.pts.size() / 2].x, e.pts[e.pts.size() / 2].z) > 0.5f) continue;
    streets++;
    if (getenv("NS_WXLOG")) fprintf(stderr, "  festival street at %.0f %.0f tangent %.2f %.2f\n", e.pts[e.pts.size() / 2].x, e.pts[e.pts.size() / 2].z, e.pts[e.pts.size() / 2].tx, e.pts[e.pts.size() / 2].tz);
    for (size_t i = 8; i + 8 < e.pts.size(); i += 9) {
      const RoadSample &q = e.pts[i];
      if (bridgeY(q.x) > 0.01f || fabsf(q.x - RAIL_X) < 14) continue;
      const float y0 = S.height(q.x, q.z), span = hw + 0.6f, top = 5.6f, yaw = atan2f(q.tx, q.tz);
      V3 side = v3(q.tz, 0, -q.tx), c = v3(q.x, y0, q.z);
      for (float sg : {-1.f, 1.f}) box(S, c + side * (sg * span) + v3(0, top / 2 + 0.16f, 0), 0.09f, top, 0.09f, yaw, pole);
      const int N = 9;
      V3 prev = c + side * -span + v3(0, top + 0.1f, 0);
      for (int k = 1; k <= N + 1; k++) {
        float t = float(k) / (N + 1), sag = 0.75f * 4 * t * (1 - t);
        V3 p = c + side * (span * (2 * t - 1)) + v3(0, top + 0.1f - sag, 0), m = (prev + p) * 0.5f, d = p - prev;
        box(S, m, 0.025f, 0.025f, simd_length(d), atan2f(d.x, d.z), cord, -asinf(d.y / simd_length(d)));
        if (k <= N) {
          const Surf &paper = (k + int(i / 9)) % 3 == 0 ? paperW : paperR;
          V3 lc = p - v3(0, 0.30f, 0);
          box(S, lc, 0.26f, 0.36f, 0.26f, yaw + 0.5f, paper, 0, true);
          box(S, lc + v3(0, 0.215f, 0), 0.20f, 0.05f, 0.20f, yaw + 0.5f, cap);
          box(S, lc - v3(0, 0.215f, 0), 0.20f, 0.05f, 0.20f, yaw + 0.5f, cap, 0, true);
        }
        prev = p;
      }
      // a stall now and then, back against the shop fronts
      if (R.chance(0.3f) && stalls < 40) {
        stalls++;
        const float sg = R.chance(0.5f) ? 1.f : -1.f, w = 2.4f, dp = 1.3f;
        V3 sc = c + side * (sg * (hw + e.walk - 0.2f)) + v3(0, 0.16f, 0);
        const float sy = yaw + (sg > 0 ? float(M_PI) / 2 : -float(M_PI) / 2);   // its counter faces the road
        const Col ac = hex(R.pick(AWN));
        for (float sx : {-1.f, 1.f}) for (float sz : {-1.f, 1.f}) box(S, sc + rotY(sx * (w / 2 - 0.04f), 1.1f, sz * (dp / 2 - 0.04f), sy), 0.06f, 2.2f, 0.06f, sy, wood);
        box(S, sc + rotY(0, 0.9f, dp / 2 - 0.2f, sy), w, 0.08f, 0.5f, sy, wood);                                   // counter
        box(S, sc + rotY(0, 0.45f, dp / 2 - 0.02f, sy), w, 0.86f, 0.04f, sy, {ac, 0.85f});                        // its cloth skirt
        for (int st = 0; st < 6; st++) box(S, sc + rotY((st - 2.5f) * (w / 6), 2.32f, 0.12f, sy), w / 6, 0.06f, dp + 0.5f, sy, {st % 2 ? ac : hex(0xe8e2d2), 0.85f}, 0.16f, true);   // striped awning
        box(S, sc + rotY(0, 1.55f, -dp / 2 + 0.03f, sy), w - 0.2f, 1.2f, 0.03f, sy, {hex(0x3a2c20), 0.9f, MAT_PLAIN, hex(0xffc98a), 0.9f});   // the lit back of the stall
        box(S, sc + rotY(0, 2.05f, dp / 2 - 0.1f, sy), w * 0.8f, 0.07f, 0.07f, sy, {hex(0xf0e8d8), 0.5f, MAT_PLAIN, hex(0xffe2b0), 5.f});      // a strip light under the awning
        for (float sx : {-0.8f, 0.f, 0.8f}) box(S, sc + rotY(sx, 1.02f, dp / 2 - 0.2f, sy), 0.34f, 0.16f, 0.28f, sy, {hex(R.chance(0.5f) ? 0xc9a25a : 0x9a3b2a), 0.7f});   // trays of food
      }
    }
  }
  S.festival = {first, uint32_t(S.idx.size()) - first};
  if (getenv("NS_WXLOG")) fprintf(stderr, "festival: %d streets, %d stalls, %u triangles\n", streets, stalls, S.festival.count / 3);
}
