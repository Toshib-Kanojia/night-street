// The tuning garage: what can be chosen, what each choice does to the car's physics, how the tuned (and worn, dirty, damaged)
// car is drawn, the save file, and the two garage screens. The meshes come from garagekit.cpp.
#include "garagekit.h"
#include "meshbuild.h"
#include "physics.h"
#include <cstdio>
#include <cstring>
#include <mach-o/dyld.h>

using namespace mb;

namespace {
const float PI = 3.14159265f;
float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
simd_float4x4 operator*(const simd_float4x4 &a, const simd_float4x4 &b) { return simd_mul(a, b); }
simd_float4x4 translate(V3 t) { simd_float4x4 m = matrix_identity_float4x4; m.columns[3] = simd_make_float4(t.x, t.y, t.z, 1); return m; }
simd_float4x4 scalem(float x, float y, float z) { simd_float4x4 m = matrix_identity_float4x4; m.columns[0].x = x; m.columns[1].y = y; m.columns[2].z = z; return m; }
simd_float4x4 rotAxis(V3 a, float ang) {
  a = simd_normalize(a); float c = cosf(ang), s = sinf(ang), t = 1 - c;
  return simd_matrix(simd_make_float4(t * a.x * a.x + c, t * a.x * a.y + s * a.z, t * a.x * a.z - s * a.y, 0), simd_make_float4(t * a.x * a.y - s * a.z, t * a.y * a.y + c, t * a.y * a.z + s * a.x, 0),
                     simd_make_float4(t * a.x * a.z + s * a.y, t * a.y * a.z - s * a.x, t * a.z * a.z + c, 0), simd_make_float4(0, 0, 0, 1));
}
simd_float4x4 rotYm(float a) { return rotAxis(v3(0, 1, 0), a); }
V3 col3(const simd_float4x4 &m, int c) { return v3(m.columns[c].x, m.columns[c].y, m.columns[c].z); }

// ---------------------------------------------------------------- what can be chosen
struct Opt { const char *key, *name; int tab, lo, hi, def; const char *const *names; const char *hint; };
const char *const N_WHEEL[] = {"Factory", "RS-6 six spoke", "Multi ten", "Cross mesh", "Star five", "Deep dish", "Twin five", "Turbine"};
const char *const N_SIZE[] = {"-1 inch", "Standard", "+1 inch", "+2 inch"};
const char *const N_PROFILE[] = {"Low", "Medium", "Tall"};
const char *const N_RIMCOL[] = {"Silver", "Gunmetal", "Gloss black", "White", "Bronze", "Gold"};
const char *const N_CALIPER[] = {"Red", "Yellow", "Blue", "Black", "Silver", "Green"};
const char *const N_RIDE[] = {"Standard", "-15 mm", "-30 mm", "-45 mm", "-60 mm"};
const char *const N_CAMBER[] = {"0.0°", "-1.0°", "-2.0°", "-3.0°", "-4.5°"};
const char *const N_TRACK[] = {"Standard", "+10 mm", "+20 mm", "+35 mm"};
const char *const N_SPLIT[] = {"None", "Lip", "Race splitter"};
const char *const N_SKIRT[] = {"None", "Street", "Carbon blade"};
const char *const N_WING[] = {"Factory", "None", "Ducktail", "GT wing", "High GT wing"};
const char *const N_EXH[] = {"Factory", "Polished", "Twin polished", "Burnt titanium", "Twin titanium"};
const char *const N_PAINT[] = {"Factory", "Arctic white", "Gunmetal", "Midnight black", "Bayside blue", "Midnight purple", "Racing red", "Forest green", "Championship yellow", "Lightning silver", "Aqua teal", "Sakura pink", "Sunset orange"};
const uint32_t PAINT[] = {0xd6d6d2, 0x3a3d42, 0x0b0b0d, 0x1f5fc8, 0x3a1a5c, 0xc41d24, 0x0f4a30, 0xf2c81e, 0xb8bcc2, 0x16a39a, 0xe88aa8, 0xe86a1a};
const uint32_t RIMCOL[] = {0xc8ccd2, 0x4a4d52, 0x0d0d0f, 0xf0f0ee, 0x8a6a3a, 0xc9a23a}, CALIPER[] = {0xc41d24, 0xf2c81e, 0x1f5fc8, 0x151517, 0xa8acb0, 0x1a8a4a};
const char *const N_FINISH[] = {"Gloss", "Metallic", "Pearl", "Matte", "Satin"};
const char *const N_LIVERY[] = {"Plain", "Factory", "Twin stripes", "Side sweep + number", "Street stripe", "Club racer", "Sponsor pack"};
const char *const N_GLASS[] = {"Factory", "Mirror chrome", "Blue", "Green", "Violet", "Light smoke"};
const char *const N_HEAD[] = {"Halogen", "Pure white", "Ice blue", "Selective yellow", "Violet"};
const char *const N_GLOW[] = {"Off", "Ice blue", "Aqua", "Violet", "White", "Red"};
const char *const N_TURBO[] = {"Standard", "Small, quick spool", "Medium", "Big single, laggy"};
const char *const N_FINAL[] = {"-2 long", "-1", "Standard", "+1", "+2 short"};
const char *const N_GEARS[] = {"Standard", "Close ratio", "Long top gears"};
const char *const N_DIFF[] = {"Open", "Standard", "Tight", "Locked"};
const char *const N_COMP[] = {"Comfort", "Sport", "Semi-slick", "Slick"};
const char *const N_BIAS[] = {"Front ++", "Front +", "Standard", "Rear +", "Rear ++"};
const char *const N_STIFF[] = {"-2 soft", "-1", "Standard", "+1", "+2 stiff"};
const char *const TABS[] = {"WHEELS", "STANCE", "BODY", "PAINT", "ENGINE", "CHASSIS"};
const int NTABS = 6;
const Opt OPT[T_COUNT] = {
    {"wheel", "Wheel design", 0, 0, 7, 0, N_WHEEL, "Seven designs, built to fit the car"},
    {"size", "Rim size", 0, -1, 2, 0, N_SIZE, "Bigger rims: sharper, a little heavier on the eye"},
    {"profile", "Tyre profile", 0, 0, 2, 1, N_PROFILE, "Sidewall height. Changes the rolling radius, and so the gearing"},
    {"rimcol", "Rim colour", 0, 0, 5, 0, N_RIMCOL, "Paint for the fitted wheels"},
    {"caliper", "Caliper colour", 0, 0, 5, 0, N_CALIPER, "The brake calipers behind the spokes"},
    {"ride", "Ride height", 1, 0, 4, 0, N_RIDE, "Lower the body on its wheels"},
    {"camber", "Camber", 1, 0, 4, 0, N_CAMBER, "A little adds cornering bite. A lot is for show"},
    {"track", "Track width", 1, 0, 3, 0, N_TRACK, "Spacers push the wheels out to the arches: steadier, lazier to turn"},
    {"splitter", "Front splitter", 2, 0, 2, 0, N_SPLIT, "Front downforce, a touch more drag"},
    {"skirts", "Side skirts", 2, 0, 2, 0, N_SKIRT, "Close the gap along the sills"},
    {"wing", "Rear wing", 2, 0, 4, 0, N_WING, "Rear downforce steadies the tail at speed; costs top end"},
    {"exhaust", "Exhaust tips", 2, 0, 4, 0, N_EXH, "Polished steel or burnt titanium, where the car's own pipes come out"},
    {"paint", "Paint", 3, 0, 12, 0, N_PAINT, "Factory keeps the colour the car came in. A respray covers the car's own graphics"},
    {"finish", "Finish", 3, 0, 4, 0, N_FINISH, "How the lacquer takes the light"},
    {"livery", "Livery", 3, -1, 5, 0, N_LIVERY, "The car's own graphics, a plain body, or stripes and stickers over the paint"},
    {"glass", "Window tint", 3, 0, 5, 0, N_GLASS, "Film on the glass"},
    {"head", "Headlight colour", 3, 0, 4, 0, N_HEAD, "Lamps and beams"},
    {"glow", "Underglow", 3, 0, 5, 0, N_GLOW, "Neon under the sills"},
    {"turbo", "Turbo", 4, 0, 3, 0, N_TURBO, "More torque on boost, less off it, and the wait in between"},
    {"final", "Final drive", 4, -2, 2, 0, N_FINAL, "Short: punch out of corners. Long: top speed"},
    {"gears", "Gear set", 4, 0, 2, 0, N_GEARS, "How the six ratios are spaced"},
    {"diff", "Differential", 4, 0, 3, 1, N_DIFF, "Locked drives both wheels alike: easy to slide, hard to turn in"},
    {"tyref", "Front tyres", 5, 0, 3, 1, N_COMP, "Grip at the front: turn-in"},
    {"tyrer", "Rear tyres", 5, 0, 3, 1, N_COMP, "Grip at the rear: traction, and how readily the tail lets go"},
    {"bias", "Brake bias", 5, -2, 2, 0, N_BIAS, "Rearward bias turns the car on the brakes"},
    {"springs", "Springs", 5, -2, 2, 0, N_STIFF, "Stiffer: quicker to answer, harsher over bumps"},
    {"dampers", "Dampers", 5, -2, 2, 0, N_STIFF, "How fast the body settles"},
    {"antiroll", "Anti-roll bars", 5, -2, 2, 0, N_STIFF, "Less roll, less forgiveness"},
};
const float RIDE[] = {0, 0.015f, 0.030f, 0.045f, 0.060f}, CAMBER[] = {0, 0.0175f, 0.035f, 0.052f, 0.0785f}, TRACKW[] = {0, 0.010f, 0.020f, 0.035f};
const char *CAR_NAME[4] = {"MAZDA RX-7", "NISSAN SKYLINE GT-R", "TOYOTA GR SUPRA GT", "MITSUBISHI LANCER EVO"};

struct WheelDims { float R, rimR, width; int tyre; };
WheelDims wheelDims(float R0, float w0, const Tune &t) {
  float rim = R0 * (0.74f + 0.04f * t.v[T_WHEELSIZE]), sw = R0 * (0.19f + 0.07f * t.v[T_PROFILE]);
  WheelDims d; d.R = clampf(rim + sw, 0.97f * R0, 1.03f * R0);   // (plus-sizing keeps the rolling radius: the arches are cut for it)
  float k = rim / d.R; d.tyre = 0;
  for (int i = 1; i < 5; i++) if (fabsf(TYRE_K[i] - k) < fabsf(TYRE_K[d.tyre] - k)) d.tyre = i;
  d.rimR = TYRE_K[d.tyre] * d.R; d.width = w0 * (1 + 0.04f * t.v[T_WHEELSIZE]);
  return d;
}

std::string gSavePath; bool gSaveSet = false;
std::string savePath() {
  if (gSaveSet) return gSavePath;
  char buf[4096]; uint32_t n = sizeof buf;
  if (_NSGetExecutablePath(buf, &n) != 0) return "";
  std::string p = buf; size_t s = p.rfind('/');
  return (s == std::string::npos ? std::string(".") : p.substr(0, s)) + "/garage.txt";
}
// "wheel=3 wing=2 dirt=0.4 ..." (spaces or commas between)
void parse(const char *line, Tune &t, Wear &w) {
  std::string s = line;
  for (size_t i = 0; i < s.size();) {
    while (i < s.size() && (s[i] == ' ' || s[i] == ',' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r')) i++;
    size_t e = i; while (e < s.size() && s[e] != ' ' && s[e] != ',' && s[e] != '\t' && s[e] != '\n' && s[e] != '\r') e++;
    std::string tok = s.substr(i, e - i); i = e;
    size_t q = tok.find('=');
    if (q == std::string::npos) continue;
    std::string k = tok.substr(0, q); float val = float(atof(tok.c_str() + q + 1));
    for (int o = 0; o < T_COUNT; o++) if (k == OPT[o].key) t.v[o] = std::max(OPT[o].lo, std::min(OPT[o].hi, int(lroundf(val))));
    if (k == "dirt") w.dirt = clampf(val, 0, 1); else if (k == "tyrewear") w.tyre = clampf(val, 0, 1); else if (k == "km") w.km = std::max(0.f, val);
    else if (k == "dmgf") w.dmg[0] = clampf(val, 0, 1); else if (k == "dmgr") w.dmg[1] = clampf(val, 0, 1); else if (k == "dmgl") w.dmg[2] = clampf(val, 0, 1); else if (k == "dmgx") w.dmg[3] = clampf(val, 0, 1);
  }
}
void sprite(FrameData &out, V3 c, V3 ax, V3 ay, float kind, simd_float4 col) {
  static const float Q[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
  for (auto &q : Q) { V3 p = c + ax * q[0] + ay * q[1]; out.particles.push_back({{p.x, p.y, p.z}, kind, {q[0] * 0.5f + 0.5f, q[1] * 0.5f + 0.5f}, {0, 0}, {col.x, col.y, col.z, col.w}}); }
}
// what a value is called on this car (a car with no wing or graphics of its own has nothing "factory" about them)
const char *optName(int car, int o, int v) {
  const CarKit &C = garageKit().of(car);
  if (o == T_LIVERY && v == 0 && !C.graphics) return "None";
  if (o == T_WING && v == 1 && !C.wing.count) return "None";
  return OPT[o].names[v - OPT[o].lo];
}
// tests (garagesheet.mm): what the garage screen shows next
struct TestOv { bool fresh = false, cam = false, light = false, raw = false; int car = -1, mode = 0; Tune tune; Wear wear; float az = 0.6f, el = 0.2f, dist = 6; V3 look = {0, 0.55f, 0}; } gTest;
}  // namespace

// "car=1 mode=1 tune=wheel=3,wing=2,dirt=0.5 az=35 el=12 dist=5.5 look=0,0.5,0 light=1 label=..." (the tune uses the save file's words)
void garageTestSet(const char *spec) {
  gTest = TestOv(); gTest.fresh = true;
  std::string s = spec;
  for (size_t i = 0; i < s.size();) {
    while (i < s.size() && s[i] == ' ') i++;
    size_t e = s.find(' ', i); if (e == std::string::npos) e = s.size();
    std::string tok = s.substr(i, e - i); i = e;
    size_t q = tok.find('='); if (q == std::string::npos) continue;
    std::string k = tok.substr(0, q); const char *v = tok.c_str() + q + 1;
    if (k == "car") gTest.car = atoi(v); else if (k == "mode") gTest.mode = atoi(v); else if (k == "tune") parse(v, gTest.tune, gTest.wear);
    else if (k == "az") { gTest.az = float(atof(v)) * PI / 180; gTest.cam = true; } else if (k == "el") gTest.el = float(atof(v)) * PI / 180; else if (k == "dist") gTest.dist = float(atof(v));
    else if (k == "look") { float l[3] = {0, 0.55f, 0}; sscanf(v, "%f,%f,%f", &l[0], &l[1], &l[2]); gTest.look = v3(l[0], l[1], l[2]); } else if (k == "light") gTest.light = atoi(v) != 0; else if (k == "raw") gTest.raw = atoi(v) != 0;
    else if (k == "label") break;
  }
}

Tune::Tune() { for (int i = 0; i < T_COUNT; i++) v[i] = OPT[i].def; }

// ---------------------------------------------------------------- what fits which car
// Every car has its own list of what can be chosen (garagekit.cpp measures the bodywork and knows each model): a value that would
// clip, double up with a factory part or sit wrongly on that car is simply not on its list.
bool garageAllowed(int car, int o, int v) {
  if (o < 0 || o >= T_COUNT || v < OPT[o].lo || v > OPT[o].hi) return false;
  return !garageKit().ok || (garageKit().of(car).allow[o] >> (v - OPT[o].lo) & 1u) != 0;
}
int garageStep(int car, int o, int v, int dir) {
  int n = OPT[o].hi - OPT[o].lo + 1;
  for (int k = 0; k < n; k++) { v = OPT[o].lo + ((v - OPT[o].lo) + (dir > 0 ? 1 : n - 1)) % n; if (garageAllowed(car, o, v)) break; }
  return v;
}
// makes a tune one that the car can wear: values that are not on its list fall back to the nearest that is. changed: the option the
// player has just touched (-1: none), which wins where two options depend on each other.
void garageFit(int car, Tune &t, int changed) {
  for (int o = 0; o < T_COUNT; o++) {
    t.v[o] = std::max(OPT[o].lo, std::min(OPT[o].hi, t.v[o]));
    if (garageAllowed(car, o, t.v[o])) continue;
    int best = OPT[o].def, bd = 1 << 20;
    for (int v = OPT[o].lo; v <= OPT[o].hi; v++) if (garageAllowed(car, o, v) && abs(v - t.v[o]) < bd) { bd = abs(v - t.v[o]); best = v; }
    t.v[o] = best;
  }
  // the car's own graphics come in the car's own colour: a respray covers them, and asking for them back brings the factory paint
  if (garageKit().ok && garageKit().of(car).graphics && t.v[T_LIVERY] == 0 && t.v[T_PAINT] != 0) { if (changed == T_LIVERY) t.v[T_PAINT] = 0; else t.v[T_LIVERY] = -1; }
}

// ---------------------------------------------------------------- the tune → the physics
// Everything here is a multiplier or an offset on whatever the standard car is, so the base numbers can be retuned freely.
void applyTune(PhysCarSetup &s, const Tune &t) {
  // wheels and stance
  WheelDims wd = wheelDims(s.wheelR, s.wheelW, t);
  s.wheelR = wd.R; s.wheelW = wd.width;
  s.track += TRACKW[t.v[T_TRACK]];
  s.rideDrop = RIDE[t.v[T_RIDE]];
  static const float CAMG[] = {1, 1.02f, 1.03f, 1.0f, 0.94f};               // a little negative camber helps the loaded tyre; a lot runs it on its edge
  s.gripF *= CAMG[t.v[T_CAMBER]]; s.gripR *= 0.5f + 0.5f * CAMG[t.v[T_CAMBER]];
  s.maxSteer *= 1 - 0.6f * TRACKW[t.v[T_TRACK]];
  // aero
  static const float SPL_DF[] = {0, 0.12f, 0.30f}, SPL_CD[] = {0, 0.008f, 0.02f}, WING_DF[] = {0, 0, 0.14f, 0.45f, 0.70f}, WING_CD[] = {0, 0, 0.01f, 0.045f, 0.075f};
  s.downforce += SPL_DF[t.v[T_SPLITTER]] + WING_DF[t.v[T_WING]]; s.dragArea += SPL_CD[t.v[T_SPLITTER]] + WING_CD[t.v[T_WING]] - 0.006f * (t.v[T_SKIRTS] > 0);
  // engine: a turbo adds torque on boost, takes some away off it, and makes you wait (physics.cpp runs the boost)
  static const float TB_GAIN[] = {0, 0.14f, 0.28f, 0.48f}, TB_SPOOL[] = {5, 6.5f, 3.4f, 1.9f}, TB_KNEE[] = {0.3f, 0.28f, 0.40f, 0.54f};
  s.turbo = TB_GAIN[t.v[T_TURBO]]; s.turboSpool = TB_SPOOL[t.v[T_TURBO]]; s.turboKnee = TB_KNEE[t.v[T_TURBO]];
  // drivetrain
  s.finalDrive *= 1 + 0.075f * t.v[T_FINAL];
  static const float GEARS[3][6] = {{1, 1, 1, 1, 1, 1}, {0.90f, 0.95f, 1.0f, 1.05f, 1.10f, 1.15f}, {1, 1, 0.97f, 0.93f, 0.89f, 0.85f}};
  for (int g = 0; g < 6; g++) s.gearScale[g] *= GEARS[t.v[T_GEARS]][g];
  static const float DIFF[] = {1e30f, 0, 1.15f, 1.01f};
  s.diffSlip = DIFF[t.v[T_DIFF]];
  if (t.v[T_DIFF] == 3) s.powerGrip *= 0.94f;                                // a locked axle scrubs: the tail lets go sooner under power
  // tyres, brakes, springs
  static const float COMP[] = {0.93f, 1.0f, 1.06f, 1.12f};
  s.gripF *= COMP[t.v[T_TYREF]]; s.gripR *= COMP[t.v[T_TYRER]]; s.powerGrip = std::min(0.98f, s.powerGrip * (0.5f + 0.5f * COMP[t.v[T_TYRER]]));
  s.brakeF *= 1 - 0.10f * t.v[T_BRAKEBIAS]; s.brakeR *= 1 + 0.25f * t.v[T_BRAKEBIAS];
  s.suspFreqF *= 1 + 0.12f * t.v[T_SPRINGS]; s.suspFreqR *= 1 + 0.12f * t.v[T_SPRINGS];
  s.suspDamp = std::min(0.98f, s.suspDamp * (1 + 0.16f * t.v[T_DAMPERS]));
  s.antiRoll *= 1 + 0.25f * t.v[T_ANTIROLL];
  if (getenv("NS_TUNEDBG")) fprintf(stderr, "TUNE wheelR %.3f track %.3f drop %.3f grip %.3f/%.3f downforce %.2f drag %.3f turbo %.2f spool %.1f knee %.2f final x%.3f gears x%.2f..%.2f diff %.3g brakes x%.2f/%.2f springs %.2f/%.2f damp %.2f roll %.0f\n", s.wheelR, s.track, s.rideDrop, s.gripF, s.gripR,
                                   s.downforce, s.dragArea, s.turbo, s.turboSpool, s.turboKnee, s.finalDrive, s.gearScale[0], s.gearScale[5], s.diffSlip, s.brakeF, s.brakeR, s.suspFreqF, s.suspFreqR, s.suspDamp, s.antiRoll);
}

// ---------------------------------------------------------------- drawing a car as tuned
CarPose garagePose(const Scene &S, int car, const Tune &t, const simd_float4x4 &at, float steer) {
  const CarModel &M = S.cars[size_t(car) % S.cars.size()];
  WheelDims wd = wheelDims(M.wheelR, std::max(0.2f, M.tireW), t);
  CarPose P; P.body = at * translate(v3(0, -RIDE[t.v[T_RIDE]], 0));
  int k = 0;
  for (float z : {M.zF, M.zR}) for (float sx : {-1.f, 1.f}) P.wheel[k++] = at * translate(v3(sx * (M.track + TRACKW[t.v[T_TRACK]]), wd.R, z)) * rotYm(z > 0 ? steer : 0);
  return P;
}
void garageDrawCar(FrameData &out, const PushFn &push, const Scene &S, int car, const Tune &t, const Wear &w, const CarPose &P, float time) {
  const GarageKit &K = garageKit();
  car &= 3;
  const CarKit &C = K.of(car); const CarModel &M = S.cars[size_t(car) % S.cars.size()];
  Col pc = t.v[T_PAINT] > 0 ? hex(PAINT[t.v[T_PAINT] - 1]) : Col{M.paint[0], M.paint[1], M.paint[2]};
  simd_float4 paint = simd_make_float4(pc.r, pc.g, pc.b, 1), white = simd_make_float4(1, 1, 1, 1);
  simd_float4 fx = simd_make_float4(1, w.dirt, float(t.v[T_FINISH]), float(t.v[T_GLASS] + 8 * t.v[T_HEADLIGHT]));
  simd_float4 fx2 = simd_make_float4(w.dmg[0], w.dmg[1], w.dmg[2], w.dmg[3]), fx3 = simd_make_float4(std::max(C.frontZ, -C.rearZ), C.halfW, C.graphics && (t.v[T_LIVERY] != 0 || t.v[T_PAINT] != 0) ? 1.f : 0.f, (M.zF - M.zR) * 0.5f);   // z: paint over the model's own livery; w: where the axles are (for the dirt the wheels throw)
  auto add = [&](MeshRange r, const simd_float4x4 &m, simd_float4 tint, float kind, bool rt) {
    if (!r.count) return;
    uint32_t i = push(m, tint);
    InstanceData &I = out.inst[i]; I.fx = fx; I.fx.x = kind; I.fx2 = fx2; I.fx3 = fx3;
    out.draws.push_back({r, i, 1, rt});
  };
  // a bumper that has taken enough hangs from one corner
  float hangF = clampf((w.dmg[0] - 0.7f) / 0.3f, 0, 1), hangR = clampf((w.dmg[1] - 0.7f) / 0.3f, 0, 1), sg = w.dmg[2] >= w.dmg[3] ? 1.f : -1.f;
  auto hang = [&](float h, float z, float yb, float fwd) {
    if (h <= 0) return matrix_identity_float4x4;
    float a = h * std::min(0.2f, (yb - 0.03f) / (1.7f * C.halfW)) * (1 + 0.05f * sinf(time * 7.f));
    V3 piv = v3(-sg * 0.85f * C.halfW, 0.47f, z);
    return translate(piv) * rotAxis(v3(0, 0, 1), -sg * a) * rotAxis(v3(0, 1, 0), fwd * sg * a * 0.6f) * translate(-piv);
  };
  simd_float4x4 mF = P.body * hang(hangF, M.zF + M.wheelR + 0.12f, C.bumpYF, -1), mR = P.body * hang(hangR, M.zR - M.wheelR - 0.12f, C.bumpYR, 1);
  bool ownTips = t.v[T_EXHAUST] == 0 || !C.exhaust[t.v[T_EXHAUST] - 1].count;
  if (C.split && (t.v[T_WING] != 0 || !ownTips || hangF > 0 || hangR > 0)) {
    add(C.core, P.body, paint, 1, true);
    if (t.v[T_WING] == 0) add(C.wing, P.body, paint, 1, true);
    add(C.bumpF, mF, paint, 1, true); add(C.bumpR, mR, paint, 1, true);
    if (ownTips) add(C.tips, mR, paint, 1, true);
  } else add(M.body, P.body, paint, 1, true);
  if (t.v[T_SPLITTER] > 0) add(C.splitter[t.v[T_SPLITTER] - 1], mF, paint, 4, false);
  if (t.v[T_SKIRTS] > 0) add(C.skirt[t.v[T_SKIRTS] - 1], P.body, paint, 4, false);
  if (t.v[T_WING] >= 2) add(C.wingPart[t.v[T_WING] - 2], P.body, paint, 4, true);
  if (t.v[T_EXHAUST] > 0) add(C.exhaust[t.v[T_EXHAUST] - 1], mR, white, 4, false);
  if (t.v[T_LIVERY] > 0) { float lum = 0.3f * pc.r + 0.6f * pc.g + 0.1f * pc.b; add(C.livery[t.v[T_LIVERY] - 1], P.body, lum > 0.2f ? simd_make_float4(0.012f, 0.012f, 0.014f, 1) : simd_make_float4(0.9f, 0.9f, 0.88f, 1), 4, false); }

  // wheels: the factory ones, or a fitted rim and tyre; a disc and caliper behind each
  WheelDims wd = wheelDims(M.wheelR, std::max(0.2f, M.tireW), t);
  wd.width = std::min(0.27f, wd.width * 0.86f);   // (the models' measured tyre width includes a margin)
  int design = t.v[T_WHEEL];
  V3 up = simd_normalize(col3(P.body, 1)), fwd = simd_normalize(col3(P.body, 2));
  simd_float4x4 wm[4];
  for (int k = 0; k < 4; k++) {
    float sx = (k & 1) ? 1.f : -1.f, cam = CAMBER[t.v[T_CAMBER]] * (k < 2 ? 1.f : 0.75f);
    wm[k] = P.wheel[k];
    if (cam > 0) { V3 c0 = col3(wm[k], 3); wm[k] = translate(c0 + up * (wd.width * 0.5f * sinf(cam) - wd.R * (1 - cosf(cam)))) * rotAxis(fwd, sx * cam) * translate(-c0) * wm[k]; }   // leans about its hub (the tyre's face stays where the arch wants it), and stands on its inner shoulder
  }
  fx2 = simd_make_float4(0, 0, 0, 0);
  auto four = [&](MeshRange r, simd_float4 tint, float kind, bool rt, const std::function<simd_float4x4(int)> &mat, bool heat = false) {
    if (!r.count) return;
    uint32_t first = 0;
    for (int k = 0; k < 4; k++) { uint32_t i = push(mat(k), tint); InstanceData &I = out.inst[i]; I.fx = fx; I.fx.x = kind; if (heat) I.fx.z = w.heat[k < 2 ? 0 : 1]; else if (kind == 4) I.fx.z = 0; I.fx2 = fx2; I.fx3 = fx3; if (k == 0) first = i; }
    out.draws.push_back({r, first, 4, rt});
  };
  auto outer = [&](int k) { return (k & 1) ? wm[k] : wm[k] * rotYm(PI); };   // meshes with their face on +x, turned round for the -x side
  if (design == 0 || !K.ok) { float s = wd.R / M.wheelR; four(M.wheel, white, 2, true, [&](int k) { return (M.mirrorWheel ? outer(k) : wm[k]) * scalem(1, s, s); }); }
  else {
    Col rc = hex(RIMCOL[t.v[T_RIMCOL]]);
    four(K.rim[design - 1], simd_make_float4(rc.r, rc.g, rc.b, 1), 2, true, [&](int k) { return outer(k) * scalem(wd.width, wd.rimR, wd.rimR); });
    four(K.tyre[wd.tyre], white, 2, true, [&](int k) { return outer(k) * scalem(wd.width, wd.R, wd.R); });
  }
  if (K.ok) {
    float rimR = design == 0 ? 0.72f * wd.R : wd.rimR, discR = std::min(0.19f, 0.76f * rimR), off = design == 0 ? 0.02f : std::min(0.035f, K.rimFace[design - 1] * wd.width - 0.05f);
    four(K.disc, white, 3, false, [&](int k) { return wm[k] * translate(v3(((k & 1) ? 1.f : -1.f) * off, 0, 0)) * scalem(((k & 1) ? 1.f : -1.f) * 0.028f, discR, discR); }, true);
    Col cc = hex(CALIPER[t.v[T_CALIPER]]);
    four(K.caliper, simd_make_float4(cc.r, cc.g, cc.b, 1), 4, false, [&](int k) {
      V3 X = simd_normalize(col3(wm[k], 0)), Y = simd_normalize(up - X * simd_dot(up, X)), Z = simd_cross(X, Y), p = col3(wm[k], 3);
      simd_float4x4 hub = simd_matrix(simd_make_float4(X.x, X.y, X.z, 0), simd_make_float4(Y.x, Y.y, Y.z, 0), simd_make_float4(Z.x, Z.y, Z.z, 0), simd_make_float4(p.x, p.y, p.z, 1));
      return hub * translate(v3(((k & 1) ? 1.f : -1.f) * off, 0, 0)) * scalem(0.028f, discR, (k < 2 ? 1.f : -1.f) * discR);
    });
  }
}
bool Garage::drawPlayer(FrameData &out, const PushFn &push, const Scene &S, int c, const simd_float4x4 &body, const simd_float4x4 *wheel, float time) const {
  if (!garageKit().ok || S.cars.empty()) return false;
  CarPose P; P.body = body; for (int k = 0; k < 4; k++) P.wheel[k] = wheel[k];
  garageDrawCar(out, push, S, c, tune[c & 3], wear[c & 3], P, time);
  return true;
}
simd_float4 Garage::headColour(int c) const {
  static const simd_float4 HC[] = {{1, 1, 1, 1}, {1.0f, 1.08f, 1.22f, 1}, {0.68f, 0.96f, 1.42f, 1}, {1.1f, 1.0f, 0.42f, 1}, {0.86f, 0.70f, 1.45f, 1}};
  return HC[tune[c & 3].v[T_HEADLIGHT]];
}
simd_float4 Garage::glowColour(int c) const {
  static const simd_float4 GC[] = {{0, 0, 0, 0}, {0.10f, 0.55f, 1.4f, 1}, {0.05f, 1.1f, 0.85f, 1}, {0.7f, 0.15f, 1.4f, 1}, {0.9f, 0.95f, 1.1f, 1}, {1.4f, 0.06f, 0.05f, 1}};
  return GC[tune[c & 3].v[T_UNDERGLOW]];
}

// ---------------------------------------------------------------- the save file, and the test hooks
void garageSetSave(const std::string &path) { gSavePath = path; gSaveSet = true; }
void Garage::init(const Scene &) {
  std::string p = savePath();
  if (!p.empty()) if (FILE *f = fopen(p.c_str(), "r")) {
    char line[2048];
    while (fgets(line, sizeof line, f)) { int c = -1, n = 0; if (sscanf(line, "car %d %n", &c, &n) == 1 && c >= 0 && c < 4) parse(line + n, tune[c], wear[c]); }
    fclose(f);
  }
  // tests: NS_TUNE="wheel=3 wing=3" (same words as the save file), NS_DIRT, NS_TYREWEAR, NS_DAMAGE="front,rear,left,right", NS_HEAT; NS_TUNECAR limits them to one car
  int only = getenv("NS_TUNECAR") ? atoi(getenv("NS_TUNECAR")) : -1;
  for (int c = 0; c < 4; c++) {
    if (only >= 0 && c != only) continue;
    if (const char *e = getenv("NS_TUNE")) parse(e, tune[c], wear[c]);
    if (const char *e = getenv("NS_DIRT")) wear[c].dirt = clampf(float(atof(e)), 0, 1);
    if (const char *e = getenv("NS_TYREWEAR")) wear[c].tyre = clampf(float(atof(e)), 0, 1);
    if (const char *e = getenv("NS_DAMAGE")) { float d[4] = {0, 0, 0, 0}; sscanf(e, "%f,%f,%f,%f", &d[0], &d[1], &d[2], &d[3]); for (int k = 0; k < 4; k++) wear[c].dmg[k] = clampf(d[k], 0, 1); }
    if (const char *e = getenv("NS_HEAT")) wear[c].heat[0] = wear[c].heat[1] = float(atof(e));
  }
  if (getenv("NS_HEAT")) force[0] = float(atof(getenv("NS_HEAT")));
  for (int c = 0; c < 4; c++) garageFit(c, tune[c], -1);   // (an old save file, or a car whose model has changed)
  dirty = false;
}
void Garage::save() {
  dirty = false;
  std::string p = savePath();
  if (p.empty()) return;
  FILE *f = fopen(p.c_str(), "w");
  if (!f) return;
  fprintf(f, "# Night Street garage: one line per car (0 RX-7, 1 Skyline, 2 Supra, 3 Lancer). Plain text; delete the file to start again.\n");
  for (int c = 0; c < 4; c++) {
    fprintf(f, "car %d", c);
    for (int o = 0; o < T_COUNT; o++) fprintf(f, " %s=%d", OPT[o].key, tune[c].v[o]);
    fprintf(f, " dirt=%.3f tyrewear=%.3f dmgf=%.3f dmgr=%.3f dmgl=%.3f dmgx=%.3f km=%.2f\n", wear[c].dirt, wear[c].tyre, wear[c].dmg[0], wear[c].dmg[1], wear[c].dmg[2], wear[c].dmg[3], wear[c].km);
  }
  fclose(f);
}
Garage::~Garage() { if (dirty) save(); }

// ---------------------------------------------------------------- driving: grime, tyres, brakes, knocks
bool Garage::drive(const Scene &S, int c, float dt, const PhysCarState &pcs, float brake, float rain, bool offRoad, simd_float3 dv) {
  static const float kDirt = getenv("NS_DIRTRATE") ? float(atof(getenv("NS_DIRTRATE"))) : 1.f, kWear = getenv("NS_WEARRATE") ? float(atof(getenv("NS_WEARRATE"))) : 1.f;
  Wear &w = wear[c & 3];
  float speed = hypotf(pcs.vel[0], pcs.vel[2]);
  w.km += speed * dt / 1000;
  // road film: filthy after about 25 km in the dry, 6 km in rain, 3 km off the road. Standing in the rain rinses it, slowly; the car wash does it properly.
  w.dirt += speed * dt / 1000 * (offRoad ? 0.33f : 0.04f + 0.13f * rain) * kDirt;
  if (rain > 0.1f) w.dirt -= dt * rain / 240 * clampf(1 - speed / 12, 0, 1);
  w.dirt = clampf(w.dirt, 0, 1);
  // tyres: sliding and wheelspin take the tread off (about two and a half minutes of hard sliding to the canvas)
  if (pcs.wheelsDown >= 2 && speed > 3) {
    float rate = 0;
    for (int k = 0; k < 4; k++) rate += std::min(1.f, std::max(0.f, fabsf(pcs.latSlip[k]) - 0.10f) * 2) + 0.7f * std::min(1.f, std::max(0.f, fabsf(pcs.longSlip[k]) - 0.1f));
    w.tyre = clampf(w.tyre + rate / 4 * dt / 150 * kWear, 0, 1);
  }
  // brake discs: every stop puts its energy into them; air takes it away again, faster on the move
  float heatIn = brake * speed * dt * 0.0062f, cool = (0.045f + 0.0022f * speed) * dt;
  w.heat[0] = clampf(w.heat[0] + heatIn - w.heat[0] * cool, 0, 1.3f); w.heat[1] = clampf(w.heat[1] + heatIn * 0.6f - w.heat[1] * cool, 0, 1.3f);
  if (force[0] >= 0) w.heat[0] = w.heat[1] = force[0];
  // a hit marks the end or the side it landed on
  if (pcs.impact > 3.5f && simd_length(dv) > 2.2f) {   // (a kerb taken hard jolts the car too, but takes no speed off it)
    V3 f = v3(pcs.fwd[0], 0, pcs.fwd[2]), r = v3(f.z, 0, -f.x);   // r: the car's +x
    float df = simd_dot(dv, f), ds = simd_dot(dv, r), add = powf(clampf(pcs.impact / 14.f, 0, 1.2f), 1.2f) * 0.34f;
    int where = fabsf(df) >= fabsf(ds) ? (df < 0 ? 0 : 1) : (ds > 0 ? 2 : 3);
    w.dmg[where] = clampf(w.dmg[where] + add, 0, 1);
    dirty = true;
  }
  { static const bool dbg = getenv("NS_WEARDBG") != nullptr; static float tt = 0; if (dbg && (tt += dt) > 1) { tt = 0; fprintf(stderr, "WEAR v %.1f dirt %.3f tyre %.3f grip x%.3f heat %.2f %.2f dmg %.2f %.2f %.2f %.2f boost %.2f\n", speed, w.dirt, w.tyre, grip(c), w.heat[0], w.heat[1], w.dmg[0], w.dmg[1], w.dmg[2], w.dmg[3], pcs.boost); } }
  dirty = true; saveT += dt;
  if (saveT > 20) { saveT = 0; save(); }
  // stopped on the marker in a tuning garage's bay?
  float best = 1e9f; int nb = -1;
  for (size_t i = 0; i < S.tuneBays.size(); i++) { float d = hypotf(S.tuneBays[i].x - pcs.pos[0], S.tuneBays[i].z - pcs.pos[2]); if (d < best) { best = d; nb = int(i); } }
  if (nb < 0 || best > 30) { armed = true; nearT = 0; return false; }
  const Scene::TuneBay &b = S.tuneBays[size_t(nb)];
  float dx = pcs.pos[0] - b.x, dz = pcs.pos[2] - b.z, cs = cosf(b.yaw), sn = sinf(b.yaw), lx = dx * cs - dz * sn, lz = dx * sn + dz * cs;
  bool on = fabsf(lx) < 1.1f && fabsf(lz) < 1.7f;
  if (!on && best > 4.5f) armed = true;
  nearT = on && speed < 0.6f ? nearT + dt : 0;
  if (armed && nearT > 0.45f) { armed = false; nearT = 0; bay = nb; return true; }
  return false;
}
bool Garage::baySpawn(const Scene &S, simd_float3 &pos, float &yaw) const {
  const char *e = getenv("NS_BAY");
  if (!e || S.tuneBays.empty()) return false;
  const Scene::TuneBay &b = S.tuneBays[size_t(atoi(e)) % S.tuneBays.size()];
  float d = b.hd + (getenv("NS_BAYDIST") ? float(atof(getenv("NS_BAYDIST"))) : 9.f);
  pos = v3(b.x + d * sinf(b.yaw), S.height(b.x, b.z), b.z + d * cosf(b.yaw)); yaw = b.yaw + PI;
  return true;
}
bool Garage::pilot(const Scene &S, simd_float3 pos, float yaw, float speed, float &steer, float &throttle, float &brake, bool &handbrake) const {
  const char *e = getenv("NS_BAY");
  if (!e || !getenv("NS_BAYDRIVE") || S.tuneBays.empty()) return false;
  const Scene::TuneBay &b = S.tuneBays[size_t(atoi(e)) % S.tuneBays.size()];
  float dx = b.x - pos.x, dz = b.z - pos.z, dist = hypotf(dx, dz), want = dist > 1.5f ? atan2f(dx, dz) : b.yaw + PI, err = atan2f(sinf(want - yaw), cosf(want - yaw));
  steer = clampf(-err * 2.2f, -1, 1);
  float vt = dist > 6 ? 4.5f : dist > 0.5f ? 1.6f : 0;
  throttle = speed < vt ? 0.5f : 0; brake = speed > vt + 0.7f ? 0.6f : 0;
  handbrake = false;
  if (dist < 0.7f) { throttle = 0; brake = speed > 1.05f ? 1.f : 0; steer = 0; handbrake = true; }
  return true;
}

// ---------------------------------------------------------------- the garage screens
void Garage::open(int m, int c, int fr) {
  mode = m; car = std::max(0, std::min(count() - 1, c)); from = fr; garageFit(car, tune[car], -1); edit = tune[car]; cut = true; t = 0; msg.clear(); msgT = 0; confirm = 0;
  if (m == 1) {   // in the bay the car is put right: fresh tyres, straight panels
    Wear &w = wear[car];
    bool tyres = w.tyre > 0.02f, body = w.dmg[0] + w.dmg[1] + w.dmg[2] + w.dmg[3] > 0.02f;
    if (tyres || body) { msg = tyres && body ? "New tyres fitted  ·  bodywork repaired" : tyres ? "New tyres fitted" : "Bodywork repaired"; msgT = 6; dirty = true; }
    w.tyre = 0; for (float &d : w.dmg) d = 0;
    tab = getenv("NS_GTAB") ? std::max(0, std::min(NTABS - 1, atoi(getenv("NS_GTAB")))) : 0; row = getenv("NS_GROW") ? std::max(0, atoi(getenv("NS_GROW"))) : 0;
  }
}
static std::vector<int> tabRows(int tab) { std::vector<int> r; for (int o = 0; o < T_COUNT; o++) if (OPT[o].tab == tab) r.push_back(o); return r; }
int Garage::key(int k) {
  const int n = count();
  if (mode == 3) { if (k == 7) { mode = 0; return 1; } return 0; }   // the showroom behind the main menu: only ever closed
  if (mode == 2) {
    if (k == 2 || k == 0) car = (car + n - 1) % n; else if (k == 3 || k == 1) car = (car + 1) % n;
    else if (k == 4 || k == 5) { open(1, car, 2); }
    else if (k == 6) { msg = std::string(car < int(sizeof CAR_NAME / sizeof CAR_NAME[0]) ? CAR_NAME[car] : "Car") + " selected"; msgT = 3; return 2; }   // this is the car you drive now (the garage stays open)
    else if (k == 7) { mode = 0; if (dirty) save(); return 1; }
    return 0;
  }
  if (mode != 1) return 0;
  auto leave = [&]() { if (dirty) save(); if (from == 2) { mode = 2; cut = true; return 0; } mode = 0; return 1; };
  if (confirm) {   // "fit what you were trying, or put it back?"
    if (k == 0 || k == 2 || k == 5) confirmSel = (confirmSel + 2) % 3; else if (k == 1 || k == 3 || k == 4) confirmSel = (confirmSel + 1) % 3;
    else if (k == 7) confirm = 0;
    else if (k == 6) {
      confirm = 0;
      if (confirmSel == 2) return 0;
      bool fit = confirmSel == 0;
      if (fit) { tune[car] = edit; save(); msg = "Fitted and saved"; msgT = 3; } else edit = tune[car];
      int ev = leave();
      return fit ? 3 : ev;
    }
    return 0;
  }
  std::vector<int> rows = tabRows(tab);
  row = std::min(row, int(rows.size()) - 1);
  if (k == 0) row = (row + int(rows.size()) - 1) % int(rows.size());
  else if (k == 1) row = (row + 1) % int(rows.size());
  else if (k == 2 || k == 3) { int o = rows[size_t(row)]; edit.v[o] = garageStep(car, o, edit.v[o], k == 3 ? 1 : -1); garageFit(car, edit, o); }   // (only what fits this car: garageFit)
  else if (k == 4) { tab = (tab + 1) % NTABS; row = 0; }
  else if (k == 5) { tab = (tab + NTABS - 1) % NTABS; row = 0; }
  else if (k == 6) { bool any = memcmp(edit.v, tune[car].v, sizeof edit.v) != 0; tune[car] = edit; save(); msg = any ? "Fitted and saved" : "Nothing to fit: the car is as shown"; msgT = 3; return any ? 3 : 0; }
  else if (k == 7) {
    if (memcmp(edit.v, tune[car].v, sizeof edit.v) != 0) { confirm = 1; confirmSel = 0; return 0; }
    return leave();
  }
  return 0;
}
GaragePanel Garage::panel(const Scene &S) const {
  GaragePanel p;
  p.mode = mode; p.car = car; p.cars = std::min(count(), int(S.cars.size())); p.confirm = confirm; p.confirmSel = confirmSel;
  if (msgT > 0) p.msg = msg;
  auto carName = [](int c) { return c >= 0 && c < int(sizeof CAR_NAME / sizeof CAR_NAME[0]) ? CAR_NAME[c] : "CAR"; };
  { const Wear &w = wear[car]; p.km = w.km; p.dirt = w.dirt; p.tyre = w.tyre; p.dmg = std::max(std::max(w.dmg[0], w.dmg[1]), std::max(w.dmg[2], w.dmg[3])); }
  if (mode == 3) return p;
  if (mode == 2) {
    p.title = "HOME GARAGE"; p.sub = std::to_string(p.cars) + " cars";
    for (int c = 0; c < p.cars; c++) {
      const Wear &w = wear[c]; char b[96]; float dm = std::max(std::max(w.dmg[0], w.dmg[1]), std::max(w.dmg[2], w.dmg[3]));
      snprintf(b, sizeof b, "%s%s", dm > 0.3f ? "Damaged" : w.dirt > 0.5f ? "Filthy" : w.dirt > 0.2f ? "Dusty" : "Clean", w.tyre > 0.6f ? ", tyres worn" : "");
      p.names.push_back(carName(c)); p.state.push_back(b);
      p.rows.push_back(std::string(carName(c)) + "\t" + b);
    }
    p.row = car;
    const Tune &t = tune[car];
    // what is fitted to the car on show: one line per page of the catalogue
    p.fitted = {std::string("Wheels\t") + N_WHEEL[t.v[T_WHEEL]], std::string("Ride height\t") + N_RIDE[t.v[T_RIDE]], std::string("Rear wing\t") + N_WING[t.v[T_WING]], std::string("Paint\t") + N_PAINT[t.v[T_PAINT]],
                std::string("Turbo\t") + N_TURBO[t.v[T_TURBO]], std::string("Tyres\t") + N_COMP[t.v[T_TYREF]] + " / " + N_COMP[t.v[T_TYRER]]};
    p.keys = "← →  choose a car      Return  select it      Tab  tune it      Esc  back";
    return p;
  }
  p.title = "GARAGE"; p.sub = carName(car);
  for (int i = 0; i < NTABS; i++) p.tabs.push_back(TABS[i]);
  p.tab = tab;
  std::vector<int> rows = tabRows(tab);
  for (int o = 0; o < T_COUNT; o++) p.changes += edit.v[o] != tune[car].v[o];
  for (int o : rows) {
    p.rows.push_back(std::string(OPT[o].name) + "\t" + optName(car, o, edit.v[o]));
    p.fitted.push_back(optName(car, o, tune[car].v[o])); p.changed.push_back(edit.v[o] != tune[car].v[o]);
  }
  p.row = std::min(row, int(rows.size()) - 1);
  { int o = rows[size_t(p.row)];   // the highlighted row's whole list of choices, and their colours where they are colours
    p.opt = 0; p.optFit = 0;   // only what fits this car is offered (garagekit.cpp keeps each car's list)
    for (int v = OPT[o].lo; v <= OPT[o].hi; v++) { if (!garageAllowed(car, o, v)) continue; if (v == edit.v[o]) p.opt = int(p.opts.size()); if (v == tune[car].v[o]) p.optFit = int(p.opts.size()); p.opts.push_back(optName(car, o, v)); }
    if (o == T_PAINT) { const CarModel &M = S.cars[size_t(car) % S.cars.size()]; auto g8 = [](float lin) { return uint32_t(std::min(255.f, powf(std::max(0.f, lin), 1 / 2.2f) * 255.f)); };
      p.swatch.push_back(g8(M.paint[0]) << 16 | g8(M.paint[1]) << 8 | g8(M.paint[2])); for (uint32_t c : PAINT) p.swatch.push_back(c); }
    else if (o == T_RIMCOL) for (uint32_t c : RIMCOL) p.swatch.push_back(c);
    else if (o == T_CALIPER) for (uint32_t c : CALIPER) p.swatch.push_back(c);
  }
  p.hint = OPT[rows[size_t(p.row)]].hint;
  p.keys = "↑ ↓  choose      ← →  change      Tab  next page      Return  fit and save      Esc  leave";
  return p;
}
void Garage::frame(const Scene &S, float dt, FrameData &out) {
  const GarageKit &K = garageKit();
  t += dt; msgT -= dt;
  if (gTest.fresh) {   // tests
    gTest.fresh = false;
    if (gTest.mode > 0) mode = gTest.mode;
    if (gTest.car >= 0) car = gTest.car & 3;
    if (!gTest.raw) garageFit(car, gTest.tune, -1);
    edit = tune[car] = gTest.tune; wear[car] = gTest.wear; cut = true;
  }
  out.inst.clear(); out.draws.clear(); out.spots.clear(); out.particles.clear();
  out.inst.push_back({matrix_identity_float4x4, matrix_identity_float4x4, simd_make_float4(1, 1, 1, 1)});
  PushFn push = [&](const simd_float4x4 &m, simd_float4 tint) { out.inst.push_back({m, m, tint}); return uint32_t(out.inst.size() - 1); };
  simd_float4x4 R = translate(K.roomPos);
  Col wc = mode == 2 || gTest.light ? hex(0xb9bec6) : hex(0x565a62);
  out.draws.push_back({K.room, push(R, simd_make_float4(wc.r, wc.g, wc.b, 1)), 1, true});
  static const float fAz = getenv("NS_GAZ") ? float(atof(getenv("NS_GAZ"))) * PI / 180 : -1e9f, fEl = getenv("NS_GEL") ? float(atof(getenv("NS_GEL"))) * PI / 180 : -1e9f, fDist = getenv("NS_GDIST") ? float(atof(getenv("NS_GDIST"))) : -1;
  V3 wantLook; float wAz, wEl, wDist, fov = 42;
  auto glow = [&](int c, const Tune &tn, const simd_float4x4 &at) {
    static const simd_float4 GC[] = {{0, 0, 0, 0}, {0.10f, 0.55f, 1.4f, 1}, {0.05f, 1.1f, 0.85f, 1}, {0.7f, 0.15f, 1.4f, 1}, {0.9f, 0.95f, 1.1f, 1}, {1.4f, 0.06f, 0.05f, 1}};
    simd_float4 g = GC[tn.v[T_UNDERGLOW]];
    if (g.w <= 0) return;
    const CarModel &M = S.cars[size_t(c) % S.cars.size()];
    V3 p = col3(at, 3) + v3(0, 0.05f, 0), f = col3(at, 2), sd = col3(at, 0);
    sprite(out, p, sd * (M.W * 0.95f), f * (M.L * 0.62f), 3, simd_make_float4(g.x, g.y, g.z, 0) * 1.6f);
  };
  if (mode == 2) {
    for (int c = 0; c < 4 && c < int(S.cars.size()); c++) {
      simd_float4x4 at = R * translate(v3((c - 1.5f) * 4.7f, 0, 0.4f)) * rotYm(0.42f);
      garageDrawCar(out, push, S, c, tune[c], wear[c], garagePose(S, c, tune[c], at, 0.3f), t);
      glow(c, tune[c], at);
    }
    float sx = (car - 1.5f) * 4.7f;
    if (cut) homeX = sx;
    homeX += (sx - homeX) * (1 - expf(-dt * 4));
    out.cam.pos = K.roomPos + v3(homeX * 0.72f + 0.25f * sinf(t * 0.4f), 1.7f, 7.6f); out.cam.target = K.roomPos + v3(homeX, 0.62f, 0.3f); out.cam.fovY = 50;
    if (getenv("NS_GWIDE")) { out.cam.pos = K.roomPos + v3(0, 3.1f, 8.2f); out.cam.target = K.roomPos + v3(0, 0.4f, 0); out.cam.fovY = 74; }
  } else {
    const CarModel &M = S.cars[size_t(car) % S.cars.size()];
    garageDrawCar(out, push, S, car, edit, wear[car], garagePose(S, car, edit, R, 0.32f), t);
    glow(car, edit, R);
    // the camera goes to wherever the highlighted part is best seen, and drifts a little there
    std::vector<int> rows = tabRows(tab);
    int o = rows[size_t(std::min(row, int(rows.size()) - 1))];
    float hl = M.L / 2, hw = M.W / 2;
    wAz = t * 0.22f + 0.7f; wEl = 0.2f; wDist = 6.3f; wantLook = v3(0, 0.55f, 0);
    bool orbit = false;
    switch (o) {
      case T_WHEEL: case T_WHEELSIZE: case T_PROFILE: case T_RIMCOL: case T_CALIPER: wAz = 1.12f; wEl = 0.07f; wDist = 3.3f; wantLook = v3(hw * 0.7f, 0.36f, M.zF * 0.75f); break;
      case T_RIDE: wAz = 1.45f; wEl = 0.05f; wDist = 5.6f; wantLook = v3(0, 0.5f, 0); break;
      case T_CAMBER: case T_TRACK: wAz = 0.16f; wEl = 0.05f; wDist = 5.0f; wantLook = v3(0, 0.42f, hl * 0.4f); break;
      case T_SPLITTER: wAz = 0.52f; wEl = 0.10f; wDist = 4.4f; wantLook = v3(0, 0.35f, hl * 0.7f); break;
      case T_SKIRTS: wAz = 1.25f; wEl = 0.12f; wDist = 5.0f; wantLook = v3(hw * 0.5f, 0.35f, 0); break;
      case T_WING: wAz = 2.55f; wEl = 0.24f; wDist = 5.2f; wantLook = v3(0, 0.75f, -hl * 0.55f); break;
      case T_EXHAUST: wAz = 2.85f; wEl = 0.07f; wDist = 3.6f; wantLook = v3(0, 0.35f, -hl * 0.8f); break;
      case T_GLASS: wAz = 0.95f; wEl = 0.30f; wDist = 5.4f; wantLook = v3(0, 0.85f, 0); break;
      case T_HEADLIGHT: wAz = 0.38f; wEl = 0.10f; wDist = 4.6f; wantLook = v3(0, 0.55f, hl * 0.6f); break;
      case T_LIVERY: wAz = 1.2f; wEl = 0.30f; wDist = 6.0f; break;
      default: orbit = true; break;
    }
    if (mode == 3) { orbit = true; wAz = t * 0.10f + 0.85f; wEl = 0.10f; wDist = 6.6f; wantLook = v3(0, 0.6f, 0); }   // the main menu's backdrop: one slow turn round the car
    if (!orbit) wAz += 0.16f * sinf(t * 0.33f);
    if (fAz > -1e8f) wAz = fAz; if (fEl > -1e8f) wEl = fEl; if (fDist > 0) wDist = fDist;
    if (cut) { az = wAz; el = wEl; dist = wDist; look = wantLook; }
    float k = 1 - expf(-dt * 3.2f);
    az += atan2f(sinf(wAz - az), cosf(wAz - az)) * (orbit ? 1 - expf(-dt * 6) : k); el += (wEl - el) * k; dist += (wDist - dist) * k; look += (wantLook - look) * k;
    out.cam.target = K.roomPos + look;
    out.cam.pos = K.roomPos + look + v3(sinf(az) * cosf(el), sinf(el), cosf(az) * cosf(el)) * dist;
    out.cam.fovY = fov;
    if (mode == 3) { V3 f = simd_normalize(out.cam.target - out.cam.pos), r = simd_normalize(simd_cross(f, v3(0, 1, 0))); out.cam.pos -= r * 1.75f; out.cam.target -= r * 1.75f; }   // (the menu's rows are on the left: the car stands right of centre)
  }
  if (const char *e = getenv("NS_GCAM")) { float c[6]; if (sscanf(e, "%f,%f,%f,%f,%f,%f", &c[0], &c[1], &c[2], &c[3], &c[4], &c[5]) == 6) { out.cam.pos = K.roomPos + v3(c[0], c[1], c[2]); out.cam.target = K.roomPos + v3(c[3], c[4], c[5]); } }   // tests: camera in the room's own coordinates
  if (gTest.cam) { out.cam.target = K.roomPos + gTest.look; out.cam.pos = out.cam.target + v3(sinf(gTest.az) * cosf(gTest.el), sinf(gTest.el), cosf(gTest.az) * cosf(gTest.el)) * gTest.dist; out.cam.fovY = 42; }
  out.cam.pos.y = std::max(out.cam.pos.y, K.roomPos.y + 0.22f);
  out.cam.roll = 0; out.cam.focus = simd_distance(out.cam.pos, out.cam.target); out.cam.blur = mode == 3 ? 0.3f : 0.12f;
  {   // a soft fill from beside the camera
    V3 fp = out.cam.pos + v3(0, 0.9f, 0), fd = simd_normalize(out.cam.target + v3(0, 0.2f, 0) - fp);
    out.spots.push_back({simd_make_float4(fp.x, fp.y, fp.z, 30), simd_make_float4(fd.x, fd.y, fd.z, cosf(0.6f)), simd_make_float4(0.85f, 0.92f, 1.0f, 0) * 60.f});
  }
  out.cut = cut; cut = false; out.timeScale = 1; out.rain = 0; out.baseInst = 0; out.baseDraws = 0;
}
