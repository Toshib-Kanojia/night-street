// The tuning garage: every car's parts and set-up (Tune), its wear, dirt and damage (Wear), the save file, the meshes of the
// fitted parts, and the two garage screens (the tuning bay and the home garage). All of it lives in garage.cpp; the rest of the
// game talks to it through this header.
#pragma once
#include "scene.h"
#include <functional>
#include <string>
#include <vector>

struct PhysCarSetup;
struct PhysCarState;

// one entry per thing that can be chosen in the garage; the value is an index into that option's list
enum TuneKey {
  T_WHEEL, T_WHEELSIZE, T_PROFILE, T_RIMCOL, T_CALIPER,                 // wheels
  T_RIDE, T_CAMBER, T_TRACK,                                            // stance
  T_SPLITTER, T_SKIRTS, T_WING, T_EXHAUST,                              // aero and body
  T_PAINT, T_FINISH, T_LIVERY, T_GLASS, T_HEADLIGHT, T_UNDERGLOW,       // paint and lights
  T_TURBO, T_FINAL, T_GEARS, T_DIFF,                                    // engine and drivetrain
  T_TYREF, T_TYRER, T_BRAKEBIAS, T_SPRINGS, T_DAMPERS, T_ANTIROLL,      // chassis
  T_COUNT
};
struct Tune { int v[T_COUNT]; Tune(); };
// what driving does to a car. dmg: front, rear, -x side, +x side. heat: front and rear brake discs (not saved).
struct Wear { float dirt = 0, tyre = 0, dmg[4] = {0, 0, 0, 0}, heat[2] = {0, 0}, km = 0; };

// The player's tuning, as multipliers and offsets on the standard car: called once, at the point where the car's PhysCarSetup is made.
void applyTune(PhysCarSetup &s, const Tune &t);

// a car standing or driving: the body's transform, and each hub's (front -x, front +x, rear -x, rear +x; local X is the axle, pointing to the car's +x)
struct CarPose { simd_float4x4 body, wheel[4]; };
using PushFn = std::function<uint32_t(const simd_float4x4 &, simd_float4)>;   // adds an instance (transform, tint) to the frame, returns its slot

struct GaragePanel { std::string title, sub, hint, msg, keys; std::vector<std::string> tabs, rows; int tab = 0, row = 0;   // rows: "name<tab>value"
  // for the redesigned screens (garageui.mm)
  int mode = 0, car = 0, cars = 0, changes = 0, confirm = 0, confirmSel = 0, opt = 0, optFit = 0;   // changes: parts being previewed that are not fitted; confirm: the leave-without-fitting question is up
  std::vector<std::string> opts, fitted, names, state;   // the highlighted row's choices; each row's fitted value; home garage: every car's name and condition
  std::vector<uint32_t> swatch;                          // the colours of those choices, where they are colours (0xRRGGBB)
  std::vector<int> changed;                              // per row: 1 = previewing something that is not fitted
  float km = 0, dirt = 0, tyre = 0, dmg = 0;             // the car on show
};

struct Garage {
  Tune tune[4]; Wear wear[4];
  int mode = 0, car = 1;          // 0 driving, 1 the tuning pages, 2 the home garage (car select), 3 the main menu's showroom; car = the one on show
  Tune edit; int tab = 0, row = 0, from = 0; float t = 0, az = 0.9f, el = 0.2f, dist = 6, homeX = 0; simd_float3 look = {0, 0.6f, 0}; bool cut = true, dirty = false;
  int confirm = 0, confirmSel = 0;   // leaving the tuning pages with parts previewed but not fitted: 0 fit and save, 1 discard, 2 keep tuning
  int count() const { return int(sizeof tune / sizeof tune[0]); }   // how many cars the garage holds
  float dirtSeen = 0, saveT = 0, nearT = 0, msgT = 0; bool armed = true; int bay = -1; std::string msg; float force[4] = {-1, -1, -1, -1};
  ~Garage();
  void init(const Scene &S);                                  // reads the save file and the test hooks
  void save();
  void open(int mode, int car, int from = 0);
  int key(int k);                                             // 0 up, 1 down, 2 left, 3 right, 4 next tab, 5 previous tab, 6 return, 7 escape → 0 nothing, 1 left the garage, 2 drive car `car`, 3 tune applied
  GaragePanel panel(const Scene &S) const;
  void frame(const Scene &S, float dt, FrameData &out);       // the whole picture while a garage screen is up
  // driving: distance, rain and dirt, sliding, braking and hits (dv = the change of velocity in this step, world space). True when the car has come to rest on a garage's marker.
  bool drive(const Scene &S, int car, float dt, const PhysCarState &pcs, float brake, float rain, bool offRoad, simd_float3 dv);
  float grip(int car) const { return 1 - 0.08f * wear[car & 3].tyre; }
  bool drawPlayer(FrameData &out, const PushFn &push, const Scene &S, int car, const simd_float4x4 &body, const simd_float4x4 *wheel, float time) const;
  simd_float4 headColour(int car) const;                      // tint of the headlamp beams
  simd_float4 glowColour(int car) const;                      // under-glow (w = 0: off)
  bool pilot(const Scene &S, simd_float3 pos, float yaw, float speed, float &steer, float &throttle, float &brake, bool &handbrake) const;   // test hook NS_BAY: drives into the bay
  bool baySpawn(const Scene &S, simd_float3 &pos, float &yaw) const;
};

bool garageAllowed(int car, int key, int value);              // can this value be chosen on this car? (each car has its own list: garagekit.cpp)
int garageStep(int car, int key, int value, int dir);         // the next (dir > 0) or previous value that can
void garageFit(int car, Tune &t, int changed = -1);           // makes a tune one the car can wear (after loading, and after every change; changed = the option just touched)
void garageTestSet(const char *spec);                          // tests: what the garage screen shows next (car, tune, wear, camera); see garage.cpp
void garageSetSave(const std::string &path);                  // "" = nothing is read or written (tests)
void buildGarageKit(Scene &S);                                // garage.cpp: wheels, fitted parts, the cars' bodies in pieces, the garage room (after the car models are loaded)
CarPose garagePose(const Scene &S, int car, const Tune &t, const simd_float4x4 &at, float steer);
void garageDrawCar(FrameData &out, const PushFn &push, const Scene &S, int car, const Tune &t, const Wear &w, const CarPose &P, float time);
