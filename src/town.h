// Trains, level crossings and working places: the parts of the town that run to their own clock.
// rail.cpp holds the railway (timetable, barriers, the train's meshes); places.cpp the fuel pumps, car washes,
// shop bays, bus stops, taxi rank, bicycles and birds. The simulation (sim.cpp) owns one Town and calls into it.
#pragma once
#include "scene.h"
#include <string>
#include <vector>

class Physics;
struct PhysBox;

// kinds of Scene::Place (0, 1, 2, 4 and 8 come from the building generator; the rest are worked out by buildPlaces)
enum { PL_PUMP = 0, PL_WASH = 1, PL_STORE = 2, PL_BUSSTOP = 3, PL_SHOPFRONT = 4, PL_BAY = 5, PL_TAXI = 6, PL_BIRDS = 7, PL_CAT = 8 };

// the moving meshes (built once by buildTownMeshes, after the static town)
struct TownMeshes {
  MeshRange cab, mid[2], door, panto, lampHead, lampTail;      // train
  MeshRange arm, arrow;                                        // level crossing
  MeshRange brushV, brushH, cube, nozzle, taxiLamp;            // car wash, fuel hose, taxi roof lamp
  MeshRange bird[3];                                           // standing, wings up, wings down
  int scooter = -1, bus = -1;                                  // their places in Scene::npcCars
};
const TownMeshes &townMeshes();

const int TRAIN_CARS = 6;
const float TRAIN_PITCH = 20.2f, TRAIN_LENGTH = TRAIN_CARS * TRAIN_PITCH, TRAIN_VMAX = 21.f, STATION_Z = -335.f;

struct Town {
  const Scene &S;
  explicit Town(const Scene &scene);

  // ---------------- railway (rail.cpp) ----------------
  struct Train { bool active = false; float z = 0, prevZ = 0, v = 0, dir = 1, next = 0, dwell = 0, doors = 0; int phase = 0, body = -1; };   // phase: 0 running in, 1 standing at the platform, 2 away
  Train trains[2];                    // one each way: [0] runs toward +z on the east track, [1] toward -z on the west
  struct Xing { float tA = 99, tB = 0, arm = 1.4f, prevArm = 1.4f; bool ring = false; int dirs = 0; };   // dirs: bit 0 a train toward +z is due, bit 1 one toward -z
  std::vector<Xing> xings;            // one per Scene::crossings entry
  std::vector<simd_float3> bells;     // the crossings sounding now
  float clock = 0, zNorth = 0, zSouth = 0;
  void updateRail(float dt);
  bool window(float z, float &tA, float &tB) const;   // time until a train's nose reaches z, and until its tail has cleared; false when nothing is due
  bool pedHold(float x0, float z0, float x1) const;   // someone on foot at (x0, z0) about to walk on to x1: do the barriers stop them?
  const Train *nearTrain(simd_float3 p) const;        // the running train nearest p (for the sound of it), or null
  void railBodies(Physics &P);
  void moveRail(Physics &P, float dt);
  void drawRail(FrameData &out, simd_float3 cam);
  void railSprites(FrameData &out, simd_float3 right, simd_float3 up, simd_float3 cam);

  // ---------------- working places and street life (places.cpp) ----------------
  struct Player { simd_float3 pos; float yaw, speed, load, halfL, halfW; };   // load: how hard the engine is working, 0..1
  float fuel = 1;                     // the tank, 0..1
  float litres = -1;                  // litres put in during this stop at a pump (< 0: not refuelling)
  std::string card, cardSub;          // a small card for the HUD while parked at a shop
  bool washed = false;                // true for the frame in which the car comes through a wash
  const char *say = nullptr;          // a banner for the HUD (the caller takes it and clears it)
  void drive(const Player &p, float dt);                     // fuel, pumps, car wash, shop bays
  float throttle(float fwd, float speed) const;              // what the engine can give: a dry tank leaves only a crawl
  bool testSpawn(simd_float3 &pos, float &yaw) const;        // NS_PLACE=pump|wash|store|xing|track|taxi|bus[:n]: where a test drive should begin
  void testInput(float &throttle, float &brake, float speed) const;   // NS_PUSH=speed: hold that speed in a straight line (tests)
  float busCap(simd_float3 pos, simd_float3 fwd, float v, float dt); // the bus's speed limit: it pulls up at every stop it comes to
  bool busModel(const CarModel *m) const { const TownMeshes &M = townMeshes(); return M.bus >= 0 && size_t(M.bus) < S.npcCars.size() && m == &S.npcCars[size_t(M.bus)]; }
  void solids(std::vector<PhysBox> &out) const;              // the taxis on the rank
  std::vector<simd_float3> movers;                           // where the moving cars are this frame (birds scatter from them)
  void updatePlaces(float dt, simd_float3 cam);
  void drawPlaces(FrameData &out, simd_float3 cam);
  void placeSprites(FrameData &out, simd_float3 right, simd_float3 up, simd_float3 cam, float dt);

  // ---------------- the three calls the simulation makes each frame ----------------
  void update(float dt) { clock += dt; updateRail(dt); }
  void draw(FrameData &out, float dt) { cut = out.cut; frameDt = dt; drawRail(out, out.cam.pos); updatePlaces(dt, out.cam.pos); drawPlaces(out, out.cam.pos); movers.clear(); }
  void sprites(FrameData &out, simd_float3 right, simd_float3 up, float dt) { railSprites(out, right, up, out.cam.pos); placeSprites(out, right, up, out.cam.pos, dt); }

  // ---- internals ----
  bool cut = false; float frameDt = 1 / 60.f;
  float fore[2][2][160];              // forecast: [train][nose, tail][step] positions over the next seconds
  int foreN[2] = {0, 0};
  struct Pump { simd_float3 p; float rot; };
  struct Wash { simd_float3 c; float rot, hw, hl, spin = 0, on = 0; bool inside = false, done = false; };
  struct Bay { simd_float3 c; float yaw, hw, hl; };
  struct Stop { simd_float3 p; float yaw; };
  struct Taxi { simd_float3 p; float yaw; simd_float4 tint; };
  struct Bird { simd_float3 home, p, v; float t = 0, phase = 0, yaw = 0; int state = 0; };   // state: 0 on the ground, 1 in the air, 2 coming back
  struct Flock { simd_float3 c; bool crows; std::vector<Bird> birds; float calm = 0; };
  std::vector<Pump> pumps; std::vector<Wash> washes; std::vector<Bay> bays; std::vector<Stop> stops; std::vector<Taxi> taxis; std::vector<Flock> flocks;
  Player pl{}; bool hasPlayer = false;
  int atPump = -1, atBay = -1, busStop = -1, busDone = -1; float stillT = 0, nozzle = 0, hoseSide = 1, bayT = 0, cardT = 0, busWait = 0, dryT = 0, lowT = 0;
  struct Drop { simd_float3 p, v; float life, max; int kind; };
  std::vector<Drop> drops;            // car-wash water
};
