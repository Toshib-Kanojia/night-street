// Rigid-body physics for the game (Jolt Physics underneath; none of its types leak out of this header).
// The town is a static collision world, the player's car is a wheeled vehicle with real suspension and tyres,
// street furniture is loose rigid bodies, and the other cars are moving obstacles.
#pragma once
#include <memory>
#include <vector>

struct PhysCarSetup {
  float L = 4.5f, W = 1.8f, wheelR = 0.31f, wheelW = 0.24f, zF = 1.3f, zR = -1.3f, track = 0.76f;
  float mass = 1400, torque = 550, maxRPM = 7500, brakeTorque = 2600, handbrakeTorque = 6000;
  float gripF = 1.0f, gripR = 1.0f;          // scale on the tyres' sideways friction, front and rear
  float suspFreqF = 2.0f, suspFreqR = 1.9f, suspDamp = 0.55f, antiRoll = 1500;
  float dragArea = 0.68f, downforce = 0.9f;  // Cd*A (m^2) and lift coefficient * area
  float maxSteer = 0.6f;
  float comH = 0.48f, travel = 0.20f;       // height of the centre of mass above the road, and how far the suspension can move
  float shiftTime = 0.14f;
  float frontBrake = 0.64f;                 // share of the braking done by the front wheels
  float hbGrip = 0.3f, powerGrip = 0.62f;   // how much sideways grip the rear tyres keep when locked by the handbrake / spun up by the engine
  bool awd = false;
  // the garage's tuning (tune.h): scales and offsets on what createCar would otherwise build; the defaults leave the car standard
  float gearScale[6] = {1, 1, 1, 1, 1, 1}, finalDrive = 1, diffSlip = 0;   // diffSlip > 0 replaces the limited-slip ratio (1.01 locked .. 1e30 open)
  float brakeF = 1, brakeR = 1, rideDrop = 0;                             // brake balance front / rear; how far the body sits lower on its wheels (m)
  float turbo = 0, turboSpool = 5, turboKnee = 0.3f;                      // extra torque at full boost (fraction), how fast boost builds (1/s), revs (0..1) where the turbine wakes up
};
struct PhysCarState {
  float body[16];        // world transform of the bodywork's origin (on the ground under the middle of the car), column major
  float wheel[4][16];    // wheel transforms, in the order front -x, front +x, rear -x, rear +x; local X is the axle
  float pos[3], vel[3], fwd[3], up[3];
  float rpm = 0, yawRate = 0, impact = 0, suspension[4] = {0, 0, 0, 0}, latSlip[4] = {0, 0, 0, 0}, longSlip[4] = {0, 0, 0, 0};
  int gear = 1, wheelsDown = 0;
  float boost = 0;       // turbo boost, 0..1
};
struct PhysBox { float x, y, z, hx, hy, hz; };   // centre and half extents, axis aligned

class Physics {
 public:
  Physics();
  ~Physics();
  // n x n heights (row major, index z * n + x) on a grid starting at (x0, z0) with the given cell size, plus solid blocks
  void buildWorld(const std::vector<float> &heights, int n, float x0, float z0, float cell, const std::vector<PhysBox> &solids);
  void createCar(const PhysCarSetup &s, float x, float y, float z, float yaw);
  void placeCar(float x, float y, float z, float yaw);
  void setVelocity(float vx, float vy, float vz);
  void drive(float forward, float right, float brake, float handbrake);
  void gearbox(bool manual, int shift, float clutchPedal);   // manual: shift is -1 / 0 / +1 this step and the pedal is 0 (up) .. 1 (down); automatic: both ignored
  void carve(float ax, float az);   // an acceleration on the whole car for this step, in the world's x and z (m/s2): the pull that bends a drift round its arc
  void yawDamp(float perSecond);   // resist rotation about the car's upright axis this step (0 = off)
  void surface(const float grip[4]);   // how much of its normal grip each tyre has on what it is standing on (wet paint, a manhole cover, grass)
  void rearGrip(float scale);   // extra bite for the rear tyres (used to stop a big slide becoming a spin)
  void tyreGrip(float scale);   // worn tyres: scales every tyre's friction (1 = fresh)
  int addBox(float hx, float hy, float hz, float x, float y, float z, float yaw, float mass);           // loose body, asleep until touched
  int addPost(float hx, float hy, float hz, float x, float y, float z, float yaw, float mass);           // fixed in the ground until snap() frees it
  void snap(int id, float vx, float vy, float vz, float wx, float wy, float wz);
  bool box(int id, float m[16], float &speed) const;                                                   // false while it has never moved
  void kick(int id, float vx, float vy, float vz, float wx, float wy, float wz);
  void removeBox(int id);
  int addObstacle(float hx, float hy, float hz);                                                       // a body the game moves itself (other cars)
  void moveObstacle(int id, float x, float y, float z, float yaw, float dt);
  void step(float dt);
  PhysCarState car() const;
  // ---- crashes (crash.h, crash_sim.inc): street furniture that gives way, vehicles with weight ----
  // Street furniture stands fixed until something heavy meets it faster than breakSpeed (m/s); then it comes loose, is thrown the way
  // it was hit and takes a little of the car's momentum with it (give: 0..1, how completely it is carried off by the blow).
  int addBreakable(float hx, float hy, float hz, float x, float y, float z, float yaw, float mass, float breakSpeed, float give);
  bool breakable(int id, float m[16], bool &awake) const;   // false while it still stands
  void restoreBreakable(int id);                            // stood up again where it was built
  void passBreakable(int id, bool pass);                    // a loose piece the player's car goes through (something heavy that would otherwise ride along on its nose)
  void restBreakable(int id);                               // put to sleep where it lies
  void pushBreakable(int id, float dvx, float dvy, float dvz, float dwx, float dwy, float dwz, bool set = false);   // a loose piece: add to its velocity and spin (set: the velocity is replaced)
  // Another vehicle: moved by the game (vehiclePose) until the player, or a vehicle already knocked loose, runs into it; from then on
  // a free body of the given mass sliding on its tyres, until the game takes it back (vehicleRelease).
  int addVehicle(float hx, float hy, float hz, float mass, float axle, bool bike);
  void vehiclePose(int id, float x, float y, float z, float yaw, float vx, float vz, float wy, float dt, bool armed);   // armed: near enough to be hit, so it must have weight this step
  void vehiclePark(int id, float x, float y, float z, float yaw);   // standing at the kerb: asleep until touched
  bool vehicleFree(int id) const;
  bool vehicle(int id, float m[16], float v[3], bool &awake) const;   // where a free vehicle is (false while the game still moves it)
  void vehicleRelease(int id);
  void vehicleFreeze(int id);                               // a wreck left where it stopped: solid, no longer simulated
  int addRagdoll(float hx, float hy, float hz, float x, float y, float z, float yaw, float mass);   // a person knocked down: a loose body (use kick / box / removeBox) that the player's car passes through
  void carImpulse(float dvx, float dvy, float dvz);         // a change of the car's velocity that is not read as a hit
  struct Event { int kind, id; float p[3], v[3], power; };  // kind 0: breakable id came loose (v: what hit it); 1: vehicle id was struck (power: its change of velocity, m/s); 2: the car rubbed vehicle id
  std::vector<Event> takeEvents();
  struct Stats { int active = 0, bodies = 0; float stepMs = 0, avgMs = 0, maxMs = 0; };
  Stats stats() const;
 private:
  struct Impl;
  std::unique_ptr<Impl> d;
};
