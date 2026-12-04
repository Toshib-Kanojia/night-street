// Simulation: cars choosing random routes through the road network, the camera
// director, and the pedestrian crowd. Produces one FrameData per frame.
#pragma once
#include "scene.h"
#include "tune.h"
#include "audioext.h"
#include <memory>
#include <string>

// what the player is asking the car to do this frame
struct PlayerInput { float steer = 0, throttle = 0, brake = 0; bool handbrake = false, reset = false, nextCamera = false; int car = -1; bool manual = false; int shift = 0; float clutch = 0; };   // manual: the driver changes gear (shift = +1 / -1 on the frame a paddle is pulled) and has a clutch pedal (0 up .. 1 down)

// everything the on-screen display needs
struct HudState {
  bool playing = false;
  float speedKmh = 0, rpm = 0, combo = 0, score = 0, best = 0, x = 0, z = 0, yaw = 0, bannerT = 0;
  int gear = 1, mult = 1; bool manual = false;   // manual: the driver is changing gear
  std::string car, banner;
  std::vector<float> dots;   // other cars: x, z, kind (0 drifter, 1 traffic)
  float fuel = 1, litres = -1; std::string card, cardSub;   // tank 0..1; litres going in at a pump (< 0: not refuelling); a small card (title, line beneath) while parked at a shop
  Env env; const char *weather = "";   // for the clock and weather line
};
// everything the sound engine needs
struct AudioState {
  bool play = false;
  int engine = 1;            // 0 rotary, 1 straight six, 2 big six, 3 turbo four
  float rpm = 0.15f, throttle = 0, speed = 0, slip = 0, skid = 0, offroad = 0;
  float rain = 0, sea = 0, city = 1, bell = 0, train = 0, cheer = 0;
  float otherDist[3] = {999, 999, 999}, otherRpm[3] = {0, 0, 0};
  int crashes = 0, smashes = 0, pops = 0, shifts = 0; float crashPower = 0;
  AudioExt x;                // tyres, knocks, echo and nearby places (audioext.h)
};
// the player's set-up for a car: each setting runs from -2 to +2 around the standard car
struct CarTune { int power = 0, grip = 0, steering = 0, suspension = 0, assist = 0; };
struct CarInfo { const char *name, *blurb; float power, grip, drift, weight; };
const CarInfo &carInfo(int i);
class Modes;   // the activities (modes.h)

class World {
 public:
  explicit World(const Scene &scene);
  ~World();
  void update(float dt, FrameData &out);
  void treesFor(const Camera &cam, FrameData &out);  // the real tree models near this camera (replaces the ones already in the frame)
  void setRain(float amount);
  void forceShot(int car, const std::string &kind);  // for test frames
  void enablePlay(int carModel);                    // third-person game: adds a car the player drives
  void setInput(const PlayerInput &in);
  void setTune(const CarTune &t);                   // takes effect the next time a car is built (start, or a change of car)
  std::string hud() const;                          // score / speed line for the window title
  HudState hudState() const;
  AudioState audioState() const;
  bool playing() const;
  Modes *modes();                                   // null until play begins
  // the garage (tune.h): 0 driving, 1 the tuning bay, 2 the home garage
  int garage() const;
  void garageOpen(int mode, int car = -1);          // car -1: the one being driven
  int garageKey(int key);                           // see Garage::key; 2 = drive car garageCar() (the caller starts the game if it is not running)
  int garageCar() const;
  GaragePanel garagePanel() const;
  int carCount() const;                             // how many cars there are to choose from (ui package)
  void garageSetups(PhysCarSetup &fitted, PhysCarSetup &shown) const;   // the car on show in the garage, as fitted and as being previewed: for the spec sheet (carstats.h)
  float dirt = 0;   // road grime on the player's car, 0 clean .. 1 filthy
  std::vector<simd_float3> bells;   // level crossings whose warning bell is sounding now (where each one is), for the sound engine
  Weather &weather();                               // the clock, the weather and the season (weather.h)
 private:
  struct Impl;
  std::unique_ptr<Impl> d;
};
