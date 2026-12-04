// Things to do in the town: drift zones, the touge battle, the midnight loop, deliveries, the car meet, photo hunts and races.
// All of the activity logic lives in modes.cpp. It sees the world only through ModeHost (implemented in modes_host.inc, which
// sim.cpp includes), and the display reads one ModeHud snapshot and the marker list (drawn by modes_ui.mm).
#pragma once
#include "scene.h"
#include <memory>
#include <string>
#include <vector>

// a course through the road network: one point per step of an AI car's route (about a metre), with real distances alongside
struct MPath {
  struct P { float x, z, tx, tz, k, w; };
  std::vector<P> p;
  std::vector<float> d;        // metres from the start to each point
  std::vector<int> edges;      // the roads it runs along, in order (a circuit: every lap, and one more for the run-off)
  int startNode = -1;
  float lapLen = 0;            // a circuit: points in one lap (0 = not a circuit)
  std::vector<float> lh;       // race: how far from the centre line a car's middle may go at each point (kerbs and parked cars allowed for)
  std::vector<float> lo, lk;   // the racing line (race: built by Modes): metres left of the centre line at each point, and that line's curvature
  bool empty() const { return p.size() < 2; }
  float length() const { return d.empty() ? 0 : d.back(); }
  float dist(float s) const;                                               // metres at point index s
  void at(float s, float &x, float &z, float &tx, float &tz) const;
  float project(float x, float z, float hint, float *lateral = nullptr) const;   // nearest point index, searched forward from the hint
};

// race: what each of the four cars can do in the player's hands, measured on the skid pad (NS_SKIDPAD with NS_SCRIPT=launch /
// brake / step and NS_PERFLOG): acceleration falls in a straight line from a0 at rest to nothing at vt; launch scales it below
// 15 m/s (wheelspin); aLat and brake are the steady cornering and braking it holds, m/s2. The rivals and the test pilot both
// work from this table, so a rival in a GT-R has a GT-R's grip and no more.
struct RacePerf { float a0, vt, launch, aLat, brake; };
inline const RacePerf &racePerf(int car) {
  static const RacePerf T[4] = {{7.6f, 76, 0.62f, 11.3f, 10.2f}, {8.2f, 77, 1.0f, 11.7f, 10.8f}, {7.9f, 82, 0.8f, 11.1f, 10.3f}, {7.8f, 76, 1.0f, 11.9f, 11.0f}};
  return T[car & 3];
}

struct MPlayer { float x = 0, y = 0, z = 0, yaw = 0, vx = 0, vz = 0, speed = 0, beta = 0, yawRate = 0, impact = 0, L = 4.5f, W = 1.8f; bool grounded = true; int car = 0; };
struct MCar { float x = 0, y = 0, z = 0, yaw = 0, v = 0, s = 0, L = 4.5f, W = 1.8f; int kind = 0, slot = -1, model = 0, id = 0; bool hit = false; };   // kind: 0 racer, 1 traffic, 2 an activity's own car

// what an activity may ask of the world
struct ModeHost {
  virtual ~ModeHost() {}
  virtual MPlayer player() const = 0;
  virtual int surface(float x, float z) const = 0;                     // 0 open ground, 1 road, 2 pavement, 3 solid
  virtual void cars(std::vector<MCar> &out) const = 0;                 // every car on the road except the player's
  virtual void place(float x, float z, float yaw) = 0;                 // put the player's car here, at rest (R comes back here too)
  virtual void hold(bool on) = 0;                                      // the player's car is held on its brakes (start countdown)
  virtual void pilot(const MPath *path, float pace, int style) = 0;   // test driver for the player's car (nullptr = off); style 1 throws it sideways, 2 carries cargo, 3 races (pace is then its skill, 0..1, and the path's racing line is followed)
  virtual void pilotTo(float x, float z) = 0;                          //   ... or straight to a point (off the road network)
  virtual int slots() const = 0;                                       // cars an activity can put on the road
  virtual void drive(int slot, const MPath &path, float s, float offset, int model, bool traffic, simd_float4 tint, float pace, float vmax) = 0;
  virtual void park(int slot, float x, float z, float yaw, int model, simd_float4 tint, bool lights) = 0;
  virtual void cap(int slot, float v) = 0;                             // speed limit for that car (0 holds it on the grid)
  virtual void remove(int slot) = 0;
  virtual bool car(int slot, MCar &out) const = 0;
  virtual void crowd(const std::vector<simd_float4> &who) = 0;         // bystanders at the meet: x, z, facing, look (replaces the last crowd)
  virtual float rain() const = 0;
  virtual float hour() const = 0;                                      // the town's clock, 0..24
  virtual bool train(float &x, float &z0, float &z1) const = 0;
  virtual void banner(const char *text) = 0;
  // race: one command a frame for an activity's car that is racing: its speed limit here (m/s), what it has to accelerate and
  // brake with (m/s2), and where across the road it wants to be (metres left of the centre line; passing and making room are
  // still the car's own business). The car's state comes back through car().
  virtual void rival(int slot, float cap, float accel, float brake, float line) = 0;
  // race: everyday traffic while a course is in use. density scales how many vehicles are on the road at all (1 = as usual);
  // onCourse: 0 none may join the course, 1 light, well-spaced cars only (nothing big, nothing head-on for the first seconds).
  // The town's own drifters are taken off the road too. course = nullptr puts everything back.
  virtual void traffic(const MPath *course, float density, int onCourse) = 0;
  virtual void sweep(const MPath &course, float s0, float s1) = 0;        // race: take every vehicle off that stretch of the course now (the grid and the run to the first corner)
};

struct ModeMarker { float x = 0, z = 0; int kind = 0, state = 0; std::string name; };   // kind: 0 drift 1 touge 2 loop 3 delivery 4 meet 5 race 6 checkpoint/target; state: 0 waiting, 1 the one to head for
enum { MK_DRIFT, MK_TOUGE, MK_LOOP, MK_DELIVERY, MK_MEET, MK_RACE, MK_TARGET };

struct ModeHud {
  struct Row { std::string k, v; int tone = 0; };                                // tone: 0 plain, 1 good, 2 bad, 3 accent
  struct Meter { std::string label, lo, hi; float v = 0, mark = -1; int tone = 0; };
  struct Check { std::string name, hint; bool done = false; };
  bool active = false;                       // an activity is running: the panel is shown
  int kind = 0;
  std::string title, sub, big, tag, clock;
  std::vector<Row> rows;
  std::vector<Meter> meters;
  std::string prompt; float promptT = -1;    // a line at the bottom of the screen, and how far the wait on a marker has got (0..1)
  std::string count;                         // start countdown
  bool card = false; std::string cardTitle, cardSub, cardFoot; std::vector<Row> cardRows; int cardTone = 0;
  bool page = false; std::vector<Check> checks; std::vector<Row> bests;   // the checklist page (Tab)
  std::vector<float> route;                  // x, z pairs: the way to go, for the maps
  // race: everything the course guide and the race display show (see struct RaceHud)
  struct Gate { float x, z; int kind; };     // kind: 0 a checkpoint to come, 1 the next one, 2 the finish
  struct Dot { float x, z; int pos; };       // a rival, and where it is running
  struct Res { std::string name, car, time, gap; bool you = false; };
  struct Nav {
    bool on = false;                         // a course is being followed: the maps dim everything else and draw the ribbon
    float done = 0;                          // how many of route's points are already behind the car
    std::vector<Gate> gates; std::vector<Dot> dots;
    int turnDir = 0; float turnDist = -1;    // the next turn: +1 left, -1 right (0: none within reach), metres to it; turnDist < 0 hides the arrow
    std::string turnNote;                    //   ... or what is ahead instead ("FINISH")
    int warn = 0; int warnArrow = 0; std::string warnLine; float returnT = -1;   // warn: 1 WRONG WAY, 2 OFF COURSE, 3 MISSED CHECKPOINT; arrow: 0 turn round, +1 left, -1 right; returnT >= 0: "hold R" is on offer (0..1 while held)
    bool flash = false;                      // the warning's blink
    bool race = false; int pos = 0, of = 0, lap = 0, laps = 0, lights = -1;   // lights: -1 none, 0..3 reds lit, 4 green
    std::string ahead, behind, aheadName, behindName, split, clock; int splitTone = 0;
    bool results = false; std::string resTitle, resSub, resFoot; std::vector<Res> res; std::vector<Row> resRows;
    float zoom = 1;                          // minimap scale (1 = as usual)
  } nav;
  uint32_t stamp = 0;                        // changes whenever anything shown has changed
};

// one line of the menu's event list (ui package): everything there is to do, with the best so far
struct ModeEvent { int kind = 0, idx = 0; std::string name, best, note; bool done = false; };
enum { MK_HUNT = 7 };   // (ModeEvent::kind only: a photo hunt)

class Modes {
 public:
  Modes(ModeHost &host, const Scene &scene);
  ~Modes();
  void update(float dt);
  void effects(FrameData &out) const;                 // the glowing ground markers
  const std::vector<ModeMarker> &markers() const;
  const ModeHud &hud() const;
  bool escape();                                      // Esc: abandons the activity (true if there was one)
  void flashLights();                                 // L: flash the headlights (challenges a parked car at the meet)
  void togglePage();                                  // Tab: the checklist page
  std::string photo(const Camera &cam, float aspect); // a photograph was taken: returns a line to show if it completed a hunt
  std::vector<ModeEvent> events() const;              // the menu: every activity, in the order of the MK_* kinds, then the photo hunts
  bool begin(int kind, int idx);                      // the menu: puts the car at that activity's start and sets it going (a hunt: at the place to photograph)
  // race: keys the activities take for themselves while driving (true = handled, nothing else should act on it):
  // R held returns the car to the course, Return restarts a finished race, F changes the difficulty
  bool key(int keyCode, bool down, bool repeat);
  int difficulty() const;                             // 0 easy, 1 normal, 2 hard (kept with the saves)
  void setDifficulty(int d);
 private:
  struct Impl;
  std::unique_ptr<Impl> d;
};
