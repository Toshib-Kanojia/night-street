// What the sound engine hears beyond the basic AudioState: per-axle tyre slip, bumps and knocks, whether there is
// a roof over the road (tunnels, bridges, elevated roads: echo), and the sounding places nearby (pedestrian signals,
// convenience stores, pachinko halls). Filled once a frame by audioExtFill (audioscene.cpp).
#pragma once
#include <simd/simd.h>

struct AudioExt {
  bool valid = false;                       // false: nobody filled it in (the synth falls back on AudioState::slip)
  float latF = 0, latR = 0;                 // tyre slip angle (radians), worst wheel of the front and of the rear axle
  float longF = 0, longR = 0;               // wheel spin / lock (slip ratio), front and rear
  float grounded = 1;                       // share of the wheels on the road
  float impact = 0;                         // PhysCarState::impact this frame (m/s of sudden speed change)
  int hits = 0; float hitPower = 0;         // knocks to the bodywork: a counter, and the last one's size (impact / 12 m/s, 0..1)
  int thumps = 0; float thumpPower = 0;     // suspension knocks: a counter, and how hard the last one was (0..1)
  float cover = 0, coverLen = 0;            // how much there is overhead (0 open sky .. 1 roofed in), and how far it goes on (0 a bridge .. 1 a tunnel)
  float piyo = 0, kakko = 0, xingPan = 0;   // pedestrian-signal chirps (the two tunes mark the two directions), and where they are (-1 left .. 1 right)
  float store = 0, storePan = 0;            // a convenience store's door
  float pachi = 0, pachiPan = 0;            // a pachinko hall
  // ---- for the recorded car sounds (audiobank.h) ----
  bool menu = false;                        // the main menu is up over the running world: the car is ducked to near silence (set by the main code)
  int gear = 0;                             // the gearbox's gear (0 = unknown): a change down gets a blip, a change up a clunk
  float carPan = 0, carDist = 6;            // where the player's car is from the camera: -1 left .. 1 right, and how far (m)
  struct Other {                            // the nearest other vehicles. The simulation fills id, kind, x, y, z, speed, stall; audioExtFill works out the rest
    int id = -1, kind = -1;                 // id: any number that stays with the vehicle; kind: TrafficKind (traffic.h), or -1 for a sports car
    float x = 0, y = 0, z = 0, speed = 0, stall = 0;   // stall: seconds it has been held up
    float pan = 0, dist = 999; bool honk = false;      // honk: it is stuck behind the player and has had enough
  } other[6];
};

struct AudioState; struct Scene; struct PhysCarState;
// pcs: the player's car (null when nobody is driving); ear / look: the camera; time: the world's clock (seconds)
void audioExtFill(AudioState &a, const Scene &S, const PhysCarState *pcs, simd_float3 ear, simd_float3 look, float time);
// 0 = open sky above (x, z) for something at height y; otherwise the clearance to whatever is overhead (metres)
float audioOverhead(const Scene &S, float x, float y, float z);
