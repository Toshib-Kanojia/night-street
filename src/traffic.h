// Everyday traffic: the table of vehicle types, their colours, where each belongs in the town, and the cars parked at the kerb.
// The meshes are built by buildTraffic() (traffic.cpp) and appended to Scene::npcCars (the first four entries there stay the old
// taxi, saloon, kei van and patrol car from cars.cpp); the moving side lives in traffic_sim.inc, inside the simulation.
#pragma once
#include "scene.h"

enum TrafficKind { TK_KEI, TK_KEITRUCK, TK_KEIVAN, TK_HATCH, TK_SALOON, TK_ESTATE, TK_MINIVAN, TK_TAXI, TK_VAN, TK_TRUCK, TK_BUS, TK_SCOOTER, TK_MOTO, TK_KINDS };
const char *trafficKindName(int kind);

// Lamp switches, carried in the w of an instance's tint (1 = lamps on, nothing else: what every other instance already has).
// Vertices of material MAT_LAMP say in uv.x which lamp they belong to; the shader (lampGain) puts the two together.
enum TrafficLamp { TL_ON = 1, TL_BRAKE = 2, TL_LEFT = 4, TL_RIGHT = 8, TL_SIGN = 16 };

struct TrafficType {
  const char *name;      // e.g. "taxi_black", "bus_city", "scooter_a"
  TrafficKind kind;
  int model;             // index into Scene::npcCars
  float vmax, accel, brake, aLat;   // how it is driven (m/s, m/s^2)
  int count;             // how many circulate
  bool bike;             // two wheels: leans into corners, the wheels are part of the body
  int plate;             // which of Scene::plates it carries
};
const std::vector<TrafficType> &trafficTypes();              // empty until buildTraffic() has run
int trafficType(const char *name);                           // index by name, -1 if there is none
int trafficFirst(TrafficKind kind);                          // the first type of a kind, -1 if there is none
const CarModel *trafficModel(const Scene &S, int type);      // nullptr when out of range
simd_float4 trafficColour(int type, uint32_t seed);          // a body colour, weighted the way Japanese traffic is (linear rgb, w = 1)

// where a point lies in the town (the same districts the generator builds by)
enum TrafficZone { TZ_NEON, TZ_DOWNTOWN, TZ_OLDTOWN, TZ_BAND, TZ_PORT, TZ_WEST, TZ_FARM, TZ_NONE };
int trafficZone(float x, float z);
// how much a type belongs on a road at this spot, 0..1 (taxis by the station and the bars, trucks at the port, kei cars and scooters in the lanes, buses on avenues only)
float trafficZoneWeight(int type, float x, float z, int roadClass);

// the cars standing still: every entry of Scene::parking, with the model and colour chosen for it
struct TrafficParked { float x, y, z, yaw; int model; simd_float4 tint; bool hazard; };
const std::vector<TrafficParked> &trafficParked(const Scene &S);
