// The garage's meshes (private to garage.cpp and garagekit.cpp): wheels, discs, each car's fitted parts and its body cut into pieces, the room.
#pragma once
#include "tune.h"

// carassets.mm: what each run of a racer body's triangles was in its model file
struct CarSrcRun { uint32_t first, count; int mat; bool tex; std::string node, material; };
const std::vector<CarSrcRun> &carSourceRuns(int slot);
const char *carSourceFile(int slot);

struct CarKit {
  bool split = false;
  MeshRange core, wing, bumpF, bumpR, tips;           // the body's own triangles regrouped: everything else, the factory wing, the two bumpers, the factory exhaust tips
  MeshRange splitter[2], skirt[2], wingPart[3], exhaust[4], livery[5];
  float frontZ = 2.2f, rearZ = -2.2f, halfW = 0.9f, bumpYF = 0.2f, bumpYR = 0.25f;   // measured on the bodywork
  bool graphics = false;                              // the paint carries the model's own livery (the shader can paint over it: Instance.fx3.z)
  unsigned allow[T_COUNT];                            // bit n: value lo + n of that option can be chosen on this car
  float archGap[2] = {0.05f, 0.05f}, lipOut[2] = {0, 0};   // front / rear: room above the standard tyre under the arch, and how far the arch's lip stands outside the standard tyre's face
  float ground = 0.12f;                               // lowest point of the bodywork
  CarKit() { for (unsigned &a : allow) a = ~0u; }
};
struct GarageKit {
  bool ok = false;
  std::vector<CarKit> car;                            // one per racer (Scene::cars)
  MeshRange rim[7], tyre[5], disc, caliper, room;
  float rimFace[7] = {0.4f, 0.4f, 0.4f, 0.4f, 0.4f, 0.4f, 0.4f};   // where each design's spokes sit across the wheel (-0.5 inboard .. 0.5 outboard)
  simd_float3 roomPos = {0, -70, 0};
  const CarKit &of(int c) const { static const CarKit none; return car.empty() ? none : car[size_t(c) % car.size()]; }
};
const GarageKit &garageKit();
const float TYRE_K[5] = {0.66f, 0.70f, 0.74f, 0.78f, 0.82f};   // rim radius / tyre radius of the five tyre meshes
const float ROOM_W = 26, ROOM_D = 17, ROOM_H = 5.4f;
