// The people in and on vehicles: riders on the two-wheelers, drivers and passengers in the cars, vans, taxis, trucks and buses,
// and the driver of the player's own car. They are the pedestrians' characters (crowd.cpp), seated by a small pose solver
// (occupants.inc, compiled as part of crowd.cpp because it uses the characters' skeletons).
//
// How it fits together:
//   * whoever builds a vehicle says where people sit in it (define: the seats, in the vehicle's own frame: +z forward, +y up,
//     +x the vehicle's left; Japan drives on the left, so the driver sits at -x);
//   * build() poses and skins a set of characters for every seat once, into the static buffers (traffic occupants cost no
//     skinning per frame: they are ordinary instanced meshes);
//   * each frame the simulation reports the vehicles it draws (vehicle: which instance slot holds the body's matrix), and
//     flush() adds one instance per occupant, drawn FROM THE VEHICLE'S OWN MATRIX. A vehicle that tips over, is thrown by a
//     collision or lies on its side therefore keeps its people in their seats with no further code; a rider who should come
//     off is simply not reported (flags & NO_RIDER) and the caller draws its own rag doll instead;
//   * the player's driver is the one occupant skinned live (hands turn the wheel, the head looks into the corner, the body
//     leans with lateral g).
#pragma once
#include "scene.h"
#include <vector>

namespace occupants {

enum Kind : uint8_t { DRIVER, PASSENGER, RIDER };
enum Look : uint8_t { ANYONE, UNIFORM };          // UNIFORM: a man in a dark suit (taxi and bus drivers)
enum Helmet : uint8_t { H_NONE, H_SCOOTER, H_FULL };   // H_SCOOTER: half and open-face helmets, mixed; H_FULL: full-face with a visor

struct Seat {
  Kind kind = DRIVER;
  simd_float3 hip = {0, 0.5f, 0};       // the hip joint's place (middle of the pelvis)
  float recline = 0.3f;                 // how far the trunk leans back (rad); negative leans forward (a sports motorcycle)
  // DRIVER: the steering wheel
  simd_float3 wheel = {0, 0.75f, 0.42f}; float wheelR = 0.18f, wheelTilt = 0.42f;   // rim centre, rim radius, how far the column is tipped up from level (rad)
  // RIDER: the left grip (the right one is its mirror image)
  simd_float3 grip = {0.28f, 1.0f, 0.3f};
  // where the left sole rests (the right is its mirror image about the seat's own centre line); for drivers: the pedals
  simd_float3 foot = {0.12f, 0.2f, 0.6f}; float footPitch = 0;                      // footPitch: toes pointed down (rad)
  float chance = 1;                     // how often somebody sits here
  Look look = ANYONE;
  Helmet helmet = H_NONE;
  float box = 0;                        // RIDER: the share of riders who carry a delivery box behind the seat...
  simd_float3 boxAt = {0, 0.9f, -0.6f}; //        ...and where its middle is
  uint8_t far = 0;                      // 1: only ever drawn at the lowest level of detail (bus passengers)
};

// say where people sit: `key` names the vehicle (traffic: the index of its model in Scene::npcCars; the racers' cars: PLAYER + index in Scene::cars)
enum { PLAYER = 10000 };
void define(int key, const std::vector<Seat> &seats);
// the default driving seat of a car, worked out from its size (used for any player car the table in occupants.inc does not list)
Seat carSeat(const CarModel &M);
// a simple steering wheel (rim, three spokes, boss), centred on the origin with its axis along +z: for interiors
MeshRange steeringWheelMesh(Scene &S, float radius);
void addSteeringWheel(Scene &S, simd_float3 centre, float radius, float tilt);   // the same, built in place into the mesh being made

void build(Scene &S);                   // once, after the characters are loaded (called by crowd::load)
bool ready();

enum Flags : uint32_t { NO_RIDER = 1 };
// a vehicle drawn this frame. inst: the slot in FrameData::inst that holds its body matrix (and last frame's);
// seed: something that stays the same for this vehicle's life, so the same people stay in it
void vehicle(int key, uint32_t seed, uint32_t inst, uint32_t flags = 0);
// the same for a vehicle whose matrix is known but has no instance slot of its own (a wreck, a display line-up); it is taken as standing still
void vehicleAt(int key, uint32_t seed, const simd_float4x4 &body, uint32_t flags = 0);
// the player's own car: its body matrix, the steering (-1 .. +1, + = right), lateral acceleration (m/s2, + = towards the car's left), speed (m/s)
void player(int car, const simd_float4x4 &body, float steer, float latAcc, float speed, float dt);
void flush(const Scene &S, FrameData &out);   // after crowd::flush: adds everybody to the frame

}  // namespace occupants
