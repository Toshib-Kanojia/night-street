// Scene data shared between the generators (C++) and the renderer (Objective-C++).
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include <simd/simd.h>
#include <cmath>
#include "weather.h"

// 32-byte vertex. Procedural surface detail (windows, asphalt, paving, blossoms…)
// is generated in the shaders from the material id, so geometry stays small.
struct Vertex {
  float p[3];
  int8_t n[3];     // normal * 127
  int8_t mat;      // Mat id
  uint8_t col[4];  // albedo rgb (gamma), roughness
  uint8_t emi[4];  // emissive rgb (gamma), intensity / 8
  float uv[2];
};

enum Mat : int8_t {
  MAT_PLAIN = 0,
  MAT_FACADE = 1,    // building wall: procedural lit/dark window grid
  MAT_ASPHALT = 2,   // wet road
  MAT_WALK = 3,      // paving tiles
  MAT_PAINT = 4,     // road markings
  MAT_GROUND = 5,
  MAT_METAL = 6,
  MAT_SHOP = 7,      // lit shopfront glass with shelves behind
  MAT_FOLIAGE = 8,   // alpha-tested blossom / leaf cards (uv)
  MAT_MOUNTAIN = 9,  // distant ridges: self-shaded, not fogged like the town
  MAT_SIGNAL = 10,   // traffic light lamp (col: lamp index, group, phase)
  MAT_SCREEN = 11,   // animated LED billboard (uv, col.r = seed)
  MAT_SIGN = 12,     // shop sign from the text atlas (uv)
  MAT_GLASS = 13,    // car glass
  MAT_CARPAINT = 14, // clear-coated paint
  MAT_STICKER = 15,  // decal from the atlas (uv, alpha cut-out)
  MAT_WOOD = 16,     // dark timber wall with plank lines
  MAT_LATTICE = 17,  // glowing shopfront behind wooden slats
  MAT_ROOF = 18,     // Japanese roof tiles
  MAT_WATER = 19,    // canal
  MAT_TYRE = 20,     // car surfaces with photo detail, mapped in the car's own space through uv (metres):
  MAT_CARBON = 21,   //   tyre rubber, carbon weave, wheel metal, interior trim
  MAT_RIM = 22,
  MAT_TRIM = 23,
  MAT_PLANT = 24,    // a tree or shrub: a picture of a real model on a card (uv; roughness holds the picture's layer / 16)
  MAT_PBR = 25,      // a surface from the material library (uv.x = layer, uv.y = tiles per metre; the colour tints it)
  MAT_TREE = 26,     // a real tree or prop model with its own picture (uv; roughness holds the texture layer / 255)
  MAT_TREECUT = 27,  //   the same, cut out along the picture's alpha (leaves)
  MAT_LAMP = 28,     // a vehicle lamp the simulation switches (uv.x: 1 head / marker, 2 tail + brake, 3 left indicator, 4 right indicator, 5 roof sign, 7 stop lamp; the instance tint's w carries the switches, see traffic.h)
};

struct Light {
  simd_float4 posRadius;  // xyz, radius
  simd_float4 color;      // rgb (HDR), w = 1 casts ray-traced shadows
};

struct MeshRange { uint32_t first = 0, count = 0; };
struct UVRect { float u0, v0, u1, v1, aspect; };

struct RoadSample { float x, z, tx, tz, y; };
struct NetEdge { int a, b, cls; float w, walk; std::vector<RoadSample> pts; };  // cls: 0 avenue, 1 street, 2 alley
struct NetNode { float x, z, r; std::vector<int> edges; };

struct Crossing {
  float x, z, tx, tz, halfW, walk;   // where a road crosses the railway (tangent points toward +x)
  simd_float4 arm[4];                // barrier pivots: x, y, z, yaw
  float armLen;
  simd_float3 lamp[8];               // warning lamps (flash in pairs)
};

struct CarModel { MeshRange body, wheel; float L, W, wheelR, zF, zR, track, tireW; int type; bool mirrorWheel = false;   float head[3] = {0, 0, 0}, tail[3] = {0, 0, 0}; float paint[3] = {1, 1, 1};   // lamp centres on the +x side (x, y, z); y = 0 means unknown
  int kind = -1;   // traffic.h TrafficKind (-1: not a traffic model)
};   // mirrorWheel: the wheel mesh has an outer face, so the far side is drawn turned round

struct PedModel { std::vector<MeshRange> walk, run, clap, jump; MeshRange idle; };   // baked animation frames of one figure

struct Camera {
  simd_float3 pos = {0, 30, 80};
  simd_float3 target = {0, 0, 0};
  float fovY = 58.f;   // degrees
  float focus = 0, blur = 0;   // lens: distance in focus (m) and how strongly the rest falls soft (0 = everything sharp)
  float roll = 0;
};

struct Scene {
  std::vector<Vertex> verts;
  std::vector<uint32_t> idx;
  std::vector<Light> lights;
  float x0, z0, x1, z1;                 // world bounds of the road network
  std::vector<uint8_t> occ; int occX0 = 0, occZ0 = 0, occW = 0, occH = 0;   // 1 m occupancy grid from the generator (4 = built on / sea)
  std::vector<simd_float3> flyPath;     // centre line of the main avenue
  int roads = 0, junctions = 0, buildings = 0, trees = 0;

  MeshRange staticRT;       // static geometry that also goes into the ray-tracing structure
  MeshRange staticRaster;   // static geometry drawn only (foliage cards, mountains)
  std::vector<NetNode> nodes;
  std::vector<NetEdge> edges;
  std::vector<CarModel> cars;
  std::vector<CarModel> npcCars;      // taxi, saloon, kei van (white paint, tinted per instance)
  MeshRange pedBody[3], pedLeg, pedArm, umbrella, trainCar, xingArm;
  MeshRange props[16];                  // breakable street furniture: cone, crate, barrel, bin, signboard, street lamp (warm), street lamp (cool)
  std::vector<simd_float4> lampPosts;   // street lamps the game draws and can knock down: x, z, yaw, kind (0 warm, 1 cool)
  std::vector<std::array<float, 10>> pads;   // raised pavement corners at junctions (five points, x z)
  std::vector<simd_float3> posts;       // lamp posts, poles and tree trunks (x, z, radius): solid for the player
  std::vector<Crossing> crossings;
  std::vector<PedModel> people;       // open-source rigged figures (empty → built-in figures are used)
  int scrambleNode = -1;
  std::vector<std::vector<MeshRange>> walkers;    // the same figures with a generated stride (frames)
  std::vector<std::vector<MeshRange>> standers;   // bystanders with their own idle loop (frames)
  simd_float3 tower = {0, -1, 0};        // base of the broadcasting tower (y < 0: none)
  std::vector<int> towerEdges;
  std::vector<int> coastEdges;           // the zig-zag road along the sea
  std::vector<int> hillEdges;            // the mountain road
  // height of the ground above the flat town (the hill area), on a 2 m grid; bridges are added on top
  std::vector<float> hgt; int hX0 = 0, hZ0 = 0, hW = 0, hH = 0; float hInv = 0.5f;   // (hInv: grid cells per metre)
  // the mountain passes (hill.inc): the road-network nodes each one runs between, and its roads in order from the foot
  struct HillPass { std::string name; int foot = -1, mid = -1, top = -1; std::vector<int> edges; };
  std::vector<HillPass> passes;
  struct HillRow { float wl, wr, bank; };   // one per centre-line sample of a hill road: tarmac half width to the left and the right, cross-fall (rise per metre toward the left)
  std::vector<std::vector<HillRow>> hillRows;   // in the order of hillEdges
  float hillAt(float x, float z) const {
    if (hgt.empty()) return 0;
    float fx = (x - hX0) * hInv, fz = (z - hZ0) * hInv;
    if (!(fx >= 0 && fz >= 0 && fx < hW - 1 && fz < hH - 1)) return 0;   // (written so that NaN is rejected too)
    int ix = int(fx), iz = int(fz); float tx = fx - ix, tz = fz - iz;
    const float *r0 = &hgt[size_t(iz) * hW + ix], *r1 = r0 + hW;
    return (r0[0] * (1 - tx) + r0[1] * tx) * (1 - tz) + (r1[0] * (1 - tx) + r1[1] * tx) * tz;
  }
  float height(float x, float z) const;
  std::vector<simd_float4> plantSpots;   // trees and shrubs to stand up as picture cards: x, z, kind (0 conifer, 1 broadleaf, 2 small tree, 3 shrub), height
  struct Model { std::vector<MeshRange> parts; float height = 1, radius = 1; };   // a packed model (tools/meshpack.mm): its meshes in the shared buffers
  std::vector<Model> models;
  std::vector<std::string> modelTex;     // picture file for each layer of the models' texture array
  struct PlantInst { float x, y, z, scale, yaw; int model; float tint[3]; float lean[2] = {0, 0}; };   // model < 0: a species of src/trees.inc still to be resolved; lean: how far the top stands off the foot, per metre of height (x, z)
  std::vector<PlantInst> plantInst;      // every tree and shrub as a real model, drawn when the camera is near (the picture card stands in beyond that)
  enum PropKind { P_AIRCON, P_BARRIER, P_UTILBOX, P_LPG, P_TYRE, P_HANDTRUCK, P_WETSIGN, P_MANHOLE, P_TRASH, P_BOXES, P_KINDS };
  struct PropSpot { float x, y, z, yaw, scale; int kind; };
  std::vector<PropSpot> propSpots;       // real street-furniture models the generator asked for (models.cpp picks a variant for each)
  MeshRange propLook[16];                // packed models that replace or add to the breakable props' looks (see cars.cpp)
  struct Block { float c[4][2]; float h; };   // a building's footprint corners (x, z) and height, for the maps
  std::vector<Block> blocks;
  struct TuneBay { float x, z, yaw, hw, hd; };   // a tuning garage's working bay: centre of its floor, the way it faces, half width and half depth
  std::vector<TuneBay> tuneBays;
  std::vector<MeshRange> rtExtra;        // further meshes that are drawn as instances and want to be ray traced (garage.cpp)
  simd_float3 summit = {0, -1, 0};
  simd_float3 meet = {0, -1, 0};          // the parking-area meet spot, where a drive starts (y < 0: none)
  simd_float3 pagoda = {0, -1, 0};        // the old town's pagoda (y < 0: none)        // the lookout at the top of the mountain passes (y < 0: none)
  simd_float3 lighthouse = {0, -1, 0};   // lamp of the lighthouse (y < 0: none)
  std::vector<simd_float4> benches;      // somewhere to sit: middle of the seat (x, y, z) and the way a sitter faces
  std::vector<simd_float3> steam;        // vents that breathe steam into the street
  std::vector<simd_float4> soundSpots;   // places with a sound of their own: x, z, kind (0 convenience store, 1 pachinko hall, 2 signalled junction), signal phase
  struct Poi { float x, z, rx, rz; int kind; };   // modes: a place and the road in front of it (0 restaurant, 1 petrol station, 2 convenience store)
  std::vector<Poi> pois;
  MeshRange festival;                    // summer festival week: lantern strings and stalls (weather.cpp), drawn only in summer
  float expressZ = 0, expressX0 = 0, expressX1 = 0, expressY = -1;   // elevated expressway (y < 0: none)           // the four roads round its block

  std::vector<uint8_t> atlas;  // RGBA8 sign atlas
  int atlasSize = 0;
  std::vector<UVRect> vSigns, hSigns, stickers, banners, numbers, sideGfx;
  UVRect tireText{};
  std::vector<UVRect> plates;           // number plates (invented registrations)
  std::vector<simd_float2> canalCross;  // (z, half width) of every bridge over the canal
  std::vector<simd_float4> parking;     // parked cars: x, z, yaw, car type
  struct ParkLot { float ex, ez, nx, nz, tx, tz, reach, hw, walk, w; };   // road point in front, direction to the lot, road tangent, distance to the aisle
  std::vector<ParkLot> lots;
  struct Bay { float x, z, tx, tz, nx, nz, lat; };   // kerbside gap between two parked cars: centre, road tangent, direction to the kerb, distance from the centre line
  std::vector<Bay> bays;
  std::vector<simd_float3> clearZones;  // x, z, radius: no kerbside furniture here (driveways)
  std::vector<simd_float4> kerbRows;    // rows of cars parked at the kerb (traffic.cpp): x, z on the road's centre line, half length, the width left to drive in
  std::vector<simd_float4> shopFronts;  // x, z, rotation, kind (0 convenience store, 1 warehouse): where delivery vehicles stop
  std::vector<simd_float3> treeSpots;   // extra trees: x, z, species (0 sakura, 1 zelkova)
  // ---- trains, level crossings and working places (rail.cpp, places.cpp) ----
  struct Place { int kind; float x, z, rot, w, d; };   // 0 fuel pump, 1 car-wash bay (w, d: half width, half length), 2 convenience store (its lot), 4 shop front (w: width, d: height)
  std::vector<Place> places;
  std::vector<MeshRange> extraRT;       // more moving meshes for the ray-tracing structure (the train's cars)
  std::vector<UVRect> townSigns;        // destination board, station name, taxi rank, bus stop, car wash (atlas.mm)
  // ---- street furniture that can be knocked down (crash.h): its triangles are kept out of the static town and drawn by the game ----
  struct Breakable { float x, y, z, yaw, hx, hy, hz; int kind; MeshRange range; };   // box (centre, turned by yaw, half extents) and its triangles
  struct BrkTile { float x, z; uint32_t first, count; MeshRange range; };            // pieces [first, first + count) stand in one 48 m cell; range: all their triangles
  std::vector<Breakable> breakables;
  std::vector<BrkTile> brkTiles;
  std::vector<uint32_t> brkIdx;         // (only while the town is being built)
};

const float CANAL_X = -575.f, CANAL_W = 12.f;
const float RIVER_X = 658.f, RIVER_W = 30.f;   // the river, east of the centre, running north to the bay
const float RAIL_X = 36.f, TRACK_OFF = 2.2f;   // double-track railway running north–south
// road height: humped canal bridges, and a low ramp up to rail level at the level crossings
inline float bridgeY(float x) {
  float d = fabsf(x - CANAL_X), span = CANAL_W / 2 + 12, y = d < span ? 0.7f * (1 + cosf(float(M_PI) * d / span)) : 0.f;
  { float dr = fabsf(x - RIVER_X), sp = RIVER_W / 2 + 16; if (dr < sp) y += 1.1f * (1 + cosf(float(M_PI) * dr / sp)); }   // the river bridges arch higher
  float r = fabsf(x - RAIL_X);
  if (r < 10) { float t = r < 4.5f ? 1.f : 1 - (r - 4.5f) / 5.5f; y += 0.2f * t * t * (3 - 2 * t); }
  return y;
}

inline float Scene::height(float x, float z) const { float h = hillAt(x, z); return bridgeY(x) * (h > 2 ? 0.f : 1 - h * 0.5f) + h; }   // the canal bridge and railway humps belong to the flat town only

// per-frame data produced by the simulation
struct InstanceData { simd_float4x4 model, prev; simd_float4 tint; simd_float4 fx = {0, 0, 0, 0}, fx2 = {0, 0, 0, 0}, fx3 = {0, 0, 0, 0}; };   // fx..: the player's car (finish, grime, damage; see tune.h and carFx in the shader)
struct DrawItem { MeshRange range; uint32_t firstInstance, instanceCount; bool rt; };
struct Spot { simd_float4 posRange; simd_float4 dirCos; simd_float4 color; };
// camera-facing sprite vertex for smoke, petals, rain, flames and light halos
struct PVert { float pos[3]; float kind; float uv[2]; float pad[2]; float col[4]; };

struct FrameData {
  struct DynDraw { MeshRange range; uint32_t baseVertex, inst; };   // range: indices in the static buffer, relative to baseVertex in dynVerts
  std::vector<Vertex> dynVerts; std::vector<DynDraw> dynDraws;      // geometry rebuilt every frame (people, skinned on the CPU)
  std::vector<PVert> particles;     // 6 vertices per sprite, premultiplied colour
  std::vector<InstanceData> inst;   // slot 0 is always identity (static scene)
  std::vector<DrawItem> draws;
  std::vector<Spot> spots;
  Camera cam;
  bool cut = false;                 // camera cut this frame → reset temporal history
  float timeScale = 1;              // < 1 during slow motion
  float rain = 0;
  Env env;                          // time of day, weather and season (weather.h)
  size_t baseInst = 0, baseDraws = 0;   // where the near-camera tree models begin in inst and draws (they are always last)
};

void buildScene(Scene &scene);            // scene.cpp: roads, town, lights
void hillReport(const Scene &scene, const char *prefix);   // hill.cpp: long profiles, limits and maps of the mountain roads (NS_HILLPROF)
void buildScenery(Scene &scene);          // scenery.cpp: trees, mountains (raster-only range)
void buildModels(Scene &scene, const char *dir);   // models.cpp: packed tree and prop models
void buildCarModels(Scene &scene);        // cars.cpp: car + wheel + pedestrian meshes
void buildTraffic(Scene &scene, const char *dir);     // traffic.cpp: everyday vehicles (see traffic.h) and the cars parked at the kerb
void buildCarAssets(Scene &scene, const char *dir);   // carassets.mm: open-licence car bodies replace the built-in racers
void buildPeople(Scene &scene, const char *dir);   // people.mm: CC0 rigged figures, animation baked to frames
void buildFestival(Scene &scene);         // weather.cpp: paper lanterns across the shopping streets, a few stalls
void buildSignAtlas(Scene &scene);        // atlas.mm: Japanese sign textures (CoreText)
void buildPlaces(Scene &scene);           // places.cpp: station platforms, bus stops, bays, bicycles (static; called by buildScene)
void buildTownMeshes(Scene &scene);       // rail.cpp: the train, barriers, brushes, birds and the other moving pieces
