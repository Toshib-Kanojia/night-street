// Crashes: street furniture that gives way, vehicles with weight, people who can be knocked down.
// This header is the generators' side of it: a piece of furniture is built like anything else (boxes into the scene), inside a
// BrkScope; its triangles are then kept out of the static town, so the game can draw the piece standing, flying or lying where
// it fell. The moving side is crash_sim.inc (inside the simulation) and physics_crash.inc (the bodies).
#pragma once
#include "scene.h"

enum BrkKind { BK_PIPE, BK_BOLLARD, BK_SIGN, BK_SIGNAL, BK_VENDING, BK_BIKE, BK_FENCE, BK_SHELTER, BK_POLE, BK_BIGSIGN, BK_HILLLAMP, BK_LAMP, BK_KINDS };
struct BrkInfo { const char *name; float mass, breakSpeed, give; int score; };   // kg; the speed (m/s) of a blow that shears it; how completely it is carried off (0..1)
const BrkInfo &brkInfo(int kind);

struct BrkScope {
  Scene &S; size_t i0; Scene::Breakable b; bool fit;
  // everything built while this object lives becomes one breakable piece. With no box given, the piece's own bounds (turned by yaw) are used
  BrkScope(Scene &scene, int kind, float yaw);
  BrkScope(Scene &scene, int kind, simd_float3 centre, float yaw, float hx, float hy, float hz);
  ~BrkScope();
};
void buildBreakables(Scene &S);   // after the whole static town: appends the pieces' triangles to the index buffer, grouped by where they are
// the same without a block: everything built between the two calls is one piece
void brkBegin(Scene &S, int kind, float yaw);
void brkBegin(Scene &S, int kind, simd_float3 centre, float yaw, float hx, float hy, float hz);
void brkEnd();
