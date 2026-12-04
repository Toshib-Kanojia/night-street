// Crashes, the scene side: collecting the pieces of street furniture that can be knocked down (see crash.h).
#include "crash.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>

const BrkInfo &brkInfo(int kind) {
  static const BrkInfo T[BK_KINDS] = {
      {"guard pipe", 14, 1.2f, 1.15f, 15},        // a two-metre section of the white kerbside rail
      {"bollard", 18, 1.5f, 1.1f, 20},
      {"sign post", 22, 1.8f, 0.9f, 30},          // bus-stop pole, taxi-rank sign, car-park sign
      {"signal pole", 140, 3.0f, 0.6f, 120},
      {"vending machine", 280, 3.5f, 0.6f, 200},
      {"bicycle", 16, 1.0f, 1.15f, 20},
      {"fence panel", 30, 1.8f, 1.1f, 25},
      {"bus shelter", 260, 3.5f, 0.6f, 150},
      {"utility pole", 420, 4.5f, 0.4f, 150},
      {"big sign", 300, 4.0f, 0.42f, 150},        // the restaurant's and the petrol station's signs on their poles
      {"road lamp", 90, 2.6f, 0.65f, 100},        // mountain-road lamp
      {"street lamp", 55, 2.2f, 0.7f, 100},
  };
  return T[std::clamp(kind, 0, int(BK_KINDS) - 1)];
}

BrkScope::BrkScope(Scene &scene, int kind, float yaw) : S(scene), i0(scene.idx.size()), b{}, fit(true) { b.kind = kind; b.yaw = yaw; }
BrkScope::BrkScope(Scene &scene, int kind, simd_float3 c, float yaw, float hx, float hy, float hz) : S(scene), i0(scene.idx.size()), b{}, fit(false) {
  b.kind = kind; b.yaw = yaw; b.x = c.x; b.y = c.y; b.z = c.z; b.hx = hx; b.hy = hy; b.hz = hz;
}
BrkScope::~BrkScope() {
  if (S.idx.size() <= i0) return;
  static const bool off = getenv("NS_NOBREAK") != nullptr;   // tests: leave everything in the static town, as it was
  if (off) return;
  if (fit) {
    float c = cosf(b.yaw), s = sinf(b.yaw), lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    for (size_t i = i0; i < S.idx.size(); i++) {
      const float *p = S.verts[S.idx[i]].p;
      float l[3] = {p[0] * c - p[2] * s, p[1], p[0] * s + p[2] * c};   // into the piece's own frame (the inverse of meshbuild's rotY)
      for (int k = 0; k < 3; k++) { lo[k] = std::min(lo[k], l[k]); hi[k] = std::max(hi[k], l[k]); }
    }
    float m[3] = {(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2};
    b.x = m[0] * c + m[2] * s; b.y = m[1]; b.z = -m[0] * s + m[2] * c;
    b.hx = (hi[0] - lo[0]) / 2; b.hy = (hi[1] - lo[1]) / 2; b.hz = (hi[2] - lo[2]) / 2;
  }
  b.range.first = uint32_t(S.brkIdx.size()); b.range.count = uint32_t(S.idx.size() - i0);
  S.brkIdx.insert(S.brkIdx.end(), S.idx.begin() + long(i0), S.idx.end());
  S.idx.resize(i0);
  S.breakables.push_back(b);
}

void buildBreakables(Scene &S) {
  if (S.breakables.empty()) return;
  const float T = 48;
  auto key = [&](const Scene::Breakable &b) { return (uint32_t(int(floorf(b.z / T)) + 512) << 10) | uint32_t(int(floorf(b.x / T)) + 512); };
  std::vector<Scene::Breakable> v = S.breakables;
  std::stable_sort(v.begin(), v.end(), [&](const Scene::Breakable &a, const Scene::Breakable &b) { return key(a) < key(b); });
  S.brkTiles.clear();
  int counts[BK_KINDS] = {0};
  for (size_t i = 0; i < v.size(); i++) {
    Scene::Breakable &b = v[i];
    uint32_t first = uint32_t(S.idx.size());
    S.idx.insert(S.idx.end(), S.brkIdx.begin() + b.range.first, S.brkIdx.begin() + b.range.first + b.range.count);
    b.range.first = first;
    counts[std::clamp(b.kind, 0, int(BK_KINDS) - 1)]++;
    if (S.brkTiles.empty() || key(v[S.brkTiles.back().first]) != key(b)) S.brkTiles.push_back({(floorf(b.x / T) + 0.5f) * T, (floorf(b.z / T) + 0.5f) * T, uint32_t(i), 0, {first, 0}});
    S.brkTiles.back().count++; S.brkTiles.back().range.count += b.range.count;
  }
  S.breakables.swap(v);
  for (auto &t : S.brkTiles) S.rtExtra.push_back(t.range);   // (each cell's pieces can be ray traced while all of them stand)
  S.brkIdx.clear(); S.brkIdx.shrink_to_fit();
  if (getenv("NS_DEBUG") || getenv("NS_INVENTORY")) {
    fprintf(stderr, "breakables: %zu pieces in %zu tiles:", S.breakables.size(), S.brkTiles.size());
    for (int k = 0; k < BK_KINDS; k++) if (counts[k]) fprintf(stderr, " %s %d,", brkInfo(k).name, counts[k]);
    fprintf(stderr, "\n");
  }
}

#include <memory>
static std::unique_ptr<BrkScope> gOpen;
void brkBegin(Scene &S, int kind, float yaw) { gOpen.reset(); gOpen = std::make_unique<BrkScope>(S, kind, yaw); }
void brkBegin(Scene &S, int kind, simd_float3 c, float yaw, float hx, float hy, float hz) { gOpen.reset(); gOpen = std::make_unique<BrkScope>(S, kind, c, yaw, hx, hy, hz); }
void brkEnd() { gOpen.reset(); }
