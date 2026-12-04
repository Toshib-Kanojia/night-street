// Real tree, shrub and street-furniture models (Poly Haven, CC0), reduced to game size by tools/meshpack.mm and read here from
// its .nsm files. Each model's meshes go into the shared vertex buffer; the game draws them as instances near the camera.
#include "meshbuild.h"
#include "trees.inc"
#include <cstdio>
#include <cstring>
#include <string>
using namespace mb;

namespace {
struct Def { const char *file; int kinds; };   // kinds: bit k set = may stand for plant kind k (0 conifer, 1 broadleaf, 2 small tree, 3 shrub)
const Def PLANT_MODELS[] = {
    {"fir_tree_01", 1}, {"fir_tree_01_b", 1}, {"fir_tree_01_c", 1}, {"fir_sapling_medium", 1}, {"fir_sapling_medium_b", 1},
    {"jacaranda_tree", 16}, {"tree_small_02", 2 | 4}, {"island_tree_01", 2 | 4}, {"island_tree_02", 4}, {"island_tree_03", 4 | 8},
    {"searsia_lucida", 4 | 8}, {"searsia_lucida_b", 8}, {"shrub_02", 8}, {"shrub_02_b", 8}};   // (16 = big broadleaf, for tall spots only)

int layerFor(Scene &S, const std::string &tex) {
  for (size_t i = 0; i < S.modelTex.size(); i++) if (S.modelTex[i] == tex) return int(i);
  S.modelTex.push_back(tex);
  return int(S.modelTex.size()) - 1;
}
bool load(Scene &S, const std::string &dir, const char *name, Scene::Model &M, float scale = 1, bool blossom = false) {
  FILE *f = fopen((dir + "/" + name + ".nsm").c_str(), "rb");
  if (!f) return false;
  struct { char magic[4]; uint32_t nv, ni, ns; float bb[6]; } h;
  struct Sub { uint32_t first, count, flags; char tex[64]; };
  struct NV { float p[3], n[3], uv[2]; };
  bool ok = fread(&h, sizeof h, 1, f) == 1 && !memcmp(h.magic, "NSM1", 4) && h.nv > 0 && h.nv < 400000 && h.ni < 1200000 && h.ns > 0 && h.ns < 16;
  std::vector<Sub> subs; std::vector<NV> nv; std::vector<uint32_t> idx;
  if (ok) { subs.resize(h.ns); nv.resize(h.nv); idx.resize(h.ni);
    ok = fread(subs.data(), sizeof(Sub), h.ns, f) == h.ns && fread(nv.data(), sizeof(NV), h.nv, f) == h.nv && fread(idx.data(), 4, h.ni, f) == h.ni; }
  fclose(f);
  if (!ok) return false;
  M.height = std::max(0.05f, h.bb[4]) * scale; M.radius = std::max(std::max(-h.bb[0], h.bb[3]), std::max(-h.bb[2], h.bb[5])) * scale;
  for (auto &s : subs) {
    if (uint64_t(s.first) + s.count > h.ni) return false;
    s.tex[63] = 0;
    // a picture of the tree library may stand on another's layer, or in one quarter of a shared layer (src/trees.inc)
    int quarter = -1; const char *tex = s.tex;
    for (const TreeTex &a : TREE_TEX) if (!strcmp(a.tex, s.tex)) { tex = a.to; quarter = a.quarter; break; }
    int layer = layerFor(S, tex);
    uint32_t base = uint32_t(S.verts.size()), first = uint32_t(S.idx.size());
    // (each part gets its own copy of the vertices it uses: the layer number travels in the vertex)
    std::vector<int32_t> remap(h.nv, -1);
    for (uint32_t k = 0; k < s.count; k++) {
      uint32_t vi = idx[s.first + k];
      if (vi >= h.nv) return false;
      if (remap[vi] < 0) {
        const NV &q = nv[vi];
        Surf sf{Col{1, 1, 1}, layer / 255.f, (s.flags & 1) ? MAT_TREECUT : MAT_TREE, Col{1, 1, 1}, blossom && (s.flags & 1) ? 0.5f : 0.f};   // (the glow channel is not light here: it marks blossom for the shader)
        V3 n = v3(q.n[0], q.n[1], q.n[2]); float l = simd_length(n); n = l > 1e-5f ? n / l : v3(0, 1, 0);
        uint32_t ni = addVert(S, v3(q.p[0], q.p[1], q.p[2]) * scale, n, sf, q.uv[0], q.uv[1]);
        S.verts[ni].uv[0] = q.uv[0]; S.verts[ni].uv[1] = q.uv[1];   // (0, 0 is a real coordinate here)
        if (quarter >= 0) { S.verts[ni].uv[0] = std::clamp(q.uv[0], 0.006f, 0.994f) * 0.5f + (quarter % 2) * 0.5f; S.verts[ni].uv[1] = std::clamp(q.uv[1], 0.006f, 0.994f) * 0.5f + (quarter / 2) * 0.5f; }
        S.verts[ni].col[0] = S.verts[ni].col[1] = S.verts[ni].col[2] = 255;   // pure white: the instance's tint colours it
        remap[vi] = int32_t(ni - base);
      }
      S.idx.push_back(base + uint32_t(remap[vi]));
    }
    M.parts.push_back({first, s.count});
  }
  return true;
}
}  // namespace

void buildModels(Scene &S, const char *dir) {
  RNG R(515151);
  std::vector<int> kinds;
  for (const Def &d : PLANT_MODELS) {
    Scene::Model M;
    if (!load(S, dir, d.file, M)) { fprintf(stderr, "model missing or unreadable: %s/%s.nsm\n", dir, d.file); continue; }
    S.models.push_back(M); kinds.push_back(d.kinds);
  }
  // the tree library: one model per species; the trees scenery.cpp planted carry their species until now (model = -kind)
  {
    std::vector<int> of(T_END, -1);
    for (int k = T_FIRST; k < T_END; k++) {
      bool used = false; for (auto &t : S.plantInst) if (t.model == -k) { used = true; break; }
      Scene::Model M;
      if (!used) continue;
      if (!load(S, dir, TREES[k - T_FIRST].model, M, 1, TREES[k - T_FIRST].flags & 1)) { fprintf(stderr, "model missing or unreadable: %s/%s.nsm\n", dir, TREES[k - T_FIRST].model); continue; }
      of[size_t(k)] = int(S.models.size()); S.models.push_back(M); kinds.push_back(0);
    }
    size_t n = 0;
    for (auto &t : S.plantInst) { if (t.model < 0) { int m = -t.model < T_END ? of[size_t(-t.model)] : -1; if (m < 0) continue; t.model = m; } S.plantInst[n++] = t; }
    S.plantInst.resize(n);
  }
  // street furniture: for each kind the generator asked for, the models that may stand for it
  struct PDef { int kind; const char *file; };
  const PDef PROPS[] = {{Scene::P_AIRCON, "exterior_aircon_unit"}, {Scene::P_AIRCON, "exterior_aircon_unit_rusted"}, {Scene::P_BARRIER, "concrete_road_barrier"}, {Scene::P_BARRIER, "concrete_road_barrier_02"},
                        {Scene::P_UTILBOX, "utility_box_01"}, {Scene::P_UTILBOX, "utility_box_02"}, {Scene::P_LPG, "propane_tank"}, {Scene::P_LPG, "small_lpg_tank"},
                        {Scene::P_TYRE, "old_tyre"}, {Scene::P_HANDTRUCK, "hand_truck"}, {Scene::P_WETSIGN, "WetFloorSign_01"}, {Scene::P_MANHOLE, "water_manhole_cover"},
                        {Scene::P_TRASH, "metal_trash_can"}, {Scene::P_TRASH, "metal_trash_can_rust"}, {Scene::P_BOXES, "cardboard_box_01"}};
  std::vector<std::vector<int>> byKind(Scene::P_KINDS);
  for (const PDef &d : PROPS) {
    Scene::Model M;
    if (!load(S, dir, d.file, M)) { fprintf(stderr, "model missing or unreadable: %s/%s.nsm\n", dir, d.file); continue; }
    byKind[size_t(d.kind)].push_back(int(S.models.size())); S.models.push_back(M); kinds.push_back(0);
  }
  for (auto &q : S.propSpots) {
    const auto &v = byKind[size_t(std::clamp(q.kind, 0, int(Scene::P_KINDS) - 1))];
    if (v.empty()) continue;
    float g = R.range(0.8f, 0.97f);
    S.plantInst.push_back({q.x, q.y, q.z, q.scale, q.yaw, v[size_t(R.irange(0, int(v.size()) - 1))], {g, g, g}});
  }
  // breakable props drawn from real models where one fits: beer crate, oil drum, litter bin (and a rusty one), a cardboard box
  struct LDef { int slot; const char *file; float scale; };
  for (const LDef &d : {LDef{1, "plastic_crate_03", 1.12f}, LDef{2, "Barrel_01", 1.f}, LDef{3, "metal_trash_can", 0.94f}, LDef{10, "metal_trash_can_rust", 0.94f}, LDef{9, "cardboard_box_01", 0.9f}}) {
    Scene::Model M;
    if (load(S, dir, d.file, M, d.scale) && M.parts.size() == 1) S.propLook[d.slot] = M.parts[0];
  }
  if (S.models.empty()) return;
  if (getenv("NS_TREESTAT")) fprintf(stderr, "models: %zu packed models, %zu texture layers (1024 x 1024 with mips: %.0f MB), %zu instances placed so far\n", S.models.size(), S.modelTex.size(), S.modelTex.size() * 5.59, S.plantInst.size());
  // every planted spot gets one of the models of its kind, scaled to the height the planner asked for
  for (auto &t : S.plantSpots) {
    int want = 1 << std::clamp(int(t.z), 0, 3), pick[16], n = 0;
    if (int(t.z) == 1 && t.w > 11) want |= 16;
    for (size_t i = 0; i < kinds.size() && n < 16; i++) if (kinds[i] & want) pick[n++] = int(i);
    if (!n) continue;
    int m = pick[R.irange(0, n - 1)];
    float g = R.range(0.75f, 1.0f);
    S.plantInst.push_back({t.x, S.height(t.x, t.y) - 0.08f, t.y, t.w / S.models[size_t(m)].height, R.range(0, 6.283f), m, {g * R.range(0.9f, 1.05f), g, g * R.range(0.82f, 1.0f)}});
  }
}
