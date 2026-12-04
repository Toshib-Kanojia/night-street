// Trees (the planting plan: which species stands where, as model instances and far picture cards) and layered ridge mountains.
// Planter boxes go into the ray-traced static range; cards, petal patches and mountains are raster-only.
#include "meshbuild.h"
#include "plants.inc"
using namespace mb;

namespace {
float vnoise(float x, float y) {
  auto h = [](float i, float j) { float n = sinf(i * 127.1f + j * 311.7f) * 43758.5453f; return n - floorf(n); };
  float xi = floorf(x), yi = floorf(y), xf = x - xi, yf = y - yi;
  float u = xf * xf * (3 - 2 * xf), v = yf * yf * (3 - 2 * yf);
  return (h(xi, yi) * (1 - u) + h(xi + 1, yi) * u) * (1 - v) + (h(xi, yi + 1) * (1 - u) + h(xi + 1, yi + 1) * u) * v;
}
float ridged(float x, float y) {
  float a = 0.5f, f = 1, s = 0, w = 1;
  for (int i = 0; i < 6; i++) {
    float n = 1 - fabsf(vnoise(x * f, y * f) * 2 - 1);
    n *= n * w; w = std::min(1.f, n * 2);
    s += n * a; a *= 0.5f; f *= 2.03f;
  }
  return s;
}

// one tree of the library (src/trees.inc): where it stands, how tall, which way it is turned, its tint and its lean
struct Tree { float x, y, z, h; int kind; float yaw, tint[3], lean[2]; };
inline bool isSakura(int k) { return k >= T_SAKURA_YOSHINO && k <= T_SAKURA_SAPLING; }
}  // namespace

void buildScenery(Scene &S) {
  RNG R(2024), RV(424242);
  const Surf planter{hex(0x5a5550), 0.9f};
  const bool stats = getenv("NS_TREESTAT") != nullptr;
  // ---- nothing is planted on a carriageway: every road sample and junction goes into a coarse grid, and each tree asks it first ----
  const float RC = 16.f;
  const int rgW = int((S.x1 - S.x0 + 400) / RC) + 2, rgH = int((S.z1 - S.z0 + 400) / RC) + 2;
  std::vector<std::vector<simd_float3>> rgrid(size_t(rgW) * rgH);   // x, z, half width
  auto rput = [&](float x, float z, float hw) { int gx = int((x - S.x0 + 200) / RC), gz = int((z - S.z0 + 200) / RC); if (gx >= 0 && gz >= 0 && gx < rgW && gz < rgH) rgrid[size_t(gz) * rgW + gx].push_back(simd_make_float3(x, z, hw)); };
  for (auto &e : S.edges) for (auto &q : e.pts) rput(q.x, q.z, e.w / 2);
  for (auto &nd : S.nodes) { float hw = nd.r; for (int ei : nd.edges) if (ei >= 0 && ei < int(S.edges.size())) hw = std::max(hw, S.edges[ei].w / 2); rput(nd.x, nd.z, hw); }
  auto offRoad = [&](float x, float z, float margin) {
    int gx = int((x - S.x0 + 200) / RC), gz = int((z - S.z0 + 200) / RC);
    for (int j = gz - 1; j <= gz + 1; j++) for (int i = gx - 1; i <= gx + 1; i++) {
      if (i < 0 || j < 0 || i >= rgW || j >= rgH) continue;
      for (auto &q : rgrid[size_t(j) * rgW + i]) if (hypotf(x - q.x, z - q.y) < q.z + margin) return false;
    }
    return true;
  };
  // ---- the other places no tree may stand: driveways and forecourt kerbs, the railway, open water, buildings, reserved plots ----
  enum { ON_ROAD, ON_DRIVE, ON_RAIL, ON_WATER, ON_BUILT, ON_RESERVED, N_REJ };
  enum Ground { KERB, OPEN, PLOT, GIVEN };   // KERB: a pavement beside a road; OPEN: free ground only; PLOT: a bank or hillside the generator set aside; GIVEN: a spot inside a plot the generator laid out itself (shrine, park, temple)
  size_t rej[N_REJ] = {0}, asked = 0;
  auto occAt = [&](float x, float z) { int gx = int(floorf(x)) - S.occX0, gz = int(floorf(z)) - S.occZ0; return gx >= 0 && gz >= 0 && gx < S.occW && gz < S.occH ? int(S.occ[size_t(gz) * S.occW + gx]) : 255; };
  auto freeAt = [&](float x, float z) { return occAt(x, z) == 0 && occAt(x, z + 2) == 0 && occAt(x, z - 2) == 0 && occAt(x + 2, z) == 0 && occAt(x - 2, z) == 0; };
  auto okSpot = [&](float x, float z, float margin, Ground g) {
    asked++;
    if (!offRoad(x, z, margin)) { rej[ON_ROAD]++; return false; }
    for (auto &c : S.clearZones) if (hypotf(x - c.x, z - c.y) < c.z) { rej[ON_DRIVE]++; return false; }
    for (auto &l : S.lots) { float dx = x - l.ex, dz = z - l.ez, along = dx * l.tx + dz * l.tz, out = dx * l.nx + dz * l.nz; if (fabsf(along) < l.w / 2 + 1.5f && out > -1 && out < l.reach + 3) { rej[ON_DRIVE]++; return false; } }   // the way into a car park
    if (fabsf(x - RAIL_X) < 9.5f && S.hillAt(x, z) < 0.5f) { rej[ON_RAIL]++; return false; }
    if (fabsf(x - CANAL_X) < CANAL_W / 2 + 0.7f || fabsf(x - RIVER_X) < RIVER_W / 2 + 0.7f) { rej[ON_WATER]++; return false; }
    int o = g == GIVEN ? 0 : occAt(x, z);
    if (o == 4 || o == 255) { rej[ON_BUILT]++; return false; }
    if (g == OPEN && !freeAt(x, z)) { rej[ON_RESERVED]++; return false; }
    if (g == PLOT && o == 1) { rej[ON_ROAD]++; return false; }
    return true;
  };

  // ---- the planting list: each tree gets a model instance now and its far picture card further down ----
  std::vector<Tree> trees;
  std::vector<simd_float4> petals;   // fallen-petal patches: x, y, z, radius
  size_t made[T_END] = {0};
  auto addTree = [&](int kind, float x, float z, float h, float lx = 0, float lz = 0, float y = NAN) {
    const TreeSpecies &sp = TREES[kind - T_FIRST];
    Tree t{x, std::isnan(y) ? S.height(x, z) - 0.06f : y, z, h, kind, RV.range(0, 6.283f), {1, 1, 1}, {lx, lz}};
    float g = RV.range(0.68f, 0.92f), w = RV.f();
    if (isSakura(kind)) { g = RV.range(0.66f, 0.8f); t.tint[0] = g; t.tint[1] = g * (0.76f + 0.10f * w); t.tint[2] = g * (0.64f + 0.12f * w); }   // from a deeper pink to nearly white, never bright
    else if (kind == T_GINKGO) { t.tint[0] = 0.56f * g; t.tint[1] = 0.47f * g; t.tint[2] = 0.22f * g; }             // old gold, not signal yellow
    else if (kind == T_MAPLE_RED) { t.tint[0] = 0.42f * g; t.tint[1] = (0.28f + 0.09f * w) * g; t.tint[2] = 0.27f * g; }
    else if (kind == T_MAPLE_ORANGE) { t.tint[0] = 0.54f * g; t.tint[1] = (0.40f + 0.08f * w) * g; t.tint[2] = 0.28f * g; }   // rust and amber
    else if (kind == T_PINE_SHAPED) { t.tint[0] = 0.30f * g; t.tint[1] = 0.50f * g; t.tint[2] = 0.42f * g; }       // the dark blue-green of a black pine
    else { t.tint[0] = g * (0.88f + 0.14f * w); t.tint[1] = g; t.tint[2] = g * (0.82f + 0.16f * RV.f()); }
    trees.push_back(t);
    S.plantInst.push_back({t.x, t.y, t.z, h / sp.height, t.yaw, -kind, {t.tint[0], t.tint[1], t.tint[2]}, {lx, lz}});
    made[kind]++;
    if (kind < T_SHRUB_A) S.trees++;
    return true;
  };
  // a cherry: one of the shapes (never the neighbour's), sized to suit it, with a few petals fallen beneath
  int lastSak = -1;
  auto cherry = [&](float x, float z, float y, float size, float lx, float lz, bool hero) {
    int k;
    do { float r = R.f(); k = hero && r < 0.10f ? T_SAKURA_GRAND : r < 0.48f ? T_SAKURA_YOSHINO : r < 0.72f ? T_SAKURA_KAWAZU : r < 0.94f ? T_SAKURA_TALL : T_SAKURA_YOUNG; } while (k == lastSak);
    lastSak = k;
    float h = (k == T_SAKURA_GRAND ? R.range(9.5f, 11.5f) : k == T_SAKURA_TALL ? R.range(8.2f, 10.2f) : k == T_SAKURA_KAWAZU ? R.range(5.6f, 7.4f) : k == T_SAKURA_YOUNG ? R.range(4.6f, 5.8f) : R.range(6.6f, 8.6f)) * size;
    addTree(k, x, z, h, lx, lz, y);
    return h;
  };
  auto patch = [&](float x, float y, float z, float r) { petals.push_back(simd_make_float4(x, y, z, r)); };
  auto bambooZone = [&](float x, float z) { return vnoise(x * 0.017f + 3.1f, z * 0.017f + 7.7f) > 0.71f; };
  auto forestTree = [&](float x, float z, bool edge) {   // the hill forest: firs with tall conifers, birch and broadleaves among them, maples at its edges, bamboo in groves
    float r = R.f(), hl = S.hillAt(x, z);
    if (bambooZone(x, z) && !offRoad(x, z, 15)) { addTree(T_BAMBOO, x, z, R.range(8.5f, 13)); return; }   // (groves keep to the roadside)
    if (r > 0.955f) { float la = R.range(0, 6.283f), pl = R.range(0.06f, 0.2f); addTree(T_PINE_SHAPED, x, z, R.range(7, 11), cosf(la) * pl, sinf(la) * pl); return; }   // a red pine among them, leaning
    if (edge && r < 0.30f) { addTree(R.chance(0.6f) ? T_MAPLE_RED : T_MAPLE_ORANGE, x, z, R.range(5, 8)); return; }
    if (r < 0.40f) { S.plantSpots.push_back(simd_make_float4(x, z, 0.f, edge ? R.range(9, 14) : R.range(10, 18))); S.trees++; return; }   // (the firs, as before)
    if (r < 0.57f) addTree(T_CONIFER, x, z, R.range(14, 21));
    else if (r < 0.73f) addTree(T_BIRCH, x, z, R.range(10, 16), R.range(-0.04f, 0.04f), R.range(-0.04f, 0.04f));
    else if (r < 0.80f && hl < 25) addTree(R.chance(0.5f) ? T_MAPLE_RED : T_MAPLE_ORANGE, x, z, R.range(5.5f, 8.5f));
    else { const int B[] = {T_ZELKOVA, T_CAMPHOR, T_GENERIC, T_CAMPHOR}; addTree(R.pick(B), x, z, R.range(9, 14)); }
  };
  { std::vector<simd_float4> gen; gen.swap(S.plantSpots);   // (the forest ranks the town generator set along the hill roads)
    for (auto &t : gen) if (okSpot(t.x, t.y, 2.2f, PLOT)) forestTree(t.x, t.y, t.w < 14.5f); }

  // ---- kerbside trees: one kind to a street, so each street has its own look ----
  std::vector<char> hillE(S.edges.size(), 0), coastE(S.edges.size(), 0);
  for (int ei : S.hillEdges) if (ei >= 0 && ei < int(S.edges.size())) hillE[size_t(ei)] = 1;
  for (int ei : S.coastEdges) if (ei >= 0 && ei < int(S.edges.size())) coastE[size_t(ei)] = 1;
  enum Row { ROW_GINKGO, ROW_ZELKOVA, ROW_CAMPHOR, ROW_GENERIC, ROW_MAHOGANY, ROW_MAHOGANY2, ROW_CHERRY, ROW_MAPLE, ROW_PINE, ROW_PALM, ROW_NONE };
  size_t rowLen[ROW_NONE + 1] = {0};
  for (size_t ei = 0; ei < S.edges.size(); ei++) {
    const NetEdge &e = S.edges[ei];
    if (e.cls == 2 || e.pts.size() < 24) continue;
    const RoadSample &m = e.pts[e.pts.size() / 2];
    bool horiz = fabsf(m.tx) > fabsf(m.tz), port = m.x < CANAL_X - 10 && m.z < -360, west = m.x < CANAL_X - 10 && !port;
    float dStation = hypotf(m.x - RAIL_X, m.z + 335);
    // the street this stretch belongs to: the lattice line it runs along (blocks are 60 m and more apart)
    uint32_t key = uint32_t(int(floorf((horiz ? m.z : m.x) / 48.f)) * 7919 + (horiz ? 131 : 977)) * 2654435761u;
    key ^= key >> 15;
    Row row;
    if (hillE[ei]) row = ROW_NONE;                                   // (the mountain road is planted from the forest side, below)
    else if (port || coastE[ei]) row = ROW_PALM;                     // palms belong to the port and the sea front
    else if (dStation < 165) row = ROW_PINE;                          // shaped pines round the station forecourt
    else if (e.cls == 0) row = ROW_GINKGO;                           // the wide avenues: formal rows of ginkgo
    else if (dStation < 330 && !horiz) row = ROW_CHERRY;             // the approach to the station
    else { const Row STREET[] = {ROW_ZELKOVA, ROW_CAMPHOR, ROW_CHERRY, ROW_GENERIC, ROW_MAHOGANY, ROW_ZELKOVA, ROW_MAHOGANY2, ROW_CAMPHOR, ROW_MAPLE, ROW_GENERIC, ROW_CHERRY};
           const Row HOMES[] = {ROW_CHERRY, ROW_MAHOGANY2, ROW_MAPLE, ROW_GENERIC, ROW_CHERRY, ROW_CAMPHOR, ROW_MAHOGANY2};
           row = west ? HOMES[key % 7] : STREET[key % 11]; }
    if (row == ROW_NONE) continue;
    rowLen[row] += e.pts.size();
    const bool formal = row == ROW_GINKGO;
    const size_t step = formal ? 14 : row == ROW_CHERRY ? 13 : 16;
    for (float side : {1.f, -1.f}) for (size_t i = 8 + (side < 0 && !formal ? step / 2 : 0); i + 8 < e.pts.size(); i += step) {
      if (!R.chance(formal ? 0.94f : row == ROW_PALM ? 0.5f : 0.72f)) continue;
      // keep clear of the lamp posts and utility poles, and plant at the kerb so the pavement stays walkable
      // a tree that would stand on a lamp post or utility pole moves a few metres along instead
      size_t j = i; bool ok = false;
      for (int t = 0; t < 4 && !ok; t++) { int dl = ((int(j) - 12) % 28 + 28) % 28, dp = ((int(j) - 6) % 26 + 26) % 26; ok = !(dl < 4 || dl > 24 || dp < 4 || dp > 22); if (!ok) j += 4; }
      if (!ok || j + 6 >= e.pts.size()) continue;
      const RoadSample &s = e.pts[j];
      if (bridgeY(s.x) > 0.01f && S.hillAt(s.x, s.z) < 0.5f) continue;   // no trees on the canal bridges or the railway ramps
      float o = side * (e.w / 2 + 1.1f);
      V3 base = v3(s.x + s.tz * o, 0, s.z - s.tx * o);
      base.y = 0.16f + S.height(base.x, base.z);   // the kerb's own height: the canal and railway humps reach a little way along the side streets
      if (!okSpot(base.x, base.z, 0.55f, KERB)) continue;   // a side road, a junction mouth, a driveway or a forecourt is in the way
      S.posts.push_back(v3(base.x, base.z, 0.3f));
      box(S, base + v3(0, 0.1f, 0), 0.9f, 0.2f, 0.9f, atan2f(s.tx, s.tz), planter);
      float y = base.y + 0.12f, lean = R.range(0, 0.05f), la = R.range(0, 6.283f), lx = cosf(la) * lean, lz = sinf(la) * lean;
      switch (row) {
        case ROW_GINKGO: addTree(T_GINKGO, base.x, base.z, R.range(10.2f, 11.6f), 0, 0, y);
          if (R.chance(0.45f) && j + 7 < e.pts.size()) { const RoadSample &q = e.pts[j + 7]; float hx = q.x + q.tz * o, hz = q.z - q.tx * o;   // a clipped shrub in the strip between two trees
            if (okSpot(hx, hz, 0.55f, KERB)) addTree(R.chance(0.5f) ? T_SHRUB_C : T_SHRUB_E, hx, hz, R.range(0.9f, 1.3f), 0, 0, 0.14f + S.height(hx, hz)); }
          break;
        case ROW_ZELKOVA: addTree(T_ZELKOVA, base.x, base.z, R.range(9.5f, 12.5f), lx, lz, y); break;
        case ROW_CAMPHOR: addTree(T_CAMPHOR, base.x, base.z, R.range(8.5f, 11), lx, lz, y); break;
        case ROW_GENERIC: addTree(T_GENERIC, base.x, base.z, R.range(7.5f, 10), lx, lz, y); break;
        case ROW_MAHOGANY: addTree(T_MAHOGANY, base.x, base.z, R.range(8, 10.5f), lx, lz, y); break;
        case ROW_MAHOGANY2: addTree(T_MAHOGANY2, base.x, base.z, R.range(6.5f, 8.5f), lx, lz, y); break;
        case ROW_MAPLE: addTree(R.chance(0.65f) ? T_MAPLE_RED : T_MAPLE_ORANGE, base.x, base.z, R.range(5.2f, 7.2f), lx, lz, y); break;
        case ROW_PINE: { float pl = R.range(0.06f, 0.2f); bool hero = R.chance(0.3f);   // every pine leans its own way
          addTree(hero ? (R.chance(0.5f) ? T_PINE_B : T_PINE_C) : T_PINE_SHAPED, base.x, base.z, hero ? R.range(6.5f, 8.5f) : R.range(5.5f, 7.5f), cosf(la) * pl, sinf(la) * pl, y); break; }
        case ROW_PALM: { const int P[] = {T_PALM1, T_PALM2, T_PALM3, T_PALM_TALL, T_PALM_TALL, T_PALM_BEND, T_PALM_QUEEN, T_PALM_DUAL}; int k = R.pick(P);
          addTree(k, base.x, base.z, k == T_PALM_QUEEN ? R.range(5.5f, 7) : k == T_PALM_BEND ? R.range(6.5f, 8) : R.range(8, 12), lx, lz, y); break; }
        default: {   // cherries: the shapes mixed, some leaning out over the road; petals on the pavement and in the gutter
          float cl = R.range(0.02f, 0.12f);
          cherry(base.x, base.z, y, 0.92f, -side * s.tz * cl + lx, side * s.tx * cl + lz, false);
          patch(base.x + side * s.tz * 0.5f, base.y + 0.02f, base.z - side * s.tx * 0.5f, R.range(0.7f, 1.0f));
          float go = side * (e.w / 2 - R.range(0.5f, 0.9f)), ga = R.range(-2.5f, 2.5f), px = s.x + s.tz * go + s.tx * ga, pz = s.z - s.tx * go + s.tz * ga;
          if (R.chance(0.7f)) patch(px, S.height(px, pz) + 0.055f, pz, R.range(0.6f, 0.95f));
        }
      }
    }
  }
  // the mountain road: nothing at the kerb, but maples, the odd wild cherry and bamboo close behind it
  for (size_t ei = 0; ei < S.edges.size(); ei++) if (hillE[ei]) {
    const NetEdge &e = S.edges[ei];
    for (size_t i = 6; i + 6 < e.pts.size(); i += 7) for (float side : {1.f, -1.f}) {
      const RoadSample &s = e.pts[i];
      float d = side * (e.w / 2 + e.walk + R.range(2.6f, 4.6f)), a = R.range(-2, 2), x = s.x + s.tz * d + s.tx * a, z = s.z - s.tx * d + s.tz * a;
      bool grove = bambooZone(x, z);
      if (!R.chance(grove ? 0.85f : 0.3f) || S.hillAt(x, z) < 0.6f || !okSpot(x, z, 2.2f, PLOT)) continue;
      if (grove) { addTree(R.chance(0.75f) ? T_BAMBOO : T_BAMBOO_CANE, x, z, R.range(6.5f, 11)); }
      else if (R.chance(0.18f)) cherry(x, z, NAN, 0.9f, -side * s.tz * 0.1f, side * s.tx * 0.1f, false);
      else addTree(R.chance(0.55f) ? T_MAPLE_RED : T_MAPLE_ORANGE, x, z, R.range(4.5f, 7.5f), -side * s.tz * 0.06f, side * s.tx * 0.06f);
    }
  }

  // ---- the trees the town generator asked for: the mountainside, the shrine, the park under the tower ----
  for (auto &t : S.treeSpots) {
    bool hill = S.hillAt(t.x, t.y) >= 1.0f, tower = S.tower.y >= 0 && hypotf(t.x - S.tower.x, t.y - S.tower.z) < 70;
    if (!okSpot(t.x, t.y, hill ? 2.2f : 1.6f, hill ? PLOT : GIVEN)) continue;
    if (hill) { forestTree(t.x, t.y, false); continue; }
    float y = 0.0f + S.hillAt(t.x, t.y);
    if (tower) {   // the park: cherries round the edge, a maple between them
      if (t.z < 0.5f) { cherry(t.x, t.y, y, 1.05f, R.range(-0.06f, 0.06f), R.range(-0.06f, 0.06f), true); patch(t.x + R.range(-0.6f, 0.6f), y + 0.05f, t.y + R.range(-0.6f, 0.6f), R.range(1.2f, 1.8f)); patch(t.x + R.range(-1.6f, 1.6f), y + 0.055f, t.y + R.range(-1.6f, 1.6f), R.range(0.8f, 1.2f)); }
      else addTree(R.chance(0.5f) ? T_MAPLE_RED : T_ZELKOVA, t.x, t.y, R.chance(0.5f) ? R.range(6, 7.5f) : R.range(6.5f, 8), 0, 0, y);
    } else {       // the shrine: old pines leaning every way, a maple and a cherry by the path
      float la = R.range(0, 6.283f), pl = R.range(0.08f, 0.24f);
      if (t.z < 0.5f) addTree(R.chance(0.5f) ? T_PINE : T_PINE_B, t.x, t.y, R.range(8, 10.5f), cosf(la) * pl, sinf(la) * pl, y);
      else { float r = R.f();
        if (r < 0.5f) addTree(T_PINE_SHAPED, t.x, t.y, R.range(6, 8.5f), cosf(la) * pl, sinf(la) * pl, y);
        else if (r < 0.8f) addTree(T_MAPLE_RED, t.x, t.y, R.range(5, 6.5f), 0, 0, y);
        else { cherry(t.x, t.y, y, 0.9f, 0, 0, false); patch(t.x, y + 0.05f, t.y, 1.3f); } }
    }
  }
  {   // the shrine's grove: more pines beside the ones the generator placed, and a stand of them at the summit lookout
    std::vector<simd_float3> sh;
    for (auto &t : S.treeSpots) if (S.hillAt(t.x, t.y) < 1.0f && !(S.tower.y >= 0 && hypotf(t.x - S.tower.x, t.y - S.tower.z) < 70)) sh.push_back(t);
    for (int pass = 0; pass < 2; pass++) for (int k = 0; k < (pass ? 26 : 10); k++) {
      if (pass == 0 ? sh.empty() : S.summit.y < 0) break;
      float a = R.range(0, 6.283f), r = pass ? R.range(14, 42) : R.range(1.8f, 3.2f), la = R.range(0, 6.283f), pl = R.range(0.07f, 0.24f);
      simd_float3 c = pass ? simd_make_float3(S.summit.x, S.summit.z, 0) : sh[size_t(k) % sh.size()];
      float x = c.x + cosf(a) * r, z = c.y + sinf(a) * r;
      if (!okSpot(x, z, pass ? 5.0f : 2.0f, pass ? PLOT : GIVEN)) continue;
      addTree(k % 6 == 0 ? T_PINE_B : k % 6 == 3 ? T_PINE_C : T_PINE_SHAPED, x, z, R.range(5.5f, 9), cosf(la) * pl, sinf(la) * pl, pass ? NAN : S.hillAt(x, z));
    }
  }
  if (S.pagoda.y >= 0) for (int k = 0; k < 14; k++) {   // the temple of the old town: pines and maples round the pagoda
    float a = k * 0.449f + R.range(-0.1f, 0.1f), r = R.range(8.5f, 13.5f), x = S.pagoda.x + cosf(a) * r, z = S.pagoda.z + sinf(a) * r, la = R.range(0, 6.283f), pl = R.range(0.08f, 0.22f);
    if (!okSpot(x, z, 2.0f, GIVEN)) continue;
    if (k % 3 == 2) addTree(R.chance(0.6f) ? T_MAPLE_RED : T_MAPLE_ORANGE, x, z, R.range(4.5f, 6.5f));
    else addTree(k % 3 ? T_PINE_SHAPED : T_PINE_C, x, z, R.range(5.5f, 8), cosf(la) * pl, sinf(la) * pl);
  }
  // ---- cherry rows leaning over the water: both banks of the canal, both banks of the river ----
  auto bridged = [&](float z) { for (auto &c : S.canalCross) if (fabsf(z - c.x) < c.y + 2) return true; return false; };
  for (int water = 0; water < 2; water++) for (float sgn : {-1.f, 1.f}) for (float z = -650.f + (sgn > 0 ? 5 : 0); z < 250.f; z += R.range(7.5f, 10.5f)) {
    float wx = water ? RIVER_X : CANAL_X, ww = water ? RIVER_W : CANAL_W;
    if (water == 0 && bridged(z)) continue;
    V3 base = v3(wx + sgn * (ww / 2 + 2.3f), 0.03f, z);
    if (!okSpot(base.x, base.z, water ? 3.0f : 1.0f, PLOT) || S.hillAt(base.x, base.z) > 0.3f) continue;
    if (water && R.chance(0.2f)) continue;
    float h = cherry(base.x, base.z, base.y - 0.04f, water ? 1.08f : 1.f, -sgn * R.range(0.09f, 0.22f), R.range(-0.07f, 0.07f), true);
    patch(base.x + R.range(-0.4f, 0.4f), 0.05f, z + R.range(-0.8f, 0.8f), R.range(0.75f, 1.05f));
    if (h > 7) patch(base.x + R.range(-0.3f, 0.3f), 0.055f, z + R.range(-3, 3), R.range(0.6f, 0.95f));
    S.posts.push_back(v3(base.x, base.z, 0.28f));
  }
  S.staticRT.count = uint32_t(S.idx.size()) - S.staticRT.first;

  // ---------- more to plant: copses on the farm flats, gardens on the west side, shrubs at the feet of buildings, palms at the port ----------
  {
    RNG RP(60606);
    auto pick = [&](std::initializer_list<int> v) { return *(v.begin() + RP.irange(0, int(v.size()) - 1)); };
    for (int k = 0; k < 8200; k++) {
      float x = RP.range(S.x0 + 30, S.x1 - 30), z = RP.range(-640, 236);
      if (!freeAt(x, z)) continue;
      bool farm = x > RIVER_X + 50, west = x < CANAL_X - 30 && z > -350, port = x < CANAL_X - 10 && z <= -350;
      if (port) {   // the port is concrete: only palms and banana plants, here and there by the sheds
        if (!RP.chance(0.5f) || !okSpot(x, z, 3.0f, OPEN)) continue;
        if (RP.chance(0.3f)) { for (int c = 0; c < 3; c++) { float px = x + RP.range(-2.2f, 2.2f), pz = z + RP.range(-2.2f, 2.2f); if (okSpot(px, pz, 2.5f, OPEN)) addTree(RP.chance(0.6f) ? T_BANANA : T_BANANA2, px, pz, RP.range(2.6f, 4.6f)); } }
        else { int p = pick({T_PALM1, T_PALM2, T_PALM3, T_PALM_TALL, T_PALM_TRIO, T_PALM_DUAL, T_PALM_BEND, T_PALM_BEACH, T_PALM_QUEEN});
               addTree(p, x, z, p == T_PALM_BEACH ? RP.range(3, 4.5f) : p == T_PALM_QUEEN ? RP.range(5, 6.5f) : RP.range(7, 11.5f), RP.range(-0.05f, 0.05f), RP.range(-0.05f, 0.05f)); }
        continue;
      }
      if (!farm && !west && !RP.chance(0.6f)) continue;                 // sparser in the built-up bands
      if (farm) {   // copses of one kind, a bamboo clump behind a farmhouse, shrubs along the field edges
        float r = RP.f();
        int kind = r < 0.3f ? pick({T_ZELKOVA, T_CAMPHOR, T_GENERIC, T_MAHOGANY}) : r < 0.42f ? pick({T_MAPLE_RED, T_MAPLE_ORANGE, T_SAKURA_YOUNG, T_SAKURA_SAPLING}) : r < 0.5f ? T_BAMBOO : r < 0.62f ? -2 : r < 0.8f ? pick({T_SHRUB_A, T_SHRUB_B, T_SHRUB_D}) : -3;
        int n = kind == T_BAMBOO ? RP.irange(2, 4) : r < 0.42f ? RP.irange(1, 4) : 1;
        for (int c = 0; c < n; c++) {
          float px = x + (c ? RP.range(-8, 8) : 0.f), pz = z + (c ? RP.range(-8, 8) : 0.f);
          if (!okSpot(px, pz, 2.0f, OPEN)) continue;
          if (kind < 0) S.plantSpots.push_back(simd_make_float4(px, pz, float(-kind), kind == -2 ? RP.range(4.5f, 7.5f) : RP.range(1.6f, 3.2f)));
          else addTree(kind, px, pz, kind == T_BAMBOO ? RP.range(7, 11) : kind >= T_SHRUB_A ? RP.range(1.5f, 3.0f) : r < 0.3f ? RP.range(8, 13) : RP.range(4, 6.5f));
        }
        continue;
      }
      if (!okSpot(x, z, 2.0f, OPEN)) continue;
      float r = RP.f();
      if (west) {   // gardens: a maple or a young cherry, a shaped pine, bamboo behind the house, shrubs along the wall
        if (r < 0.17f) addTree(RP.chance(0.6f) ? T_MAPLE_RED : T_MAPLE_ORANGE, x, z, RP.range(3.6f, 5.8f));
        else if (r < 0.29f) addTree(RP.chance(0.5f) ? T_SAKURA_SAPLING : T_SAKURA_YOUNG, x, z, RP.range(3.8f, 5.4f));
        else if (r < 0.37f) { float la = RP.range(0, 6.283f), pl = RP.range(0.08f, 0.22f); addTree(T_PINE_SHAPED, x, z, RP.range(3.8f, 5.5f), cosf(la) * pl, sinf(la) * pl); }
        else if (r < 0.47f) { for (int c = 0; c < 4; c++) { float px = x + (c ? RP.range(-1.6f, 1.6f) : 0.f), pz = z + (c ? RP.range(-1.6f, 1.6f) : 0.f); if (okSpot(px, pz, 2.0f, OPEN)) addTree(c == 0 ? T_BAMBOO : T_BAMBOO_CANE, px, pz, c == 0 ? RP.range(6, 8.5f) : RP.range(4.5f, 7)); } }
        else if (r < 0.57f) S.plantSpots.push_back(simd_make_float4(x, z, 2.f, RP.range(4.5f, 7.5f)));
        else if (r < 0.72f) S.plantSpots.push_back(simd_make_float4(x, z, 3.f, RP.range(1.6f, 3.2f)));
        else addTree(pick({T_SHRUB_A, T_SHRUB_B, T_SHRUB_C, T_SHRUB_D, T_SHRUB_E, T_PACHIRA}), x, z, RP.range(1.2f, 2.6f));
      } else {      // the built-up bands: shrubs and small trees in the gaps at the feet of the buildings
        if (r < 0.10f) addTree(RP.chance(0.5f) ? T_MAPLE_RED : T_MAPLE_ORANGE, x, z, RP.range(3.6f, 5.5f));
        else if (r < 0.19f) addTree(T_SAKURA_SAPLING, x, z, RP.range(3.8f, 5.2f));
        else if (r < 0.26f) addTree(T_MAHOGANY2, x, z, RP.range(5, 7));
        else if (r < 0.40f) S.plantSpots.push_back(simd_make_float4(x, z, 2.f, RP.range(4.5f, 7.5f)));
        else if (r < 0.58f) S.plantSpots.push_back(simd_make_float4(x, z, 3.f, RP.range(1.6f, 3.2f)));
        else addTree(pick({T_SHRUB_A, T_SHRUB_B, T_SHRUB_C, T_SHRUB_D, T_SHRUB_E, T_PACHIRA, T_PACHIRA}), x, z, RP.range(1.1f, 2.4f));
      }
    }
    // the mountainside wants more trees than the generator gave it
    for (int k = 0; k < 2600; k++) {
      float x = RP.range(S.x0 + 20, S.x1 - 20), z = RP.range(250, S.z1 + 60);
      if (S.hillAt(x, z) < 1.5f || !okSpot(x, z, 6.5f, PLOT)) continue;
      forestTree(x, z, S.hillAt(x, z) < 7);
    }
  }
  for (auto &t : S.plantSpots) if (int(t.z) == 1 || int(t.z) == 2) S.trees++;   // (the firs were counted where they were made)
  size_t onRoad = 0;   // the proof: nothing that was planted stands on a carriageway
  for (auto &t : trees) if (!offRoad(t.x, t.z, 0.3f)) onRoad++;
  for (auto &t : S.plantSpots) if (!offRoad(t.x, t.y, 0.3f)) onRoad++;
  if (stats) {
    if (const char *w = getenv("NS_TREEAT")) { float wx = 0, wz = 0; sscanf(w, "%f,%f", &wx, &wz); const Tree *b = nullptr; for (auto &t : trees) if (t.kind < T_SHRUB_A && (!b || hypotf(t.x - wx, t.z - wz) < hypotf(b->x - wx, b->z - wz))) b = &t; if (b) fprintf(stderr, "nearest tree to %.0f %.0f: %s at %.1f %.1f %.1f, %.1f m tall\n", wx, wz, TREES[b->kind - T_FIRST].model, b->x, b->y, b->z, b->h); }
    fprintf(stderr, "planting: %zu spots asked, rejected %zu on a road or junction, %zu driveway/forecourt kerb/car-park entry, %zu railway, %zu water, %zu building, %zu reserved ground; %zu planted trees stand within 0.3 m of a carriageway\n",
            asked, rej[ON_ROAD], rej[ON_DRIVE], rej[ON_RAIL], rej[ON_WATER], rej[ON_BUILT], rej[ON_RESERVED], onRoad);
    size_t old[4] = {0}; for (auto &t : S.plantSpots) old[std::clamp(int(t.z), 0, 3)]++;
    fprintf(stderr, "planted: %zu library trees and shrubs, %zu petal patches; generic fir %zu, broadleaf %zu, small tree %zu, shrub %zu\n", trees.size(), petals.size(), old[0], old[1], old[2], old[3]);
    for (int k = T_FIRST; k < T_END; k++) fprintf(stderr, "  %-24s %zu\n", TREES[k - T_FIRST].model, made[k]);
    static const char *RN[] = {"ginkgo", "zelkova", "camphor", "generic", "mahogany", "mahogany2", "cherry", "maple", "pine", "palm"};
    for (int k = 0; k < ROW_NONE; k++) fprintf(stderr, "  street rows of %-10s %zu m\n", RN[k], rowLen[k]);
  }
  if (const char *mp = getenv("NS_TREEMAP")) {   // a plan of what was planted, 1 m per pixel (PPM), for checking by eye that nothing stands on a road
    const int X0 = int(S.x0) - 40, Z0 = -700, W = int(S.x1 - S.x0) + 80, H = int(S.z1) + 60 - Z0;
    std::vector<uint8_t> px(size_t(W) * H * 3);
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) { int o = occAt(X0 + x + 0.5f, Z0 + y + 0.5f); uint8_t *q = &px[(size_t(y) * W + x) * 3]; uint32_t c = o == 4 ? 0x55555c : o == 3 ? 0x2c3a30 : o == 1 ? 0x3c3c40 : 0x20241f; if (S.hillAt(X0 + x, Z0 + y) > 1) c = 0x1c3020; q[0] = c >> 16; q[1] = (c >> 8) & 255; q[2] = c & 255; }
    auto dot = [&](float wx, float wz, int r, uint32_t c) { for (int dy = -r; dy <= r; dy++) for (int dx = -r; dx <= r; dx++) { int x = int(wx) - X0 + dx, y = int(wz) - Z0 + dy; if (x >= 0 && y >= 0 && x < W && y < H) { uint8_t *q = &px[(size_t(y) * W + x) * 3]; q[0] = c >> 16; q[1] = (c >> 8) & 255; q[2] = c & 255; } } };
    for (auto &e : S.edges) for (auto &q : e.pts) for (float o = -e.w / 2; o <= e.w / 2; o += 0.7f) dot(q.x + q.tz * o, q.z - q.tx * o, 0, e.cls == 0 ? 0x8a6a40 : 0x77777c);
    for (auto &t : S.plantSpots) dot(t.x, t.y, int(t.z) == 3 ? 0 : 1, int(t.z) == 0 ? 0x207040 : 0x40a040);
    for (auto &t : trees) { int k = t.kind; dot(t.x, t.z, k >= T_SHRUB_A ? 0 : 1, isSakura(k) ? 0xff9ac0 : k == T_GINKGO ? 0xffd820 : k == T_MAPLE_RED || k == T_MAPLE_ORANGE ? 0xff4020 : k >= T_PALM1 && k <= T_BANANA2 ? 0x30e0e0 : k >= T_PINE && k <= T_PINE_SHAPED ? 0x4060ff : k == T_BAMBOO || k == T_BAMBOO_CANE ? 0xc0ff40 : k == T_BIRCH ? 0xffffff : k == T_CONIFER ? 0x208060 : k >= T_SHRUB_A ? 0x709050 : 0x60d060); }
    if (FILE *f = fopen(mp, "wb")) { fprintf(f, "P6\n%d %d\n255\n", W, H); fwrite(px.data(), 1, px.size(), f); fclose(f); }
  }
  S.staticRaster.first = uint32_t(S.idx.size());
  // ---------- every plant spot becomes a pair of crossed cards carrying the two baked views of a real tree model ----------
  {
    RNG RP(70707);
    const int NP = int(sizeof(PLANTS) / sizeof(PLANTS[0]));
    for (auto &t : S.plantSpots) {
      int pick[16], n = 0;
      for (int i = 0; i < NP && n < 16; i++) if (PLANTS[i].kind == int(t.z)) pick[n++] = i;
      if (!n) for (int i = 0; i < NP && n < 16; i++) pick[n++] = i;
      if (!n) break;
      const PlantSpecies &sp = PLANTS[pick[RP.irange(0, n - 1)]];
      int layer = int(&sp - PLANTS);
      float ch = t.w / sp.fill, cw = ch * 512.f / 768.f, yaw = RP.range(0, 6.283f), y0 = S.height(t.x, t.y) - 0.15f;
      float g = RP.range(0.42f, 0.6f);
      Surf leaf{Col{g * RP.range(0.9f, 1.1f), g, g * RP.range(0.85f, 1.05f)}, layer / 64.f, MAT_PLANT};
      for (int v = 0; v < 2; v++) {
        float a = yaw + v * 1.5708f, dx = cosf(a) * cw / 2, dz = sinf(a) * cw / 2, u0 = v * 0.5f, u1 = u0 + 0.5f;
        V3 n = simd_normalize(v3(0, 1, 0));
        uint32_t i0 = addVert(S, v3(t.x - dx, y0, t.y - dz), n, leaf, u0, 1), i1 = addVert(S, v3(t.x + dx, y0, t.y + dz), n, leaf, u1, 1);
        uint32_t i2 = addVert(S, v3(t.x + dx, y0 + ch, t.y + dz), n, leaf, u1, 0), i3 = addVert(S, v3(t.x - dx, y0 + ch, t.y - dz), n, leaf, u0, 0);
        S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
      }
    }
    // the library trees: the card shows the very model that stands there near the camera, so it is turned, tinted and leaned the same
    int base = 0; while (base < NP && PLANTS[base].kind != T_FIRST) base++;
    const float CARD = 0.52f;   // (what brings a card's picture to the brightness of its model: see tools/treecard.mm)
    for (auto &t : trees) {
      const TreeSpecies &sp = TREES[t.kind - T_FIRST];
      float ch = t.h / sp.fill, cw = ch * 512.f / 768.f;
      Surf leaf{Col{t.tint[0] * CARD, t.tint[1] * CARD, t.tint[2] * CARD}, (base + t.kind - T_FIRST) / 64.f, MAT_PLANT};
      V3 top = v3(t.lean[0] * ch, ch, t.lean[1] * ch), n = v3(0, 1, 0);
      for (int v = 0; v < 2; v++) {
        float a = -t.yaw + v * 1.5708f, u0 = v * 0.5f, u1 = u0 + 0.5f;
        V3 d = v3(cosf(a) * cw / 2, 0, sinf(a) * cw / 2), o = v3(t.x, t.y, t.z);
        uint32_t i0 = addVert(S, o - d, n, leaf, u0, 1), i1 = addVert(S, o + d, n, leaf, u1, 1), i2 = addVert(S, o + d + top, n, leaf, u1, 0), i3 = addVert(S, o - d + top, n, leaf, u0, 0);
        S.idx.insert(S.idx.end(), {i0, i1, i2, i0, i2, i3});
      }
    }
    // petals fallen under the cherries: thin scatters lying on the ground (the shader cuts each quad into a ragged patch of specks)
    const uint32_t PETAL[] = {0xf2d4dc, 0xeecbd6, 0xf6e2e6};
    for (auto &p : petals) {
      Col c = hex(RP.pick(PETAL)); float a = RP.range(0, 6.283f), r = p.w * 1.5f, k = float(RP.irange(0, 40));
      Surf s{Col{c.r * 0.5f, c.g * 0.5f, c.b * 0.5f}, 1.f, MAT_FOLIAGE};
      V3 o = v3(p.x, p.y, p.z), ax = v3(cosf(a), 0, sinf(a)) * r, az = v3(-sinf(a), 0, cosf(a)) * r;
      quadUV(S, o - ax - az, o + ax - az, o + ax + az, o - ax + az, v3(0, 1, 0), s, {k, k, k + 3, k + 3, 1});   // (3 x 3 clusters to a patch)
    }
  }
  // ---------- raster-only: low wooded hills in three soft layers, and one great snow-capped cone far behind them ----------
  float mx = (S.x0 + S.x1) / 2, mz = (S.z0 + S.z1) / 2;
  auto fbm2 = [](float x, float y) { float a = 0.5f, f = 1, sum = 0; for (int i = 0; i < 4; i++) { sum += vnoise(x * f, y * f) * a; a *= 0.5f; f *= 2.07f; } return sum; };
  struct Layer { float r0, r1, h, seed, haze; };
  // (the rings stand outside the map on every side: their radii are measured from its furthest corner)
  const float EXT = hypotf((S.x1 - S.x0) / 2, (S.z1 - S.z0) / 2) + 120;
  for (const Layer &L : {Layer{EXT, EXT + 220, 70, 3, 0.3f}, Layer{EXT + 220, EXT + 480, 115, 11, 0.55f}, Layer{EXT + 480, EXT + 800, 170, 23, 0.8f}}) {
    const int A = 240, RN = 10;
    uint32_t base = uint32_t(S.verts.size());
    std::vector<V3> P((A + 1) * (RN + 1));
    for (int j = 0; j <= RN; j++) for (int i = 0; i <= A; i++) {
      float r = L.r0 + (L.r1 - L.r0) * j / RN, a = float(i % A) / A * 2 * float(M_PI);
      float x = cosf(a) * r, z = sinf(a) * r, edge = sinf(float(j) / RN * float(M_PI));
      float h = (fbm2(x * 0.0022f + L.seed, z * 0.0022f - L.seed) * 1.7f - 0.25f) * L.h * powf(edge, 0.8f) - 14;
      { float open = std::clamp((sinf(a) + 0.42f) / 0.3f, 0.f, 1.f); h = h * open - (1 - open) * 60; }   // no hills to the north: that way lies the sea
      P[j * (A + 1) + i] = v3(x + mx, h, z + mz);
    }
    for (int j = 0; j <= RN; j++) for (int i = 0; i <= A; i++) {
      const V3 &p = P[j * (A + 1) + i];
      V3 px = P[j * (A + 1) + std::min(A, i + 1)] - P[j * (A + 1) + std::max(0, i - 1)], pz = P[std::min(RN, j + 1) * (A + 1) + i] - P[std::max(0, j - 1) * (A + 1) + i];
      V3 n = simd_normalize(simd_cross(px, pz));
      if (n.y < 0) n = -n;
      addVert(S, p, n, {{L.haze, 0, 0}, 1.f, MAT_MOUNTAIN});
    }
    for (int j = 0; j < RN; j++) for (int i = 0; i < A; i++) {
      uint32_t a = base + j * (A + 1) + i, b = a + A + 1;
      S.idx.insert(S.idx.end(), {a, b, a + 1, a + 1, b, b + 1});
    }
  }
  {
    // the mountain: a long concave sweep up to a blunt summit, snow from two thirds of the way up (green channel = snow)
    const float H = 560, R = 1150, ang = 1.25f, D = EXT + 1300;   // behind the mountain pass, to the south
    V3 c = v3(mx + cosf(ang) * D, -20, mz + sinf(ang) * D);
    const int A = 96, RN = 22;
    uint32_t base = uint32_t(S.verts.size());
    for (int j = 0; j <= RN; j++) for (int i = 0; i <= A; i++) {
      float t = float(j) / RN, a = float(i % A) / A * 2 * float(M_PI), r = R * (1 - t);
      float h = H * powf(t, 1.9f) * (t > 0.96f ? 0.985f : 1.f) + (vnoise(cosf(a) * 3 + 5, sinf(a) * 3 + t * 6) - 0.5f) * 14 * (1 - t);
      float snow = std::clamp((t - 0.7f + (vnoise(a * 7, 2) - 0.5f) * 0.12f) * 9.f, 0.f, 1.f);
      V3 p = c + v3(cosf(a) * r, h, sinf(a) * r), n = simd_normalize(v3(cosf(a) * 0.75f, 0.66f, sinf(a) * 0.75f));
      addVert(S, p, n, {{0.92f, snow, 0}, 1.f, MAT_MOUNTAIN});
    }
    for (int j = 0; j < RN; j++) for (int i = 0; i < A; i++) {
      uint32_t a = base + j * (A + 1) + i, b = a + A + 1;
      S.idx.insert(S.idx.end(), {a, b, a + 1, a + 1, b, b + 1, a, a + 1, b, a + 1, b + 1, b});
    }
  }
  S.staticRaster.count = uint32_t(S.idx.size()) - S.staticRaster.first;
}
