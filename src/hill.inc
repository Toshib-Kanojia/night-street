// The mountain and its roads (included by scene.cpp, in four parts chosen by HILL_PART).
//
// A real mountain road does not attack the slope: it traverses and doubles back. The passes here are laid out the way a road
// engineer would: a centre line of straights and circular arcs (hairpins of 13 to 19 m radius, sweepers of 30 to 120 m), a
// vertical alignment drawn on its own (5 to 8 % sustained, about 3 % through a hairpin, eased in and out at the foot and the
// summit), a cross-section that banks into the bends and widens on the inside of the tight ones. The ground is then graded to
// the road: level with it across the bench, then rising at a cut slope (behind a retaining wall where the cut is deep) or
// falling at a fill slope until it meets the natural mountainside. So the road never floats and the ground never steps.
//
//   part 0 (file scope)        the alignment tools and the shape of the mountain
//   part 1 (the road network)  the passes as roads of the town's network
//   part 2 (the ground)        profiles, the height field, the terrain mesh
//   part 3 (each hill road)    tarmac, lines, gutters, retaining walls, and the furniture of a pass
#if HILL_PART == 0
namespace hill {
inline float sq(float x) { return x * x; }
inline float sm(float a, float b, float x) { float t = std::clamp((x - a) / (b - a), 0.f, 1.f); return t * t * (3 - 2 * t); }
inline float hash2(int x, int y) { uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u; h = (h ^ (h >> 13)) * 1274126177u; return float((h ^ (h >> 16)) & 0xffffffu) / 16777216.f; }
inline float vnoise(float x, float y) {   // smooth value noise, -1 .. 1
  float fx = floorf(x), fy = floorf(y); int ix = int(fx), iy = int(fy); float tx = x - fx, ty = y - fy;
  tx = tx * tx * tx * (tx * (tx * 6 - 15) + 10); ty = ty * ty * ty * (ty * (ty * 6 - 15) + 10);
  float a = hash2(ix, iy), b = hash2(ix + 1, iy), c = hash2(ix, iy + 1), d = hash2(ix + 1, iy + 1), top = a + (b - a) * tx, bot = c + (d - c) * tx;
  return (top + (bot - top) * ty) * 2 - 1;
}

const float HW = 3.6f;        // half width of the tarmac on a straight (two 3 m lanes and their edge lines)
const float GUT = 0.6f;       // concrete gutter beside it
const float PM = 1.45f;       // the bench is level this far beyond the tarmac's edge (gutter, rail, a strip of verge)
const float H_SUMMIT = 88.f;  // height of the summit lookout above the town

// the natural mountain, before any road is cut into it
struct Mountain {
  float x0 = -1300, x1 = 1300;
  float at(float x, float z) const {
    float foot = 250 + 8 * vnoise(x / 210.f, 3.7f) + 4 * vnoise(x / 77.f, 9.1f);   // where the slope begins: a wavy line, 238 .. 262
    foot += (258 - foot) * std::max(expf(-sq((x - RAIL_X) / 60.f)), expf(-sq((x - CANAL_X) / 50.f)));   // (the tunnel mouth and the culvert stand at z = 262)
    const float crest = 880;
    float t = (z - foot) / (crest - foot);
    if (t <= 0) return 0;
    // the skyline: a long ridge with a high top south-east of the lookout and lower saddles either side
    float Hc = 134 + 30 * vnoise(x / 520.f + 2.3f, 0.5f) + 15 * vnoise(x / 190.f, 5.5f) + 46 * expf(-sq((x - 170) / 230.f)) + 22 * expf(-sq((x + 640) / 200.f));
    // gentle foothills, steepening above, rounded over the top
    float te = t; if (t > 0.8f) { float u = std::min((t - 0.8f) / 0.2f, 1.5f); te = 0.8f + 0.2f * (u - u * u / 3); }
    float P = powf(te, 1.45f);
    // spurs and gullies running down the fall line (the noise is stretched along z and its ridges wander)
    float wx = x + 55 * vnoise(z / 230.f, x / 900.f + 4.f);
    float sp = 0.62f * vnoise(wx / 150.f, z / 520.f + 11.f) + 0.38f * vnoise(wx / 63.f + 31.f, z / 260.f);
    float h = Hc * P * (1 + 0.27f * sp * sm(0.02f, 0.25f, t));
    h += 3.0f * vnoise(x / 43.f, z / 43.f) * sm(3, 28, h);
    h += 20 * expf(-(sq(x + 34) + sq(z - 646)) / (2 * 78.f * 78.f)) * sm(0.2f, 0.5f, t);     // the knoll the lookout stands on
    h += 9 * sm(252, 284, z) * (1 - sm(310, 400, z)) * expf(-sq((x - RAIL_X) / 34.f));        // a spur for the railway to tunnel into
    h += 3.5f * sm(256, 268, z) * (1 - sm(290, 350, z)) * expf(-sq((x - CANAL_X) / 22.f));    // and a bank over the canal's culvert
    h *= 1 - sm(905, 962, z);                                                                // the far side, never seen
    h *= sm(x0 - 10, x0 + 140, x) * (1 - sm(x1 - 140, x1 + 10, x)) * sm(34, 200, fabsf(x - RIVER_X));   // the ends of the range, and the river's valley through it
    return std::max(h, 0.f);
  }
};

// one metre of a hill road's centre line, as designed
struct HP { float x, z, tx, tz, s, k, h, g, bank, wl, wr; int flag; };   // k: curvature (1/m, positive turning left); h, g: height and gradient; bank: rise per metre toward the left; wl, wr: tarmac half widths; flag: 1 hairpin, 2 lay-by, 4 summit car park
struct Ctl { float x, z, r; int hair; };   // a corner of the centre line's polygon and the radius it is rounded with (hair: this corner and the next one make a hairpin, whose radius follows from their spacing)
struct Road { const char *name = ""; std::vector<HP> p; std::vector<int> cut, nodes, edges; int mode = 0; float h0 = 0, h1 = 0; };   // cut: sample index of each node on it; mode 0 climbs from h0 to h1, 1 follows the ground

// polygon with rounded corners -> a centre line sampled every metre, with spiral-like transitions (a little smoothing)
inline std::vector<HP> layout(const std::vector<Ctl> &c) {
  const size_t n = c.size();
  std::vector<float> T(n, 0), R(n, 0), th(n, 0);
  auto dir = [&](size_t i, float &ux, float &uz) { float dx = c[i + 1].x - c[i].x, dz = c[i + 1].z - c[i].z, l = hypotf(dx, dz); ux = dx / l; uz = dz / l; return l; };
  for (size_t i = 1; i + 1 < n; i++) { float ax, az, bx, bz; dir(i - 1, ax, az); dir(i, bx, bz); th[i] = atan2f(ax * bz - az * bx, ax * bx + az * bz); R[i] = c[i].r; T[i] = R[i] * tanf(fabsf(th[i]) / 2); }
  for (size_t i = 1; i + 2 < n; i++) if (c[i].hair) { float ux, uz, d = dir(i, ux, uz), a = tanf(fabsf(th[i]) / 2), b = tanf(fabsf(th[i + 1]) / 2); float r = d / (a + b); R[i] = R[i + 1] = r; T[i] = r * a; T[i + 1] = r * b; }
  auto inHair = [&](size_t i) { return c[i].hair || (i > 0 && c[i - 1].hair); };
  for (int pass = 0; pass < 3; pass++) for (size_t i = 0; i + 1 < n; i++) {   // corners that would overlap give way (a hairpin never does)
    float ux, uz, d = dir(i, ux, uz);
    if (c[i].hair || T[i] + T[i + 1] <= d * 0.999f) continue;
    bool fa = inHair(i), fb = inHair(i + 1);
    if (fa && !fb) T[i + 1] = std::max(0.f, d * 0.999f - T[i]); else if (fb && !fa) T[i] = std::max(0.f, d * 0.999f - T[i + 1]); else { float f = d * 0.999f / (T[i] + T[i + 1]); T[i] *= f; T[i + 1] *= f; }
    for (size_t k : {i, i + 1}) if (k > 0 && k + 1 < n && fabsf(th[k]) > 1e-4f) R[k] = T[k] / tanf(fabsf(th[k]) / 2);
  }
  std::vector<simd_float2> d;   // dense polyline
  d.push_back(simd_make_float2(c[0].x, c[0].z));
  for (size_t i = 1; i + 1 < n; i++) {
    float ax, az, bx, bz; dir(i - 1, ax, az); dir(i, bx, bz);
    if (T[i] < 0.05f) { d.push_back(simd_make_float2(c[i].x, c[i].z)); continue; }
    float sg = th[i] > 0 ? 1.f : -1.f, Ax = c[i].x - ax * T[i], Az = c[i].z - az * T[i], cx = Ax - az * sg * R[i], cz = Az + ax * sg * R[i];
    int m = std::max(2, int(fabsf(th[i]) * R[i] / 0.4f));
    for (int k = 0; k <= m; k++) { float a = th[i] * k / m, rx = Ax - cx, rz = Az - cz; d.push_back(simd_make_float2(cx + rx * cosf(a) - rz * sinf(a), cz + rx * sinf(a) + rz * cosf(a))); }
  }
  d.push_back(simd_make_float2(c[n - 1].x, c[n - 1].z));
  auto resample = [](const std::vector<simd_float2> &q) {
    std::vector<float> s(q.size(), 0); for (size_t i = 1; i < q.size(); i++) s[i] = s[i - 1] + simd_distance(q[i], q[i - 1]);
    int m = std::max(2, int(lroundf(s.back()))); std::vector<simd_float2> o(size_t(m) + 1); size_t j = 0;
    for (int i = 0; i <= m; i++) { float t = s.back() * i / m; while (j + 2 < q.size() && s[j + 1] < t) j++; float f = (t - s[j]) / std::max(1e-5f, s[j + 1] - s[j]); o[size_t(i)] = q[j] + (q[j + 1] - q[j]) * std::clamp(f, 0.f, 1.f); }
    return o;
  };
  std::vector<simd_float2> q = resample(d);
  for (int pass = 0; pass < 3; pass++) {   // curvature comes on and goes off over a few metres, as on a transition spiral
    std::vector<simd_float2> o = q; const int w = 3, m = int(q.size());
    for (int i = 1; i + 1 < m; i++) { int ww = std::min(w, std::min(i, m - 1 - i)); simd_float2 a = simd_make_float2(0, 0); for (int k = -ww; k <= ww; k++) a += q[size_t(i + k)]; o[size_t(i)] = a / float(2 * ww + 1); }
    q.swap(o);
  }
  q = resample(q);
  std::vector<HP> p(q.size());
  for (size_t i = 0; i < q.size(); i++) {
    simd_float2 a = q[i > 0 ? i - 1 : i], b = q[i + 1 < q.size() ? i + 1 : i], t = simd_normalize(b - a);
    p[i] = {q[i].x, q[i].y, t.x, t.y, i ? p[i - 1].s + simd_distance(q[i], q[i - 1]) : 0.f, 0, 0, 0, 0, HW, HW, 0};
  }
  // curvature, positive where the road turns toward its left (+o in scene.cpp's off(): the normal (tz, -tx))
  std::vector<float> k(p.size(), 0);
  for (size_t i = 2; i + 2 < p.size(); i++) { const HP &a = p[i - 2], &b = p[i + 2]; float dtx = b.tx - a.tx, dtz = b.tz - a.tz; k[i] = (dtx * p[i].tz - dtz * p[i].tx) / std::max(0.5f, b.s - a.s); }
  for (int pass = 0; pass < 2; pass++) { std::vector<float> o = k; for (size_t i = 3; i + 3 < k.size(); i++) { float a = 0; for (int j = -3; j <= 3; j++) a += k[size_t(int(i) + j)]; o[i] = a / 7; } k.swap(o); }
  for (size_t i = 0; i < p.size(); i++) p[i].k = k[i];
  return p;
}
inline void boxSmooth(std::vector<float> &v, int w, int passes) {
  for (int pass = 0; pass < passes; pass++) { std::vector<float> o = v; int m = int(v.size()); for (int i = 0; i < m; i++) { float a = 0; int c = 0; for (int j = std::max(0, i - w); j <= std::min(m - 1, i + w); j++) { a += v[size_t(j)]; c++; } o[size_t(i)] = a / c; } v.swap(o); }
}
// the cross-section: bank into the bends, widen the inside of the tight ones (both come on gradually), nothing near a junction
inline void crossSection(Road &R) {
  size_t n = R.p.size(); std::vector<float> bk(n), wi(n), keep(n, 1);
  for (size_t i = 0; i < n; i++) for (int c : R.cut) keep[i] = std::min(keep[i], sm(16, 44, fabsf(R.p[i].s - R.p[size_t(c)].s)));
  for (size_t i = 0; i < n; i++) { float k = R.p[i].k, a = fabsf(k); bk[i] = (k > 0 ? -1.f : 1.f) * std::min(0.055f, 1.7f * a) * keep[i]; wi[i] = (k > 0 ? 1.f : -1.f) * std::clamp(66 * a - 0.9f, 0.f, 3.3f) * keep[i]; if (a > 1 / 24.f) R.p[i].flag |= 1; }
  boxSmooth(bk, 7, 2); boxSmooth(wi, 6, 2);
  for (size_t i = 0; i < n; i++) { R.p[i].bank = bk[i]; R.p[i].wl = HW + std::max(0.f, wi[i]) + 0.18f * fabsf(wi[i]); R.p[i].wr = HW + std::max(0.f, -wi[i]) + 0.18f * fabsf(wi[i]); }
}
// a place to pull off the road: the tarmac widens on one side for `len` metres about the sample nearest (x, z)
inline void layby(Road &R, float x, float z, float side, float len, float extra, int flag = 2) {
  size_t b = 0; float bd = 1e18f; for (size_t i = 0; i < R.p.size(); i++) { float d = hypotf(R.p[i].x - x, R.p[i].z - z); if (d < bd) { bd = d; b = i; } }
  for (size_t i = 0; i < R.p.size(); i++) { float d = fabsf(R.p[i].s - R.p[b].s), f = 1 - sm(len / 2 - 9, len / 2, d); if (f <= 0) continue; (side > 0 ? R.p[i].wl : R.p[i].wr) += extra * f; if (f > 0.5f) R.p[i].flag |= flag; }
}
// the vertical alignment of a climb: gradient held steady on the legs, eased through every hairpin and past every junction,
// run in from level at the foot and out to level over the summit; then scaled so that the road gains exactly h1 - h0
inline void profileClimb(Road &R, float flatA, float rampA, float flatB, float rampB) {
  size_t n = R.p.size(); float L = R.p.back().s; std::vector<float> b(n);
  for (size_t i = 0; i < n; i++) {
    float s = R.p[i].s, f = sm(flatA, flatA + rampA, s) * sm(flatB, flatB + rampB, L - s);
    f *= 1 - 0.58f * sm(1 / 38.f, 1 / 22.f, fabsf(R.p[i].k));
    for (size_t c = 1; c + 1 < R.cut.size(); c++) f *= 1 - 0.4f * expf(-sq((s - R.p[size_t(R.cut[c])].s) / 16.f));
    b[i] = f;
  }
  boxSmooth(b, 12, 2);
  double sum = 0; for (size_t i = 1; i < n; i++) sum += 0.5 * (b[i] + b[i - 1]) * (R.p[i].s - R.p[i - 1].s);
  float sc = float((R.h1 - R.h0) / sum), h = R.h0;
  for (size_t i = 0; i < n; i++) { if (i) h += 0.5f * (b[i] + b[i - 1]) * sc * (R.p[i].s - R.p[i - 1].s); R.p[i].h = h; R.p[i].g = b[i] * sc; }
}
// a road that follows the lie of the land: the ground along it, smoothed into long vertical curves and held within gmax
inline void profileFollow(Road &R, const Mountain &M, float gmax) {
  size_t n = R.p.size(); std::vector<float> h(n);
  for (size_t i = 0; i < n; i++) h[i] = M.at(R.p[i].x, R.p[i].z);
  boxSmooth(h, 28, 2);
  for (size_t i = 0; i < n; i++) { float e = std::min(R.p[i].s, R.p.back().s - R.p[i].s); h[i] *= sm(18, 60, e); }   // level through the junctions at its ends
  for (int pass = 0; pass < 2; pass++) {
    for (size_t i = 1; i < n; i++) h[i] = std::clamp(h[i], h[i - 1] - gmax * (R.p[i].s - R.p[i - 1].s), h[i - 1] + gmax * (R.p[i].s - R.p[i - 1].s));
    for (size_t i = n - 1; i-- > 0;) h[i] = std::clamp(h[i], h[i + 1] - gmax * (R.p[i + 1].s - R.p[i].s), h[i + 1] + gmax * (R.p[i + 1].s - R.p[i].s));
    boxSmooth(h, 12, 2);
  }
  for (size_t i = 0; i < n; i++) { R.p[i].h = h[i]; R.p[i].g = (h[std::min(n - 1, i + 1)] - h[i > 0 ? i - 1 : 0]) / std::max(0.5f, R.p[std::min(n - 1, i + 1)].s - R.p[i > 0 ? i - 1 : 0].s); }
}
struct Design {
  std::vector<Road> roads; Mountain M;
  std::vector<uint8_t> zone;    // per height sample: 1 on a road's bench, 2 under its tarmac, 4 a cut face, 8 a fill slope
  std::vector<float> dist;      // per height sample: metres to the nearest bench (capped)
  int summitNode = -1;
};
inline float cutRise(float d) { return d < 1.45f ? 2.2f * d : 3.19f + 0.8f * (d - 1.45f); }   // how fast the ground may rise beside the bench: a wall's height at once, then a 1 : 1.25 cut slope
inline float fillDrop(float d) { return 0.62f * d; }                                           // and fall: an embankment at 1 : 1.6
}  // namespace hill

#elif HILL_PART == 1
// ---------- the road network: two passes to the summit, a link down to the river road, the ridge road in the west ----------
{
  using namespace hill;
  auto at = [&](int n) { return Ctl{nodes[size_t(n)].x, nodes[size_t(n)].z, 0, 0}; };
  auto nearest = [](const Road &R, float x, float z) { size_t b = 0; float bd = 1e18f; for (size_t i = 0; i < R.p.size(); i++) { float d = hypotf(R.p[i].x - x, R.p[i].z - z); if (d < bd) { bd = d; b = i; } } return int(b); };
  int summit = node(-34, 640);
  HD.summitNode = summit;
  HD.roads.resize(4);
  // West Pass: an S through the foothills, two pairs of hairpins with a long traverse between, the ridge run to the lookout
  Road &Wp = HD.roads[0]; Wp.name = "West Pass"; Wp.h1 = H_SUMMIT;
  Wp.p = layout({at(f1), {-425, 266, 90, 0}, {-456, 322, 55, 0}, {-402, 368, 42, 0}, {-316, 378, 110, 0},
                 {-222, 398, 0, 1}, {-225, 425, 0, 0}, {-300, 438, 80, 0},
                 {-372, 452, 0, 1}, {-375, 483, 0, 0}, {-292, 497, 70, 0}, {-216, 520, 70, 0},
                 {-150, 528, 0, 1}, {-153, 554, 0, 0}, {-262, 571, 100, 0}, {-340, 590, 90, 0},
                 {-404, 598, 0, 1}, {-407, 628, 0, 0}, {-330, 650, 80, 0}, {-250, 646, 80, 0}, {-170, 664, 60, 0}, {-112, 634, 50, 0}, at(summit)});
  int wMid = node(0, 0); { int i = nearest(Wp, -256, 508); nodes[size_t(wMid)].x = Wp.p[size_t(i)].x; nodes[size_t(wMid)].z = Wp.p[size_t(i)].z; Wp.cut = {0, i, int(Wp.p.size()) - 1}; Wp.nodes = {f1, wMid, summit}; }
  // East Pass: past the turning for the river, three hairpins, and a long carousel round the back of the summit knoll
  Road &Ep = HD.roads[1]; Ep.name = "East Pass"; Ep.h1 = H_SUMMIT;
  Ep.p = layout({at(f5), {310, 264, 90, 0}, {283, 320, 60, 0}, {338, 366, 45, 0},
                 {462, 404, 0, 1}, {459, 430, 0, 0}, {360, 440, 90, 0}, {255, 466, 80, 0},
                 {168, 476, 0, 1}, {171, 505, 0, 0}, {262, 518, 80, 0},
                 {334, 530, 0, 1}, {331, 556, 0, 0}, {225, 582, 100, 0}, {112, 596, 90, 0}, {40, 624, 60, 0}, {30, 690, 44, 0}, {-34, 706, 40, 0}, at(summit)});
  int eJ = node(0, 0), eMid = node(0, 0);
  { int i = nearest(Ep, 405, 387), m = nearest(Ep, 252, 516); nodes[size_t(eJ)].x = Ep.p[size_t(i)].x; nodes[size_t(eJ)].z = Ep.p[size_t(i)].z; nodes[size_t(eMid)].x = Ep.p[size_t(m)].x; nodes[size_t(eMid)].z = Ep.p[size_t(m)].z;
    Ep.cut = {0, i, m, int(Ep.p.size()) - 1}; Ep.nodes = {f5, eJ, eMid, summit}; }
  // the link from the East Pass down to the river road
  Road &Lk = HD.roads[2]; Lk.name = "River link";
  Lk.p = layout({at(eJ), {432, 340, 35, 0}, {500, 322, 45, 0}, {545, 285, 45, 0}, at(f6)});
  Lk.cut = {0, int(Lk.p.size()) - 1}; Lk.nodes = {eJ, f6};
  // the ridge road in the west: long sweepers over the foothills behind the homes
  Road &Rg = HD.roads[3]; Rg.name = "West ridge road"; Rg.mode = 1;
  Rg.p = layout({at(f0), {-688, 290, 45, 0}, {-790, 338, 90, 0}, {-880, 352, 100, 0}, {-1000, 316, 90, 0}, {-1090, 350, 50, 0}, {nodes[size_t(westCorner)].x + 6, 268, 70, 0}, at(westCorner)});
  Rg.cut = {0, int(Rg.p.size()) - 1}; Rg.nodes = {f0, westCorner};
  for (size_t r = 0; r < HD.roads.size(); r++) {
    Road &R = HD.roads[r];
    for (size_t k = 0; k + 1 < R.nodes.size(); k++) { int ei = addEdge(R.nodes[k], R.nodes[k + 1], C_ALLEY, 0); edges[size_t(ei)].hr = int(r); edges[size_t(ei)].hseg = int(k); hillE.push_back(ei); R.edges.push_back(ei); }
    crossSection(R);
  }
  // places to stop: two lay-bys on each pass, on the valley side, and the car park below the lookout
  layby(Wp, -300, 438, 1, 40, 3.2f); layby(Wp, -262, 571, 1, 44, 3.2f);
  layby(Ep, 255, 466, -1, 44, 3.2f); layby(Ep, 112, 596, -1, 40, 3.2f);
  layby(Wp, -72, 637, 1, 58, 6.4f, 4);
  hillN = {wMid, eJ, eMid, summit};
  S.passes.push_back({"West Pass", f1, wMid, summit, Wp.edges});
  S.passes.push_back({"East Pass", f5, eMid, summit, Ep.edges});
  S.hillEdges = hillE; S.summit = v3(-34, 0, 640);
}

#elif HILL_PART == 2
// ---------- the ground: the mountain, graded to its roads ----------
{
  using namespace hill;
  Mountain &M = HD.M; M.x0 = S.x0; M.x1 = S.x1;
  // vertical alignments (the link starts from the height the East Pass has where it leaves it)
  { Road &Wp = HD.roads[0], &Ep = HD.roads[1], &Lk = HD.roads[2];
    profileClimb(Wp, 24, 55, 62, 60); profileClimb(Ep, 24, 55, 10, 60);
    // the link, drawn from the river end upward and then turned round
    { Road T = Lk; std::reverse(T.p.begin(), T.p.end()); float L = Lk.p.back().s; for (auto &q : T.p) { q.s = L - q.s; q.k = -q.k; } T.cut = {0, int(T.p.size()) - 1}; T.h0 = 0; T.h1 = Ep.p[size_t(Ep.cut[1])].h; profileClimb(T, 16, 50, 0, 26);
      for (size_t i = 0; i < Lk.p.size(); i++) { Lk.p[i].h = T.p[Lk.p.size() - 1 - i].h; Lk.p[i].g = -T.p[Lk.p.size() - 1 - i].g; } }
    profileFollow(HD.roads[3], M, 0.07f);
  }
  S.hInv = 1; S.hX0 = int(S.x0) - 20; S.hZ0 = 236; S.hW = int(S.x1 - S.x0) + 42; S.hH = int(S.z1) + 210 - S.hZ0 + 2;
  const int GW = S.hW, GH = S.hH; const size_t NN = size_t(GW) * GH;
  S.hgt.assign(NN, 0.f);
  // ---- what the ground must respect: a cross-section of bench for every metre of road, a disc for every junction ----
  struct El { float x, z, tx, tz, a, b, h, g, bank, ta, tb, r, gx, gz; };   // a section spans the offsets -a .. +b (left positive), tarmac -ta .. +tb; r > 0: a disc sloping (gx, gz)
  std::vector<El> els;
  for (auto &R : HD.roads) for (size_t i = 0; i < R.p.size(); i++) {
    const HP &q = R.p[i]; if (q.z < S.hZ0 - 40) continue;
    bool drawn = false; for (int ei : R.edges) { const Edge &ed = edges[size_t(ei)]; if (int(i) > ed.hi && int(i) + 1 < ed.hi + int(ed.pts.size())) drawn = true; }   // (inside a junction the tarmac is the junction's own)
    els.push_back({q.x, q.z, q.tx, q.tz, q.wr + PM, q.wl + PM, q.h, q.g, q.bank, drawn ? q.wr + GUT - 0.3f : 0.f, drawn ? q.wl + GUT - 0.3f : 0.f, 0, 0, 0});
  }
  for (int ni : hillN) {
    const Node &n = nodes[size_t(ni)];
    // the plane through the junction that agrees with the gradient of every road meeting there
    float A = 0, B = 0, Cc = 0, D = 0, E = 0, hN = 0; int cnt = 0;
    for (auto &R : HD.roads) for (size_t c = 0; c < R.cut.size(); c++) if (R.nodes[c] == ni) { const HP &q = R.p[size_t(R.cut[c])]; A += q.tx * q.tx; B += q.tx * q.tz; Cc += q.tz * q.tz; D += q.tx * q.g; E += q.tz * q.g; hN += q.h; cnt++; }
    float det = A * Cc - B * B, gx = 0, gz = 0; if (fabsf(det) > 0.05f) { gx = (D * Cc - B * E) / det; gz = (A * E - B * D) / det; } else if (A + Cc > 0) { gx = D / (A + Cc); gz = E / (A + Cc); }
    els.push_back({n.x, n.z, 0, 1, 0, 0, cnt ? hN / cnt : 0, 0, 0, 0, 0, n.r + 3.5f, gx, gz});
  }
  { const Node &n = nodes[size_t(HD.summitNode)];   // the summit: a level shelf from the road to the lookout terrace
    for (float z = 599; z <= n.z - 4; z += 1) els.push_back({n.x, z, 0, 1, 19.5f, 19.5f, H_SUMMIT, 0, 0, 0, 0, 0, 0, 0}); }   // (under the terrace and between it and the road; west of it the ground falls away from the car park's rail, and the town lies open below)
  // ---- the natural ground, eased toward the roads' heights over a broad area so the mountain carries them (shoulders and
  //      terraces rather than a cutting 20 m deep); the cut and fill slopes below take up what is left ----
  const int CS = 16, CW = GW / CS + 2, CH = GH / CS + 2;
  std::vector<float> corr(size_t(CW) * CH, 0.f);
  { struct CP { float x, z, r; }; std::vector<CP> cps;
    for (auto &R : HD.roads) for (size_t i = 0; i < R.p.size(); i += 5) cps.push_back({R.p[i].x, R.p[i].z, R.p[i].h - M.at(R.p[i].x, R.p[i].z)});
    const float SG = 46, W0 = 1.4f;
    for (int cz = 0; cz < CH; cz++) for (int cx = 0; cx < CW; cx++) {
      float x = S.hX0 + cx * float(CS), z = S.hZ0 + cz * float(CS), ws = 0, rs = 0;
      for (auto &c : cps) { float dx = c.x - x, dz = c.z - z; if (fabsf(dx) > 3.3f * SG || fabsf(dz) > 3.3f * SG) continue; float w = expf(-(dx * dx + dz * dz) / (2 * SG * SG)); ws += w; rs += w * c.r; }
      corr[size_t(cz) * CW + cx] = rs / (ws + W0) * sm(240, 268, z);
    }
  }
  auto natural = [&](float x, float z) {
    float fx = (x - S.hX0) / CS, fz = (z - S.hZ0) / CS; int ix = std::clamp(int(fx), 0, CW - 2), iz = std::clamp(int(fz), 0, CH - 2); float tx = fx - ix, tz = fz - iz;
    const float *r0 = &corr[size_t(iz) * CW + ix], *r1 = r0 + CW;
    float m = M.at(x, z), c = (r0[0] * (1 - tx) + r0[1] * tx) * (1 - tz) + (r1[0] * (1 - tx) + r1[1] * tx) * tz;
    return std::max(0.f, m + c * sm(0, 6, m + std::max(c, 0.f)));
  };
  // ---- every section and disc is laid over the samples near it ----
  std::vector<float> zw(NN, 0.f), zv(NN, 0.f), lo(NN, -1e9f), loD(NN, 0.f), hi(NN, 1e9f), hiD(NN, 0.f);
  HD.dist.assign(NN, 99.f); HD.zone.assign(NN, 0);
  const float REACH = 34;
  for (auto &e : els) {
    float rb = REACH + std::max(std::max(e.a, e.b), e.r);
    int x0 = std::max(0, int(floorf(e.x - rb)) - S.hX0), x1 = std::min(GW - 1, int(ceilf(e.x + rb)) - S.hX0), z0 = std::max(0, int(floorf(e.z - rb)) - S.hZ0), z1 = std::min(GH - 1, int(ceilf(e.z + rb)) - S.hZ0);
    for (int gz = z0; gz <= z1; gz++) for (int gx = x0; gx <= x1; gx++) {
      float dx = S.hX0 + gx - e.x, dz = S.hZ0 + gz - e.z; size_t k = size_t(gz) * GW + gx;
      float D, v, w = 0, vin = 0;
      if (e.r > 0) {
        float d = hypotf(dx, dz); D = std::max(0.f, d - e.r);
        float f = d > e.r ? e.r / d : 1; v = e.h + (e.gx * dx + e.gz * dz) * f;
        if (d <= e.r) { w = 220 * std::max(0.002f, 1 - sq(sq(d / e.r))); vin = e.h + e.gx * dx + e.gz * dz; }
      } else {
        float ds = dx * e.tx + dz * e.tz; if (fabsf(ds) > REACH + 1) continue;
        float o = dx * e.tz - dz * e.tx, ex = o > e.b ? o - e.b : o < -e.a ? -e.a - o : 0, es = std::max(0.f, fabsf(ds) - 0.5f);
        D = hypotf(ex, es);
        v = e.h + e.g * std::clamp(ds, -0.5f, 0.5f) + e.bank * std::clamp(o, -e.a, e.b);
        if (ex == 0 && fabsf(ds) <= 0.8f) {
          float q = (o - (e.b - e.a) / 2) / ((e.a + e.b) / 2);
          w = std::max(0.002f, 1 - sq(sq(sq(q)))) / (ds * ds + 0.03f); vin = e.h + e.g * ds + e.bank * o;
          if (e.ta > 0 && o > -e.ta && o < e.tb && fabsf(ds) <= 0.75f) HD.zone[k] |= 2;
        }
      }
      if (w > 0) { zw[k] += w; zv[k] += w * vin; }
      if (D < HD.dist[k]) HD.dist[k] = D;
      float l = v - fillDrop(D), h = v + cutRise(D);
      if (l > lo[k]) { lo[k] = l; loD[k] = D; }
      if (h < hi[k]) { hi[k] = h; hiD[k] = D; }
    }
  }
  for (int gz = 0; gz < GH; gz++) for (int gx = 0; gx < GW; gx++) {
    size_t k = size_t(gz) * GW + gx; float x = float(S.hX0 + gx), z = float(S.hZ0 + gz), h;
    if (zw[k] > 0) { h = zv[k] / zw[k]; HD.zone[k] |= 1; HD.dist[k] = 0; }
    else {
      float nat = natural(x, z);
      if (lo[k] <= hi[k]) { h = std::clamp(nat, lo[k], hi[k]); if (h < nat - 0.02f) HD.zone[k] |= 4; else if (h > nat + 0.02f) HD.zone[k] |= 8; }
      else {   // two roads too close for both slopes: one steeper bank from the lower road's edge to the upper's
        float vUp = lo[k] + fillDrop(loD[k]), vLow = hi[k] - cutRise(hiD[k]), den = fillDrop(loD[k]) + cutRise(hiD[k]);
        h = den > 1e-4f ? vLow + (vUp - vLow) / den * cutRise(hiD[k]) : (vUp + vLow) / 2; HD.zone[k] |= 4;
      }
    }
    S.hgt[k] = (gz == 0 || gx == 0 || gz == GH - 1 || gx == GW - 1) ? 0.f : std::max(0.f, h);
  }
  // ---- the terrain mesh, in 8 m tiles: cells of 1 m beside a road (exactly the surface the wheels run on), 2 m near it,
  //      one quad per tile on open mountainside. Where tiles of different fineness meet, the finer one's edge follows the coarser. ----
  {
    const int TW = (GW - 1) / 8, TH = (GH - 1) / 8;
    std::vector<uint8_t> lv(size_t(TW) * TH, 8);
    for (int tz = 0; tz < TH; tz++) for (int tx = 0; tx < TW; tx++) {
      float dm = 99; for (int j = -2; j <= 10; j += 2) for (int i = -2; i <= 10; i += 2) { int ix = std::clamp(tx * 8 + i, 0, GW - 1), iz = std::clamp(tz * 8 + j, 0, GH - 1); dm = std::min(dm, HD.dist[size_t(iz) * GW + ix]); }
      lv[size_t(tz) * TW + tx] = dm < 1.5f ? 1 : dm < 24 ? 2 : 8;
    }
    auto LV = [&](int tx, int tz) { return (tx < 0 || tz < 0 || tx >= TW || tz >= TH) ? 8 : int(lv[size_t(tz) * TW + tx]); };
    auto G = [&](int ix, int iz) { return S.hgt[size_t(std::clamp(iz, 0, GH - 1)) * GW + std::clamp(ix, 0, GW - 1)]; };
    const Col turf = hex(0x47603f), turfHi = hex(0x55603f), rock = hex(0x68665e), cutC = hex(0x77746c), fillC = hex(0x4f5a3c);
    for (int tz = 0; tz < TH; tz++) for (int tx = 0; tx < TW; tx++) {
      const int c = LV(tx, tz), n = 8 / c, bx = tx * 8, bz = tz * 8;
      { float mx = 0; for (int j = 0; j <= 8; j += c) for (int i = 0; i <= 8; i += c) mx = std::max(mx, G(bx + i, bz + j)); if (mx < 0.03f && bz > 40) continue; }   // flat ground beyond the foot belongs to the town
      uint32_t vi[9][9];
      for (int j = 0; j <= n; j++) for (int i = 0; i <= n; i++) {
        int ix = bx + i * c, iz = bz + j * c; float h = G(ix, iz);
        bool ex = i == 0 || i == n, ez = j == 0 || j == n;
        if (ex && !ez) { int m = LV(i == 0 ? tx - 1 : tx + 1, tz); if (m > c) { int z0 = bz + (j * c / m) * m; float f = float(iz - z0) / m; h = G(ix, z0) * (1 - f) + G(ix, z0 + m) * f; } }
        if (ez && !ex) { int m = LV(tx, j == 0 ? tz - 1 : tz + 1); if (m > c) { int x0 = bx + (i * c / m) * m; float f = float(ix - x0) / m; h = G(x0, iz) * (1 - f) + G(x0 + m, iz) * f; } }
        int st = c == 8 ? 4 : c;
        float gxn = (G(ix + st, iz) - G(ix - st, iz)) / (2 * st), gzn = (G(ix, iz + st) - G(ix, iz - st)) / (2 * st), sl = hypotf(gxn, gzn);
        uint8_t zf = HD.zone[size_t(std::min(iz, GH - 1)) * GW + std::min(ix, GW - 1)];
        float hr = G(ix, iz), rk = std::max(sm(0.75f, 1.15f, sl), 0.75f * sm(118, 165, hr)), tn = 0.5f + 0.5f * vnoise(ix / 23.f, iz / 23.f);
        Col col = {turf.r + (turfHi.r - turf.r) * tn, turf.g + (turfHi.g - turf.g) * tn, turf.b + (turfHi.b - turf.b) * tn};
        if (zf & 8) col = fillC;
        col = {col.r + (rock.r - col.r) * rk, col.g + (rock.g - col.g) * rk, col.b + (rock.b - col.b) * rk};
        if ((zf & 4) && sl > 0.55f) col = cutC;   // a cut face: sprayed concrete
        Surf sf{col, 0.95f, MAT_GROUND};
        vi[j][i] = addVert(S, v3(float(S.hX0 + ix), std::max(h, 0.012f), float(S.hZ0 + iz)), simd_normalize(v3(-gxn, 1, -gzn)), sf);
      }
      for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) {
        if (c == 1) { size_t k = size_t(bz + j) * GW + bx + i; if ((HD.zone[k] & 2) && (HD.zone[k + 1] & 2) && (HD.zone[k + GW] & 2) && (HD.zone[k + GW + 1] & 2)) continue; }   // under the tarmac: the road is drawn there
        S.idx.insert(S.idx.end(), {vi[j][i], vi[j + 1][i], vi[j + 1][i + 1], vi[j][i], vi[j + 1][i + 1], vi[j][i + 1]});
      }
    }
  }
  // nothing is built on the mountain; the roads' own ground stays free for the road pass to mark
  for (int gz = 0; gz + 1 < GH; gz++) for (int gx = 0; gx + 1 < GW; gx++) { size_t k = size_t(gz) * GW + gx; float x = float(S.hX0 + gx), z = float(S.hZ0 + gz); bool view = z > 540 && z < 634 && x > -165 + (634 - z) * -0.5f && x < 45 + (634 - z) * 0.5f;   // below the lookout nothing grows tall: the view over the town is kept open
    if (view) grid.set(x + 0.5f, z + 0.5f, ROAD); else if (S.hgt[k] > 0.4f && HD.dist[k] > 0.6f) grid.set(x + 0.5f, z + 0.5f, PARK); }
  for (auto &R : HD.roads) for (auto &q : R.p) { float c = (q.wl - q.wr) / 2, r = (q.wl + q.wr) / 2 + PM; grid.disc(q.x + q.tz * c, q.z - q.tx * c, r, ROAD); }
  // trees scattered over the slopes, clear of the roads and their cut faces, thinning toward the rock near the tops
  RNG RT(1357);
  for (int k = 0; k < 5200; k++) {
    float x = RT.range(S.x0 + 20, S.x1 - 20), z = RT.range(246, S.z1 + 60), keep = RT.f();
    int gx = int(x) - S.hX0, gz = int(z) - S.hZ0;
    if (gx < 1 || gz < 1 || gx >= GW - 1 || gz >= GH - 1) continue;
    size_t gi = size_t(gz) * GW + gx;
    if (HD.dist[gi] < 5.5f || (HD.zone[gi] & 4) || S.hgt[gi] < 1.5f || keep < sm(105, 160, S.hgt[gi])) continue;
    if (grid.get(x, z) == ROAD) continue;
    S.treeSpots.push_back(v3(x, z, k % 5 == 0 ? 0.f : 1.f));
  }
  if (getenv("NS_HILLPROF") || getenv("NS_DEBUG")) {
    size_t nb = 0, nc = 0, nf = 0; float cmax = 0; for (size_t k = 0; k < NN; k++) { nb += HD.zone[k] & 1; nc += (HD.zone[k] >> 2) & 1; nf += (HD.zone[k] >> 3) & 1; }
    for (auto &c : corr) cmax = std::max(cmax, fabsf(c));
    for (auto &R : HD.roads) { float mx = 0, mn = 0; for (auto &q : R.p) { float d = natural(q.x, q.z) - q.h; mx = std::max(mx, d); mn = std::min(mn, d); }
      fprintf(stderr, "HILLGEN %-16s %4zu m, top %.1f m: deepest cut %.1f m, highest fill %.1f m (natural ground against the road's own height on the centre line)\n", R.name, R.p.size() - 1, R.p.back().h, mx, -mn); }
    fprintf(stderr, "HILLGEN ground %d x %d samples at 1 m: %zu on a bench, %zu on cut faces, %zu on fill slopes; the mountain eased toward the roads by at most %.1f m\n", GW, GH, nb, nc, nf, cmax);
  }
}

#elif HILL_PART == 3
// ---------- one hill road: its tarmac and what stands beside it. Defines hillRail(), which the guard-rail loop asks. ----------
const hill::Road &HR = HD.roads[size_t(e.hr)];
const size_t hn = e.pts.size();
auto hp = [&](size_t i) -> const hill::HP & { return HR.p[size_t(e.hi) + std::min(i, hn - 1)]; };
auto hat = [&](const hill::HP &q, float o, float y) { float x = q.x + q.tz * o, z = q.z - q.tx * o; return v3(x, S.height(x, z) + y, z); };   // left of travel = +o
// how high the ground stands over the bench just behind it, on each side: where it does, a retaining wall holds it
std::vector<float> wallT[2];
for (int sd = 0; sd < 2; sd++) {
  float sg = sd ? -1.f : 1.f; std::vector<float> &T = wallT[sd]; T.assign(hn, 0.f);
  for (size_t i = 0; i < hn; i++) { const hill::HP &q = hp(i); float w = sd ? q.wr : q.wl; T[i] = std::clamp(hat(q, sg * (w + hill::PM + 1.5f), 0).y - hat(q, sg * (w + 1.0f), 0).y - 0.12f, 0.f, 3.3f); }
  hill::boxSmooth(T, 2, 1);
  for (size_t i = 0; i < hn; i++) { float e0 = float(std::min(i, hn - 1 - i)); T[i] *= hill::sm(0, 5, e0); if (T[i] < 0.3f) T[i] = 0; }
}
auto hillRail = [&](size_t i, float side) { int sd = side > 0 ? 0 : 1; for (size_t j = i >= 3 ? i - 3 : 0; j <= std::min(hn - 1, i + 3); j++) if (wallT[sd][j] > 0) return false; return true; };   // a steel barrier wherever no wall stands
auto hillRailOff = [&](size_t i, float side) { const hill::HP &q = hp(i); return (side > 0 ? q.wl : q.wr) + 0.9f; };
{
  using namespace hill;
  const Surf lineO{hex(0xe0981e), 0.6f, MAT_PAINT}, lineW{hex(0xe4e2da), 0.6f, MAT_PAINT}, gutter{hex(0x5e5c58), 0.9f}, capC{hex(0x6a6862), 0.9f};
  const Surf wallStone = lib(M_JAPANESE_STONE_WALL, {0.8f, 0.8f, 0.78f}), wallConc = lib(M_CONCRETE_BLOCK_WALL, {0.82f, 0.82f, 0.8f});
  const Surf postS{hex(0x8a8d90), 0.5f, MAT_METAL}, yel{hex(0xd8a800), 0.5f, MAT_PLAIN, hex(0xffd21a), 0.9f}, blk{hex(0x0a0a0a), 0.6f}, orangeP{hex(0xd86a10), 0.5f}, mirror{hex(0xc8d0d8), 0.06f, MAT_METAL};
  auto nrm = [&](const HP &q) { return simd_normalize(v3(-q.g * q.tx - q.bank * q.tz, 1, -q.g * q.tz + q.bank * q.tx)); };
  auto band = [&](size_t i, float a0, float a1, float b0, float b1, float y, const Surf &s) { const HP &a = hp(i), &b = hp(i + 1); V3 n = nrm(a); quad(S, hat(a, a0, y), hat(a, a1, y), hat(b, b1, y), hat(b, b0, y), n, s); };
  const size_t ei = size_t(&e - &edges[0]);
  for (size_t i = 0; i + 1 < hn; i++) {
    const HP &a = hp(i), &b = hp(i + 1);
    // tarmac in four strips, so that it lies on the banked and graded ground exactly; uv: metres from the middle, half width
    uint32_t r0[5], r1[5]; const float hwA = (a.wl + a.wr) / 2, hwB = (b.wl + b.wr) / 2;
    for (int k = 0; k < 5; k++) { float oa = -a.wr + (a.wl + a.wr) * k / 4, ob = -b.wr + (b.wl + b.wr) * k / 4; r0[k] = addVert(S, hat(a, oa, 0.02f), nrm(a), asphalt, oa - (a.wl - a.wr) / 2 + 1e-4f, hwA); r1[k] = addVert(S, hat(b, ob, 0.02f), nrm(b), asphalt, ob - (b.wl - b.wr) / 2 + 1e-4f, hwB); }
    for (int k = 0; k < 4; k++) S.idx.insert(S.idx.end(), {r0[k], r0[k + 1], r1[k + 1], r0[k], r1[k + 1], r1[k]});
    band(i, a.wl, a.wl + GUT, b.wl, b.wl + GUT, 0.02f, gutter); band(i, -a.wr - GUT, -a.wr, -b.wr - GUT, -b.wr, 0.02f, gutter);   // drainage gutters
    // lines: a solid orange centre line (no overtaking on the pass), white edge lines; broken where a lay-by opens
    band(i, -0.075f, 0.075f, -0.075f, 0.075f, 0.034f, lineO);
    for (float sg : {1.f, -1.f}) {
      bool lay = (a.flag & 6) && (sg > 0 ? a.wl : a.wr) > HW + 2.6f;
      float ea = lay ? HW : (sg > 0 ? a.wl : a.wr), eb = lay ? HW : (sg > 0 ? b.wl : b.wr);
      if (!lay || (i / 2) % 2 == 0) band(i, sg * (ea - 0.32f), sg * (ea - 0.18f), sg * (eb - 0.32f), sg * (eb - 0.18f), 0.034f, lineW);
    }
    // retaining walls: a battered face in front of the cut and a cap that runs back into the bank
    for (int sd = 0; sd < 2; sd++) {
      float sg = sd ? -1.f : 1.f, Ta = wallT[sd][i], Tb = wallT[sd][i + 1];
      if (Ta <= 0 && Tb <= 0) continue;
      float wa = (sd ? a.wr : a.wl) + 1.0f, wb = (sd ? b.wr : b.wl) + 1.0f;
      V3 a0 = hat(a, sg * wa, -0.25f), b0 = hat(b, sg * wb, -0.25f), a1 = hat(a, sg * (wa + 0.12f * Ta), 0) + v3(0, Ta, 0), b1 = hat(b, sg * (wb + 0.12f * Tb), 0) + v3(0, Tb, 0);
      V3 a2 = hat(a, sg * (wa + 0.55f + Ta / 2.0f), 0), b2 = hat(b, sg * (wb + 0.55f + Tb / 2.0f), 0); a2.y = a1.y; b2.y = b1.y;
      V3 fn = v3(-a.tz * sg, 0.12f, a.tx * sg);
      const Surf &ws = std::max(Ta, Tb) > 1.7f ? wallConc : wallStone;
      quad(S, a0, b0, b1, a1, fn, ws); quad(S, a1, b1, b2, a2, UP, capC);
      if (Ta <= 0 || i == 0) quad(S, a0, a1, a2, hat(a, sg * (wa + 0.55f), -0.25f), v3(-a.tx, 0, -a.tz), ws);
      if (Tb <= 0 || i + 2 == hn) quad(S, b0, b1, b2, hat(b, sg * (wb + 0.55f), -0.25f), v3(b.tx, 0, b.tz), ws);
      if (std::max(Ta, Tb) > 0.5f) { V3 m = hat(a, sg * (wa + 0.3f), 0); S.posts.push_back(v3(m.x, m.z, 0.3f)); }   // the wall holds a car
    }
  }
  // ---- bends: chevron boards round the outside, a lamp and a convex mirror at each hairpin, bars across the lane before it ----
  size_t lastApex = 0;
  for (size_t i = 3; i + 3 < hn; i++) {
    const HP &q = hp(i); float ak = fabsf(q.k), out = q.k > 0 ? -1.f : 1.f, wo = (out > 0 ? q.wl : q.wr);
    if (ak > 1 / 46.f && i % (ak > 1 / 24.f ? 5 : 8) == 0 && !(q.flag & 6)) {
      V3 b = hat(q, out * (wo + 1.25f), 0); float yaw = atan2f(-q.tz * out, q.tx * out);   // (faces the road)
      box(S, b + v3(0, 0.8f, 0), 0.08f, 1.6f, 0.08f, 0, postS);
      box(S, b + v3(0, 1.4f, 0), 0.9f, 0.5f, 0.05f, yaw, yel);
      for (float sx : {-0.24f, 0.f, 0.24f}) box(S, b + v3(0, 1.4f, 0) + rotY(sx, 0, 0.035f, yaw), 0.11f, 0.36f, 0.02f, yaw, blk);
      S.posts.push_back(v3(b.x, b.z, 0.08f));
    }
    bool apex = ak > 1 / 24.f && ak >= fabsf(hp(i - 1).k) && ak > fabsf(hp(i + 1).k) && i > lastApex + 40;
    if (apex) {
      lastApex = i;
      // the one lamp of the bend, on the outside, and the mirror that shows what is coming round it
      V3 base = hat(q, out * (wo + 1.3f), 0), head = hat(q, out * (wo - 1.4f), 0) + v3(0, 6.6f, 0); float yawL = atan2f(q.tz * out, -q.tx * out);
      box(S, base + v3(0, 3.3f, 0), 0.16f, 6.6f, 0.16f, 0, pole);
      box(S, (base + v3(0, 6.6f, 0) + head) * 0.5f, 0.1f, 0.1f, 2.7f, yawL, pole);
      box(S, head, 0.4f, 0.14f, 0.8f, yawL, {hex(0x202020), 0.4f, MAT_PLAIN, hex(0xffd9a8), 6.f});
      addLight(S, head - v3(0, 0.45f, 0), 27.f, hex(0xffd9a8), 300.f, true);
      S.posts.push_back(v3(base.x, base.z, 0.25f));
      for (int m : {-9, 9}) { const HP &qm = hp(size_t(int(i) + m)); float wm = out > 0 ? qm.wl : qm.wr; V3 mb = hat(qm, out * (wm + 1.25f), 0); float my = atan2f(-qm.tz * out, qm.tx * out);
        box(S, mb + v3(0, 1.35f, 0), 0.09f, 2.7f, 0.09f, 0, orangeP);
        box(S, mb + v3(0, 2.75f, 0), 0.9f, 0.9f, 0.07f, my, orangeP); box(S, mb + v3(0, 2.75f, 0) + rotY(0, 0, 0.045f, my), 0.76f, 0.76f, 0.02f, my, mirror);
        S.posts.push_back(v3(mb.x, mb.z, 0.09f)); }
      // rumble bars across the lane that arrives at the hairpin (traffic keeps left): three groups, closing up toward the bend
      for (int dirn : {-1, 1}) for (int d : {30, 32, 34, 36, 44, 46, 48, 58, 60}) {
        int j = int(i) + dirn * d; if (j < 2 || j + 2 >= int(hn)) continue;
        const HP &r = hp(size_t(j)); if (fabsf(r.k) > 1 / 30.f) continue;
        float l0 = dirn < 0 ? 0.25f : -r.wr + 0.45f, l1 = dirn < 0 ? r.wl - 0.45f : -0.25f; const HP &r2 = hp(size_t(j) + 1);
        V3 n = nrm(r); V3 p0 = hat(r, l0, 0.036f), p1 = hat(r, l1, 0.036f), mid = (hat(r2, l0, 0.036f) - p0) * 0.16f;
        quad(S, p0, p1, p1 + mid, p0 + mid, n, lineW);
      }
    }
  }
  // ---- lay-bys: a bench and a pair of vending machines glowing in the dark; the summit car park: bays and lamps ----
  for (float sg : {1.f, -1.f}) for (size_t i = 2; i + 2 < hn;) {
    auto wide = [&](size_t j) { const HP &q = hp(j); return (q.flag & 6) && (sg > 0 ? q.wl : q.wr) > HW + 2.8f; };
    if (!wide(i)) { i++; continue; }
    size_t j = i; while (j + 2 < hn && wide(j)) j++;
    if (hp(i).flag & 4) {   // the car park: bays marked square to the road, lamps along its outer edge
      for (size_t k = i; k < j; k++) {
        const HP &q = hp(k); float w = sg > 0 ? q.wl : q.wr;
        if ((k - i) % 3 == 0) { V3 p0 = hat(q, sg * (HW + 0.9f), 0.034f), p1 = hat(q, sg * (w - 0.5f), 0.034f), al = v3(q.tx, 0, q.tz) * 0.12f; quad(S, p0, p1, p1 + al, p0 + al, UP, lineW); }
        if ((k - i) % 14 == 6) { V3 lb = hat(q, sg * (w + 1.25f), 0); box(S, lb + v3(0, 2.2f, 0), 0.14f, 4.4f, 0.14f, 0, pole); lantern(S, lb + v3(0, 4.5f, 0), hex(0xffd9a0), 0.42f, 90.f); S.posts.push_back(v3(lb.x, lb.z, 0.2f)); }
      }
    } else {
      const HP &q = hp((i + j) / 2); float w = sg > 0 ? q.wl : q.wr, yaw = atan2f(-q.tz * sg, q.tx * sg);
      for (float along : {-0.7f, 0.7f}) {
        V3 b = hat(q, sg * (w + 0.4f), 0) + v3(q.tx * along, 0, q.tz * along);
        box(S, b + v3(0, 0.93f, 0), 1.0f, 1.86f, 0.7f, yaw, {hex(along < 0 ? 0xc8141c : 0x1c4fb0), 0.4f});
        box(S, b + v3(-q.tz * sg * 0.36f, 1.22f, q.tx * sg * 0.36f), 0.86f, 1.05f, 0.03f, yaw, {Col{0.125f, float(i % 7) / 7, 0}, 0.2f, MAT_SHOP, hex(0xf4f8ff), 1.6f});
        S.posts.push_back(v3(b.x, b.z, 0.35f));
      }
      V3 lb = hat(q, sg * (w + 0.35f), 0);
      box(S, lb + v3(q.tx * 3.0f, 0.45f, q.tz * 3.0f), 0.45f, 0.08f, 1.6f, atan2f(q.tx, q.tz), {hex(0x6a4a2e), 0.8f, MAT_WOOD});
      S.benches.push_back(simd_make_float4(lb.x + q.tx * 3.0f, lb.y + 0.49f, lb.z + q.tz * 3.0f, atan2f(q.tz * sg, -q.tx * sg)));
      addLight(S, lb + v3(-q.tz * sg * 1.6f, 1.7f, q.tx * sg * 1.6f), 13.f, hex(0xe8f0ff), 120.f);
    }
    i = j;
  }
  // ---- forest: a close rank beyond the bench and a looser one behind it (the scenery pass stands the trees up) ----
  RNG RM(uint32_t(7000 + ei * 131));
  for (size_t i = 1; i + 2 < hn; i += 2) {
    const HP &q = hp(i);
    for (float sd : {1.f, -1.f}) for (int rank = 0; rank < 2; rank++) {
      if (RM.chance(rank == 0 ? 0.5f : 0.6f)) continue;
      float w = sd > 0 ? q.wl : q.wr, d = sd * (w + PM + (rank == 0 ? RM.range(4.5f, 9.0f) : RM.range(10, 30))), al = RM.range(-1.2f, 1.2f);
      float tx = q.x + q.tz * d + q.tx * al, tz = q.z - q.tx * d + q.tz * al;
      int gx = int(tx) - S.hX0, gz = int(tz) - S.hZ0;
      if (gx < 1 || gz < 1 || gx >= S.hW - 1 || gz >= S.hH - 1) continue;
      size_t gi = size_t(gz) * S.hW + gx;
      if (HD.dist[gi] < 4.0f || (HD.zone[gi] & 4) || S.hgt[gi] < 0.6f || grid.get(tx, tz) == BUILT || (tz > 540 && tz < 634 && tx > -165 - (634 - tz) * 0.5f && tx < 45 + (634 - tz) * 0.5f)) continue;
      S.plantSpots.push_back(simd_make_float4(tx, tz, RM.chance(0.8f) ? 0.f : 1.f, rank == 0 ? RM.range(9, 14) : RM.range(11, 19)));   // mostly conifers, the odd broadleaf
    }
  }
}
#endif
#undef HILL_PART
