// The mountain, measured. hillReport() walks every hill road and prints its long profile (distance, height, gradient,
// cross-fall, curve radius, width, the ground to each side), flags whatever breaks the design limits of a real mountain
// road, and draws an elevation map and a profile plot of each road as PNG files.
//   NS_HILLPROF=<prefix>   write <prefix>_roads.txt, <prefix>_map.png, <prefix>_profile_<n>.png (main.mm calls this after buildScene)
#include "scene.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {
// ---- a PNG writer with no compression (stored deflate blocks): enough for test pictures ----
struct Img {
  int w, h; std::vector<uint8_t> px;
  Img(int w_, int h_, uint32_t c = 0x101418) : w(w_), h(h_), px(size_t(w_) * h_ * 3) { for (int i = 0; i < w * h; i++) { px[size_t(i) * 3] = c >> 16; px[size_t(i) * 3 + 1] = (c >> 8) & 255; px[size_t(i) * 3 + 2] = c & 255; } }
  void put(int x, int y, uint32_t c) { if (x < 0 || y < 0 || x >= w || y >= h) return; uint8_t *q = &px[(size_t(y) * w + x) * 3]; q[0] = c >> 16; q[1] = (c >> 8) & 255; q[2] = c & 255; }
  void disc(float x, float y, float r, uint32_t c) { int rr = int(ceilf(r)); for (int j = -rr; j <= rr; j++) for (int i = -rr; i <= rr; i++) if (i * i + j * j <= r * r + 0.3f) put(int(x) + i, int(y) + j, c); }
  void line(float x0, float y0, float x1, float y1, uint32_t c) { int n = int(std::max(fabsf(x1 - x0), fabsf(y1 - y0))) + 1; for (int k = 0; k <= n; k++) put(int(x0 + (x1 - x0) * k / n), int(y0 + (y1 - y0) * k / n), c); }
  // 3 x 5 digits for the axes
  void text(int x, int y, const char *s, uint32_t c) {
    static const char *G[] = {"0", "111101101101111", "1", "010110010010111", "2", "111001111100111", "3", "111001111001111", "4", "101101111001001", "5", "111100111001111", "6", "111100111101111", "7", "111001001001001", "8", "111101111101111", "9", "111101111001111", "-", "000000111000000", ".", "000000000000010", "%", "101001010100101", "m", "000000111111101"};
    for (; *s; s++, x += 4) for (size_t g = 0; g < sizeof G / sizeof *G; g += 2) if (G[g][0] == *s) for (int k = 0; k < 15; k++) if (G[g + 1][k] == '1') { put(x + k % 3, y + k / 3, c); }
  }
  bool save(const std::string &path) const {
    FILE *f = fopen(path.c_str(), "wb"); if (!f) return false;
    static uint32_t T[256]; if (!T[1]) for (uint32_t n = 0; n < 256; n++) { uint32_t c = n; for (int k = 0; k < 8; k++) c = c & 1 ? 0xedb88320u ^ (c >> 1) : c >> 1; T[n] = c; }
    auto chunk = [&](const char *tag, const std::vector<uint8_t> &d) {
      uint32_t n = uint32_t(d.size()); uint8_t b[4] = {uint8_t(n >> 24), uint8_t(n >> 16), uint8_t(n >> 8), uint8_t(n)}; fwrite(b, 1, 4, f); fwrite(tag, 1, 4, f); if (n) fwrite(d.data(), 1, n, f);
      uint32_t c = 0xffffffffu; for (int k = 0; k < 4; k++) c = T[(c ^ uint8_t(tag[k])) & 255] ^ (c >> 8); for (uint8_t v : d) c = T[(c ^ v) & 255] ^ (c >> 8); c ^= 0xffffffffu;
      uint8_t e[4] = {uint8_t(c >> 24), uint8_t(c >> 16), uint8_t(c >> 8), uint8_t(c)}; fwrite(e, 1, 4, f);
    };
    fwrite("\x89PNG\r\n\x1a\n", 1, 8, f);
    chunk("IHDR", {uint8_t(w >> 24), uint8_t(w >> 16), uint8_t(w >> 8), uint8_t(w), uint8_t(h >> 24), uint8_t(h >> 16), uint8_t(h >> 8), uint8_t(h), 8, 2, 0, 0, 0});
    std::vector<uint8_t> raw; raw.reserve(size_t(h) * (w * 3 + 1));
    for (int y = 0; y < h; y++) { raw.push_back(0); raw.insert(raw.end(), px.begin() + size_t(y) * w * 3, px.begin() + size_t(y + 1) * w * 3); }
    std::vector<uint8_t> z = {0x78, 0x01}; uint32_t a = 1, b = 0;
    for (size_t o = 0; o < raw.size(); o += 65535) { size_t n = std::min<size_t>(65535, raw.size() - o); z.push_back(o + n >= raw.size()); z.push_back(n & 255); z.push_back(uint8_t(n >> 8)); z.push_back(~n & 255); z.push_back(uint8_t(~n >> 8)); z.insert(z.end(), raw.begin() + o, raw.begin() + o + n); }
    for (uint8_t v : raw) { a = (a + v) % 65521; b = (b + a) % 65521; }
    uint32_t ad = b << 16 | a; z.push_back(ad >> 24); z.push_back(ad >> 16); z.push_back(ad >> 8); z.push_back(ad);
    chunk("IDAT", z); chunk("IEND", {});
    fclose(f); return true;
  }
};
uint32_t rgb(float r, float g, float b) { return uint32_t(std::clamp(r, 0.f, 1.f) * 255) << 16 | uint32_t(std::clamp(g, 0.f, 1.f) * 255) << 8 | uint32_t(std::clamp(b, 0.f, 1.f) * 255); }
uint32_t gradeCol(float g) {   // gradient in percent -> colour: green to 6, yellow to 9, orange to 12, red beyond
  g = fabsf(g);
  return g < 3 ? 0x60c0ff : g < 6 ? 0x50e060 : g < 9 ? 0xf0e040 : g < 12 ? 0xff9020 : 0xff2020;
}
uint32_t elevCol(float h, float shade) {
  static const float K[][4] = {{0, 0.16f, 0.22f, 0.18f}, {8, 0.20f, 0.36f, 0.22f}, {30, 0.36f, 0.50f, 0.26f}, {60, 0.60f, 0.58f, 0.32f}, {95, 0.66f, 0.48f, 0.34f}, {135, 0.72f, 0.66f, 0.60f}, {200, 0.96f, 0.96f, 0.96f}};
  int k = 0; while (k < 5 && h > K[k + 1][0]) k++;
  float t = std::clamp((h - K[k][0]) / (K[k + 1][0] - K[k][0]), 0.f, 1.f);
  return rgb((K[k][1] + (K[k + 1][1] - K[k][1]) * t) * shade, (K[k][2] + (K[k + 1][2] - K[k][2]) * t) * shade, (K[k][3] + (K[k + 1][3] - K[k][3]) * t) * shade);
}
struct Row { float s, x, z, y, grade, cross, radius, wl, wr, gl3, gr3, gl10, gr10, step; };
}  // namespace

void hillReport(const Scene &S, const char *prefix) {
  std::string pre = prefix && *prefix ? prefix : "hill";
  FILE *out = fopen((pre + "_roads.txt").c_str(), "w");
  if (!out) { fprintf(stderr, "hillReport: cannot write %s_roads.txt\n", pre.c_str()); return; }
  // the roads to walk: each pass as one run if the generator named them, and every hill edge on its own otherwise
  struct Run { std::string name; std::vector<int> edges; };
  std::vector<Run> runs;
  std::vector<char> used(S.edges.size(), 0);
  for (auto &p : S.passes) { runs.push_back({p.name, p.edges}); for (int e : p.edges) used[size_t(e)] = 1; }
  if (const char *ch = getenv("NS_HILLCHAIN")) {   // "name:301,302,303;name:307,308": roads to walk as one run (for a network whose generator names no passes)
    std::string c = ch; size_t a = 0;
    while (a < c.size()) { size_t b = c.find(';', a); if (b == std::string::npos) b = c.size(); std::string part = c.substr(a, b - a); size_t k = part.find(':'); Run r; r.name = part.substr(0, k);
      const char *q = part.c_str() + k + 1; while (*q) { int e = atoi(q); if (e >= 0 && e < int(S.edges.size())) { r.edges.push_back(e); used[size_t(e)] = 1; } while (*q && *q != ',') q++; if (*q) q++; }
      if (!r.edges.empty()) runs.push_back(r); a = b + 1; }
  }
  for (int e : S.hillEdges) if (!used[size_t(e)]) runs.push_back({"edge " + std::to_string(e), {e}});
  auto rowsOf = [&](int ei) -> const std::vector<Scene::HillRow> * { for (size_t k = 0; k < S.hillEdges.size() && k < S.hillRows.size(); k++) if (S.hillEdges[k] == ei) return &S.hillRows[k]; return nullptr; };
  // ---- the terrain itself ----
  {
    float hmax = 0; double sl = 0; size_t n = 0, s20 = 0, s40 = 0, s70 = 0, s100 = 0; float slmax = 0; std::vector<float> all;
    const float st = 1 / S.hInv;
    for (int gz = 1; gz + 1 < S.hH; gz++) for (int gx = 1; gx + 1 < S.hW; gx++) {
      float h = S.hgt[size_t(gz) * S.hW + gx]; if (h < 0.5f) continue;
      float z = S.hZ0 + gz * st; if (z > S.z1) continue;   // (the drivable world ends at z1)
      float dx = (S.hgt[size_t(gz) * S.hW + gx + 1] - S.hgt[size_t(gz) * S.hW + gx - 1]) / (2 * st), dz = (S.hgt[size_t(gz + 1) * S.hW + gx] - S.hgt[size_t(gz - 1) * S.hW + gx]) / (2 * st), g = hypotf(dx, dz) * 100;
      hmax = std::max(hmax, h); sl += g; n++; slmax = std::max(slmax, g); s20 += g > 20; s40 += g > 40; s70 += g > 70; s100 += g > 100;
      if ((gx + gz * 7) % 13 == 0) all.push_back(g);
    }
    std::sort(all.begin(), all.end());
    auto pc = [&](float q) { return all.empty() ? 0.f : all[std::min(all.size() - 1, size_t(q * all.size()))]; };
    fprintf(out, "TERRAIN (inside the drivable world, where higher than 0.5 m): grid %d x %d at %.0f m; highest %.1f m; slope mean %.1f %%, median %.1f %%, 90th pct %.1f %%, 99th %.1f %%, max %.1f %%; share steeper than 20 %% %.1f, 40 %% %.1f, 70 %% %.1f, 100 %% %.2f (percent of area)\n",
            S.hW, S.hH, st, hmax, n ? sl / n : 0, pc(0.5f), pc(0.9f), pc(0.99f), slmax, 100. * s20 / std::max<size_t>(1, n), 100. * s40 / std::max<size_t>(1, n), 100. * s70 / std::max<size_t>(1, n), 100. * s100 / std::max<size_t>(1, n));
    // the fall line through the summit, north to south: how the mountain meets the town
    float sx = S.summit.y >= 0 ? S.summit.x : 0;
    fprintf(out, "FALL LINE at x = %.0f (z, height, slope %% over 20 m):", sx);
    for (float z = 240; z <= S.z1 + 200; z += 20) fprintf(out, "  %.0f: %.1f (%+.0f%%)", z, S.hillAt(sx, z), (S.hillAt(sx, z + 10) - S.hillAt(sx, z - 10)) * 5);
    fprintf(out, "\n\n");
  }
  std::vector<std::vector<Row>> all;
  int flagsAll = 0;
  for (auto &run : runs) {
    // the centre line of the run, edges turned to follow one another
    struct P { float x, z, tx, tz, y, wl, wr; };
    std::vector<P> pts; std::vector<std::pair<size_t, float>> joints;   // (index where a junction was crossed, the turn there)
    int at = -1;
    for (size_t k = 0; k < run.edges.size(); k++) {
      const NetEdge &e = S.edges[size_t(run.edges[k])]; const auto *hr = rowsOf(run.edges[k]);
      bool fwd = true;
      if (run.edges.size() > 1) { if (k == 0) { const NetEdge &n = S.edges[size_t(run.edges[1])]; fwd = e.b == n.a || e.b == n.b; } else fwd = e.a == at; }
      at = fwd ? e.b : e.a;
      if (!pts.empty() && !e.pts.empty()) { const RoadSample &q = fwd ? e.pts.front() : e.pts.back(); float tx = fwd ? q.tx : -q.tx, tz = fwd ? q.tz : -q.tz; joints.push_back({pts.size(), acosf(std::clamp(pts.back().tx * tx + pts.back().tz * tz, -1.f, 1.f)) * 57.2958f}); }
      for (size_t i = 0; i < e.pts.size(); i++) {
        size_t j = fwd ? i : e.pts.size() - 1 - i; const RoadSample &q = e.pts[j];
        float wl = e.w / 2, wr = e.w / 2; if (hr && j < hr->size()) { wl = (*hr)[j].wl; wr = (*hr)[j].wr; }
        if (fwd) pts.push_back({q.x, q.z, q.tx, q.tz, S.height(q.x, q.z), wl, wr}); else pts.push_back({q.x, q.z, -q.tx, -q.tz, S.height(q.x, q.z), wr, wl});
      }
    }
    if (pts.size() < 8) continue;
    std::vector<Row> rows(pts.size());
    float s = 0;
    for (size_t i = 0; i < pts.size(); i++) {
      if (i) s += hypotf(pts[i].x - pts[i - 1].x, pts[i].z - pts[i - 1].z);
      const P &p = pts[i]; Row &r = rows[i]; r.s = s; r.x = p.x; r.z = p.z; r.y = p.y; r.wl = p.wl; r.wr = p.wr;
      auto H = [&](float o) { return S.height(p.x + p.tz * o, p.z - p.tx * o); };   // left of travel = +o
      r.cross = (H(p.wl - 0.3f) - H(-(p.wr - 0.3f))) / (p.wl + p.wr - 0.6f) * 100;
      r.gl3 = H(p.wl + 3) - p.y; r.gr3 = H(-(p.wr + 3)) - p.y; r.gl10 = H(p.wl + 10) - p.y; r.gr10 = H(-(p.wr + 10)) - p.y;
      // how far the ground under the tarmac's edges is from a straight line through the centre (the ribbon is drawn straight across; the wheels run on the ground)
      float cf = r.cross / 100; r.step = std::max(fabsf(H(p.wl - 0.3f) - (p.y + cf * (p.wl - 0.3f))), fabsf(H(-(p.wr - 0.3f)) - (p.y - cf * (p.wr - 0.3f))));
    }
    for (size_t i = 0; i < pts.size(); i++) {
      size_t a = i >= 3 ? i - 3 : 0, b = std::min(pts.size() - 1, i + 3);
      rows[i].grade = (rows[b].y - rows[a].y) / std::max(0.5f, rows[b].s - rows[a].s) * 100;
      size_t c0 = i >= 4 ? i - 4 : 0, c1 = std::min(pts.size() - 1, i + 4);
      float d = atan2f(pts[c1].tx, pts[c1].tz) - atan2f(pts[c0].tx, pts[c0].tz); while (d > M_PI) d -= 2 * M_PI; while (d < -M_PI) d += 2 * M_PI;
      float ds = rows[c1].s - rows[c0].s;
      rows[i].radius = fabsf(d) < 1e-4f ? 9999 : std::clamp(ds / d, -9999.f, 9999.f);
    }
    // ---- summary and flags ----
    float gmin = 1e9f, gmax = -1e9f, rmin = 1e9f, cmax = 0, stepMax = 0, kmax = 0; double gsum = 0, gabs = 0; int n12 = 0, n10 = 0, n9 = 0, nr12 = 0, nc = 0, nstep = 0, nk = 0; std::vector<float> ga;
    for (size_t i = 0; i < rows.size(); i++) {
      const Row &r = rows[i];
      gmin = std::min(gmin, r.grade); gmax = std::max(gmax, r.grade); gsum += r.grade; gabs += fabsf(r.grade); ga.push_back(fabsf(r.grade));
      n12 += fabsf(r.grade) > 12; n10 += fabsf(r.grade) > 10; n9 += fabsf(r.grade) > 9;
      if (fabsf(r.radius) < rmin) rmin = fabsf(r.radius);
      nr12 += fabsf(r.radius) < 12; cmax = std::max(cmax, fabsf(r.cross)); nc += fabsf(r.cross) > 6.5f;
      stepMax = std::max(stepMax, r.step); nstep += r.step > 0.08f;
      if (i >= 5 && i + 5 < rows.size()) { float k = fabsf(rows[i + 5].grade - rows[i - 5].grade) / std::max(1.f, rows[i + 5].s - rows[i - 5].s); kmax = std::max(kmax, k); nk += k > 0.5f; }   // percent of gradient per metre: 0.5 is a kink you feel
    }
    std::sort(ga.begin(), ga.end());
    float climb = rows.back().y - rows.front().y, hi = 0, lo = 1e9f; for (auto &r : rows) { hi = std::max(hi, r.y); lo = std::min(lo, r.y); }
    fprintf(out, "ROAD %s: %zu edges, length %.0f m, from %.1f m to %.1f m (lowest %.1f, highest %.1f, net %+.1f)\n", run.name.c_str(), run.edges.size(), rows.back().s, rows.front().y, rows.back().y, lo, hi, climb);
    fprintf(out, "  gradient %%: min %+.1f  max %+.1f  mean %+.1f  mean |g| %.1f  median |g| %.1f  95th pct |g| %.1f;  metres steeper than 9 %%: %d, than 10 %%: %d, than 12 %%: %d\n", gmin, gmax, gsum / rows.size(), gabs / rows.size(), ga[ga.size() / 2], ga[ga.size() * 95 / 100], n9, n10, n12);
    fprintf(out, "  vertical curves: sharpest change of gradient %.2f %%/m (%d m beyond 0.5 %%/m);  tightest centre-line radius %.1f m (%d m under 12 m);  cross-fall max %.1f %% (%d m beyond 6.5 %%);  ground under the tarmac edges off the straight cross-section by up to %.2f m (%d m beyond 8 cm)\n", kmax, nk, rmin, nr12, cmax, nc, stepMax, nstep);
    for (auto &j : joints) { const Row &r = rows[std::min(rows.size() - 1, j.first)]; int flag = j.second > 25; flagsAll += flag; fprintf(out, "  junction crossed at s = %.0f m (%.0f, %.0f), height %.1f m: the centre line turns %.0f degrees there%s\n", r.s, r.x, r.z, r.y, j.second, flag ? "   << KINK: a corner with no radius" : ""); }
    flagsAll += (n12 > 0) + (nr12 > 0) + (nc > 0) + (nstep > 0) + (nk > 0);
    // bends: runs of radius under 25 m (hairpins) and under 130 m (sweepers)
    { int hair = 0, sweep = 0; bool inH = false, inS = false; for (auto &r : rows) { bool h = fabsf(r.radius) < 25, sw = fabsf(r.radius) < 130 && !h; if (h && !inH) hair++; if (sw && !inS) sweep++; inH = h; inS = sw; }
      fprintf(out, "  bends: %d tighter than 25 m radius (hairpins), %d runs between 25 and 130 m (sweepers)\n", hair, sweep); }
    fprintf(out, "  %7s %8s %8s %7s %7s %7s %8s %6s %6s %7s %7s %7s %7s  flags\n", "s", "x", "z", "y", "grade%", "cross%", "radius", "w.left", "w.right", "L+3", "R+3", "L+10", "R+10");
    for (size_t i = 0; i < rows.size(); i += 5) {
      const Row &r = rows[i]; std::string f;
      if (fabsf(r.grade) > 12) f += " STEEP>12"; else if (fabsf(r.grade) > 10) f += " ramp>10";
      if (fabsf(r.radius) < 12) f += " RADIUS<12";
      if (fabsf(r.cross) > 6.5f) f += " CROSSFALL";
      if (r.step > 0.08f) f += " EDGE-STEP";
      if (i >= 5 && i + 5 < rows.size() && fabsf(rows[i + 5].grade - rows[i - 5].grade) / std::max(1.f, rows[i + 5].s - rows[i - 5].s) > 0.5f) f += " GRADE-KINK";
      fprintf(out, "  %7.0f %8.1f %8.1f %7.2f %+7.1f %+7.1f %8.0f %6.2f %6.2f %+7.2f %+7.2f %+7.2f %+7.2f %s\n", r.s, r.x, r.z, r.y, r.grade, r.cross, r.radius, r.wl, r.wr, r.gl3, r.gr3, r.gl10, r.gr10, f.c_str());
    }
    fprintf(out, "\n");
    fprintf(stderr, "HILL %-22s len %5.0f m  climb %+6.1f m  grade min %+5.1f max %+5.1f mean|g| %4.1f p95 %4.1f  >10%%: %3d m  >12%%: %3d m  kink %.2f %%/m  Rmin %5.1f m  cross max %4.1f %%  edge-step %.2f m  junction kinks %zu\n", run.name.c_str(), rows.back().s, climb, gmin, gmax, gabs / rows.size(), ga[ga.size() * 95 / 100], n10, n12, kmax, rmin, cmax, stepMax, joints.size());
    // ---- the long profile as a picture: height against distance, coloured by gradient; gradient below; radius marks ----
    {
      const int W = 1400, H = 520, L = 50, B = 150; Img im(W, H, 0x12151a);
      float len = rows.back().s, top = std::max(20.f, ceilf(hi / 10) * 10);
      auto X = [&](float sv) { return L + sv / len * (W - L - 12); }; auto Y = [&](float y) { return (H - B) - y / top * (H - B - 16); };
      for (float y = 0; y <= top; y += 10) { im.line(L, Y(y), W - 12, Y(y), 0x252a32); char b[16]; snprintf(b, 16, "%.0f", y); im.text(8, int(Y(y)) - 2, b, 0x8090a0); }
      for (float sv = 0; sv <= len; sv += 100) { im.line(X(sv), 16, X(sv), H - B, 0x252a32); char b[16]; snprintf(b, 16, "%.0f", sv); im.text(int(X(sv)) - 6, H - B + 4, b, 0x8090a0); }
      for (size_t i = 1; i < rows.size(); i++) { uint32_t c = gradeCol(rows[i].grade); for (int t = 0; t < 3; t++) im.line(X(rows[i - 1].s), Y(rows[i - 1].y) - t, X(rows[i].s), Y(rows[i].y) - t, c);
        im.line(X(rows[i].s), Y(rows[i].y + rows[i].gl10), X(rows[i].s), Y(rows[i].y + rows[i].gl10) + 1, 0x406848); im.line(X(rows[i].s), Y(rows[i].y + rows[i].gr10), X(rows[i].s), Y(rows[i].y + rows[i].gr10) + 1, 0x705838); }   // the ground 10 m to the left (green) and right (brown)
      // gradient strip: -15 .. +15 %
      float gy0 = H - B + 22, gy1 = H - 52; auto GY = [&](float g) { return (gy0 + gy1) / 2 - std::clamp(g, -16.f, 16.f) / 16 * (gy1 - gy0) / 2; };
      for (float g : {-12.f, -9.f, 0.f, 9.f, 12.f}) { im.line(L, GY(g), W - 12, GY(g), g == 0 ? 0x556070 : fabsf(g) > 10 ? 0x703030 : 0x3a4030); char b[16]; snprintf(b, 16, "%.0f%%", g); im.text(8, int(GY(g)) - 2, b, 0x8090a0); }
      for (size_t i = 1; i < rows.size(); i++) im.line(X(rows[i - 1].s), GY(rows[i - 1].grade), X(rows[i].s), GY(rows[i].grade), gradeCol(rows[i].grade));
      // radius strip: a bar where the road bends, taller the tighter (red under 12 m, orange under 25, blue sweepers)
      for (auto &r : rows) { float R = fabsf(r.radius); if (R > 130) continue; float t = std::clamp(1 - (R - 8) / 122, 0.05f, 1.f); im.line(X(r.s), H - 8, X(r.s), H - 8 - t * 36, R < 12 ? 0xff2020 : R < 25 ? 0xff9020 : 0x4080e0); }
      for (auto &j : joints) im.line(X(rows[std::min(rows.size() - 1, j.first)].s), 16, X(rows[std::min(rows.size() - 1, j.first)].s), H - B, 0xa040c0);
      im.save(pre + "_profile_" + std::to_string(all.size()) + ".png");
    }
    all.push_back(rows);
  }
  // ---- is the tarmac that is drawn the ground the wheels run on? every asphalt vertex on the hill against the height field (the road is drawn 2 cm proud) ----
  { size_t n = 0, bad = 0; float worst = 0, wx = 0, wz = 0; double sum = 0;
    for (auto &v : S.verts) { if (v.mat != MAT_ASPHALT || v.p[2] < 240 || S.hillAt(v.p[0], v.p[2]) < 0.3f) continue; float d = fabsf(v.p[1] - 0.02f - S.height(v.p[0], v.p[2])); n++; sum += d; bad += d > 0.03f; if (d > worst) { worst = d; wx = v.p[0]; wz = v.p[2]; } }
    if (n) { fprintf(out, "FIT: %zu asphalt vertices on the hill; drawn surface against the physics height field: mean gap %.4f m, worst %.3f m (at %.1f %.1f), %zu beyond 3 cm\n", n, sum / n, worst, wx, wz, bad); fprintf(stderr, "HILL fit: %zu asphalt vertices, mean gap %.4f m, worst %.3f m, %zu beyond 3 cm\n", n, sum / n, worst, bad); flagsAll += bad > 0; } }
  // ---- anything standing in the road? built-on cells of the occupancy grid (solid in the physics) and solid posts within the tarmac of a hill road ----
  if (!S.occ.empty()) {
    int nb = 0, np = 0;
    for (size_t k = 0; k < S.hillEdges.size(); k++) { const NetEdge &e = S.edges[size_t(S.hillEdges[k])];
      for (size_t i = 0; i < e.pts.size(); i++) { const RoadSample &q = e.pts[i]; float wl = e.w / 2, wr = e.w / 2; if (k < S.hillRows.size() && i < S.hillRows[k].size()) { wl = S.hillRows[k][i].wl; wr = S.hillRows[k][i].wr; }
        for (float o = -wr; o <= wl; o += 0.5f) { float x = q.x + q.tz * o, z = q.z - q.tx * o; int gx = int(floorf(x)) - S.occX0, gz = int(floorf(z)) - S.occZ0; if (gx >= 0 && gz >= 0 && gx < S.occW && gz < S.occH && S.occ[size_t(gz) * S.occW + gx] == 4) { if (nb++ < 12) fprintf(out, "BUILT-ON CELL IN THE ROAD at %.1f %.1f (road %d, sample %zu, offset %+.1f)\n", x, z, S.hillEdges[k], i, o); } }
        for (auto &pp : S.posts) { float dx = pp.x - q.x, dz = pp.y - q.z; if (fabsf(dx) > 9 || fabsf(dz) > 9) continue; float ds = dx * q.tx + dz * q.tz, o = dx * q.tz - dz * q.tx; if (fabsf(ds) <= 0.5f && o < wl - 0.1f && o > -wr + 0.1f) { if (np++ < 12) fprintf(out, "SOLID POST IN THE ROAD at %.1f %.1f (road %d, sample %zu, offset %+.1f)\n", pp.x, pp.y, S.hillEdges[k], i, o); } } } }
    fprintf(out, "OBSTRUCTIONS: %d built-on cells and %d solid posts inside the tarmac of the hill roads\n", nb, np); fprintf(stderr, "HILL obstructions on the tarmac: %d built-on cells, %d solid posts\n", nb, np); flagsAll += (nb > 0) + (np > 0);
  }
  fprintf(out, "FLAGGED: %d kinds of fault across %zu roads\n", flagsAll, runs.size());
  fclose(out);
  // ---- the elevation map: 2 m per pixel, north at the top, hill-shaded, a contour every 10 m, roads coloured by gradient ----
  {
    const float X0 = S.x0 - 30, X1 = S.x1 + 30, Z0 = 150, Z1 = S.z1 + 215, PX = 2;
    const int W = int((X1 - X0) / PX), H = int((Z1 - Z0) / PX); Img im(W, H);
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
      float wx = X0 + (x + 0.5f) * PX, wz = Z0 + (y + 0.5f) * PX, h = S.hillAt(wx, wz);
      float dx = S.hillAt(wx + 2, wz) - S.hillAt(wx - 2, wz), dz = S.hillAt(wx, wz + 2) - S.hillAt(wx, wz - 2);
      float sh = std::clamp(0.78f + (-dx * 0.6f - dz * 0.5f) * 0.32f, 0.35f, 1.3f);   // lit from the north-west
      uint32_t c = h < 0.05f ? 0x1c2326 : elevCol(h, sh);
      if (h > 1 && int(h / 10) != int(S.hillAt(wx + PX, wz) / 10)) c = 0x20201c; else if (h > 1 && int(h / 10) != int(S.hillAt(wx, wz + PX) / 10)) c = 0x20201c;
      if (wz > S.z1 && (x + y) % 9 == 0) c = 0x000000;   // (beyond the edge of the drivable world)
      im.put(x, y, c);
    }
    for (size_t ei = 0; ei < S.edges.size(); ei++) { const NetEdge &e = S.edges[ei]; bool hill = std::find(S.hillEdges.begin(), S.hillEdges.end(), int(ei)) != S.hillEdges.end(); if (hill) continue;
      for (auto &q : e.pts) if (q.z > Z0) im.disc((q.x - X0) / PX, (q.z - Z0) / PX, e.w / 2 / PX, 0x8a8c92); }
    for (auto &rows : all) for (auto &r : rows) im.disc((r.x - X0) / PX, (r.z - Z0) / PX, 2.2f, gradeCol(r.grade));
    for (auto &n : S.nodes) if (n.z > 236 && !n.edges.empty()) im.disc((n.x - X0) / PX, (n.z - Z0) / PX, 2.5f, 0xffffff);
    if (S.summit.y >= 0) im.disc((S.summit.x - X0) / PX, (S.summit.z - Z0) / PX, 4, 0xff40ff);
    im.save(pre + "_map.png");
  }
  fprintf(stderr, "HILL report written: %s_roads.txt, %s_map.png, %s_profile_N.png (%zu roads, %d kinds of fault flagged)\n", pre.c_str(), pre.c_str(), pre.c_str(), runs.size(), flagsAll);
}
