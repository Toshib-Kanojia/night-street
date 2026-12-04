// meshpack: reduces a film-quality Poly Haven glTF model (trees with millions of triangles, street props) to a
// game-ready mesh and writes it in the game's simple binary format (.nsm) with its textures as PNG.
//   meshpack <model folder> <out base path> --tris N [--leafkeep F] [--maxscale S] [--cardratio R]
//            [--node NAME|INDEX[,..]]  only these nodes (and what hangs below them)
//            [--prop]                  no leaf handling: everything is edge-collapsed, all of N
//            [--sharetex BASE]         textures are named BASE_m<material>.png and written once (variants, kit pieces)
//            [--texsize 512|1024]
//   meshpack --view <file.nsm> <out.png>      software-rendered front view of a packed mesh, for checking by eye
//   meshpack --list <model folder>            the nodes of a model (variant sheets hold several plants side by side)
// Opaque parts (trunks, branches, props) are welded and edge-collapsed with meshoptimizer. Cutout parts (leaf and
// needle cards) are split into islands; an evenly spread subset is kept and each kept island is enlarged about its
// own centre so the canopy keeps its density.
//
// .nsm, little-endian:
//   char magic[4] = "NSM1"; uint32 nVerts, nIdx, nSub; float bbox[6] (minx,miny,minz,maxx,maxy,maxz)
//   nSub x { uint32 firstIndex, indexCount, flags (bit0 = cutout); char tex[64] (albedo PNG next to the .nsm) }
//   nVerts x { float pos[3]; float nrm[3]; float uv[2]; }
//   nIdx x uint32
// Textures: <out>_<k>.png RGBA straight alpha (alpha = opacity for cutout, 255 otherwise); <out>_<k>_n.png holds
// R,G = tangent-space normal x,y (GL convention), B = roughness. UVs may leave 0..1 (bark tiles): sample with repeat.
//
// Build:  clang++ -std=c++17 -O2 -fobjc-arc -Ithird_party/meshoptimizer/src tools/meshpack.mm third_party/meshoptimizer/src/*.cpp -framework Foundation -framework ImageIO -framework CoreGraphics -framework UniformTypeIdentifiers -o build/meshpack
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <numeric>
#include <string>
#include <vector>
#include "meshoptimizer.h"

struct V { float p[3], n[3], uv[2]; };

// ---------------------------------------------------------------- images
struct Img { int w = 0, h = 0; bool alpha = false; std::vector<uint8_t> px; };   // RGBA, straight alpha

// Reads raw pixels. Images without alpha are drawn into an opaque bitmap (as plantbake does). Images with alpha are
// taken from the decoder's own buffer where possible, so CoreGraphics never gets the chance to premultiply them.
static Img loadImg(NSString *path) {
  Img t;
  CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], NULL);
  CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
  if (img) {
    t.w = int(CGImageGetWidth(img)); t.h = int(CGImageGetHeight(img));
    t.px.assign(size_t(t.w) * t.h * 4, 255);
    CGImageAlphaInfo ai = CGImageGetAlphaInfo(img);
    t.alpha = !(ai == kCGImageAlphaNone || ai == kCGImageAlphaNoneSkipFirst || ai == kCGImageAlphaNoneSkipLast);
    CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    bool done = false;
    if (t.alpha && CGImageGetBitsPerComponent(img) == 8 && CGImageGetBitsPerPixel(img) == 32 &&
        (CGImageGetBitmapInfo(img) & kCGBitmapByteOrderMask) <= kCGBitmapByteOrderDefault) {
      CFDataRef d = CGDataProviderCopyData(CGImageGetDataProvider(img));
      size_t bpr = CGImageGetBytesPerRow(img);
      if (d && size_t(CFDataGetLength(d)) >= bpr * (t.h - 1) + size_t(t.w) * 4) {
        const uint8_t *s = CFDataGetBytePtr(d);
        bool first = ai == kCGImageAlphaFirst || ai == kCGImageAlphaPremultipliedFirst;
        bool pre = ai == kCGImageAlphaPremultipliedFirst || ai == kCGImageAlphaPremultipliedLast;
        for (int y = 0; y < t.h; y++) for (int x = 0; x < t.w; x++) {
          const uint8_t *q = s + y * bpr + x * 4; uint8_t *o = &t.px[(size_t(y) * t.w + x) * 4];
          uint8_t a = first ? q[0] : q[3]; const uint8_t *c = first ? q + 1 : q;
          for (int k = 0; k < 3; k++) o[k] = pre && a ? uint8_t(std::min(255, c[k] * 255 / a)) : c[k];
          o[3] = a;
        }
        done = true;
      }
      if (d) CFRelease(d);
    }
    if (!done) {
      CGContextRef ctx = CGBitmapContextCreate(t.px.data(), t.w, t.h, 8, t.w * 4, cs, uint32_t(t.alpha ? kCGImageAlphaPremultipliedLast : kCGImageAlphaNoneSkipLast));
      if (t.alpha) memset(t.px.data(), 0, t.px.size());
      CGContextSetBlendMode(ctx, kCGBlendModeCopy);
      CGContextDrawImage(ctx, CGRectMake(0, 0, t.w, t.h), img);
      CGContextRelease(ctx);
      if (t.alpha) for (size_t k = 0; k < t.px.size(); k += 4) { uint8_t a = t.px[k + 3]; if (a && a < 255) for (int c = 0; c < 3; c++) t.px[k + c] = uint8_t(std::min(255, t.px[k + c] * 255 / a)); }
      else for (size_t k = 3; k < t.px.size(); k += 4) t.px[k] = 255;
    }
    CGColorSpaceRelease(cs); CGImageRelease(img);
  }
  if (src) CFRelease(src);
  return t;
}

static bool savePNG(NSString *path, const std::vector<uint8_t> &px, int w, int h) {
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGDataProviderRef dp = CGDataProviderCreateWithData(NULL, px.data(), px.size(), NULL);
  CGImageRef ci = CGImageCreate(w, h, 8, 32, w * 4, cs, uint32_t(kCGImageAlphaLast), dp, NULL, false, kCGRenderingIntentDefault);
  CGImageDestinationRef dst = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], (__bridge CFStringRef)UTTypePNG.identifier, 1, NULL);
  bool ok = false;
  if (dst && ci) { CGImageDestinationAddImage(dst, ci, NULL); ok = CGImageDestinationFinalize(dst); }
  if (dst) CFRelease(dst); if (ci) CGImageRelease(ci); CGDataProviderRelease(dp); CGColorSpaceRelease(cs);
  return ok;
}

static inline const uint8_t *texel(const Img &t, float u, float v) {
  int x = int((u - floorf(u)) * t.w), y = int((v - floorf(v)) * t.h);
  x = std::min(std::max(x, 0), t.w - 1); y = std::min(std::max(y, 0), t.h - 1);
  return &t.px[(size_t(y) * t.w + x) * 4];
}

// area-averaging resize (bilinear when enlarging)
static std::vector<uint8_t> resize(const std::vector<uint8_t> &s, int sw, int sh, int dw, int dh) {
  if (sw == dw && sh == dh) return s;
  std::vector<uint8_t> d(size_t(dw) * dh * 4);
  for (int y = 0; y < dh; y++) for (int x = 0; x < dw; x++) {
    float fx0 = float(x) * sw / dw, fx1 = float(x + 1) * sw / dw, fy0 = float(y) * sh / dh, fy1 = float(y + 1) * sh / dh;
    float acc[4] = {0, 0, 0, 0}, wsum = 0;
    if (sw > dw || sh > dh) {
      for (int yy = int(fy0); yy < std::min(sh, int(ceilf(fy1))); yy++) for (int xx = int(fx0); xx < std::min(sw, int(ceilf(fx1))); xx++) {
        float w = (std::min(fx1, float(xx + 1)) - std::max(fx0, float(xx))) * (std::min(fy1, float(yy + 1)) - std::max(fy0, float(yy)));
        if (w <= 0) continue;
        const uint8_t *q = &s[(size_t(yy) * sw + xx) * 4]; for (int k = 0; k < 4; k++) acc[k] += q[k] * w; wsum += w;
      }
    } else {
      float cx = (fx0 + fx1) / 2 - 0.5f, cy = (fy0 + fy1) / 2 - 0.5f; int x0 = int(floorf(cx)), y0 = int(floorf(cy)); float tx = cx - x0, ty = cy - y0;
      for (int j = 0; j < 2; j++) for (int i = 0; i < 2; i++) {
        int xx = std::min(std::max(x0 + i, 0), sw - 1), yy = std::min(std::max(y0 + j, 0), sh - 1); float w = (i ? tx : 1 - tx) * (j ? ty : 1 - ty);
        const uint8_t *q = &s[(size_t(yy) * sw + xx) * 4]; for (int k = 0; k < 4; k++) acc[k] += q[k] * w; wsum += w;
      }
    }
    for (int k = 0; k < 4; k++) d[(size_t(y) * dw + x) * 4 + k] = uint8_t(std::min(255.f, acc[k] / std::max(wsum, 1e-6f) + 0.5f));
  }
  return d;
}

// spreads colour from visible texels into fully transparent ones, so that smaller mip levels do not go dark at leaf edges
static void dilate(std::vector<uint8_t> &px, int w, int h) {
  std::vector<uint8_t> have(size_t(w) * h);
  size_t n = 0; double mean[3] = {0, 0, 0};
  for (size_t k = 0; k < have.size(); k++) if ((have[k] = px[k * 4 + 3] >= 24)) { n++; for (int c = 0; c < 3; c++) mean[c] += px[k * 4 + c]; }
  if (n == 0 || n == have.size()) return;
  for (int pass = 0; pass < 48; pass++) {
    std::vector<uint8_t> h2 = have; std::vector<uint8_t> src = px; bool any = false;
    for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
      size_t k = size_t(y) * w + x;
      if (have[k]) continue;
      int m = 0, c[3] = {0, 0, 0};
      for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
        int xx = (x + dx + w) % w, yy = (y + dy + h) % h; size_t q = size_t(yy) * w + xx;
        if (have[q]) { m++; for (int i = 0; i < 3; i++) c[i] += src[q * 4 + i]; }
      }
      if (m) { for (int i = 0; i < 3; i++) px[k * 4 + i] = uint8_t(c[i] / m); h2[k] = 1; any = true; }
    }
    have.swap(h2);
    if (!any) break;
  }
  for (size_t k = 0; k < have.size(); k++) if (!have[k]) for (int c = 0; c < 3; c++) px[k * 4 + c] = uint8_t(mean[c] / n);
}

// ---------------------------------------------------------------- small maths
struct M4 { double m[16]; };   // column-major, as in glTF
static M4 ident() { M4 r; for (int i = 0; i < 16; i++) r.m[i] = (i % 5 == 0); return r; }
static M4 mul(const M4 &a, const M4 &b) { M4 r; for (int c = 0; c < 4; c++) for (int rr = 0; rr < 4; rr++) { double s = 0; for (int k = 0; k < 4; k++) s += a.m[k * 4 + rr] * b.m[c * 4 + k]; r.m[c * 4 + rr] = s; } return r; }
static M4 nodeLocal(NSDictionary *n) {
  M4 r = ident();
  NSArray *mx = n[@"matrix"];
  if (mx.count == 16) { for (int i = 0; i < 16; i++) r.m[i] = [mx[i] doubleValue]; return r; }
  NSArray *t = n[@"translation"], *q = n[@"rotation"], *s = n[@"scale"];
  double x = q ? [q[0] doubleValue] : 0, y = q ? [q[1] doubleValue] : 0, z = q ? [q[2] doubleValue] : 0, w = q ? [q[3] doubleValue] : 1;
  double sx = s ? [s[0] doubleValue] : 1, sy = s ? [s[1] doubleValue] : 1, sz = s ? [s[2] doubleValue] : 1;
  r.m[0] = (1 - 2 * (y * y + z * z)) * sx; r.m[1] = (2 * (x * y + z * w)) * sx; r.m[2] = (2 * (x * z - y * w)) * sx;
  r.m[4] = (2 * (x * y - z * w)) * sy; r.m[5] = (1 - 2 * (x * x + z * z)) * sy; r.m[6] = (2 * (y * z + x * w)) * sy;
  r.m[8] = (2 * (x * z + y * w)) * sz; r.m[9] = (2 * (y * z - x * w)) * sz; r.m[10] = (1 - 2 * (x * x + y * y)) * sz;
  if (t) { r.m[12] = [t[0] doubleValue]; r.m[13] = [t[1] doubleValue]; r.m[14] = [t[2] doubleValue]; }
  return r;
}
static inline float triArea(const float *a, const float *b, const float *c) {
  float e1[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, e2[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
  float x = e1[1] * e2[2] - e1[2] * e2[1], y = e1[2] * e2[0] - e1[0] * e2[2], z = e1[0] * e2[1] - e1[1] * e2[0];
  return 0.5f * sqrtf(x * x + y * y + z * z);
}
struct Rng { uint32_t s; float next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s >> 8) * (1.f / 16777216.f); } };

// ---------------------------------------------------------------- mesh helpers
struct Mesh { std::vector<V> v; std::vector<uint32_t> idx; };

// merges vertices that agree in the first `bytes` of V (20 = position + uv is not contiguous, so a key array is built)
static void weld(Mesh &m, int mode) {   // 0: by position, 1: position + uv, 2: position + uv + normal
  if (m.idx.empty()) { m.v.clear(); return; }
  struct K { float p[3], uv[2], n[3]; };
  std::vector<K> key(m.v.size());
  for (size_t i = 0; i < m.v.size(); i++) { memcpy(key[i].p, m.v[i].p, 12); memcpy(key[i].uv, m.v[i].uv, 8); memcpy(key[i].n, m.v[i].n, 12); for (float &f : key[i].p) if (f == 0) f = 0; for (float &f : key[i].uv) if (f == 0) f = 0; }
  // generateVertexRemap compares whole elements of the given size: 20 bytes covers position + uv, 32 adds the normal
  std::vector<uint32_t> remap(m.v.size());
  size_t stride = sizeof(K), cmp = mode == 2 ? 32 : mode == 1 ? 20 : 12;
  std::vector<uint8_t> packed(m.v.size() * cmp);
  for (size_t i = 0; i < m.v.size(); i++) memcpy(&packed[i * cmp], &key[i], cmp);
  (void)stride;
  size_t nv = meshopt_generateVertexRemap(remap.data(), m.idx.data(), m.idx.size(), packed.data(), m.v.size(), cmp);
  std::vector<V> nvs(nv);
  meshopt_remapVertexBuffer(nvs.data(), m.v.data(), m.v.size(), sizeof(V), remap.data());
  std::vector<uint32_t> ni; ni.reserve(m.idx.size());
  for (size_t t = 0; t + 2 < m.idx.size(); t += 3) {
    uint32_t a = remap[m.idx[t]], b = remap[m.idx[t + 1]], c = remap[m.idx[t + 2]];
    if (a == b || b == c || a == c) continue;
    ni.push_back(a); ni.push_back(b); ni.push_back(c);
  }
  m.v.swap(nvs); m.idx.swap(ni);
}

// drops vertices no triangle uses
static void compact(Mesh &m) {
  std::vector<uint32_t> map(m.v.size(), UINT32_MAX); std::vector<V> nv; nv.reserve(m.idx.size());
  for (uint32_t &i : m.idx) { if (map[i] == UINT32_MAX) { map[i] = uint32_t(nv.size()); nv.push_back(m.v[i]); } i = map[i]; }
  m.v.swap(nv);
}

static void smoothNormals(Mesh &m) {
  std::vector<uint32_t> remap(m.v.size());
  std::vector<float> pos(m.v.size() * 3);
  for (size_t i = 0; i < m.v.size(); i++) memcpy(&pos[i * 3], m.v[i].p, 12);
  size_t np = meshopt_generateVertexRemap(remap.data(), nullptr, m.v.size(), pos.data(), m.v.size(), 12);
  std::vector<float> acc(np * 3, 0.f);
  for (size_t t = 0; t + 2 < m.idx.size(); t += 3) {
    const float *a = m.v[m.idx[t]].p, *b = m.v[m.idx[t + 1]].p, *c = m.v[m.idx[t + 2]].p;
    float e1[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, e2[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    float n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
    for (int k = 0; k < 3; k++) for (int q = 0; q < 3; q++) acc[remap[m.idx[t + k]] * 3 + q] += n[q];
  }
  for (size_t i = 0; i < m.v.size(); i++) {
    float *n = &acc[remap[i] * 3]; float l = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (l > 1e-12f) for (int q = 0; q < 3; q++) m.v[i].n[q] = n[q] / l;
  }
}

// ---------------------------------------------------------------- materials
struct Mat {
  std::string name, diff, nor, arm, alphaFile;   // file paths; empty when absent
  int alphaMode = 0;                             // 0 opaque, 1 mask, 2 blend
  int texCoord = 0; float off[2] = {0, 0}, scl[2] = {1, 1}, rot = 0; bool xform = false;
  float factor[4] = {1, 1, 1, 1};
  Mesh mesh;
  bool cutout = false, noAlpha = false;
};

// ---------------------------------------------------------------- foliage as clump cards
// When foliage has far more triangles than the budget, thinning it out leaves a bare tree however much the survivors
// are enlarged. Instead the foliage is cut into compact clumps; every clump becomes one or two flat cards, and a few
// representative clumps are drawn (from the real leaves) into an atlas the cards share.
static void jacobi3(double A[3][3], double E[3][3], double d[3]) {
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) E[i][j] = i == j;
  for (int sweep = 0; sweep < 24; sweep++) for (int p = 0; p < 2; p++) for (int q = p + 1; q < 3; q++) {
    if (fabs(A[p][q]) < 1e-18) continue;
    double th = 0.5 * atan2(2 * A[p][q], A[q][q] - A[p][p]), c = cos(th), s = sin(th);
    for (int k = 0; k < 3; k++) { double a = A[k][p], b = A[k][q]; A[k][p] = c * a - s * b; A[k][q] = s * a + c * b; }
    for (int k = 0; k < 3; k++) { double a = A[p][k], b = A[q][k]; A[p][k] = c * a - s * b; A[q][k] = s * a + c * b; }
    for (int k = 0; k < 3; k++) { double a = E[k][p], b = E[k][q]; E[k][p] = c * a - s * b; E[k][q] = s * a + c * b; }
  }
  for (int i = 0; i < 3; i++) d[i] = A[i][i];
}
struct Clump { uint32_t first, count; float c[3], ax[3][3], h[3], area; };
static void clumpCards(Mesh &m, size_t triBudget, const Img &tex, const Img *arm, int S, std::vector<uint8_t> &atlas, std::vector<uint8_t> &atlasN, size_t &nClumps) {
  size_t nt = m.idx.size() / 3;
  std::vector<float> cen(nt * 3), area(nt);
  double C[3] = {0, 0, 0}, Aall = 0;
  for (size_t t = 0; t < nt; t++) {
    const float *a = m.v[m.idx[t * 3]].p, *b = m.v[m.idx[t * 3 + 1]].p, *c = m.v[m.idx[t * 3 + 2]].p;
    for (int k = 0; k < 3; k++) cen[t * 3 + k] = (a[k] + b[k] + c[k]) / 3;
    area[t] = triArea(a, b, c); Aall += area[t]; for (int k = 0; k < 3; k++) C[k] += area[t] * cen[t * 3 + k];
  }
  for (int k = 0; k < 3; k++) C[k] /= std::max(Aall, 1e-12);
  std::vector<uint32_t> order(nt); std::vector<Clump> cl;
  size_t quadTarget = std::max<size_t>(1, triBudget / 2), K = std::max<size_t>(1, size_t(quadTarget / 1.5));
  for (int attempt = 0; attempt < 3; attempt++) {
    K = std::min(K, nt); cl.clear(); std::iota(order.begin(), order.end(), 0u);
    struct Job { size_t lo, hi, k; }; std::vector<Job> st{{0, nt, K}};
    while (!st.empty()) {
      Job j = st.back(); st.pop_back();
      if (j.k <= 1 || j.hi - j.lo <= 1) { Clump c; c.first = uint32_t(j.lo); c.count = uint32_t(j.hi - j.lo); cl.push_back(c); continue; }
      float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
      for (size_t i = j.lo; i < j.hi; i++) for (int k = 0; k < 3; k++) { float x = cen[order[i] * 3 + k]; lo[k] = std::min(lo[k], x); hi[k] = std::max(hi[k], x); }
      int ax = 0; for (int k = 1; k < 3; k++) if (hi[k] - lo[k] > hi[ax] - lo[ax]) ax = k;
      size_t kl = j.k / 2, mid = j.lo + (j.hi - j.lo) * kl / j.k;
      std::nth_element(order.begin() + j.lo, order.begin() + mid, order.begin() + j.hi, [&](uint32_t a, uint32_t b) { return cen[a * 3 + ax] < cen[b * 3 + ax]; });
      st.push_back({j.lo, mid, kl}); st.push_back({mid, j.hi, j.k - kl});
    }
    size_t quads = 0;
    for (Clump &c : cl) {
      double mean[3] = {0, 0, 0}, w = 0, cov[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
      for (uint32_t i = c.first; i < c.first + c.count; i++) { uint32_t t = order[i]; double a = area[t] + 1e-12; w += a; for (int k = 0; k < 3; k++) mean[k] += a * cen[t * 3 + k]; }
      for (int k = 0; k < 3; k++) mean[k] /= w;
      for (uint32_t i = c.first; i < c.first + c.count; i++) { uint32_t t = order[i]; double a = area[t] + 1e-12; for (int q = 0; q < 3; q++) { const float *p = m.v[m.idx[t * 3 + q]].p; double d[3] = {p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]}; for (int x = 0; x < 3; x++) for (int y = 0; y < 3; y++) cov[x][y] += a * d[x] * d[y]; } }
      double E[3][3], ev[3]; jacobi3(cov, E, ev);
      int o[3] = {0, 1, 2}; std::sort(o, o + 3, [&](int a, int b) { return ev[a] > ev[b]; });
      float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
      for (int k = 0; k < 3; k++) for (int x = 0; x < 3; x++) c.ax[k][x] = float(E[x][o[k]]);
      for (uint32_t i = c.first; i < c.first + c.count; i++) for (int q = 0; q < 3; q++) { const float *p = m.v[m.idx[order[i] * 3 + q]].p; for (int k = 0; k < 3; k++) { float x = p[0] * c.ax[k][0] + p[1] * c.ax[k][1] + p[2] * c.ax[k][2]; lo[k] = std::min(lo[k], x); hi[k] = std::max(hi[k], x); } }
      for (int x = 0; x < 3; x++) c.c[x] = 0;
      for (int k = 0; k < 3; k++) { c.h[k] = std::max((hi[k] - lo[k]) / 2, 1e-5f); for (int x = 0; x < 3; x++) c.c[x] += c.ax[k][x] * (lo[k] + hi[k]) / 2; }
      c.area = float(w);
      quads += c.h[2] > 0.35f * c.h[1] ? 2 : 1;
    }
    if (attempt == 2 || (quads <= quadTarget && quads * 100 >= quadTarget * 93) || K >= nt) break;
    K = std::max<size_t>(1, size_t(double(K) * quadTarget / quads * (attempt ? 0.97 : 1.0)));
  }
  nClumps = cl.size();
  // representatives: a spread of the fuller clumps is drawn, and those neither bare nor solid are kept (a solid cell
  // would show as a plain rectangle); the cell borders are frayed so no card ends in a straight line
  const int G = 4, cell = S / G, pad = 4, in = cell - 2 * pad, SS = 3, R = in * SS;
  std::vector<uint32_t> byArea(cl.size()); std::iota(byArea.begin(), byArea.end(), 0u);
  std::sort(byArea.begin(), byArea.end(), [&](uint32_t a, uint32_t b) { return cl[a].area != cl[b].area ? cl[a].area > cl[b].area : a < b; });
  size_t M = std::min<size_t>(G * G, cl.size()), NC = std::min<size_t>(64, cl.size());
  struct Cand { uint32_t clump; float cover; std::vector<uint8_t> px, rough; };
  std::vector<Cand> cands(NC);
  std::vector<float> zb(size_t(R) * R); std::vector<uint8_t> col(size_t(R) * R * 4);
  auto hash = [](int x, int y) { uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u; h = (h ^ (h >> 13)) * 1274126177u; return ((h ^ (h >> 16)) & 0xFFFF) / 65535.f; };
  for (size_t ci = 0; ci < NC; ci++) {
    Cand &cd = cands[ci]; cd.clump = byArea[size_t((0.02 + 0.68 * ci / NC) * (cl.size() - 1))];
    const Clump &c = cl[cd.clump]; std::fill(zb.begin(), zb.end(), -1e30f); std::fill(col.begin(), col.end(), 0);
    for (uint32_t i = c.first; i < c.first + c.count; i++) {
      uint32_t t = order[i]; float sx[3], sy[3], sz[3]; const V *v[3];
      for (int q = 0; q < 3; q++) { v[q] = &m.v[m.idx[t * 3 + q]]; float d[3] = {v[q]->p[0] - c.c[0], v[q]->p[1] - c.c[1], v[q]->p[2] - c.c[2]};
        sx[q] = (0.5f + 0.5f * (d[0] * c.ax[0][0] + d[1] * c.ax[0][1] + d[2] * c.ax[0][2]) / c.h[0]) * R; sy[q] = (0.5f - 0.5f * (d[0] * c.ax[1][0] + d[1] * c.ax[1][1] + d[2] * c.ax[1][2]) / c.h[1]) * R; sz[q] = (d[0] * c.ax[2][0] + d[1] * c.ax[2][1] + d[2] * c.ax[2][2]) / c.h[2]; }
      float ar = (sx[1] - sx[0]) * (sy[2] - sy[0]) - (sx[2] - sx[0]) * (sy[1] - sy[0]); if (fabsf(ar) < 1e-12f) continue;
      int x0 = std::max(0, int(floorf(std::min({sx[0], sx[1], sx[2]})))), x1 = std::min(R - 1, int(std::max({sx[0], sx[1], sx[2]}))), y0 = std::max(0, int(floorf(std::min({sy[0], sy[1], sy[2]})))), y1 = std::min(R - 1, int(std::max({sy[0], sy[1], sy[2]})));
      for (int py = y0; py <= y1; py++) for (int px = x0; px <= x1; px++) {
        float fx = px + 0.5f, fy = py + 0.5f;
        float w0 = ((sx[1] - fx) * (sy[2] - fy) - (sx[2] - fx) * (sy[1] - fy)) / ar, w1 = ((sx[2] - fx) * (sy[0] - fy) - (sx[0] - fx) * (sy[2] - fy)) / ar, w2 = 1 - w0 - w1;
        if (w0 < 0 || w1 < 0 || w2 < 0) continue;
        float z = w0 * sz[0] + w1 * sz[1] + w2 * sz[2]; size_t k = size_t(py) * R + px; if (z <= zb[k]) continue;
        float u = w0 * v[0]->uv[0] + w1 * v[1]->uv[0] + w2 * v[2]->uv[0], vv = w0 * v[0]->uv[1] + w1 * v[1]->uv[1] + w2 * v[2]->uv[1];
        const uint8_t *s = texel(tex, u, vv); if (s[3] < 128) continue;
        zb[k] = z; float sh = 0.72f + 0.28f * std::min(1.f, std::max(0.f, 0.5f + 0.5f * z));
        for (int q = 0; q < 3; q++) col[k * 4 + q] = uint8_t(s[q] * sh);
        col[k * 4 + 3] = arm && arm->w ? std::max<uint8_t>(1, texel(*arm, u, vv)[1]) : 160;
      }
    }
    cd.px.assign(size_t(in) * in * 4, 0); cd.rough.assign(size_t(in) * in, 160); double cov = 0;
    for (int y = 0; y < in; y++) for (int x = 0; x < in; x++) {
      int n = 0, acc[4] = {0, 0, 0, 0};
      for (int j = 0; j < SS; j++) for (int i = 0; i < SS; i++) { const uint8_t *s = &col[(size_t(y * SS + j) * R + x * SS + i) * 4]; if (s[3]) { n++; for (int q = 0; q < 4; q++) acc[q] += s[q]; } }
      if (!n) continue;
      size_t k = size_t(y) * in + x; float a = powf(float(n) / (SS * SS), 0.55f);
      float edge = float(std::min(std::min(x, in - 1 - x), std::min(y, in - 1 - y))) / (0.16f * in);
      if (edge < 1) { float nz = 0.6f * hash(x / 7, y / 7) + 0.4f * hash(x / 3 + 91, y / 3 + 17); a *= std::min(1.f, std::max(0.f, edge * 2.2f - nz * 1.2f)); }
      for (int q = 0; q < 3; q++) cd.px[k * 4 + q] = uint8_t(acc[q] / n);
      cd.px[k * 4 + 3] = uint8_t(255 * a); cd.rough[k] = uint8_t(acc[3] / n); cov += a >= 0.4f;
    }
    cd.cover = float(cov / (double(in) * in));
  }
  std::vector<uint32_t> pick(NC); std::iota(pick.begin(), pick.end(), 0u);
  std::sort(pick.begin(), pick.end(), [&](uint32_t a, uint32_t b) { float da = fabsf(cands[a].cover - 0.5f), db = fabsf(cands[b].cover - 0.5f); return da != db ? da < db : a < b; });
  std::vector<uint32_t> reps(M);
  atlas.assign(size_t(S) * S * 4, 0); atlasN.assign(size_t(S) * S * 4, 0);
  for (size_t k = 0; k < atlasN.size(); k += 4) { atlasN[k] = 128; atlasN[k + 1] = 128; atlasN[k + 2] = 160; atlasN[k + 3] = 255; }
  for (size_t ri = 0; ri < M; ri++) {
    const Cand &cd = cands[pick[ri]]; reps[ri] = cd.clump;
    int ox = int(ri % G) * cell + pad, oy = int(ri / G) * cell + pad;
    for (int y = 0; y < in; y++) for (int x = 0; x < in; x++) { size_t k = (size_t(oy + y) * S + ox + x) * 4, q = size_t(y) * in + x; memcpy(&atlas[k], &cd.px[q * 4], 4); atlasN[k + 2] = cd.rough[q]; }
  }
  dilate(atlas, S, S);
  // the cards
  Mesh out; Rng rng{0x1234567u};
  std::vector<float> repAsp(M); for (size_t i = 0; i < M; i++) repAsp[i] = logf(cl[reps[i]].h[0] / cl[reps[i]].h[1]);
  auto card = [&](const Clump &c, int a2) {
    float want = logf(c.h[0] / c.h[a2]); std::vector<size_t> cand(M); std::iota(cand.begin(), cand.end(), size_t(0));
    std::sort(cand.begin(), cand.end(), [&](size_t a, size_t b) { return fabsf(repAsp[a] - want) < fabsf(repAsp[b] - want); });
    size_t ri = cand[std::min<size_t>(M - 1, size_t(rng.next() * std::min<size_t>(4, M)))];
    float u0 = float(int(ri % G) * cell + pad) / S, v0 = float(int(ri / G) * cell + pad) / S, du = float(in) / S;
    bool fu = rng.next() < 0.5f, fv = a2 == 2 && rng.next() < 0.5f;
    uint32_t base = uint32_t(out.v.size());
    for (int q = 0; q < 4; q++) {
      float sx = (q == 1 || q == 2) ? 1.f : -1.f, sy = q >= 2 ? 1.f : -1.f; V v;
      for (int k = 0; k < 3; k++) v.p[k] = c.c[k] + sx * c.h[0] * c.ax[0][k] + sy * c.h[a2] * c.ax[a2][k];
      float n[3] = {v.p[0] - float(C[0]), v.p[1] - float(C[1]), v.p[2] - float(C[2])}, l = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
      for (int k = 0; k < 3; k++) v.n[k] = l > 1e-9f ? n[k] / l : (k == 1);
      float tu = sx * 0.5f + 0.5f, tv = 0.5f - sy * 0.5f; if (fu) tu = 1 - tu; if (fv) tv = 1 - tv;
      v.uv[0] = u0 + tu * du; v.uv[1] = v0 + tv * du; out.v.push_back(v);
    }
    for (uint32_t i : {0u, 1u, 2u, 0u, 2u, 3u}) out.idx.push_back(base + i);
  };
  for (const Clump &c : cl) { card(c, 1); if (c.h[2] > 0.35f * c.h[1]) card(c, 2); }
  m = std::move(out);
}

// ---------------------------------------------------------------- .nsm
struct SubRec { uint32_t first, count, flags; char tex[64]; };
struct Packed { std::vector<V> v; std::vector<uint32_t> idx; std::vector<SubRec> sub; float bbox[6]; };
static bool readNSM(const char *path, Packed &p) {
  FILE *f = fopen(path, "rb"); if (!f) return false;
  char mg[4]; uint32_t n[3];
  bool ok = fread(mg, 1, 4, f) == 4 && !memcmp(mg, "NSM1", 4) && fread(n, 4, 3, f) == 3 && fread(p.bbox, 4, 6, f) == 6;
  if (ok) { p.sub.resize(n[2]); p.v.resize(n[0]); p.idx.resize(n[1]);
    ok = fread(p.sub.data(), sizeof(SubRec), n[2], f) == n[2] && fread(p.v.data(), sizeof(V), n[0], f) == n[0] && fread(p.idx.data(), 4, n[1], f) == n[1]; }
  fclose(f); return ok;
}

// ---------------------------------------------------------------- viewer
static int viewMain(const char *nsm, const char *outPng) {
  Packed p; if (!readNSM(nsm, p)) { fprintf(stderr, "cannot read %s\n", nsm); return 1; }
  NSString *dir = [[NSString stringWithUTF8String:nsm] stringByDeletingLastPathComponent];
  std::vector<Img> tex(p.sub.size());
  for (size_t s = 0; s < p.sub.size(); s++) { char nm[65]; memcpy(nm, p.sub[s].tex, 64); nm[64] = 0; tex[s] = loadImg([dir stringByAppendingPathComponent:[NSString stringWithUTF8String:nm]]); }
  const int H = 768; float hgt = std::max(p.bbox[4] - p.bbox[1], 1e-4f), wid = std::max(p.bbox[3] - p.bbox[0], 1e-4f);
  float scale = (H - 16) / hgt; int W = int(wid * scale) + 16; if (W > 1536) { scale = (1536 - 16) / wid; W = 1536; } W = std::max(W, 256);
  std::vector<uint8_t> img(size_t(W) * H * 4); std::vector<float> zb(size_t(W) * H, -1e30f);
  for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) { uint8_t *o = &img[(size_t(y) * W + x) * 4]; o[0] = uint8_t(150 - y / 12); o[1] = uint8_t(165 - y / 12); o[2] = uint8_t(185 - y / 14); o[3] = 255; }
  const float L[3] = {0.42f, 0.78f, 0.46f};
  float cx = (p.bbox[0] + p.bbox[3]) / 2;
  for (size_t s = 0; s < p.sub.size(); s++) {
    const Img *tx = tex[s].w ? &tex[s] : nullptr; bool cut = p.sub[s].flags & 1;
    for (uint32_t t = p.sub[s].first; t + 2 < p.sub[s].first + p.sub[s].count; t += 3) {
      const V *v[3] = {&p.v[p.idx[t]], &p.v[p.idx[t + 1]], &p.v[p.idx[t + 2]]};
      float sx[3], sy[3], lam[3];
      for (int k = 0; k < 3; k++) { sx[k] = W * 0.5f + (v[k]->p[0] - cx) * scale; sy[k] = H - 8 - (v[k]->p[1] - p.bbox[1]) * scale; lam[k] = fabsf(v[k]->n[0] * L[0] + v[k]->n[1] * L[1] + v[k]->n[2] * L[2]); }
      float area = (sx[1] - sx[0]) * (sy[2] - sy[0]) - (sx[2] - sx[0]) * (sy[1] - sy[0]);
      if (fabsf(area) < 1e-9f) continue;
      int x0 = std::max(0, int(floorf(std::min({sx[0], sx[1], sx[2]})))), x1 = std::min(W - 1, int(std::max({sx[0], sx[1], sx[2]})));
      int y0 = std::max(0, int(floorf(std::min({sy[0], sy[1], sy[2]})))), y1 = std::min(H - 1, int(std::max({sy[0], sy[1], sy[2]})));
      for (int py = y0; py <= y1; py++) for (int px = x0; px <= x1; px++) {
        float fx = px + 0.5f, fy = py + 0.5f;
        float w0 = ((sx[1] - fx) * (sy[2] - fy) - (sx[2] - fx) * (sy[1] - fy)) / area, w1 = ((sx[2] - fx) * (sy[0] - fy) - (sx[0] - fx) * (sy[2] - fy)) / area, w2 = 1 - w0 - w1;
        if (w0 < 0 || w1 < 0 || w2 < 0) continue;
        float z = w0 * v[0]->p[2] + w1 * v[1]->p[2] + w2 * v[2]->p[2]; size_t k = size_t(py) * W + px;
        if (z <= zb[k]) continue;
        uint8_t c[4] = {150, 150, 150, 255};
        if (tx) memcpy(c, texel(*tx, w0 * v[0]->uv[0] + w1 * v[1]->uv[0] + w2 * v[2]->uv[0], w0 * v[0]->uv[1] + w1 * v[1]->uv[1] + w2 * v[2]->uv[1]), 4);
        if (cut && c[3] < 102) continue;
        zb[k] = z; float sh = 0.35f + 0.75f * (w0 * lam[0] + w1 * lam[1] + w2 * lam[2]);
        for (int q = 0; q < 3; q++) img[k * 4 + q] = uint8_t(std::min(255.f, c[q] * sh));
      }
    }
  }
  [[NSFileManager defaultManager] createDirectoryAtPath:[[NSString stringWithUTF8String:outPng] stringByDeletingLastPathComponent] withIntermediateDirectories:YES attributes:nil error:nil];
  return savePNG([NSString stringWithUTF8String:outPng], img, W, H) ? 0 : 1;
}

// ---------------------------------------------------------------- glTF
struct Model {
  NSDictionary *g = nil; NSString *dir = nil; NSArray *accs = nil, *views = nil, *nodes = nil, *meshes = nil;
  std::vector<NSData *> bufs;
  struct Acc { const uint8_t *p = nullptr; size_t stride = 0, count = 0; int comp = 0; bool norm = false; };
  Acc acc(id idx, int ncomp) {
    Acc a; if (!idx) return a;
    NSDictionary *d = accs[[idx intValue]]; if (!d[@"bufferView"]) return a;
    NSDictionary *v = views[[d[@"bufferView"] intValue]];
    a.comp = [d[@"componentType"] intValue]; a.count = [d[@"count"] unsignedLongValue]; a.norm = [d[@"normalized"] boolValue];
    size_t cs = a.comp == 5126 || a.comp == 5125 ? 4 : a.comp == 5123 || a.comp == 5122 ? 2 : 1, elem = cs * ncomp;
    a.stride = v[@"byteStride"] ? [v[@"byteStride"] unsignedLongValue] : elem;
    size_t bi = [v[@"buffer"] unsignedLongValue]; if (bi >= bufs.size() || !bufs[bi]) { a.count = 0; return a; }
    size_t off = [v[@"byteOffset"] unsignedLongValue] + [d[@"byteOffset"] unsignedLongValue], BN = bufs[bi].length;
    if (off > BN || a.count == 0 || off + (a.count - 1) * a.stride + elem > BN) { a.count = 0; return a; }
    a.p = (const uint8_t *)bufs[bi].bytes + off; return a;
  }
  bool open(NSString *folder) {
    dir = folder;
    NSString *file = nil;
    for (NSString *f in [[[NSFileManager defaultManager] contentsOfDirectoryAtPath:folder error:nil] sortedArrayUsingSelector:@selector(compare:)]) if ([f.pathExtension.lowercaseString isEqualToString:@"gltf"]) { file = f; break; }
    NSData *jd = file ? [NSData dataWithContentsOfFile:[folder stringByAppendingPathComponent:file]] : nil;
    g = jd ? [NSJSONSerialization JSONObjectWithData:jd options:0 error:nil] : nil;
    if (![g isKindOfClass:[NSDictionary class]]) return false;
    accs = g[@"accessors"]; views = g[@"bufferViews"]; nodes = g[@"nodes"]; meshes = g[@"meshes"];
    for (NSDictionary *b in g[@"buffers"]) {
      NSString *uri = b[@"uri"]; NSData *d = nil;
      if (uri && ![uri hasPrefix:@"data:"]) d = [NSData dataWithContentsOfFile:[folder stringByAppendingPathComponent:[uri stringByRemovingPercentEncoding]] options:NSDataReadingMappedIfSafe error:nil];
      if (!d) fprintf(stderr, "cannot read buffer %s\n", uri.UTF8String ?: "(embedded)");
      bufs.push_back(d);
    }
    return true;
  }
  // every (node, world matrix) below the chosen roots that carries a mesh
  void collect(int n, const M4 &parent, std::vector<std::pair<int, M4>> &out, int depth = 0) {
    if (n < 0 || n >= int(nodes.count) || depth > 64) return;
    NSDictionary *nd = nodes[n]; M4 w = mul(parent, nodeLocal(nd));
    if (nd[@"mesh"]) out.push_back({n, w});
    for (NSNumber *c in nd[@"children"]) collect(c.intValue, w, out, depth + 1);
  }
  std::vector<int> roots() {
    std::vector<int> r; NSArray *scenes = g[@"scenes"];
    if (scenes.count) { NSDictionary *sc = scenes[std::min<NSUInteger>(scenes.count - 1, [g[@"scene"] unsignedIntegerValue])]; for (NSNumber *n in sc[@"nodes"]) r.push_back(n.intValue); }
    else for (NSUInteger i = 0; i < nodes.count; i++) r.push_back(int(i));
    return r;
  }
  size_t primTris(NSDictionary *pr) {
    if (pr[@"mode"] && [pr[@"mode"] intValue] != 4) return 0;
    id ix = pr[@"indices"]; id px = pr[@"attributes"][@"POSITION"]; if (!px) return 0;
    return [accs[[(ix ?: px) intValue]][@"count"] unsignedLongValue] / 3;
  }
};

static int listMain(const char *folder) {
  Model md; if (!md.open([NSString stringWithUTF8String:folder])) { fprintf(stderr, "cannot read the model\n"); return 1; }
  for (int r : md.roots()) {
    std::vector<std::pair<int, M4>> ns; md.collect(r, ident(), ns);
    size_t tris = 0; float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    for (auto &nw : ns) for (NSDictionary *pr in md.meshes[[md.nodes[nw.first][@"mesh"] intValue]][@"primitives"]) {
      tris += md.primTris(pr);
      Model::Acc P = md.acc(pr[@"attributes"][@"POSITION"], 3);
      for (size_t i = 0; i < P.count; i += std::max<size_t>(1, P.count / 20000)) { float v[3]; memcpy(v, P.p + i * P.stride, 12); const double *m = nw.second.m;
        for (int k = 0; k < 3; k++) { float w = float(m[k] * v[0] + m[4 + k] * v[1] + m[8 + k] * v[2] + m[12 + k]); lo[k] = std::min(lo[k], w); hi[k] = std::max(hi[k], w); } }
    }
    if (tris) printf("%d\t%s\t%zu\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\n", r, [md.nodes[r][@"name"] UTF8String] ?: "", tris, lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
  }
  return 0;
}

// ---------------------------------------------------------------- main
int main(int argc, const char *argv[]) {
  @autoreleasepool {
    if (argc >= 4 && !strcmp(argv[1], "--view")) return viewMain(argv[2], argv[3]);
    if (argc >= 3 && !strcmp(argv[1], "--list")) return listMain(argv[2]);
    if (argc < 3) { fprintf(stderr, "usage: meshpack <model folder> <out base> --tris N [--leafkeep F] [--maxscale S] [--node NAME|INDEX]\n       meshpack --view <file.nsm> <out.png>\n       meshpack --list <model folder>\n"); return 2; }
    NSString *dir = [NSString stringWithUTF8String:argv[1]], *out = [NSString stringWithUTF8String:argv[2]];
    size_t N = 3000; float leafKeep = 0.6f, maxScale = 2.5f, cardRatio = 4.f; const char *nodeSel = nullptr, *shareTex = nullptr; bool prop = false; int texSize = 0;
    for (int i = 3; i < argc; i++) if (!strcmp(argv[i], "--prop")) { prop = true; for (int j = i; j + 1 < argc; j++) argv[j] = argv[j + 1]; argc--; break; }
    for (int i = 3; i + 1 < argc; i += 2) {
      if (!strcmp(argv[i], "--tris")) N = size_t(atol(argv[i + 1]));
      else if (!strcmp(argv[i], "--leafkeep")) leafKeep = float(atof(argv[i + 1]));
      else if (!strcmp(argv[i], "--maxscale")) maxScale = float(atof(argv[i + 1]));
      else if (!strcmp(argv[i], "--cardratio")) cardRatio = float(atof(argv[i + 1]));
      else if (!strcmp(argv[i], "--sharetex")) shareTex = argv[i + 1];
      else if (!strcmp(argv[i], "--texsize")) texSize = atoi(argv[i + 1]);
      else if (!strcmp(argv[i], "--node")) nodeSel = argv[i + 1];
    }
    const char *nameC = [[out lastPathComponent] UTF8String];
    Model md; if (!md.open(dir)) { fprintf(stderr, "%s: cannot read the model\n", nameC); return 1; }
    NSArray *gmats = md.g[@"materials"], *texs = md.g[@"textures"], *imgs = md.g[@"images"];
    NSFileManager *fm = [NSFileManager defaultManager];

    // --- materials
    std::vector<Mat> mats(gmats.count + 1);   // the last one stands for "no material"
    auto texPath = [&](NSDictionary *ref) -> std::string {
      if (!ref || !ref[@"index"]) return "";
      NSDictionary *t = texs[[ref[@"index"] intValue]]; if (!t[@"source"]) return "";
      NSString *uri = imgs[[t[@"source"] intValue]][@"uri"]; if (!uri || [uri hasPrefix:@"data:"]) return "";
      NSString *p = [dir stringByAppendingPathComponent:[uri stringByRemovingPercentEncoding]];
      return [fm fileExistsAtPath:p] ? std::string(p.UTF8String) : "";
    };
    for (NSUInteger m = 0; m < gmats.count; m++) {
      NSDictionary *gm = gmats[m], *pbr = gm[@"pbrMetallicRoughness"], *bt = pbr[@"baseColorTexture"]; Mat &M = mats[m];
      M.name = [gm[@"name"] UTF8String] ?: "";
      NSString *am = gm[@"alphaMode"]; M.alphaMode = [am isEqualToString:@"MASK"] ? 1 : [am isEqualToString:@"BLEND"] ? 2 : 0;
      M.diff = texPath(bt); M.nor = texPath(gm[@"normalTexture"]); M.arm = texPath(pbr[@"metallicRoughnessTexture"]);
      NSArray *bf = pbr[@"baseColorFactor"]; if (bf.count == 4) for (int k = 0; k < 4; k++) M.factor[k] = [bf[k] floatValue];
      if (bt) {
        M.texCoord = [bt[@"texCoord"] intValue];
        NSDictionary *xf = bt[@"extensions"][@"KHR_texture_transform"];
        if (xf) { M.xform = true; NSArray *o = xf[@"offset"], *s = xf[@"scale"]; if (o) { M.off[0] = [o[0] floatValue]; M.off[1] = [o[1] floatValue]; } if (s) { M.scl[0] = [s[0] floatValue]; M.scl[1] = [s[1] floatValue]; } M.rot = [xf[@"rotation"] floatValue]; if (xf[@"texCoord"]) M.texCoord = [xf[@"texCoord"] intValue]; }
      }
      // a separate opacity map lying next to the base colour (Poly Haven ships it outside the glTF)
      if (!M.diff.empty()) {
        NSString *d = [NSString stringWithUTF8String:M.diff.c_str()], *base = d.lastPathComponent, *folder = d.stringByDeletingLastPathComponent;
        for (NSString *from in @[@"_diff_", @"_diffuse_", @"_col_", @"_color_"]) {
          NSRange r = [base rangeOfString:from options:NSCaseInsensitiveSearch]; if (r.location == NSNotFound) continue;
          for (NSString *to in @[@"_alpha_", @"_opacity_"]) for (NSString *ext in @[@"jpg", @"png"]) {
            NSString *cand = [folder stringByAppendingPathComponent:[[[base stringByReplacingCharactersInRange:r withString:to] stringByDeletingPathExtension] stringByAppendingPathExtension:ext]];
            if (M.alphaFile.empty() && [fm fileExistsAtPath:cand]) M.alphaFile = cand.UTF8String;
          }
        }
      }
    }

    // --- geometry, with node transforms applied, gathered per material
    std::vector<std::pair<int, M4>> ns;
    if (nodeSel) {
      for (NSString *one in [[NSString stringWithUTF8String:nodeSel] componentsSeparatedByString:@","]) {
        int pick = -1; char *end = nullptr; long li = strtol(one.UTF8String, &end, 10);
        for (NSUInteger i = 0; i < md.nodes.count && pick < 0; i++) if ([md.nodes[i][@"name"] isEqualToString:one]) pick = int(i);
        if (pick < 0 && end && !*end) pick = int(li);
        if (pick < 0 || pick >= int(md.nodes.count)) { fprintf(stderr, "%s: no node %s\n", nameC, one.UTF8String); return 1; }
        md.collect(pick, ident(), ns);
      }
    } else for (int r : md.roots()) md.collect(r, ident(), ns);
    size_t inTris = 0;
    for (auto &nw : ns) {
      const double *m = nw.second.m;
      // normals go through the cofactor matrix (inverse transpose up to scale)
      double c[9] = {m[5] * m[10] - m[6] * m[9], m[6] * m[8] - m[4] * m[10], m[4] * m[9] - m[5] * m[8],
                     m[2] * m[9] - m[1] * m[10], m[0] * m[10] - m[2] * m[8], m[1] * m[8] - m[0] * m[9],
                     m[1] * m[6] - m[2] * m[5], m[2] * m[4] - m[0] * m[6], m[0] * m[5] - m[1] * m[4]};
      double det = m[0] * c[0] + m[1] * c[1] + m[2] * c[2];
      for (NSDictionary *pr in md.meshes[[md.nodes[nw.first][@"mesh"] intValue]][@"primitives"]) {
        if (pr[@"mode"] && [pr[@"mode"] intValue] != 4) continue;
        int mi = pr[@"material"] ? [pr[@"material"] intValue] : int(gmats.count); if (mi < 0 || mi > int(gmats.count)) mi = int(gmats.count);
        Mat &M = mats[size_t(mi)]; NSDictionary *at = pr[@"attributes"];
        Model::Acc P = md.acc(at[@"POSITION"], 3), Nn = md.acc(at[@"NORMAL"], 3), T = md.acc(at[[NSString stringWithFormat:@"TEXCOORD_%d", M.texCoord]], 2), I = md.acc(pr[@"indices"], 1);
        if (!T.count) T = md.acc(at[@"TEXCOORD_0"], 2);
        if (!P.count || P.comp != 5126) continue;
        uint32_t base = uint32_t(M.mesh.v.size()); M.mesh.v.resize(base + P.count);
        float cr = cosf(M.rot), sr = sinf(M.rot);
        for (size_t i = 0; i < P.count; i++) {
          V &v = M.mesh.v[base + i]; float p[3], n[3] = {0, 1, 0}, uv[2] = {0, 0};
          memcpy(p, P.p + i * P.stride, 12);
          if (Nn.count > i && Nn.comp == 5126) memcpy(n, Nn.p + i * Nn.stride, 12);
          if (T.count > i) {
            const uint8_t *q = T.p + i * T.stride;
            if (T.comp == 5126) memcpy(uv, q, 8);
            else if (T.comp == 5123) { uint16_t s[2]; memcpy(s, q, 4); uv[0] = s[0] / 65535.f; uv[1] = s[1] / 65535.f; }
            else if (T.comp == 5121) { uv[0] = q[0] / 255.f; uv[1] = q[1] / 255.f; }
          }
          for (int k = 0; k < 3; k++) v.p[k] = float(m[k] * p[0] + m[4 + k] * p[1] + m[8 + k] * p[2] + m[12 + k]);
          double nn[3]; for (int k = 0; k < 3; k++) nn[k] = (c[k] * n[0] + c[3 + k] * n[1] + c[6 + k] * n[2]) * (det < 0 ? -1 : 1);
          double l = sqrt(nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2]); for (int k = 0; k < 3; k++) v.n[k] = l > 1e-20 ? float(nn[k] / l) : (k == 1);
          if (M.xform) { float x = uv[0] * M.scl[0], y = uv[1] * M.scl[1]; uv[0] = cr * x + sr * y + M.off[0]; uv[1] = -sr * x + cr * y + M.off[1]; }
          v.uv[0] = uv[0]; v.uv[1] = uv[1];
        }
        size_t n = I.count ? I.count : P.count; size_t at0 = M.mesh.idx.size(); M.mesh.idx.reserve(at0 + n);
        for (size_t t = 0; t + 2 < n; t += 3) {
          uint32_t id[3];
          for (int k = 0; k < 3; k++) { size_t j = t + k; if (I.count) { if (I.comp == 5125) memcpy(&id[k], I.p + j * I.stride, 4); else if (I.comp == 5123) { uint16_t s; memcpy(&s, I.p + j * I.stride, 2); id[k] = s; } else id[k] = I.p[j * I.stride]; } else id[k] = uint32_t(j); }
          if (id[0] >= P.count || id[1] >= P.count || id[2] >= P.count) continue;
          if (det < 0) std::swap(id[1], id[2]);
          for (int k = 0; k < 3; k++) M.mesh.idx.push_back(base + id[k]);
          inTris++;
        }
      }
    }
    if (!inTris) { fprintf(stderr, "%s: no triangles\n", nameC); return 1; }

    // --- which materials are cutout: look at the opacity actually used by the triangles
    std::string notes;
    std::map<std::string, Img> imgCache;
    auto getImg = [&](const std::string &p) -> const Img & { auto it = imgCache.find(p); if (it == imgCache.end()) it = imgCache.emplace(p, loadImg([NSString stringWithUTF8String:p.c_str()])).first; return it->second; };
    for (Mat &M : mats) {
      if (M.mesh.idx.empty()) continue;
      const Img *A = nullptr; int ch = 3;
      if (!M.alphaFile.empty()) { A = &getImg(M.alphaFile); ch = 0; }
      else if (!M.diff.empty() && getImg(M.diff).alpha) A = &getImg(M.diff);
      float frac = 0, soft = 0;
      if (A && A->w) {
        Rng r{0x9E3779B9u}; size_t nt = M.mesh.idx.size() / 3, step = std::max<size_t>(1, nt / 50000), hit = 0, tot = 0, mid = 0;
        for (size_t t = 0; t < nt; t += step) for (int s = 0; s < 4; s++) {
          float a = r.next(), b = r.next(); if (a + b > 1) { a = 1 - a; b = 1 - b; }
          const V &v0 = M.mesh.v[M.mesh.idx[t * 3]], &v1 = M.mesh.v[M.mesh.idx[t * 3 + 1]], &v2 = M.mesh.v[M.mesh.idx[t * 3 + 2]];
          float u = v0.uv[0] + a * (v1.uv[0] - v0.uv[0]) + b * (v2.uv[0] - v0.uv[0]), v = v0.uv[1] + a * (v1.uv[1] - v0.uv[1]) + b * (v2.uv[1] - v0.uv[1]);
          uint8_t al = texel(*A, u, v)[ch]; hit += al < 128; mid += al > 40 && al < 215; tot++;
        }
        frac = tot ? float(hit) / tot : 0; soft = tot ? float(mid) / tot : 0;
      }
      if (M.alphaMode != 0) { M.cutout = true; if (!A || !A->w) { M.noAlpha = true; notes += " [" + M.name + (prop ? ": blend material without opacity map (glass?), kept opaque]" : ": alpha-mode material but no opacity data: UNUSABLE for cutout]"); } else if (prop && (frac > 0.85f || (soft > 0.3f && [[NSString stringWithUTF8String:M.name.c_str()].lowercaseString containsString:@"glass"]))) { M.cutout = false; notes += " [" + M.name + ": glass (soft or fully transparent opacity), kept opaque]"; } else if (prop) { char b[64]; snprintf(b, sizeof b, ": cutout, %.0f%% see-through]", frac * 100); notes += " [" + M.name + b; } }
      else if (frac > 0.03f) M.cutout = true;
      if (!M.cutout) M.alphaFile.clear();
    }

    // --- merge materials that end up with the same picture
    struct Group { Mesh mesh; bool cutout; const Mat *mat; std::vector<uint8_t> atlas, atlasN; bool leaf = false; int matIndex = 0; };
    std::vector<Group> groups; std::map<std::string, size_t> gkey;
    for (Mat &M : mats) {
      if (M.mesh.idx.empty()) continue;
      char fb[96]; snprintf(fb, sizeof fb, "|%d|%.3f,%.3f,%.3f", int(M.cutout), M.factor[0], M.factor[1], M.factor[2]);
      std::string key = (M.diff.empty() ? "#" + M.name : M.diff) + fb;
      auto it = gkey.find(key);
      if (it == gkey.end()) { gkey[key] = groups.size(); groups.push_back({std::move(M.mesh), M.cutout, &M, {}, {}, M.cutout && !prop, int(&M - mats.data())}); }
      else { Mesh &d = groups[it->second].mesh; uint32_t base = uint32_t(d.v.size()); d.v.insert(d.v.end(), M.mesh.v.begin(), M.mesh.v.end()); for (uint32_t i : M.mesh.idx) d.idx.push_back(base + i); M.mesh = Mesh(); }
    }
    std::stable_sort(groups.begin(), groups.end(), [](const Group &a, const Group &b) { return a.cutout < b.cutout; });

    size_t opaqueIn = 0, cutIn = 0;
    for (Group &g : groups) { weld(g.mesh, g.leaf ? 1 : 2); (g.leaf ? cutIn : opaqueIn) += g.mesh.idx.size() / 3; }
    size_t cutBudget = cutIn ? (opaqueIn ? size_t(N * leafKeep) : N) : 0, opBudget = cutIn ? N - cutBudget : N;
    if (opaqueIn < opBudget) { cutBudget += opBudget - opaqueIn; opBudget = opaqueIn; }
    if (cutIn < cutBudget) { opBudget += cutBudget - cutIn; cutBudget = cutIn; }

    // --- opaque: one edge-collapse over all opaque groups, so the triangles go where the shape needs them. The error
    // bound is searched for. Parts too small for the bound are dropped whole instead of being squashed into slivers:
    // on plants a part's size is its thickness (2 x volume / area, the radius of a branch), on props its extent.
    if (opaqueIn > opBudget) {
      std::vector<V> ov; std::vector<uint32_t> oi, og, best; size_t stuckAt = 0; std::vector<std::vector<uint32_t>> wedges; bool byPosition = false; float lastErr = 0;
      const size_t okTris = opBudget + opBudget / 16;
      auto attempt = [&](bool positionsOnly) {
        ov.clear(); oi.clear(); og.clear(); best.clear(); wedges.clear(); byPosition = positionsOnly;
        for (size_t gi = 0; gi < groups.size(); gi++) {
          Group &g = groups[gi]; if (g.leaf) continue;
          uint32_t base = uint32_t(ov.size());
          if (!positionsOnly) { ov.insert(ov.end(), g.mesh.v.begin(), g.mesh.v.end()); og.insert(og.end(), g.mesh.v.size(), uint32_t(gi)); for (uint32_t i : g.mesh.idx) oi.push_back(base + i); continue; }
          // one vertex per position; the vertices it stands for (one per uv/normal seam side) are remembered so the right one can be put back afterwards
          std::vector<float> pos(g.mesh.v.size() * 3); for (size_t i = 0; i < g.mesh.v.size(); i++) memcpy(&pos[i * 3], g.mesh.v[i].p, 12);
          std::vector<uint32_t> rm(g.mesh.v.size()); size_t np = meshopt_generateVertexRemap(rm.data(), nullptr, g.mesh.v.size(), pos.data(), g.mesh.v.size(), 12);
          ov.resize(base + np); og.insert(og.end(), np, uint32_t(gi)); wedges.resize(base + np);
          for (size_t i = g.mesh.v.size(); i-- > 0;) ov[base + rm[i]] = g.mesh.v[i];
          for (size_t i = 0; i < g.mesh.v.size(); i++) if (wedges[base + rm[i]].size() < 6) wedges[base + rm[i]].push_back(uint32_t(i));
          for (size_t t = 0; t + 2 < g.mesh.idx.size(); t += 3) { uint32_t a = rm[g.mesh.idx[t]], b = rm[g.mesh.idx[t + 1]], c = rm[g.mesh.idx[t + 2]]; if (a != b && b != c && a != c) { oi.push_back(base + a); oi.push_back(base + b); oi.push_back(base + c); } }
        }
        std::vector<uint32_t> dst(oi.size()); float err = 0, lo3[3] = {1e30f, 1e30f, 1e30f}, hi3[3] = {-1e30f, -1e30f, -1e30f};
        for (const V &v : ov) for (int k = 0; k < 3; k++) { lo3[k] = std::min(lo3[k], v.p[k]); hi3[k] = std::max(hi3[k], v.p[k]); }
        float extent = std::max({hi3[0] - lo3[0], hi3[1] - lo3[1], hi3[2] - lo3[2]});
        if (cutIn && oi.size() / 3 > 200000 && opBudget * 20 < oi.size() / 3) { size_t n = meshopt_simplify(dst.data(), oi.data(), oi.size(), ov[0].p, ov.size(), sizeof(V), opBudget * 3, 0.0015f, meshopt_SimplifyPrune, &err); if (n >= opBudget * 3) oi.assign(dst.begin(), dst.begin() + n); }
        // connected parts and their thickness
        std::vector<uint32_t> prem(ov.size()), triComp(oi.size() / 3); std::vector<float> thick; std::function<void(bool)> setCrumbs;
        {
          std::vector<float> pos(ov.size() * 3); for (size_t i = 0; i < ov.size(); i++) memcpy(&pos[i * 3], ov[i].p, 12);
          size_t np = meshopt_generateVertexRemap(prem.data(), nullptr, ov.size(), pos.data(), ov.size(), 12);
          std::vector<uint32_t> par(np); std::iota(par.begin(), par.end(), 0u);
          auto find = [&](uint32_t x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; };
          for (size_t t = 0; t + 2 < oi.size(); t += 3) { uint32_t a = find(prem[oi[t]]), b = find(prem[oi[t + 1]]), c = find(prem[oi[t + 2]]); par[b] = a; par[c] = a; }
          std::vector<uint32_t> id(np, UINT32_MAX); std::vector<double> vol, area; std::vector<uint32_t> org; std::vector<float> clo, chi;
          for (size_t t = 0; t + 2 < oi.size(); t += 3) {
            uint32_t r = find(prem[oi[t]]); if (id[r] == UINT32_MAX) { id[r] = uint32_t(vol.size()); vol.push_back(0); area.push_back(0); org.push_back(oi[t]); clo.insert(clo.end(), 3, 1e30f); chi.insert(chi.end(), 3, -1e30f); }
            uint32_t c = id[r]; triComp[t / 3] = c; const float *o = ov[org[c]].p, *p0 = ov[oi[t]].p, *p1 = ov[oi[t + 1]].p, *p2 = ov[oi[t + 2]].p;
            double a[3], b[3], d[3]; for (int k = 0; k < 3; k++) { a[k] = p0[k] - o[k]; b[k] = p1[k] - o[k]; d[k] = p2[k] - o[k]; }
            vol[c] += (a[0] * (b[1] * d[2] - b[2] * d[1]) + a[1] * (b[2] * d[0] - b[0] * d[2]) + a[2] * (b[0] * d[1] - b[1] * d[0])) / 6; area[c] += triArea(p0, p1, p2);
            for (const float *q : {p0, p1, p2}) for (int k = 0; k < 3; k++) { clo[c * 3 + k] = std::min(clo[c * 3 + k], q[k]); chi[c * 3 + k] = std::max(chi[c * 3 + k], q[k]); }
          }
          // keep the parts with the most wood first, as many as the budget can give a round cross-section to
          thick.resize(vol.size()); std::vector<uint32_t> ord(vol.size()), tc(vol.size(), 0); std::iota(ord.begin(), ord.end(), 0u);
          for (uint32_t c : triComp) tc[c]++;
          std::sort(ord.begin(), ord.end(), [&](uint32_t x, uint32_t y) { return fabs(vol[x]) != fabs(vol[y]) ? fabs(vol[x]) > fabs(vol[y]) : x < y; });
          double cost = 0; size_t kept = 0;
          if (!cutIn) {   // props: only crumbs under 6 cm go (chain links, screws), and only if they are a minor part of the model
            float md = sqrtf((hi3[0] - lo3[0]) * (hi3[0] - lo3[0]) + (hi3[1] - lo3[1]) * (hi3[1] - lo3[1]) + (hi3[2] - lo3[2]) * (hi3[2] - lo3[2]));
            std::vector<float> diag(vol.size());
            for (size_t c = 0; c < vol.size(); c++) { float d[3] = {chi[c * 3] - clo[c * 3], chi[c * 3 + 1] - clo[c * 3 + 1], chi[c * 3 + 2] - clo[c * 3 + 2]}; diag[c] = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]); }
            std::sort(ord.begin(), ord.end(), [&](uint32_t x, uint32_t y) { return diag[x] != diag[y] ? diag[x] < diag[y] : x < y; });
            setCrumbs = [&, diag, ord, tc, md](bool more) {
              size_t gone = 0; std::fill(thick.begin(), thick.end(), 1.f);
              for (uint32_t c : ord) { if (diag[c] >= (more ? 0.1f * md : std::min(0.05f * md, 0.06f)) || (gone + tc[c]) * 5 > oi.size() / 3 * 2 || oi.size() / 3 - gone - tc[c] < opBudget) break; thick[c] = 0; gone += tc[c]; }
              if (getenv("MP_DEBUG")) fprintf(stderr, "  %zu parts, crumbs dropped: %zu triangles\n", thick.size(), gone);
            };
            setCrumbs(false);
          } else
          for (uint32_t c : ord) {
            double r = 2 * fabs(vol[c]) / std::max(area[c], 1e-12), need = std::min({double(tc[c]), 12 + 0.5 * area[c] / std::max(r * r, 1e-10), opBudget * 0.3});
            if (kept && cost + need > opBudget * 0.9) { thick[c] = 0; continue; }
            cost += need; thick[c] = 1; kept++;
          }
        }
        std::vector<uint32_t> src;
        auto run = [&](double e) {
          const std::vector<uint32_t> *in = &oi; unsigned opt = 0;   // props are collapsed whole: pruning by size takes wheels and plates away
          { src.clear(); for (size_t t = 0; t + 2 < oi.size(); t += 3) if (thick[triComp[t / 3]] > 0) { src.push_back(oi[t]); src.push_back(oi[t + 1]); src.push_back(oi[t + 2]); } in = &src; if (cutIn) opt = meshopt_SimplifySparse; }
          size_t n = in->empty() ? 0 : meshopt_simplify(dst.data(), in->data(), in->size(), ov[0].p, ov.size(), sizeof(V), std::min(opBudget * 3, in->size()), float(e), opt, &err);
          if (getenv("MP_DEBUG")) fprintf(stderr, "  simplify e=%g: %zu -> %zu tris (err %g)\n", e, in->size() / 3, n / 3, err);
          return n;
        };
        double lo = 1e-4, hi = 1.0; size_t over = SIZE_MAX; std::vector<uint32_t> overIdx;
        for (int it = 0; it < 1; it++) {
          double mid = 1.0; size_t k = run(mid);
          if (k / 3 <= okTris) { hi = mid; if (k) best.assign(dst.begin(), dst.begin() + k); if (k / 3 * 10 >= opBudget * 9) break; }
          else { lo = mid; if (k < over) { over = k; overIdx.assign(dst.begin(), dst.begin() + k); } }
        }
        if (best.empty()) { best.swap(overIdx); }
        if (!cutIn && err > 0.02f && !best.empty()) {   // badly squashed: let bigger loose parts go too, and keep that if it helps
          float e0 = err; setCrumbs(true); size_t k = run(1.0);
          if (k && err < e0 * 0.7f && k / 3 <= std::max(okTris, best.size() / 3)) best.assign(dst.begin(), dst.begin() + k); else err = e0;
        }
        lastErr = err;
        return best.size() / 3;
      };
      size_t n = attempt(false);   // props keep clean uvs while within 2x of the target, unless parts got squashed flat (error over 5% of the size)
      if (n > (cutIn ? okTris + okTris / 4 : opBudget * 2) || n == 0 || (!cutIn && lastErr > 0.05f)) { stuckAt = n; n = attempt(true); notes += " [opaque collapsed across uv seams]"; }
      n = best.size();
      std::vector<std::vector<uint32_t>> per(groups.size());
      for (size_t t = 0; t + 2 < n; t += 3) for (int k = 0; k < 3; k++) per[og[best[t]]].push_back(best[t + k]);
      bool sloppy = n / 3 > opBudget * 2 || n == 0;
      for (size_t gi = 0; gi < groups.size(); gi++) {
        Group &g = groups[gi]; if (g.leaf) continue;
        if (sloppy) {
          size_t share = std::max<size_t>(4, size_t(double(opBudget) * (g.mesh.idx.size() / 3) / opaqueIn)); float err = 0;
          std::vector<uint32_t> d2(g.mesh.idx.size());
          size_t n2 = meshopt_simplifySloppy(d2.data(), g.mesh.idx.data(), g.mesh.idx.size(), g.mesh.v[0].p, g.mesh.v.size(), sizeof(V), share * 3, FLT_MAX, &err);
          d2.resize(n2); g.mesh.idx.swap(d2); compact(g.mesh); smoothNormals(g.mesh);
        } else {
          Mesh nm; nm.idx = per[gi]; std::vector<uint32_t> map(ov.size(), UINT32_MAX);   // vertices of other groups can appear only through rare cross-material collapses
          if (byPosition) {   // per triangle, the seam sides whose uvs lie closest together
            std::map<uint32_t, uint32_t> made; const std::vector<V> &src = g.mesh.v;
            for (size_t t = 0; t + 2 < nm.idx.size(); t += 3) {
              const std::vector<uint32_t> *w[3]; bool own = true;
              for (int k = 0; k < 3; k++) { w[k] = &wedges[nm.idx[t + k]]; own = own && og[nm.idx[t + k]] == gi && !w[k]->empty(); }
              uint32_t pick[3] = {0, 0, 0}; float bestD = FLT_MAX;
              if (own) for (uint32_t a : *w[0]) for (uint32_t b : *w[1]) for (uint32_t c : *w[2]) {
                auto d2 = [&](uint32_t x, uint32_t y) { float du = src[x].uv[0] - src[y].uv[0], dv = src[x].uv[1] - src[y].uv[1]; return du * du + dv * dv; };
                float d = d2(a, b) + d2(b, c) + d2(a, c); if (d < bestD) { bestD = d; pick[0] = a; pick[1] = b; pick[2] = c; }
              }
              for (int k = 0; k < 3; k++) {
                if (!own) { uint32_t &i = nm.idx[t + k]; if (map[i] == UINT32_MAX) { map[i] = uint32_t(nm.v.size()); nm.v.push_back(ov[i]); } i = map[i]; continue; }
                auto it = made.find(pick[k]); if (it == made.end()) { it = made.emplace(pick[k], uint32_t(nm.v.size())).first; nm.v.push_back(src[pick[k]]); }
                nm.idx[t + k] = it->second;
              }
            }
          } else
          for (uint32_t &i : nm.idx) { if (map[i] == UINT32_MAX) { map[i] = uint32_t(nm.v.size()); nm.v.push_back(ov[i]); } i = map[i]; }
          g.mesh = std::move(nm);
        }
      }
      (void)stuckAt;
      if (sloppy) notes += " [opaque: regular simplifier stuck at " + std::to_string(n / 3) + ", used sloppy]";
    }

    // --- cutout: islands
    size_t hugeIslands = 0, islandsIn = 0, islandsKept = 0, clumps = 0; float usedScale = 1;
    int S = (!cutIn && true) ? 0 : 1024;   // props get their size once the height is known
    if (cutIn > cutBudget && double(cutIn) > cardRatio * double(cutBudget)) {
      for (Group &g : groups) {
        if (!g.leaf) continue;
        if (g.mat->noAlpha || g.mat->diff.empty()) { g.mesh = Mesh(); continue; }
        Img tex = getImg(g.mat->diff);
        if (!g.mat->alphaFile.empty()) { const Img &a = getImg(g.mat->alphaFile); for (int y = 0; y < tex.h; y++) for (int x = 0; x < tex.w; x++) tex.px[(size_t(y) * tex.w + x) * 4 + 3] = texel(a, (x + 0.5f) / tex.w, (y + 0.5f) / tex.h)[0]; }
        for (size_t k = 0; k < tex.px.size(); k += 4) for (int c = 0; c < 3; c++) tex.px[k + c] = uint8_t(std::min(255.f, tex.px[k + c] * g.mat->factor[c]));
        size_t share = std::max<size_t>(2, size_t(double(cutBudget) * (g.mesh.idx.size() / 3) / cutIn)), nc = 0;
        clumpCards(g.mesh, share, tex, g.mat->arm.empty() ? nullptr : &getImg(g.mat->arm), S, g.atlas, g.atlasN, nc); clumps += nc;
      }
    } else if (cutIn > cutBudget) {
      double keepFrac = double(cutBudget) / double(cutIn);
      float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
      for (Group &g : groups) if (g.leaf) for (const V &v : g.mesh.v) for (int k = 0; k < 3; k++) { lo[k] = std::min(lo[k], v.p[k]); hi[k] = std::max(hi[k], v.p[k]); }
      size_t keptTris = 0, smallIn = 0; uint32_t hugeMin = 2000;
      struct Isl { uint32_t first, count; float c[3]; uint32_t code; };
      std::vector<std::vector<Isl>> islOf(groups.size()); std::vector<std::vector<uint32_t>> trisOf(groups.size()); std::vector<Mesh> outOf(groups.size());
      for (size_t gi = 0; gi < groups.size(); gi++) {
        Group &g = groups[gi]; if (!g.leaf) continue;
        Mesh &m = g.mesh; size_t nt = m.idx.size() / 3;
        std::vector<uint32_t> par(m.v.size()); std::iota(par.begin(), par.end(), 0u);
        auto find = [&](uint32_t x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; };
        for (size_t t = 0; t < nt; t++) { uint32_t a = find(m.idx[t * 3]), b = find(m.idx[t * 3 + 1]), c = find(m.idx[t * 3 + 2]); par[b] = a; par[c] = a; }
        std::vector<uint32_t> id(m.v.size(), UINT32_MAX), cnt; std::vector<uint32_t> triIsl(nt);
        for (size_t t = 0; t < nt; t++) { uint32_t r = find(m.idx[t * 3]); if (id[r] == UINT32_MAX) { id[r] = uint32_t(cnt.size()); cnt.push_back(0); } triIsl[t] = id[r]; cnt[id[r]]++; }
        // a plant made of a few long strands (stem with its leaves in one piece): thinning would cut the stems out, so every strand is collapsed instead
        if (nt / std::max<size_t>(cnt.size(), 1) >= 24) hugeMin = 23;
        std::vector<Isl> &isl = islOf[gi]; isl.resize(cnt.size()); uint32_t at = 0;
        for (size_t i = 0; i < cnt.size(); i++) { isl[i] = {at, 0, {0, 0, 0}, 0}; at += cnt[i]; }
        std::vector<uint32_t> &tris = trisOf[gi]; tris.resize(nt);
        std::vector<double> cacc(cnt.size() * 4, 0.0);
        for (size_t t = 0; t < nt; t++) {
          Isl &I = isl[triIsl[t]]; tris[I.first + I.count++] = uint32_t(t);
          const float *a = m.v[m.idx[t * 3]].p, *b = m.v[m.idx[t * 3 + 1]].p, *c = m.v[m.idx[t * 3 + 2]].p; double w = triArea(a, b, c) + 1e-12;
          for (int k = 0; k < 3; k++) cacc[triIsl[t] * 4 + k] += w * (a[k] + b[k] + c[k]) / 3; cacc[triIsl[t] * 4 + 3] += w;
        }
        for (size_t i = 0; i < isl.size(); i++) {
          uint32_t code = 0, q[3];
          for (int k = 0; k < 3; k++) { isl[i].c[k] = float(cacc[i * 4 + k] / cacc[i * 4 + 3]); q[k] = uint32_t(std::min(1023.f, std::max(0.f, (isl[i].c[k] - lo[k]) / std::max(hi[k] - lo[k], 1e-6f) * 1023))); }
          for (int b = 9; b >= 0; b--) for (int k = 0; k < 3; k++) code = (code << 1) | ((q[k] >> b) & 1);
          isl[i].code = code;
          if (isl[i].count > hugeMin) hugeIslands++; else smallIn += isl[i].count;
        }
        islandsIn += isl.size();
      }
      // huge islands are edge-collapsed; the small ones are thinned out
      size_t hugeOut = 0;
      for (size_t gi = 0; gi < groups.size(); gi++) {
        Group &g = groups[gi]; if (!g.leaf) continue; Mesh &m = g.mesh;
        for (const Isl &I : islOf[gi]) if (I.count > hugeMin) {
          std::vector<uint32_t> src; src.reserve(I.count * 3);
          for (uint32_t j = 0; j < I.count; j++) for (int k = 0; k < 3; k++) src.push_back(m.idx[trisOf[gi][I.first + j] * 3 + k]);
          std::vector<uint32_t> dst(src.size()); size_t target = std::max<size_t>(4, size_t(I.count * keepFrac)) * 3;
          size_t n = meshopt_simplify(dst.data(), src.data(), src.size(), m.v[0].p, m.v.size(), sizeof(V), target, FLT_MAX, meshopt_SimplifySparse, nullptr);
          outOf[gi].idx.insert(outOf[gi].idx.end(), dst.begin(), dst.begin() + n); hugeOut += n / 3; islandsKept++;
        }
      }
      size_t smallBudget = cutBudget > hugeOut ? cutBudget - hugeOut : 0;
      double p = smallIn ? std::min(1.0, double(smallBudget) / double(smallIn)) : 0;
      // enlarge what is kept: s = min(maxScale, sqrt(total / kept) ^ 0.7)
      float s = p > 0 ? std::min(maxScale, powf(float(sqrt(1.0 / p)), 0.7f)) : 1; usedScale = s;
      Rng rng{0x2545F491u}; double u = rng.next();
      for (size_t gi = 0; gi < groups.size(); gi++) {
        Group &g = groups[gi]; if (!g.leaf) continue; Mesh &m = g.mesh;
        std::vector<uint32_t> order; for (uint32_t i = 0; i < islOf[gi].size(); i++) if (islOf[gi][i].count <= hugeMin) order.push_back(i);
        std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return islOf[gi][a].code != islOf[gi][b].code ? islOf[gi][a].code < islOf[gi][b].code : a < b; });
        std::vector<uint8_t> scaled(m.v.size(), 0);
        for (uint32_t oi : order) {
          const Isl &I = islOf[gi][oi];
          u += p * I.count; if (u < I.count) continue; u -= I.count;   // systematic sampling along the space-filling order, weighted by size
          islandsKept++; keptTris += I.count;
          for (uint32_t j = 0; j < I.count; j++) for (int k = 0; k < 3; k++) {
            uint32_t vi = m.idx[trisOf[gi][I.first + j] * 3 + k]; outOf[gi].idx.push_back(vi);
            if (!scaled[vi]) { scaled[vi] = 1; for (int q = 0; q < 3; q++) m.v[vi].p[q] = I.c[q] + (m.v[vi].p[q] - I.c[q]) * s; }
          }
        }
        outOf[gi].v.swap(m.v); compact(outOf[gi]); g.mesh = std::move(outOf[gi]);
      }
      (void)keptTris;
    } else for (Group &g : groups) if (g.leaf) islandsKept = islandsIn = 0;

    // --- assemble, put on the ground, centre
    Packed P; size_t opOut = 0, cutOut = 0;
    std::vector<const Group *> emitted;
    for (Group &g : groups) {
      if (g.mesh.idx.empty()) continue;
      SubRec r; memset(&r, 0, sizeof r); r.first = uint32_t(P.idx.size()); r.count = uint32_t(g.mesh.idx.size()); r.flags = g.cutout && !g.mat->noAlpha ? 1 : 0;
      uint32_t base = uint32_t(P.v.size()); P.v.insert(P.v.end(), g.mesh.v.begin(), g.mesh.v.end()); for (uint32_t i : g.mesh.idx) P.idx.push_back(base + i);
      if (shareTex && g.atlas.empty()) snprintf(r.tex, sizeof r.tex, "%s_m%d.png", shareTex, g.matIndex); else snprintf(r.tex, sizeof r.tex, "%s_%zu.png", nameC, P.sub.size());
      P.sub.push_back(r); emitted.push_back(&g); (g.leaf ? cutOut : opOut) += g.mesh.idx.size() / 3;
    }
    float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    for (const V &v : P.v) for (int k = 0; k < 3; k++) { lo[k] = std::min(lo[k], v.p[k]); hi[k] = std::max(hi[k], v.p[k]); }
    float cx = (lo[0] + hi[0]) / 2, cz = (lo[2] + hi[2]) / 2, H = hi[1] - lo[1];
    if (opOut && cutOut) {   // a plant with a stem: the foot of the stem goes to the origin, not the middle of the crown
      double sx = 0, sz = 0; size_t n = 0; float top = lo[1] + std::max(0.03f * H, 0.02f);
      for (size_t s = 0; s < P.sub.size(); s++) if (!(emitted[s]->leaf)) for (uint32_t i = P.sub[s].first; i < P.sub[s].first + P.sub[s].count; i++) { const V &v = P.v[P.idx[i]]; if (v.p[1] <= top) { sx += v.p[0]; sz += v.p[2]; n++; } }
      if (n) { cx = float(sx / n); cz = float(sz / n); }
    }
    for (V &v : P.v) { v.p[0] -= cx; v.p[1] -= lo[1]; v.p[2] -= cz; }
    P.bbox[0] = lo[0] - cx; P.bbox[1] = 0; P.bbox[2] = lo[2] - cz; P.bbox[3] = hi[0] - cx; P.bbox[4] = H; P.bbox[5] = hi[2] - cz;

    [fm createDirectoryAtPath:[out stringByDeletingLastPathComponent] withIntermediateDirectories:YES attributes:nil error:nil];
    FILE *f = fopen([[out stringByAppendingString:@".nsm"] UTF8String], "wb");
    if (!f) { fprintf(stderr, "%s: cannot write\n", nameC); return 1; }
    uint32_t hdr[3] = {uint32_t(P.v.size()), uint32_t(P.idx.size()), uint32_t(P.sub.size())};
    fwrite("NSM1", 1, 4, f); fwrite(hdr, 4, 3, f); fwrite(P.bbox, 4, 6, f); fwrite(P.sub.data(), sizeof(SubRec), P.sub.size(), f);
    fwrite(P.v.data(), sizeof(V), P.v.size(), f); fwrite(P.idx.data(), 4, P.idx.size(), f); fclose(f);

    // --- textures
    if (!cutIn) S = H < 1.5f ? 512 : 1024;
    if (texSize > 0 && !cutIn) S = texSize;
    NSString *outDir = [out stringByDeletingLastPathComponent];
    bool texOK = true;
    for (size_t s = 0; s < emitted.size(); s++) {
      if (!emitted[s]->atlas.empty()) {
        texOK = savePNG([out stringByAppendingFormat:@"_%zu.png", s], emitted[s]->atlas, S, S) && savePNG([out stringByAppendingFormat:@"_%zu_n.png", s], emitted[s]->atlasN, S, S) && texOK;
        continue;
      }
      const Mat &M = *emitted[s]->mat; std::vector<uint8_t> px; int w = 8, h = 8;
      NSString *texBase = shareTex ? [outDir stringByAppendingPathComponent:[NSString stringWithFormat:@"%s_m%d", shareTex, emitted[s]->matIndex]] : [out stringByAppendingFormat:@"_%zu", s];
      if (shareTex && [fm fileExistsAtPath:[texBase stringByAppendingString:@".png"]]) continue;
      if (!M.diff.empty() && getImg(M.diff).w) { const Img &d = getImg(M.diff); px = d.px; w = d.w; h = d.h; }
      else px.assign(size_t(w) * h * 4, 255);
      for (size_t k = 0; k < px.size(); k += 4) for (int c = 0; c < 3; c++) px[k + c] = uint8_t(std::min(255.f, px[k + c] * M.factor[c]));
      if (emitted[s]->cutout && !M.noAlpha) {
        if (!M.alphaFile.empty()) { const Img &a = getImg(M.alphaFile); for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) px[(size_t(y) * w + x) * 4 + 3] = texel(a, (x + 0.5f) / w, (y + 0.5f) / h)[0]; }
        dilate(px, w, h);
      } else for (size_t k = 3; k < px.size(); k += 4) px[k] = 255;
      texOK = savePNG([texBase stringByAppendingString:@".png"], resize(px, w, h, S, S), S, S) && texOK;
      if (!M.nor.empty() && !M.arm.empty() && getImg(M.nor).w && getImg(M.arm).w) {
        std::vector<uint8_t> n = resize(getImg(M.nor).px, getImg(M.nor).w, getImg(M.nor).h, S, S), a = resize(getImg(M.arm).px, getImg(M.arm).w, getImg(M.arm).h, S, S);
        for (size_t k = 0; k < n.size(); k += 4) { n[k + 2] = a[k + 1]; n[k + 3] = 255; }
        texOK = savePNG([texBase stringByAppendingString:@"_n.png"], n, S, S) && texOK;
      }
    }
    char extra[160] = "";
    if (clumps) snprintf(extra, sizeof extra, ", foliage as %zu clump cards", clumps);
    else if (cutIn > cutBudget) snprintf(extra, sizeof extra, ", islands %zu -> %zu x%.2f%s", islandsIn, islandsKept, usedScale, hugeIslands ? " (connected foliage: islands edge-collapsed)" : "");
    printf("%s: %zu -> %zu triangles (opaque %zu / cutout %zu), %.2f m tall, %.2f x %.2f m, %zu submeshes%s%s%s\n", nameC, inTris, opOut + cutOut, opOut, cutOut, H, hi[0] - lo[0], hi[2] - lo[2], P.sub.size(), extra, notes.c_str(), texOK ? "" : " (TEXTURE WRITE FAILED)");
    return texOK ? 0 : 1;
  }
}
