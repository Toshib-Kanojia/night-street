// Racer bodies from open-licence GLB models (see assets/cars/README.md for credits).
// The loader flattens the node tree, finds the four wheels (by name, else by shape), splits them off so
// the simulation can spin and steer them, and maps materials onto the renderer's surfaces.
// If a file is missing or does not fit, the built-in car is kept.
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#include "meshbuild.h"
#include "garagekit.h"
#include <functional>
#include <map>
#include <string>
using namespace mb;

namespace {
struct Acc { const uint8_t *p = nullptr; size_t stride = 0, count = 0; int comp = 0, n = 0; bool norm = false; };
float rd(const Acc &a, size_t i, int c) {
  if (i >= a.count || c < 0 || c >= a.n) return 0;   // nothing is ever read outside an accessor's checked range
  const uint8_t *q = a.p + i * a.stride;
  switch (a.comp) {
    case 5126: { float f; memcpy(&f, q + c * 4, 4); return f; }
    case 5125: { uint32_t u; memcpy(&u, q + c * 4, 4); return float(u); }
    case 5123: { uint16_t u; memcpy(&u, q + c * 2, 2); return a.norm ? u / 65535.f : float(u); }
    case 5122: { int16_t u; memcpy(&u, q + c * 2, 2); return a.norm ? std::max(u / 32767.f, -1.f) : float(u); }
    case 5121: return a.norm ? q[c] / 255.f : float(q[c]);
    default: return a.norm ? std::max(int8_t(q[c]) / 127.f, -1.f) : float(int8_t(q[c]));
  }
}
struct Image { int w = 0, h = 0; std::vector<uint8_t> px; };
struct Prim { int mat = -1; std::vector<V3> P, N; std::vector<float> U, V; std::vector<uint32_t> I; };
struct Part { std::string name; std::vector<Prim> prims; V3 lo = {1e9f, 1e9f, 1e9f}, hi = {-1e9f, -1e9f, -1e9f}; };

struct Model {
  NSData *data = nil;
  NSDictionary *j = nil;
  const uint8_t *bin = nullptr;
  std::vector<Part> parts;
  std::map<int, Image> images;

  Acc acc(int i) const {
    NSDictionary *a = j[@"accessors"][i], *bv = a[@"bufferView"] ? j[@"bufferViews"][[a[@"bufferView"] intValue]] : nil;
    if (!bv) return Acc();   // (no data behind it: reads as empty)
    NSString *ty = a[@"type"];
    Acc r;
    r.comp = [a[@"componentType"] intValue];
    r.n = [ty isEqual:@"SCALAR"] ? 1 : [ty isEqual:@"VEC2"] ? 2 : [ty isEqual:@"VEC3"] ? 3 : [ty isEqual:@"VEC4"] ? 4 : 16;
    size_t cs = r.comp == 5126 || r.comp == 5125 ? 4 : r.comp == 5123 || r.comp == 5122 ? 2 : 1;
    r.stride = bv[@"byteStride"] ? [bv[@"byteStride"] unsignedLongValue] : cs * r.n;
    r.count = [a[@"count"] unsignedLongValue];
    r.norm = [a[@"normalized"] boolValue];
    r.p = bin + [bv[@"byteOffset"] unsignedLongValue] + [a[@"byteOffset"] unsignedLongValue];
    {   // a range that runs off the end of the file reads as empty instead of as someone else's memory
      const uint8_t *end = (const uint8_t *)data.bytes + data.length;
      if (!bv || r.p < (const uint8_t *)data.bytes || r.p > end || r.count > size_t(end - r.p) / std::max<size_t>(1, r.stride) + 1 || (r.count && r.p + (r.count - 1) * r.stride + cs * r.n > end)) r.count = 0;
    }
    return r;
  }
  bool load(NSString *path) {
    data = [[NSData alloc] initWithContentsOfFile:path];
    if (data.length < 28) return false;
    const uint8_t *b = (const uint8_t *)data.bytes;
    if (memcmp(b, "glTF", 4) != 0) return false;
    uint32_t jl; memcpy(&jl, b + 12, 4);
    if (20 + size_t(jl) + 8 > data.length) return false;
    j = [NSJSONSerialization JSONObjectWithData:[NSData dataWithBytesNoCopy:(void *)(b + 20) length:jl freeWhenDone:NO] options:0 error:nil];
    bin = b + 20 + jl + 8;
    if (![j isKindOfClass:[NSDictionary class]]) return false;
    NSArray *ns = j[@"nodes"];
    std::vector<int> parent(ns.count, -1);
    for (NSUInteger i = 0; i < ns.count; i++) for (NSNumber *k in ns[i][@"children"]) if (k.intValue >= 0 && NSUInteger(k.intValue) < ns.count && NSUInteger(k.intValue) > i) parent[size_t(k.intValue)] = int(i);   // (children after parents only: no loops)
    auto local = [&](NSUInteger i) {
      NSDictionary *n = ns[i];
      simd_float4x4 m = matrix_identity_float4x4;
      if (NSArray *a = n[@"matrix"]) { for (int c = 0; c < 4; c++) for (int r = 0; r < 4; r++) m.columns[c][r] = [a[c * 4 + r] floatValue]; return m; }
      simd_quatf q = simd_quaternion(0.f, 0.f, 0.f, 1.f);
      V3 t = v3(0, 0, 0), s = v3(1, 1, 1);
      if (NSArray *a = n[@"rotation"]) q = simd_quaternion([a[0] floatValue], [a[1] floatValue], [a[2] floatValue], [a[3] floatValue]);
      if (NSArray *a = n[@"translation"]) t = v3([a[0] floatValue], [a[1] floatValue], [a[2] floatValue]);
      if (NSArray *a = n[@"scale"]) s = v3([a[0] floatValue], [a[1] floatValue], [a[2] floatValue]);
      m = simd_matrix4x4(q);
      m.columns[0] *= s.x; m.columns[1] *= s.y; m.columns[2] *= s.z;
      m.columns[3] = simd_make_float4(t.x, t.y, t.z, 1);
      return m;
    };
    std::function<simd_float4x4(int)> global = [&](int i) { simd_float4x4 m = local(NSUInteger(i)); return parent[size_t(i)] >= 0 ? simd_mul(global(parent[size_t(i)]), m) : m; };
    for (NSUInteger i = 0; i < ns.count; i++) {
      NSDictionary *n = ns[i];
      if (!n[@"mesh"]) continue;
      NSString *nm = n[@"name"] ?: @"";
      NSString *lower = nm.lowercaseString;
      if ([lower containsString:@"logo"] || [lower containsString:@"camera"] || [lower containsString:@"badge"]) continue;   // no manufacturer marks
      Part part;
      part.name = lower.UTF8String;
      simd_float4x4 G = global(int(i));
      NSDictionary *mesh = j[@"meshes"][[n[@"mesh"] intValue]];
      for (NSDictionary *pr in mesh[@"primitives"]) {
        NSDictionary *at = pr[@"attributes"];
        if (!at[@"POSITION"]) continue;
        if (pr[@"mode"] && [pr[@"mode"] intValue] != 4) continue;
        Prim q;
        q.mat = pr[@"material"] ? [pr[@"material"] intValue] : -1;
        if (q.mat >= 0) {   // badges and decals cut out of a picture by its alpha cannot be drawn from vertex colours: they would be smudged rectangles lying on the paint
          NSDictionary *md = j[@"materials"][q.mat]; NSString *mn = [md[@"name"] lowercaseString] ?: @"";
          if ([md[@"alphaMode"] isEqual:@"MASK"] || [mn containsString:@"badge"] || [mn containsString:@"decal"] || [mn containsString:@"logo"]) continue;
        }
        Acc P = acc([at[@"POSITION"] intValue]);
        bool hasN = at[@"NORMAL"] != nil, hasUV = at[@"TEXCOORD_0"] != nil;
        Acc N = hasN ? acc([at[@"NORMAL"] intValue]) : P, T = hasUV ? acc([at[@"TEXCOORD_0"] intValue]) : P;
        for (size_t k = 0; k < P.count; k++) {
          simd_float4 p = simd_mul(G, simd_make_float4(rd(P, k, 0), rd(P, k, 1), rd(P, k, 2), 1));
          simd_float4 nn = hasN ? simd_mul(G, simd_make_float4(rd(N, k, 0), rd(N, k, 1), rd(N, k, 2), 0)) : simd_make_float4(0, 1, 0, 0);
          V3 pp = v3(p.x, p.y, p.z), n3 = v3(nn.x, nn.y, nn.z);
          float l = simd_length(n3);
          q.P.push_back(pp); q.N.push_back(l > 1e-6f ? n3 / l : v3(0, 1, 0));
          q.U.push_back(hasUV ? rd(T, k, 0) : 0); q.V.push_back(hasUV ? rd(T, k, 1) : 0);
          part.lo = simd_min(part.lo, pp); part.hi = simd_max(part.hi, pp);
        }
        if (pr[@"indices"]) { Acc ix = acc([pr[@"indices"] intValue]); size_t i0 = q.I.size(); bool okI = true; for (size_t k = 0; k + 2 < ix.count; k += 3) for (int c = 0; c < 3; c++) { uint32_t v = uint32_t(rd(ix, k + c, 0)); okI = okI && v < P.count; q.I.push_back(v); } if (!okI) q.I.resize(i0); }   // (a corrupt index list is dropped whole)
        else for (uint32_t k = 0; k + 2 < P.count; k += 3) { q.I.push_back(k); q.I.push_back(k + 1); q.I.push_back(k + 2); }
        part.prims.push_back(std::move(q));
      }
      if (!part.prims.empty()) parts.push_back(std::move(part));
    }
    return !parts.empty();
  }
  // decode a material's base-colour texture once
  const Image *texture(int mat) {
    if (mat < 0) return nullptr;
    NSDictionary *t = j[@"materials"][mat][@"pbrMetallicRoughness"][@"baseColorTexture"];
    if (!t) return nullptr;
    int img = [j[@"textures"][[t[@"index"] intValue]][@"source"] intValue];
    auto it = images.find(img);
    if (it != images.end()) return it->second.w ? &it->second : nullptr;
    Image im;
    NSDictionary *d = j[@"images"][img];
    if (d[@"bufferView"]) {
      NSDictionary *bv = j[@"bufferViews"][[d[@"bufferView"] intValue]];
      bool fits = !(size_t(bin - (const uint8_t *)data.bytes) + [bv[@"byteOffset"] unsignedLongValue] + [bv[@"byteLength"] unsignedLongValue] > data.length);   // an image that runs off the end of the file is skipped
      NSData *bytes = fits ? [NSData dataWithBytesNoCopy:(void *)(bin + [bv[@"byteOffset"] unsignedLongValue]) length:[bv[@"byteLength"] unsignedLongValue] freeWhenDone:NO] : nil;
      CGImageSourceRef src = bytes ? CGImageSourceCreateWithData((__bridge CFDataRef)bytes, NULL) : NULL;
      CGImageRef cg = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
      if (cg) {
        im.w = int(std::min<size_t>(1024, CGImageGetWidth(cg))); im.h = int(std::min<size_t>(1024, CGImageGetHeight(cg)));
        im.px.assign(size_t(im.w) * im.h * 4, 255);
        CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        CGContextRef ctx = CGBitmapContextCreate(im.px.data(), im.w, im.h, 8, im.w * 4, cs, kCGImageAlphaNoneSkipLast);
        CGContextDrawImage(ctx, CGRectMake(0, 0, im.w, im.h), cg);
        CGContextRelease(ctx); CGColorSpaceRelease(cs); CGImageRelease(cg);
      }
      if (src) CFRelease(src);
    }
    images[img] = im;
    return images[img].w ? &images[img] : nullptr;
  }
};

float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
bool has(const std::string &s, std::initializer_list<const char *> keys) { for (const char *k : keys) if (s.find(k) != std::string::npos) return true; return false; }
}  // namespace

struct CarAsset { const char *file; float length; uint32_t paint; bool flip, repaint; };

// What each run of a racer's body triangles was in its model file (node and material names, lower case): garagekit.cpp sorts the
// body into paint, factory aero and trim with it. One list per racer slot, filled as the body is emitted.
static std::vector<CarSrcRun> gCarSrc[8]; static std::string gCarFile[8]; static int gCarSlot = -1;
const std::vector<CarSrcRun> &carSourceRuns(int slot) { static const std::vector<CarSrcRun> none; return slot >= 0 && slot < 8 ? gCarSrc[slot] : none; }
const char *carSourceFile(int slot) { return slot >= 0 && slot < 8 ? gCarFile[slot].c_str() : ""; }

// Number plates, front and rear: hung on the foremost / rearmost bodywork at the centre line, at bumper height. They join the body's
// own mesh, so the body must still be the last thing in the index buffer when this is called.
static void addPlates(Scene &S, CarModel &M, int which) {
  if (S.plates.empty() || M.body.first + M.body.count != S.idx.size()) return;
  const UVRect &r = S.plates[size_t(which) % S.plates.size()];
  const Surf plate{hex(0xffffff), 0.4f, MAT_STICKER}, back{hex(0x0c0c0d), 0.6f};
  for (int end = 0; end < 2; end++) {
    // the height where the bodywork reaches furthest out near the centre line, between the sill and the lamps
    float bestZ = 0, bestY = 0.42f;
    for (uint32_t i = M.body.first; i < M.body.first + M.body.count; i++) {
      const Vertex &v = S.verts[S.idx[i]];
      if (fabsf(v.p[0]) > 0.16f || v.p[1] < 0.26f || v.p[1] > 0.62f) continue;
      float z = end ? -v.p[2] : v.p[2];
      if (z > bestZ) { bestZ = z; bestY = v.p[1]; }
    }
    if (bestZ < 0.3f * M.L) continue;
    float y = std::clamp(bestY, 0.34f, 0.52f), z = (bestZ + 0.012f) * (end ? -1.f : 1.f), sg = end ? -1.f : 1.f, hw = 0.165f, hh = 0.0825f;
    box(S, v3(0, y, z - sg * 0.006f), hw * 2 + 0.02f, hh * 2 + 0.02f, 0.008f, 0, back, 0, true);
    quadUV(S, v3(-sg * hw, y - hh, z), v3(sg * hw, y - hh, z), v3(sg * hw, y + hh, z), v3(-sg * hw, y + hh, z), v3(0, 0, sg), plate, r);
  }
  M.body.count = uint32_t(S.idx.size()) - M.body.first;
}

static bool loadCarRaw(Scene &S, NSString *path, const CarAsset &cfg, CarModel &M) {
  Model m;
  if (!m.load(path)) return false;
  // drop ground planes / shadow cards: big and paper thin
  V3 lo = v3(1e9f, 1e9f, 1e9f), hi = v3(-1e9f, -1e9f, -1e9f);
  for (auto &p : m.parts) { lo = simd_min(lo, p.lo); hi = simd_max(hi, p.hi); }
  V3 ext = hi - lo;
  std::vector<Part *> parts;
  for (auto &p : m.parts) { V3 e = p.hi - p.lo; if (e.y < 0.01f * ext.y && std::max(e.x, e.z) > 0.6f * std::max(ext.x, ext.z)) continue; parts.push_back(&p); }
  lo = v3(1e9f, 1e9f, 1e9f); hi = v3(-1e9f, -1e9f, -1e9f);
  for (auto *p : parts) { lo = simd_min(lo, p->lo); hi = simd_max(hi, p->hi); }
  ext = hi - lo;
  // orient: length along z, optional front/back flip, scale to the car's length
  bool swap = ext.x > ext.z;
  float sc = cfg.length / std::max(ext.x, ext.z), sgn = cfg.flip ? -1.f : 1.f;
  V3 c = (lo + hi) * 0.5f;
  auto fixP = [&](V3 p) { V3 q = p - v3(c.x, lo.y, c.z); q = swap ? v3(q.z, q.y, -q.x) : q; return v3(q.x * sgn, q.y, q.z * sgn) * sc; };
  auto fixN = [&](V3 n) { V3 q = swap ? v3(n.z, n.y, -n.x) : n; return v3(q.x * sgn, q.y, q.z * sgn); };
  struct Box { V3 lo, hi; };
  auto boxOf = [&](const Part &p) { Box b{v3(1e9f, 1e9f, 1e9f), v3(-1e9f, -1e9f, -1e9f)}; for (auto &q : p.prims) for (auto &v : q.P) { V3 f = fixP(v); b.lo = simd_min(b.lo, f); b.hi = simd_max(b.hi, f); } return b; };
  float W = (swap ? ext.z : ext.x) * sc;

  // wheels: by name first, otherwise anything round, wheel-sized, sitting on the ground at a corner
  std::vector<Part *> wheels;
  for (auto *p : parts) if (has(p->name, {"wheel", "tire", "tyre"})) wheels.push_back(p);
  size_t named = wheels.size();
  if (named != 4) {
    wheels.clear();
    if (named < 4) for (auto *p : parts) {   // (a model with dozens of wheel pieces is cut by position further down instead)
      Box b = boxOf(*p);
      V3 e = b.hi - b.lo;
      if (fabsf(e.y - e.z) < 0.2f * e.y && e.y > 0.45f && e.y < 0.9f && e.x < 0.5f && b.lo.y < 0.12f && fabsf((b.lo.x + b.hi.x) / 2) > 0.2f * W) wheels.push_back(p);
    }
  }
  NSArray *mats = m.j[@"materials"];
  auto matName = [&](int i) { if (i < 0 || !mats) return std::string(); NSString *n = [mats[i][@"name"] lowercaseString]; return std::string(n ? n.UTF8String : ""); };
  auto matCol = [&](int i) { Col k{0.5f, 0.5f, 0.5f}; if (i >= 0) if (NSArray *f = mats[i][@"pbrMetallicRoughness"][@"baseColorFactor"]) k = {[f[0] floatValue], [f[1] floatValue], [f[2] floatValue]}; return k; };
  auto blend = [&](int i) { return i >= 0 && [mats[i][@"alphaMode"] isEqual:@"BLEND"]; };
  auto isGlass = [&](int i) { return has(matName(i), {"glass", "window", "windshield"}); };

  // wheels fused into the body (one mesh per material): find the four rims, then cut out everything inside each wheel's cylinder
  struct Cyl { V3 c; float r, hw; };
  std::vector<Cyl> cyl;
  if (wheels.size() != 4) {
    wheels.clear();
    Box q[4]; int cnt[4] = {0, 0, 0, 0};
    for (auto &b : q) b = Box{v3(1e9f, 1e9f, 1e9f), v3(-1e9f, -1e9f, -1e9f)};
    for (auto *p : parts) for (auto &pr : p->prims) {
      if (!has(matName(pr.mat), {"rim", "wheel", "tire", "tyre"}) && !has(p->name, {"rim", "wheel", "tire", "tyre"})) continue;
      for (auto &v : pr.P) { V3 f = fixP(v); int k = (f.x > 0 ? 1 : 0) + (f.z > 0 ? 2 : 0); q[k].lo = simd_min(q[k].lo, f); q[k].hi = simd_max(q[k].hi, f); cnt[k]++; }
    }
    if (cnt[0] > 30 && cnt[1] > 30 && cnt[2] > 30 && cnt[3] > 30)
      for (int k = 0; k < 4; k++) { V3 ctr = (q[k].lo + q[k].hi) * 0.5f; cyl.push_back({ctr, ctr.y, clampf((q[k].hi.x - q[k].lo.x) / 2 + 0.08f, 0.14f, 0.26f)}); }
    if (cyl.size() != 4) { fprintf(stderr, "cars: %s has no separable wheels, keeping the built-in car\n", cfg.file); return false; }
  }
  auto wheelOf = [&](V3 a, V3 b, V3 c) {
    for (size_t k = 0; k < cyl.size(); k++) {
      bool in = true;
      for (V3 p : {a, b, c}) { float dy = p.y - cyl[k].c.y, dz = p.z - cyl[k].c.z; if (fabsf(p.x - cyl[k].c.x) > cyl[k].hw || dy * dy + dz * dz > cyl[k].r * cyl[k].r * 1.06f) { in = false; break; } }
      if (in) return int(k);
    }
    return -1;
  };
  // with dark glass the cabin is never seen: skip parts that sit wholly inside the glasshouse
  Box cabin{v3(1e9f, 1e9f, 1e9f), v3(-1e9f, -1e9f, -1e9f)};
  bool hasCabin = false;
  // (only real windows count: lamp glass at the ends of the car would stretch the "cabin" over the whole body and hide the lamps)
  for (auto *p : parts) for (auto &pr : p->prims) if (isGlass(pr.mat) && !has(matName(pr.mat), {"red", "amb", "orange", "light", "lamp"})) {
    // one "window" material often covers the lamp covers too, so only glass above the waistline defines the glasshouse
    for (auto &v : pr.P) { V3 f = fixP(v); if (f.y < 0.92f) continue; cabin.lo = simd_min(cabin.lo, v3(f.x, 0.5f, f.z)); cabin.hi = simd_max(cabin.hi, f); hasCabin = true; }
  }
  auto interior = [&](const Part &p) {
    if (!hasCabin) return false;
    for (auto &pr : p.prims) if (isGlass(pr.mat)) return false;
    Box b = boxOf(p);
    return b.lo.x > cabin.lo.x - 0.1f && b.hi.x < cabin.hi.x + 0.1f && b.lo.z > cabin.lo.z - 0.12f && b.hi.z < cabin.hi.z + 0.12f && b.hi.y < cabin.hi.y + 0.05f;
  };

  // the paint is the largest-area material that is not obviously something else
  std::map<int, float> area;
  for (auto *p : parts) {
    if (std::find(wheels.begin(), wheels.end(), p) != wheels.end()) continue;
    for (auto &q : p->prims) for (size_t k = 0; k + 2 < q.I.size(); k += 3) area[q.mat] += simd_length(simd_cross(q.P[q.I[k + 1]] - q.P[q.I[k]], q.P[q.I[k + 2]] - q.P[q.I[k]]));
  }
  int paint = -1; float best = 0;
  for (auto &kv : area) {
    std::string n = matName(kv.first);
    if (has(n, {"glass", "window", "light", "lamp", "tire", "tyre", "rim", "black", "grey", "gray", "detail", "chair", "seat", "interior", "emission", "misc", "matte"})) continue;
    if (kv.second > best) { best = kv.second; paint = kv.first; }
  }

  float hs[4] = {0, 0, 0, 0}, ts[4] = {0, 0, 0, 0};   // lamp positions gathered from the lit parts of the body: sum x, y, z, count
  // want: -1 = triangles that belong to no wheel, k = triangles of wheel k, -2 = everything (separate wheel parts)
  auto emit = [&](const Part &p, V3 centre, bool isWheel, int want) {
    for (auto &q : p.prims) {
      std::string n = matName(q.mat);
      Col k = matCol(q.mat);
      const Image *tex = m.texture(q.mat);
      float mr = 0.36f;
      if (q.mat >= 0) if (NSNumber *rf = mats[q.mat][@"pbrMetallicRoughness"][@"roughnessFactor"]) mr = clampf(rf.floatValue, 0.2f, 0.9f);
      Surf base{k, 0.6f};
      int kind = 0;   // 0 plain, 1 light (colour by position), 2 textured
      if (want == -1 && has(n, {"interi", "engine", "seat"})) continue;
      if (getenv("NS_NOGLASS") && isGlass(q.mat) && !has(n, {"red", "amb", "orange", "light", "lamp"})) continue;   // (test shots: the cabin with its windows out)   // never seen behind dark glass or under the bonnet
      // where this piece sits along the car: glass right at either end is a lamp lens, not a window
      float pz0 = 1e9f, pz1 = -1e9f;
      for (auto &pv : q.P) { float z = fixP(pv).z; pz0 = std::min(pz0, z); pz1 = std::max(pz1, z); }
      bool frontLens = pz0 > 0.36f * cfg.length, rearLens = pz1 < -0.36f * cfg.length;
      const Surf headLens{hex(0x303030), 0.2f, MAT_PLAIN, hex(0xfff2dc), 4.5f}, tailLens{hex(0x300000), 0.3f, MAT_PLAIN, hex(0xff1208), 3.2f};
      if (isGlass(q.mat) && has(n, {"red"})) base = tailLens;                       // red lamp glass
      else if (isGlass(q.mat) && has(n, {"amb", "orange"})) base = Surf{hex(0x3a1a00), 0.3f, MAT_PLAIN, hex(0xff8a10), 1.0f};
      else if (isGlass(q.mat) && frontLens) base = headLens;
      else if (isGlass(q.mat) && rearLens) base = tailLens;
      else if (isGlass(q.mat)) base = Surf{hex(0x05070a), 0.04f, getenv("NS_DARKGLASS") ? MAT_PLAIN : MAT_GLASS};   // see-through (stippled), so the driver shows: occupants.inc
      else if (has(n, {"amb", "indicator"})) base = Surf{hex(0x3a1a00), 0.3f, MAT_PLAIN, hex(0xff8a10), 1.2f};
      else if (blend(q.mat)) kind = 1;                                   // clear lenses over the lamps
      else if (has(n, {"carbon"})) base = Surf{hex(0x101011), 0.25f, MAT_CARBON};
      else if (tex) { base = Surf{k, isWheel ? std::max(mr, 0.45f) : mr, !isWheel && mr < 0.5f ? MAT_CARPAINT : MAT_PLAIN}; kind = 2; }
      else if (has(n, {"tire", "tyre", "rubber"})) base = Surf{hex(0x1c1c1e), 0.9f, MAT_TYRE};
      else if (has(n, {"rim", "chrome"})) base = Surf{hex(0xb8bcc2), 0.22f, MAT_RIM};
      else if (has(n, {"seat", "chair", "interior", "leather"})) base = Surf{k, 0.6f, MAT_TRIM};
      else if (has(n, {"amb", "indicator", "orange"})) base = Surf{hex(0x3a1a00), 0.3f, MAT_PLAIN, hex(0xff8a10), 1.2f};
      else if (has(n, {"red", "brake", "tail"}) && has(n, {"light", "lamp"})) base = Surf{hex(0x300000), 0.3f, MAT_PLAIN, hex(0xff1208), 3.5f};
      else if (has(n, {"light", "lamp", "emission", "emissive"})) kind = 1;
      else if (q.mat == paint) base = Surf{cfg.repaint ? hex(cfg.paint) : k, 0.28f, MAT_CARPAINT};
      else if (isWheel) base = Surf{k, 0.5f, k.r + k.g + k.b > 0.6f ? MAT_RIM : MAT_TYRE};
      else base = Surf{k, 0.55f};
      if (getenv("NS_LAMPDBG") && (kind == 1 || base.ei > 0)) fprintf(stderr, "lampdbg %s mat %d \"%s\" kind %d ei %.1f z %.2f..%.2f verts %zu want %d\n", cfg.file, q.mat, n.c_str(), kind, base.ei, pz0, pz1, q.P.size(), want);
      std::vector<int64_t> remap(q.P.size(), -1);
      uint32_t runFirst = uint32_t(S.idx.size());
      auto vert = [&](uint32_t i) {
        if (remap[i] >= 0) return uint32_t(remap[i]);
        V3 p0 = fixP(q.P[i]) - centre;
        Surf s = base;
        if (kind == 1) s = p0.z + centre.z > 0 ? Surf{hex(0x202020), 0.2f, MAT_PLAIN, hex(0xfff2dc), 5.f} : Surf{hex(0x300000), 0.3f, MAT_PLAIN, hex(0xff1208), 3.f};
        if (kind == 1 && !isWheel && p0.z < 0 && p0.y < 0.45f) s = Surf{hex(0xb8bcc2), 0.2f, MAT_RIM};   // (low at the back there are no lamps: polished exhaust tips and brightwork filed under the lamp material)
        if (kind == 2) {
          float u = q.U[i] - floorf(q.U[i]), v = q.V[i] - floorf(q.V[i]);
          const uint8_t *t = &tex->px[(size_t(std::min(tex->h - 1, int(v * tex->h))) * tex->w + size_t(std::min(tex->w - 1, int(u * tex->w)))) * 4];
          s.col = {powf(t[0] / 255.f, 2.2f) * k.r, powf(t[1] / 255.f, 2.2f) * k.g, powf(t[2] / 255.f, 2.2f) * k.b};
        }
        if (!isWheel && kind == 2 && p0.z < -0.455f * cfg.length && p0.y > 0.5f && p0.y < 0.92f && fabsf(p0.x) < 0.45f * W && s.col.r > 0.25f && s.col.g < s.col.r * 0.22f && s.col.b < s.col.r * 0.22f) { s.emi = hex(0xff1208); s.ei = 3.f; }   // painted-on tail lamps light up
        if (!isWheel && s.ei > 1.5f && fabsf(p0.x) > 0.25f && s.emi.g < 0.5f + 0.5f * s.emi.r) {
          bool red = s.emi.g < 0.3f;
          float *acc = red ? ts : hs;
          if ((red && p0.z < -0.3f * cfg.length) || (!red && p0.z > 0.3f * cfg.length)) { acc[0] += fabsf(p0.x); acc[1] += p0.y; acc[2] += p0.z; acc[3] += 1; }
        }
        // detail textures are mapped in the car's own space, in metres, on whichever plane the surface faces
        V3 nn = fixN(q.N[i]); float ax = fabsf(nn.x), ay = fabsf(nn.y), az = fabsf(nn.z);
        float tu = (ax > ay && ax > az) ? p0.z : p0.x, tv = (ay >= ax && ay >= az) ? p0.z : p0.y;
        remap[i] = int64_t(addVert(S, p0, nn, s, tu, tv));
        return uint32_t(remap[i]);
      };
      for (size_t i = 0; i + 2 < q.I.size(); i += 3) {
        // painted bodywork and glass never belong to a wheel, even where a low arch dips inside the wheel's outline
        // (otherwise a slice of wing would spin with the tyre and appear above the car)
        if (want != -2) {
          int wh = (q.mat == paint || isGlass(q.mat)) ? -1 : wheelOf(fixP(q.P[q.I[i]]), fixP(q.P[q.I[i + 1]]), fixP(q.P[q.I[i + 2]]));
          if (wh != want) continue;
        }
        uint32_t a0 = vert(q.I[i]), a1 = vert(q.I[i + 1]), a2 = vert(q.I[i + 2]);
        S.idx.insert(S.idx.end(), {a0, a1, a2});
      }
      if (!isWheel && gCarSlot >= 0 && gCarSlot < 8 && S.idx.size() > runFirst) gCarSrc[gCarSlot].push_back({runFirst, uint32_t(S.idx.size()) - runFirst, q.mat, tex != nullptr, p.name, n});
    }
  };

  CarModel out = M;
  float zf = 0, zr = 0, tr = 0, rad = 0, tw = 0;
  out.body.first = uint32_t(S.idx.size());
  if (cyl.empty()) { for (auto *p : parts) if (std::find(wheels.begin(), wheels.end(), p) == wheels.end()) emit(*p, v3(0, 0, 0), false, -2); }
  else for (auto *p : parts) if (!interior(*p)) emit(*p, v3(0, 0, 0), false, -1);
  out.body.count = uint32_t(S.idx.size()) - out.body.first;
  { static int plateNo = 0; addPlates(S, out, plateNo++); }
  // wheel geometry: the front wheel on the +x side, centred on its hub; the other side is drawn turned round
  out.wheel.first = uint32_t(S.idx.size());
  if (cyl.empty()) {
    Part *pick = nullptr; float bestScore = -1e9f;
    for (auto *p : wheels) {
      Box b = boxOf(*p);
      V3 ctr = (b.lo + b.hi) * 0.5f;
      if (ctr.z > 0) zf += ctr.z / 2; else zr += ctr.z / 2;
      tr += fabsf(ctr.x) / 4; rad += (b.hi.y - b.lo.y) / 8; tw += (b.hi.x - b.lo.x) / 4;
      if (ctr.x + ctr.z > bestScore) { bestScore = ctr.x + ctr.z; pick = p; }
    }
    Box pb = boxOf(*pick);
    emit(*pick, (pb.lo + pb.hi) * 0.5f, true, -2);
  } else {
    for (auto &c2 : cyl) { if (c2.c.z > 0) zf += c2.c.z / 2; else zr += c2.c.z / 2; tr += fabsf(c2.c.x) / 4; rad += c2.r / 4; tw += c2.hw * 2 / 4; }
    for (auto *p : parts) emit(*p, cyl[3].c, true, 3);   // quadrant 3 = +x, front
  }
  out.wheel.count = uint32_t(S.idx.size()) - out.wheel.first;
  if (hs[3] > 8) { out.head[0] = hs[0] / hs[3]; out.head[1] = hs[1] / hs[3]; out.head[2] = hs[2] / hs[3]; }
  if (ts[3] > 8) { out.tail[0] = ts[0] / ts[3]; out.tail[1] = ts[1] / ts[3]; out.tail[2] = ts[2] / ts[3]; }
  out.L = cfg.length; out.W = W; out.wheelR = rad; out.zF = zf; out.zR = zr; out.track = tr; out.tireW = tw; out.mirrorWheel = true;
  if (!(rad > 0.2f && rad < 0.5f && zf > 0.6f && zr < -0.6f && tr > 0.5f && out.wheel.count > 30)) { fprintf(stderr, "cars: %s has implausible wheels (r %.2f, axles %.2f %.2f, track %.2f), keeping the built-in car\n", cfg.file, rad, zf, zr, tr); return false; }
  if (getenv("NS_DEBUG")) fprintf(stderr, "cars: %s lamps head %.2f %.2f %.2f (%.0f) tail %.2f %.2f %.2f (%.0f)\n", cfg.file, out.head[0], out.head[1], out.head[2], hs[3], out.tail[0], out.tail[1], out.tail[2], ts[3]);
  if (getenv("NS_DEBUG")) fprintf(stderr, "cars: %s → length %.2f width %.2f wheel r %.2f axles %.2f / %.2f track %.2f, %u body + %u wheel triangles\n", cfg.file, out.L, out.W, rad, zf, zr, tr, out.body.count / 3, out.wheel.count / 3);
  M = out;
  return true;
}

// Where the lamps are, measured on the body itself: the foremost / rearmost point of the bodywork at lamp height, a third of the
// way out from the centre line. Used for every car whose model does not say where its lamps are.
static void measureLamps(const Scene &S, CarModel &M) {
  for (int end = 0; end < 2; end++) {
    float *out = end ? M.tail : M.head;
    if (out[1] > 0) continue;
    float yLo = end ? 0.58f : 0.56f, yHi = end ? 0.95f : 0.82f, x0 = 0.26f * M.W, x1 = 0.4f * M.W, best = 0, sy = 0, sx = 0; int n = 0;
    for (int pass = 0; pass < 2; pass++)
      for (uint32_t i = M.body.first; i < M.body.first + M.body.count; i++) {
        const Vertex &v = S.verts[S.idx[i]];
        if (v.p[0] < x0 || v.p[0] > x1 || v.p[1] < yLo || v.p[1] > yHi) continue;
        float z = end ? -v.p[2] : v.p[2];
        if (pass == 0) best = std::max(best, z);
        else if (z > best - 0.07f) { sy += v.p[1]; sx += v.p[0]; n++; }
      }
    if (n > 0 && best > 0.3f * M.L) { out[0] = sx / n; out[1] = sy / n; out[2] = end ? -best : best; }
  }
}

// A model that does not fit (or a damaged file) leaves the scene exactly as it was and the built-in car in place.
static bool loadCar(Scene &S, NSString *path, const CarAsset &cfg, CarModel &M) {
  size_t vmark = S.verts.size(), imark = S.idx.size();
  bool ok = false;
  if (gCarSlot >= 0 && gCarSlot < 8) { gCarSrc[gCarSlot].clear(); gCarFile[gCarSlot] = cfg.file; }
  @try { ok = loadCarRaw(S, path, cfg, M); } @catch (NSException *e) { fprintf(stderr, "cars: %s is damaged (%s)\n", path.lastPathComponent.UTF8String, e.reason.UTF8String); }
  if (!ok) { S.verts.resize(vmark); S.idx.resize(imark);  if (gCarSlot >= 0 && gCarSlot < 8) { gCarSrc[gCarSlot].clear(); gCarFile[gCarSlot].clear(); } }
  return ok;
}
void buildCarAssets(Scene &S, const char *dir) {
  // one entry per racer slot (Silvia, GT-R, Supra, Miata)
  const CarAsset SLOT[4] = {
      {"n180.glb", 4.52f, 0xeeeeea, false, true},
      {"gtr.glb", 4.68f, 0x1f5fc8, false, true},
      {"rx7.glb", 4.29f, 0xe86a1a, false, true},
      {"ae86.glb", 4.2f, 0xc41d24, false, false},
  };
  const char *only = getenv("NS_CARS");   // e.g. NS_CARS=0 keeps every built-in car, NS_CARS=1100 swaps only the first two
  for (size_t i = 0; i < 4 && i < S.cars.size(); i++) {
    gCarSlot = int(i);
    if (only && (strlen(only) <= i || only[i] != '1')) continue;
    // a preferred file wins when it is present and fits (models the owner dropped into assets/cars)
    struct Pref { const char *file; float length; bool repaint, flip; };
    static const Pref PREFER[4][2] = {{{"silvia.glb", 4.45f, true, false}, {"rx7fd.glb", 4.29f, false, false}}, {{"skyline.glb", 4.6f, true, false}, {nullptr, 0, false, false}},
                                      {{"supra.glb", 4.52f, true, false}, {nullptr, 0, false, false}}, {{"miata.glb", 3.97f, true, false}, {"lancer.glb", 4.5f, false, true}}};
    NSString *d = [NSString stringWithUTF8String:dir];
    bool done = false;
    for (const Pref &pf : PREFER[i]) {
      if (!pf.file || done) continue;
      NSString *pref = [d stringByAppendingPathComponent:[NSString stringWithUTF8String:pf.file]];
      if (![[NSFileManager defaultManager] fileExistsAtPath:pref]) continue;
      CarAsset a = SLOT[i];
      a.file = pf.file; a.length = pf.length; a.repaint = pf.repaint; a.flip = pf.flip; a.paint = i == 3 ? 0xc41d24 : a.paint;
      done = loadCar(S, pref, a, S.cars[i]);
    }
    if (done) continue;
    loadCar(S, [d stringByAppendingPathComponent:[NSString stringWithUTF8String:SLOT[i].file]], SLOT[i], S.cars[i]);
  }
  gCarSlot = -1;
  for (auto &m : S.cars) measureLamps(S, m);
  for (auto &m : S.npcCars) measureLamps(S, m);
  if (getenv("NS_DEBUG")) for (auto &m : S.cars) fprintf(stderr, "lamps: head %.2f %.2f %.2f tail %.2f %.2f %.2f (L %.2f W %.2f)\n", m.head[0], m.head[1], m.head[2], m.tail[0], m.tail[1], m.tail[2], m.L, m.W);
}
