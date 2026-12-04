// Pedestrians from open-source (CC0) rigged models: a minimal GLB reader that skins the
// Walk / Run / Idle clips on the CPU and bakes each animation frame into its own mesh.
// The simulation then draws every person as one instance of the frame they are on.
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#include "meshbuild.h"
#include "crowd.h"
#include <functional>
#include <map>
#include <string>
using namespace mb;

namespace {
struct Acc { const uint8_t *p = nullptr; size_t stride = 0, count = 0; int comp = 0, n = 0; bool norm = false; };
struct Node { V3 t = {0, 0, 0}, s = {1, 1, 1}; simd_quatf r = simd_quaternion(0.f, 0.f, 0.f, 1.f); bool fixed = false; simd_float4x4 m = matrix_identity_float4x4; std::vector<int> kids; int parent = -1; };

struct GLB {
  NSData *data = nil;
  NSDictionary *j = nil;
  const uint8_t *bin = nullptr;
  bool load(NSString *path) {
    data = [[NSData alloc] initWithContentsOfFile:path];   // owned, so it is freed with the rig, not at exit
    if (data.length < 28) return false;
    const uint8_t *b = (const uint8_t *)data.bytes;
    if (memcmp(b, "glTF", 4) != 0) return false;
    uint32_t jl; memcpy(&jl, b + 12, 4);
    if (20 + size_t(jl) + 8 > data.length) return false;
    j = [NSJSONSerialization JSONObjectWithData:[NSData dataWithBytesNoCopy:(void *)(b + 20) length:jl freeWhenDone:NO] options:0 error:nil];
    bin = b + 20 + jl + 8;
    return [j isKindOfClass:[NSDictionary class]];
  }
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
};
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
simd_float4x4 trs(const Node &n) {
  if (n.fixed) return n.m;
  simd_float4x4 m = simd_matrix4x4(n.r);
  m.columns[0] *= n.s.x; m.columns[1] *= n.s.y; m.columns[2] *= n.s.z;
  m.columns[3] = simd_make_float4(n.t.x, n.t.y, n.t.z, 1);
  return m;
}

struct Rig {
  GLB g;
  std::vector<Node> nodes;
  std::vector<int> joints;
  std::vector<simd_float4x4> ibm, skinM;
  int meshNode = -1;
  std::vector<int> meshNodes;   // every mesh that hangs on the chosen skeleton
  mutable float curU = 0, curV = 0; mutable int curMat = -1;
  simd_float4x4 fit = matrix_identity_float4x4;   // model units → metres, feet on the ground, centred

  bool open(NSString *path, int wantSkin = -1) {
    if (!g.load(path)) return false;
    NSArray *ns = g.j[@"nodes"];
    nodes.resize(ns.count);
    for (NSUInteger i = 0; i < ns.count; i++) {
      NSDictionary *n = ns[i];
      Node &d = nodes[i];
      if (NSArray *t = n[@"translation"]) d.t = v3([t[0] floatValue], [t[1] floatValue], [t[2] floatValue]);
      if (NSArray *s = n[@"scale"]) d.s = v3([s[0] floatValue], [s[1] floatValue], [s[2] floatValue]);
      if (NSArray *r = n[@"rotation"]) d.r = simd_quaternion([r[0] floatValue], [r[1] floatValue], [r[2] floatValue], [r[3] floatValue]);
      if (NSArray *m = n[@"matrix"]) { d.fixed = true; for (int c = 0; c < 4; c++) for (int r = 0; r < 4; r++) d.m.columns[c][r] = [m[c * 4 + r] floatValue]; }
      for (NSNumber *k in n[@"children"]) d.kids.push_back(k.intValue);
      if (n[@"mesh"] && n[@"skin"] && (wantSkin < 0 ? meshNodes.empty() : [n[@"skin"] intValue] == wantSkin)) { if (meshNode < 0) meshNode = int(i); meshNodes.push_back(int(i)); }
    }
    for (size_t i = 0; i < nodes.size(); i++) for (int k : nodes[i].kids) if (k >= 0 && size_t(k) < nodes.size() && size_t(k) != i) nodes[size_t(k)].parent = int(i);
    if (meshNode < 0) return false;
    NSDictionary *skin = g.j[@"skins"][[ns[meshNode][@"skin"] intValue]];
    for (NSNumber *k in skin[@"joints"]) joints.push_back(k.intValue);
    Acc a = skin[@"inverseBindMatrices"] ? g.acc([skin[@"inverseBindMatrices"] intValue]) : Acc();
    for (size_t i = 0; i < joints.size(); i++) { simd_float4x4 m; for (int c = 0; c < 4; c++) for (int r = 0; r < 4; r++) m.columns[c][r] = rd(a, i, c * 4 + r); if (i >= a.count) m = matrix_identity_float4x4; ibm.push_back(m); }   // (absent: identity, as the format says)
    return true;
  }
  NSDictionary *clip(NSString *suffix) const {
    for (NSDictionary *a in g.j[@"animations"]) if ([a[@"name"] hasSuffix:suffix]) return a;
    return nil;
  }
  float length(NSDictionary *a) const {
    float t = 0;
    for (NSDictionary *s in a[@"samplers"]) { Acc in = g.acc([s[@"input"] intValue]); if (in.count) t = std::max(t, rd(in, in.count - 1, 0)); }
    return t;
  }
  // pose the skeleton at time t of a clip and work out the skinning matrices
  std::function<void(std::vector<Node> &)> tweak;   // optional: adjust the posed skeleton (generated motion)
  void pose(NSDictionary *a, float t) {
    std::vector<Node> P = nodes;
    NSArray *samplers = a[@"samplers"];
    for (NSDictionary *ch in a[@"channels"]) {
      NSDictionary *tg = ch[@"target"], *s = samplers[[ch[@"sampler"] intValue]];
      if (!tg[@"node"]) continue;
      if ([tg[@"node"] intValue] < 0 || size_t([tg[@"node"] intValue]) >= P.size()) continue;
      Node &n = P[size_t([tg[@"node"] intValue])];
      Acc in = g.acc([s[@"input"] intValue]), out = g.acc([s[@"output"] intValue]);
      if (!in.count) continue;
      size_t i1 = 0;
      while (i1 < in.count && rd(in, i1, 0) < t) i1++;
      size_t i0 = i1 > 0 ? i1 - 1 : 0;
      if (i1 >= in.count) i1 = in.count - 1;
      float t0 = rd(in, i0, 0), t1 = rd(in, i1, 0), f = t1 > t0 ? clampf01((t - t0) / (t1 - t0)) : 0;
      if ([s[@"interpolation"] isEqual:@"STEP"]) f = 0;
      NSString *path = tg[@"path"];
      n.fixed = false;
      if ([path isEqual:@"rotation"]) {
        simd_quatf q0 = simd_quaternion(rd(out, i0, 0), rd(out, i0, 1), rd(out, i0, 2), rd(out, i0, 3)), q1 = simd_quaternion(rd(out, i1, 0), rd(out, i1, 1), rd(out, i1, 2), rd(out, i1, 3));
        n.r = simd_slerp(simd_normalize(q0), simd_normalize(q1), f);
      } else {
        V3 a0 = v3(rd(out, i0, 0), rd(out, i0, 1), rd(out, i0, 2)), a1 = v3(rd(out, i1, 0), rd(out, i1, 1), rd(out, i1, 2)), v = a0 + (a1 - a0) * f;
        if ([path isEqual:@"translation"]) n.t = v; else if ([path isEqual:@"scale"]) n.s = v;
      }
    }
    if (tweak) tweak(P);
    std::vector<simd_float4x4> G(P.size());
    std::vector<char> done(P.size(), 0);
    std::function<void(int)> walk = [&](int i) {
      if (done[size_t(i)]) return;
      const Node &n = P[size_t(i)];
      if (n.parent >= 0) { walk(n.parent); G[size_t(i)] = simd_mul(G[size_t(n.parent)], trs(n)); } else G[size_t(i)] = trs(n);
      done[size_t(i)] = 1;
    };
    skinM.resize(joints.size());
    for (size_t k = 0; k < joints.size(); k++) { walk(joints[k]); skinM[k] = simd_mul(G[size_t(joints[k])], ibm[k]); }
  }
  static float clampf01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

  // skin every primitive in the current pose; `emit` gets (material name, position, normal) per vertex and the indices
  template <class V, class I> void skin(V vert, I tri) const {
    NSArray *mats = g.j[@"materials"];
    for (int mn : meshNodes) for (NSDictionary *pr in g.j[@"meshes"][[g.j[@"nodes"][mn][@"mesh"] intValue]][@"primitives"]) {
      NSDictionary *at = pr[@"attributes"];
      if (!at[@"POSITION"] || !at[@"JOINTS_0"] || !at[@"WEIGHTS_0"] || !pr[@"indices"]) continue;
      Acc P = g.acc([at[@"POSITION"] intValue]), J = g.acc([at[@"JOINTS_0"] intValue]), Wt = g.acc([at[@"WEIGHTS_0"] intValue]), ix = g.acc([pr[@"indices"] intValue]);
      bool hasN = at[@"NORMAL"] != nil, hasUV = at[@"TEXCOORD_0"] != nil;
      Acc N = hasN ? g.acc([at[@"NORMAL"] intValue]) : P, T = hasUV ? g.acc([at[@"TEXCOORD_0"] intValue]) : P;
      curMat = pr[@"material"] ? [pr[@"material"] intValue] : -1;
      NSString *name = pr[@"material"] ? mats[[pr[@"material"] intValue]][@"name"] : @"";
      std::string mat = name ? name.UTF8String : "";
      uint32_t base = vert(mat, v3(0, 0, 0), v3(0, 1, 0), true);
      for (size_t i = 0; i < P.count; i++) {
        simd_float4x4 M = simd_diagonal_matrix(simd_make_float4(0, 0, 0, 0));
        float ws = 0;
        for (int k = 0; k < 4; k++) {
          float w = rd(Wt, i, k);
          size_t jn = size_t(rd(J, i, k));
          if (w <= 0 || jn >= skinM.size()) continue;
          for (int c = 0; c < 4; c++) M.columns[c] += skinM[jn].columns[c] * w;
          ws += w;
        }
        if (ws <= 0) M = matrix_identity_float4x4; else if (fabsf(ws - 1) > 1e-3f) for (int c = 0; c < 4; c++) M.columns[c] /= ws;
        M = simd_mul(fit, M);
        simd_float4 p = simd_mul(M, simd_make_float4(rd(P, i, 0), rd(P, i, 1), rd(P, i, 2), 1));
        simd_float4 n = hasN ? simd_mul(M, simd_make_float4(rd(N, i, 0), rd(N, i, 1), rd(N, i, 2), 0)) : simd_make_float4(0, 1, 0, 0);
        V3 nn = v3(n.x, n.y, n.z);
        float nl = simd_length(nn);
        curU = hasUV ? rd(T, i, 0) : 0; curV = hasUV ? rd(T, i, 1) : 0;
        vert(mat, v3(p.x, p.y, p.z), nl > 1e-6f ? nn / nl : v3(0, 1, 0), false);
      }
      for (size_t i = 0; i + 2 < ix.count; i += 3) tri(base + uint32_t(rd(ix, i, 0)), base + uint32_t(rd(ix, i + 1, 0)), base + uint32_t(rd(ix, i + 2, 0)));
    }
  }
};
}  // namespace

void buildPeople(Scene &S, const char *dir) {
  // the real people: packed characters and motion capture (tools/peoplepack.mm). When they load, nothing below is needed.
  if (!getenv("NS_OLDPEDS") && crowd::load(S, [[[[NSString stringWithUTF8String:dir] stringByDeletingLastPathComponent] stringByAppendingPathComponent:@"people_packed"] UTF8String])) return;
  fprintf(stderr, "people: packed characters not found, using the simple figures\n");
  struct Look { const char *file; float height; std::map<std::string, uint32_t> colours; };
  // the shirt / dress stays white so each person can be tinted; trousers, hair and shoes vary by look
  const Look LOOKS[] = {
      {"man.glb", 1.72f, {{"Shirt", 0xffffff}, {"Skin", 0xd2a585}, {"Pants", 0x15161a}, {"Hair", 0x0c0a09}, {"Socks", 0xe6e4de}, {"Eyes", 0x101010}}},
      {"woman.glb", 1.6f, {{"Dress", 0xffffff}, {"Skin", 0xdcb293}, {"Shoes", 0x111111}, {"Hair", 0x0c0a09}, {"Eyes", 0x101010}}},
      {"man.glb", 1.78f, {{"Shirt", 0xffffff}, {"Skin", 0xc99878}, {"Pants", 0x2b3550}, {"Hair", 0x3a2a1c}, {"Socks", 0x141414}, {"Eyes", 0x101010}}},
      {"woman.glb", 1.56f, {{"Dress", 0xffffff}, {"Skin", 0xd4a788}, {"Shoes", 0x7a1420}, {"Hair", 0x4a3020}, {"Eyes", 0x101010}}},
  };
  size_t tris = 0;
  for (const Look &L : LOOKS) {
    Rig rig;
    NSString *path = [[NSString stringWithUTF8String:dir] stringByAppendingPathComponent:[NSString stringWithUTF8String:L.file]];
    if (!rig.open(path)) { fprintf(stderr, "people: cannot read %s (falling back to built-in figures)\n", path.UTF8String); S.people.clear(); return; }
    NSDictionary *walk = rig.clip(@"_Walk"), *run = rig.clip(@"_Run"), *idle = rig.clip(@"_Idle");
    if (!walk || !run || !idle) { fprintf(stderr, "people: %s lacks Walk/Run/Idle clips\n", L.file); S.people.clear(); return; }
    // measure the idle pose to scale the figure to its height and stand it on the ground
    rig.pose(idle, 0);
    V3 lo = v3(1e9f, 1e9f, 1e9f), hi = v3(-1e9f, -1e9f, -1e9f);
    rig.skin([&](const std::string &, V3 p, V3, bool start) { if (!start) { lo = simd_min(lo, p); hi = simd_max(hi, p); } return uint32_t(0); }, [](uint32_t, uint32_t, uint32_t) {});
    float sc = L.height / std::max(1e-6f, hi.y - lo.y);
    rig.fit = simd_mul(simd_diagonal_matrix(simd_make_float4(sc, sc, sc, 1)), matrix_identity_float4x4);
    rig.fit.columns[3] = simd_make_float4(-(lo.x + hi.x) / 2 * sc, -lo.y * sc, -(lo.z + hi.z) / 2 * sc, 1);

    auto bake = [&](NSDictionary *clip, float t) {
      rig.pose(clip, t);
      MeshRange r;
      r.first = uint32_t(S.idx.size());
      rig.skin(
          [&](const std::string &mat, V3 p, V3 n, bool start) {
            if (start) return uint32_t(S.verts.size());
            auto it = L.colours.find(mat);
            bool skin = mat == "Skin";
            return addVert(S, p, n, Surf{hex(it != L.colours.end() ? it->second : 0x808080), skin ? 0.6f : mat == "Hair" ? 0.5f : 0.85f});
          },
          [&](uint32_t a, uint32_t b, uint32_t c) { S.idx.insert(S.idx.end(), {a, b, c}); });
      r.count = uint32_t(S.idx.size()) - r.first;
      tris += r.count / 3;
      return r;
    };
    PedModel pm;
    const int NW = 16, NR = 12;
    float lw = rig.length(walk), lr = rig.length(run);
    for (int i = 0; i < NW; i++) pm.walk.push_back(bake(walk, lw * i / NW));
    for (int i = 0; i < NR; i++) pm.run.push_back(bake(run, lr * i / NR));
    pm.idle = bake(idle, 0);
    // reactions: clapping and jumping for spectators
    if (NSDictionary *clap = rig.clip(@"_Clapping")) { float l = rig.length(clap); for (int i = 0; i < 12; i++) pm.clap.push_back(bake(clap, l * i / 12)); }
    if (NSDictionary *jump = rig.clip(@"_Jump")) { float l = rig.length(jump); for (int i = 0; i < 12; i++) pm.jump.push_back(bake(jump, l * i / 12)); }
    S.people.push_back(pm);
  }
  if (getenv("NS_DEBUG") && !S.people.empty()) fprintf(stderr, "people: %zu looks, %zu triangles per figure\n", S.people.size(), size_t(S.people[0].idle.count / 3));
}
