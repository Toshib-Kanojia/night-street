// peoplepack: turns the Microsoft Rocketbox avatars (FBX, MIT licence) and a chosen list of their motion-capture
// clips into what the game loads at start-up:
//   assets/people_packed/clips.bin      every clip sampled at its own 30 frames a second as bone rotations,
//                                        with the forward travel and turning taken out and kept as separate tracks
//   assets/people_packed/<name>.ppk     one character: skeleton, three levels of detail with skin weights
//   assets/people_packed/tex_NN.png     two characters' pictures side by side (body, head, hair cut-outs)
//
// Build:  cc -O2 -c third_party/ufbx/ufbx.c -o build/ufbx.o
//         clang++ -std=c++17 -O2 -fobjc-arc -Ithird_party/meshoptimizer/src -Ithird_party/ufbx tools/peoplepack.mm build/ufbx.o third_party/meshoptimizer/src/*.cpp \
//                 -framework Foundation -framework ImageIO -framework CoreGraphics -framework UniformTypeIdentifiers -o build/peoplepack
// Run:    build/peoplepack assets/people_src/rocketbox assets/people_packed
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include "ufbx.h"
#include "meshoptimizer.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

// ---------------------------------------------------------------- file layout (read by src/crowd.cpp)
#pragma pack(push, 1)
struct ClipHdr { char name[40]; uint32_t frames; float fps; uint32_t kind; float stride, legLen, netYaw, hipH; uint32_t propHand; float pad[2]; };   // kind: 0 on the spot, 1 walk/run loop, 2 start/stop, 3 turn
struct PVert { float p[3]; float n[3]; float uv[2]; uint8_t col[4]; uint8_t bone[4]; uint8_t w[4]; uint32_t cut; };   // cut: 1 = hair card (alpha cut-out)
struct BoneRec { int16_t canon, parent; float t[3], q[4], inv[12]; };
struct CharHdr { char magic[4]; uint32_t version; char name[32]; uint32_t female; float legLen, height, groundY; uint32_t nBones, nLods, layer; char tex[32]; };
#pragma pack(pop)

static const int CELL = 512, BODY_H = 448, HEAD_H = 320, CUT_H = 256;   // one character's column of a 1024 x 1024 layer

// ---------------------------------------------------------------- small maths
struct Q { double x, y, z, w; };
static Q qmul(Q a, Q b) { return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z}; }
static Q qconj(Q a) { return {-a.x, -a.y, -a.z, a.w}; }
static Q qnorm(Q a) { double l = sqrt(a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w); return l > 0 ? Q{a.x / l, a.y / l, a.z / l, a.w / l} : Q{0, 0, 0, 1}; }
static Q qyaw(double a) { return {0, sin(a / 2), 0, cos(a / 2)}; }
static void qrot(Q q, const double v[3], double o[3]) {
  Q p = {v[0], v[1], v[2], 0}, r = qmul(qmul(q, p), qconj(q));
  o[0] = r.x; o[1] = r.y; o[2] = r.z;
}
static Q qslerp(Q a, Q b, double t) {
  double d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  if (d < 0) { b = {-b.x, -b.y, -b.z, -b.w}; d = -d; }
  if (d > 0.9995) return qnorm({a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t});
  double th = acos(d), s = sin(th), wa = sin((1 - t) * th) / s, wb = sin(t * th) / s;
  return {a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb, a.w * wa + b.w * wb};
}
static Q fromU(ufbx_quat q) { return {q.x, q.y, q.z, q.w}; }
static const Q ROOT_REST = {-0.5, -0.5, -0.5, 0.5};   // how Bip01 sits when the figure faces +z

// ---------------------------------------------------------------- pictures
struct Img { int w = 0, h = 0; std::vector<uint8_t> px; };
static Img loadImg(NSString *path) {
  Img t;
  CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], NULL);
  CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
  if (img) {
    t.w = int(CGImageGetWidth(img)); t.h = int(CGImageGetHeight(img));
    t.px.assign(size_t(t.w) * t.h * 4, 255);
    CGImageAlphaInfo ai = CGImageGetAlphaInfo(img);
    size_t bpp = CGImageGetBitsPerPixel(img) / 8, bpr = CGImageGetBytesPerRow(img);
    CFDataRef d = CGDataProviderCopyData(CGImageGetDataProvider(img));
    bool done = false;
    // the file's own bytes where possible, so the colour stored under transparent texels survives
    if (d && CGImageGetBitsPerComponent(img) == 8 && (bpp == 4 || bpp == 3) && size_t(CFDataGetLength(d)) >= bpr * (t.h - 1) + size_t(t.w) * bpp) {
      const uint8_t *s = CFDataGetBytePtr(d);
      bool first = bpp == 4 && (ai == kCGImageAlphaFirst || ai == kCGImageAlphaPremultipliedFirst || ai == kCGImageAlphaNoneSkipFirst);
      bool pre = ai == kCGImageAlphaPremultipliedFirst || ai == kCGImageAlphaPremultipliedLast, hasA = bpp == 4 && ai != kCGImageAlphaNoneSkipFirst && ai != kCGImageAlphaNoneSkipLast && ai != kCGImageAlphaNone;
      bool bgr = (CGImageGetBitmapInfo(img) & kCGBitmapByteOrderMask) == kCGBitmapByteOrder32Little;
      for (int y = 0; y < t.h; y++) for (int x = 0; x < t.w; x++) {
        const uint8_t *q = s + y * bpr + x * bpp; uint8_t *o = &t.px[(size_t(y) * t.w + x) * 4];
        uint8_t c[4];
        if (bpp == 3) { c[0] = q[0]; c[1] = q[1]; c[2] = q[2]; c[3] = 255; }
        else if (bgr) { c[0] = q[2]; c[1] = q[1]; c[2] = q[0]; c[3] = q[3]; }   // little-endian 32-bit: B G R A in memory
        else if (first) { c[0] = q[1]; c[1] = q[2]; c[2] = q[3]; c[3] = q[0]; }
        else { c[0] = q[0]; c[1] = q[1]; c[2] = q[2]; c[3] = q[3]; }
        uint8_t a = hasA ? c[3] : 255;
        for (int k = 0; k < 3; k++) o[k] = pre && a ? uint8_t(std::min(255, c[k] * 255 / a)) : c[k];
        o[3] = a;
      }
      done = true;
    }
    if (d) CFRelease(d);
    if (!done) {
      CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
      CGContextRef ctx = CGBitmapContextCreate(t.px.data(), t.w, t.h, 8, t.w * 4, cs, uint32_t(kCGImageAlphaNoneSkipLast));
      CGContextDrawImage(ctx, CGRectMake(0, 0, t.w, t.h), img);
      CGContextRelease(ctx); CGColorSpaceRelease(cs);
      for (size_t k = 3; k < t.px.size(); k += 4) t.px[k] = 255;
    }
    CGImageRelease(img);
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
// area-averaged copy of a whole picture into a rectangle of the layer; colour is weighted by alpha so cut-out edges keep the hair's own colour
static void blit(const Img &s, std::vector<uint8_t> &dst, int DW, int x0, int y0, int dw, int dh, bool keepAlpha) {
  for (int y = 0; y < dh; y++) for (int x = 0; x < dw; x++) {
    float fx0 = float(x) * s.w / dw, fx1 = float(x + 1) * s.w / dw, fy0 = float(y) * s.h / dh, fy1 = float(y + 1) * s.h / dh;
    double acc[3] = {0, 0, 0}, aw = 0, wsum = 0, plain[3] = {0, 0, 0};
    for (int yy = int(fy0); yy < std::min(s.h, int(ceilf(fy1))); yy++) for (int xx = int(fx0); xx < std::min(s.w, int(ceilf(fx1))); xx++) {
      float w = (std::min(fx1, float(xx + 1)) - std::max(fx0, float(xx))) * (std::min(fy1, float(yy + 1)) - std::max(fy0, float(yy)));
      if (w <= 0) continue;
      const uint8_t *q = &s.px[(size_t(yy) * s.w + xx) * 4];
      double a = keepAlpha ? q[3] / 255.0 : 1.0;
      for (int k = 0; k < 3; k++) { acc[k] += q[k] * w * a; plain[k] += q[k] * w; }
      aw += w * a; wsum += w;
    }
    uint8_t *o = &dst[(size_t(y0 + y) * DW + x0 + x) * 4];
    for (int k = 0; k < 3; k++) o[k] = uint8_t(std::min(255.0, (aw > 1e-6 ? acc[k] / aw : plain[k] / std::max(wsum, 1e-9)) + 0.5));
    o[3] = keepAlpha ? uint8_t(std::min(255.0, aw / std::max(wsum, 1e-9) * 255 + 0.5)) : 255;
  }
}
// colour from visible texels spreads into the fully transparent ones next to them (no pale fringe when the picture is filtered)
static void dilate(std::vector<uint8_t> &px, int DW, int x0, int y0, int w, int h) {
  std::vector<uint8_t> have(size_t(w) * h);
  for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) have[size_t(y) * w + x] = px[(size_t(y0 + y) * DW + x0 + x) * 4 + 3] > 8;
  for (int pass = 0; pass < 24; pass++) {
    std::vector<uint8_t> next = have;
    for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) if (!have[size_t(y) * w + x]) {
      int acc[3] = {0, 0, 0}, n = 0;
      for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
        int xx = x + dx, yy = y + dy;
        if (xx < 0 || yy < 0 || xx >= w || yy >= h || !have[size_t(yy) * w + xx]) continue;
        const uint8_t *q = &px[(size_t(y0 + yy) * DW + x0 + xx) * 4]; acc[0] += q[0]; acc[1] += q[1]; acc[2] += q[2]; n++;
      }
      if (n) { uint8_t *o = &px[(size_t(y0 + y) * DW + x0 + x) * 4]; o[0] = uint8_t(acc[0] / n); o[1] = uint8_t(acc[1] / n); o[2] = uint8_t(acc[2] / n); next[size_t(y) * w + x] = 1; }
    }
    have.swap(next);
  }
}

// ---------------------------------------------------------------- the shared skeleton and the clips
static std::vector<std::string> gBones;   // every character and clip is expressed in this list of bone names
static int canon(const char *name) { for (size_t i = 0; i < gBones.size(); i++) if (gBones[i] == name) return int(i); return -1; }

static ufbx_scene *load(NSString *path) {
  ufbx_load_opts o = {}; ufbx_error e;
  ufbx_scene *s = ufbx_load_file(path.fileSystemRepresentation, &o, &e);
  if (!s) fprintf(stderr, "cannot read %s: %s\n", path.UTF8String, e.description.data);
  return s;
}
static NSString *findClip(NSString *root, NSString *name) {
  for (NSString *d in @[@"all_animations_max_motextr_xy", @"all_animations_max_motextr_xyz", @"all_animations_max_motextr_static"]) {
    NSString *p = [NSString stringWithFormat:@"%@/Assets/Animations/%@/%@.max.fbx", root, d, name];
    if ([[NSFileManager defaultManager] fileExistsAtPath:p]) return p;
  }
  return nil;
}

static bool packClip(NSString *path, const char *name, FILE *out, FILE *log) {
  ufbx_scene *M = load(path);
  if (!M || !M->anim_stacks.count) return false;
  ufbx_anim_stack *st = M->anim_stacks.data[0];
  double t0 = st->time_begin, dur = st->time_end - st->time_begin;
  int N = std::max(2, int(lround(dur * 30)) + 1);
  std::string nm = name;
  bool sit = nm.find("sit_") != std::string::npos;
  int kind = nm.find("turn_") != std::string::npos ? 3 : (nm.find("walk_start") != std::string::npos || nm.find("walk_stop") != std::string::npos) ? 2 : (nm.find("_walk_") != std::string::npos || nm.find("_run_") != std::string::npos) ? 1 : 0;
  size_t NB = gBones.size();
  std::vector<ufbx_node *> node(NB);
  int missing = 0;
  for (size_t b = 0; b < NB; b++) { node[b] = ufbx_find_node(M, gBones[b].c_str()); if (!node[b]) missing++; }
  ufbx_node *root = node[0], *lf = ufbx_find_node(M, "Bip01 L Foot"), *rf = ufbx_find_node(M, "Bip01 R Foot"), *lh = ufbx_find_node(M, "Bip01 L Hand"), *rh = ufbx_find_node(M, "Bip01 R Hand");
  ufbx_node *tn[3] = {ufbx_find_node(M, "Bip01 Spine"), ufbx_find_node(M, "Bip01 L Thigh"), ufbx_find_node(M, "Bip01 R Thigh")};
  ufbx_node *calf = ufbx_find_node(M, "Bip01 L Calf");
  if (!root || !lf || !rf || !lh || !rh || !tn[0] || !tn[1] || !tn[2] || !calf) { fprintf(stderr, "%s: not a Biped clip\n", name); ufbx_free_scene(M); return false; }
  std::vector<double> rp(N * 3), yaw(N), tr(N * 9), foot(N), adv(N, 0);
  std::vector<Q> q(size_t(N) * NB);
  double handDiff = 0;
  auto world = [&](ufbx_node *n, double t) {   // world matrix of a node at time t, by walking up the tree
    ufbx_matrix m = ufbx_identity_matrix;
    for (ufbx_node *k = n; k; k = k->parent) { ufbx_transform x = ufbx_evaluate_transform(st->anim, k, t); ufbx_matrix l = ufbx_transform_to_matrix(&x); m = ufbx_matrix_mul(&l, &m); }
    return m;
  };
  for (int f = 0; f < N; f++) {
    double t = t0 + std::min(dur, f / 30.0);
    ufbx_transform rt = ufbx_evaluate_transform(st->anim, root, t);
    Q rq = fromU(rt.rotation), D = qmul(rq, qconj(ROOT_REST));
    double fz[3] = {0, 0, 1}, fw[3]; qrot(D, fz, fw);
    double y = atan2(fw[0], fw[2]);
    if (f > 0) { while (y - yaw[f - 1] > M_PI) y -= 2 * M_PI; while (y - yaw[f - 1] < -M_PI) y += 2 * M_PI; }
    yaw[f] = y;
    rp[f * 3] = rt.translation.x; rp[f * 3 + 1] = rt.translation.y; rp[f * 3 + 2] = rt.translation.z;
    for (size_t b = 0; b < NB; b++) q[size_t(f) * NB + b] = node[b] ? fromU(ufbx_evaluate_transform(st->anim, node[b], t).rotation) : Q{0, 0, 0, 0};
    q[size_t(f) * NB] = qmul(qyaw(-y), rq);   // the root with its turning taken out
    for (int k = 0; k < 3; k++) { ufbx_vec3 v = ufbx_evaluate_transform(st->anim, tn[k], t).translation; tr[f * 9 + k * 3] = v.x; tr[f * 9 + k * 3 + 1] = v.y; tr[f * 9 + k * 3 + 2] = v.z; }
    ufbx_matrix ml = world(lf, t), mr = world(rf, t), hl = world(lh, t), hr = world(rh, t);
    foot[f] = (ml.m03 - mr.m03) * sin(y) + (ml.m23 - mr.m23) * cos(y);
    handDiff += (hr.m13 - hl.m13) / N;
  }
  double legLen = ufbx_evaluate_transform(st->anim, calf, t0).translation.x + ufbx_evaluate_transform(st->anim, lf, t0).translation.x;
  double x0 = rp[0], z0 = rp[2], stride = 0, netYaw = yaw[N - 1] - yaw[0];
  if (kind == 1 || kind == 2) {   // walking: forward travel becomes its own track, and the figure itself stays over the origin
    stride = rp[(N - 1) * 3 + 2] - z0;
    for (int f = 0; f < N; f++) { adv[f] = rp[f * 3 + 2] - z0; rp[f * 3 + 2] = 0; rp[f * 3] -= x0; }
  } else if (kind == 3) {   // turning on the spot: any drift is spread over the clip
    double dx = rp[(N - 1) * 3] - x0, dz = rp[(N - 1) * 3 + 2] - z0;
    for (int f = 0; f < N; f++) { double u = double(f) / (N - 1); rp[f * 3] -= x0 + dx * u; rp[f * 3 + 2] -= z0 + dz * u; }
  } else if (!sit) for (int f = 0; f < N; f++) { rp[f * 3] -= x0; rp[f * 3 + 2] -= z0; }
  if (kind == 1 || kind == 3) {   // a walk keeps only its sway about straight ahead; a turn is measured from where it starts
    double y0 = yaw[0];
    if (kind == 1) { y0 = 0; for (int f = 0; f < N; f++) y0 += yaw[f] / N; }
    for (int f = 0; f < N; f++) yaw[f] -= y0;
  }
  if (kind == 1 || kind == 0) {   // a loop must end exactly where it began: the small remaining difference is spread over the whole clip
    for (int f = 0; f < N; f++) {
      double u = double(f) / (N - 1);
      for (int k = 0; k < 3; k++) if (!(kind == 1 && k == 2)) rp[f * 3 + k] += (rp[k] - rp[(N - 1) * 3 + k]) * u;
    }
    std::vector<double> tr0(tr.begin(), tr.begin() + 9), trN(tr.end() - 9, tr.end());
    double yawN = yaw[N - 1], yaw0 = yaw[0], footN = foot[N - 1], foot0 = foot[0];
    std::vector<Q> qN(q.end() - NB, q.end());
    for (int f = 0; f < N; f++) {
      double u = double(f) / (N - 1);
      yaw[f] += (yaw0 - yawN) * u; foot[f] += (foot0 - footN) * u;
      for (int k = 0; k < 9; k++) tr[f * 9 + k] += (tr0[k] - trN[k]) * u;
      for (size_t b = 0; b < NB; b++) {
        if (!node[b]) continue;
        Q d = qmul(q[b], qconj(qN[b]));   // takes the last frame onto the first
        if (d.w < 0) d = {-d.x, -d.y, -d.z, -d.w};
        q[size_t(f) * NB + b] = qnorm(qmul(qslerp({0, 0, 0, 1}, d, u), q[size_t(f) * NB + b]));
      }
    }
  }
  ClipHdr h = {};
  strncpy(h.name, name, sizeof(h.name) - 1);
  h.frames = uint32_t(N); h.fps = 30; h.kind = uint32_t(kind); h.stride = float(stride); h.legLen = float(legLen); h.netYaw = float(netYaw); h.hipH = float(rp[1]);
  h.propHand = handDiff > 6 ? 1 : handDiff < -6 ? 2 : 0;
  fwrite(&h, sizeof(h), 1, out);
  std::vector<float> fl;
  for (int f = 0; f < N; f++) {
    for (int k = 0; k < 3; k++) fl.push_back(float(rp[f * 3 + k]));
    fl.push_back(float(adv[f])); fl.push_back(float(yaw[f])); fl.push_back(float(foot[f]));
    for (int k = 0; k < 9; k++) fl.push_back(float(tr[f * 9 + k]));
  }
  // bones that never move in this clip (most of the face, often the fingers) are stored once
  for (int f = 1; f < N; f++) for (size_t b = 0; b < NB; b++) {
    Q &v = q[size_t(f) * NB + b], p = q[size_t(f - 1) * NB + b];
    if (p.x * v.x + p.y * v.y + p.z * v.z + p.w * v.w < 0) v = {-v.x, -v.y, -v.z, -v.w};   // neighbouring frames on the same side, so they can be mixed directly
  }
  std::vector<uint8_t> moving;
  for (size_t b = 0; b < NB; b++) {
    double d = 0;
    for (int f = 1; f < N; f++) { Q v = q[size_t(f) * NB + b], p = q[b]; d = std::max({d, fabs(v.x - p.x), fabs(v.y - p.y), fabs(v.z - p.z), fabs(v.w - p.w)}); }
    if (d > 0.0015 || b == 0) moving.push_back(uint8_t(b));
  }
  auto put = [](std::vector<int16_t> &o, Q v) { o.push_back(int16_t(lround(v.x * 32767))); o.push_back(int16_t(lround(v.y * 32767))); o.push_back(int16_t(lround(v.z * 32767))); o.push_back(int16_t(lround(v.w * 32767))); };
  uint32_t nMoving = uint32_t(moving.size());
  fwrite(&nMoving, 4, 1, out); fwrite(moving.data(), 1, moving.size(), out);
  std::vector<int16_t> qs;
  for (size_t b = 0; b < NB; b++) put(qs, q[b]);
  fwrite(qs.data(), sizeof(int16_t), qs.size(), out);
  fwrite(fl.data(), sizeof(float), fl.size(), out);
  qs.clear();
  for (int f = 0; f < N; f++) for (uint8_t b : moving) put(qs, q[size_t(f) * NB + b]);
  fwrite(qs.data(), sizeof(int16_t), qs.size(), out);
  fprintf(log, "%-34s kind %d  %4d frames (%5.2f s)  stride %6.1f cm (%.2f m/s)  turn %6.1f deg  leg %.1f  hip %.1f  prop hand %u  bones missing %d  moving %u\n", name, kind, N, dur, stride, stride / 100 / dur, netYaw * 180 / M_PI, legLen, rp[1],
          h.propHand, missing, nMoving);
  ufbx_free_scene(M);
  return true;
}

// ---------------------------------------------------------------- one character
struct Lod { std::vector<PVert> v; std::vector<uint32_t> idx; uint32_t cutCount = 0; };

static bool packChar(NSString *dir, NSString *name, NSString *outDir, int number, std::vector<uint8_t> &layer, FILE *log) {
  ufbx_scene *A = load([NSString stringWithFormat:@"%@/Export/%@.fbx", dir, name]);
  if (!A || !A->meshes.count) return false;
  ufbx_mesh *mesh = A->meshes.data[0];
  for (size_t i = 1; i < A->meshes.count; i++) if (A->meshes.data[i]->num_triangles > mesh->num_triangles) mesh = A->meshes.data[i];
  if (!mesh->skin_deformers.count) { fprintf(stderr, "%s: no skin\n", name.UTF8String); return false; }
  ufbx_skin_deformer *sk = mesh->skin_deformers.data[0];
  // bones, parents first (ufbx lists nodes that way)
  std::vector<ufbx_node *> bn;
  for (size_t i = 0; i < A->nodes.count; i++) { ufbx_node *n = A->nodes.data[i]; if (n->bone || !strcmp(n->name.data, "Bip01")) bn.push_back(n); }
  if (gBones.empty()) for (auto *n : bn) gBones.push_back(n->name.data);
  auto bidx = [&](ufbx_node *n) { for (size_t i = 0; i < bn.size(); i++) if (bn[i] == n) return int(i); return -1; };
  std::vector<BoneRec> bones(bn.size());
  std::vector<ufbx_matrix> W(bn.size()), SK(bn.size());
  int extra = 0;
  for (size_t i = 0; i < bn.size(); i++) {
    BoneRec &b = bones[i]; ufbx_node *n = bn[i];
    b.canon = int16_t(canon(n->name.data)); b.parent = int16_t(n->parent ? bidx(n->parent) : -1);
    if (b.canon < 0) extra++;
    ufbx_transform t = n->local_transform;
    b.t[0] = float(t.translation.x); b.t[1] = float(t.translation.y); b.t[2] = float(t.translation.z);
    b.q[0] = float(t.rotation.x); b.q[1] = float(t.rotation.y); b.q[2] = float(t.rotation.z); b.q[3] = float(t.rotation.w);
    const float id[12] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0}; memcpy(b.inv, id, sizeof(id));
    ufbx_matrix l = ufbx_transform_to_matrix(&t);
    W[i] = b.parent >= 0 ? ufbx_matrix_mul(&W[size_t(b.parent)], &l) : l;
    SK[i] = W[i];
  }
  std::vector<int> clusterBone(sk->clusters.count, 0);
  for (size_t c = 0; c < sk->clusters.count; c++) {
    ufbx_skin_cluster *cl = sk->clusters.data[c];
    int bi = bidx(cl->bone_node);
    if (bi < 0) { fprintf(stderr, "%s: cluster on a non-bone node %s\n", name.UTF8String, cl->bone_node->name.data); bi = 0; }
    clusterBone[c] = bi;
    const ufbx_matrix &m = cl->geometry_to_bone;
    float *o = bones[size_t(bi)].inv;
    o[0] = float(m.m00); o[1] = float(m.m10); o[2] = float(m.m20); o[3] = float(m.m01); o[4] = float(m.m11); o[5] = float(m.m21);
    o[6] = float(m.m02); o[7] = float(m.m12); o[8] = float(m.m22); o[9] = float(m.m03); o[10] = float(m.m13); o[11] = float(m.m23);
    SK[size_t(bi)] = ufbx_matrix_mul(&W[size_t(bi)], &m);
  }
  // pictures → this character's column of the layer
  int x0 = (number % 2) * CELL;
  std::string prefix;
  std::vector<int> region(mesh->materials.count, 0);   // 0 body, 1 head, 2 hair cut-out, -1 dropped
  for (size_t i = 0; i < mesh->materials.count; i++) {
    std::string mn = mesh->materials.data[i]->name.data;
    region[i] = mn.find("glasses") != std::string::npos ? -1 : mn.find("opacity") != std::string::npos ? 2 : mn.find("head") != std::string::npos ? 1 : 0;
    if (region[i] == 0 && mn.find("_body") != std::string::npos) prefix = mn.substr(0, mn.find("_body"));
    fprintf(log, "  material %s -> %d\n", mn.c_str(), region[i]);
  }
  const int RY[3] = {0, BODY_H, BODY_H + HEAD_H}, RH[3] = {BODY_H, HEAD_H, CUT_H};
  const char *RN[3] = {"body", "head", "opacity"};
  bool haveCut = false;
  for (int r = 0; r < 3; r++) {
    Img im = loadImg([NSString stringWithFormat:@"%@/Textures/%s_%s_color.tga", dir, prefix.c_str(), RN[r]]);
    if (!im.w) { fprintf(log, "  no %s picture\n", RN[r]); if (r < 2) return false; continue; }
    blit(im, layer, 1024, x0, RY[r], CELL, RH[r], r == 2);
    if (r == 2) { dilate(layer, 1024, x0, RY[r], CELL, RH[r]); haveCut = true; }
  }
  // vertices: one per (position, uv, picture)
  struct Key { uint32_t p, uv; int r; bool operator<(const Key &o) const { return p != o.p ? p < o.p : uv != o.uv ? uv < o.uv : r < o.r; } };
  std::map<Key, uint32_t> seen;
  std::vector<PVert> verts; std::vector<double> nacc;
  std::vector<uint32_t> idxSkin, idxCut, tri(mesh->max_face_triangles * 3);
  for (size_t fi = 0; fi < mesh->faces.count; fi++) {
    int r = mesh->face_material.count ? region[mesh->face_material.data[fi]] : 0;
    if (r < 0 || (r == 2 && !haveCut)) continue;
    uint32_t nt = ufbx_triangulate_face(tri.data(), tri.size(), mesh, mesh->faces.data[fi]);
    for (uint32_t k = 0; k < nt * 3; k++) {
      uint32_t ix = tri[k];
      Key key{mesh->vertex_indices.data[ix], mesh->vertex_uv.exists ? mesh->vertex_uv.indices.data[ix] : 0, r};
      auto it = seen.find(key);
      if (it == seen.end()) {
        PVert v = {};
        ufbx_vec3 p = mesh->vertices.data[key.p];
        v.p[0] = float(p.x); v.p[1] = float(p.y); v.p[2] = float(p.z);
        ufbx_vec2 uv = mesh->vertex_uv.exists ? ufbx_get_vertex_vec2(&mesh->vertex_uv, ix) : ufbx_vec2{0, 0};
        float u = float(uv.x - floor(uv.x)), vv = float(uv.y - floor(uv.y));
        if (uv.x == 1.0) u = 1; if (uv.y == 1.0) vv = 1;
        u = std::clamp(u, 0.5f / CELL, 1 - 0.5f / CELL); vv = std::clamp(1 - vv, 0.5f / RH[r], 1 - 0.5f / RH[r]);
        v.uv[0] = (x0 + u * CELL) / 1024.f; v.uv[1] = (RY[r] + vv * RH[r]) / 1024.f;
        v.cut = r == 2;
        // the four strongest bones
        ufbx_skin_vertex sv = sk->vertices.data[key.p];
        std::vector<std::pair<float, int>> ws;
        for (uint32_t w = 0; w < sv.num_weights; w++) { ufbx_skin_weight sw = sk->weights.data[sv.weight_begin + w]; ws.push_back({float(sw.weight), clusterBone[sw.cluster_index]}); }
        std::sort(ws.begin(), ws.end(), [](auto &a, auto &b) { return a.first > b.first; });
        if (ws.size() > 4) ws.resize(4);
        if (ws.empty()) ws.push_back({1.f, 0});
        float sum = 0; for (auto &w : ws) sum += w.first;
        int left = 255;
        for (size_t w = 0; w < ws.size(); w++) { int q = w + 1 == ws.size() ? left : std::min(left, int(lround(ws[w].first / sum * 255))); v.w[w] = uint8_t(q); v.bone[w] = uint8_t(ws[w].second); left -= q; }
        if (left > 0) v.w[0] = uint8_t(v.w[0] + left);
        it = seen.insert({key, uint32_t(verts.size())}).first;
        verts.push_back(v); nacc.insert(nacc.end(), {0, 0, 0});
      }
      ufbx_vec3 n = ufbx_get_vertex_vec3(&mesh->vertex_normal, ix);
      nacc[it->second * 3] += n.x; nacc[it->second * 3 + 1] += n.y; nacc[it->second * 3 + 2] += n.z;
      (r == 2 ? idxCut : idxSkin).push_back(it->second);
    }
  }
  double lo = 1e9, hi = -1e9;
  for (size_t i = 0; i < verts.size(); i++) {
    PVert &v = verts[i];
    double l = sqrt(nacc[i * 3] * nacc[i * 3] + nacc[i * 3 + 1] * nacc[i * 3 + 1] + nacc[i * 3 + 2] * nacc[i * 3 + 2]);
    for (int k = 0; k < 3; k++) v.n[k] = l > 1e-9 ? float(nacc[i * 3 + k] / l) : (k == 2 ? 1.f : 0.f);
    const uint8_t *px = &layer[(size_t(std::min(1023, int(v.uv[1] * 1024))) * 1024 + size_t(std::min(1023, int(v.uv[0] * 1024)))) * 4];
    v.col[0] = px[0]; v.col[1] = px[1]; v.col[2] = px[2]; v.col[3] = 255;
    double y = 0;   // height of this vertex in the rest pose
    for (int k = 0; k < 4; k++) if (v.w[k]) { ufbx_vec3 q = ufbx_transform_position(&SK[v.bone[k]], ufbx_vec3{v.p[0], v.p[1], v.p[2]}); y += q.y * v.w[k] / 255.0; }
    if (!v.cut) { lo = std::min(lo, y); hi = std::max(hi, y); }
  }
  // three levels of detail: everything, about 3000 triangles, about 900 (no hair cards)
  std::vector<float> pos(verts.size() * 3);
  for (size_t i = 0; i < verts.size(); i++) memcpy(&pos[i * 3], verts[i].p, 12);
  Lod lods[3];
  const size_t TARGET[3] = {0, 3000, 900};
  for (int l = 0; l < 3; l++) {
    std::vector<uint32_t> ix = idxSkin;
    if (l > 0 && idxSkin.size() / 3 > TARGET[l]) {
      std::vector<uint32_t> dst(idxSkin.size());
      float err = 0;
      size_t n = meshopt_simplify(dst.data(), idxSkin.data(), idxSkin.size(), pos.data(), verts.size(), 12, TARGET[l] * 3, l == 1 ? 0.05f : 0.2f, 0, &err);
      dst.resize(n); ix.swap(dst);
    }
    size_t skinCount = ix.size();
    if (l < 2) ix.insert(ix.end(), idxCut.begin(), idxCut.end());
    lods[l].cutCount = uint32_t(ix.size() - skinCount);
    std::vector<uint32_t> remap(verts.size(), UINT32_MAX);
    for (uint32_t i : ix) { if (remap[i] == UINT32_MAX) { remap[i] = uint32_t(lods[l].v.size()); lods[l].v.push_back(verts[i]); } lods[l].idx.push_back(remap[i]); }
  }
  ufbx_node *calf = ufbx_find_node(A, "Bip01 L Calf"), *foot = ufbx_find_node(A, "Bip01 L Foot");
  CharHdr h = {};
  memcpy(h.magic, "NSPK", 4); h.version = 1;
  strncpy(h.name, name.UTF8String, sizeof(h.name) - 1);
  h.female = [name containsString:@"Female"];
  h.legLen = calf && foot ? float(calf->local_transform.translation.x + foot->local_transform.translation.x) : 82.f;
  h.height = float(hi - lo) * 0.01f; h.groundY = float(lo);
  h.nBones = uint32_t(bones.size()); h.nLods = 3; h.layer = uint32_t(number % 2);
  snprintf(h.tex, sizeof(h.tex), "tex_%02d.png", number / 2);
  FILE *f = fopen([NSString stringWithFormat:@"%@/%@.ppk", outDir, name].fileSystemRepresentation, "wb");
  if (!f) return false;
  fwrite(&h, sizeof(h), 1, f);
  fwrite(bones.data(), sizeof(BoneRec), bones.size(), f);
  for (auto &l : lods) {
    uint32_t n[3] = {uint32_t(l.v.size()), uint32_t(l.idx.size()), l.cutCount};
    fwrite(n, 4, 3, f); fwrite(l.v.data(), sizeof(PVert), l.v.size(), f); fwrite(l.idx.data(), 4, l.idx.size(), f);
  }
  fclose(f);
  fprintf(log, "%-22s %s  %zu bones (%d not in the shared list)  height %.2f m  ground %.1f cm  leg %.1f  triangles %zu / %zu / %zu  vertices %zu / %zu / %zu  hair cards %u\n", name.UTF8String, h.female ? "f" : "m", bones.size(), extra, h.height, h.groundY, h.legLen,
          lods[0].idx.size() / 3, lods[1].idx.size() / 3, lods[2].idx.size() / 3, lods[0].v.size(), lods[1].v.size(), lods[2].v.size(), lods[0].cutCount / 3);
  ufbx_free_scene(A);
  return true;
}

int main(int argc, const char *argv[]) {
  @autoreleasepool {
    if (argc < 3) { fprintf(stderr, "usage: peoplepack <rocketbox dir> <out dir>\n"); return 1; }
    NSString *root = [NSString stringWithUTF8String:argv[1]], *outDir = [NSString stringWithUTF8String:argv[2]];
    [[NSFileManager defaultManager] createDirectoryAtPath:outDir withIntermediateDirectories:YES attributes:nil error:nil];
    FILE *log = stdout;
    // characters: every avatar that has been downloaded, in name order
    NSMutableArray<NSString *> *dirs = [NSMutableArray array];
    for (NSString *grp in @[@"Adults", @"Professions"]) {
      NSString *g = [NSString stringWithFormat:@"%@/Assets/Avatars/%@", root, grp];
      for (NSString *n in [[[NSFileManager defaultManager] contentsOfDirectoryAtPath:g error:nil] sortedArrayUsingSelector:@selector(compare:)])
        if ([[NSFileManager defaultManager] fileExistsAtPath:[NSString stringWithFormat:@"%@/%@/Export/%@.fbx", g, n, n]]) [dirs addObject:[g stringByAppendingPathComponent:n]];
    }
    std::vector<uint8_t> layer;
    int number = 0;
    NSMutableString *list = [NSMutableString string];
    for (NSString *d in dirs) {
      if (number % 2 == 0) layer.assign(size_t(1024) * 1024 * 4, 0);
      if (!packChar(d, d.lastPathComponent, outDir, number, layer, log)) { fprintf(stderr, "skipped %s\n", d.lastPathComponent.UTF8String); continue; }
      [list appendFormat:@"%@.ppk\n", d.lastPathComponent];
      if (number % 2 == 1 || d == dirs.lastObject) savePNG([NSString stringWithFormat:@"%@/tex_%02d.png", outDir, number / 2], layer, 1024, 1024);
      number++;
    }
    if (number % 2 == 1) savePNG([NSString stringWithFormat:@"%@/tex_%02d.png", outDir, number / 2], layer, 1024, 1024);
    [list writeToFile:[outDir stringByAppendingPathComponent:@"characters.txt"] atomically:YES encoding:NSUTF8StringEncoding error:nil];

    // clips, for men and for women
    static const char *CLIPS[] = {
        "walk_neutral_01", "walk_neutral_02", "walk_neutral_03", "walk_slow_01", "walk_slow_02", "walk_stroll_01", "walk_stroll_02", "walk_fast_01", "walk_fast_02",
        "run_slow_01", "run_neutral_01", "run_fast_01", "walk_start", "walk_stop", "turn_left_180", "turn_right_180", "turn_left_90", "turn_right_90",
        "idle_neutral_01", "idle_neutral_02", "idle_neutral_03", "idle_waiting_01", "idle_waiting_02", "idle_look_around_01", "idle_look_around_02", "idle_breathe_01",
        "idle_shake_leg_01", "idle_scratch_head_01", "idle_yawn_01", "idle_touch_hair_01",
        "cell_phone_textmessage", "cell_phone_talk_01", "cell_phone_talk_02", "cell_phone_listen_01", "umbrella_idle_01", "umbrella_idle_02",
        "gestic_talk_neutral_01", "gestic_talk_neutral_02", "gestic_talk_relaxed_01", "gestic_listen_neutral_01", "gestic_listen_relaxed_01", "gestic_laugh_low",
        "hold_bag_idle", "hold_bag_idle_01", "drink_idle", "take_picture", "wave_01", "claphands_01", "cheer_01",
        "sit_chair_idle_neutral_01", "sit_chair_idle_look_around", "sit_chair_idle_waiting_01", "headphones_idle"};
    FILE *cf = fopen([outDir stringByAppendingPathComponent:@"clips.bin"].fileSystemRepresentation, "wb");
    if (!cf || gBones.empty()) { fprintf(stderr, "nothing packed\n"); return 1; }
    uint32_t head[4] = {0x4C43534E, 1, uint32_t(gBones.size()), 0};   // 'NSCL', version, bones, clips (filled in at the end)
    fwrite(head, 4, 4, cf);
    for (auto &b : gBones) { char nm[32] = {}; strncpy(nm, b.c_str(), 31); fwrite(nm, 1, 32, cf); }
    uint32_t count = 0;
    for (const char *sex : {"m", "f"}) for (const char *c : CLIPS) {
      NSString *nm = [NSString stringWithFormat:@"%s_%s", sex, c], *p = findClip(root, nm);
      if (!p) continue;
      if (packClip(p, nm.UTF8String, cf, log)) count++;
    }
    head[3] = count;
    fseek(cf, 0, SEEK_SET); fwrite(head, 4, 4, cf); fclose(cf);
    fprintf(log, "%d characters, %u clips\n", number, count);
  }
  return 0;
}
