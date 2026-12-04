// plantbake: turns a film-quality tree model (glTF, millions of triangles) into the picture the game plants.
//   plantbake <folder> <name> <out.png> [mesh index, default 0; -1 = every mesh]
// The tree is drawn twice, from the front and from the side, into one 1024 x 768 image (two 512 x 768 cells) with a
// transparent background. The game stands the two pictures up as a pair of crossed cards. A side file <out>.txt records
// the tree's real height and how much of the cell's height it fills.
// Build:  clang++ -std=c++17 -O2 -fobjc-arc tools/plantbake.mm -framework Foundation -framework ImageIO -framework CoreGraphics -framework UniformTypeIdentifiers -o build/plantbake
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

struct Tex { int w = 0, h = 0; std::vector<uint8_t> px; };
static Tex loadTex(NSString *path) {
  Tex t;
  CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], NULL);
  CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
  if (img) {
    t.w = int(CGImageGetWidth(img)); t.h = int(CGImageGetHeight(img));
    t.px.assign(size_t(t.w) * t.h * 4, 255);
    CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    CGContextRef ctx = CGBitmapContextCreate(t.px.data(), t.w, t.h, 8, t.w * 4, cs, uint32_t(kCGImageAlphaNoneSkipLast));
    CGContextDrawImage(ctx, CGRectMake(0, 0, t.w, t.h), img);
    CGContextRelease(ctx); CGColorSpaceRelease(cs); CGImageRelease(img);
  }
  if (src) CFRelease(src);
  return t;
}

int main(int argc, const char *argv[]) {
  @autoreleasepool {
    if (argc < 4) { fprintf(stderr, "usage: plantbake <folder> <name> <out.png> [mesh]\n"); return 2; }
    NSString *dir = [NSString stringWithUTF8String:argv[1]], *name = [NSString stringWithUTF8String:argv[2]], *out = [NSString stringWithUTF8String:argv[3]];
    int only = argc > 4 ? atoi(argv[4]) : 0;
    NSData *jd = [NSData dataWithContentsOfFile:[dir stringByAppendingPathComponent:[name stringByAppendingString:@".gltf"]]];
    NSDictionary *g = jd ? [NSJSONSerialization JSONObjectWithData:jd options:0 error:nil] : nil;
    if (![g isKindOfClass:[NSDictionary class]]) { fprintf(stderr, "cannot read the model\n"); return 1; }
    NSArray *buffers = g[@"buffers"], *views = g[@"bufferViews"], *accs = g[@"accessors"], *meshes = g[@"meshes"], *mats = g[@"materials"], *texs = g[@"textures"], *imgs = g[@"images"];
    NSData *bin = [NSData dataWithContentsOfFile:[dir stringByAppendingPathComponent:buffers[0][@"uri"]] options:NSDataReadingMappedIfSafe error:nil];
    if (!bin) { fprintf(stderr, "cannot read the geometry\n"); return 1; }
    const uint8_t *B = (const uint8_t *)bin.bytes; const size_t BN = bin.length;
    struct Acc { const uint8_t *p = nullptr; size_t stride = 0, count = 0; int comp = 0; };
    auto acc = [&](id idx, size_t elem) {
      Acc a; if (!idx) return a;
      NSDictionary *d = accs[[idx intValue]], *v = views[[d[@"bufferView"] intValue]];
      a.comp = [d[@"componentType"] intValue]; a.count = [d[@"count"] unsignedLongValue];
      a.stride = v[@"byteStride"] ? [v[@"byteStride"] unsignedLongValue] : elem;
      size_t off = [v[@"byteOffset"] unsignedLongValue] + [d[@"byteOffset"] unsignedLongValue];
      if (off > BN || a.count == 0 || off + (a.count - 1) * a.stride + elem > BN) { a.count = 0; return a; }
      a.p = B + off; return a;
    };
    std::vector<Tex> diff(mats.count);
    for (NSUInteger m = 0; m < mats.count; m++) {
      NSDictionary *bt = mats[m][@"pbrMetallicRoughness"][@"baseColorTexture"];
      if (!bt) continue;
      NSString *uri = imgs[[texs[[bt[@"index"] intValue]][@"source"] intValue]][@"uri"];
      if (uri) diff[m] = loadTex([dir stringByAppendingPathComponent:uri]);
    }
    // the tree's size
    float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    for (NSUInteger mi = 0; mi < meshes.count; mi++) {
      if (only >= 0 && int(mi) != only) continue;
      for (NSDictionary *pr in meshes[mi][@"primitives"]) {
        Acc P = acc(pr[@"attributes"][@"POSITION"], 12);
        for (size_t i = 0; i < P.count; i++) { float v[3]; memcpy(v, P.p + i * P.stride, 12); for (int k = 0; k < 3; k++) { lo[k] = std::min(lo[k], v[k]); hi[k] = std::max(hi[k], v[k]); } }
      }
    }
    const int CW = 512, CH = 768, W = CW * 2;
    float cx = (lo[0] + hi[0]) / 2, cz = (lo[2] + hi[2]) / 2, H = hi[1] - lo[1], R = std::max(hi[0] - lo[0], hi[2] - lo[2]) / 2;
    float scale = std::min(float(CH - 8) / H, float(CW - 8) / (2 * R));   // pixels per metre
    std::vector<uint8_t> img(size_t(W) * CH * 4, 0);
    std::vector<float> zb(size_t(W) * CH, -1e30f);
    size_t tris = 0;
    for (int view = 0; view < 2; view++) {
      const float ca = view ? 0.f : 1.f, sa = view ? 1.f : 0.f;   // view 0 looks along -z, view 1 along -x
      const float Lx = 0.35f * (view ? 1 : 0) + 0.25f, Ly = 0.8f, Lz = 0.35f * (view ? 0 : 1) + 0.25f, Ll = sqrtf(Lx * Lx + Ly * Ly + Lz * Lz);
      for (NSUInteger mi = 0; mi < meshes.count; mi++) {
        if (only >= 0 && int(mi) != only) continue;
        for (NSDictionary *pr in meshes[mi][@"primitives"]) {
          Acc P = acc(pr[@"attributes"][@"POSITION"], 12), N = acc(pr[@"attributes"][@"NORMAL"], 12), T = acc(pr[@"attributes"][@"TEXCOORD_0"], 8), I = acc(pr[@"indices"], 0);
          if (pr[@"indices"]) { NSDictionary *d = accs[[pr[@"indices"] intValue]]; int c = [d[@"componentType"] intValue]; I = acc(pr[@"indices"], c == 5125 ? 4 : c == 5123 ? 2 : 1); }
          int mat = pr[@"material"] ? [pr[@"material"] intValue] : -1;
          const Tex *tx = mat >= 0 && mat < int(diff.size()) && diff[size_t(mat)].w ? &diff[size_t(mat)] : nullptr;
          size_t n = I.count ? I.count : P.count;
          for (size_t t = 0; t + 2 < n; t += 3) {
            size_t id[3];
            for (int k = 0; k < 3; k++) { size_t j = t + k; if (I.count) { if (I.comp == 5125) { uint32_t v; memcpy(&v, I.p + j * I.stride, 4); id[k] = v; } else if (I.comp == 5123) { uint16_t v; memcpy(&v, I.p + j * I.stride, 2); id[k] = v; } else id[k] = I.p[j * I.stride]; } else id[k] = j; }
            if (id[0] >= P.count || id[1] >= P.count || id[2] >= P.count) continue;
            float sx[3], sy[3], sz[3], u[3] = {0, 0, 0}, v[3] = {0, 0, 0}, nl = 0;
            for (int k = 0; k < 3; k++) {
              float p[3]; memcpy(p, P.p + id[k] * P.stride, 12);
              float x = p[0] - cx, z = p[2] - cz;
              sx[k] = CW * 0.5f + (x * ca + z * sa) * scale + view * CW; sy[k] = CH - 4 - (p[1] - lo[1]) * scale; sz[k] = -x * sa + z * ca;
              if (T.count > id[k]) { float q[2]; memcpy(q, T.p + id[k] * T.stride, 8); u[k] = q[0]; v[k] = q[1]; }
              if (N.count > id[k]) { float q[3]; memcpy(q, N.p + id[k] * N.stride, 12); nl += fabsf(q[0] * Lx + q[1] * Ly + q[2] * Lz) / Ll; }
            }
            float shade = 0.55f + 0.45f * (N.count ? nl / 3 : 1.f);
            auto put = [&](int px, int py, float d, float uu, float vv) {
              if (px < view * CW || px >= (view + 1) * CW || py < 0 || py >= CH) return;
              size_t k = size_t(py) * W + px;
              if (d <= zb[k]) return;
              zb[k] = d;
              uint8_t c[3] = {120, 140, 90};
              if (tx) { int ix = int((uu - floorf(uu)) * tx->w) % tx->w, iy = int((vv - floorf(vv)) * tx->h) % tx->h; const uint8_t *s = &tx->px[(size_t(iy) * tx->w + ix) * 4]; c[0] = s[0]; c[1] = s[1]; c[2] = s[2]; }
              for (int q = 0; q < 3; q++) img[k * 4 + q] = uint8_t(std::min(255.f, c[q] * shade));
              img[k * 4 + 3] = 255;
            };
            float x0 = std::min({sx[0], sx[1], sx[2]}), x1 = std::max({sx[0], sx[1], sx[2]}), y0 = std::min({sy[0], sy[1], sy[2]}), y1 = std::max({sy[0], sy[1], sy[2]});
            tris++;
            if (x1 - x0 < 1.2f && y1 - y0 < 1.2f) { put(int((sx[0] + sx[1] + sx[2]) / 3), int((sy[0] + sy[1] + sy[2]) / 3), (sz[0] + sz[1] + sz[2]) / 3, (u[0] + u[1] + u[2]) / 3, (v[0] + v[1] + v[2]) / 3); continue; }
            float area = (sx[1] - sx[0]) * (sy[2] - sy[0]) - (sx[2] - sx[0]) * (sy[1] - sy[0]);
            if (fabsf(area) < 1e-6f) continue;
            for (int py = int(floorf(y0)); py <= int(y1); py++) for (int px = int(floorf(x0)); px <= int(x1); px++) {
              float fx = px + 0.5f, fy = py + 0.5f;
              float w0 = ((sx[1] - fx) * (sy[2] - fy) - (sx[2] - fx) * (sy[1] - fy)) / area, w1 = ((sx[2] - fx) * (sy[0] - fy) - (sx[0] - fx) * (sy[2] - fy)) / area, w2 = 1 - w0 - w1;
              if (w0 < -0.02f || w1 < -0.02f || w2 < -0.02f) continue;
              put(px, py, w0 * sz[0] + w1 * sz[1] + w2 * sz[2], w0 * u[0] + w1 * u[1] + w2 * u[2], w0 * v[0] + w1 * v[1] + w2 * v[2]);
            }
          }
        }
      }
    }
    // close pin-holes between leaves, then bleed colour outward under the transparent edge so no dark fringe shows when the picture is shrunk
    for (int pass = 0; pass < 2; pass++) {
      std::vector<uint8_t> src = img;
      for (int y = 1; y + 1 < CH; y++) for (int x = 1; x + 1 < W; x++) {
        size_t k = size_t(y) * W + x;
        if (src[k * 4 + 3]) continue;
        int n = 0, c[3] = {0, 0, 0};
        for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) { size_t q = size_t(y + dy) * W + (x + dx); if (src[q * 4 + 3]) { n++; for (int i = 0; i < 3; i++) c[i] += src[q * 4 + i]; } }
        if (n >= 5) { for (int i = 0; i < 3; i++) img[k * 4 + i] = uint8_t(c[i] / n); img[k * 4 + 3] = 255; }
      }
    }
    {
      std::vector<uint8_t> have(size_t(W) * CH);
      for (size_t k = 0; k < have.size(); k++) have[k] = img[k * 4 + 3] ? 1 : 0;
      for (int pass = 0; pass < 10; pass++) {
        std::vector<uint8_t> h2 = have, src = img;
        for (int y = 1; y + 1 < CH; y++) for (int x = 1; x + 1 < W; x++) {
          size_t k = size_t(y) * W + x;
          if (have[k]) continue;
          int n = 0, c[3] = {0, 0, 0};
          for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) { size_t q = size_t(y + dy) * W + (x + dx); if (have[q]) { n++; for (int i = 0; i < 3; i++) c[i] += src[q * 4 + i]; } }
          if (n) { for (int i = 0; i < 3; i++) img[k * 4 + i] = uint8_t(c[i] / n); h2[k] = 1; }
        }
        have = h2;
      }
    }
    size_t covered = 0; for (size_t k = 0; k < size_t(W) * CH; k++) covered += img[k * 4 + 3] ? 1 : 0;
    CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    CGDataProviderRef dp = CGDataProviderCreateWithData(NULL, img.data(), img.size(), NULL);
    CGImageRef ci = CGImageCreate(W, CH, 8, 32, W * 4, cs, uint32_t(kCGImageAlphaLast), dp, NULL, false, kCGRenderingIntentDefault);
    CGImageDestinationRef dst = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:out], (__bridge CFStringRef)UTTypePNG.identifier, 1, NULL);
    bool ok = false;
    if (dst && ci) { CGImageDestinationAddImage(dst, ci, NULL); ok = CGImageDestinationFinalize(dst); }
    if (dst) CFRelease(dst); if (ci) CGImageRelease(ci); CGDataProviderRelease(dp); CGColorSpaceRelease(cs);
    float fill = H * scale / CH;
    [[NSString stringWithFormat:@"%.3f %.4f\n", H, fill] writeToFile:[out stringByAppendingString:@".txt"] atomically:YES encoding:NSUTF8StringEncoding error:nil];
    printf("%s: %zu triangles, %.1f m tall, %.1f m across, fills %.0f%% of the cell height, %.0f%% of pixels covered%s\n", name.UTF8String, tris / 2, H, 2 * R, fill * 100, 100.0 * covered / (double(W) * CH), ok ? "" : "  (COULD NOT WRITE)");
    return ok ? 0 : 1;
  }
}
