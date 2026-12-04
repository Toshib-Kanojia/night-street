// treecard: bakes the far-distance picture card of a packed tree model (.nsm, see tools/meshpack.mm).
//   treecard <models folder> <name> <out.png> [leaf gain] [bark gain]
// Same layout as tools/plantbake.mm: the tree drawn from the front (looking along -z) and from the side (along -x) into
// one 1024 x 768 image (two 512 x 768 cells), transparent background. Unlike plantbake the cell is centred on the
// model's own origin (the foot of the trunk), not on its bounding box, so the card stands exactly where the model does
// and can be turned to the model's own heading. Prints the line for src/plants.inc (height, fill).
// Build:  clang++ -std=c++17 -O2 -fobjc-arc tools/treecard.mm -framework Foundation -framework ImageIO -framework CoreGraphics -framework UniformTypeIdentifiers -o build/treecard
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

struct Tex { int w = 0, h = 0; std::vector<uint8_t> px; };
// the file's own bytes (straight alpha), not a redrawn copy
static Tex loadTex(NSString *path) {
  Tex t;
  CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], NULL);
  CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
  CFDataRef raw = img ? CGDataProviderCopyData(CGImageGetDataProvider(img)) : NULL;
  size_t w = img ? CGImageGetWidth(img) : 0, h = img ? CGImageGetHeight(img) : 0, bpp = img ? CGImageGetBitsPerPixel(img) / 8 : 0;
  if (raw && w && h && (bpp == 4 || bpp == 3) && size_t(CFDataGetLength(raw)) >= CGImageGetBytesPerRow(img) * (h - 1) + w * bpp) {
    const uint8_t *b = CFDataGetBytePtr(raw); size_t bpr = CGImageGetBytesPerRow(img);
    t.w = int(w); t.h = int(h); t.px.resize(w * h * 4);
    for (size_t y = 0; y < h; y++) for (size_t x = 0; x < w; x++) { const uint8_t *q = b + y * bpr + x * bpp; uint8_t *o = &t.px[(y * w + x) * 4]; o[0] = q[0]; o[1] = q[1]; o[2] = q[2]; o[3] = bpp == 4 ? q[3] : 255; }
  }
  if (raw) CFRelease(raw); if (img) CGImageRelease(img); if (src) CFRelease(src);
  return t;
}

int main(int argc, const char *argv[]) {
  @autoreleasepool {
    if (argc < 4) { fprintf(stderr, "usage: treecard <models folder> <name> <out.png> [leaf gain] [bark gain]\n"); return 2; }
    std::string dir = argv[1], name = argv[2];
    float gain[2] = {argc > 5 ? float(atof(argv[5])) : 0.75f, argc > 4 ? float(atof(argv[4])) : 1.f};   // [0] opaque parts, [1] cut-out parts
    FILE *f = fopen((dir + "/" + name + ".nsm").c_str(), "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", name.c_str()); return 1; }
    struct { char magic[4]; uint32_t nv, ni, ns; float bb[6]; } h;
    struct Sub { uint32_t first, count, flags; char tex[64]; };
    struct NV { float p[3], n[3], uv[2]; };
    if (fread(&h, sizeof h, 1, f) != 1 || memcmp(h.magic, "NSM1", 4)) return 1;
    std::vector<Sub> subs(h.ns); std::vector<NV> nv(h.nv); std::vector<uint32_t> idx(h.ni);
    bool ok = fread(subs.data(), sizeof(Sub), h.ns, f) == h.ns && fread(nv.data(), sizeof(NV), h.nv, f) == h.nv && fread(idx.data(), 4, h.ni, f) == h.ni;
    fclose(f);
    if (!ok) return 1;
    const int CW = 512, CH = 768, W = CW * 2;
    float H = h.bb[4], R = std::max(std::max(-h.bb[0], h.bb[3]), std::max(-h.bb[2], h.bb[5]));
    float scale = std::min(float(CH - 8) / H, float(CW - 8) / (2 * R));   // pixels per metre
    std::vector<uint8_t> img(size_t(W) * CH * 4, 0);
    std::vector<float> zb(size_t(W) * CH, -1e30f);
    for (int view = 0; view < 2; view++) {
      const float ca = view ? 0.f : 1.f, sa = view ? 1.f : 0.f;
      const float Lx = 0.35f * (view ? 1 : 0) + 0.25f, Ly = 0.8f, Lz = 0.35f * (view ? 0 : 1) + 0.25f, Ll = sqrtf(Lx * Lx + Ly * Ly + Lz * Lz);
      for (auto &s : subs) {
        s.tex[63] = 0;
        Tex tx = loadTex([NSString stringWithFormat:@"%s/%s", dir.c_str(), s.tex]);
        bool cut = s.flags & 1;
        for (uint32_t t = 0; t + 2 < s.count; t += 3) {
          float sx[3], sy[3], sz[3], u[3], v[3], nl = 0;
          for (int k = 0; k < 3; k++) {
            const NV &q = nv[idx[s.first + t + k]];
            sx[k] = CW * 0.5f + (q.p[0] * ca + q.p[2] * sa) * scale + view * CW; sy[k] = CH - 4 - q.p[1] * scale; sz[k] = -q.p[0] * sa + q.p[2] * ca;
            u[k] = q.uv[0]; v[k] = q.uv[1];
            nl += fabsf(q.n[0] * Lx + q.n[1] * Ly + q.n[2] * Lz) / Ll;
          }
          // leaves are shaded by how high they sit in the crown (the underside of a canopy is darker), wood by its facing
          float shade = cut ? 1.f : 0.55f + 0.45f * nl / 3;
          auto put = [&](int px, int py, float d, float uu, float vv) {
            if (px < view * CW || px >= (view + 1) * CW || py < 0 || py >= CH) return;
            size_t k = size_t(py) * W + px;
            if (d <= zb[k]) return;
            uint8_t c[4] = {120, 140, 90, 255};
            if (tx.w) { int ix = int((uu - floorf(uu)) * tx.w) % tx.w, iy = int((vv - floorf(vv)) * tx.h) % tx.h; memcpy(c, &tx.px[(size_t(iy) * tx.w + ix) * 4], 4); }
            if (cut && c[3] < 107) return;
            zb[k] = d;
            float hy = 1 - float(py) / CH, sh = shade * gain[cut ? 1 : 0] * (cut ? 0.78f + 0.22f * std::min(1.f, hy * 1.6f) : 1.f);
            for (int q = 0; q < 3; q++) img[k * 4 + q] = uint8_t(std::min(255.f, c[q] * sh));
            img[k * 4 + 3] = 255;
          };
          float x0 = std::min({sx[0], sx[1], sx[2]}), x1 = std::max({sx[0], sx[1], sx[2]}), y0 = std::min({sy[0], sy[1], sy[2]}), y1 = std::max({sy[0], sy[1], sy[2]});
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
    // bleed colour outward under the transparent edge so no dark fringe shows when the picture is shrunk
    {
      std::vector<uint8_t> have(size_t(W) * CH);
      for (size_t k = 0; k < have.size(); k++) have[k] = img[k * 4 + 3] ? 1 : 0;
      for (int pass = 0; pass < 12; pass++) {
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
    CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    CGDataProviderRef dp = CGDataProviderCreateWithData(NULL, img.data(), img.size(), NULL);
    CGImageRef ci = CGImageCreate(W, CH, 8, 32, W * 4, cs, uint32_t(kCGImageAlphaLast), dp, NULL, false, kCGRenderingIntentDefault);
    CGImageDestinationRef dst = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:[NSString stringWithUTF8String:argv[3]]], (__bridge CFStringRef)UTTypePNG.identifier, 1, NULL);
    ok = false;
    if (dst && ci) { CGImageDestinationAddImage(dst, ci, NULL); ok = CGImageDestinationFinalize(dst); }
    if (dst) CFRelease(dst); if (ci) CGImageRelease(ci); CGDataProviderRelease(dp); CGColorSpaceRelease(cs);
    printf("%s %.2f %.4f %u%s\n", name.c_str(), H, H * scale / CH, h.ni / 3, ok ? "" : "  (COULD NOT WRITE)");
    return ok ? 0 : 1;
  }
}
