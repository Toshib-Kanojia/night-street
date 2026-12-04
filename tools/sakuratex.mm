// sakuratex: turns the leaf texture of a tree (a branch or twig picture with alpha) into a cherry-blossom texture.
// The woody pixels are kept (darkened to cherry bark), every leafy pixel area is covered with small five-petalled
// blossoms and buds drawn on top, so the blossom sits exactly where the foliage cards of the model expect leaves.
//   sakuratex <leaf.png|jpg> <out.png> [--alpha <opacity.jpg>] [--r <blossom radius, px at out size>] [--pink 0..1]
//             [--seed N] [--density 0.5..2] [--size <out width>] [--mode blossom|tint] [--tint r,g,b]
// --mode tint: no blossoms; leafy pixels keep their shading but take the given colour (autumn maple, ginkgo).
// Build: clang++ -std=c++17 -O2 -fobjc-arc tools/sakuratex.mm -framework Foundation -framework ImageIO -framework CoreGraphics -framework UniformTypeIdentifiers -o build/sakuratex
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

struct Img { int w = 0, h = 0; bool alpha = false; std::vector<uint8_t> px; };   // RGBA straight

static Img load(const char *path, int W = 0, int H = 0) {
  Img t;
  CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:[NSString stringWithUTF8String:path]], nullptr);
  if (!src) return t;
  CGImageRef img = CGImageSourceCreateImageAtIndex(src, 0, nullptr); CFRelease(src);
  if (!img) return t;
  t.w = W ? W : int(CGImageGetWidth(img)); t.h = H ? H : int(CGImageGetHeight(img));
  CGImageAlphaInfo ai = CGImageGetAlphaInfo(img);
  t.alpha = !(ai == kCGImageAlphaNone || ai == kCGImageAlphaNoneSkipFirst || ai == kCGImageAlphaNoneSkipLast);
  t.px.assign(size_t(t.w) * t.h * 4, 0);
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGContextRef ctx = CGBitmapContextCreate(t.px.data(), t.w, t.h, 8, t.w * 4, cs, uint32_t(t.alpha ? kCGImageAlphaPremultipliedLast : kCGImageAlphaNoneSkipLast));
  CGContextSetInterpolationQuality(ctx, kCGInterpolationHigh);
  CGContextDrawImage(ctx, CGRectMake(0, 0, t.w, t.h), img);
  CGContextRelease(ctx); CGColorSpaceRelease(cs); CGImageRelease(img);
  for (size_t k = 0; k < t.px.size(); k += 4) {
    uint8_t a = t.alpha ? t.px[k + 3] : 255; t.px[k + 3] = a;
    if (a && a < 255) for (int c = 0; c < 3; c++) t.px[k + c] = uint8_t(std::min(255, t.px[k + c] * 255 / a));
  }
  return t;
}

static bool savePNG(const char *path, std::vector<uint8_t> &px, int w, int h) {
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGDataProviderRef dp = CGDataProviderCreateWithData(nullptr, px.data(), px.size(), nullptr);
  CGImageRef img = CGImageCreate(w, h, 8, 32, w * 4, cs, uint32_t(kCGImageAlphaLast) | uint32_t(kCGBitmapByteOrderDefault), dp, nullptr, false, kCGRenderingIntentDefault);
  CGImageDestinationRef d = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:[NSString stringWithUTF8String:path]], (__bridge CFStringRef)UTTypePNG.identifier, 1, nullptr);
  bool ok = false;
  if (d) { CGImageDestinationAddImage(d, img, nullptr); ok = CGImageDestinationFinalize(d); CFRelease(d); }
  CGImageRelease(img); CGDataProviderRelease(dp); CGColorSpaceRelease(cs); return ok;
}

struct Rng { uint32_t s; float next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s >> 8) * (1.f / 16777216.f); } };

int main(int argc, const char *argv[]) {
  @autoreleasepool {
    if (argc < 3) { fprintf(stderr, "usage: sakuratex <leaf image> <out.png> [--alpha f] [--r px] [--pink 0..1] [--seed N] [--density D] [--size W] [--mode blossom|tint] [--tint r,g,b]\n"); return 2; }
    const char *alphaPath = nullptr, *mode = "blossom"; float R = 0, pink = 0.45f, density = 1; int seed = 1, size = 0; float tint[3] = {0.75f, 0.12f, 0.08f};
    for (int i = 3; i + 1 < argc; i += 2) {
      if (!strcmp(argv[i], "--alpha")) alphaPath = argv[i + 1];
      else if (!strcmp(argv[i], "--r")) R = float(atof(argv[i + 1]));
      else if (!strcmp(argv[i], "--pink")) pink = float(atof(argv[i + 1]));
      else if (!strcmp(argv[i], "--seed")) seed = atoi(argv[i + 1]);
      else if (!strcmp(argv[i], "--density")) density = float(atof(argv[i + 1]));
      else if (!strcmp(argv[i], "--size")) size = atoi(argv[i + 1]);
      else if (!strcmp(argv[i], "--mode")) mode = argv[i + 1];
      else if (!strcmp(argv[i], "--tint")) sscanf(argv[i + 1], "%f,%f,%f", &tint[0], &tint[1], &tint[2]);
    }
    Img probe = load(argv[1]); if (!probe.w) { fprintf(stderr, "cannot read %s\n", argv[1]); return 1; }
    int W = size ? size : probe.w, H = size ? int(lround(double(size) * probe.h / probe.w)) : probe.h;
    Img s = size ? load(argv[1], W, H) : probe;
    if (alphaPath) { Img a = load(alphaPath, W, H); if (!a.w) { fprintf(stderr, "cannot read %s\n", alphaPath); return 1; } for (size_t k = 0; k < s.px.size(); k += 4) s.px[k + 3] = a.px[k]; }
    if (R <= 0) R = W / 95.f;
    // classify: 0 empty, 1 wood, 2 leaf
    std::vector<uint8_t> cls(size_t(W) * H, 0);
    size_t nLeaf = 0, nWood = 0;
    for (int i = 0; i < W * H; i++) {
      const uint8_t *p = &s.px[size_t(i) * 4]; if (p[3] < 110) continue;
      float r = p[0] / 255.f, g = p[1] / 255.f, b = p[2] / 255.f, mx = std::max(r, std::max(g, b)), mn = std::min(r, std::min(g, b)), sat = mx > 0 ? (mx - mn) / mx : 0;
      bool leaf = g >= r * 0.97f && g > b * 1.08f && sat > 0.16f;          // green to yellow-green
      if (!leaf && r > g && g > b * 1.25f && sat > 0.45f && mx > 0.45f) leaf = true;   // yellow / orange leaves
      cls[i] = leaf ? 2 : 1; (leaf ? nLeaf : nWood)++;
    }
    std::vector<uint8_t> out(size_t(W) * H * 4, 0);
    if (!strcmp(mode, "tint")) {
      for (int i = 0; i < W * H; i++) {
        const uint8_t *p = &s.px[size_t(i) * 4]; uint8_t *o = &out[size_t(i) * 4]; memcpy(o, p, 4);
        if (cls[i] != 2) continue;
        float l = (0.3f * p[0] + 0.6f * p[1] + 0.1f * p[2]) / 255.f, k = std::min(1.6f, 0.35f + l * 2.2f);
        Rng r{uint32_t(i / 97 * 2654435761u + seed) | 1u}; float j = 0.9f + 0.2f * r.next();
        for (int c = 0; c < 3; c++) o[c] = uint8_t(std::min(255.f, 255 * tint[c] * k * j));
      }
    } else {
      // blossoms are drawn with CoreGraphics into a premultiplied layer
      std::vector<uint8_t> layer(size_t(W) * H * 4, 0);
      CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
      CGContextRef ctx = CGBitmapContextCreate(layer.data(), W, H, 8, W * 4, cs, uint32_t(kCGImageAlphaPremultipliedLast));
      CGContextTranslateCTM(ctx, 0, H); CGContextScaleCTM(ctx, 1, -1);   // y down, as in the pixel buffer
      Rng rng{uint32_t(seed) * 747796405u + 2891336453u};
      float cell = R * 1.15f / density; size_t placed = 0;
      struct Fl { float x, y, r, shade, tone; bool bud; };
      std::vector<Fl> fl;
      for (float gy = 0; gy < H; gy += cell) for (float gx = 0; gx < W; gx += cell) {
        float x = gx + rng.next() * cell, y = gy + rng.next() * cell; int xi = int(x), yi = int(y);
        if (xi < 0 || yi < 0 || xi >= W || yi >= H) continue;
        // a blossom needs leaf under it or close by
        int reach = std::max(1, int(R * 0.7f)), hit = 0, tot = 0;
        for (int dy = -reach; dy <= reach; dy += std::max(1, reach / 2)) for (int dx = -reach; dx <= reach; dx += std::max(1, reach / 2)) {
          int u = xi + dx, v = yi + dy; if (u < 0 || v < 0 || u >= W || v >= H) continue; tot++; hit += cls[size_t(v) * W + u] == 2; }
        if (hit * 5 < tot) continue;
        float q = rng.next();
        fl.push_back({x, y, R * (0.7f + 0.6f * rng.next()), 0.8f + 0.2f * rng.next(), rng.next(), q < 0.07f});
      }
      // darker ones first, so the bright blossoms end up in front
      std::sort(fl.begin(), fl.end(), [](const Fl &a, const Fl &b) { return a.shade < b.shade; });
      for (const Fl &f : fl) {
        float t = std::min(1.f, pink * (0.45f + 1.1f * f.tone));
        float col[3] = {(1.f + (0.98f - 1.f) * t) * f.shade, (0.955f + (0.66f - 0.955f) * t) * f.shade, (0.965f + (0.78f - 0.965f) * t) * f.shade};
        if (f.bud) {
          CGContextSetRGBFillColor(ctx, 0.86 * f.shade, (0.38 - 0.1 * pink) * f.shade, (0.55 - 0.08 * pink) * f.shade, 1);
          CGContextFillEllipseInRect(ctx, CGRectMake(f.x - f.r * 0.3, f.y - f.r * 0.3, f.r * 0.6, f.r * 0.6));
        } else {
          float rot = rng.next() * 6.2832f;
          for (int k = 0; k < 5; k++) {
            float a = rot + k * 1.25664f;
            CGContextSaveGState(ctx); CGContextTranslateCTM(ctx, f.x + cosf(a) * f.r * 0.5f, f.y + sinf(a) * f.r * 0.5f); CGContextRotateCTM(ctx, a);
            float k2 = 0.93f + 0.07f * (k & 1);
            CGContextSetRGBFillColor(ctx, col[0] * k2, col[1] * k2, col[2] * k2, 1);
            CGContextFillEllipseInRect(ctx, CGRectMake(-f.r * 0.52, -f.r * 0.37, f.r * 1.04, f.r * 0.74));
            CGContextRestoreGState(ctx);
          }
          CGContextSetRGBFillColor(ctx, 0.83 * f.shade, (0.36 - 0.08 * pink) * f.shade, (0.47 - 0.05 * pink) * f.shade, 0.5);
          CGContextFillEllipseInRect(ctx, CGRectMake(f.x - f.r * 0.16, f.y - f.r * 0.16, f.r * 0.32, f.r * 0.32));
          CGContextSetRGBFillColor(ctx, 0.98, 0.9, 0.55, 0.9);
          CGContextFillEllipseInRect(ctx, CGRectMake(f.x - f.r * 0.08, f.y - f.r * 0.08, f.r * 0.16, f.r * 0.16));
        }
        placed++;
      }
      CGContextRelease(ctx); CGColorSpaceRelease(cs);
      for (int i = 0; i < W * H; i++) {
        const uint8_t *p = &s.px[size_t(i) * 4], *l = &layer[size_t(i) * 4]; uint8_t *o = &out[size_t(i) * 4];
        float base[4] = {0, 0, 0, 0};
        if (cls[i] == 1) { float lum = (0.3f * p[0] + 0.6f * p[1] + 0.1f * p[2]) * 0.62f; base[0] = lum * 1.0f; base[1] = lum * 0.86f; base[2] = lum * 0.82f; base[3] = 255; }
        float la = l[3] / 255.f, oa = la + base[3] / 255.f * (1 - la);
        if (oa <= 0.004f) { o[0] = 244; o[1] = 214; o[2] = 224; o[3] = 0; continue; }   // pale pink under the transparent texels: no dark fringe in the mips
        for (int c = 0; c < 3; c++) o[c] = uint8_t(std::min(255.f, (l[c] + base[c] * (base[3] / 255.f) * (1 - la)) / oa));
        o[3] = uint8_t(std::min(255.f, oa * 255));
      }
      printf("%s: %dx%d, leaf %.0f%%, wood %.0f%%, %zu blossoms (r %.1f px)\n", [[[NSString stringWithUTF8String:argv[2]] lastPathComponent] UTF8String], W, H, 100.0 * nLeaf / (W * H), 100.0 * nWood / (W * H), placed, R);
    }
    if (!savePNG(argv[2], out, W, H)) { fprintf(stderr, "cannot write %s\n", argv[2]); return 1; }
    return 0;
  }
}
