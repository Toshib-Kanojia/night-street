// treeatlas: puts up to four model pictures (leaf, twig or small bark pictures whose coordinates stay inside 0..1) into
// the four quarters of one 1024 x 1024 picture, so four of them cost one layer of the game's model texture array.
//   treeatlas <out.png> <a.png> [b.png] [c.png] [d.png]        quarter k sits at (k % 2, k / 2) * 0.5; see src/treetex.inc
// Colour is averaged weighted by opacity (no dark fringes), and kept under fully transparent texels.
// Build:  clang++ -std=c++17 -O2 -fobjc-arc tools/treeatlas.mm -framework Foundation -framework ImageIO -framework CoreGraphics -framework UniformTypeIdentifiers -o build/treeatlas
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include <vector>
int main(int argc, const char *argv[]) { @autoreleasepool {
  if (argc < 3) return 2;
  const int N = 1024, Q = 512;
  std::vector<uint8_t> out(size_t(N) * N * 4, 0);
  for (int k = 0; k < 4 && k + 2 < argc; k++) {
    CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:[NSString stringWithUTF8String:argv[k + 2]]], NULL);
    CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
    CFDataRef raw = img ? CGDataProviderCopyData(CGImageGetDataProvider(img)) : NULL;
    size_t w = img ? CGImageGetWidth(img) : 0, h = img ? CGImageGetHeight(img) : 0, bpp = img ? CGImageGetBitsPerPixel(img) / 8 : 0;
    if (!raw || !w || !h || (bpp != 4 && bpp != 3)) { fprintf(stderr, "treeatlas: cannot read %s\n", argv[k + 2]); return 1; }
    const uint8_t *b = CFDataGetBytePtr(raw); size_t bpr = CGImageGetBytesPerRow(img);
    for (int y = 0; y < Q; y++) for (int x = 0; x < Q; x++) {
      size_t x0 = size_t(x) * w / Q, x1 = std::max(x0 + 1, size_t(x + 1) * w / Q), y0 = size_t(y) * h / Q, y1 = std::max(y0 + 1, size_t(y + 1) * h / Q);
      double c[3] = {0, 0, 0}, cw[3] = {0, 0, 0}, a = 0; int n = 0;
      for (size_t yy = y0; yy < y1; yy++) for (size_t xx = x0; xx < x1; xx++) {
        const uint8_t *q = b + yy * bpr + xx * bpp; double al = bpp == 4 ? q[3] : 255;
        for (int i = 0; i < 3; i++) { c[i] += q[i]; cw[i] += q[i] * al; } a += al; n++;
      }
      uint8_t *o = &out[(size_t(y + (k / 2) * Q) * N + x + (k % 2) * Q) * 4];
      for (int i = 0; i < 3; i++) o[i] = uint8_t(a > 0 ? cw[i] / a + 0.5 : c[i] / n + 0.5);
      o[3] = uint8_t(a / n + 0.5);
    }
    CFRelease(raw); CGImageRelease(img); CFRelease(src);
  }
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGDataProviderRef dp = CGDataProviderCreateWithData(NULL, out.data(), out.size(), NULL);
  CGImageRef ci = CGImageCreate(N, N, 8, 32, N * 4, cs, uint32_t(kCGImageAlphaLast), dp, NULL, false, kCGRenderingIntentDefault);
  CGImageDestinationRef dst = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:[NSString stringWithUTF8String:argv[1]]], (__bridge CFStringRef)UTTypePNG.identifier, 1, NULL);
  bool ok = dst && ci; if (ok) { CGImageDestinationAddImage(dst, ci, NULL); ok = CGImageDestinationFinalize(dst); }
  return ok ? 0 : 1;
} }
