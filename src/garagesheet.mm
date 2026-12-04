// Test tool for the garage (never runs in the game): NS_GSHEET=<script> with --shot renders many garage pictures in one run and
// tiles them into contact sheets, and times key presses. One command per line:
//   shot <spec>            a picture of the car as <spec> says (see garageTestSet in garage.cpp), added to the current sheet
//   sheet <file.png> <columns>   write the sheet and start a new one
//   frames <n>             frames rendered per picture (default 10)
//   panel                  time the panel's text and its drawing
//   key <k>                press a garage key (Garage::key's numbers) and print how long it and the next frames took
#import <Cocoa/Cocoa.h>
#import <QuartzCore/QuartzCore.h>
#import "renderer.h"
#include "sim.h"
#include <fstream>
#include <string>
#include <vector>

int garageSheet(const char *script, NSRenderer *renderer, id<MTLTexture> target, World *world) {
  std::ifstream in(script);
  if (!in) { fprintf(stderr, "sheet: cannot read %s\n", script); return 1; }
  int W = int(target.width), H = int(target.height), frames = 10; float time = 0;
  struct Cell { std::vector<uint8_t> px; std::string label; };
  std::vector<Cell> cells;
  FrameData frame; std::string line;
  for (int i = 0; i < 20; i++) { world->update(1 / 60.f, frame); [renderer renderTo:target frame:frame time:time drawable:nil wait:YES]; time += 1 / 60.f; }
  while (std::getline(in, line)) {
    size_t sp = line.find(' '); std::string cmd = line.substr(0, sp), arg = sp == std::string::npos ? "" : line.substr(sp + 1);
    if (cmd == "frames") frames = std::max(1, atoi(arg.c_str()));
    else if (cmd == "shot") {
      garageTestSet(arg.c_str());
      for (int i = 0; i < frames; i++) { world->update(1 / 60.f, frame); [renderer renderTo:target frame:frame time:time drawable:nil wait:YES]; time += 1 / 60.f; }
      Cell c; c.px.resize(size_t(W) * H * 4); size_t lp = arg.find("label="); c.label = lp == std::string::npos ? arg : arg.substr(lp + 6);
      [target getBytes:c.px.data() bytesPerRow:W * 4 fromRegion:MTLRegionMake2D(0, 0, W, H) mipmapLevel:0];
      cells.push_back(std::move(c));
    } else if (cmd == "key") {
      CFTimeInterval t0 = CACurrentMediaTime(); int ev = world->garageKey(atoi(arg.c_str())); double kms = (CACurrentMediaTime() - t0) * 1000;
      printf("key %s -> %d: %.3f ms; frames (update + render ms):", arg.c_str(), ev, kms);
      for (int i = 0; i < 6; i++) {
        CFTimeInterval a = CACurrentMediaTime(); world->update(1 / 60.f, frame); CFTimeInterval b = CACurrentMediaTime();
        [renderer renderTo:target frame:frame time:time drawable:nil wait:YES]; time += 1 / 60.f;
        printf(" %.2f+%.1f", (b - a) * 1000, (CACurrentMediaTime() - b) * 1000);
      }
      printf("\n");
    } else if (cmd == "panel") {   // what the screen's panel costs: building its text (every frame), and drawing it at a Retina window's size (every change)
      extern void garageComposite(World *, uint8_t *, int, int);
      CFTimeInterval t0 = CACurrentMediaTime(); for (int i = 0; i < 100; i++) { GaragePanel p = world->garagePanel(); (void)p; } double pm = (CACurrentMediaTime() - t0) * 10;
      std::vector<uint8_t> px(size_t(2880) * 1800 * 4); garageComposite(world, px.data(), 2880, 1800);
      t0 = CACurrentMediaTime(); garageComposite(world, px.data(), 2880, 1800); double dm = (CACurrentMediaTime() - t0) * 1000;
      printf("panel: text %.4f ms per frame; drawn and laid over a 2880x1800 frame %.1f ms\n", pm, dm);
    } else if (cmd == "sheet" && !cells.empty()) {
      char path[1024] = ""; int cols = 4; sscanf(arg.c_str(), "%1023s %d", path, &cols);
      int n = int(cells.size()), rows = (n + cols - 1) / cols;
      CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
      CGContextRef ctx = CGBitmapContextCreate(NULL, W * cols, H * rows, 8, 0, cs, kCGImageAlphaNoneSkipFirst | kCGBitmapByteOrder32Little);
      CGContextSetRGBFillColor(ctx, 0, 0, 0, 1); CGContextFillRect(ctx, CGRectMake(0, 0, W * cols, H * rows));
      NSGraphicsContext *g = [NSGraphicsContext graphicsContextWithCGContext:ctx flipped:NO];
      for (int i = 0; i < n; i++) {
        CGContextRef cc = CGBitmapContextCreate(cells[size_t(i)].px.data(), W, H, 8, W * 4, cs, kCGImageAlphaNoneSkipFirst | kCGBitmapByteOrder32Little);
        CGImageRef img = CGBitmapContextCreateImage(cc);
        CGRect r = CGRectMake((i % cols) * W, (rows - 1 - i / cols) * H, W, H);
        CGContextDrawImage(ctx, r, img);
        CGImageRelease(img); CGContextRelease(cc);
        [NSGraphicsContext saveGraphicsState]; [NSGraphicsContext setCurrentContext:g];
        NSDictionary *at = @{NSFontAttributeName: [NSFont boldSystemFontOfSize:fmax(11, H / 26.0)], NSForegroundColorAttributeName: [NSColor colorWithSRGBRed:1 green:0.9 blue:0.3 alpha:1], NSBackgroundColorAttributeName: [NSColor colorWithSRGBRed:0 green:0 blue:0 alpha:0.6]};
        [[NSString stringWithUTF8String:cells[size_t(i)].label.c_str()] drawAtPoint:NSMakePoint(r.origin.x + 6, r.origin.y + 4) withAttributes:at];
        [NSGraphicsContext restoreGraphicsState];
      }
      CGImageRef out = CGBitmapContextCreateImage(ctx);
      CGImageDestinationRef dst = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:[NSString stringWithUTF8String:path]], CFSTR("public.png"), 1, NULL);
      bool ok = false;
      if (dst && out) { CGImageDestinationAddImage(dst, out, NULL); ok = CGImageDestinationFinalize(dst); }
      if (dst) CFRelease(dst); if (out) CGImageRelease(out); CGContextRelease(ctx); CGColorSpaceRelease(cs);
      printf("%s %s (%d pictures)\n", ok ? "wrote" : "FAILED to write", path, n);
      cells.clear();
    }
  }
  return 0;
}
