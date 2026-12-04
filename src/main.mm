// Night Street — native Metal app.
//   ./nightstreet                      open a window and watch the race
//   ./nightstreet --shot out.png [--view chase|chaseHigh|low|wide|heli|front|side|trackside|aerial]
//                 [--car 0-3] [--time 6] [--size 1920x1200] [--bench] [--nort] [--noup] [--scale 0.67]
#import "ui.h"
#include "audio.h"
#import <Cocoa/Cocoa.h>
#import <MetalKit/MetalKit.h>
#import <ImageIO/ImageIO.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#import "renderer.h"
#include "sim.h"
#include "crash.h"
#include "modes.h"
#import "modes_ui.h"
#import "menu.h"
#include <cmath>
#include <memory>
#include <string>

static Scene gScene;
static std::unique_ptr<World> gWorld;

static bool writePNG(id<MTLTexture> tex, NSString *path) {
  NSUInteger w = tex.width, h = tex.height;
  NSMutableData *data = [NSMutableData dataWithLength:w * h * 4];
  [tex getBytes:data.mutableBytes bytesPerRow:w * 4 fromRegion:MTLRegionMake2D(0, 0, w, h) mipmapLevel:0];
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGContextRef ctx = CGBitmapContextCreate(data.mutableBytes, w, h, 8, w * 4, cs, kCGImageAlphaNoneSkipFirst | kCGBitmapByteOrder32Little);
  CGImageRef img = CGBitmapContextCreateImage(ctx);
  CGImageDestinationRef dst = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], (__bridge CFStringRef)UTTypePNG.identifier, 1, NULL);
  if (!dst || !img) { if (dst) CFRelease(dst); if (img) CGImageRelease(img); if (ctx) CGContextRelease(ctx); CGColorSpaceRelease(cs); return false; }   // e.g. the folder does not exist
  CGImageDestinationAddImage(dst, img, NULL);
  bool ok = CGImageDestinationFinalize(dst);
  CFRelease(dst); CGImageRelease(img); CGContextRelease(ctx); CGColorSpaceRelease(cs);
  return ok;
}

@interface ViewDelegate : NSObject <MTKViewDelegate>
@property(nonatomic, strong) NSRenderer *renderer;
@property(nonatomic) CFTimeInterval last, start;
@end
static bool gKeys[128], gPlay = false, gManual = false, gShiftKey = false; static int gEdgeShift = 0; static int gEdgeCar = -1; static bool gEdgeCam = false, gEdgeReset = false;
double gHudDrawMs = 0;   // how long the last HUD redraw took (NS_PERF)
static bool gMap = false;   // the whole-city map (M)
static bool gMenu = false, gPaused = false; static int gSel = 1; static HudView *gHud = nil;

// ---------- photo mode (P while driving): the world stops, the camera comes free, and the picture is the photographer's to set up ----------
struct PhotoRow { const char *name; float lo, hi, step, def; };
static const PhotoRow PROWS[] = {
  {"Focal length", 12, 95, 2, 55}, {"Aperture", 0, 4, 0.25f, 0}, {"Focus", 0.5f, 300, 0, 8}, {"Shutter speed", 0, 6, 0.5f, 0}, {"Exposure", -3, 3, 0.25f, 0},
  {"Contrast", 0.5f, 1.6f, 0.05f, 1}, {"Colour", 0, 2, 0.05f, 1}, {"Brightness", -0.3f, 0.3f, 0.02f, 0}, {"Sepia", 0, 1, 0.05f, 0}, {"Vignette", 0, 3, 0.1f, 1},
  {"Temperature", -1, 1, 0.1f, 0}, {"Filter", 0, 7, 1, 0}, {"Roll", -60, 60, 2, 0}};
static const int NPROWS = int(sizeof(PROWS) / sizeof(PROWS[0]));
static const char *PFILTERS[] = {"None", "Monochrome", "Noir", "Cold", "Warm", "Vivid", "Faded film", "Teal night"};
static bool gPhoto = false, gPhotoHide = false, gPhotoExit = false; static int gPhotoRow = 0, gPhotoShoot = 0;
static float gPV[16]; static simd_float3 gPPos, gPCar, gPPan; static float gPYaw = 0, gPPitch = 0, gPTime = 0;
static FrameData gFrame, gStill, gMotion;
static NSString *gPhotoMsg = nil; static CFTimeInterval gPhotoMsgT = 0;
static std::string gHuntMsg;   // modes: set when a photograph completes a photo hunt
static float gPixelCap = 1.9e6f; static void (^gFit)(void) = nil;
static float gLastX = 0, gLastZ = 0, gPrevX = 0, gPrevZ = 0;
static NSString *photoValue(int r) {
  float v = gPV[r];
  switch (r) {
    case 0: return [NSString stringWithFormat:@"%.0f mm", 12.0 / tan(v * M_PI / 360.0)];
    case 1: return v < 0.01f ? @"f/22 (all sharp)" : [NSString stringWithFormat:@"f/%.1f", 22.0 * pow(1.4 / 22.0, v / 4.0)];
    case 2: return [NSString stringWithFormat:@"%.1f m", v];
    case 3: return v < 0.01f ? @"1/4000 s (frozen)" : [NSString stringWithFormat:@"1/%.0f s", 500.0 / pow(2.0, v)];
    case 4: return [NSString stringWithFormat:@"%+.2f EV", v];
    case 11: return [NSString stringWithUTF8String:PFILTERS[std::max(0, std::min(7, int(v + 0.5f)))]];
    case 12: return [NSString stringWithFormat:@"%+.0f°", v];
    default: return [NSString stringWithFormat:@"%.2f", v];
  }
}
static NSArray<NSString *> *photoRowsNow() { NSMutableArray *rows = [NSMutableArray array]; for (int r = 0; r < NPROWS; r++) [rows addObject:[NSString stringWithFormat:@"%s\t%@", PROWS[r].name, photoValue(r)]]; return rows; }
static void photoAdjust(int dir) {
  const PhotoRow &R = PROWS[gPhotoRow]; float &v = gPV[gPhotoRow];
  if (gPhotoRow == 2) v *= dir > 0 ? 1.06f : 1 / 1.06f; else v += dir * R.step;
  v = std::max(R.lo, std::min(R.hi, v));
}
static void photoApply(NSRenderer *r, FrameData &F) {
  simd_float3 dir = simd_make_float3(sinf(gPYaw) * cosf(gPPitch), sinf(gPPitch), cosf(gPYaw) * cosf(gPPitch));
  F.cam.pos = gPPos; F.cam.target = gPPos + dir; F.cam.fovY = gPV[0]; F.cam.focus = gPV[2]; F.cam.blur = gPV[1] * 1.4f; F.cam.roll = gPV[12] * float(M_PI) / 180.f; F.cut = false;
  r.grade = simd_make_float4(powf(2.f, gPV[4]), gPV[5], gPV[6], gPV[9]);
  r.grade2 = simd_make_float4(gPV[10], float(int(gPV[11] + 0.5f)), gPV[7], gPV[8]);
  r.shutter = gPV[3] * 1.6f; r.pan = gPV[3] > 0.01f; r.panShift = gPPan;
  if (gWorld) gWorld->treesFor(F.cam, F);
}
static void photoLeave(NSRenderer *r) {
  r.grade = simd_make_float4(1, 1, 1, 1); r.grade2 = simd_make_float4(0, 0, 0, 0); r.shutter = 1; r.pan = NO; r.fullRes = NO; r.upscale = YES; r.stillJitter = -1;
  gPhoto = false; gPhotoExit = true; gPixelCap = 1.9e6f; if (gFit) gFit();
}
// the photograph itself: 3840 pixels wide, every pixel rendered (no upscaling), and many frames averaged (each nudged within the pixel,
// each with fresh lens samples) so that edges, focus blur and motion blur all come out smooth
static NSString *photoShoot(NSRenderer *r, id<MTLDevice> device, CGSize live) {
  const int W = 3840, H = int(round(3840.0 * live.height / fmax(1.0, live.width) / 2)) * 2, N = 24;
  MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm_sRGB width:W height:H mipmapped:NO];
  td.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead; td.storageMode = MTLStorageModeShared;
  id<MTLTexture> target = [device newTextureWithDescriptor:td];
  if (!target) return nil;
  std::vector<float> acc(size_t(W) * H * 3, 0.f); std::vector<uint8_t> px(size_t(W) * H * 4);
  float lut[256]; for (int i = 0; i < 256; i++) lut[i] = powf(i / 255.f, 2.2f);
  FrameData F = gMotion; photoApply(r, F);
  BOOL up = r.upscale; r.upscale = NO; r.fullRes = YES;
  for (int i = 0; i < N; i++) {
    r.stillJitter = i;
    [r renderTo:target frame:F time:gPTime + i * 0.0021f drawable:nil wait:YES];
    [target getBytes:px.data() bytesPerRow:W * 4 fromRegion:MTLRegionMake2D(0, 0, W, H) mipmapLevel:0];
    for (size_t k = 0, n = size_t(W) * H; k < n; k++) { acc[k * 3] += lut[px[k * 4]]; acc[k * 3 + 1] += lut[px[k * 4 + 1]]; acc[k * 3 + 2] += lut[px[k * 4 + 2]]; }
  }
  r.stillJitter = -1; r.upscale = up;
  for (size_t k = 0, n = size_t(W) * H; k < n; k++) { for (int c = 0; c < 3; c++) px[k * 4 + c] = uint8_t(std::min(255.f, powf(acc[k * 3 + c] / N, 1 / 2.2f) * 255.f + 0.5f)); px[k * 4 + 3] = 255; }
  NSString *dir = [[[[NSBundle mainBundle] executablePath] stringByDeletingLastPathComponent] stringByAppendingPathComponent:@"../photos"].stringByStandardizingPath;
  [[NSFileManager defaultManager] createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:nil];
  NSDateFormatter *df = [NSDateFormatter new]; df.dateFormat = @"yyyy-MM-dd HH.mm.ss";
  NSString *path = [dir stringByAppendingPathComponent:[NSString stringWithFormat:@"Night Street %@.png", [df stringFromDate:[NSDate date]]]];
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGContextRef ctx = CGBitmapContextCreate(px.data(), W, H, 8, W * 4, cs, kCGImageAlphaNoneSkipFirst | kCGBitmapByteOrder32Little);
  CGImageRef img = ctx ? CGBitmapContextCreateImage(ctx) : NULL;
  CGImageDestinationRef dst = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], (__bridge CFStringRef)UTTypePNG.identifier, 1, NULL);
  bool ok = false;
  if (dst && img) { CGImageDestinationAddImage(dst, img, NULL); ok = CGImageDestinationFinalize(dst); }
  if (dst) CFRelease(dst); if (img) CGImageRelease(img); if (ctx) CGContextRelease(ctx); CGColorSpaceRelease(cs);
  gHuntMsg = ok && gWorld && gWorld->modes() ? gWorld->modes()->photo(F.cam, float(W) / float(H)) : std::string();
  return ok ? path : nil;
}
static void photoEnter() {
  gStill = gFrame; gMotion = gFrame;
  for (auto &i : gStill.inst) i.prev = i.model;
  const Camera &c = gFrame.cam;
  simd_float3 d = simd_normalize(c.target - c.pos);
  gPPos = c.pos; gPYaw = atan2f(d.x, d.z); gPPitch = asinf(std::max(-1.f, std::min(1.f, d.y)));
  gPCar = simd_make_float3(gLastX, c.target.y, gLastZ);
  gPPan = simd_make_float3(gLastX - gPrevX, 0, gLastZ - gPrevZ);
  if (simd_length(gPPan) > 2.f) gPPan = simd_make_float3(0, 0, 0);   // (a reset or a change of car, not a movement)
  for (int r = 0; r < NPROWS; r++) gPV[r] = PROWS[r].def;
  gPV[0] = std::max(12.f, std::min(95.f, c.fovY)); gPV[2] = std::max(0.5f, simd_distance(c.pos, gPCar));
  gPhoto = true; gPhotoHide = false; gPhotoRow = 0; gPhotoShoot = 0; gPhotoMsg = nil;
  gPixelCap = 6.0e6f; if (gFit) gFit();
}

@implementation ViewDelegate
- (void)mtkView:(MTKView *)view drawableSizeWillChange:(CGSize)size {}
- (void)drawInMTKView:(MTKView *)view {
  id<CAMetalDrawable> d = view.currentDrawable;
  if (!d || !gWorld) return;
  CFTimeInterval now = CACurrentMediaTime();
  float dt = fminf(float(now - self.last), 0.05f);
  self.last = now;
  FrameData &frame = gFrame;
  if (gPlay) {   // WASD or arrows to drive, space = handbrake, C = camera, R = back to the start (the car is chosen in the garage)
    PlayerInput in;
    in.throttle = gKeys[13] || gKeys[126] ? 1.f : 0.f; in.brake = gKeys[1] || gKeys[125] ? 1.f : 0.f;
    in.steer = (gKeys[2] || gKeys[124] ? 1.f : 0.f) - (gKeys[0] || gKeys[123] ? 1.f : 0.f);
    in.handbrake = gKeys[49];
    in.manual = gManual; in.clutch = gManual && gShiftKey ? 1.f : 0.f;   // G: manual gearbox; E / Q: up / down a gear; Shift: clutch
    if (!gPaused) { in.shift = gEdgeShift; gEdgeShift = 0; }
    if (!gPaused) { in.reset = gEdgeReset; in.nextCamera = gEdgeCam; gEdgeReset = gEdgeCam = false; gEdgeCar = -1; }   // (a press that lands on a paused frame waits)
    gWorld->setInput(in);
  }
  static const bool perf = getenv("NS_PERF") != nullptr;   // NS_PERF=1: where each frame's time goes, once a second
  static double pU = 0, pR = 0, pF = 0, pMax = 0; static int pN = 0; static CFTimeInterval pLast = 0;
  CFTimeInterval tA = CACurrentMediaTime();
  if (gPhoto) {
    // the free camera: W A S D to move, Q and E down and up, arrow keys (or drag) to look; it stays within sight of the car and above the ground
    simd_float3 dir = simd_make_float3(sinf(gPYaw) * cosf(gPPitch), sinf(gPPitch), cosf(gPYaw) * cosf(gPPitch)), right = simd_normalize(simd_cross(dir, simd_make_float3(0, 1, 0)));
    float mv = 5.f * dt, tr = 1.1f * dt * std::max(0.25f, gPV[0] / 55.f);
    gPPos += dir * (mv * ((gKeys[13] ? 1.f : 0.f) - (gKeys[1] ? 1.f : 0.f))) + right * (mv * ((gKeys[2] ? 1.f : 0.f) - (gKeys[0] ? 1.f : 0.f)));
    gPPos.y += mv * ((gKeys[14] ? 1.f : 0.f) - (gKeys[12] ? 1.f : 0.f));
    gPYaw += tr * ((gKeys[123] ? 1.f : 0.f) - (gKeys[124] ? 1.f : 0.f)); gPPitch += tr * ((gKeys[126] ? 1.f : 0.f) - (gKeys[125] ? 1.f : 0.f));
    gPPitch = std::max(-1.45f, std::min(1.45f, gPPitch));
    simd_float3 off = gPPos - gPCar; float dl = simd_length(off);
    if (dl > 60.f) gPPos = gPCar + off * (60.f / dl);
    gPPos.y = std::max(gPPos.y, gScene.height(gPPos.x, gPPos.z) + 0.25f);
  } else if (!gPaused && !gMap) {
    gWorld->update(dt, frame);
    if (gPhotoExit) { frame.cut = true; gPhotoExit = false; }
    if (gPlay) { HudState hs = gWorld->hudState(); gPrevX = gLastX; gPrevZ = gLastZ; gLastX = hs.x; gLastZ = hs.z; }
  }
  CFTimeInterval tB = CACurrentMediaTime();
  { AudioState au = gWorld->audioState(); au.x.menu = gMenu || gWorld->garage() != 0;   // in the menu and the garage the car is ducked almost to silence (the world is still running underneath)
    audioUpdate(au, gPaused ? 0.f : gMap ? 0.25f : gMenu ? 0.7f : 1.f); }
  if (gHud) { gHud.photo = gPhoto; if (gPhoto) { gHud.photoRows = photoRowsNow(); gHud.photoRow = gPhotoRow; gHud.photoHide = gPhotoHide || gPhotoShoot > 0; gHud.photoMsg = (gPhotoMsg && now - gPhotoMsgT < 4) ? gPhotoMsg : nil; }
    gHud.showMenu = gMenu; gHud.paused = gPaused; gHud.showMap = gMap; [gHud tick]; }
  if (gPhoto) {
    if (gPhotoShoot > 0 && --gPhotoShoot == 0) {   // (one frame after the key, so that the panel has gone from the screen)
      NSString *path = photoShoot(self.renderer, view.device, CGSizeMake(d.texture.width, d.texture.height));
      gPhotoMsg = path ? (gHuntMsg.empty() ? [NSString stringWithFormat:@"Saved  photos/%@", path.lastPathComponent] : [NSString stringWithUTF8String:gHuntMsg.c_str()]) : @"Could not save the photo"; gPhotoMsgT = CACurrentMediaTime();
      audioUi(1);
    }
    bool blur = gPV[3] > 0.01f;
    FrameData &F = blur ? gMotion : gStill;
    photoApply(self.renderer, F);
    self.renderer.fullRes = YES; self.renderer.upscale = !blur;   // a frozen frame is refined over time at full size; a blurred one is drawn outright
    [self.renderer renderTo:d.texture frame:F time:gPTime drawable:d wait:NO];
  } else { gPTime = float(now - self.start); [self.renderer renderTo:d.texture frame:frame time:gPTime drawable:d wait:NO]; }
  if (perf) {
    CFTimeInterval tC = CACurrentMediaTime();
    pU += tB - tA; pR += tC - tB; if (pLast > 0) { pF += now - pLast; pMax = fmax(pMax, now - pLast); } pLast = now;
    if (++pN == 120) { fprintf(stderr, "PERF frame %.1f ms (worst %.1f)  update %.2f  hud+render-encode %.2f  gpu %.1f  inst %zu draws %zu parts %zu  hud-draw %.2f\n", pF / 120 * 1000, pMax * 1000, pU / 120 * 1000, pR / 120 * 1000, self.renderer.lastGPUms, frame.inst.size(), frame.draws.size(), frame.particles.size(), gHudDrawMs); pU = pR = pF = pMax = 0; pN = 0; }
  }
  static int frames = 0;
  ++frames;
  if ((gPlay || gMenu) && frames % 30 == 0) view.window.title = [NSString stringWithFormat:@"Night Street  ·  GPU %.1f ms", self.renderer.lastGPUms];
  if (!gPlay && !gMenu && frames % 60 == 0)
    view.window.title = [NSString stringWithFormat:@"Night Street (Metal) — GPU %.1f ms · %.0f×%.0f → %lu×%lu · %lu lights · ray tracing %@", self.renderer.lastGPUms, self.renderer.renderSize.width,
                                                   self.renderer.renderSize.height, (unsigned long)d.texture.width, (unsigned long)d.texture.height, (unsigned long)self.renderer.lightCount, self.renderer.rayTracing ? @"on" : @"off"];
}
@end


// --map out.png: a plan of the town as generated (2 m per pixel, north at the top), for checking the layout against the reference
static bool writeMap(const Scene &S, NSString *path) {
  const float X0 = S.x0 - 60, Z0 = S.z0 - 160, X1 = S.x1 + 60, Z1 = S.z1 + 230, PX = 2.f;
  const int W = int((X1 - X0) / PX), H = int((Z1 - Z0) / PX);
  std::vector<uint8_t> px(size_t(W) * H * 4, 255);
  auto put = [&](int x, int y, uint32_t c) { if (x < 0 || y < 0 || x >= W || y >= H) return; uint8_t *q = &px[(size_t(y) * W + x) * 4]; q[0] = c >> 16; q[1] = (c >> 8) & 255; q[2] = c & 255; };
  auto disc = [&](float wx, float wz, float r, uint32_t c) { int cx = int((wx - X0) / PX), cy = int((wz - Z0) / PX), rr = std::max(1, int(r / PX + 0.5f)); for (int y = -rr; y <= rr; y++) for (int x = -rr; x <= rr; x++) if (x * x + y * y <= rr * rr) put(cx + x, cy + y, c); };
  std::vector<float> shore(size_t(W), 1e9f);   // the coast road marks where the land ends
  for (int ei : S.coastEdges) for (auto &q : S.edges[size_t(ei)].pts) { int k = int((q.x - X0) / PX); for (int d = -40; d <= 40; d++) if (k + d >= 0 && k + d < W) shore[size_t(k + d)] = std::min(shore[size_t(k + d)], q.z - 12.5f + fabsf(float(d)) * 0.02f); }
  float lastS = -700; for (int k = 0; k < W; k++) { if (shore[size_t(k)] > 1e8f) shore[size_t(k)] = lastS; else lastS = shore[size_t(k)]; }
  for (int k = W - 2; k >= 0; k--) if (shore[size_t(k)] == -700 && shore[size_t(k + 1)] != -700 && k < W / 4) shore[size_t(k)] = shore[size_t(k + 1)];
  for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
    float wx = X0 + (x + 0.5f) * PX, wz = Z0 + (y + 0.5f) * PX, h = S.hillAt(wx, wz);
    uint32_t c = 0x25302a;
    if (wz < shore[size_t(x)]) c = wz > shore[size_t(x)] - 20 ? 0xcdbb92 : 0x12344f;
    else if (h > 0.4f) { int g = std::min(110, int(h * 0.7f)); c = uint32_t((0x20 + g / 2) << 16 | (0x48 + g) << 8 | (0x28 + g / 2)); }
    else if (fabsf(wx - CANAL_X) < CANAL_W / 2 || fabsf(wx - RIVER_X) < RIVER_W / 2) c = 0x2f7fc0;
    else { int gx = int(floorf(wx)) - S.occX0, gz = int(floorf(wz)) - S.occZ0; if (gx >= 0 && gz >= 0 && gx < S.occW && gz < S.occH && S.occ[size_t(gz) * S.occW + gx] == 4) c = 0x8a8791; }
    if (fabsf(wx - RAIL_X) < 2.5f && wz > shore[size_t(x)] - 200 && h < 0.5f && (int(wz) / 12) % 2 == 0) c = 0xf2f2f2;
    put(x, y, c);
  }
  std::vector<char> hill(S.edges.size(), 0); for (int ei : S.hillEdges) hill[size_t(ei)] = 1;
  for (int pass = 0; pass < 2; pass++) for (size_t ei = 0; ei < S.edges.size(); ei++) {
    const NetEdge &e = S.edges[ei];
    uint32_t col = hill[ei] ? 0xd9b46a : e.cls == 0 ? 0xf08a2c : e.cls == 1 ? 0xe9e2c8 : 0xb9b5aa;
    if ((e.cls == 0) != (pass == 1)) continue;   // avenues drawn last, on top
    for (auto &q : e.pts) disc(q.x, q.z, e.w / 2, col);
    for (int n : {e.a, e.b}) disc(S.nodes[size_t(n)].x, S.nodes[size_t(n)].z, e.w / 2, col);
  }
  if (S.tower.y >= 0) disc(S.tower.x, S.tower.z, 14, 0xff3030);
  if (S.summit.y >= 0) disc(S.summit.x, S.summit.z, 12, 0xffffff);
  if (S.lighthouse.y >= 0) disc(S.lighthouse.x, S.lighthouse.z, 12, 0xffe680);
  if (S.scrambleNode >= 0) disc(S.nodes[size_t(S.scrambleNode)].x, S.nodes[size_t(S.scrambleNode)].z, 10, 0xff60c0);
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGContextRef ctx = CGBitmapContextCreate(px.data(), size_t(W), size_t(H), 8, size_t(W) * 4, cs, uint32_t(kCGImageAlphaNoneSkipLast));
  CGImageRef img = ctx ? CGBitmapContextCreateImage(ctx) : NULL;
  CGImageDestinationRef dst = CGImageDestinationCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:path], (__bridge CFStringRef)UTTypePNG.identifier, 1, NULL);
  bool ok = false;
  if (dst && img) { CGImageDestinationAddImage(dst, img, NULL); ok = CGImageDestinationFinalize(dst); }
  if (dst) CFRelease(dst); if (img) CGImageRelease(img); if (ctx) CGContextRelease(ctx); CGColorSpaceRelease(cs);
  return ok;
}
static void gQuit();
@interface AppDelegate : NSObject <NSApplicationDelegate>
@end
@implementation AppDelegate
- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication *)app { return YES; }
- (void)applicationWillTerminate:(NSNotification *)n { gQuit(); }
@end
static AppDelegate *gAppDelegate; static id gViewDelegate;   // both delegate properties are weak: these keep the objects alive

static void gQuit() { audioStop(); gPlay = gMenu = false; [gHud removeFromSuperview]; gHud = nil; gWorld.reset(); }   // sound thread first, then the world (and its physics threads), in a known order
int main(int argc, const char *argv[]) {
  @autoreleasepool {
    std::string shot, view = "chase";
    int W = 1920, H = 1200, car = 0;
    float simTime = 6, scale = 0.67f, jsign = 1, rainAmt = -1;
    bool bench = false, rt = true, up = true, hasCam = false, play = true; int playCar = 1;   // the game starts in play mode; --watch gives the self-running film
    float cv[6] = {0};
    for (int i = 1; i < argc; i++) {
      std::string a = argv[i];
      if (a == "--shot" && i + 1 < argc) shot = argv[++i];
      else if (a == "--view" && i + 1 < argc) view = argv[++i];
      else if (a == "--size" && i + 1 < argc) sscanf(argv[++i], "%dx%d", &W, &H);
      else if (a == "--car" && i + 1 < argc) car = atoi(argv[++i]);
      else if (a == "--time" && i + 1 < argc) simTime = float(atof(argv[++i]));
      else if (a == "--scale" && i + 1 < argc) scale = float(atof(argv[++i]));
      else if (a == "--jsign" && i + 1 < argc) jsign = float(atof(argv[++i]));
      else if (a == "--rain" && i + 1 < argc) rainAmt = float(atof(argv[++i]));
      else if (a == "--cam" && i + 1 < argc) { hasCam = sscanf(argv[++i], "%f,%f,%f,%f,%f,%f", &cv[0], &cv[1], &cv[2], &cv[3], &cv[4], &cv[5]) == 6; }
      else if (a == "--bench") bench = true;
      else if (a == "--watch") play = false;
      else if (a == "--play") play = true;
      else if (a == "--playcar" && i + 1 < argc) playCar = atoi(argv[++i]);
      else if (a == "--nort") rt = false;
      else if (a == "--noup") up = false;
    }
    id<MTLDevice> device = MTLCreateSystemDefaultDevice();
    if (!device) { fprintf(stderr, "no Metal device\n"); return 1; }
    NSString *exeDir = [[([NSBundle mainBundle].executablePath ?: [NSProcessInfo processInfo].arguments[0]) stringByResolvingSymlinksInPath] stringByDeletingLastPathComponent];
    NSString *shaderPath = [exeDir stringByAppendingPathComponent:@"shaders.metal"];

    CFTimeInterval t0 = CACurrentMediaTime();
    buildSignAtlas(gScene);
    buildScene(gScene);
    if (const char *hp = getenv("NS_HILLPROF")) hillReport(gScene, hp);   // hill.cpp: measure the mountain roads
    for (int i = 1; i + 1 < argc; i++) if (std::string(argv[i]) == "--map") { bool ok = writeMap(gScene, [NSString stringWithUTF8String:argv[i + 1]]); fprintf(stderr, ok ? "wrote %s\n" : "could not write %s\n", argv[i + 1]); return ok ? 0 : 1; }
    buildScenery(gScene);
    buildModels(gScene, [[exeDir stringByAppendingPathComponent:@"models"] UTF8String]);
    buildCarModels(gScene);
    buildTraffic(gScene, [[exeDir stringByAppendingPathComponent:@"traffic"] UTF8String]);
    buildCarAssets(gScene, [[exeDir stringByAppendingPathComponent:@"cars"] UTF8String]);
    buildGarageKit(gScene);   // wheels, fitted parts and the garage room (tune.h)
    buildPeople(gScene, [[exeDir stringByAppendingPathComponent:@"people"] UTF8String]);
    buildTownMeshes(gScene);   // the train, barriers, car-wash brushes, scooter, bus, birds
    buildFestival(gScene);
    buildBreakables(gScene);   // street furniture that can be knocked down (crash.h)
    if (const char *hp = getenv("NS_HILLPROF")) hillReport(gScene, hp);   // (again once the trees and props stand: is anything in the road?)
    printf("scene: %d roads, %d junctions, %d buildings, %d trees, %zu lights, %zuk triangles (%.0f ms)\n", gScene.roads, gScene.junctions, gScene.buildings, gScene.trees,
           gScene.lights.size(), gScene.idx.size() / 3000, (CACurrentMediaTime() - t0) * 1000);
    NSRenderer *renderer = [[NSRenderer alloc] initWithDevice:device shaderPath:shaderPath scene:gScene];
    if (!renderer) return 1;
    renderer.rayTracing = rt && device.supportsRaytracing;
    renderer.upscale = up;
    renderer.renderScale = scale;
    renderer.jitterSign = jsign;
    { bool offline = !shot.empty(); for (int i = 1; i < argc; i++) if (std::string(argv[i]) == "--uishot") offline = true;   // the garage's save file sits beside the program; test runs leave it alone unless NS_SAVE names one
      if (getenv("NS_SAVE")) garageSetSave(getenv("NS_SAVE")); else if (offline) garageSetSave(""); }
    weatherArgs(argc, argv);   // --hour, --season, --wet, --fog, --snow, --storm ... (weather.h)
    gWorld = std::make_unique<World>(gScene);
    if (rainAmt >= 0) gWorld->setRain(rainAmt);
    if (getenv("NS_AUDIOTEST")) return audioSelfTest(gWorld.get(), gScene);   // offline sound tests (audio.mm)
    bool direct = false;
    for (int i = 1; i < argc; i++) if (std::string(argv[i]) == "--play") direct = true;
    bool uiOnly = false, carGiven = false; for (int i = 1; i < argc; i++) { if (std::string(argv[i]) == "--uishot") uiOnly = true; if (std::string(argv[i]) == "--playcar") carGiven = true; }
    const bool live = shot.empty() && !uiOnly;
    if ((live || getenv("NS_MENUPREFS")) && !carGiven) playCar = menuSavedCar(playCar);   // the car chosen in the garage is remembered between runs
    if (play && !hasCam && (direct || !shot.empty())) { gWorld->enablePlay(playCar); gPlay = true; }   // straight in (tests); otherwise the menu comes first
    else if (play && !hasCam) gMenu = true;
    gSel = playCar;
    menuBind(gWorld.get(), &gScene, &gPlay, &gMenu, &gPaused, &gManual, &gSel, gKeys, live);   // the menu system (menu.mm) works these flags from here on
    if (gMenu && live) { menuApplySaved(); menuStart(); }
    else if (getenv("NS_MENUPREFS")) menuApplySaved();   // (tests: the saved settings, without a window)
    const bool menuTest = !shot.empty() && menuTestBegin();   // tests: NS_MENU=<screen>, NS_MENUKEYS=<keys>

    {   // --uishot <prefix>: draw the menu and the HUD to PNG files (no window), for checking the layout
      std::string ui;
      for (int i = 1; i + 1 < argc; i++) if (std::string(argv[i]) == "--uishot") ui = argv[i + 1];
      if (!ui.empty()) {
        [NSApplication sharedApplication];
        HudView *hv = [[HudView alloc] initWithFrame:NSMakeRect(0, 0, 1440, 900)];
        [hv attachWorld:gWorld.get() scene:&gScene];
        auto snap = ^(NSString *path) {
          NSBitmapImageRep *rep = [hv bitmapImageRepForCachingDisplayInRect:hv.bounds];
          NSGraphicsContext *ctx = [NSGraphicsContext graphicsContextWithBitmapImageRep:rep];
          [NSGraphicsContext saveGraphicsState]; [NSGraphicsContext setCurrentContext:ctx];
          [[NSColor colorWithSRGBRed:0.10 green:0.09 blue:0.16 alpha:1] setFill]; NSRectFill(hv.bounds);
          [NSGraphicsContext restoreGraphicsState];
          [hv cacheDisplayInRect:hv.bounds toBitmapImageRep:rep];
          [[rep representationUsingType:NSBitmapImageFileTypePNG properties:@{}] writeToFile:path atomically:YES];
        };
        menuStart(); hv.showMenu = YES;   // (the main menu, without its 3D backdrop)
        snap([NSString stringWithFormat:@"%s_menu.png", ui.c_str()]);
        menuKeyDown(36, false);   // Return on DRIVE
        FrameData fr;
        for (int i = 0; i < 60 * 13; i++) gWorld->update(1 / 60.f, fr);
        hv.showMenu = NO;
        snap([NSString stringWithFormat:@"%s_hud.png", ui.c_str()]);
        hv.showMap = YES;
        snap([NSString stringWithFormat:@"%s_map.png", ui.c_str()]);
        return 0;
      }
    }
    if (!shot.empty()) {
      MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm_sRGB width:W height:H mipmapped:NO];
      td.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
      td.storageMode = MTLStorageModeShared;
      id<MTLTexture> target = [device newTextureWithDescriptor:td];
      bool aerial = view == "aerial";
      if (const char *gs = getenv("NS_GSHEET")) { extern int garageSheet(const char *, NSRenderer *, id<MTLTexture>, World *); return garageSheet(gs, renderer, target, gWorld.get()); }   // tests: garage contact sheets and timings (garagesheet.mm)
      FrameData frame;
      int steps = int(simTime * 60);
      // run the race, then lock the requested shot and render the last second (temporal history warms up)
      for (int i = 0; i < steps; i++) {
        if (i == steps - 90 && !aerial) gWorld->forceShot(car, view);
        gWorld->update(1 / 60.f, frame);
        if (aerial) {
          float mx = (gScene.x0 + gScene.x1) / 2, mz = (gScene.z0 + gScene.z1) / 2;
          frame.cam.pos = simd_make_float3(mx + 60, 210, mz + 330); frame.cam.target = simd_make_float3(mx, 0, mz - 20); frame.cam.fovY = 50; frame.cam.roll = 0;
          frame.cut = i == 0;
        }
        if (hasCam) { frame.cam.pos = simd_make_float3(cv[0], cv[1], cv[2]); frame.cam.target = simd_make_float3(cv[3], cv[4], cv[5]); frame.cam.fovY = 55; frame.cam.roll = 0; frame.cut = i == 0; gWorld->treesFor(frame.cam, frame); }
        if (i >= steps - 60) [renderer renderTo:target frame:frame time:i / 60.f drawable:nil wait:YES];
      }
      if (getenv("NS_PHOTOTEST")) {   // exercise photo mode end to end: freeze this frame, set the lens, take the 4K photograph
        HudState h0 = gWorld->hudState(); gWorld->update(1 / 60.f, frame); HudState hs = gWorld->hudState();
        gFrame = frame; gLastX = hs.x; gLastZ = hs.z; gPrevX = h0.x; gPrevZ = h0.z;
        gPTime = steps / 60.f; photoEnter();
        gPV[1] = float(atof(getenv("NS_PHOTOTEST"))); if (getenv("NS_PHOTOSHUTTER")) gPV[3] = float(atof(getenv("NS_PHOTOSHUTTER"))); if (getenv("NS_PHOTOFILTER")) gPV[11] = float(atof(getenv("NS_PHOTOFILTER")));
        CFTimeInterval t0 = CACurrentMediaTime();
        NSString *pp = photoShoot(renderer, device, CGSizeMake(W, H));
        printf("photo: %s (%.1f s)\n", pp ? pp.UTF8String : "FAILED", CACurrentMediaTime() - t0);
        return pp ? 0 : 1;
      }
      if (bench) {
        double sum = 0;
        for (int i = 0; i < 60; i++) {
          gWorld->update(1 / 60.f, frame);
          [renderer renderTo:target frame:frame time:(steps + i) / 60.f drawable:nil wait:YES];
          sum += renderer.lastGPUms;
        }
        { size_t tris = 0; for (auto &dr : frame.draws) tris += size_t(dr.range.count) / 3 * dr.instanceCount; { std::vector<std::pair<size_t, size_t>> top; for (size_t k = 0; k < frame.draws.size(); k++) top.push_back({size_t(frame.draws[k].range.count) / 3 * frame.draws[k].instanceCount, k}); std::sort(top.rbegin(), top.rend()); for (size_t k = 0; k < 6 && k < top.size(); k++) printf("  draw %zu: %u tris x %u = %zuk\n", top[k].second, frame.draws[top[k].second].range.count / 3, frame.draws[top[k].second].instanceCount, top[k].first / 1000); }
          { size_t kc[8] = {0}; double area[8] = {0}; for (size_t k = 0; k + 5 < frame.particles.size(); k += 6) { const PVert &a = frame.particles[k], &b = frame.particles[k + 1], &c = frame.particles[k + 2]; int kd = std::max(0, std::min(7, int(a.kind))); kc[kd]++; area[kd] += sqrt(pow(b.pos[0] - a.pos[0], 2) + pow(b.pos[1] - a.pos[1], 2) + pow(b.pos[2] - a.pos[2], 2)) * sqrt(pow(c.pos[0] - b.pos[0], 2) + pow(c.pos[1] - b.pos[1], 2) + pow(c.pos[2] - b.pos[2], 2)); } for (int k = 0; k < 8; k++) if (kc[k]) printf("  sprites kind %d: %zu, total area %.0f m2\n", k, kc[k], area[k]); }
          printf("frame: %zu instances, %zu draws, %zuk instanced triangles (trees and props from draw %zu)\n", frame.inst.size(), frame.draws.size(), tris / 1000, frame.baseDraws); }
        printf("GPU time: %.2f ms/frame, rendering %.0fx%.0f → %dx%d, ray tracing %s\n", sum / 60, renderer.renderSize.width, renderer.renderSize.height, W, H, renderer.rayTracing ? "on" : "off");
      }
      {
        // sharpness metric (mean luminance gradient) for tuning the upscaler
        std::vector<uint8_t> px(size_t(W) * H * 4);
        [target getBytes:px.data() bytesPerRow:W * 4 fromRegion:MTLRegionMake2D(0, 0, W, H) mipmapLevel:0];
        double g = 0;
        auto lum = [&](int x, int y) { const uint8_t *q = &px[(size_t(y) * W + x) * 4]; return 0.11 * q[0] + 0.59 * q[1] + 0.3 * q[2]; };
        for (int y = 0; y < H - 1; y++) for (int x = 0; x < W - 1; x++) g += fabs(lum(x + 1, y) - lum(x, y)) + fabs(lum(x, y + 1) - lum(x, y));
        printf("sharpness %.3f\n", g / (double(W) * H));
      }
      if (menuTest) {   // a menu, garage or driving screen: the display laid over the frame, as the window would show it
        if (!strcmp(getenv("NS_MENU"), "photopanel")) { gFrame = frame; HudState hs = gWorld->hudState(); gLastX = gPrevX = hs.x; gLastZ = gPrevZ = hs.z; photoEnter(); }
        bool mk = menuTestShot(target, [NSString stringWithUTF8String:shot.c_str()], gPhoto ? photoRowsNow() : nil);
        printf("%s %s\n", mk ? "wrote" : "FAILED to write", shot.c_str()); return mk ? 0 : 1;
      }
      if (gWorld->garage() && !getenv("NS_NOPANEL")) {   // a garage screen: lay its panel over the frame, as the window would
        std::vector<uint8_t> px(size_t(W) * H * 4);
        [target getBytes:px.data() bytesPerRow:W * 4 fromRegion:MTLRegionMake2D(0, 0, W, H) mipmapLevel:0];
        garageComposite(gWorld.get(), px.data(), W, H);
        [target replaceRegion:MTLRegionMake2D(0, 0, W, H) mipmapLevel:0 withBytes:px.data() bytesPerRow:W * 4];
      }
      if (getenv("NS_HUDSHOT")) { bool hk = modesHudShot(target, gWorld.get(), &gScene, [NSString stringWithUTF8String:shot.c_str()]); printf("%s %s\n", hk ? "wrote" : "FAILED to write", shot.c_str()); return hk ? 0 : 1; }   // modes: the frame with the display over it
      bool ok = writePNG(target, [NSString stringWithUTF8String:shot.c_str()]);
      printf("%s %s\n", ok ? "wrote" : "FAILED to write", shot.c_str());
      return ok ? 0 : 1;
    }

    NSApplication *app = [NSApplication sharedApplication];
    [app setActivationPolicy:NSApplicationActivationPolicyRegular];
    AppDelegate *ad = [AppDelegate new];
    app.delegate = ad; gAppDelegate = ad;
    NSRect fr = NSMakeRect(0, 0, 1440, 900);
    NSWindow *win = [[NSWindow alloc] initWithContentRect:fr styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskClosable | NSWindowStyleMaskResizable | NSWindowStyleMaskMiniaturizable
                                                  backing:NSBackingStoreBuffered defer:NO];
    win.title = @"Night Street (Metal)";
    MTKView *mv = [[MTKView alloc] initWithFrame:fr device:device];
    mv.colorPixelFormat = MTLPixelFormatBGRA8Unorm_sRGB;
    mv.framebufferOnly = YES;
    mv.preferredFramesPerSecond = 60;
    ViewDelegate *vdel = [ViewDelegate new];
    vdel.renderer = renderer;
    vdel.start = vdel.last = CACurrentMediaTime();
    mv.delegate = vdel; gViewDelegate = vdel;
    win.contentView = mv;
    // cap the drawable at ~1.9 megapixels (the window server scales it up): smooth frames on Retina / 4K displays
    mv.autoResizeDrawable = NO;
    void (^fit)(void) = ^{
      CGSize px = [mv convertSizeToBacking:mv.bounds.size];
      double k = fmin(1.0, sqrt(double(gPixelCap) / fmax(1.0, px.width * px.height)));
      mv.drawableSize = CGSizeMake(round(px.width * k), round(px.height * k));
    };
    fit(); gFit = fit;
    [[NSNotificationCenter defaultCenter] addObserverForName:NSWindowDidResizeNotification object:win queue:nil usingBlock:^(NSNotification *n) { fit(); }];
    [[NSNotificationCenter defaultCenter] addObserverForName:NSWindowDidChangeBackingPropertiesNotification object:win queue:nil usingBlock:^(NSNotification *n) { fit(); }];
    if (gPlay || gMenu) {
      gHud = [[HudView alloc] initWithFrame:mv.bounds];
      gHud.autoresizingMask = NSViewWidthSizable | NSViewHeightSizable;
      [gHud attachWorld:gWorld.get() scene:&gScene];
      [mv addSubview:gHud];
      audioStart();
      // keys released while the app is in the background never reach us: forget them all when focus is lost
      [[NSNotificationCenter defaultCenter] addObserverForName:NSApplicationDidResignActiveNotification object:nil queue:nil usingBlock:^(NSNotification *n) { memset(gKeys, 0, sizeof gKeys); if (gPlay && !gMenu && gWorld) { gPaused = true; gEdgeReset = gEdgeCam = false; gEdgeCar = -1; audioUpdate(gWorld->audioState(), 0.f); } }];   // paused and silent even if the window stops drawing
      [[NSNotificationCenter defaultCenter] addObserverForName:NSWindowDidResignKeyNotification object:nil queue:nil usingBlock:^(NSNotification *n) { memset(gKeys, 0, sizeof gKeys); }];
      [NSEvent addLocalMonitorForEventsMatchingMask:NSEventMaskKeyDown | NSEventMaskKeyUp handler:^NSEvent *(NSEvent *ev) {
        unsigned short k = ev.keyCode;
        bool down = ev.type == NSEventTypeKeyDown;
        if (k < 128) gKeys[k] = down && !(ev.modifierFlags & NSEventModifierFlagCommand);   // (a key-up must always register, even with Cmd held)
        if (ev.modifierFlags & NSEventModifierFlagCommand) return ev;   // leave Cmd-Q and friends alone
        if (menuKeys()) { if (down && !ev.isARepeat) menuKeyDown(k, (ev.modifierFlags & NSEventModifierFlagShift) != 0); return nil; }   // a menu, the pause screen or the garage: all of their keys are in menu.mm
        if (gPhoto) {
          if (!down) return nil;
          if (k == 27) { photoAdjust(-1); return nil; }                    // -  and  =  change the highlighted setting (they repeat while held)
          if (k == 24) { photoAdjust(1); return nil; }
          if (ev.isARepeat) return nil;
          if (k == 48 || k == 30) { gPhotoRow = (gPhotoRow + ((ev.modifierFlags & NSEventModifierFlagShift) ? NPROWS - 1 : 1)) % NPROWS; audioUi(0); }   // Tab or ]: next setting
          else if (k == 33) { gPhotoRow = (gPhotoRow + NPROWS - 1) % NPROWS; audioUi(0); }                                                             // [: previous
          else if (k == 3) { gPV[2] = std::max(0.5f, simd_distance(gPPos, gPCar)); audioUi(0); }                                                       // F: focus on the car
          else if (k == 4) gPhotoHide = !gPhotoHide;                                                                                                    // H: hide the panel
          else if (k == 15) { float fov = gPV[0], foc = gPV[2]; for (int r = 0; r < NPROWS; r++) gPV[r] = PROWS[r].def; gPV[0] = fov; gPV[2] = foc; audioUi(0); }   // R: reset the picture settings
          else if (k == 49 || k == 36) { if (gPhotoShoot == 0) gPhotoShoot = 3; }                                                                       // Space or Return: take the photograph
          else if (k == 35 || k == 53) { photoLeave(((ViewDelegate *)gViewDelegate).renderer); memset(gKeys, 0, sizeof gKeys); audioUi(0); }            // P or Esc: back to the drive
          return nil;
        }
        if (gPlay && !gMenu && !gMap && !gPaused && gWorld && gWorld->modes() && gWorld->modes()->key(k, down, ev.isARepeat)) return nil;   // race: R held returns to the course, Return races again, F sets the difficulty (modes.h)
        if (!down || ev.isARepeat) return nil;
        if (k == 46 && !gPaused) { gMap = !gMap; gEdgeReset = gEdgeCam = false; gEdgeCar = -1; audioUi(0); return nil; }   // M: the map
        if (gMap) { if (k == 53) { gMap = false; audioUi(0); } return nil; }                                            // (the world waits while it is open)
        if (k == 53 && !gPaused && gWorld->modes() && gWorld->modes()->escape()) { audioUi(0); return nil; }   // modes: Esc first abandons an activity (or closes the list)
        if (k == 53) { menuPause(); gEdgeReset = gEdgeCam = false; gEdgeCar = -1; audioUi(0); return nil; }   // Esc: the pause menu (resume, events, settings, main menu)
        if (gPlay && gWorld->modes() && (k == 37 || k == 48)) { if (k == 37) gWorld->modes()->flashLights(); else gWorld->modes()->togglePage(); audioUi(0); return nil; }   // modes: L flashes the headlights, Tab opens the list of things to do
        if (k == 35 && gPlay) { photoEnter(); memset(gKeys, 0, sizeof gKeys); audioUi(0); return nil; }   // P: photo mode
        if (k == 43 || k == 47) { audioRadioStep(k == 47 ? 1 : -1); return nil; }   // , and . : the radio, previous / next station
        if (k == 15) gEdgeReset = true;
        if (k == 5) { gManual = !gManual; audioUi(0); }
        if (k == 14 && gManual) gEdgeShift = 1;
        if (k == 12 && gManual) gEdgeShift = -1;
        if (k == 17) gWorld->weather().skipHours(1.5f); else if (k == 31) gWorld->weather().nextWeather(); else if (k == 40) gWorld->weather().nextSeason();   // T: on an hour and a half, O: weather, K: season
        if (k == 8) gEdgeCam = true;
        return nil;   // swallow the key so the system does not beep
      }];
    }
    [NSEvent addLocalMonitorForEventsMatchingMask:NSEventMaskFlagsChanged handler:^NSEvent *(NSEvent *ev) { gShiftKey = (ev.modifierFlags & NSEventModifierFlagShift) != 0; return ev; }];
    if (gPlay || gMenu) [NSEvent addLocalMonitorForEventsMatchingMask:NSEventMaskLeftMouseDragged | NSEventMaskScrollWheel handler:^NSEvent *(NSEvent *ev) {
      if (!gPhoto) return ev;
      if (ev.type == NSEventTypeScrollWheel) gPV[0] = std::max(12.f, std::min(95.f, gPV[0] - float(ev.scrollingDeltaY) * 0.15f));
      else { float k = 0.0035f * std::max(0.25f, gPV[0] / 55.f); gPYaw -= float(ev.deltaX) * k; gPPitch = std::max(-1.45f, std::min(1.45f, gPPitch - float(ev.deltaY) * k)); }
      return ev;
    }];
    [win center];
    [win makeKeyAndOrderFront:nil];
    [app activateIgnoringOtherApps:YES];
    [app run];
  }
  return 0;
}
