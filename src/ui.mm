#import "ui.h"
#include "audio.h"
#import "modes_ui.h"
#import "uistyle.h"
#import "menu.h"
#import <QuartzCore/QuartzCore.h>
extern double gHudDrawMs;
#include <cmath>
#include <algorithm>
#include <vector>

static NSColor *rgba(CGFloat r, CGFloat g, CGFloat b, CGFloat a) { return [NSColor colorWithSRGBRed:r green:g blue:b alpha:a]; }
// align: 0 left, 1 centre, 2 right (x is the anchor). The faces, and the hard shadow that stands in for the old blurred one, are the shared style's (uistyle.h):
// heavy + slant = the italic title face, heavy = upright heavy, otherwise the tracked label face.
static CGFloat text(NSString *s, CGFloat x, CGFloat y, CGFloat size, NSColor *col, int align, BOOL heavy, CGFloat slant, CGFloat kern) {
  return uiText(s, x, y, heavy ? (slant > 0 ? UI_TITLE : UI_HEAVY) : UI_LABEL, size, col, align, kern, true);
}
static NSString *thousands(double v) {
  static NSNumberFormatter *nf; if (!nf) { nf = [NSNumberFormatter new]; nf.numberStyle = NSNumberFormatterDecimalStyle; nf.maximumFractionDigits = 0; }
  return [nf stringFromNumber:@(floor(v))];
}

@implementation HudView {
  World *_world;
  const Scene *_scene;
  NSBezierPath *_roads[3], *_blockPath, *_seaPath;
  std::vector<float> _ebox;                 // each road's bounds: x0, z0, x1, z1
  std::vector<std::vector<int>> _cells;     // buildings by 64 m square
  int _gw, _gh; float _gx0, _gz0;
}
- (BOOL)isFlipped { return YES; }
- (BOOL)isOpaque { return NO; }
- (NSView *)hitTest:(NSPoint)p { return nil; }   // never takes the mouse
- (void)attachWorld:(World *)world scene:(const Scene *)scene {
  _world = world; _scene = scene;
  for (int c = 0; c < 3; c++) { _roads[c] = [NSBezierPath bezierPath]; _roads[c].lineCapStyle = NSLineCapStyleRound; _roads[c].lineJoinStyle = NSLineJoinStyleRound; }
  for (auto &e : scene->edges) {
    if (e.pts.size() < 2) continue;
    NSBezierPath *p = _roads[std::min(2, std::max(0, e.cls))];
    const NetNode &a = scene->nodes[size_t(e.a)], &b = scene->nodes[size_t(e.b)];
    [p moveToPoint:NSMakePoint(a.x, a.z)];
    for (size_t i = 0; i < e.pts.size(); i += 3) [p lineToPoint:NSMakePoint(e.pts[i].x, e.pts[i].z)];
    [p lineToPoint:NSMakePoint(b.x, b.z)];
  }
  _ebox.assign(scene->edges.size() * 4, 0.f);
  for (size_t ei = 0; ei < scene->edges.size(); ei++) {
    const NetEdge &e = scene->edges[ei];
    float x0 = 1e9f, z0 = 1e9f, x1 = -1e9f, z1 = -1e9f;
    auto grow = [&](float x, float z) { x0 = std::min(x0, x); z0 = std::min(z0, z); x1 = std::max(x1, x); z1 = std::max(z1, z); };
    grow(scene->nodes[size_t(e.a)].x, scene->nodes[size_t(e.a)].z); grow(scene->nodes[size_t(e.b)].x, scene->nodes[size_t(e.b)].z);
    for (auto &q : e.pts) grow(q.x, q.z);
    _ebox[ei * 4] = x0; _ebox[ei * 4 + 1] = z0; _ebox[ei * 4 + 2] = x1; _ebox[ei * 4 + 3] = z1;
  }
  _gx0 = scene->x0 - 64; _gz0 = scene->z0 - 64; _gw = int((scene->x1 - scene->x0) / 64) + 4; _gh = int((scene->z1 - scene->z0) / 64) + 4;
  _cells.assign(size_t(_gw) * _gh, {});
  _blockPath = [NSBezierPath bezierPath];
  for (size_t bi = 0; bi < scene->blocks.size(); bi++) {
    const Scene::Block &b = scene->blocks[bi];
    int c = int(floorf((b.c[0][0] - _gx0) / 64)), r = int(floorf((b.c[0][1] - _gz0) / 64));
    if (c >= 0 && r >= 0 && c < _gw && r < _gh) _cells[size_t(r) * _gw + c].push_back(int(bi));
    [_blockPath moveToPoint:NSMakePoint(b.c[0][0], b.c[0][1])];
    for (int k = 1; k < 4; k++) [_blockPath lineToPoint:NSMakePoint(b.c[k][0], b.c[k][1])];
    [_blockPath closePath];
  }
  // the bay: everything north of the coast road
  _seaPath = [NSBezierPath bezierPath];
  if (scene->coastEdges.size() > 2) {
    std::vector<NSPoint> shore;
    for (size_t k = 0; k + 2 < scene->coastEdges.size(); k++) for (auto &q : scene->edges[size_t(scene->coastEdges[k])].pts) shore.push_back(NSMakePoint(q.x, q.z - 16));
    std::sort(shore.begin(), shore.end(), [](NSPoint a, NSPoint b) { return a.x < b.x; });
    if (!shore.empty()) {
      CGFloat top = scene->z0 - 400;
      [_seaPath moveToPoint:NSMakePoint(scene->x0 - 400, top)]; [_seaPath lineToPoint:NSMakePoint(scene->x0 - 400, shore.front().y)];
      for (auto &q : shore) [_seaPath lineToPoint:q];
      [_seaPath lineToPoint:NSMakePoint(scene->x1 + 400, shore.back().y)]; [_seaPath lineToPoint:NSMakePoint(scene->x1 + 400, top)]; [_seaPath closePath];
    }
  }
}

// ---- the whole city, opened with M: north up, the same light-on-dark drawing as the minimap ----
- (void)drawMap {
  HudState h = _world->hudState();
  CGFloat W = self.bounds.size.width, H = self.bounds.size.height, u = fmin(W / 1440.0, H / 900.0);
  uiFill(self.bounds, uiInk(0.7));   // a night-navy scrim over the street
  const Scene &S = *_scene;
  CGFloat wx0 = S.x0 - 30, wx1 = S.x1 + 30, wz0 = S.z0 - 110, wz1 = S.z1 + 40, top = 84 * u, mg = 40 * u;
  CGFloat k = fmin((W - 2 * mg) / (wx1 - wx0), (H - top - mg) / (wz1 - wz0)), ox = (W - (wx1 - wx0) * k) / 2 - wx0 * k, oy = top - wz0 * k;
  NSAffineTransform *t = [NSAffineTransform transform];
  NSAffineTransformStruct m = {k, 0, 0, k, ox, oy};
  t.transformStruct = m;
  NSRect frame = NSMakeRect(ox + wx0 * k, top, (wx1 - wx0) * k, (wz1 - wz0) * k);
  [NSGraphicsContext saveGraphicsState];
  NSRectClip(frame);
  uiFill(frame, uiNavy(0.6));
  [rgba(0.30, 0.58, 0.95, 0.42) setFill]; [[t transformBezierPath:_seaPath] fill];
  {   // the mountain rises in bands
    for (int b = 0; b < 6; b++) { CGFloat z = 250 + b * 90; [rgba(0.45, 0.85, 0.55, 0.045) setFill]; NSRectFillUsingOperation(NSMakeRect(frame.origin.x, oy + z * k, frame.size.width, (wz1 - z) * k), NSCompositingOperationSourceOver); }
  }
  for (auto wtr : {simd_make_float2(CANAL_X, CANAL_W), simd_make_float2(RIVER_X, RIVER_W)}) { [rgba(0.35, 0.68, 1.0, 0.55) setFill]; CGFloat zA = -705, zB = wtr.x == CANAL_X ? 262 : wz1; NSRectFillUsingOperation(NSMakeRect(ox + (wtr.x - wtr.y / 2) * k, oy + zA * k, fmax(1.5, wtr.y * k), (zB - zA) * k), NSCompositingOperationSourceOver); }
  [rgba(1, 1, 1, 0.11) setFill]; [[t transformBezierPath:_blockPath] fill];
  {   // the railway
    NSBezierPath *rl = [NSBezierPath bezierPath];
    [rl moveToPoint:NSMakePoint(ox + RAIL_X * k, top)]; [rl lineToPoint:NSMakePoint(ox + RAIL_X * k, oy + 262 * k)];
    CGFloat dash[2] = {6 * u, 5 * u}; [rl setLineDash:dash count:2 phase:0]; rl.lineWidth = 1.5 * u; [rgba(1, 1, 1, 0.5) setStroke]; [rl stroke];
  }
  for (int c = 2; c >= 0; c--) {
    NSBezierPath *p = [t transformBezierPath:_roads[c]];
    p.lineCapStyle = NSLineCapStyleRound; p.lineJoinStyle = NSLineJoinStyleRound;
    p.lineWidth = fmax(1.0, (c == 0 ? 14 : c == 1 ? 10.5 : 7.2) * k * 1.0);
    [uiWhite(c == 0 ? 0.96 : c == 1 ? 0.62 : 0.34) setStroke]; [p stroke];   // white on navy, like a road sign: the main roads brightest
  }
  auto at = [&](float x, float z) { return NSMakePoint(ox + x * k, oy + z * k); };
  struct Label { const char *en, *jp; float x, z; };
  const Label names[] = {{"Namihama Bay", "波浜湾", 60, -905}, {"Port", "港湾地区", -880, -480}, {"West Side", "西側地区", -890, -90}, {"Neon Quarter", "ネオン街", -215, -380},
                         {"Downtown", "都心", 310, -380}, {"Old Town", "旧市街", 20, -20}, {"Farm Flats", "田園平野", 960, -90}, {"Mountain Pass", "山岳峠", -40, 440}};
  for (auto &n : names) {
    NSPoint q = at(n.x, n.z);
    text([[NSString stringWithUTF8String:n.en] uppercaseString], q.x, q.y - 14 * u, 18 * u, rgba(1, 1, 1, 0.96), 1, YES, 0.1, 1);
    uiText([NSString stringWithUTF8String:n.jp], q.x, q.y + 10 * u, UI_JP_BOLD, 10.5 * u, uiWhite(0.6), 1, 3, true);
  }
  struct Poi { const char *name; float x, z; };
  std::vector<Poi> poi = {{"Lighthouse Cape", S.lighthouse.x, S.lighthouse.z}, {"Pier & Beach", -215, -720}, {"Central Station", RAIL_X, -335}, {"Scramble Crossing", S.nodes[size_t(std::max(0, S.scrambleNode))].x, S.nodes[size_t(std::max(0, S.scrambleNode))].z},
                          {"Tower Park", S.tower.x, S.tower.z}, {"Summit Lookout", S.summit.x, S.summit.z}, {"River Bridge", RIVER_X, -335}};
  for (size_t i = 0; i < poi.size(); i++) {
    NSPoint q = at(poi[i].x, poi[i].z);
    CGFloat r = 9 * u;
    NSBezierPath *c = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r, q.y - r, 2 * r, 2 * r)];
    [uiNavy(0.92) setFill]; [c fill]; c.lineWidth = 1.0 * u; [uiWhite(0.85) setStroke]; [c stroke];
    uiText([NSString stringWithFormat:@"%zu", i + 1], q.x, q.y - 8 * u, UI_HEAVY, 11.5 * u, uiWhite(1), 1);
  }
  for (size_t i = 0; i + 2 < h.dots.size(); i += 3) {
    NSPoint q = at(h.dots[i], h.dots[i + 1]); BOOL drifter = h.dots[i + 2] < 0.5f; CGFloat r = (drifter ? 3.5 : 2) * u;
    [(drifter ? uiRed(1) : uiWhite(0.5)) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r, q.y - r, 2 * r, 2 * r)] fill];
  }
  modesDrawMap(_world, ^NSPoint(float x, float z) { return at(x, z); }, u, NSMaxX(frame) - 22 * u, frame.origin.y + 16 * u);   // modes: activity markers and the way to go
  {   // you
    NSPoint q = at(h.x, h.z);
    float fx = sinf(h.yaw), fz = cosf(h.yaw);
    NSBezierPath *cone = [NSBezierPath bezierPath];
    [cone moveToPoint:q]; [cone lineToPoint:NSMakePoint(q.x + fx * 34 * u - fz * 18 * u, q.y + fz * 34 * u + fx * 18 * u)]; [cone lineToPoint:NSMakePoint(q.x + fx * 34 * u + fz * 18 * u, q.y + fz * 34 * u - fx * 18 * u)]; [cone closePath];
    [rgba(0.04, 0.52, 1.0, 0.30) setFill]; [cone fill];
    CGFloat r = 8 * u;
    [rgba(1, 1, 1, 1) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r, q.y - r, 2 * r, 2 * r)] fill];
    r = 5.6 * u;
    [rgba(0.04, 0.52, 1.0, 1) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r, q.y - r, 2 * r, 2 * r)] fill];
  }
  [NSGraphicsContext restoreGraphicsState];
  uiRule(frame.origin.x, frame.origin.y, frame.size.width, uiWhite(0.3)); uiRule(frame.origin.x, NSMaxY(frame) - 1, frame.size.width, uiWhite(0.12));
  uiFill(NSMakeRect(frame.origin.x, frame.origin.y, 120 * u, 2 * u), uiRed(1));
  CGFloat hw = uiText(@"NAMIHAMA CITY", frame.origin.x, 24 * u, UI_TITLE, 36 * u, uiWhite(1), 0, 0.5, true);
  CGFloat jw = uiText(@"波浜市", frame.origin.x + hw + 16 * u, 43 * u, UI_JP_BOLD, 15 * u, uiWhite(0.75), 0, 4, true);
  uiText(@"CITY MAP   市街地図", frame.origin.x + hw + jw + 40 * u, 44 * u, UI_LABEL, 12.5 * u, uiWhite(0.5), 0, 2.4, true);
  uiKeys(@[@"M", @"CLOSE  閉じる"], NSMaxX(frame), 42 * u, u, 2);
  NSMutableString *legend = [NSMutableString string];
  for (size_t i = 0; i < poi.size(); i++) [legend appendFormat:@"%zu  %@      ", i + 1, [[NSString stringWithUTF8String:poi[i].name] uppercaseString]];
  uiText(legend, W / 2, H - 30 * u, UI_LABEL, 11.5 * u, uiWhite(0.72), 1, 1.4);
}

- (void)drawHud {
  HudState h = _world->hudState();
  CGFloat W = self.bounds.size.width, H = self.bounds.size.height, u = fmin(W / 1440.0, H / 900.0);
  if ([self needsToDrawRect:[self miniRect]])
  // ---- minimap, bottom left: the streets ahead as a tilted model in light, buildings standing up off the ground.
  // The map turns so that the way you are heading is always up; nearer things are drawn larger.
  {
    CGFloat PW = 300 * u, PH = 220 * u, px0 = 40 * u, py0 = H - 40 * u - PH, ox = px0 + PW / 2, oy = py0 + PH - 46 * u, sc = 0.78 * u * modesMiniZoom(_world);   // race: the map draws back as the car gathers speed on a course
    NSBezierPath *panel = [NSBezierPath bezierPathWithRect:NSMakeRect(px0, py0, PW, PH)];   // square-cornered, like every panel (uistyle.h)
    [NSGraphicsContext saveGraphicsState];
    [panel addClip];
    [uiNavy(0.5) setFill]; [panel fill];   // night navy: the street still shows through
    const float fx = sinf(h.yaw), fz = cosf(h.yaw);
    auto P = [&](float wx, float wz, float hy) {
      float dx = wx - h.x, dz = wz - h.z, uu = -fz * dx + fx * dz, vv = fx * dx + fz * dz;
      float k = float(sc) / (1 + std::clamp(vv, -90.f, 420.f) * 0.0024f);
      return NSMakePoint(ox + uu * k, oy - vv * k * 0.60f - hy * k * 1.2f);   // (heights are exaggerated, as on a relief model)
    };
    const float RNG = 400;
    for (auto wtr : {simd_make_float2(CANAL_X, CANAL_W), simd_make_float2(RIVER_X, RIVER_W)}) if (fabsf(h.x - wtr.x) < RNG) {   // canal and river
      NSBezierPath *w = [NSBezierPath bezierPath];
      [w moveToPoint:P(wtr.x - wtr.y / 2, h.z - RNG, 0)];
      for (float z = h.z - RNG + 40; z <= h.z + RNG; z += 40) [w lineToPoint:P(wtr.x - wtr.y / 2, z, 0)];
      for (float z = h.z + RNG; z >= h.z - RNG; z -= 40) [w lineToPoint:P(wtr.x + wtr.y / 2, z, 0)];
      [w closePath]; [rgba(0.35, 0.68, 1.0, 0.38) setFill]; [w fill];
    }
    NSBezierPath *rp[3] = {[NSBezierPath bezierPath], [NSBezierPath bezierPath], [NSBezierPath bezierPath]};
    for (size_t ei = 0; ei < _scene->edges.size(); ei++) {
      const float *bb = &_ebox[ei * 4];
      if (bb[0] > h.x + RNG || bb[2] < h.x - RNG || bb[1] > h.z + RNG || bb[3] < h.z - RNG) continue;
      const NetEdge &e = _scene->edges[ei];
      NSBezierPath *p = rp[std::min(2, std::max(0, e.cls))];
      const NetNode &na = _scene->nodes[size_t(e.a)], &nb = _scene->nodes[size_t(e.b)];
      [p moveToPoint:P(na.x, na.z, 0)];
      for (size_t i = 0; i < e.pts.size(); i += 4) [p lineToPoint:P(e.pts[i].x, e.pts[i].z, 0)];
      [p lineToPoint:P(nb.x, nb.z, 0)];
    }
    for (int c = 2; c >= 0; c--) {
      rp[c].lineCapStyle = NSLineCapStyleRound; rp[c].lineJoinStyle = NSLineJoinStyleRound;
      rp[c].lineWidth = (c == 0 ? 5.0 : c == 1 ? 3.2 : 1.8) * u; [rgba(1, 1, 1, c == 0 ? 0.92 : c == 1 ? 0.62 : 0.38) setStroke]; [rp[c] stroke];
    }
    {   // buildings: walls and roofs of light, drawn together so the whole block costs three fills
      NSBezierPath *walls = [NSBezierPath bezierPath], *roofs = [NSBezierPath bezierPath]; int batch = 0;
      int c0 = int(floorf((h.x - RNG - _gx0) / 64)), c1 = int(floorf((h.x + RNG - _gx0) / 64)), r0 = int(floorf((h.z - RNG - _gz0) / 64)), r1 = int(floorf((h.z + RNG - _gz0) / 64));
      for (int r = std::max(0, r0); r <= std::min(_gh - 1, r1); r++) for (int c = std::max(0, c0); c <= std::min(_gw - 1, c1); c++) for (int bi : _cells[size_t(r) * _gw + c]) {
        const Scene::Block &b = _scene->blocks[size_t(bi)];
        float dx = b.c[0][0] - h.x, dz = b.c[0][1] - h.z, vv = fx * dx + fz * dz, uu = -fz * dx + fx * dz;
        if (vv < -70 || vv > 250 || fabsf(uu) > 120 + vv * 0.5f) continue;   // outside the panel, or lost in the far fade
        float hh = std::min(b.h, 42.f);   // (towers are cut short, or they would hide the streets behind them)
        NSPoint g[4], t[4];
        for (int k = 0; k < 4; k++) { g[k] = P(b.c[k][0], b.c[k][1], 0); t[k] = P(b.c[k][0], b.c[k][1], hh); }
        for (int k = 0; k < 4; k++) { int n = (k + 1) % 4; [walls moveToPoint:g[k]]; [walls lineToPoint:g[n]]; [walls lineToPoint:t[n]]; [walls lineToPoint:t[k]]; [walls closePath]; }
        [roofs moveToPoint:t[0]]; [roofs lineToPoint:t[1]]; [roofs lineToPoint:t[2]]; [roofs lineToPoint:t[3]]; [roofs closePath];
        if (++batch == 24) {   // (filled in small batches: one enormous path is far slower to fill than many small ones)
          [rgba(1, 1, 1, 0.055) setFill]; [walls fill]; [rgba(1, 1, 1, 0.13) setFill]; [roofs fill];
          [walls removeAllPoints]; [roofs removeAllPoints]; batch = 0;
        }
      }
      [rgba(1, 1, 1, 0.055) setFill]; [walls fill];
      [rgba(1, 1, 1, 0.13) setFill]; [roofs fill];
    }
    for (size_t i = 0; i + 2 < h.dots.size(); i += 3) {   // other cars
      if (hypotf(h.dots[i] - h.x, h.dots[i + 1] - h.z) > RNG) continue;
      NSPoint q = P(h.dots[i], h.dots[i + 1], 0);
      BOOL drifter = h.dots[i + 2] < 0.5f;
      CGFloat r = (drifter ? 4.5 : 3) * u;
      [(drifter ? uiRed(1) : uiWhite(0.55)) setFill];
      [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r, q.y - r, 2 * r, 2 * r)] fill];
    }
    modesDrawMini(_world, ^NSPoint(float x, float z) { return P(x, z, 0); }, u, h.x, h.z, RNG);   // modes: activity markers and the way to go
    {   // you: a blue dot with a white rim, and a soft cone showing which way you face
      NSBezierPath *cone = [NSBezierPath bezierPath];
      [cone moveToPoint:NSMakePoint(ox, oy)]; [cone lineToPoint:NSMakePoint(ox - 20 * u, oy - 34 * u)]; [cone lineToPoint:NSMakePoint(ox + 20 * u, oy - 34 * u)]; [cone closePath];
      [[[NSGradient alloc] initWithColors:@[rgba(0.04, 0.52, 1.0, 0.45), rgba(0.04, 0.52, 1.0, 0.0)]] drawInBezierPath:cone angle:-90];
      CGFloat r = 8 * u;
      [rgba(1, 1, 1, 1) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(ox - r, oy - r, 2 * r, 2 * r)] fill];
      r = 5.6 * u;
      [rgba(0.04, 0.52, 1.0, 1) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(ox - r, oy - r, 2 * r, 2 * r)] fill];
    }
    [[[NSGradient alloc] initWithColors:@[uiNavy(0.0), uiNavy(0.7)]] drawInRect:NSMakeRect(px0, py0, PW, 54 * u) angle:-90];   // the far edge melts away
    [NSGraphicsContext restoreGraphicsState];
    uiRule(px0, py0, PW, uiWhite(0.3)); uiFill(NSMakeRect(px0, py0, 28 * u, 3 * u), uiRed(1));   // the panel's hairline and index mark
    {   // compass: N sits on the rim, in the direction of the sea
      float un = fz * 0 + fx * -1, vn = -fz;   // north is -z: across = -fx, ahead = -fz
      (void)un;
      CGFloat ax = -fx, ay = -fz, m = fmax(fabs(ax) / (PW / 2 - 14 * u), fabs(ay) / (PH / 2 - 14 * u));
      { CGFloat nx = px0 + PW / 2 + ax / m, ny = py0 + PH / 2 - ay / m; uiFill(NSMakeRect(nx - 8 * u, ny - 8 * u, 16 * u, 16 * u), uiRed(1)); uiText(@"N", nx, ny - 8.5 * u, UI_HEAVY, 11.5 * u, uiWhite(1), 1); }
      (void)vn;
    }

  }
  // ---- tachometer, gear and speed, bottom right ----
  if ([self needsToDrawRect:[self tachRect]]) {
    CGFloat cx = W - 190 * u, cy = H - 150 * u, R = 96 * u, a0 = 150, sweep = 240;
    [uiInk(0.34) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(cx - R - 12 * u, cy - R - 12 * u, 2 * R + 24 * u, 2 * R + 24 * u)] fill];   // a dark dial face, so the figures read over a lit street
    NSBezierPath *bg = [NSBezierPath bezierPath];
    [bg appendBezierPathWithArcWithCenter:NSMakePoint(cx, cy) radius:R startAngle:a0 endAngle:a0 + sweep clockwise:NO];
    bg.lineWidth = 11 * u; [rgba(0, 0, 0, 0.45) setStroke]; [bg stroke];
    bg.lineWidth = 9 * u; [rgba(1, 1, 1, 0.2) setStroke]; [bg stroke];
    NSBezierPath *red = [NSBezierPath bezierPath];
    [red appendBezierPathWithArcWithCenter:NSMakePoint(cx, cy) radius:R startAngle:a0 + sweep * 0.86 endAngle:a0 + sweep clockwise:NO];
    red.lineWidth = 9 * u; [uiRed(0.85) setStroke]; [red stroke];
    CGFloat rp = fmin(1.0, fmax(0.0, h.rpm));
    NSBezierPath *fill = [NSBezierPath bezierPath];
    [fill appendBezierPathWithArcWithCenter:NSMakePoint(cx, cy) radius:R startAngle:a0 endAngle:a0 + sweep * rp clockwise:NO];
    fill.lineWidth = 9 * u; [(rp > 0.88 ? uiRed(1) : uiWhite(1)) setStroke]; [fill stroke];
    for (int k = 0; k <= 8; k++) {
      CGFloat a = (a0 + sweep * k / 8.0) * M_PI / 180;
      NSBezierPath *tk = [NSBezierPath bezierPath];
      [tk moveToPoint:NSMakePoint(cx + cos(a) * (R - 12 * u), cy + sin(a) * (R - 12 * u))]; [tk lineToPoint:NSMakePoint(cx + cos(a) * (R - 20 * u), cy + sin(a) * (R - 20 * u))];
      tk.lineWidth = 2 * u; [rgba(1, 1, 1, 0.7) setStroke]; [tk stroke];
      text([NSString stringWithFormat:@"%d", k], cx + cos(a) * (R - 33 * u), cy + sin(a) * (R - 33 * u) - 8 * u, 12 * u, rgba(1, 1, 1, k >= 7 ? 0.95 : 0.6), 1, NO, 0, 0);
    }
    text(h.gear < 0 ? @"R" : h.gear == 0 ? @"N" : [NSString stringWithFormat:@"%d", h.gear], cx, cy - 50 * u, 66 * u, rp > 0.9 ? uiRed(1) : uiWhite(1), 1, YES, 0.16, 0);
    if (h.manual) uiTag(@"MT", cx - 62 * u, cy - 8 * u, u, uiRed(1), uiWhite(1));
    text([NSString stringWithFormat:@"%.0f", h.speedKmh], cx + 8 * u, cy + 30 * u, 52 * u, uiWhite(1), 1, YES, 0.16, 0);
    text(@"KM/H", cx + 8 * u, cy + 92 * u, 12.5 * u, uiWhite(0.75), 1, NO, 0, 3);
    if (false) {   // (fuel gauge: retired with the fuel itself)
      CGFloat bw = 118 * u, bx = cx + 10 * u - bw / 2, by = cy + 113 * u, f = fmin(1.0, fmax(0.0, h.fuel));
      [rgba(0, 0, 0, 0.45) setFill]; [[NSBezierPath bezierPathWithRoundedRect:NSMakeRect(bx - 1.5 * u, by - 1.5 * u, bw + 3 * u, 7 * u) xRadius:3.5 * u yRadius:3.5 * u] fill];
      [rgba(1, 1, 1, 0.2) setFill]; [[NSBezierPath bezierPathWithRoundedRect:NSMakeRect(bx, by, bw, 4 * u) xRadius:2 * u yRadius:2 * u] fill];
      [(h.litres >= 0 ? rgba(0.45, 0.78, 1.0, 1) : f < 0.15 ? rgba(1, 0.25, 0.3, 1) : rgba(1, 1, 1, 0.95)) setFill];
      if (f > 0.005) [[NSBezierPath bezierPathWithRoundedRect:NSMakeRect(bx, by, fmax(4 * u, bw * f), 4 * u) xRadius:2 * u yRadius:2 * u] fill];
      text(@"E", bx - 9 * u, by - 5.5 * u, 10.5 * u, f < 0.15 ? rgba(1, 0.3, 0.35, 1) : rgba(1, 1, 1, 0.6), 2, NO, 0, 0);
      text(@"F", bx + bw + 9 * u, by - 5.5 * u, 10.5 * u, rgba(1, 1, 1, 0.6), 0, NO, 0, 0);
    }
  }
  if (![self needsToDrawRect:[self textRect]] && !self.paused) return;
  // ---- skill chain, top centre ----
  if (h.combo > 0 || h.bannerT > 0) {
    CGFloat a = h.combo > 0 ? 1.0 : fmin(1.0, h.bannerT / 0.5);
    if (h.banner.size()) text([NSString stringWithUTF8String:h.banner.c_str()], W / 2, 62 * u, 32 * u, uiWhite(a), 1, YES, 0.18, 2.5);
    if (h.combo > 0) {
      CGFloat w = text(thousands(h.combo), W / 2, 100 * u, 52 * u, rgba(1, 1, 1, 1), 1, YES, 0.18, 1);
      if (h.mult > 1) { NSString *ms = [NSString stringWithFormat:@"×%d", h.mult]; CGFloat mw = uiTextWidth(ms, UI_TITLE, 26 * u) + 22 * u; uiSlab(NSMakeRect(W / 2 + w / 2 + 12 * u, 118 * u, mw, 34 * u), uiRed(1)); uiText(ms, W / 2 + w / 2 + 12 * u + mw / 2, 117 * u, UI_TITLE, 26 * u, uiWhite(1), 1); }
    }
  }
  {   // ---- a small card under the banner: the pump's running total, or what the shop had ----
    NSString *t1 = nil, *t2 = nil;
    if (h.litres >= 0) { t1 = h.fuel >= 0.999f ? @"TANK FULL" : @"REFUELLING"; t2 = [NSString stringWithFormat:@"%.1f L   \u00b7   \u00a5%@", h.litres, thousands(h.litres * 168)]; }
    else if (h.card.size()) { t1 = [NSString stringWithUTF8String:h.card.c_str()]; t2 = [NSString stringWithUTF8String:h.cardSub.c_str()]; }
    if (t1 && h.combo <= 0) {
      CGFloat cw = 310 * u, ch = 56 * u; NSRect r = NSMakeRect(W / 2 - cw / 2, 116 * u, cw, ch);
      uiPanel(r, 0.8);
      uiText([t1 uppercaseString], W / 2, r.origin.y + 8 * u, UI_TITLE, 18 * u, uiWhite(0.98), 1, 1.5);
      if (t2) uiText(t2, W / 2, r.origin.y + 32 * u, UI_LABEL, 13 * u, uiWhite(0.78), 1, 0.8);
    }
  }
  // ---- score and car, top left ----
  if (h.score > 0 || h.combo > 0) {   // the score only once there is one: cruising shows just the map, the dial and the clock
    text(@"SKILL SCORE", 46 * u, 40 * u, 14 * u, rgba(1, 1, 1, 0.65), 0, NO, 0, 4);
    text(thousands(h.score), 46 * u, 58 * u, 40 * u, rgba(1, 1, 1, 1), 0, YES, 0.16, 1);
    text([NSString stringWithFormat:@"BEST DRIFT  %@", thousands(h.best)], 46 * u, 108 * u, 13 * u, uiWhite(0.7), 0, NO, 0, 2);
  }
  { static NSString *const SEASON_JP[4] = {@"春", @"夏", @"秋", @"冬"};   // top right: the car, a rule, then clock, weather and season
    uiFill(NSMakeRect(W - 46 * u - 330 * u, 22 * u, 344 * u, 56 * u), uiInk(0.42));   // (a scrim: lit windows pass behind this corner)
    CGFloat cw = text([NSString stringWithUTF8String:h.car.c_str()], W - 46 * u, 26 * u, 18 * u, uiWhite(0.95), 2, YES, 0.12, 1);
    uiRule(W - 46 * u - cw, 52 * u, cw, uiWhite(0.4)); uiFill(NSMakeRect(W - 46 * u - 26 * u, 52 * u, 26 * u, 2 * u), uiRed(1));
    CGFloat sw = uiText(SEASON_JP[h.env.season & 3], W - 46 * u, 58.5 * u, UI_JP_BOLD, 11 * u, uiWhite(0.7), 2, 0, true);
    text([[NSString stringWithFormat:@"%02d:%02d   ·   %s   ·   %s", int(h.env.hour), int(fmodf(h.env.hour, 1) * 6) * 10, h.weather, seasonName(h.env.season)] uppercaseString], W - 46 * u - sw - 8 * u, 57 * u, 12 * u, uiWhite(0.7), 2, NO, 0, 2.2); }
  { float ra = 0; const char *rsub = nullptr, *rs = audioRadioToast(&ra, &rsub);   // the radio: station (and track) for a few seconds after a change
    if (rs) {   // a square panel with a red "FM" tab, top centre
      CGFloat rw = 430 * u, rh = (rsub ? 58 : 36) * u; NSRect rr = NSMakeRect(W / 2 - rw / 2, 34 * u, rw, rh);
      uiFill(rr, uiNavy(0.86 * ra)); uiRule(rr.origin.x, rr.origin.y, rw, uiWhite(0.28 * ra)); uiFill(NSMakeRect(rr.origin.x, rr.origin.y, 40 * u, rh), uiRed(ra));
      uiText(@"FM", rr.origin.x + 20 * u, rr.origin.y + rh / 2 - 10 * u, UI_TITLE, 15 * u, uiWhite(ra), 1, 0.5);
      uiText([[NSString stringWithUTF8String:rs] uppercaseString], rr.origin.x + 54 * u, rr.origin.y + 8 * u, UI_LABEL, 15.5 * u, uiWhite(0.97 * ra), 0, 1.4);
      if (rsub) uiText([NSString stringWithUTF8String:rsub], rr.origin.x + 54 * u, rr.origin.y + 32 * u, UI_BODY, 12.5 * u, uiWhite(0.7 * ra), 0, 0.3); } }
}
// The display is redrawn in pieces: the dials every frame, the minimap every other frame, the text a few times a second,
// and the menu, pause screen and full map only when they change. (Redrawing the whole window every frame cost 6-7 ms.)
- (NSRect)miniRect { CGFloat W = self.bounds.size.width, H = self.bounds.size.height, u = fmin(W / 1440.0, H / 900.0); (void)W; return NSMakeRect(34 * u, H - 266 * u, 312 * u, 232 * u); }
- (NSRect)tachRect { CGFloat W = self.bounds.size.width, H = self.bounds.size.height, u = fmin(W / 1440.0, H / 900.0); return NSMakeRect(W - 320 * u, H - 275 * u, 260 * u, 255 * u); }
- (NSRect)textRect { CGFloat W = self.bounds.size.width, H = self.bounds.size.height, u = fmin(W / 1440.0, H / 900.0); (void)H; return NSMakeRect(0, 20 * u, W, 158 * u); }
- (void)drawPhoto {
  CGFloat W = self.bounds.size.width, H = self.bounds.size.height, u = fmin(W / 1440.0, H / 900.0);
  if (self.photoMsg) {
    CGFloat mw = fmin(W - 80 * u, uiTextWidth(self.photoMsg, UI_LABEL, 15 * u, 1) + 80 * u);
    uiSlab(NSMakeRect(W / 2 - mw / 2, H - 150 * u, mw, 36 * u), uiGreen(1));
    uiText(self.photoMsg, W / 2, H - 143 * u, UI_LABEL, 15 * u, uiInk(1), 1, 1);
  }
  if (self.photoHide) return;
  // the camera's settings down the left, the highlighted one on a red slab; the keys in two rows along the bottom
  NSUInteger n = self.photoRows.count; CGFloat rowH = 31 * u, pw = 330 * u, ph = (n * 31 + 82) * u, px = 40 * u, py = 40 * u;
  uiPanel(NSMakeRect(px, py, pw, ph), 0.84);
  CGFloat tw = uiText(@"PHOTO", px + 22 * u, py + 14 * u, UI_TITLE, 26 * u, uiWhite(1), 0, 0.6);
  uiText(@"撮影", px + 34 * u + tw, py + 26 * u, UI_JP_BOLD, 12 * u, uiWhite(0.65), 0, 3);
  uiRule(px + 22 * u, py + 54 * u, pw - 44 * u, uiWhite(0.2));
  for (NSUInteger i = 0; i < n; i++) {
    NSArray<NSString *> *kv = [self.photoRows[i] componentsSeparatedByString:@"\t"];
    CGFloat y = py + 66 * u + i * rowH; BOOL on = int(i) == self.photoRow;
    if (on) uiSlab(NSMakeRect(px + 8 * u, y - 4 * u, pw - 16 * u, rowH - 3 * u), uiRed(1), 0.2);
    uiText([kv.firstObject uppercaseString], px + 24 * u, y, UI_LABEL, 13.5 * u, uiWhite(on ? 1.0 : 0.66), 0, 1.4);
    uiText(kv.count > 1 ? kv[1] : @"", px + pw - 24 * u, y - 1 * u, on ? UI_LABEL_IT : UI_LABEL, 14.5 * u, uiWhite(on ? 1 : 0.9), 2, 0.4);
  }
  uiKeys(@[@"W A S D", @"MOVE", @"Q E", @"DOWN / UP", @"ARROWS / DRAG", @"LOOK", @"SCROLL", @"ZOOM", @"TAB", @"NEXT SETTING", @"−  =", @"CHANGE"], 40 * u, H - 90 * u, u);
  uiKeys(@[@"F", @"FOCUS ON CAR", @"R", @"RESET", @"H", @"HIDE PANEL", @"SPACE", @"TAKE PHOTO  撮影", @"P", @"BACK  戻る"], 40 * u, H - 54 * u, u);
}
- (void)tick {
  if (menuTick(self)) return;   // a menu or the pause screen (menu.mm): a still picture, redrawn when a key changes it
  if (garagePanelOn(_world) | [self garageTick]) return;   // a garage screen is up: only its panel is drawn
  { static NSUInteger lh = 0; static BOOL lph = NO;
    NSUInteger h = self.photo ? (self.photoRows.description.hash ^ NSUInteger(self.photoRow * 7919) ^ (self.photoHide ? 1 : 0) ^ self.photoMsg.hash) : 0;
    if (lph != self.photo || lh != h) { lph = self.photo; lh = h; [self setNeedsDisplay:YES]; }
    if (self.photo) return; }
  static int n = 0; static BOOL lm = NO, lp = NO, lmap = NO, lplay = NO;
  BOOL playing = _world && _world->playing();
  if (lm != self.showMenu || lp != self.paused || lmap != self.showMap || lplay != playing) {
    lm = self.showMenu; lp = self.paused; lmap = self.showMap; lplay = playing;
    [self setNeedsDisplay:YES];
    return;
  }
  if (self.showMenu || self.paused || self.showMap || !playing) return;   // a still picture: nothing to redraw
  n++;
  modesTick(self, _world);
  [self setNeedsDisplayInRect:[self tachRect]];
  if (n % 2 == 0) [self setNeedsDisplayInRect:[self miniRect]];
  if (n % 4 == 0) [self setNeedsDisplayInRect:[self textRect]];
}
- (void)drawRect:(NSRect)dirty {
  if (!_world) return;
  CFTimeInterval t0 = CACurrentMediaTime();
  if (menuOn()) menuDraw(self); else if (garagePanelOn(_world)) [self drawGarage]; else if (self.photo) [self drawPhoto]; else if (self.showMenu) {} else if (_world->playing()) { if (self.showMap) [self drawMap]; else { [self drawHud]; if (!self.paused) modesDrawHud(self, _world); } }
  gHudDrawMs = (CACurrentMediaTime() - t0) * 1000;
}
@end
