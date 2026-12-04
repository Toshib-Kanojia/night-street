#import "modes_ui.h"
#import "ui.h"
#import "uistyle.h"
#include "modes.h"
#import <ImageIO/ImageIO.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include <algorithm>
#include <cmath>

static NSColor *rgba(CGFloat r, CGFloat g, CGFloat b, CGFloat a) { return [NSColor colorWithSRGBRed:r green:g blue:b alpha:a]; }
static NSFont *face(CGFloat size, BOOL heavy) { return uiFont(heavy ? UI_HEAVY : UI_LABEL, size); }   // the shared style's faces (uistyle.h)
static NSString *ns(const std::string &s) { return [NSString stringWithUTF8String:s.c_str()] ?: @""; }
// align: 0 left, 1 centre, 2 right (x is the anchor)
static CGFloat text(NSString *s, CGFloat x, CGFloat y, CGFloat size, NSColor *col, int align, BOOL heavy, CGFloat kern) {
  return uiText(s, x, y, heavy ? UI_TITLE : UI_LABEL, size, col, align, kern, true);   // heavy: the italic title face; a hard shadow, not a blurred one
}
static NSColor *toneCol(int tone, CGFloat a) { return tone == 1 ? uiGreen(a) : tone == 2 ? uiAmber(a) : tone == 3 ? uiRed(a) : uiWhite(a); }   // good: green, bad: hazard amber, accent: signal red
static NSColor *kindCol(int kind, CGFloat a) {
  switch (kind) {
    case MK_DRIFT: return rgba(1.0, 0.42, 0.62, a);
    case MK_TOUGE: return rgba(0.90, 0.93, 1.0, a);
    case MK_LOOP: return rgba(0.40, 0.68, 1.0, a);
    case MK_DELIVERY: return rgba(0.42, 1.0, 0.72, a);
    case MK_MEET: return rgba(0.74, 0.60, 1.0, a);
    case MK_RACE: return rgba(1.0, 0.90, 0.55, a);
    default: return rgba(0.62, 0.88, 1.0, a);
  }
}
// ---- race: the look of the course guide and the race display, in one place (plain on purpose: restyle here) ----
namespace RaceStyle {
static NSColor *ribbon(CGFloat a) { return rgba(1.0, 0.80, 0.20, a); }        // the course on the maps
static NSColor *ribbonDone(CGFloat a) { return rgba(0.62, 0.56, 0.40, a); }   // the part already driven
static NSColor *casing(CGFloat a) { return rgba(0.02, 0.03, 0.05, a); }       // dark edge under the ribbon, and the veil over everything that is not the course
static NSColor *gate(CGFloat a) { return rgba(1.0, 1.0, 1.0, a); }
static NSColor *rival(CGFloat a) { return rgba(1.0, 0.30, 0.26, a); }
static NSColor *warn(CGFloat a) { return rgba(1.0, 0.16, 0.14, a); }          // WRONG WAY
static NSColor *warnInk(CGFloat a) { return rgba(1.0, 1.0, 1.0, a); }
static NSColor *lampRed(CGFloat a) { return rgba(1.0, 0.14, 0.12, a); }
static NSColor *lampGreen(CGFloat a) { return rgba(0.30, 1.0, 0.45, a); }
static NSColor *lampOff(CGFloat a) { return rgba(0.22, 0.23, 0.26, a); }
static const CGFloat MAP_VEIL = 0.50, MINI_VEIL = 0.42;                        // how far the rest of the map is dimmed
static const CGFloat RIBBON_MINI = 7.5, RIBBON_MAP = 9.0;                      // ribbon widths (units of the display)
static const CGFloat WARN_SIZE = 74, WARN_SUB = 40, NAV_SIZE = 30, TABLE_SIZE = 17;   // type sizes
}
static const char *GLYPH[7] = {"D", "T", "L", "J", "M", "R", ""};
static void glass(NSRect r, CGFloat rad, CGFloat alpha) { (void)rad; uiPanel(r, fmin(0.92, alpha + 0.34)); }   // the shared square panel: night navy, a hairline and a red index mark
static void bar(NSRect r, CGFloat v, CGFloat mark, NSColor *col) {
  uiFill(r, uiHex(UI_HEX_STEEL, 0.9));
  if (v > 0.004) uiFill(NSMakeRect(r.origin.x, r.origin.y, r.size.width * fmin(1.0, fmax(0.0, v)), r.size.height), col);
  if (mark >= 0) uiFill(NSMakeRect(r.origin.x + r.size.width * mark - 1, r.origin.y - 3, 2, r.size.height + 6), uiWhite(0.95));
}

// race: an arrow drawn as a path (no font has all of them): dir +1 turn left, -1 turn right, 2 straight on, 0 turn round
static void arrowGlyph(int dir, CGFloat cx, CGFloat cy, CGFloat r, CGFloat lw, NSColor *col) {
  NSBezierPath *p = [NSBezierPath bezierPath]; p.lineWidth = lw; p.lineCapStyle = NSLineCapStyleRound; p.lineJoinStyle = NSLineJoinStyleRound;
  auto head = [&](CGFloat x, CGFloat y, CGFloat dx, CGFloat dy) { CGFloat k = r * 0.55; [p moveToPoint:NSMakePoint(x - dx * k - dy * k, y - dy * k + dx * k)]; [p lineToPoint:NSMakePoint(x, y)]; [p lineToPoint:NSMakePoint(x - dx * k + dy * k, y - dy * k - dx * k)]; };
  if (dir == 2) { [p moveToPoint:NSMakePoint(cx, cy + r)]; [p lineToPoint:NSMakePoint(cx, cy - r)]; head(cx, cy - r, 0, -1); }
  else if (dir == 0) {   // up the right side, over the top, and back down the left
    [p moveToPoint:NSMakePoint(cx + r * 0.6, cy + r)]; [p lineToPoint:NSMakePoint(cx + r * 0.6, cy - r * 0.3)];
    [p appendBezierPathWithArcWithCenter:NSMakePoint(cx, cy - r * 0.3) radius:r * 0.6 startAngle:0 endAngle:180 clockwise:YES];
    [p lineToPoint:NSMakePoint(cx - r * 0.6, cy + r)]; head(cx - r * 0.6, cy + r, 0, 1);
  } else {
    CGFloat sg = dir > 0 ? -1 : 1;   // left is towards smaller x
    [p moveToPoint:NSMakePoint(cx - sg * r * 0.6, cy + r)]; [p lineToPoint:NSMakePoint(cx - sg * r * 0.6, cy - r * 0.5)]; [p lineToPoint:NSMakePoint(cx + sg * r * 0.8, cy - r * 0.5)];
    head(cx + sg * r * 0.8, cy - r * 0.5, sg, 0);
  }
  [col setStroke]; [p stroke];
}

struct Lay { CGFloat W, H, u; NSRect panel, prompt, count, card, page, nav, warn; };
static Lay layout(NSRect b) {
  Lay L; L.W = b.size.width; L.H = b.size.height; L.u = fmin(L.W / 1440.0, L.H / 900.0);
  CGFloat u = L.u;
  L.panel = NSMakeRect(L.W - 346 * u, 56 * u, 310 * u, 372 * u);
  // (each piece keeps clear of the minimap, the tachometer and the top strip of text, which are redrawn many times a second:
  //  anything overlapping them would be redrawn just as often)
  L.prompt = NSMakeRect(L.W / 2 - 366 * u, L.H - 108 * u, 732 * u, 56 * u);
  L.count = NSMakeRect(L.W / 2 - 170 * u, 178 * u, 340 * u, 232 * u);
  L.card = NSMakeRect(L.W / 2 - 320 * u, 150 * u, 640 * u, 560 * u);
  L.nav = NSMakeRect(L.W / 2 - 130 * u, 180 * u, 260 * u, 66 * u);     // race: the next turn
  L.warn = NSMakeRect(L.W / 2 - 350 * u, 262 * u, 700 * u, 250 * u);   // race: WRONG WAY
  L.page = NSMakeRect(L.W / 2 - 362 * u, 184 * u, 730 * u, 690 * u);
  return L;
}

void modesTick(NSView *view, World *world) {
  Modes *m = world ? world->modes() : nullptr;
  if (!m) return;
  const ModeHud &h = m->hud();
  static uint32_t last = 0; static BOOL hadPrompt = NO, hadCount = NO, hadCard = NO, hadPage = NO, hadNav = NO, hadWarn = NO;
  if (h.stamp == last) return;
  last = h.stamp;
  Lay L = layout(view.bounds);
  BOOL prompt = !h.prompt.empty(), count = !h.count.empty();
  if (h.page && hadPage) return;   // (the page is a still picture while it is open)
  if (h.page != hadPage || h.card != hadCard) { [view setNeedsDisplay:YES]; hadPage = h.page; hadCard = h.card; hadPrompt = prompt; hadCount = count; return; }
  [view setNeedsDisplayInRect:L.panel];
  if (prompt || hadPrompt) [view setNeedsDisplayInRect:L.prompt];
  if (count || hadCount) [view setNeedsDisplayInRect:L.count];
  BOOL nav = h.nav.on && h.nav.turnDist >= 0, warn = h.nav.on && (h.nav.warn || h.nav.returnT >= 0);
  if (nav || hadNav) [view setNeedsDisplayInRect:L.nav];
  if (warn || hadWarn) [view setNeedsDisplayInRect:L.warn];
  hadPrompt = prompt; hadCount = count; hadNav = nav; hadWarn = warn;
}

void modesDrawHud(NSView *view, World *world) {
  Modes *m = world ? world->modes() : nullptr;
  if (!m) return;
  const ModeHud &h = m->hud();
  Lay L = layout(view.bounds);
  CGFloat u = L.u, W = L.W;
  // ---- the activity panel, top right: what you are doing, the one number that matters, then the detail ----
  if ([view needsToDrawRect:L.panel]) {
    // (the time of night is already on the weather line under the car's name)
    if (h.active && !h.page) {
      CGFloat pw = 290 * u, px = W - 46 * u - pw, py = 84 * u, ph = (112 + 23 * h.rows.size() + 36 * h.meters.size() + (h.rows.empty() ? 0 : 6)) * u;
      glass(NSMakeRect(px, py, pw, ph), 18 * u, 0.42);
      NSColor *kc = kindCol(h.kind, 1);
      uiFill(NSMakeRect(px + 18 * u, py + 19 * u, 8 * u, 8 * u), kc);
      text(ns(h.title), px + 34 * u, py + 14 * u, 13 * u, rgba(1, 1, 1, 0.92), 0, NO, 3);
      text(ns(h.sub), px + 18 * u, py + 33 * u, 12.5 * u, rgba(1, 1, 1, 0.6), 0, NO, 0.4);
      CGFloat bw = text(ns(h.big), px + 18 * u, py + 50 * u, 44 * u, rgba(1, 1, 1, 1), 0, YES, 0.5);
      if (!h.tag.empty()) text(ns(h.tag), px + 26 * u + bw, py + 70 * u, 20 * u, kc, 0, YES, 1);
      CGFloat y = py + 106 * u;
      for (auto &r : h.rows) {
        text(ns(r.k), px + 18 * u, y, 13.5 * u, rgba(1, 1, 1, 0.6), 0, NO, 0.6);
        text(ns(r.v), px + pw - 18 * u, y, 14.5 * u, toneCol(r.tone, 0.96), 2, NO, 0.3);
        y += 23 * u;
      }
      if (!h.rows.empty()) y += 6 * u;
      for (auto &mt : h.meters) {
        text(ns(mt.label), px + 18 * u, y, 10.5 * u, rgba(1, 1, 1, 0.55), 0, NO, 2.2);
        if (!mt.hi.empty()) text(ns(mt.hi), px + pw - 18 * u, y, 10.5 * u, rgba(1, 1, 1, 0.45), 2, NO, 0.5);
        bar(NSMakeRect(px + 18 * u, y + 17 * u, pw - 36 * u, 6 * u), mt.v, mt.mark, mt.tone ? toneCol(mt.tone, 0.95) : rgba(1, 1, 1, 0.9));
        y += 36 * u;
      }
    }
  }
  // ---- one line at the foot of the screen: what this marker is, and the wait to start ----
  if (!h.prompt.empty() && !h.page && [view needsToDrawRect:L.prompt]) {
    NSDictionary *at = @{NSFontAttributeName: face(15 * u, NO), NSKernAttributeName: @(0.6)};
    CGFloat tw = [ns(h.prompt) sizeWithAttributes:at].width, pw = fmin(L.prompt.size.width - 8 * u, tw + 56 * u), ph = 40 * u, px = W / 2 - pw / 2, py = L.prompt.origin.y + 8 * u;
    glass(NSMakeRect(px, py, pw, ph), ph / 2, 0.5);
    text(ns(h.prompt), W / 2, py + 10 * u, 15 * u, rgba(1, 1, 1, 0.95), 1, NO, 0.6);
    if (h.promptT > 0) bar(NSMakeRect(px, py + ph - 4 * u, pw, 4 * u), h.promptT, -1, uiRed(1));
  }
  if (!h.count.empty() && !h.page && [view needsToDrawRect:L.count]) {
    CGFloat cy = L.count.origin.y;
    if (h.nav.lights >= 0) {   // race: the start lights, three reds then green
      CGFloat r = 15 * u, gap = 46 * u, bw = 3 * gap + 20 * u, bh = 2 * r + 20 * u;
      glass(NSMakeRect(W / 2 - bw / 2, cy, bw, bh), bh / 2, 0.7);
      for (int k = 0; k < 3; k++) {
        NSColor *c = h.nav.lights >= 4 ? RaceStyle::lampGreen(1) : k < h.nav.lights ? RaceStyle::lampRed(1) : RaceStyle::lampOff(1);
        [c setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(W / 2 + (k - 1) * gap - r, cy + 10 * u, 2 * r, 2 * r)] fill];
      }
      cy += bh;
    }
    text(ns(h.count), W / 2, cy + 6 * u, 120 * u, h.count == "GO" && h.nav.lights >= 0 ? RaceStyle::lampGreen(1) : rgba(1, 1, 1, h.count == "GO" ? 1.0 : 0.92), 1, YES, 2);
  }
  // ---- race: the next turn, top centre: an arrow and how far ("300 m") ----
  if (h.nav.on && h.nav.turnDist >= 0 && !h.nav.warn && h.count.empty() && !h.page && !h.card && [view needsToDrawRect:L.nav]) {
    NSString *d = h.nav.turnDist >= 1000 ? [NSString stringWithFormat:@"%.1f km", h.nav.turnDist / 1000] : h.nav.turnDist < 5 && h.nav.turnDir ? @"NOW" : [NSString stringWithFormat:@"%.0f m", h.nav.turnDist];
    NSString *note = h.nav.turnDir == 0 ? ns(h.nav.turnNote) : h.nav.turnDir > 0 ? @"LEFT" : @"RIGHT";
    CGFloat bw = 236 * u, bh = 54 * u, bx = W / 2 - bw / 2, by = L.nav.origin.y + 4 * u;
    glass(NSMakeRect(bx, by, bw, bh), bh / 2, 0.55);
    arrowGlyph(h.nav.turnDir == 0 ? 2 : h.nav.turnDir, bx + 40 * u, by + bh / 2, 15 * u, 5 * u, RaceStyle::ribbon(1));
    text(d, bx + 72 * u, by + 9 * u, RaceStyle::NAV_SIZE * u, rgba(1, 1, 1, 1), 0, YES, 0.5);
    text(note, bx + bw - 22 * u, by + 20 * u, 13 * u, rgba(1, 1, 1, 0.62), 2, NO, 2);
  }
  // ---- race: WRONG WAY (and 逆走 beneath), centre screen, flashing, with the way to go; then the offer to be put back ----
  if (h.nav.on && (h.nav.warn || h.nav.returnT >= 0) && !h.page && !h.card && [view needsToDrawRect:L.warn]) {
    CGFloat cx = W / 2, y = L.warn.origin.y;
    if (h.nav.warn) {
      NSString *big = h.nav.warn == 1 ? @"WRONG WAY" : h.nav.warn == 2 ? @"OFF COURSE" : @"MISSED CHECKPOINT";
      NSString *jp = h.nav.warn == 1 ? @"逆走" : h.nav.warn == 2 ? @"コース外" : @"通過していません";
      CGFloat size = (h.nav.warn == 3 ? 52 : RaceStyle::WARN_SIZE) * u, a = h.nav.flash ? 1.0 : 0.38;
      NSDictionary *at = @{NSFontAttributeName: face(size, YES), NSKernAttributeName: @(3.0)};
      CGFloat tw = [big sizeWithAttributes:at].width, bw = tw + 150 * u, bh = 150 * u;
      NSBezierPath *plate = [NSBezierPath bezierPathWithRoundedRect:NSMakeRect(cx - bw / 2, y, bw, bh) xRadius:14 * u yRadius:14 * u];
      [RaceStyle::warn(h.nav.flash ? 0.92 : 0.40) setFill]; [plate fill];
      plate.lineWidth = 3 * u; [RaceStyle::warnInk(a) setStroke]; [plate stroke];
      arrowGlyph(h.nav.warnArrow, cx - bw / 2 + 52 * u, y + bh / 2, 26 * u, 8 * u, RaceStyle::warnInk(1));
      text(big, cx + 36 * u, y + 8 * u, size, RaceStyle::warnInk(1), 1, YES, 3);
      text(jp, cx + 36 * u - 70 * u, y + 92 * u, RaceStyle::WARN_SUB * u, RaceStyle::warnInk(0.95), 1, YES, 6);
      text(ns(h.nav.warnLine), cx + 36 * u + 110 * u, y + 108 * u, 17 * u, RaceStyle::warnInk(0.9), 1, NO, 1.5);
    }
    if (h.nav.returnT >= 0) {
      CGFloat pw = 380 * u, ph = 44 * u, py = y + 164 * u;
      glass(NSMakeRect(cx - pw / 2, py, pw, ph), ph / 2, 0.72);
      text(@"HOLD  R  ·  RETURN TO TRACK", cx, py + 11 * u, 16 * u, rgba(1, 1, 1, 0.97), 1, NO, 1.5);
      if (h.nav.returnT > 0) bar(NSMakeRect(cx - pw / 2 + 26 * u, py + ph - 8 * u, pw - 52 * u, 4 * u), h.nav.returnT, -1, rgba(1, 1, 1, 0.95));
    }
  }
  // ---- the end card ----
  if (h.card && h.nav.results && !h.page && [view needsToDrawRect:L.card]) {   // race: the results table
    const ModeHud::Nav &n = h.nav;
    CGFloat cw = 600 * u, rh = 34 * u, ch = (150 + 30 * n.resRows.size()) * u + rh * n.res.size(), cx = W / 2 - cw / 2, cy = 160 * u, ts = RaceStyle::TABLE_SIZE * u;
    glass(NSMakeRect(cx, cy, cw, ch), 22 * u, 0.74);
    text(ns(n.resTitle), cx + 30 * u, cy + 20 * u, 34 * u, h.cardTone ? toneCol(h.cardTone, 1) : rgba(1, 1, 1, 1), 0, YES, 1.5);
    text(ns(n.resSub), cx + 30 * u, cy + 62 * u, 14 * u, rgba(1, 1, 1, 0.65), 0, NO, 0.5);
    CGFloat y = cy + 92 * u;
    for (size_t k = 0; k < n.res.size(); k++) {
      const ModeHud::Res &r = n.res[k];
      if (r.you) { [RaceStyle::ribbon(0.20) setFill]; [[NSBezierPath bezierPathWithRoundedRect:NSMakeRect(cx + 18 * u, y - 3 * u, cw - 36 * u, rh - 4 * u) xRadius:6 * u yRadius:6 * u] fill]; }
      NSColor *ink = r.you ? RaceStyle::ribbon(1) : rgba(1, 1, 1, 0.92);
      text([NSString stringWithFormat:@"%zu", k + 1], cx + 52 * u, y, ts + 2 * u, ink, 2, YES, 0);
      text(ns(r.name), cx + 72 * u, y + 1 * u, ts, ink, 0, NO, 0.6);
      text(ns(r.car), cx + 250 * u, y + 2 * u, ts - 3 * u, rgba(1, 1, 1, 0.55), 0, NO, 0.6);
      text(ns(r.time), cx + cw - 150 * u, y + 1 * u, ts, ink, 2, NO, 0.3);
      text(ns(r.gap), cx + cw - 30 * u, y + 1 * u, ts - 1 * u, rgba(1, 1, 1, 0.6), 2, NO, 0.3);
      y += rh;
    }
    [rgba(1, 1, 1, 0.14) setFill]; NSRectFillUsingOperation(NSMakeRect(cx + 30 * u, y + 2 * u, cw - 60 * u, 1), NSCompositingOperationSourceOver);
    y += 12 * u;
    for (auto &r : n.resRows) { text(ns(r.k), cx + 30 * u, y, 15 * u, rgba(1, 1, 1, 0.62), 0, NO, 0.5); text(ns(r.v), cx + cw - 30 * u, y, 16 * u, toneCol(r.tone, 0.98), 2, NO, 0.3); y += 30 * u; }
    text(ns(n.resFoot), cx + cw / 2, cy + ch - 28 * u, 12.5 * u, rgba(1, 1, 1, 0.7), 1, NO, 1.5);
  } else if (h.card && !h.page && [view needsToDrawRect:L.card]) {
    CGFloat cw = 440 * u, ch = (128 + 27 * h.cardRows.size()) * u, cx = W / 2 - cw / 2, cy = 210 * u;
    glass(NSMakeRect(cx, cy, cw, ch), 22 * u, 0.62);
    if (h.kind == MK_RACE || h.kind == MK_TOUGE || h.kind == MK_LOOP) uiChecker(NSMakeRect(cx + cw - 30 * u - 48 * u, cy + 30 * u, 48 * u, 16 * u), 8 * u, 0.85);   // a strip of chequered flag on a racing result
    text(ns(h.cardTitle), cx + 30 * u, cy + 20 * u, 32 * u, h.cardTone ? toneCol(h.cardTone, 1) : rgba(1, 1, 1, 1), 0, YES, 1);
    text(ns(h.cardSub), cx + 30 * u, cy + 62 * u, 14 * u, rgba(1, 1, 1, 0.65), 0, NO, 0.5);
    [rgba(1, 1, 1, 0.14) setFill]; NSRectFillUsingOperation(NSMakeRect(cx + 30 * u, cy + 88 * u, cw - 60 * u, 1), NSCompositingOperationSourceOver);
    CGFloat y = cy + 98 * u;
    for (auto &r : h.cardRows) {
      text(ns(r.k), cx + 30 * u, y, 15 * u, rgba(1, 1, 1, 0.62), 0, NO, 0.5);
      text(ns(r.v), cx + cw - 30 * u, y, 16 * u, toneCol(r.tone, 0.98), 2, NO, 0.3);
      y += 27 * u;
    }
    text(ns(h.cardFoot), cx + cw / 2, cy + ch - 24 * u, 11.5 * u, rgba(1, 1, 1, 0.42), 1, NO, 1.5);
  }
  // ---- the checklist page (Tab): photo hunts on the left, bests on the right ----
  if (h.page && [view needsToDrawRect:L.page]) {
    NSRect r = L.page; CGFloat x = r.origin.x, y = r.origin.y;
    glass(r, 24 * u, 0.74);
    int done = 0; for (auto &c : h.checks) done += c.done ? 1 : 0;
    { CGFloat tw = text(@"THINGS TO DO", x + 34 * u, y + 20 * u, 28 * u, rgba(1, 1, 1, 1), 0, YES, 0.6);
      uiText(@"やることリスト", x + 48 * u + tw, y + 33 * u, UI_JP_BOLD, 11.5 * u, uiWhite(0.6), 0, 2.5); }
    uiKeys(@[@"TAB", @"CLOSE  閉じる"], x + r.size.width - 34 * u, y + 28 * u, u, 2);
    text([NSString stringWithFormat:@"PHOTO HUNTS   %d / %zu", done, h.checks.size()], x + 34 * u, y + 70 * u, 12 * u, rgba(1, 1, 1, 0.6), 0, NO, 3);
    text(@"in photo mode (P)", x + 366 * u, y + 71 * u, 11 * u, rgba(1, 1, 1, 0.4), 2, NO, 0.5);
    CGFloat cy = y + 100 * u;
    for (auto &c : h.checks) {
      NSRect box = NSMakeRect(x + 34 * u, cy + 3 * u, 16 * u, 16 * u);
      NSBezierPath *bp = [NSBezierPath bezierPathWithRect:box];
      if (c.done) { [uiGreen(1) setFill]; [bp fill]; NSBezierPath *tk = [NSBezierPath bezierPath]; [tk moveToPoint:NSMakePoint(box.origin.x + 3.5 * u, box.origin.y + 8.5 * u)]; [tk lineToPoint:NSMakePoint(box.origin.x + 7 * u, box.origin.y + 12 * u)]; [tk lineToPoint:NSMakePoint(box.origin.x + 12.5 * u, box.origin.y + 4.5 * u)]; tk.lineWidth = 2 * u; [rgba(0.06, 0.08, 0.1, 1) setStroke]; [tk stroke]; }
      else { bp.lineWidth = 1.2 * u; [rgba(1, 1, 1, 0.45) setStroke]; [bp stroke]; }
      text(ns(c.name), x + 62 * u, cy, 15.5 * u, rgba(1, 1, 1, c.done ? 0.6 : 0.96), 0, NO, 0.4);
      text(ns(c.hint), x + 62 * u, cy + 20 * u, 11.5 * u, rgba(1, 1, 1, 0.42), 0, NO, 0.3);
      cy += 47.5 * u;
    }
    [rgba(1, 1, 1, 0.12) setFill]; NSRectFillUsingOperation(NSMakeRect(x + 384 * u, y + 70 * u, 1, r.size.height - 100 * u), NSCompositingOperationSourceOver);
    text(@"BESTS", x + 406 * u, y + 70 * u, 12 * u, rgba(1, 1, 1, 0.6), 0, NO, 3);
    cy = y + 100 * u;
    for (auto &b : h.bests) {
      text(ns(b.k), x + 406 * u, cy, 13.5 * u, rgba(1, 1, 1, 0.66), 0, NO, 0.4);
      text(ns(b.v), x + r.size.width - 34 * u, cy, 14 * u, rgba(1, 1, 1, b.v == "-" ? 0.35 : 0.96), 2, NO, 0.3);
      cy += 31 * u;
    }
  }
}

static void routeLine(const ModeHud &h, NSPoint (^at)(float, float), CGFloat width, float px, float pz, float range) {
  if (h.route.size() < 4) return;
  NSBezierPath *p = [NSBezierPath bezierPath]; BOOL pen = NO;
  for (size_t i = 0; i + 1 < h.route.size(); i += 2) {
    float x = h.route[i], z = h.route[i + 1];
    if (range > 0 && hypotf(x - px, z - pz) > range) { pen = NO; continue; }
    NSPoint q = at(x, z);
    if (pen) [p lineToPoint:q]; else [p moveToPoint:q];
    pen = YES;
  }
  p.lineWidth = width; p.lineCapStyle = NSLineCapStyleRound; p.lineJoinStyle = NSLineJoinStyleRound;
  [kindCol(h.kind, 0.85) setStroke]; [p stroke];
}

// race: the course on a map. Everything else is veiled, then the course is laid over it as a broad ribbon with a dark edge: the
// part already driven dull, the rest bright with chevrons along it, the gates, and the rivals with their places.
static void courseRibbon(const ModeHud &h, NSPoint (^at)(float, float), CGFloat u, CGFloat width, float px, float pz, float range, CGFloat veil) {
  const ModeHud::Nav &n = h.nav;
  [RaceStyle::casing(veil) setFill]; NSRectFillUsingOperation(NSMakeRect(-20000, -20000, 40000, 40000), NSCompositingOperationSourceOver);   // (clipped to the map by the caller)
  size_t np = h.route.size() / 2, nd = std::min(np, size_t(n.done));
  if (np < 2) return;
  std::vector<NSPoint> q(np); std::vector<char> in(np);
  for (size_t i = 0; i < np; i++) { float x = h.route[2 * i], z = h.route[2 * i + 1]; in[i] = !(range > 0 && hypotf(x - px, z - pz) > range); q[i] = at(x, z); }
  auto stroke = [&](size_t a, size_t b, CGFloat w, NSColor *c) {
    NSBezierPath *p = [NSBezierPath bezierPath]; BOOL pen = NO;
    for (size_t i = a; i <= b && i < np; i++) { if (!in[i]) { pen = NO; continue; } if (pen) [p lineToPoint:q[i]]; else [p moveToPoint:q[i]]; pen = YES; }
    p.lineWidth = w; p.lineCapStyle = NSLineCapStyleRound; p.lineJoinStyle = NSLineJoinStyleRound; [c setStroke]; [p stroke];
  };
  stroke(0, np - 1, width + 4 * u, RaceStyle::casing(0.9));
  if (nd > 0) stroke(0, nd, width * 0.62, RaceStyle::ribbonDone(0.75));
  stroke(nd, np - 1, width, RaceStyle::ribbon(1));
  {   // chevrons along what is still to come
    NSBezierPath *c = [NSBezierPath bezierPath]; CGFloat run = 0, every = width * 3.2, k = width * 0.36;
    for (size_t i = nd + 1; i < np; i++) {
      if (!in[i] || !in[i - 1]) continue;
      CGFloat dx = q[i].x - q[i - 1].x, dy = q[i].y - q[i - 1].y, l = hypot(dx, dy); if (l < 1e-3) continue;
      run += l; if (run < every) continue; run = 0; dx /= l; dy /= l;
      [c moveToPoint:NSMakePoint(q[i].x - dx * k - dy * k, q[i].y - dy * k + dx * k)]; [c lineToPoint:NSMakePoint(q[i].x + dx * k * 0.5, q[i].y + dy * k * 0.5)]; [c lineToPoint:NSMakePoint(q[i].x - dx * k + dy * k, q[i].y - dy * k - dx * k)];
    }
    c.lineWidth = fmax(1.2, width * 0.2); c.lineCapStyle = NSLineCapStyleRound; c.lineJoinStyle = NSLineJoinStyleMiter; [RaceStyle::casing(0.85) setStroke]; [c stroke];
  }
  for (auto &g : n.gates) {   // checkpoints as rings (the next one filled), the finish as a chequered square
    float dx = g.x - px, dz = g.z - pz, d = hypotf(dx, dz);
    BOOL far = range > 0 && d > range * 0.62f;
    if (far && g.kind == 0) continue;
    NSPoint c = far ? at(px + dx / d * range * 0.62f, pz + dz / d * range * 0.62f) : at(g.x, g.z);
    CGFloat r = width * (g.kind == 1 ? 1.05 : 0.8);
    if (g.kind == 2) {
      CGFloat s = width * 1.0;
      [RaceStyle::casing(1) setFill]; NSRectFill(NSMakeRect(c.x - s - 1.5 * u, c.y - s - 1.5 * u, 2 * s + 3 * u, 2 * s + 3 * u));
      for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++) { [((a + b) & 1 ? RaceStyle::casing(1) : RaceStyle::gate(1)) setFill]; NSRectFill(NSMakeRect(c.x - s + a * s, c.y - s + b * s, s, s)); }
      continue;
    }
    NSBezierPath *o = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x - r, c.y - r, 2 * r, 2 * r)];
    [(g.kind == 1 ? RaceStyle::gate(1) : RaceStyle::casing(1)) setFill]; [o fill];
    o.lineWidth = 2 * u; [(g.kind == 1 ? RaceStyle::casing(1) : RaceStyle::gate(0.95)) setStroke]; [o stroke];
  }
  for (auto &d : n.dots) {   // the rivals, each with its place
    if (range > 0 && hypotf(d.x - px, d.z - pz) > range) continue;
    NSPoint c = at(d.x, d.z); CGFloat r = width * 0.95;
    [RaceStyle::casing(1) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x - r - 1.5 * u, c.y - r - 1.5 * u, 2 * r + 3 * u, 2 * r + 3 * u)] fill];
    [RaceStyle::rival(1) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x - r, c.y - r, 2 * r, 2 * r)] fill];
    NSString *g = [NSString stringWithFormat:@"%d", d.pos];
    NSDictionary *at2 = @{NSFontAttributeName: face(r * 1.5, YES), NSForegroundColorAttributeName: rgba(1, 1, 1, 1)};
    NSSize sz = [g sizeWithAttributes:at2]; [g drawAtPoint:NSMakePoint(c.x - sz.width / 2, c.y - sz.height / 2) withAttributes:at2];
  }
}
CGFloat modesMiniZoom(World *world) { Modes *m = world ? world->modes() : nullptr; return m && m->hud().nav.on ? m->hud().nav.zoom : 1.0; }

void modesDrawMini(World *world, NSPoint (^at)(float x, float z), CGFloat u, float px, float pz, float range) {
  Modes *m = world ? world->modes() : nullptr;
  if (!m) return;
  BOOL course = m->hud().nav.on;
  if (course) courseRibbon(m->hud(), at, u, RaceStyle::RIBBON_MINI * u, px, pz, range, RaceStyle::MINI_VEIL); else routeLine(m->hud(), at, 3.2 * u, px, pz, range);
  for (auto &k : m->markers()) {
    if (course && k.kind == MK_TARGET && m->hud().nav.race) continue;   // (the gates are drawn with the course)
    float dx = k.x - px, dz = k.z - pz, d = hypotf(dx, dz);
    BOOL far = d > range * 0.62f;
    if (far && !k.state) continue;                                                // only the place you are heading for is shown beyond the map's edge
    NSPoint q = far ? at(px + dx / d * range * 0.62f, pz + dz / d * range * 0.62f) : at(k.x, k.z);
    CGFloat r = (k.state ? 6.5 : 4.5) * u;
    NSBezierPath *c = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r, q.y - r, 2 * r, 2 * r)];
    if (far) { c.lineWidth = 2 * u; [kindCol(k.kind, 0.95) setStroke]; [c stroke]; continue; }
    [rgba(0.06, 0.07, 0.09, 0.85) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r - 1.5 * u, q.y - r - 1.5 * u, 2 * r + 3 * u, 2 * r + 3 * u)] fill];
    [kindCol(k.kind, 1) setFill]; [c fill];
  }
}

void modesDrawMap(World *world, NSPoint (^at)(float x, float z), CGFloat u, CGFloat right, CGFloat top) {
  Modes *m = world ? world->modes() : nullptr;
  if (!m) return;
  BOOL course = m->hud().nav.on;
  if (course) courseRibbon(m->hud(), at, u, RaceStyle::RIBBON_MAP * u, 0, 0, -1, RaceStyle::MAP_VEIL); else routeLine(m->hud(), at, 4 * u, 0, 0, -1);
  for (auto &k : m->markers()) {
    if (course && k.kind == MK_TARGET && m->hud().nav.race) continue;
    NSPoint q = at(k.x, k.z);
    CGFloat r = (k.state ? 10 : 8) * u;
    [rgba(0.06, 0.07, 0.09, 0.9) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r - 1.5 * u, q.y - r - 1.5 * u, 2 * r + 3 * u, 2 * r + 3 * u)] fill];
    [kindCol(k.kind, 1) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(q.x - r, q.y - r, 2 * r, 2 * r)] fill];
    NSString *g = [NSString stringWithUTF8String:GLYPH[std::clamp(k.kind, 0, 6)]];
    NSDictionary *at2 = @{NSFontAttributeName: face(11.5 * u, YES), NSForegroundColorAttributeName: rgba(0.05, 0.06, 0.08, 1)};
    NSSize sz = [g sizeWithAttributes:at2];
    [g drawAtPoint:NSMakePoint(q.x - sz.width / 2, q.y - sz.height / 2) withAttributes:at2];
    if (k.state) text(ns(k.name), q.x + r + 6 * u, q.y - 8 * u, 13 * u, rgba(1, 1, 1, 0.95), 0, NO, 0.4);
  }
  // the key, beside the close hint
  static const char *NAME[6] = {"Drift zone", "Touge battle", "Midnight loop", "Delivery", "Car meet", "Race"};
  CGFloat x = right;
  for (int k = 5; k >= 0; k--) {
    x -= text([NSString stringWithUTF8String:NAME[k]], x, top, 12.5 * u, rgba(1, 1, 1, 0.72), 2, NO, 0.6) + 8 * u;
    CGFloat r = 6.5 * u;
    [kindCol(k, 1) setFill]; [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(x - 2 * r, top + 2 * u, 2 * r, 2 * r)] fill];
    NSDictionary *at2 = @{NSFontAttributeName: face(9.5 * u, YES), NSForegroundColorAttributeName: rgba(0.05, 0.06, 0.08, 1)};
    NSString *g = [NSString stringWithUTF8String:GLYPH[k]]; NSSize sz = [g sizeWithAttributes:at2];
    [g drawAtPoint:NSMakePoint(x - r - sz.width / 2, top + 2 * u + r - sz.height / 2) withAttributes:at2];
    x -= 2 * r + 20 * u;
  }
}

// tests: the frame the renderer made, with the game's display drawn over it exactly as the window would show it
// NS_HUDSHOT=1 the driving display, =map the city map, =page the checklist page
bool modesHudShot(id<MTLTexture> tex, World *world, const Scene *scene, NSString *path) {
  [NSApplication sharedApplication];
  NSUInteger W = tex.width, H = tex.height;
  NSMutableData *data = [NSMutableData dataWithLength:W * H * 4];
  [tex getBytes:data.mutableBytes bytesPerRow:W * 4 fromRegion:MTLRegionMake2D(0, 0, W, H) mipmapLevel:0];
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGContextRef bc = CGBitmapContextCreate(data.mutableBytes, W, H, 8, W * 4, cs, uint32_t(kCGImageAlphaNoneSkipFirst) | uint32_t(kCGBitmapByteOrder32Little));
  CGImageRef img = bc ? CGBitmapContextCreateImage(bc) : NULL;
  HudView *hv = [[HudView alloc] initWithFrame:NSMakeRect(0, 0, W, H)];
  [hv attachWorld:world scene:scene];
  std::string mode = getenv("NS_HUDSHOT") ? getenv("NS_HUDSHOT") : "";
  if (mode == "map") hv.showMap = YES;
  if (mode == "page" && world->modes() && !world->modes()->hud().page) world->modes()->togglePage();
  NSBitmapImageRep *rep = [hv bitmapImageRepForCachingDisplayInRect:hv.bounds];
  NSGraphicsContext *ctx = [NSGraphicsContext graphicsContextWithBitmapImageRep:rep];
  if (img) CGContextDrawImage(ctx.CGContext, CGRectMake(0, 0, rep.size.width, rep.size.height), img);
  [ctx flushGraphics];
  CFTimeInterval t0 = CACurrentMediaTime();
  [hv cacheDisplayInRect:hv.bounds toBitmapImageRep:rep];
  fprintf(stderr, "MODE hud drawn in %.2f ms (whole display, one pass)\n", (CACurrentMediaTime() - t0) * 1000);
  bool ok0 = [[rep representationUsingType:NSBitmapImageFileTypePNG properties:@{}] writeToFile:path atomically:YES];
  {   // what the activities' own part of the display costs to draw (twenty passes into a scratch bitmap)
    NSBitmapImageRep *scratch = [hv bitmapImageRepForCachingDisplayInRect:hv.bounds];
    [NSGraphicsContext saveGraphicsState]; [NSGraphicsContext setCurrentContext:[NSGraphicsContext graphicsContextWithBitmapImageRep:scratch]];
    CFTimeInterval t1 = CACurrentMediaTime();
    for (int i = 0; i < 20; i++) modesDrawHud(hv, world);
    fprintf(stderr, "MODE activities' display: %.2f ms a pass (panel, prompt, countdown, card or page as shown)\n", (CACurrentMediaTime() - t1) * 1000 / 20);
    [NSGraphicsContext restoreGraphicsState];
  }
  bool ok = ok0; if (false) ok = [[rep representationUsingType:NSBitmapImageFileTypePNG properties:@{}] writeToFile:path atomically:YES];
  if (img) CGImageRelease(img); if (bc) CGContextRelease(bc); CGColorSpaceRelease(cs);
  return ok;
}
