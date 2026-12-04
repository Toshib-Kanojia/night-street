// One visual language for every screen: main menu, garage, pause, driving display, map, activities, photo mode.
//
// The look is a late-90s Japanese tuner-magazine / option-catalogue / expressway-sign one:
//   - deep night navy and black, paper white, ONE hot accent (signal red). Green means "fitted / done / better",
//     hazard amber is only ever a warning (unsaved, worse). Nothing else is coloured.
//   - Latin: Avenir Next Condensed, heavy italic for titles and numbers, demi-bold caps (tracked out) for labels.
//     Japanese: Hiragino Sans (W6 / W3) as the secondary label under or beside the Latin one.
//   - square-cornered panels with a hairline along the top, right-leaning slabs behind whatever is selected,
//     numbered tabs ("01"), thin rules, and a small hazard stripe or checker used sparingly.
//   - no blurred shadows (they are the expensive part of drawing text): text over the moving street sits on a
//     panel or scrim, or carries a one-pixel hard shadow.
// Everything here is a static inline helper, so any .mm file can include it; sizes are in points (callers multiply by u).
#pragma once
#import <Cocoa/Cocoa.h>
#include <cmath>

// ---- palette ----
#define UI_HEX_INK 0x060912     // the darkest: scrims, text on light slabs
#define UI_HEX_NAVY 0x0B1322    // panels
#define UI_HEX_STEEL 0x1B2740   // raised parts of a panel (the empty part of a bar, an unselected tab)
#define UI_HEX_WHITE 0xF5F3EE   // paper white
#define UI_HEX_RED 0xE6332A     // signal red: the one accent (selection, the redline, you-are-here on a list)
#define UI_HEX_GREEN 0x2FD08F   // fitted / done / an improvement
#define UI_HEX_AMBER 0xF5B700   // hazard: unsaved, a warning, a loss
#define UI_HEX_BLUE 0x3D9BFF    // the player's dot on the maps (expressway-sign blue), nothing else

static inline NSColor *uiHex(uint32_t rgb, CGFloat a) { return [NSColor colorWithSRGBRed:((rgb >> 16) & 255) / 255.0 green:((rgb >> 8) & 255) / 255.0 blue:(rgb & 255) / 255.0 alpha:a]; }
static inline NSColor *uiWhite(CGFloat a) { return uiHex(UI_HEX_WHITE, a); }
static inline NSColor *uiInk(CGFloat a) { return uiHex(UI_HEX_INK, a); }
static inline NSColor *uiNavy(CGFloat a) { return uiHex(UI_HEX_NAVY, a); }
static inline NSColor *uiRed(CGFloat a) { return uiHex(UI_HEX_RED, a); }
static inline NSColor *uiGreen(CGFloat a) { return uiHex(UI_HEX_GREEN, a); }
static inline NSColor *uiAmber(CGFloat a) { return uiHex(UI_HEX_AMBER, a); }
static inline NSColor *uiBlue(CGFloat a) { return uiHex(UI_HEX_BLUE, a); }

// ---- type ----
enum { UI_BODY = 0, UI_LABEL = 1, UI_HEAVY = 2, UI_TITLE = 3, UI_LABEL_IT = 4, UI_JP = 5, UI_JP_BOLD = 6 };   // TITLE = heavy italic
static inline NSFont *uiFont(int face, CGFloat size) {
  static NSMutableDictionary<NSNumber *, NSFont *> *cache;
  if (!cache) cache = [NSMutableDictionary dictionary];
  NSNumber *key = @(face * 100000 + int(size * 8 + 0.5));
  NSFont *f = cache[key];
  if (f) return f;
  static NSString *const NAME[7] = {@"AvenirNextCondensed-Medium", @"AvenirNextCondensed-DemiBold", @"AvenirNextCondensed-Heavy", @"AvenirNextCondensed-HeavyItalic", @"AvenirNextCondensed-DemiBoldItalic", @"HiraginoSans-W3", @"HiraginoSans-W6"};
  static NSString *const FALL[7] = {@"HelveticaNeue-CondensedBold", @"HelveticaNeue-CondensedBold", @"HelveticaNeue-CondensedBlack", @"HelveticaNeue-CondensedBlack", @"HelveticaNeue-CondensedBold", @"HiraKakuProN-W3", @"HiraKakuProN-W6"};
  f = [NSFont fontWithName:NAME[face] size:size] ?: [NSFont fontWithName:FALL[face] size:size] ?: [NSFont boldSystemFontOfSize:size];
  cache[key] = f;
  return f;
}
// align: 0 left, 1 centre, 2 right (x is the anchor; y is the top of the line, in a flipped view). shadow: a hard one-pixel
// shadow for text that sits straight on the street. Returns the width drawn.
static inline CGFloat uiText(NSString *s, CGFloat x, CGFloat y, int face, CGFloat size, NSColor *col, int align = 0, CGFloat kern = 0, bool shadow = false) {
  if (!s.length) return 0;
  NSFont *f = uiFont(face, size);
  NSDictionary *at = @{NSFontAttributeName: f, NSForegroundColorAttributeName: col, NSKernAttributeName: @(kern)};
  CGFloat w = [s sizeWithAttributes:at].width - kern;   // (the tracking after the last letter is not part of the word)
  CGFloat px = align == 1 ? x - w / 2 : align == 2 ? x - w : x;
  if (shadow) [s drawAtPoint:NSMakePoint(px + 1, y + 1.5) withAttributes:@{NSFontAttributeName: f, NSForegroundColorAttributeName: uiInk(0.8 * col.alphaComponent), NSKernAttributeName: @(kern)}];
  [s drawAtPoint:NSMakePoint(px, y) withAttributes:at];
  return w;
}
static inline CGFloat uiTextWidth(NSString *s, int face, CGFloat size, CGFloat kern = 0) { return s.length ? [s sizeWithAttributes:@{NSFontAttributeName: uiFont(face, size), NSKernAttributeName: @(kern)}].width - kern : 0; }
// a paragraph wrapped inside a box
static inline void uiWrap(NSString *s, NSRect r, int face, CGFloat size, NSColor *col, CGFloat lineGap = 0) {
  NSMutableParagraphStyle *ps = [NSMutableParagraphStyle new]; ps.lineBreakMode = NSLineBreakByWordWrapping; ps.lineSpacing = lineGap;
  [s drawInRect:r withAttributes:@{NSFontAttributeName: uiFont(face, size), NSForegroundColorAttributeName: col, NSParagraphStyleAttributeName: ps}];
}

// ---- shapes ----
static inline void uiFill(NSRect r, NSColor *c) { [c setFill]; NSRectFillUsingOperation(r, NSCompositingOperationSourceOver); }
static inline void uiRule(CGFloat x, CGFloat y, CGFloat w, NSColor *c) { uiFill(NSMakeRect(x, y, w, 1), c); }
// a right-leaning slab (the italic's own angle): what sits behind a selected row, a tab, a tag
static inline NSBezierPath *uiSlabPath(NSRect r, CGFloat lean = 0.22) {
  CGFloat k = r.size.height * lean;
  NSBezierPath *p = [NSBezierPath bezierPath];
  [p moveToPoint:NSMakePoint(r.origin.x + k, r.origin.y)]; [p lineToPoint:NSMakePoint(NSMaxX(r), r.origin.y)];
  [p lineToPoint:NSMakePoint(NSMaxX(r) - k, NSMaxY(r))]; [p lineToPoint:NSMakePoint(r.origin.x, NSMaxY(r))]; [p closePath];
  return p;
}
static inline void uiSlab(NSRect r, NSColor *c, CGFloat lean = 0.22) { [c setFill]; [uiSlabPath(r, lean) fill]; }
// the standard panel: night navy, square corners, a hairline along the top and a short red index mark at its left end
static inline void uiPanel(NSRect r, CGFloat alpha = 0.86, bool mark = true) {
  uiFill(r, uiNavy(alpha));
  uiRule(r.origin.x, r.origin.y, r.size.width, uiWhite(0.28));
  uiRule(r.origin.x, NSMaxY(r) - 1, r.size.width, uiWhite(0.08));
  if (mark) uiFill(NSMakeRect(r.origin.x, r.origin.y, fmin(28, r.size.width), 3), uiRed(1));
}
// a scrim that fades out sideways (dir +1: dark on the left) or upwards (dir 2: dark at the bottom, dir 3: at the top)
static inline void uiScrim(NSRect r, int dir, CGFloat alpha) {
  NSGradient *g = [[NSGradient alloc] initWithColors:@[uiInk(alpha), uiInk(alpha * 0.72), uiInk(0)]];
  [g drawInRect:r angle:dir == 1 ? 0 : dir == -1 ? 180 : dir == 2 ? -90 : 90];
}
// black-and-amber hazard tape, and a checker: details, used sparingly
static inline void uiHazard(NSRect r, CGFloat a = 1) {
  [NSGraphicsContext saveGraphicsState]; NSRectClip(r);
  uiFill(r, uiAmber(a)); [uiInk(a) setFill];
  CGFloat h = r.size.height, st = h * 1.5;
  for (CGFloat x = r.origin.x - h; x < NSMaxX(r) + h; x += st * 2) {
    NSBezierPath *p = [NSBezierPath bezierPath];
    [p moveToPoint:NSMakePoint(x + h, r.origin.y)]; [p lineToPoint:NSMakePoint(x + h + st, r.origin.y)]; [p lineToPoint:NSMakePoint(x + st, NSMaxY(r))]; [p lineToPoint:NSMakePoint(x, NSMaxY(r))]; [p closePath]; [p fill];
  }
  [NSGraphicsContext restoreGraphicsState];
}
static inline void uiChecker(NSRect r, CGFloat cell, CGFloat a = 1) {
  [uiWhite(a) setFill];
  int rows = int(r.size.height / cell + 0.5), cols = int(r.size.width / cell + 0.5);
  for (int j = 0; j < rows; j++) for (int i = (j & 1); i < cols; i += 2) NSRectFillUsingOperation(NSMakeRect(r.origin.x + i * cell, r.origin.y + j * cell, cell, cell), NSCompositingOperationSourceOver);
}
// a numbered tab: "03" on a red slab. Returns its width.
static inline CGFloat uiIndex(int n, CGFloat x, CGFloat y, CGFloat u, bool on = true) {
  NSRect r = NSMakeRect(x, y, 34 * u, 18 * u);
  uiSlab(r, on ? uiRed(1) : uiHex(UI_HEX_STEEL, 0.9));
  uiText([NSString stringWithFormat:@"%02d", n], x + 17 * u, y + 1.5 * u, UI_TITLE, 12.5 * u, uiWhite(on ? 1 : 0.7), 1, 0.5);
  return r.size.width;
}
// a screen's heading: numbered tab, the title in heavy italic, its Japanese name beside it, and a rule running off to the right
static inline void uiHeading(int n, NSString *title, NSString *jp, NSString *crumb, CGFloat x, CGFloat y, CGFloat w, CGFloat u) {
  uiIndex(n, x, y + 14 * u, u);
  CGFloat tw = uiText(title, x + 46 * u, y, UI_TITLE, 40 * u, uiWhite(1), 0, 0.5, true);
  CGFloat jw = uiText(jp, x + 60 * u + tw, y + 21 * u, UI_JP_BOLD, 14 * u, uiWhite(0.72), 0, 3, true);
  if (crumb.length) uiText(crumb, x + 78 * u + tw + jw, y + 20 * u, UI_LABEL, 14 * u, uiWhite(0.55), 0, 2.5, true);
  uiRule(x, y + 54 * u, w, uiWhite(0.30));
  uiFill(NSMakeRect(x, y + 54 * u, 120 * u, 2 * u), uiRed(1));
}
// a segmented bar, as on a catalogue's spec sheet. v: what is fitted (0..1); p: what is being previewed (< 0: nothing).
static inline void uiBar(NSRect r, CGFloat v, CGFloat p, NSColor *base, bool lowerIsBetter = false) {
  v = fmin(1.0, fmax(0.0, v));
  uiFill(r, uiHex(UI_HEX_STEEL, 0.9));
  if (p >= 0 && fabs(p - v) > 0.004) {
    p = fmin(1.0, fmax(0.0, p));
    bool better = (p > v) != lowerIsBetter;
    CGFloat lo = fmin(v, p), hi = fmax(v, p);
    uiFill(NSMakeRect(r.origin.x, r.origin.y, r.size.width * lo, r.size.height), base);
    uiFill(NSMakeRect(r.origin.x + r.size.width * lo, r.origin.y, r.size.width * (hi - lo), r.size.height), better ? uiGreen(1) : uiAmber(1));
  } else uiFill(NSMakeRect(r.origin.x, r.origin.y, r.size.width * v, r.size.height), base);
  [uiNavy(1) setFill];   // the cuts between segments
  for (int i = 1; i < 20; i++) NSRectFillUsingOperation(NSMakeRect(r.origin.x + r.size.width * i / 20.0 - 0.5, r.origin.y, 1, r.size.height), NSCompositingOperationSourceOver);
}
// a key cap with what it does beside it ("ESC  BACK"); returns the x after it. Drawn on a small dark backing so it reads over the street.
static inline CGFloat uiKey(NSString *key, NSString *what, CGFloat x, CGFloat y, CGFloat u, bool backing = true) {
  CGFloat kw = fmax(22 * u, uiTextWidth(key, UI_LABEL, 11.5 * u, 0.8) + 12 * u), ww = uiTextWidth(what, UI_LABEL, 12 * u, 1.6);
  if (backing) uiFill(NSMakeRect(x - 5 * u, y - 4 * u, kw + ww + 22 * u, 28 * u), uiInk(0.62));
  NSRect cap = NSMakeRect(x, y, kw, 20 * u);
  uiFill(cap, uiWhite(0.92));
  uiText(key, x + kw / 2, y + 2.5 * u, UI_LABEL, 11.5 * u, uiInk(1), 1, 0.8);
  uiText(what, x + kw + 8 * u, y + 2 * u, UI_LABEL, 12 * u, uiWhite(0.86), 0, 1.6);
  return x + kw + ww + 30 * u;
}
// a row of key caps from pairs {key, what, key, what...}; align 0 from x rightwards, 2 ending at x
static inline void uiKeys(NSArray<NSString *> *pairs, CGFloat x, CGFloat y, CGFloat u, int align = 0) {
  if (align == 2) { CGFloat w = 0; for (NSUInteger i = 0; i + 1 < pairs.count; i += 2) w += fmax(22 * u, uiTextWidth(pairs[i], UI_LABEL, 11.5 * u, 0.8) + 12 * u) + uiTextWidth(pairs[i + 1], UI_LABEL, 12 * u, 1.6) + 30 * u; x -= w - 13 * u; }
  for (NSUInteger i = 0; i + 1 < pairs.count; i += 2) x = uiKey(pairs[i], pairs[i + 1], x, y, u);
}
// a small tag ("FITTED", "PREVIEW"): caps on a slab. Returns its width.
static inline CGFloat uiTag(NSString *s, CGFloat x, CGFloat y, CGFloat u, NSColor *fill, NSColor *ink, int align = 0) {
  CGFloat w = uiTextWidth(s, UI_LABEL, 10.5 * u, 1.4) + 18 * u;
  if (align == 2) x -= w;
  uiSlab(NSMakeRect(x, y, w, 16 * u), fill);
  uiText(s, x + w / 2, y + 1.5 * u, UI_LABEL, 10.5 * u, ink, 1, 1.4);
  return w;
}
// "12,340"
static inline NSString *uiThousands(double v) {
  static NSNumberFormatter *nf; if (!nf) { nf = [NSNumberFormatter new]; nf.numberStyle = NSNumberFormatterDecimalStyle; nf.maximumFractionDigits = 0; nf.groupingSeparator = @","; nf.usesGroupingSeparator = YES; }
  return [nf stringFromNumber:@(floor(v))];
}
