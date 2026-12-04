// The garage's two screens, in the game's one visual language (uistyle.h): CAR SELECT (the home garage) and TUNING
// (six numbered pages). Both are still pictures over the moving 3D room: they are redrawn only when what they say changes.
// Also here: the garage's keys, and the test capture that lays a screen over an offline frame.
#import "ui.h"
#import "uistyle.h"
#import "menu.h"
#include "carstats.h"
#include "physics.h"
#include <vector>

static NSString *ns(const std::string &s) { return [NSString stringWithUTF8String:s.c_str()] ?: @""; }

static World *gGarageWorld = nullptr;
bool garagePanelOn(World *w) { gGarageWorld = w; return w && (w->garage() == 1 || w->garage() == 2); }

// ---- the spec sheet: five numbers with bars, as fitted and (while tuning) as previewed ----
struct StatRow { NSString *en, *jp, *unit; float fit, now, lo, hi; int decimals; bool lowerBetter; };
static std::vector<StatRow> statRows(World *w) {
  PhysCarSetup a, b; w->garageSetups(a, b);
  CarStats f = carStats(a), s = carStats(b);
  return {{@"POWER", @"出力", @"PS", f.ps, s.ps, 150, 800, 0, false}, {@"GRIP", @"グリップ", @"G", f.grip, s.grip, 0.9f, 1.6f, 2, false}, {@"WEIGHT", @"車重", @"KG", f.kg, s.kg, 1000, 1800, 0, true},
          {@"TOP SPEED", @"最高速", @"KM/H", f.top, s.top, 180, 340, 0, false}, {@"0-100 KM/H", @"加速", @"S", f.t100, s.t100, 2.5f, 9.5f, 1, true}};
}
// draws the rows from (x, y); returns the y below them
static CGFloat drawStats(World *w, CGFloat x, CGFloat y, CGFloat wd, CGFloat u, bool compare) {
  for (const StatRow &r : statRows(w)) {
    auto frac = [&](float v) { CGFloat k = (v - r.lo) / (r.hi - r.lo); return r.unit.length == 1 && r.lowerBetter ? 1 - k : k; };   // (the 0-100 time is drawn as quickness: a longer bar is a quicker car)
    bool timeRow = r.unit.length == 1 && r.lowerBetter;
    CGFloat lw = uiText(r.en, x, y, UI_LABEL, 12 * u, uiWhite(0.9), 0, 2);
    uiText(r.jp, x + lw + 10 * u, y + 1.5 * u, UI_JP, 10 * u, uiWhite(0.45), 0, 1.5);
    NSString *fmt = r.decimals == 2 ? @"%.2f" : r.decimals == 1 ? @"%.1f" : @"%.0f";
    NSString *val = r.decimals == 0 && r.now >= 1000 ? uiThousands(r.now) : [NSString stringWithFormat:fmt, r.now];
    float d = r.now - r.fit; bool changed = compare && fabsf(d) >= (r.decimals == 2 ? 0.005f : r.decimals == 1 ? 0.05f : 0.5f);
    CGFloat uw = uiText(r.unit, x + wd, y + 3 * u, UI_LABEL, 10 * u, uiWhite(0.5), 2, 1.5);
    CGFloat vw = uiText(val, x + wd - uw - 6 * u, y - 5 * u, UI_TITLE, 20 * u, uiWhite(1), 2, 0.3);
    if (changed) {
      bool better = (d > 0) != r.lowerBetter;
      NSString *ds = [NSString stringWithFormat:[@"%+" stringByAppendingString:[fmt substringFromIndex:1]], d];
      uiText(ds, x + wd - uw - vw - 16 * u, y - 1 * u, UI_LABEL_IT, 13 * u, better ? uiGreen(1) : uiAmber(1), 2, 0.5);
    }
    uiBar(NSMakeRect(x, y + 21 * u, wd, 7 * u), timeRow ? frac(r.fit) : frac(r.fit), compare ? frac(r.now) : -1, uiWhite(0.95), r.lowerBetter && !timeRow);
    y += 43 * u;
  }
  return y;
}
static void toast(const GaragePanel &p, CGFloat W, CGFloat y, CGFloat u) {
  if (p.msg.empty()) return;
  CGFloat mw = uiTextWidth(ns(p.msg), UI_LABEL, 15 * u, 1.5) + 70 * u;
  uiSlab(NSMakeRect(W / 2 - mw / 2, y, mw, 34 * u), uiGreen(1));
  uiText([ns(p.msg) uppercaseString], W / 2, y + 7 * u, UI_LABEL, 15 * u, uiInk(1), 1, 1.5);
}
static NSString *pct(float v) { return [NSString stringWithFormat:@"%.0f%%", v * 100]; }

// ---- CAR SELECT ----
static void drawSelect(const GaragePanel &p, World *w, CGFloat W, CGFloat H, CGFloat u) {
  uiScrim(NSMakeRect(0, 0, W, 150 * u), 3, 0.85);
  uiScrim(NSMakeRect(0, H - 250 * u, W, 250 * u), 2, 0.9);
  uiHeading(3, @"GARAGE", @"ガレージ", @"CAR SELECT   車両選択", 72 * u, 52 * u, W - 144 * u, u);
  int mine = menuCar(), n = p.cars;
  // the spec sheet, right
  NSRect s = NSMakeRect(W - 72 * u - 372 * u, 134 * u, 372 * u, 528 * u);
  uiPanel(s, 0.86);
  CGFloat x = s.origin.x + 22 * u, y = s.origin.y + 16 * u, wd = s.size.width - 44 * u;
  if (p.car == mine) uiTag(@"YOUR CAR   選択中", x, y, u, uiGreen(1), uiInk(1)); else uiTag(@"RETURN SELECTS THIS CAR", x, y, u, uiHex(UI_HEX_STEEL, 1), uiWhite(0.9));
  uiText([NSString stringWithFormat:@"%02d / %02d", p.car + 1, n], NSMaxX(s) - 22 * u, y, UI_TITLE, 13 * u, uiWhite(0.5), 2, 1);
  uiText(ns(carInfo(p.car).name), x, y + 22 * u, UI_TITLE, 29 * u, uiWhite(1), 0, 0.4);
  uiWrap(ns(carInfo(p.car).blurb), NSMakeRect(x, y + 62 * u, wd, 40 * u), UI_BODY, 13.5 * u, uiWhite(0.68), 1);
  uiRule(x, y + 104 * u, wd, uiWhite(0.18));
  y = drawStats(w, x, y + 118 * u, wd, u, false);
  uiRule(x, y - 4 * u, wd, uiWhite(0.18));
  uiText(@"FITTED", x, y + 6 * u, UI_LABEL, 11 * u, uiWhite(0.6), 0, 2.2);
  uiText(@"装着パーツ", x + 58 * u, y + 7 * u, UI_JP, 10 * u, uiWhite(0.45), 0, 1.5);
  y += 28 * u;
  for (size_t i = 0; i < p.fitted.size(); i++) {
    NSArray<NSString *> *kv = [ns(p.fitted[i]) componentsSeparatedByString:@"\t"];
    CGFloat cx = x + (i % 2) * (wd / 2 + 6 * u), cy = y + (i / 2) * 34 * u;
    uiText([kv.firstObject uppercaseString], cx, cy, UI_LABEL, 9.5 * u, uiWhite(0.45), 0, 1.6);
    uiText(kv.count > 1 ? kv[1] : @"", cx, cy + 12 * u, UI_LABEL, 13.5 * u, uiWhite(0.92), 0, 0.3);
  }
  y += 3 * 34 * u + 4 * u;
  uiRule(x, y, wd, uiWhite(0.18));
  NSString *cond = [NSString stringWithFormat:@"%@ KM     GRIME %@     TYRES %@     BODY %@", uiThousands(p.km), pct(p.dirt), pct(1 - p.tyre), p.dmg > 0.3f ? @"DAMAGED" : p.dmg > 0.02f ? @"MARKED" : @"STRAIGHT"];
  uiText(cond, x, y + 10 * u, UI_LABEL, 11 * u, p.dmg > 0.3f ? uiAmber(1) : uiWhite(0.62), 0, 1.4);
  // the cars, along the bottom: the one on show carries the red bar
  int vis = std::min(n, 5), first = std::max(0, std::min(n - vis, p.car - vis / 2));
  CGFloat gap = 10 * u, cw = fmin(236 * u, (W - 144 * u - (vis - 1) * gap) / vis), cy = H - 190 * u, cx0 = 72 * u;
  for (int c = first; c < first + vis; c++) {
    NSRect r = NSMakeRect(cx0 + (c - first) * (cw + gap), cy, cw, 96 * u); bool on = c == p.car;
    uiFill(r, on ? uiNavy(0.96) : uiNavy(0.72));
    uiFill(NSMakeRect(r.origin.x, r.origin.y, r.size.width, on ? 4 * u : 1), on ? uiRed(1) : uiWhite(0.22));
    uiText([NSString stringWithFormat:@"%02d", c + 1], r.origin.x + 14 * u, r.origin.y + 14 * u, UI_TITLE, 13 * u, on ? uiRed(1) : uiWhite(0.4), 0, 1);
    if (c == mine) uiTag(@"YOUR CAR", NSMaxX(r) - 12 * u, r.origin.y + 13 * u, u, uiGreen(1), uiInk(1), 2);
    NSString *nm = c < int(p.names.size()) ? ns(p.names[size_t(c)]) : @"";
    CGFloat fs = 20 * u; while (fs > 12 * u && uiTextWidth(nm, UI_TITLE, fs, 0.3) > cw - 28 * u) fs -= 1 * u;
    uiText(nm, r.origin.x + 14 * u, r.origin.y + 38 * u, UI_TITLE, fs, uiWhite(on ? 1 : 0.7), 0, 0.3);
    uiText(c < int(p.state.size()) ? [ns(p.state[size_t(c)]) uppercaseString] : @"", r.origin.x + 14 * u, r.origin.y + 68 * u, UI_LABEL, 10.5 * u, uiWhite(on ? 0.7 : 0.45), 0, 1.6);
  }
  if (first > 0) uiText(@"‹", cx0 - 22 * u, cy + 26 * u, UI_HEAVY, 30 * u, uiWhite(0.8));
  if (first + vis < n) uiText(@"›", cx0 + vis * (cw + gap), cy + 26 * u, UI_HEAVY, 30 * u, uiWhite(0.8));
  toast(p, W, cy - 52 * u, u);
  uiKeys(@[@"← →", @"CAR  車両", @"RETURN", @"SELECT  決定", @"TAB", @"TUNE  チューニング", @"ESC", @"BACK  戻る"], 72 * u, H - 54 * u, u);
}

// ---- TUNING ----
static void drawConfirm(const GaragePanel &p, CGFloat W, CGFloat H, CGFloat u) {
  uiFill(NSMakeRect(0, 0, W, H), uiInk(0.62));
  NSRect r = NSMakeRect(W / 2 - 310 * u, H / 2 - 130 * u, 620 * u, 236 * u);
  uiPanel(r, 0.97, false);
  uiHazard(NSMakeRect(r.origin.x, r.origin.y, r.size.width, 7 * u));
  CGFloat x = r.origin.x + 34 * u;
  CGFloat tw = uiText(@"UNSAVED CHANGES", x, r.origin.y + 28 * u, UI_TITLE, 32 * u, uiWhite(1), 0, 0.5);
  uiText(@"未保存の変更", x + tw + 16 * u, r.origin.y + 44 * u, UI_JP_BOLD, 13 * u, uiWhite(0.7), 0, 2.5);
  uiText([NSString stringWithFormat:@"%d part%s on the car %s being previewed, not fitted. Fit %s before leaving?", p.changes, p.changes == 1 ? "" : "s", p.changes == 1 ? "is" : "are", p.changes == 1 ? "it" : "them"], x, r.origin.y + 84 * u, UI_BODY, 16 * u, uiWhite(0.82), 0, 0.2);
  NSString *en[3] = {@"FIT & SAVE", @"DISCARD", @"KEEP TUNING"}, *jp[3] = {@"装着して保存", @"破棄", @"続ける"};
  CGFloat bw = 174 * u, gap = 15 * u, bx = x, by = r.origin.y + 140 * u;
  for (int i = 0; i < 3; i++) {
    bool on = i == p.confirmSel;
    uiSlab(NSMakeRect(bx, by, bw, 60 * u), on ? uiRed(1) : uiHex(UI_HEX_STEEL, 1));
    uiText(en[i], bx + bw / 2, by + 9 * u, UI_TITLE, 20 * u, uiWhite(on ? 1 : 0.78), 1, 0.6);
    uiText(jp[i], bx + bw / 2, by + 37 * u, UI_JP_BOLD, 10.5 * u, uiWhite(on ? 0.92 : 0.5), 1, 2);
    bx += bw + gap;
  }
  uiKeys(@[@"← →", @"CHOOSE  選択", @"RETURN", @"OK  決定", @"ESC", @"CANCEL  キャンセル"], r.origin.x, NSMaxY(r) + 14 * u, u);
}
static void drawTune(const GaragePanel &p, World *w, CGFloat W, CGFloat H, CGFloat u) {
  static NSString *const TAB_JP[6] = {@"ホイール", @"スタンス", @"ボディ", @"ペイント", @"エンジン", @"シャシー"};
  uiScrim(NSMakeRect(0, 0, W, 190 * u), 3, 0.88);
  uiScrim(NSMakeRect(0, H - 120 * u, W, 120 * u), 2, 0.8);
  uiHeading(3, @"GARAGE", @"ガレージ", [NSString stringWithFormat:@"TUNING   チューニング      %@", ns(p.sub)], 72 * u, 52 * u, W - 144 * u, u);
  // numbered tabs: the six pages
  CGFloat tx = 72 * u, ty = 122 * u;
  for (size_t i = 0; i < p.tabs.size(); i++) {
    bool on = int(i) == p.tab; NSString *en = ns(p.tabs[i]), *jp = i < 6 ? TAB_JP[i] : @"";
    CGFloat tw = 44 * u + uiTextWidth(en, UI_TITLE, 17 * u, 0.6) + uiTextWidth(jp, UI_JP_BOLD, 9.5 * u, 1.5) + 34 * u;
    uiSlab(NSMakeRect(tx, ty, tw, 34 * u), on ? uiRed(1) : uiNavy(0.84));
    uiText([NSString stringWithFormat:@"%02zu", i + 1], tx + 16 * u, ty + 9 * u, UI_TITLE, 12 * u, uiWhite(on ? 0.95 : 0.45), 0, 0.8);
    CGFloat ew = uiText(en, tx + 42 * u, ty + 5 * u, UI_TITLE, 17 * u, uiWhite(on ? 1 : 0.72), 0, 0.6);
    uiText(jp, tx + 50 * u + ew, ty + 12 * u, UI_JP_BOLD, 9.5 * u, uiWhite(on ? 0.9 : 0.42), 0, 1.5);
    tx += tw + 4 * u;
  }
  // ---- left: this page's parts, then the highlighted part's choices and what it does ----
  NSUInteger n = p.rows.size(); CGFloat rowH = 42 * u, lx = 72 * u, lw = 430 * u, lt = 176 * u;
  // the choices are laid out first (to know how tall the panel is): chips in rows, or swatches for colours
  struct Chip { NSRect r; int i; };
  std::vector<Chip> chips; bool sw = !p.swatch.empty() && p.swatch.size() == p.opts.size();
  CGFloat oy = lt + 14 * u + n * rowH + 44 * u, cxx = lx + 22 * u, cyy = oy, chipH = sw ? 30 * u : 25 * u;
  for (size_t i = 0; i < p.opts.size(); i++) {
    CGFloat cw = sw ? 30 * u : uiTextWidth(ns(p.opts[i]), UI_LABEL, 12.5 * u, 0.5) + 22 * u;
    if (cxx + cw > lx + lw - 22 * u) { cxx = lx + 22 * u; cyy += chipH + 7 * u; }
    chips.push_back({NSMakeRect(cxx, cyy, cw, chipH), int(i)});
    cxx += cw + (sw ? 7 : 6) * u;
  }
  CGFloat hintY = cyy + chipH + (sw ? 34 : 14) * u, lh = hintY + 48 * u - lt;
  uiPanel(NSMakeRect(lx, lt, lw, lh), 0.88);
  for (NSUInteger i = 0; i < n; i++) {
    NSArray<NSString *> *kv = [ns(p.rows[i]) componentsSeparatedByString:@"\t"];
    CGFloat y = lt + 14 * u + i * rowH; BOOL on = int(i) == p.row, ch = i < p.changed.size() && p.changed[i];
    if (on) uiSlab(NSMakeRect(lx + 8 * u, y, lw - 16 * u, rowH - 5 * u), uiRed(1), 0.2);
    else uiRule(lx + 22 * u, y + rowH - 3 * u, lw - 44 * u, uiWhite(0.07));
    uiText([NSString stringWithFormat:@"%02lu", (unsigned long)i + 1], lx + 24 * u, y + 11 * u, UI_TITLE, 11.5 * u, uiWhite(on ? 0.95 : 0.4), 0, 0.8);
    uiText([kv.firstObject uppercaseString], lx + 54 * u, y + 8 * u, UI_LABEL, 15.5 * u, uiWhite(on ? 1 : 0.8), 0, 1.2);
    NSString *val = kv.count > 1 ? kv[1] : @"";
    CGFloat rx = lx + lw - 24 * u;
    if (on) { uiText(@"›", rx, y + 3 * u, UI_HEAVY, 21 * u, uiWhite(1), 2); rx -= 18 * u; }
    CGFloat vw = uiText(val, rx, y + 8 * u, UI_LABEL, 15.5 * u, on ? uiWhite(1) : ch ? uiAmber(1) : uiWhite(0.92), 2, 0.4);
    if (on) uiText(@"‹", rx - vw - 10 * u, y + 3 * u, UI_HEAVY, 21 * u, uiWhite(1), 2);
    if (ch) uiFill(NSMakeRect(lx + 44 * u, y + 15 * u, 5 * u, 5 * u), on ? uiWhite(1) : uiAmber(1));   // previewing: not what is fitted
  }
  CGFloat ry = lt + 14 * u + n * rowH + 6 * u;
  uiRule(lx + 22 * u, ry, lw - 44 * u, uiWhite(0.2));
  NSString *rowName = n ? [[[ns(p.rows[size_t(p.row)]) componentsSeparatedByString:@"\t"] firstObject] uppercaseString] : @"";
  CGFloat ow = uiText(rowName, lx + 22 * u, ry + 12 * u, UI_LABEL, 11 * u, uiWhite(0.6), 0, 2.2);
  uiText(@"選択肢", lx + 34 * u + ow, ry + 13 * u, UI_JP, 10 * u, uiWhite(0.42), 0, 1.5);
  bool same = p.opt == p.optFit;
  if (same) uiTag(@"FITTED   装着中", lx + lw - 22 * u, ry + 10 * u, u, uiGreen(1), uiInk(1), 2); else uiTag(@"PREVIEW   プレビュー", lx + lw - 22 * u, ry + 10 * u, u, uiAmber(1), uiInk(1), 2);
  for (const Chip &c : chips) {
    bool cur = c.i == p.opt, fit = c.i == p.optFit;
    if (sw) {
      uiFill(c.r, uiHex(p.swatch[size_t(c.i)], 1));
      if (cur) { NSBezierPath *o = [NSBezierPath bezierPathWithRect:NSInsetRect(c.r, -3 * u, -3 * u)]; o.lineWidth = 2 * u; [uiWhite(1) setStroke]; [o stroke]; }
      if (fit) uiFill(NSMakeRect(c.r.origin.x, NSMaxY(c.r) + 5 * u, c.r.size.width, 3 * u), uiGreen(1));
    } else {
      uiFill(c.r, cur ? uiWhite(0.95) : uiHex(UI_HEX_STEEL, 0.9));
      if (fit) uiFill(NSMakeRect(c.r.origin.x, NSMaxY(c.r) - 3 * u, c.r.size.width, 3 * u), uiGreen(1));
      uiText(ns(p.opts[size_t(c.i)]), NSMidX(c.r), c.r.origin.y + 4 * u, UI_LABEL, 12.5 * u, cur ? uiInk(1) : uiWhite(0.78), 1, 0.5);
    }
  }
  if (sw && p.opt < int(p.opts.size())) {
    uiText(ns(p.opts[size_t(p.opt)]), lx + 22 * u, cyy + chipH + 12 * u, UI_LABEL, 13.5 * u, uiWhite(0.95), 0, 0.6);
    if (!same && p.optFit < int(p.opts.size())) uiText([@"fitted: " stringByAppendingString:ns(p.opts[size_t(p.optFit)])], lx + lw - 22 * u, cyy + chipH + 13 * u, UI_BODY, 12 * u, uiGreen(0.95), 2, 0.3);
  }
  uiWrap(ns(p.hint), NSMakeRect(lx + 22 * u, hintY, lw - 44 * u, 40 * u), UI_BODY, 13.5 * u, uiWhite(0.72), 1);
  // ---- right: is the car as shown, and what the changes do to it ----
  NSRect s = NSMakeRect(W - 72 * u - 340 * u, lt, 340 * u, 352 * u);
  uiPanel(s, 0.88, false);
  CGFloat x = s.origin.x + 22 * u, wd = s.size.width - 44 * u;
  if (p.changes == 0) {
    uiFill(NSMakeRect(s.origin.x, s.origin.y, s.size.width, 4 * u), uiGreen(1));
    CGFloat fw = uiText(@"FITTED", x, s.origin.y + 16 * u, UI_TITLE, 24 * u, uiGreen(1), 0, 0.6);
    uiText(@"装着中", x + fw + 12 * u, s.origin.y + 27 * u, UI_JP_BOLD, 11.5 * u, uiGreen(0.85), 0, 2.5);
    uiText(@"The car is as shown. Nothing to save.", x, s.origin.y + 52 * u, UI_BODY, 13 * u, uiWhite(0.62), 0, 0.2);
  } else {
    uiHazard(NSMakeRect(s.origin.x, s.origin.y, s.size.width, 6 * u));
    CGFloat fw = uiText(@"PREVIEWING", x, s.origin.y + 16 * u, UI_TITLE, 24 * u, uiAmber(1), 0, 0.6);
    uiText(@"プレビュー中", x + fw + 12 * u, s.origin.y + 27 * u, UI_JP_BOLD, 11.5 * u, uiAmber(0.85), 0, 2.5);
    uiText([NSString stringWithFormat:@"%d part%s not fitted yet.  RETURN fits and saves.", p.changes, p.changes == 1 ? "" : "s"], x, s.origin.y + 52 * u, UI_BODY, 13 * u, uiWhite(0.8), 0, 0.2);
  }
  uiRule(x, s.origin.y + 80 * u, wd, uiWhite(0.18));
  CGFloat y = drawStats(w, x, s.origin.y + 98 * u, wd, u, p.changes > 0);
  uiRule(x, y - 4 * u, wd, uiWhite(0.18));
  uiText(@"White: as fitted.  Green / amber: what the preview gains / costs.", x, y + 6 * u, UI_BODY, 11 * u, uiWhite(0.5), 0, 0.2);
  toast(p, W, H - 118 * u, u);
  uiKeys(@[@"↑ ↓", @"PART  パーツ", @"← →", @"CHANGE  変更", @"TAB", @"PAGE  ページ", @"RETURN", @"FIT & SAVE  装着", @"ESC", @"BACK  戻る"], 72 * u, H - 54 * u, u);
  if (p.confirm) drawConfirm(p, W, H, u);
}

@implementation HudView (Garage)
// redraw only when what the screen says has changed
- (BOOL)garageTick {
  static NSUInteger last = 0; static BOOL was = NO;
  BOOL on = gGarageWorld && (gGarageWorld->garage() == 1 || gGarageWorld->garage() == 2);
  if (!on) { if (was) { was = NO; last = 0; [self setNeedsDisplay:YES]; } return NO; }
  GaragePanel p = gGarageWorld->garagePanel();
  std::string all = p.title + p.sub + p.hint + p.msg; for (auto &r : p.rows) all += r; for (auto &r : p.fitted) all += r; for (auto &r : p.state) all += r;
  for (int v : {p.row, p.tab, p.mode, p.car, p.changes, p.confirm, p.confirmSel, p.opt, p.optFit, menuCar()}) all += char('a' + v);
  NSUInteger h = ns(all).hash;
  if (!was || h != last) { was = YES; last = h; [self setNeedsDisplay:YES]; }
  return YES;
}
- (void)drawGarage {
  if (!gGarageWorld) return;
  GaragePanel p = gGarageWorld->garagePanel();
  CGFloat W = self.bounds.size.width, H = self.bounds.size.height, u = fmin(W / 1440.0, H / 900.0);
  if (p.mode == 2) drawSelect(p, gGarageWorld, W, H, u); else if (p.mode == 1) drawTune(p, gGarageWorld, W, H, u);
}
@end

// keys while a garage screen is up. Returns the garage's event (see Garage::key), or -1 when the key means nothing here.
int garageKeyDown(World *w, unsigned short k, bool shift) {
  int code = k == 126 || k == 13 ? 0 : k == 125 || k == 1 ? 1 : k == 123 || k == 0 ? 2 : k == 124 || k == 2 ? 3 : k == 48 ? (shift ? 5 : 4) : k == 36 || k == 76 ? 6 : k == 53 ? 7 : -1;
  return code < 0 ? -1 : w->garageKey(code);
}

// tests: the screen drawn over an offline frame (BGRA pixels, top row first), as it would sit over the game's window
void garageComposite(World *w, uint8_t *px, int W, int H) {
  if (!garagePanelOn(w)) return;
  [NSApplication sharedApplication];
  CGFloat sc = fmax(1.0, W / 1440.0);
  HudView *hv = [[HudView alloc] initWithFrame:NSMakeRect(0, 0, W / sc, H / sc)];
  NSBitmapImageRep *rep = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:NULL pixelsWide:W pixelsHigh:H bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:W * 4 bitsPerPixel:32];
  rep.size = NSMakeSize(W / sc, H / sc);
  [NSGraphicsContext saveGraphicsState];
  NSGraphicsContext *base = [NSGraphicsContext graphicsContextWithBitmapImageRep:rep];
  CGContextTranslateCTM(base.CGContext, 0, H / sc); CGContextScaleCTM(base.CGContext, 1, -1);   // the view is flipped (y down)
  NSGraphicsContext *ctx = [NSGraphicsContext graphicsContextWithCGContext:base.CGContext flipped:YES];
  [NSGraphicsContext setCurrentContext:ctx];
  [hv drawGarage];
  [ctx flushGraphics];
  [NSGraphicsContext restoreGraphicsState];
  const uint8_t *s = rep.bitmapData; NSInteger rb = rep.bytesPerRow;
  for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
    const uint8_t *q = s + y * rb + x * 4; uint8_t *d = px + (size_t(y) * W + x) * 4;   // premultiplied RGBA over BGRA
    int a = q[3];
    d[0] = uint8_t(q[2] + d[0] * (255 - a) / 255); d[1] = uint8_t(q[1] + d[1] * (255 - a) / 255); d[2] = uint8_t(q[0] + d[2] * (255 - a) / 255);
  }
}
