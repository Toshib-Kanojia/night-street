// The menu system: see menu.h. Every screen here is a still picture laid over the moving 3D scene (the showroom, or the
// frozen street when paused): it is drawn once when it opens and again only when a key changes something.
#import "menu.h"
#import "ui.h"
#import "uistyle.h"
#include "audio.h"
#include "audioradio.h"
#include "carstats.h"
#include "modes.h"
#include "physics.h"
#import <ImageIO/ImageIO.h>
#import <QuartzCore/QuartzCore.h>
#include <algorithm>
#include <string>
#include <vector>

@interface HudView (MenuTestRects)   // (ui.mm's own regions, for timing them)
- (NSRect)miniRect;
- (NSRect)tachRect;
- (NSRect)textRect;
@end

namespace {
enum Screen { SC_NONE, SC_MAIN, SC_EVENTS, SC_SETTINGS, SC_KEYS, SC_PHOTOS, SC_PAUSE };
World *gW = nullptr; const Scene *gS = nullptr;
bool *gPlay = nullptr, *gMenu = nullptr, *gPaused = nullptr, *gManual = nullptr, *gKeyState = nullptr; int *gCar = nullptr; bool gLive = false, gSave = false;   // gLive: there is a window; gSave: choices are written to the preferences (the window, or tests with NS_MENUPREFS=1)
Screen gScr = SC_NONE, gBack = SC_MAIN;   // gBack: where Esc goes from a sub-screen (the main menu or the pause menu)
int gMainRow = 0, gPauseRow = 0, gSetRow = 0, gEvCat = 0, gEvRow = 0; bool gEvList = false;
unsigned gStamp = 1;
std::vector<ModeEvent> gEvents;
NSMutableArray<NSImage *> *gThumbs = nil; NSMutableArray<NSString *> *gThumbNames = nil; NSInteger gPhotoCount = 0;

NSString *ns(const std::string &s) { return [NSString stringWithUTF8String:s.c_str()] ?: @""; }
NSString *ns(const char *s) { return s ? ([NSString stringWithUTF8String:s] ?: @"") : @""; }
NSUserDefaults *prefs() { return [NSUserDefaults standardUserDefaults]; }

struct Item { NSString *en, *jp, *what; };
const int NMAIN = 6;
Item mainItems(int i) {
  static Item it[NMAIN] = {
      {@"DRIVE", @"走る", @"Free roam through Namihama. Everything in the city is open."},
      {@"EVENTS", @"イベント", @"Drift zones, touge, the midnight loop, deliveries, races and photo hunts. Start any of them from its start line."},
      {@"GARAGE", @"ガレージ", @"Choose your car, fit parts, set it up and paint it."},
      {@"PHOTO", @"フォト", @"Your photographs, and how photo mode works."},
      {@"SETTINGS", @"設定", @"Season, weather, the time the night begins, gearbox, radio and the key guide."},
      {@"QUIT", @"終了", @"Close Night Street."}};
  return it[i];
}
const int NPAUSE = 6;
Item pauseItems(int i) {
  static Item it[NPAUSE] = {{@"RESUME", @"再開", @""}, {@"EVENTS", @"イベント", @""}, {@"SETTINGS", @"設定", @""}, {@"KEY GUIDE", @"操作方法", @""}, {@"MAIN MENU", @"メニューへ戻る", @""}, {@"QUIT", @"終了", @""}};
  return it[i];
}
// the event list's categories, in the order they are shown (ModeEvent::kind)
struct Cat { int kind; NSString *en, *jp, *what; };
const int NCAT = 7;
const Cat CATS[NCAT] = {
    {MK_DRIFT, @"DRIFT ZONES", @"ドリフト", @"Score by sliding: angle, speed and how close you run to the wall. Leave the zone and the chain is banked."},
    {MK_TOUGE, @"TOUGE BATTLE", @"峠バトル", @"One rival on the mountain pass. Lead a run, then chase one. Pull a gap or stay on the bumper."},
    {MK_LOOP, @"MIDNIGHT LOOP", @"環状線", @"One timed lap of the expressway ring through the traffic. Near misses and speed traps take time off."},
    {MK_DELIVERY, @"DELIVERIES", @"配達", @"Take the order across town without spilling it. Smooth is fast."},
    {MK_MEET, @"CAR MEET", @"ミーティング", @"The parking area fills between midnight and four. Flash your lights at a parked car to challenge it."},
    {MK_RACE, @"RACES", @"レース", @"Circuits and point-to-point sprints against the city's racers."},
    {MK_HUNT, @"PHOTO HUNTS", @"撮影スポット", @"Twelve photographs to take around the city in photo mode. Starting one puts you at the spot."}};
std::vector<int> catRows(int cat) { std::vector<int> r; for (size_t i = 0; i < gEvents.size(); i++) if (gEvents[i].kind == CATS[cat].kind) r.push_back(int(i)); return r; }

const int NSET = 6;
NSString *const SEASON_EN[4] = {@"SPRING", @"SUMMER", @"AUTUMN", @"WINTER"}, *const SEASON_JP[4] = {@"春", @"夏", @"秋", @"冬"};
NSString *const WX_EN[5] = {@"AUTOMATIC", @"CLEAR", @"RAIN", @"STORM", @"FOG"}, *const WX_JP[5] = {@"自動", @"晴れ", @"雨", @"嵐", @"霧"};

void bump() { gStamp++; }
void tick(int kind = 0) { audioUi(kind); }
void closeShowroom() { if (gW && gW->garage() == 3) gW->garageKey(7); }
void forgetKeys() { if (gKeyState) memset(gKeyState, 0, 128 * sizeof(bool)); }

// ---- photographs already taken (build/../photos): the newest few, as thumbnails ----
NSString *photoDir() { return [[[[NSBundle mainBundle] executablePath] stringByDeletingLastPathComponent] stringByAppendingPathComponent:@"../photos"].stringByStandardizingPath; }
void loadPhotos() {
  gThumbs = [NSMutableArray array]; gThumbNames = [NSMutableArray array]; gPhotoCount = 0;
  NSString *dir = photoDir();
  NSMutableArray<NSString *> *files = [NSMutableArray array];
  for (NSString *f in [[NSFileManager defaultManager] contentsOfDirectoryAtPath:dir error:nil] ?: @[]) if ([f.pathExtension.lowercaseString isEqualToString:@"png"]) [files addObject:f];
  [files sortUsingComparator:^NSComparisonResult(NSString *a, NSString *b) { return [b compare:a]; }];   // (the names carry the date: newest first)
  gPhotoCount = NSInteger(files.count);
  NSArray<NSString *> *want = [files subarrayWithRange:NSMakeRange(0, MIN(files.count, NSUInteger(6)))];
  unsigned stampAtStart = gStamp;
  dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
    for (NSString *f in want) {
      CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)[NSURL fileURLWithPath:[dir stringByAppendingPathComponent:f]], NULL);
      if (!src) continue;
      CGImageRef im = CGImageSourceCreateThumbnailAtIndex(src, 0, (__bridge CFDictionaryRef) @{(id)kCGImageSourceCreateThumbnailFromImageAlways: @YES, (id)kCGImageSourceThumbnailMaxPixelSize: @640});
      CFRelease(src);
      if (!im) continue;
      NSImage *img = [[NSImage alloc] initWithCGImage:im size:NSMakeSize(CGImageGetWidth(im), CGImageGetHeight(im))];
      CGImageRelease(im);
      dispatch_async(dispatch_get_main_queue(), ^{ (void)stampAtStart; [gThumbs addObject:img]; [gThumbNames addObject:f]; bump(); });
    }
  });
}

// ---- actions ----
void openMain() {
  if (!gW) return;
  if (gW->modes()) while (gW->modes()->escape()) {}   // an activity in progress is abandoned
  if (!*gPlay) { gW->enablePlay(*gCar); *gPlay = true; }   // the world is made ready here, so DRIVE and the event list are instant
  gW->garageOpen(3, *gCar);
  *gMenu = true; *gPaused = false; gScr = SC_MAIN; gBack = SC_MAIN; bump();
}
void drive() { closeShowroom(); *gMenu = false; *gPaused = false; gScr = SC_NONE; forgetKeys(); bump(); }
void openEvents(Screen back) {
  gEvents = gW && gW->modes() ? gW->modes()->events() : std::vector<ModeEvent>();
  gBack = back; gScr = SC_EVENTS; gEvList = false; gEvRow = 0; bump();
}
void startEvent(const ModeEvent &e) {
  if (!gW || !gW->modes()) return;
  if (e.kind == MK_MEET) { float h = gW->weather().env.hour; if (h > 3.5f) gW->weather().skipHours(24.25f - h); }   // the meet gathers from midnight: the clock goes on to a quarter past
  drive();
  gW->modes()->begin(e.kind, e.idx);
}
void setChange(int row, int dir) {
  if (!gW) return;
  Weather &wx = gW->weather();
  switch (row) {
    case 0: for (int i = 0; i < (dir > 0 ? 1 : 3); i++) wx.nextSeason(); break;
    case 1: for (int i = 0; i < (dir > 0 ? 1 : 4); i++) wx.nextWeather(); if (gSave) [prefs() setInteger:wx.manual forKey:@"weatherMode"]; break;
    case 2: { float h = floorf(wx.env.hour + 0.5f); wx.skipHours(h - wx.env.hour + (dir > 0 ? 1.f : -1.f)); if (gSave) [prefs() setInteger:int(wx.env.hour + 0.5f) % 24 forKey:@"startHour"]; break; }
    case 3: *gManual = !*gManual; if (gSave) [prefs() setBool:*gManual forKey:@"manualGearbox"]; break;
    case 4: audioRadioStep(dir); break;
    default: break;
  }
}
}  // namespace

void menuBind(World *world, const Scene *scene, bool *play, bool *menu, bool *paused, bool *manual, int *car, bool *keys, bool live) {
  gW = world; gS = scene; gPlay = play; gMenu = menu; gPaused = paused; gManual = manual; gCar = car; gKeyState = keys; gLive = live; gSave = live || getenv("NS_MENUPREFS") != nullptr;
  if (gW) *gCar = std::max(0, std::min(gW->carCount() - 1, *gCar));
}
int menuCar() { return gCar ? *gCar : 0; }
int menuSavedCar(int fallback) { id v = [prefs() objectForKey:@"playerCar"]; return v ? int([v integerValue]) : fallback; }
void menuApplySaved() {
  if (!gW || !gSave) return;
  *gManual = [prefs() boolForKey:@"manualGearbox"];
  Weather &wx = gW->weather();
  if (id h = [prefs() objectForKey:@"startHour"]) wx.skipHours(float([h integerValue]) - wx.env.hour);
  NSInteger m = [prefs() integerForKey:@"weatherMode"];
  for (NSInteger i = 0; i < m && i < 5; i++) wx.nextWeather();
}
void menuStart() { openMain(); }
void menuPause() { if (!gW) return; *gPaused = true; gScr = SC_PAUSE; gBack = SC_PAUSE; gPauseRow = 0; bump(); }
bool menuOn() { return gW && gScr != SC_NONE && (gScr != SC_MAIN || gW->garage() == 3 || gW->garage() == 0); }
bool menuKeys() { return gW && (gScr != SC_NONE || gW->garage() == 1 || gW->garage() == 2 || (gPaused && *gPaused)); }

void menuKeyDown(unsigned short k, bool shift) {
  if (!gW) return;
  const bool up = k == 126 || k == 13, down = k == 125 || k == 1, left = k == 123 || k == 0, right = k == 124 || k == 2, ok = k == 36 || k == 76, esc = k == 53;
  // ---- the garage: its own keys (garageui.mm); leaving it comes back to the main menu ----
  if (gW->garage() == 1 || gW->garage() == 2) {
    int ge = garageKeyDown(gW, k, shift);
    if (ge >= 0) tick(ge >= 2 ? 1 : 0);
    if (ge == 2) { *gCar = gW->garageCar(); if (gSave) [prefs() setInteger:*gCar forKey:@"playerCar"]; }   // the chosen car is the one DRIVE uses, and is remembered
    if (ge == 1 || gW->garage() == 0) openMain();
    bump();
    return;
  }
  if (*gPaused && gScr == SC_NONE) menuPause();
  switch (gScr) {
    case SC_MAIN:
      if (up) { gMainRow = (gMainRow + NMAIN - 1) % NMAIN; tick(); }
      else if (down) { gMainRow = (gMainRow + 1) % NMAIN; tick(); }
      else if (ok || (k == 49 && gMainRow == 0)) {
        tick(gMainRow == 0 ? 1 : 0);
        switch (gMainRow) {
          case 0: drive(); break;
          case 1: openEvents(SC_MAIN); break;
          case 2: gW->garageOpen(2, *gCar); break;
          case 3: gScr = SC_PHOTOS; gBack = SC_MAIN; loadPhotos(); break;
          case 4: gScr = SC_SETTINGS; gBack = SC_MAIN; gSetRow = 0; break;
          case 5: if (gLive) [NSApp terminate:nil]; break;
        }
      }
      break;
    case SC_PAUSE:
      if (up) { gPauseRow = (gPauseRow + NPAUSE - 1) % NPAUSE; tick(); }
      else if (down) { gPauseRow = (gPauseRow + 1) % NPAUSE; tick(); }
      else if (esc) { tick(); drive(); }
      else if (ok) {
        tick();
        switch (gPauseRow) {
          case 0: drive(); break;
          case 1: openEvents(SC_PAUSE); break;
          case 2: gScr = SC_SETTINGS; gBack = SC_PAUSE; gSetRow = 0; break;
          case 3: gScr = SC_KEYS; gBack = SC_PAUSE; break;
          case 4: openMain(); break;
          case 5: if (gLive) [NSApp terminate:nil]; break;
        }
      }
      break;
    case SC_EVENTS: {
      std::vector<int> rows = catRows(gEvCat); int n = int(rows.size());
      if (!gEvList) {
        if (up) { gEvCat = (gEvCat + NCAT - 1) % NCAT; gEvRow = 0; tick(); }
        else if (down) { gEvCat = (gEvCat + 1) % NCAT; gEvRow = 0; tick(); }
        else if ((right || ok) && n > 0) { gEvList = true; gEvRow = std::min(gEvRow, n - 1); tick(); }
        else if (esc || left) { gScr = gBack; tick(); }
      } else {
        if (up) { gEvRow = (gEvRow + n - 1) % std::max(1, n); tick(); }
        else if (down) { gEvRow = (gEvRow + 1) % std::max(1, n); tick(); }
        else if (esc || left) { gEvList = false; tick(); }
        else if (ok && gEvRow < n) { tick(1); startEvent(gEvents[size_t(rows[size_t(gEvRow)])]); }
      }
      break; }
    case SC_SETTINGS:
      if (up) { gSetRow = (gSetRow + NSET - 1) % NSET; tick(); }
      else if (down) { gSetRow = (gSetRow + 1) % NSET; tick(); }
      else if (left || right) { if (gSetRow < 5) { setChange(gSetRow, right ? 1 : -1); tick(); } else if (right) { gScr = SC_KEYS; tick(); } }
      else if (ok) { if (gSetRow == 5) gScr = SC_KEYS; else setChange(gSetRow, 1); tick(); }
      else if (esc) { gScr = gBack; tick(); }
      break;
    case SC_KEYS:
      if (esc || ok || left) { gScr = gBack == SC_PAUSE ? SC_PAUSE : SC_SETTINGS; tick(); }
      break;
    case SC_PHOTOS:
      if (esc || left) { gScr = gBack; tick(); }
      else if (ok && gLive) { [[NSFileManager defaultManager] createDirectoryAtPath:photoDir() withIntermediateDirectories:YES attributes:nil error:nil]; [[NSWorkspace sharedWorkspace] openURL:[NSURL fileURLWithPath:photoDir()]]; tick(); }
      break;
    default: break;
  }
  bump();
}

BOOL menuTick(NSView *view) {
  static unsigned last = 0; static BOOL was = NO;
  if (gW && gPaused && *gPaused && gScr == SC_NONE && gW->garage() == 0) menuPause();   // (paused from outside: the window lost focus)
  BOOL on = menuOn();
  if (on != was || (on && last != gStamp)) { was = on; last = gStamp; [view setNeedsDisplay:YES]; }
  return on;
}

// =====================================================================================================================
// drawing
namespace {
struct Geo { CGFloat W, H, u; };
Geo geo(NSView *v) { Geo g; g.W = v.bounds.size.width; g.H = v.bounds.size.height; g.u = fmin(g.W / 1440.0, g.H / 900.0); return g; }
NSString *clockLine() {
  if (!gW) return @"";
  const Env &e = gW->weather().env;
  return [[NSString stringWithFormat:@"%02d:%02d   ·   %s   ·   %@", int(e.hour), int(fmodf(e.hour, 1) * 6) * 10, gW->weather().weatherName(), SEASON_EN[e.season & 3]] uppercaseString];
}
// one big row of a menu column: index, title, Japanese name; a red slab behind the chosen one
void bigRow(int i, Item it, bool sel, CGFloat x, CGFloat y, CGFloat w, CGFloat h, CGFloat size, CGFloat u) {
  if (sel) uiSlab(NSMakeRect(x - 18 * u, y, w, h), uiRed(1), 0.2);
  uiText([NSString stringWithFormat:@"%02d", i + 1], x + 8 * u, y + h * 0.5 - 9 * u, UI_TITLE, 14 * u, uiWhite(sel ? 0.95 : 0.42), 0, 1, !sel);
  CGFloat tw = uiText(it.en, x + 46 * u, y + (h - size * 1.36) / 2, UI_TITLE, size, uiWhite(sel ? 1 : 0.84), 0, 0.5, !sel);
  uiText(it.jp, x + 62 * u + tw, y + h * 0.5 - 6 * u, UI_JP_BOLD, 13.5 * u, uiWhite(sel ? 0.95 : 0.5), 0, 2.5, !sel);
}
void carCard(NSRect r, CGFloat u) {
  if (!gW) return;
  uiPanel(r, 0.82);
  CGFloat x = r.origin.x + 22 * u, y = r.origin.y + 16 * u;
  uiText(@"YOUR CAR", x, y, UI_LABEL, 11.5 * u, uiWhite(0.6), 0, 2.4);
  uiText(@"選択中の車両", NSMaxX(r) - 22 * u, y + 1 * u, UI_JP, 10.5 * u, uiWhite(0.5), 2, 2);
  uiText(ns(carInfo(*gCar).name), x, y + 18 * u, UI_TITLE, 29 * u, uiWhite(1), 0, 0.4);
  uiRule(x, y + 62 * u, r.size.width - 44 * u, uiWhite(0.16));
  PhysCarSetup a, b; CarStats s;
  if (gW->garage() != 0 && gW->garageCar() == *gCar) { gW->garageSetups(a, b); s = carStats(a); }
  NSString *v[4] = {[NSString stringWithFormat:@"%.0f", s.ps], uiThousands(s.kg), [NSString stringWithFormat:@"%.1f", s.t100], [NSString stringWithFormat:@"%.0f", s.top]};
  NSString *l[4] = {@"PS", @"KG", @"0-100 S", @"KM/H"}, *j[4] = {@"出力", @"車重", @"加速", @"最高速"};
  CGFloat cw = (r.size.width - 44 * u) / 4;
  for (int i = 0; i < 4; i++) {
    CGFloat cx = x + cw * i;
    if (s.kg > 0) uiText(v[i], cx, y + 72 * u, UI_TITLE, 25 * u, uiWhite(1), 0, 0.3);
    uiText(l[i], cx, y + 106 * u, UI_LABEL, 10.5 * u, uiWhite(0.62), 0, 1.6);
    uiText(j[i], cx, y + 121 * u, UI_JP, 9.5 * u, uiWhite(0.42), 0, 1.5);
  }
}

void drawMain(Geo g) {
  CGFloat W = g.W, H = g.H, u = g.u;
  uiScrim(NSMakeRect(0, 0, fmin(W, 820 * u), H), 1, 0.92);
  // the masthead
  CGFloat x = 78 * u;
  uiFill(NSMakeRect(x - 22 * u, 62 * u, 6 * u, 104 * u), uiRed(1));
  uiText(@"NIGHT STREET", x, 44 * u, UI_TITLE, 78 * u, uiWhite(1), 0, 0.5);
  CGFloat jw = uiText(@"ナイトストリート", x + 3 * u, 143 * u, UI_JP_BOLD, 14.5 * u, uiWhite(0.9), 0, 5);
  uiText(@"NAMIHAMA CITY   波浜市   AFTER MIDNIGHT", x + jw + 30 * u, 143.5 * u, UI_LABEL, 12.5 * u, uiWhite(0.5), 0, 2.6);
  uiRule(x - 22 * u, 178 * u, 520 * u, uiWhite(0.28));
  // the rows
  CGFloat y0 = 214 * u, pitch = 82 * u;
  for (int i = 0; i < NMAIN; i++) bigRow(i, mainItems(i), i == gMainRow, x, y0 + i * pitch, 480 * u, 66 * u, 44 * u, u);
  uiRule(x - 22 * u, y0 + NMAIN * pitch + 2 * u, 520 * u, uiWhite(0.28));
  uiWrap(mainItems(gMainRow).what, NSMakeRect(x, y0 + NMAIN * pitch + 16 * u, 470 * u, 48 * u), UI_BODY, 15.5 * u, uiWhite(0.78), 2);
  // the night it is, top right; the chosen car, bottom right
  CGFloat cw = uiTextWidth(clockLine(), UI_LABEL, 13 * u, 2.4);
  uiFill(NSMakeRect(W - 62 * u - cw, 44 * u, cw + 28 * u, 30 * u), uiInk(0.55));
  uiText(clockLine(), W - 48 * u, 50 * u, UI_LABEL, 13 * u, uiWhite(0.9), 2, 2.4);
  carCard(NSMakeRect(W - 48 * u - 400 * u, H - 86 * u - 162 * u, 400 * u, 162 * u), u);
  uiHazard(NSMakeRect(W - 48 * u - 400 * u, H - 86 * u + 4 * u, 56 * u, 5 * u), 0.9);
  uiKeys(@[@"↑ ↓", @"SELECT  選択", @"RETURN", @"OK  決定"], x, H - 54 * u, u);
}

void drawPause(Geo g) {
  CGFloat W = g.W, H = g.H, u = g.u;
  uiFill(NSMakeRect(0, 0, W, H), uiInk(0.5));
  uiScrim(NSMakeRect(0, 0, fmin(W, 860 * u), H), 1, 0.9);
  CGFloat x = 78 * u;
  uiFill(NSMakeRect(x - 22 * u, 104 * u, 6 * u, 84 * u), uiRed(1));
  CGFloat tw = uiText(@"PAUSED", x, 86 * u, UI_TITLE, 70 * u, uiWhite(1), 0, 1);
  uiText(@"一時停止", x + tw + 22 * u, 132 * u, UI_JP_BOLD, 17 * u, uiWhite(0.8), 0, 5);
  uiRule(x - 22 * u, 204 * u, 520 * u, uiWhite(0.28));
  CGFloat y0 = 232 * u, pitch = 70 * u;
  for (int i = 0; i < NPAUSE; i++) bigRow(i, pauseItems(i), i == gPauseRow, x, y0 + i * pitch, 480 * u, 58 * u, 36 * u, u);
  uiRule(x - 22 * u, y0 + NPAUSE * pitch + 4 * u, 520 * u, uiWhite(0.28));
  // what is paused: the car, the night, the activity under way
  NSRect r = NSMakeRect(W - 48 * u - 400 * u, 86 * u, 400 * u, 118 * u);
  uiPanel(r, 0.8);
  uiText(@"NOW DRIVING", r.origin.x + 22 * u, r.origin.y + 16 * u, UI_LABEL, 11.5 * u, uiWhite(0.6), 0, 2.4);
  uiText(@"走行中", NSMaxX(r) - 22 * u, r.origin.y + 17 * u, UI_JP, 10.5 * u, uiWhite(0.5), 2, 2);
  uiText(ns(carInfo(*gCar).name), r.origin.x + 22 * u, r.origin.y + 34 * u, UI_TITLE, 29 * u, uiWhite(1), 0, 0.4);
  uiText(clockLine(), r.origin.x + 22 * u, r.origin.y + 84 * u, UI_LABEL, 12.5 * u, uiWhite(0.72), 0, 2.2);
  if (gW && gW->modes() && gW->modes()->hud().active) {
    const ModeHud &h = gW->modes()->hud();
    NSRect a = NSMakeRect(r.origin.x, NSMaxY(r) + 12 * u, r.size.width, 74 * u);
    uiPanel(a, 0.8, false);
    uiTag(@"IN PROGRESS", a.origin.x + 22 * u, a.origin.y + 14 * u, u, uiRed(1), uiWhite(1));
    uiText([ns(h.title) stringByAppendingFormat:@"   %@", ns(h.sub)], a.origin.x + 22 * u, a.origin.y + 38 * u, UI_LABEL, 16 * u, uiWhite(0.95), 0, 1.2);
    uiText(@"MAIN MENU abandons it", NSMaxX(a) - 22 * u, a.origin.y + 15 * u, UI_BODY, 11.5 * u, uiWhite(0.5), 2, 0.6);
  }
  uiKeys(@[@"↑ ↓", @"SELECT  選択", @"RETURN", @"OK  決定", @"ESC", @"RESUME  再開"], x, H - 54 * u, u);
}

// the common ground of a sub-screen: scrim, heading, key row
void subFrame(Geo g, int n, NSString *title, NSString *jp, NSArray<NSString *> *keys) {
  CGFloat W = g.W, H = g.H, u = g.u;
  uiFill(NSMakeRect(0, 0, W, H), uiInk(gBack == SC_PAUSE ? 0.74 : 0.66));
  uiHeading(n, title, jp, gBack == SC_PAUSE ? @"PAUSED" : @"MAIN MENU", 72 * u, 52 * u, W - 144 * u, u);
  uiKeys(keys, 72 * u, H - 54 * u, u);
}

void drawEvents(Geo g) {
  CGFloat W = g.W, H = g.H, u = g.u;
  subFrame(g, 2, @"EVENTS", @"イベント", gEvList ? @[@"↑ ↓", @"SELECT  選択", @"RETURN", @"START  スタート", @"ESC", @"BACK  戻る"] : @[@"↑ ↓", @"CATEGORY  種目", @"RETURN", @"OPEN  決定", @"ESC", @"BACK  戻る"]);
  CGFloat x = 72 * u, y0 = 140 * u, pitch = 62 * u, cw = 330 * u;
  for (int c = 0; c < NCAT; c++) {
    std::vector<int> rows = catRows(c); int done = 0; for (int r : rows) done += gEvents[size_t(r)].done ? 1 : 0;
    CGFloat y = y0 + c * pitch; bool sel = c == gEvCat;
    if (sel) uiSlab(NSMakeRect(x - 12 * u, y, cw, 52 * u), gEvList ? uiHex(UI_HEX_STEEL, 0.95) : uiRed(1), 0.2);
    uiText(CATS[c].en, x + 14 * u, y + 5 * u, UI_TITLE, 23 * u, uiWhite(sel ? 1 : 0.8), 0, 0.5);
    uiText(CATS[c].jp, x + 15 * u, y + 33 * u, UI_JP_BOLD, 10.5 * u, uiWhite(sel ? 0.9 : 0.45), 0, 2);
    uiText([NSString stringWithFormat:@"%d / %zu", done, rows.size()], x + cw - 44 * u, y + 16 * u, UI_LABEL, 14 * u, uiWhite(sel ? 0.95 : 0.5), 2, 1);
  }
  // the chosen category's list
  NSRect p = NSMakeRect(x + cw + 26 * u, y0, W - 72 * u - (x + cw + 26 * u), H - y0 - 96 * u);
  uiPanel(p, 0.88);
  std::vector<int> rows = catRows(gEvCat);
  CGFloat px = p.origin.x + 26 * u, pw = p.size.width - 52 * u;
  uiText(CATS[gEvCat].en, px, p.origin.y + 18 * u, UI_TITLE, 28 * u, uiWhite(1), 0, 0.5);
  uiText(CATS[gEvCat].jp, px + uiTextWidth(CATS[gEvCat].en, UI_TITLE, 28 * u, 0.5) + 14 * u, p.origin.y + 31 * u, UI_JP_BOLD, 12 * u, uiWhite(0.6), 0, 2.5);
  if (CATS[gEvCat].kind == MK_RACE || CATS[gEvCat].kind == MK_TOUGE) uiChecker(NSMakeRect(NSMaxX(p) - 26 * u - 60 * u, p.origin.y + 22 * u, 60 * u, 20 * u), 10 * u, 0.85);
  uiWrap(CATS[gEvCat].what, NSMakeRect(px, p.origin.y + 58 * u, pw - 80 * u, 40 * u), UI_BODY, 14 * u, uiWhite(0.66), 1);
  CGFloat ly = p.origin.y + 108 * u, rowH = 40 * u;
  uiText(@"NAME", px + 44 * u, ly, UI_LABEL, 10.5 * u, uiWhite(0.45), 0, 2.2);
  uiText(@"BEST  ベスト", NSMaxX(p) - 26 * u, ly, UI_LABEL, 10.5 * u, uiWhite(0.45), 2, 2.2);
  uiRule(px, ly + 18 * u, pw, uiWhite(0.2));
  int n = int(rows.size()), vis = std::max(1, int((NSMaxY(p) - ly - 34 * u) / rowH)), first = std::max(0, std::min(n - vis, gEvRow - vis / 2));
  if (n == 0) uiText(gW && gW->modes() ? @"Nothing of this kind in the city tonight." : @"The list opens once the city is loaded.", px, ly + 34 * u, UI_BODY, 15 * u, uiWhite(0.6));
  for (int k = first; k < std::min(n, first + vis); k++) {
    const ModeEvent &e = gEvents[size_t(rows[size_t(k)])];
    CGFloat y = ly + 24 * u + (k - first) * rowH; bool sel = gEvList && k == gEvRow;
    if (sel) uiSlab(NSMakeRect(px - 12 * u, y, pw + 24 * u, rowH - 4 * u), uiRed(1), 0.2);
    else uiRule(px, y + rowH - 3 * u, pw, uiWhite(0.07));
    uiText([NSString stringWithFormat:@"%02d", k + 1], px + 6 * u, y + 9 * u, UI_TITLE, 13 * u, uiWhite(sel ? 0.95 : 0.42), 0, 1);
    CGFloat nw = uiText(ns(e.name), px + 44 * u, y + 5 * u, UI_LABEL, 19 * u, uiWhite(sel ? 1 : 0.92), 0, 0.6);
    if (e.done && !sel) uiFill(NSMakeRect(px + 30 * u, y + 13 * u, 6 * u, 6 * u), uiGreen(1));
    uiText(ns(e.note), fmax(px + 60 * u + nw, px + 280 * u), y + 10 * u, UI_BODY, 13 * u, uiWhite(sel ? 0.9 : 0.5), 0, 0.2);
    uiText(e.best.empty() ? @"—" : ns(e.best), NSMaxX(p) - 26 * u, y + 5 * u, e.best.empty() ? UI_BODY : UI_TITLE, 19 * u, e.best.empty() ? uiWhite(sel ? 0.8 : 0.3) : sel ? uiWhite(1) : e.done ? uiGreen(1) : uiWhite(0.9), 2, 0.4);
  }
  if (n > vis) uiText([NSString stringWithFormat:@"%d – %d  of  %d", first + 1, std::min(n, first + vis), n], NSMaxX(p) - 26 * u, NSMaxY(p) - 24 * u, UI_LABEL, 11 * u, uiWhite(0.5), 2, 1.5);
}

void setRowValue(int row, NSString *__strong *en, NSString *__strong *jp, NSString *__strong *hint) {
  const Env &e = gW->weather().env;
  switch (row) {
    case 0: *en = SEASON_EN[e.season & 3]; *jp = SEASON_JP[e.season & 3]; *hint = @"Blossom, summer haze, falling leaves or snow. Remembered between runs."; break;
    case 1: { int m = std::max(0, std::min(4, gW->weather().manual)); *en = WX_EN[m]; *jp = WX_JP[m]; *hint = @"Automatic lets fronts build and clear by themselves; the others hold one kind of night."; break; }
    case 2: *en = [NSString stringWithFormat:@"%02d:00", int(e.hour + 0.5f) % 24]; *jp = e.hour >= 4.5f && e.hour < 17.5f ? @"昼" : e.hour >= 17.5f && e.hour < 20 ? @"夕方" : e.hour >= 20 || e.hour < 0.5f ? @"夜" : @"深夜"; *hint = @"The hour the night begins at. The clock runs on from there (the car meet gathers from midnight to four)."; break;
    case 3: *en = *gManual ? @"MANUAL" : @"AUTOMATIC"; *jp = *gManual ? @"マニュアル" : @"オートマ"; *hint = @"Manual: E and Q change up and down, Shift is the clutch. G switches while driving."; break;
    case 4: { int n = radioStations(), s = radioStation(); *en = n <= 0 ? @"NO STATIONS" : s < 0 ? @"OFF" : [ns(radioName(s)) uppercaseString]; *jp = n > 0 && s >= 0 ? [ns(radioStyle(s)) uppercaseString] : @"オフ"; *hint = @"The car radio. The comma and full-stop keys change station while driving."; break; }
    default: *en = @"OPEN"; *jp = @""; *hint = @"Every key, on one page."; break;
  }
}
void drawSettings(Geo g) {
  CGFloat W = g.W, H = g.H, u = g.u;
  subFrame(g, 5, @"SETTINGS", @"設定", @[@"↑ ↓", @"SELECT  選択", @"← →", @"CHANGE  変更", @"ESC", @"BACK  戻る"]);
  static NSString *const EN[NSET] = {@"SEASON", @"WEATHER", @"START TIME", @"GEARBOX", @"RADIO", @"KEY GUIDE"}, *const JP[NSET] = {@"季節", @"天気", @"開始時刻", @"ミッション", @"ラジオ", @"操作方法"};
  CGFloat x = 72 * u, y0 = 140 * u, pitch = 64 * u, pw = fmin(W - 144 * u, 860 * u);
  NSRect p = NSMakeRect(x, y0, pw, NSET * pitch + 96 * u);
  uiPanel(p, 0.88);
  NSString *selHint = @"";
  for (int i = 0; i < NSET; i++) {
    CGFloat y = y0 + 18 * u + i * pitch; bool sel = i == gSetRow;
    NSString *en = @"", *jp = @"", *hint = @"";
    setRowValue(i, &en, &jp, &hint);
    if (sel) { uiSlab(NSMakeRect(x + 12 * u, y, pw - 24 * u, 54 * u), uiRed(1), 0.2); selHint = hint; }
    else uiRule(x + 26 * u, y + pitch - 6 * u, pw - 52 * u, uiWhite(0.07));
    uiText([NSString stringWithFormat:@"%02d", i + 1], x + 36 * u, y + 19 * u, UI_TITLE, 13 * u, uiWhite(sel ? 0.95 : 0.42), 0, 1);
    CGFloat tw = uiText(EN[i], x + 76 * u, y + 9 * u, UI_TITLE, 25 * u, uiWhite(sel ? 1 : 0.86), 0, 0.5);
    uiText(JP[i], x + 90 * u + tw, y + 22 * u, UI_JP_BOLD, 11.5 * u, uiWhite(sel ? 0.9 : 0.45), 0, 2.2);
    CGFloat rx = NSMaxX(p) - 44 * u;
    if (i == 5) { uiText(@"›", rx, y + 6 * u, UI_HEAVY, 26 * u, uiWhite(sel ? 1 : 0.5), 2); continue; }
    if (sel) { uiText(@"›", rx, y + 6 * u, UI_HEAVY, 26 * u, uiWhite(1), 2); rx -= 26 * u; }
    CGFloat jw = jp.length ? uiText(jp, rx, y + 22 * u, [jp canBeConvertedToEncoding:NSASCIIStringEncoding] ? UI_LABEL : UI_JP_BOLD, 11.5 * u, uiWhite(sel ? 0.9 : 0.5), 2, 2) + 14 * u : 0;
    CGFloat vw = uiText(en, rx - jw, y + 11 * u, UI_LABEL, 22 * u, uiWhite(sel ? 1 : 0.92), 2, 1.2);
    if (sel) uiText(@"‹", rx - jw - vw - 14 * u, y + 6 * u, UI_HEAVY, 26 * u, uiWhite(1), 2);
  }
  uiRule(x + 26 * u, NSMaxY(p) - 66 * u, pw - 52 * u, uiWhite(0.2));
  uiWrap(selHint, NSMakeRect(x + 26 * u, NSMaxY(p) - 54 * u, pw - 52 * u, 44 * u), UI_BODY, 14.5 * u, uiWhite(0.7), 2);
}

void drawKeysPage(Geo g) {
  CGFloat W = g.W, H = g.H, u = g.u;
  subFrame(g, 5, @"KEY GUIDE", @"操作方法", @[@"ESC", @"BACK  戻る"]);
  struct Group { NSString *en, *jp; std::vector<std::pair<NSString *, NSString *>> rows; };
  std::vector<Group> gs = {
      {@"DRIVING", @"運転", {{@"W  /  ↑", @"Accelerate"}, {@"S  /  ↓", @"Brake, then reverse"}, {@"A D  /  ← →", @"Steer"}, {@"SPACE", @"Handbrake"}, {@"W W  /  W + S", @"Drift: double-tap throttle, or dab brake, while steering"}, {@"R", @"Back to where the drive began"}, {@"G", @"Manual gearbox on / off"}, {@"E  /  Q  /  SHIFT", @"Manual: change up / down, clutch"}}},
      {@"VIEW", @"視点", {{@"C", @"Next camera"}, {@"M", @"City map"}, {@"TAB", @"Things to do, and your bests"}, {@"P", @"Photo mode"}, {@"L", @"Flash the headlights (challenges a car at the meet)"}, {@"ESC", @"Pause; during an activity, abandon it first"}}},
      {@"THE NIGHT", @"環境", {{@",  /  .", @"Radio: previous / next station"}, {@"T", @"Move the clock on an hour and a half"}, {@"O", @"Next kind of weather"}, {@"K", @"Next season"}}},
      {@"MENUS", @"メニュー", {{@"↑ ↓ ← →", @"Move (W A S D work too)"}, {@"RETURN", @"Choose"}, {@"TAB", @"Garage: next page"}, {@"ESC", @"Back"}}}};
  CGFloat x0 = 72 * u, y0 = 136 * u, colW = (W - 144 * u - 28 * u) / 2;
  for (size_t gi = 0; gi < gs.size(); gi++) {
    int col = int(gi % 2); CGFloat x = x0 + col * (colW + 28 * u), y = gi < 2 ? y0 : y0 + 356 * u, ph = gi < 2 ? 340 * u : (H - 96 * u) - (y0 + 356 * u);
    NSRect p = NSMakeRect(x, y, colW, ph);
    uiPanel(p, 0.88);
    CGFloat tw = uiText(gs[gi].en, x + 24 * u, y + 14 * u, UI_TITLE, 22 * u, uiWhite(1), 0, 0.5);
    uiText(gs[gi].jp, x + 36 * u + tw, y + 24 * u, UI_JP_BOLD, 11.5 * u, uiWhite(0.6), 0, 2.5);
    uiRule(x + 24 * u, y + 50 * u, colW - 48 * u, uiWhite(0.2));
    CGFloat ry = y + 62 * u;
    for (auto &r : gs[gi].rows) {
      CGFloat kw = fmax(30 * u, uiTextWidth(r.first, UI_LABEL, 12.5 * u, 1) + 16 * u);
      uiFill(NSMakeRect(x + 24 * u, ry, kw, 23 * u), uiWhite(0.92));
      uiText(r.first, x + 24 * u + kw / 2, ry + 3 * u, UI_LABEL, 12.5 * u, uiInk(1), 1, 1);
      uiText(r.second, x + 178 * u, ry + 1.5 * u, UI_BODY, 15.5 * u, uiWhite(0.88), 0, 0.3);
      ry += 33 * u;
    }
  }
}

void drawPhotos(Geo g) {
  CGFloat W = g.W, H = g.H, u = g.u;
  subFrame(g, 4, @"PHOTO", @"フォト", @[@"RETURN", @"OPEN THE FOLDER  フォルダを開く", @"ESC", @"BACK  戻る"]);
  CGFloat x = 72 * u, y0 = 140 * u;
  NSRect a = NSMakeRect(x, y0, 400 * u, H - y0 - 96 * u);
  uiPanel(a, 0.88);
  CGFloat tw = uiText(@"PHOTO MODE", x + 24 * u, y0 + 16 * u, UI_TITLE, 24 * u, uiWhite(1), 0, 0.5);
  uiText(@"フォトモード", x + 36 * u + tw, y0 + 27 * u, UI_JP_BOLD, 11.5 * u, uiWhite(0.6), 0, 2.5);
  uiRule(x + 24 * u, y0 + 54 * u, 352 * u, uiWhite(0.2));
  NSArray<NSArray<NSString *> *> *steps = @[@[@"P", @"While driving, P stops the world and frees the camera."], @[@"W A S D", @"Move. Q and E go down and up; arrows or drag to look; scroll to zoom."],
                                             @[@"TAB", @"Next setting: focal length, aperture, focus, shutter, exposure, filters."], @[@"−  =", @"Change the highlighted setting."],
                                             @[@"SPACE", @"Take the photograph: 3840 pixels wide, saved as a PNG."], @[@"P", @"Back to the drive."]];
  CGFloat sy = y0 + 70 * u;
  for (NSArray<NSString *> *s in steps) {
    CGFloat kw = fmax(30 * u, uiTextWidth(s[0], UI_LABEL, 12 * u, 1) + 16 * u);
    uiFill(NSMakeRect(x + 24 * u, sy, kw, 22 * u), uiWhite(0.92));
    uiText(s[0], x + 24 * u + kw / 2, sy + 3 * u, UI_LABEL, 12 * u, uiInk(1), 1, 1);
    uiWrap(s[1], NSMakeRect(x + 112 * u, sy, 268 * u, 56 * u), UI_BODY, 14.5 * u, uiWhite(0.82), 1);
    sy += 62 * u;
  }
  uiText(@"Photo hunts are under EVENTS.", x + 24 * u, NSMaxY(a) - 34 * u, UI_BODY, 13.5 * u, uiWhite(0.55), 0, 0.3);
  // the newest photographs
  NSRect b = NSMakeRect(NSMaxX(a) + 26 * u, y0, W - 72 * u - NSMaxX(a) - 26 * u, a.size.height);
  uiPanel(b, 0.88, false);
  CGFloat bx = b.origin.x + 24 * u;
  CGFloat gw2 = uiText(@"GALLERY", bx, y0 + 16 * u, UI_TITLE, 24 * u, uiWhite(1), 0, 0.5);
  uiText(@"ギャラリー", bx + gw2 + 12 * u, y0 + 27 * u, UI_JP_BOLD, 11.5 * u, uiWhite(0.6), 0, 2.5);
  uiText([NSString stringWithFormat:@"%ld  PHOTOGRAPHS", long(gPhotoCount)], NSMaxX(b) - 24 * u, y0 + 24 * u, UI_LABEL, 12 * u, uiWhite(0.6), 2, 2);
  uiRule(bx, y0 + 54 * u, b.size.width - 48 * u, uiWhite(0.2));
  if (gPhotoCount == 0) {
    uiText(@"No photographs yet.", bx, y0 + 80 * u, UI_LABEL, 20 * u, uiWhite(0.85), 0, 0.6);
    uiText(@"まだ写真がありません", bx, y0 + 110 * u, UI_JP, 12.5 * u, uiWhite(0.5), 0, 2);
    uiWrap(@"They are saved in the photos folder beside the game, at full size.", NSMakeRect(bx, y0 + 140 * u, b.size.width - 48 * u, 40 * u), UI_BODY, 14.5 * u, uiWhite(0.6));
    return;
  }
  CGFloat gap = 14 * u, tw3 = (b.size.width - 48 * u - 2 * gap) / 3, th = tw3 * 0.5625, ty0 = y0 + 70 * u;
  for (NSUInteger i = 0; i < 6 && i < NSUInteger(gPhotoCount); i++) {
    NSRect r = NSMakeRect(bx + (i % 3) * (tw3 + gap), ty0 + (i / 3) * (th + 44 * u), tw3, th);
    uiFill(r, uiHex(UI_HEX_STEEL, 0.8));
    if (i < gThumbs.count) {
      NSImage *im = gThumbs[i]; CGFloat ia = im.size.width / fmax(1, im.size.height), ra = r.size.width / r.size.height;
      NSRect src = ia > ra ? NSMakeRect((im.size.width - im.size.height * ra) / 2, 0, im.size.height * ra, im.size.height) : NSMakeRect(0, (im.size.height - im.size.width / ra) / 2, im.size.width, im.size.width / ra);
      [im drawInRect:r fromRect:src operation:NSCompositingOperationSourceOver fraction:1 respectFlipped:YES hints:nil];
      NSString *nm = [[gThumbNames[i] stringByDeletingPathExtension] stringByReplacingOccurrencesOfString:@"Night Street " withString:@""];
      uiText(nm, r.origin.x, NSMaxY(r) + 6 * u, UI_LABEL, 11.5 * u, uiWhite(0.6), 0, 1.2);
    }
    uiText([NSString stringWithFormat:@"%02lu", (unsigned long)i + 1], NSMaxX(r), NSMaxY(r) + 6 * u, UI_TITLE, 11.5 * u, uiWhite(0.4), 2, 1);
  }
}
}  // namespace

void menuDraw(NSView *view) {
  if (!gW) return;
  Geo g = geo(view);
  switch (gScr) {
    case SC_MAIN: drawMain(g); break;
    case SC_PAUSE: drawPause(g); break;
    case SC_EVENTS: drawEvents(g); break;
    case SC_SETTINGS: drawSettings(g); break;
    case SC_KEYS: drawKeysPage(g); break;
    case SC_PHOTOS: drawPhotos(g); break;
    default: break;
  }
}

// =====================================================================================================================
// tests: NS_MENU / NS_MENUKEYS (see menu.h)
namespace {
void pressList(const std::string &list) {
  size_t i = 0;
  while (i < list.size()) {
    size_t e = list.find(',', i); if (e == std::string::npos) e = list.size();
    std::string tok = list.substr(i, e - i); i = e + 1;
    int rep = 1; size_t st = tok.find('*'); if (st != std::string::npos) { rep = std::max(1, atoi(tok.c_str() + st + 1)); tok = tok.substr(0, st); }
    while (!tok.empty() && tok.front() == ' ') tok.erase(tok.begin());
    unsigned short k = tok == "up" ? 126 : tok == "down" ? 125 : tok == "left" ? 123 : tok == "right" ? 124 : tok == "return" ? 36 : tok == "esc" ? 53 : tok == "tab" || tok == "stab" ? 48 : tok == "space" ? 49 : 0xffff;
    if (k == 0xffff) { if (!tok.empty()) fprintf(stderr, "NS_MENUKEYS: unknown key '%s'\n", tok.c_str()); continue; }
    for (int r = 0; r < rep; r++) {
      if (menuKeys()) menuKeyDown(k, tok == "stab");
      else if (k == 53 && gW && !(gW->modes() && gW->modes()->escape())) menuPause();   // (driving: Esc pauses, as in the window)
      else if (k == 48 && gW && gW->modes()) gW->modes()->togglePage();
    }
  }
}
std::string keyPart(int part) { const char *e = getenv("NS_MENUKEYS"); if (!e) return ""; std::string s = e; size_t b = s.find('|'); return part == 0 ? s.substr(0, b) : b == std::string::npos ? "" : s.substr(b + 1); }
}  // namespace

bool menuTestBegin() {
  const char *e = getenv("NS_MENU");
  if (!e || !gW) return false;
  std::string m = e;
  menuStart();
  if (m == "events") { gMainRow = 1; openEvents(SC_MAIN); }
  else if (m == "settings") { gMainRow = 4; gScr = SC_SETTINGS; }
  else if (m == "keys") { gMainRow = 4; gScr = SC_KEYS; }
  else if (m == "photos") { gMainRow = 3; gScr = SC_PHOTOS; loadPhotos(); }
  else if (m == "garage") { gMainRow = 2; gW->garageOpen(2, *gCar); }
  else if (m == "pause" || m == "hud" || m == "map" || m == "photopanel") drive();
  pressList(keyPart(0));
  return true;
}

bool menuTestShot(id<MTLTexture> tex, NSString *path, NSArray<NSString *> *photoRows) {
  std::string m = getenv("NS_MENU") ? getenv("NS_MENU") : "";
  [NSApplication sharedApplication];
  if (m == "pause") menuPause();
  pressList(keyPart(1));
  if (m == "photos") {   // (the thumbnails load on another thread: give them a moment)
    CFTimeInterval t0 = CACurrentMediaTime();
    while (CACurrentMediaTime() - t0 < 4 && NSInteger(gThumbs.count) < MIN(gPhotoCount, NSInteger(6))) [[NSRunLoop mainRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.05]];
  }
  NSUInteger W = tex.width, H = tex.height;
  NSMutableData *data = [NSMutableData dataWithLength:W * H * 4];
  [tex getBytes:data.mutableBytes bytesPerRow:W * 4 fromRegion:MTLRegionMake2D(0, 0, W, H) mipmapLevel:0];
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGContextRef bc = CGBitmapContextCreate(data.mutableBytes, W, H, 8, W * 4, cs, uint32_t(kCGImageAlphaNoneSkipFirst) | uint32_t(kCGBitmapByteOrder32Little));
  CGImageRef img = bc ? CGBitmapContextCreateImage(bc) : NULL;
  CGFloat sc = fmax(1.0, W / 1440.0);
  HudView *hv = [[HudView alloc] initWithFrame:NSMakeRect(0, 0, W / sc, H / sc)];
  [hv attachWorld:gW scene:gS];
  hv.showMenu = *gMenu; hv.paused = *gPaused; hv.showMap = m == "map";
  if (m == "photopanel" && photoRows) { hv.photo = YES; hv.photoRows = photoRows; hv.photoRow = 1; hv.photoMsg = getenv("NS_PHOTOMSG") ? @"Saved  photos/Night Street 2026-11-23 21.04.10.png" : nil; }
  NSBitmapImageRep *rep = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:NULL pixelsWide:W pixelsHigh:H bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO colorSpaceName:NSCalibratedRGBColorSpace bytesPerRow:W * 4 bitsPerPixel:32];
  rep.size = hv.bounds.size;
  NSGraphicsContext *ctx = [NSGraphicsContext graphicsContextWithBitmapImageRep:rep];
  if (img) CGContextDrawImage(ctx.CGContext, CGRectMake(0, 0, rep.size.width, rep.size.height), img);
  [ctx flushGraphics];
  [hv tick];
  [hv cacheDisplayInRect:hv.bounds toBitmapImageRep:rep];
  bool ok = [[rep representationUsingType:NSBitmapImageFileTypePNG properties:@{}] writeToFile:path atomically:YES];
  {   // what this screen costs to draw: thirty passes into a scratch bitmap of the same size
    NSBitmapImageRep *scratch = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:NULL pixelsWide:W pixelsHigh:H bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO colorSpaceName:NSCalibratedRGBColorSpace bytesPerRow:W * 4 bitsPerPixel:32];
    scratch.size = hv.bounds.size;
    [hv cacheDisplayInRect:hv.bounds toBitmapImageRep:scratch];
    CFTimeInterval t0 = CACurrentMediaTime();
    for (int i = 0; i < 30; i++) [hv cacheDisplayInRect:hv.bounds toBitmapImageRep:scratch];
    fprintf(stderr, "UI %s: whole screen drawn in %.2f ms a pass (%lux%lu)\n", m.c_str(), (CACurrentMediaTime() - t0) * 1000 / 30, (unsigned long)W, (unsigned long)H);
    if (m == "hud") {   // the driving display is redrawn in three regions at three rates (ui.mm): what each one costs
      NSRect rr[3] = {[hv tachRect], [hv miniRect], [hv textRect]}; const char *nm[3] = {"dial (every frame)", "minimap (every 2nd frame)", "top strip (every 4th frame)"}; double per[3] = {1, 0.5, 0.25}, sum = 0;
      for (int k = 0; k < 3; k++) { CFTimeInterval t1 = CACurrentMediaTime(); for (int i = 0; i < 30; i++) [hv cacheDisplayInRect:rr[k] toBitmapImageRep:scratch]; double ms = (CACurrentMediaTime() - t1) * 1000 / 30; sum += ms * per[k]; fprintf(stderr, "UI hud region: %s %.2f ms a pass\n", nm[k], ms); }
      fprintf(stderr, "UI hud: %.2f ms a frame on average while driving\n", sum);
    }
  }
  if (img) CGImageRelease(img); if (bc) CGContextRelease(bc); CGColorSpaceRelease(cs);
  return ok;
}
