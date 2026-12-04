// On-screen display for the game: start menu, pause screen, and the driving HUD (tachometer, speed, skill chain, minimap).
#import <Cocoa/Cocoa.h>
#include "sim.h"

@interface HudView : NSView
@property(nonatomic) BOOL showMenu, paused, showMap;   // showMap: the whole city, opened with M
@property(nonatomic) BOOL photo, photoHide;   // photo mode: the driving display gives way to the camera's settings
@property(nonatomic) int photoRow;
@property(nonatomic, copy) NSArray<NSString *> *photoRows;   // "name<tab>value" per setting
@property(nonatomic, copy) NSString *photoMsg;
- (void)attachWorld:(World *)world scene:(const Scene *)scene;
- (void)tick;   // once a frame: marks only the parts of the display that have changed
@end
// the garage's panel and keys (garageui.mm)
@interface HudView (Garage)
- (BOOL)garageTick;
- (void)drawGarage;
@end
bool garagePanelOn(World *w);
int garageKeyDown(World *w, unsigned short keyCode, bool shift);
void garageComposite(World *w, uint8_t *bgra, int W, int H);
