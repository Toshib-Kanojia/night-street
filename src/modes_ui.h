// The activities' share of the display (modes_ui.mm): a glass panel top right, a prompt line, the start countdown, the end
// card, the checklist page, and their markers on the minimap and the city map. Called from ui.mm at four small hooks.
#import <Cocoa/Cocoa.h>
#import <Metal/Metal.h>
#include "sim.h"

void modesTick(NSView *view, World *world);                                              // once a frame: invalidates what has changed
void modesDrawHud(NSView *view, World *world);                                           // everything drawn over the street
void modesDrawMini(World *world, NSPoint (^at)(float x, float z), CGFloat u, float px, float pz, float range);
void modesDrawMap(World *world, NSPoint (^at)(float x, float z), CGFloat u, CGFloat right, CGFloat top);
bool modesHudShot(id<MTLTexture> frame, World *world, const Scene *scene, NSString *path);   // tests: the rendered frame with the display over it
CGFloat modesMiniZoom(World *world);                                                     // race: the minimap's scale while a course is followed (1 = as usual)
