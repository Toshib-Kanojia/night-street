// The menu system (menu.mm): the main menu over a live showroom, its sub-screens (events, photo, settings, key guide),
// the pause menu, and the way into and out of the garage. main.mm keeps the game's few flags and hands them over
// once with menuBind; after that every key pressed while a menu, the pause screen or a garage screen is up goes
// through menuKeyDown, and the display asks menuTick / menuDraw.
//
// Offline tests (no window):  NS_MENU=main|events|settings|keys|photos|garage|pause|hud|map|photopanel  with --shot
//   NS_MENUKEYS="down,down,return|esc"   keys pressed on that screen (names: up down left right return esc tab stab,
//   "down*3" repeats); those after a "|" are pressed after the frames have been simulated, just before the picture.
#pragma once
#import <Cocoa/Cocoa.h>
#import <Metal/Metal.h>
#include "sim.h"

void menuBind(World *world, const Scene *scene, bool *play, bool *menu, bool *paused, bool *manual, int *car, bool *keys, bool live);
void menuStart();                          // the main menu comes up (launch, or "main menu" from pause)
void menuPause();                          // Esc while driving
bool menuOn();                             // a menu or the pause screen is drawn (not the garage: that draws itself)
bool menuKeys();                           // a menu, the pause screen or a garage screen has the keyboard
void menuKeyDown(unsigned short keyCode, bool shift);
BOOL menuTick(NSView *view);               // once a frame: YES while a menu screen is up (it has asked for a redraw if anything changed)
void menuDraw(NSView *view);
int menuCar();                             // the car the player has chosen (the one DRIVE uses)
int menuSavedCar(int fallback);            // ... as remembered from the last run
void menuApplySaved();                     // the saved settings (gearbox, start time, weather), at launch
// tests
bool menuTestBegin();                      // NS_MENU is set: opens that screen and presses the first part of NS_MENUKEYS
bool menuTestShot(id<MTLTexture> frame, NSString *path, NSArray<NSString *> *photoRows);   // presses the rest, draws the display over the frame, writes the PNG
