# Night Street

A native macOS JDM night-town racing and drifting screensaver written in C++20/Objective-C++ with Metal rendering and Jolt Physics.

## Features

- **Procedurally generated Japanese city**: 308 roads, 190 junctions, 4136 buildings, 12478 trees, 8319 street lights
- **Seven drivable JDM cars**: Nissan Skyline GT-R, Toyota Supra, Mazda RX-7, Mitsubishi Evo, Subaru BRZ, BMW M3 GT, and a turbo hatchback
- **Drift physics**: Realistic tyre curves, weight transfer, handbrake mechanics, and drift assist gestures
- **Sample-based audio engine**: 116 engine loops across 11 character engines with real-time RPM blending
- **Deferred renderer** with hardware ray tracing and MetalFX temporal upscaling (60 fps at 1920×1200)
- **Ragdoll pedestrians**: 103 motion-capture clips, Rocketbox avatars, occupant animations
- **Dynamic traffic**: ~100 vehicles on-road, 766 parked, kinematic physics until collision
- **Destructible environment**: 6911 breakable bodies (guard rails, lamps, bollards, furniture)
- **Seven activity modes**: drift zones, touge battle, midnight loop, deliveries, car meet, races, photo hunts
- **Realistic hill roads**: Procedurally built with accurate gradients, hairpin corners, guard rails, and scenic overlooks

## Building

### Requirements
- macOS 12+
- Xcode 14+ with Metal support
- Clang 15+

### Build
```bash
make
```

### Run
```bash
./build/nightstreet
```

### Options
- `--hour H`: Set time of day (0-23)
- `--season`: Random season (affects lighting and vegetation)
- `--rain`: Add rain
- `--shot <file.png>`: Render offline to PNG and exit
- `--cam x,y,z,tx,ty,tz`: Set camera position and target
- `--play --playcar N`: Drive car N (0-6)

## Architecture

- **src/main.mm**: Entry point, window and Metal setup
- **src/sim.cpp**: Game loop, physics update, input handling, drift assist
- **src/physics.cpp**: Jolt Physics wrapper, vehicle dynamics, tyre model
- **src/scene.cpp**: Procedural city generation, lighting grid, navigation
- **src/audiosynth.cpp**: Sample-based engine audio, real-time blending
- **src/menu.mm**: Main menu, garage, settings, photo mode
- **src/modes.cpp**: Activity system (races, drifts, deliveries, etc.)
- **shaders/shaders.metal**: Deferred rendering, ray tracing, terrain, effects

## Graphics

- **GPU**: Metal 2.0 with ray tracing
- **Resolution**: 1920×1200 output with MetalFX upscaling
- **Lighting**: 8319 lights in a spatial grid, screen-space shadows, ray-traced reflections
- **Geometry**: 6.4M triangles, LOD culling, occlusion queries

## Audio

- 116 engine samples, 11 characters (6 player + 2 spares + taxi)
- On-load / off-load layers cross-faded by throttle
- Turbo spool, blow-off, overrun crackle, tyre scrub
- 10.5 MB resident, decoded in ~10 ms

## Development

Work is split across feature branches with agent support:
- Drift tuning (physics.cpp, sim.cpp)
- Landmarks and drivable areas (scene.cpp, buildings.inc)
- Grass and vegetation (shader, scene)
- Daytime and weather (shader, scene, weather.cpp)
- New cars and tuning (physics.cpp, garage system)
- Sound improvements (audiosynth.cpp, sample bank)

## License

TBD — includes assets from Rocketbox, Wikimedia Commons, Freesound, and open-source games.

## Credits

See [CREDITS.md](CREDITS.md) for full attribution.
