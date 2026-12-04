# Night Street: native Metal renderer. Builds with the Command Line Tools (no Xcode needed).
# Shaders are compiled at runtime from shaders/shaders.metal.
CXX      = clang++
CXXFLAGS = -std=c++20 -O2 -fobjc-arc -Wall -Wno-unused-function -Wno-deprecated-declarations
FRAMEWORKS = -framework Cocoa -framework Metal -framework MetalKit -framework QuartzCore -framework ImageIO -framework CoreGraphics -framework UniformTypeIdentifiers -framework MetalFX -framework CoreText -framework AVFoundation -framework AudioToolbox
SRC = src/main.mm src/ui.mm src/audio.mm src/renderer.mm src/atlas.mm src/people.mm src/carassets.mm src/scene.cpp src/scenery.cpp src/models.cpp src/cars.cpp src/traffic.cpp src/sim.cpp src/weather.cpp src/audiosynth.cpp src/audioradio.cpp src/audioscene.cpp src/rail.cpp src/places.cpp src/crowd.cpp src/garage.cpp src/garagekit.cpp src/garageui.mm src/garagesheet.mm src/crash.cpp src/hill.cpp src/modes.cpp src/modes_ui.mm src/menu.mm src/carstats.cpp
OUT = build/nightstreet

JOLT = third_party/JoltPhysics

all: $(OUT)

build/libjolt.a:
	@mkdir -p build/jolt
	@echo building Jolt Physics...
	@cd $(JOLT) && for f in $$(find Jolt -name '*.cpp'); do o=../../build/jolt/$$(echo $$f | tr '/' '_' | sed 's/.cpp$$/.o/'); [ -f $$o ] || clang++ -std=c++17 -O2 -DNDEBUG -I. -c $$f -o $$o || exit 1; done
	@ar rcs build/libjolt.a build/jolt/*.o

build/physics.o: src/physics.cpp src/physics.h src/physics_crash.inc
	@mkdir -p build
	$(CXX) -std=c++17 -O2 -DNDEBUG -I$(JOLT) -c src/physics.cpp -o build/physics.o

$(OUT): build/libjolt.a build/physics.o src/physics.h $(SRC) src/crash.h src/crash_sim.inc src/occupants.inc src/occupants.h $(wildcard assets/cars/*.glb) $(wildcard assets/people/*.glb) $(wildcard textures/*.jpg) $(wildcard assets/plants/*.png) src/hill.inc src/plants.inc src/trees.inc src/materials.inc src/buildings.inc $(wildcard assets/materials/*.jpg) assets/cars assets/people src/scene.h src/renderer.h src/meshbuild.h src/sim.h src/ui.h src/audio.h src/weather.h src/uistyle.h src/menu.h src/carstats.h src/tune.h src/modes.h shaders/shaders.metal
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(SRC) build/physics.o build/libjolt.a $(FRAMEWORKS) -o $(OUT)
	@cp shaders/shaders.metal build/
	@mkdir -p build/textures && rm -f build/textures/*.jpg && cp textures/*.jpg build/textures/
	@mkdir -p build/people && rm -f build/people/*.glb && { cp assets/people/man.glb assets/people/woman.glb build/people/ 2>/dev/null || true; }
	@mkdir -p build/people_packed && rsync -a --delete assets/people_packed/ build/people_packed/
	@mkdir -p build/plants && rm -f build/plants/*.png && { cp assets/plants/*.png build/plants/ 2>/dev/null || true; }
	@mkdir -p build/materials && rsync -a --delete assets/materials/ build/materials/
	@mkdir -p build/traffic && rm -f build/traffic/*.nsv && { cp assets/traffic/*.nsv build/traffic/ 2>/dev/null || true; }
	@ln -sfn ../assets/models build/models
	@ln -sfn ../assets/music build/music
	@ln -sfn ../assets/audio build/audio
	@ln -sfn ../assets/music build/music
	@mkdir -p build/cars && rm -f build/cars/*.glb && { cp assets/cars/*.glb build/cars/ 2>/dev/null || true; }

.PHONY: all run clean people
# the people: Rocketbox avatars and motion capture (assets/people_src/rocketbox) -> assets/people_packed (see tools/peoplepack.mm)
build/peoplepack: tools/peoplepack.mm
	@mkdir -p build
	cc -O2 -c third_party/ufbx/ufbx.c -o build/ufbx.o
	clang++ -std=c++17 -O2 -fobjc-arc -Ithird_party/meshoptimizer/src -Ithird_party/ufbx tools/peoplepack.mm build/ufbx.o third_party/meshoptimizer/src/*.cpp -framework Foundation -framework ImageIO -framework CoreGraphics -framework UniformTypeIdentifiers -o build/peoplepack
people: build/peoplepack
	build/peoplepack assets/people_src/rocketbox assets/people_packed
run: $(OUT)
	./$(OUT)

clean:
	rm -rf build
