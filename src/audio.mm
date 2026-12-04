#import <AVFoundation/AVFoundation.h>
#include "audio.h"
#include "audioradio.h"
#include "audiosynth.h"
#include "physics.h"
#include <atomic>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace {
Synth *gSynth = nullptr;
std::mutex gLock;
AudioState gPending; float gMaster = 1; bool gDirty = false;
AVAudioEngine *gEngine;
AVAudioSourceNode *gNode;
// radio toast
std::string gToast, gToastSub; CFTimeInterval gToastT = -100;
const double TOAST_SECONDS = 3.6;

std::string bankDir() {   // the sample bank: beside the executable (build/audio) or, run from the build folder of a source tree, in assets/audio
  NSString *exeDir = [[([NSBundle mainBundle].executablePath ?: [NSProcessInfo processInfo].arguments[0]) stringByResolvingSymlinksInPath] stringByDeletingLastPathComponent];
  for (NSString *rel in @[@"audio", @"../assets/audio"]) { NSString *p = [exeDir stringByAppendingPathComponent:rel]; if ([[NSFileManager defaultManager] fileExistsAtPath:[p stringByAppendingPathComponent:@"cars.nsb"]]) return [p UTF8String]; }
  return [[exeDir stringByAppendingPathComponent:@"audio"] UTF8String];
}
std::string musicDir() {
  NSString *exeDir = [[([NSBundle mainBundle].executablePath ?: [NSProcessInfo processInfo].arguments[0]) stringByResolvingSymlinksInPath] stringByDeletingLastPathComponent];
  return [[exeDir stringByAppendingPathComponent:@"music"] UTF8String];
}
void setToast() {
  int s = radioStation();
  if (s < 0) { gToast = "RADIO OFF"; gToastSub.clear(); }
  else { gToast = std::string(radioName(s)); const char *st = radioStyle(s); if (st[0]) gToast += std::string("   ") + st; gToastSub = radioNowPlaying(); }
  gToastT = CACurrentMediaTime();
}
}  // namespace

void audioUi(int kind) { if (gSynth) gSynth->ui(kind); }
void audioUpdate(const AudioState &s, float master) {
  if (!gSynth) return;
  std::lock_guard<std::mutex> g(gLock);
  gPending = s; gMaster = std::isfinite(master) ? master : 0; gDirty = true;
}
void audioRadioStep(int dir) {
  int n = radioStations();
  if (n <= 0) { gToast = "NO RADIO  (assets/music is empty)"; gToastSub.clear(); gToastT = CACurrentMediaTime(); return; }
  int s = radioStation() + (dir > 0 ? 1 : -1);          // ... off, 0, 1, .., n-1, off ...
  if (s >= n) s = -1; else if (s < -1) s = n - 1;
  radioSet(s);
  [[NSUserDefaults standardUserDefaults] setInteger:s forKey:@"radioStation"];
  setToast();
}
const char *audioRadioToast(float *alpha, const char **sub) {
  static const bool force = getenv("NS_RADIOTOAST") != nullptr;   // (for --uishot: show what the toast looks like)
  if (force && gToast.empty()) { gToast = "BAY FM 78.0   City funk"; gToastSub = "Midnight Cruiser  -  Zane Little Music"; }
  double age = force ? 1 : CACurrentMediaTime() - gToastT;
  if (age > TOAST_SECONDS || gToast.empty()) return nullptr;
  if (alpha) *alpha = float(fmin(1.0, fmin(age / 0.15, (TOAST_SECONDS - age) / 0.6)));
  if (sub) *sub = gToastSub.empty() ? nullptr : gToastSub.c_str();
  return gToast.c_str();
}

void audioStart() {
  if (gEngine || getenv("NS_NOSOUND")) return;
  const bool manual = getenv("NS_AUDIOTEST") != nullptr;   // tests: the same engine and render block, but rendering into memory instead of a loudspeaker
  gSynth = new Synth(44100);
  if (!getenv("NS_NOBANK")) gSynth->loadBank(bankDir().c_str());
  { char info[200]; fprintf(stderr, "audio: %s\n", gSynth->bankInfo(info, sizeof info)); }
  radioInit(musicDir().c_str(), false);
  {   // the radio comes on where it was left (the first station, the first time)
    NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
    int s = [ud objectForKey:@"radioStation"] ? int([ud integerForKey:@"radioStation"]) : 0;
    radioSet(s >= radioStations() ? -1 : s);
  }
  gEngine = [AVAudioEngine new];
  AVAudioFormat *fmt = [[AVAudioFormat alloc] initStandardFormatWithSampleRate:44100 channels:2];
  Synth *synth = gSynth;
  gNode = [[AVAudioSourceNode alloc] initWithFormat:fmt renderBlock:^OSStatus(BOOL *silence, const AudioTimeStamp *ts, AVAudioFrameCount frames, AudioBufferList *abl) {
    if (gLock.try_lock()) { if (gDirty) { synth->set(gPending, gMaster); gDirty = false; } gLock.unlock(); }
    float *L = (float *)abl->mBuffers[0].mData, *R = abl->mNumberBuffers > 1 ? (float *)abl->mBuffers[1].mData : L;
    synth->block(L, R, int(frames));
    return noErr;
  }];
  [gEngine attachNode:gNode];
  [gEngine connect:gNode to:gEngine.mainMixerNode format:fmt];
  gEngine.mainMixerNode.outputVolume = 0.8f;
  NSError *err = nil;
  if (manual && ![gEngine enableManualRenderingMode:AVAudioEngineManualRenderingModeOffline format:fmt maximumFrameCount:4096 error:&err]) fprintf(stderr, "audio: no manual rendering (%s)\n", err.localizedDescription.UTF8String);
  if (![gEngine startAndReturnError:&err]) fprintf(stderr, "audio: could not start (%s)\n", err.localizedDescription.UTF8String);
  // headphones plugged in, another output chosen, the Mac waking up: the engine stops itself and has to be started again
  [[NSNotificationCenter defaultCenter] addObserverForName:AVAudioEngineConfigurationChangeNotification object:gEngine queue:[NSOperationQueue mainQueue] usingBlock:^(NSNotification *n) {
    if (!gEngine) return;
    [gEngine disconnectNodeOutput:gNode];
    [gEngine connect:gNode to:gEngine.mainMixerNode format:[[AVAudioFormat alloc] initStandardFormatWithSampleRate:44100 channels:2]];
    NSError *e = nil; if (![gEngine startAndReturnError:&e]) fprintf(stderr, "audio: could not restart (%s)\n", e.localizedDescription.UTF8String);
  }];
}

void audioStop() { if (gEngine) { [gEngine stop]; gEngine = nil; gNode = nil; } radioShutdown(); }   // (the synth itself is left alone: a late callback must still find it)

// ---------------------------------------------------------------------------------------------------------------------
// Offline tests. Nothing here opens an audio device: the synthesiser is run by hand and its output written to a WAV file,
// with a text file beside it (<wav>.txt) naming each stretch ("name start end", seconds) for tools/audiocheck.py.
//   NS_AUDIOTEST=script  a fixed sequence fed straight to the synth: for each car idle, steady revs, a pull to the limiter,
//                        the limiter, a lift-off; then tyres, wet road, wind, knocks, echo, the town's places, every radio station
//   NS_AUDIOTEST=drive   the real game drives itself (World + physics) for 30 s and the synth hears what the game reports
//   NS_AUDIOTEST=scene   no sound: prints what the scene offers the sound (covered road, stores, halls, signals)
//   NS_AUDIOTEST=live    the parts the other modes bypass, still without a loudspeaker: audioStart()'s AVAudioEngine and render
//                        block in manual-rendering mode, and the radio's decoder thread fed at the pace of a real sound card
// NS_AUDIOWAV=<path> (default audiotest.wav), NS_AUDIOCAR=0..3 (drive).
// ---------------------------------------------------------------------------------------------------------------------
namespace {
struct Wav {
  std::vector<int16_t> pcm; int ch;
  explicit Wav(int channels) : ch(channels) {}
  void add(const float *L, const float *R, int n) { for (int i = 0; i < n; i++) { pcm.push_back(int16_t(lrintf(fmaxf(-1, fminf(1, L[i])) * 32767))); if (ch == 2) pcm.push_back(int16_t(lrintf(fmaxf(-1, fminf(1, R[i])) * 32767))); } }
  bool write(const std::string &path) const {
    FILE *f = fopen(path.c_str(), "wb"); if (!f) return false;
    uint32_t bytes = uint32_t(pcm.size() * 2), u32; uint16_t u16;
    fwrite("RIFF", 1, 4, f); u32 = 36 + bytes; fwrite(&u32, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f);
    u32 = 16; fwrite(&u32, 4, 1, f); u16 = 1; fwrite(&u16, 2, 1, f); u16 = uint16_t(ch); fwrite(&u16, 2, 1, f);
    u32 = 44100; fwrite(&u32, 4, 1, f); u32 = uint32_t(44100 * ch * 2); fwrite(&u32, 4, 1, f); u16 = uint16_t(ch * 2); fwrite(&u16, 2, 1, f); u16 = 16; fwrite(&u16, 2, 1, f);
    fwrite("data", 1, 4, f); fwrite(&bytes, 4, 1, f); fwrite(pcm.data(), 2, pcm.size(), f);
    return fclose(f) == 0;
  }
};
struct Seg { std::string name; float dur; std::function<void(float, AudioState &)> f; int radio = -2; };
}  // namespace

int audioSelfTest(World *world, const Scene &scene) {
  std::string mode = getenv("NS_AUDIOTEST") ?: "script", path = getenv("NS_AUDIOWAV") ?: "audiotest.wav";
  if (mode == "scene") {
    int kinds[3] = {0, 0, 0}; for (auto &s : scene.soundSpots) kinds[std::min(2, std::max(0, int(s.z)))]++;
    printf("sound spots: %d convenience stores, %d pachinko halls, %d signalled junctions\n", kinds[0], kinds[1], kinds[2]);
    int pts = 0, covered = 0; float cx = 0, cz = 0, cc = 0;
    for (auto &e : scene.edges) for (size_t i = 0; i < e.pts.size(); i += 2) { const RoadSample &p = e.pts[i]; float c = audioOverhead(scene, p.x, scene.height(p.x, p.z) + 0.5f, p.z); pts++; if (c > 0) { if (!covered) { cx = p.x; cz = p.z; cc = c; } covered++; } }
    printf("road points with something overhead: %d of %d", covered, pts); if (covered) printf("  (first at %.0f, %.0f: %.1f m of clearance)", cx, cz, cc); printf("\n");
    for (int kind = 0; kind < 3; kind++) for (auto &s : scene.soundSpots) if (int(s.z) == kind) {   // stand 12 m from the first of each kind and listen
      AudioState a; simd_float3 ear = simd_make_float3(s.x + 12, 1.6f, s.y);
      float best = 0, at = 0;
      for (float t = 0; t < 16; t += 0.25f) { audioExtFill(a, scene, nullptr, ear, ear + simd_make_float3(0, 0, 1), t); float v = kind == 0 ? a.x.store : kind == 1 ? a.x.pachi : std::max(a.x.piyo, a.x.kakko); if (v > best) { best = v; at = t; } }
      audioExtFill(a, scene, nullptr, ear, ear + simd_make_float3(0, 0, 1), at);
      printf("kind %d at (%.0f, %.0f), heard from 12 m east facing +z: store %.2f pan %.2f | pachinko %.2f pan %.2f | piyo %.2f kakko %.2f pan %.2f\n", kind, s.x, s.y, a.x.store, a.x.storePan, a.x.pachi, a.x.pachiPan, a.x.piyo, a.x.kakko, a.x.xingPan);
      break;
    }
    return 0;
  }
  if (mode == "live") {
    audioStart();
    if (!gEngine || !gEngine.isInManualRenderingMode) { printf("FAIL: engine not in manual rendering mode\n"); return 1; }
    AudioState a; a.play = true; a.rpm = 0.5f; a.throttle = 0.6f; a.speed = 20; a.x.valid = true;
    AVAudioPCMBuffer *buf = [[AVAudioPCMBuffer alloc] initWithPCMFormat:gEngine.manualRenderingFormat frameCapacity:512];
    Wav wav(2);
    for (int s = -1; s < radioStations(); s++) {      // radio off first, then each station for 3 s, pulled 512 frames at a time in real time
      radioSet(s);
      int under = 0, blocks = 0; double first = -1; double sum = 0; CFTimeInterval t0 = CACurrentMediaTime();
      for (int b = 0; b < int(3.0 * 44100 / 512); b++) {
        audioUpdate(a, 1);
        NSError *e = nil;
        if ([gEngine renderOffline:512 toBuffer:buf error:&e] != AVAudioEngineManualRenderingStatusSuccess) { printf("FAIL: renderOffline (%s)\n", e.localizedDescription.UTF8String); return 1; }
        const float *L = buf.floatChannelData[0], *R = buf.floatChannelData[1];
        wav.add(L, R, int(buf.frameLength));
        for (int i = 0; i < int(buf.frameLength); i++) sum += double(L[i]) * L[i];
        blocks++;
        double due = t0 + (b + 1) * 512 / 44100.0, nowT = CACurrentMediaTime();
        if (due > nowT) [NSThread sleepForTimeInterval:due - nowT];
      }
      (void)under; (void)first;
      printf("live: station %d (%s): %d blocks through AVAudioEngine, output RMS %.1f dB, decoder underruns so far %u, now playing: %s\n", s, s < 0 ? "off" : radioName(s), blocks, 10 * log10(sum / (blocks * 512.0) + 1e-12), radioUnderruns(), radioNowPlaying());
    }
    bool ok = wav.write(path);
    printf("%s %s\n", ok ? "wrote" : "FAILED to write", path.c_str());
    audioStop();
    return ok ? 0 : 1;
  }
  radioInit(musicDir().c_str(), true);
  Synth synth(44100);
  if (!getenv("NS_NOBANK")) synth.loadBank(bankDir().c_str());
  { char info[200]; printf("%s\n", synth.bankInfo(info, sizeof info)); }
  Wav wav(2), music(1);
  std::vector<float> L(735), R(735), M(735);
  synth.tapMusic = M.data();
  FILE *marks = fopen((path + ".txt").c_str(), "w");
  double now = 0;
  double synthSec = 0;
  auto render = [&](const AudioState &a, float master) { radioPump(); synth.set(a, master); CFTimeInterval c0 = CACurrentMediaTime(); synth.block(L.data(), R.data(), 735); synthSec += CACurrentMediaTime() - c0; wav.add(L.data(), R.data(), 735); music.add(M.data(), M.data(), 735); now += 735 / 44100.0; };

  // A drive through the gears, in phases: idle, a blip, a pull in each of four gears with the change between (throttle shut,
  // revs dropping to meet the next gear), a long lift-off, changes down with the revs rising to meet each lower gear, idle.
  struct Phase { const char *name; float dur, r0, r1, thr; int gear; bool shift; };
  static const Phase RUN[] = {{"idle", 2.5f, 0, 0, 0, 1, false}, {"blip", 0.35f, 0.12f, 0.46f, 1, 1, false}, {"fall", 0.8f, 0.46f, 0.1f, 0, 1, false},
      {"g1", 2.0f, 0.22f, 0.96f, 1, 1, false}, {"s12", 0.16f, 0.96f, 0.62f, 0, 2, true}, {"g2", 2.8f, 0.62f, 0.96f, 1, 2, false}, {"s23", 0.16f, 0.96f, 0.68f, 0, 3, true},
      {"g3", 3.6f, 0.68f, 0.96f, 1, 3, false}, {"s34", 0.16f, 0.96f, 0.74f, 0, 4, true}, {"g4", 4.0f, 0.74f, 0.92f, 1, 4, false}, {"lift", 3.0f, 0.92f, 0.60f, 0, 4, false},
      {"d43", 0.25f, 0.60f, 0.80f, 0, 3, true}, {"c3", 1.6f, 0.80f, 0.55f, 0, 3, false}, {"d32", 0.25f, 0.55f, 0.78f, 0, 2, true}, {"c2", 1.6f, 0.78f, 0.40f, 0, 2, false},
      {"down", 1.5f, 0.40f, 0.1f, 0, 1, false}, {"end", 2.0f, 0, 0, 0, 1, false}};
  static const float TOP[5] = {0, 14, 24, 35, 47};
  auto phaseState = [](const Phase &p, float tt, int e, int shiftsSoFar) { AudioState a; a.play = true; a.engine = e; a.city = 0; a.x.valid = true; float u = std::min(1.f, tt / p.dur); a.rpm = p.r0 + (p.r1 - p.r0) * u; a.throttle = p.thr; a.x.gear = p.gear; a.speed = a.rpm * TOP[p.gear] * (p.r0 == 0 ? 0 : 1); a.shifts = shiftsSoFar; return a; };
  if (mode == "demo") {   // one WAV per engine character: <NS_AUDIOWAV>_<n>_<id>.wav
    radioSet(-1);
    for (int e = 0; e < synth.engines(); e++) {
      Synth one(44100); if (!getenv("NS_NOBANK")) one.loadBank(bankDir().c_str());
      Wav w(2); int sh = 0; AudioState a;
      for (auto &p : RUN) { if (p.shift) sh++; for (int i = 0; i < int(p.dur * 60); i++) { a = phaseState(p, i / 60.f, e, sh); one.set(a, 1); one.block(L.data(), R.data(), 735); w.add(L.data(), R.data(), 735); } }
      std::string out = path + "_" + std::to_string(e) + "_" + one.engineName(e) + ".wav";
      printf("%s %s\n", w.write(out) ? "wrote" : "FAILED to write", out.c_str());
    }
    if (marks) fclose(marks);
    radioShutdown();
    return 0;
  }
  if (mode == "drive") {
    if (!world) return 1;
    int car = getenv("NS_AUDIOCAR") ? atoi(getenv("NS_AUDIOCAR")) : 1;
    world->enablePlay(car);
    FrameData fr;
    struct Step { const char *name; float dur; PlayerInput in; };
    PlayerInput idle, go, lift, slide, brake, turn;
    go.throttle = 1; slide.throttle = 1; slide.steer = 1; slide.handbrake = true; brake.brake = 1; turn.throttle = 1; turn.steer = 0.5f;
    std::vector<Step> steps = {{"idle", 2, idle}, {"pull", 4.5f, go}, {"handbrake", 1.2f, slide}, {"power", 3, turn}, {"lift", 2, lift}, {"go2", 7, go}, {"lift2", 2, lift}, {"brake", 2.5f, brake}, {"go3", 5.8f, go}};
    double askMs = 0; int asks = 0;
    for (auto &s : steps) {
      double t0 = now; int n = int(s.dur * 60);
      for (int i = 0; i < n; i++) {
        world->setInput(s.in); world->update(1 / 60.f, fr);
        CFTimeInterval q0 = CACurrentMediaTime();
        AudioState a = world->audioState();
        askMs += (CACurrentMediaTime() - q0) * 1000; asks++;
        render(a, 1);
        if (i % 30 == 0) fprintf(stderr, "%-9s t %5.1f rpm %.2f thr %.2f v %5.1f | lat F %.2f R %.2f long F %.2f R %.2f gnd %.2f | impact %5.1f hits %d (%.2f) thumps %d (%.2f) | cover %.2f/%.2f piyo %.2f kakko %.2f store %.2f pachi %.2f | rain %.2f city %.2f\n",
                                 s.name, now, a.rpm, a.throttle, a.speed, a.x.latF, a.x.latR, a.x.longF, a.x.longR, a.x.grounded, a.x.impact, a.x.hits, a.x.hitPower, a.x.thumps, a.x.thumpPower, a.x.cover, a.x.coverLen, a.x.piyo, a.x.kakko, a.x.store, a.x.pachi, a.rain, a.city);
      }
      if (marks) fprintf(marks, "%s %.4f %.4f\n", s.name, t0, now);
    }
    printf("World::audioState (with audioExtFill): %.4f ms a frame on average over %d frames\n", askMs / asks, asks);
  } else {
    int thumps = 0, hits = 0, shiftsN = 0, shiftMark = 0, phaseId = 0;
    const int NE = synth.engines();
    { FILE *cf = fopen((path + ".cars.txt").c_str(), "w"); if (cf) { for (int e = 0; e < NE; e++) { float idle = 0, ppr = 0, red = synth.engineRedline(e, &idle, &ppr); fprintf(cf, "%d %s %.0f %.0f %.2f\n", e, synth.engineName(e), idle, red, ppr); } fclose(cf); } }
    auto base = [](int e) { AudioState a; a.play = true; a.engine = e; a.rpm = 0.1f; a.city = 0; a.x.valid = true; return a; };
    std::vector<Seg> segs;
    auto add = [&](std::string n, float d, std::function<void(float, AudioState &)> f, int radio = -2) { segs.push_back({n, d, f, radio}); };
    for (int e = 0; e < NE; e++) {
      std::string k = std::to_string(e);
      for (auto &p : RUN) { int id = ++phaseId; const Phase *pp = &p; add("run" + k + "_" + p.name, p.dur, [&, pp, id, e](float t, AudioState &a) { if (pp->shift && shiftMark < id) { shiftMark = id; shiftsN++; } a = phaseState(*pp, t, e, shiftsN); }); }
      add("slow" + k, 9.0f, [=](float t, AudioState &a) { a = base(e); a.rpm = 0.10f + 0.90f * t / 9; a.throttle = 1; a.speed = 30; });        // a slow pull: every crossover between loops, one at a time
      add("slowoff" + k, 6.0f, [=](float t, AudioState &a) { a = base(e); a.rpm = 1 - 0.9f * t / 6; a.throttle = 0; a.speed = 30; });
      add("idle" + k, 2.0f, [=](float, AudioState &a) { a = base(e); });
      add("hold" + k, 1.5f, [=](float, AudioState &a) { a = base(e); a.rpm = 0.5f; a.throttle = 0.6f; a.speed = 20; });
      add("pull" + k, 4.0f, [=](float t, AudioState &a) { a = base(e); a.rpm = 0.12f + 0.88f * t / 4; a.throttle = 1; a.speed = 10 + 10 * t; });
      add("limit" + k, 1.5f, [=](float, AudioState &a) { a = base(e); a.rpm = 1; a.throttle = 1; a.speed = 50; });
      add("lift" + k, 2.5f, [=](float t, AudioState &a) { a = base(e); a.rpm = 1 - 0.5f * t / 2.5f; a.throttle = 0; a.speed = 45; });
      add("part" + k, 2.6f, [=](float, AudioState &a) { a = base(e); a.rpm = 0.6f; a.throttle = 0.12f; });      // the same revs on a whiff of throttle...
      add("full" + k, 1.3f, [=](float, AudioState &a) { a = base(e); a.rpm = 0.6f; a.throttle = 1; });          // ...and wide open
      add("spool" + k, 1.6f, [=](float, AudioState &a) { a = base(e); a.rpm = 0.41f; a.throttle = 1; a.speed = 20; });        // a little boost at revs too low to crackle...
      add("bov" + k, 1.3f, [=](float, AudioState &a) { a = base(e); a.rpm = 0.41f; a.throttle = 0; a.speed = 20; });          // ...and a lift: the turbo's sound on its own
    }
    auto coast = [=](float sp) { AudioState a = base(1); a.rpm = 0.35f; a.throttle = 0.15f; a.speed = sp; return a; };
    add("coast", 1.5f, [=](float, AudioState &a) { a = coast(20); });
    add("squeal_lo", 1.5f, [=](float, AudioState &a) { a = coast(20); a.x.latR = 0.2f; a.x.latF = 0.12f; });
    add("squeal_hi", 1.5f, [=](float, AudioState &a) { a = coast(20); a.x.latR = 0.5f; a.x.latF = 0.3f; });
    add("dry10", 2.0f, [=](float, AudioState &a) { a = coast(10); });
    add("dry30", 2.0f, [=](float, AudioState &a) { a = coast(30); });
    add("dry55", 2.0f, [=](float, AudioState &a) { a = coast(55); });
    add("wet0", 2.5f, [=](float, AudioState &a) { a = coast(0); a.rain = 1; });
    add("wet30", 2.5f, [=](float, AudioState &a) { a = coast(30); a.rain = 1; });
    add("squeal_wet", 1.5f, [=](float, AudioState &a) { a = coast(20); a.rain = 1; a.x.latR = 0.5f; a.x.latF = 0.3f; });
    add("thumps", 2.0f, [&, coast](float t, AudioState &a) { a = coast(15); static const float at[3] = {0.3f, 0.9f, 1.5f}, pw[3] = {0.3f, 0.6f, 1.0f}; for (int k = 0; k < 3; k++) if (t >= at[k] && thumps <= k) { thumps = k + 1; } a.x.thumpPower = thumps ? pw[thumps - 1] : 0; });
    add("hits", 2.5f, [&, coast](float t, AudioState &a) { a = coast(15); static const float at[3] = {0.3f, 1.0f, 1.7f}, pw[3] = {0.15f, 0.5f, 1.0f}; for (int k = 0; k < 3; k++) if (t >= at[k] && hits <= k) { hits = k + 1; } a.x.hits = hits; a.x.hitPower = hits ? pw[hits - 1] : 0; });
    // other vehicles: one passing left to right at 14 m/s (4 m off at its nearest), a bus standing 8 m away, a scooter passing, somebody hooting
    auto passer = [=](int kind, float t, float dur) { AudioState a = base(1); a.play = false; a.x.hits = 6; AudioExt::Other &o = a.x.other[0]; o.id = 100 + kind; o.kind = kind; float xx = (t - dur / 2) * 14; o.dist = hypotf(xx, 4); o.pan = xx / o.dist; o.speed = 14; return a; };
    add("traf_none", 3.5f, [=](float, AudioState &a) { a = base(1); a.play = false; a.x.hits = 6; });
    add("traf_kei", 6.0f, [=](float t, AudioState &a) { a = passer(0, t, 6); });
    add("traf_gap1", 1.0f, [=](float, AudioState &a) { a = base(1); a.play = false; a.x.hits = 6; });
    add("traf_scooter", 6.0f, [=](float t, AudioState &a) { a = passer(11, t, 6); });
    add("traf_gap2", 1.0f, [=](float, AudioState &a) { a = base(1); a.play = false; a.x.hits = 6; });
    add("traf_bus", 3.0f, [=](float, AudioState &a) { a = base(1); a.play = false; a.x.hits = 6; AudioExt::Other &o = a.x.other[0]; o.id = 300; o.kind = 10; o.dist = 8; o.pan = -0.7f; o.speed = 0; });
    add("traf_horn", 4.0f, [=](float t, AudioState &a) { a = base(1); a.play = false; a.x.hits = 6; AudioExt::Other &o = a.x.other[0]; o.id = 300; o.kind = 10; o.dist = 8; o.pan = -0.7f; o.speed = 0; o.stall = 5; o.honk = true; });
    add("traf_gap3", 1.5f, [=](float, AudioState &a) { a = base(1); a.play = false; a.x.hits = 6; });
    add("menu_off", 2.0f, [=](float, AudioState &a) { a = base(1); a.rpm = 0.12f; a.x.hits = 6; });
    add("menu_on", 2.5f, [=](float, AudioState &a) { a = base(1); a.rpm = 0.12f; a.x.hits = 6; a.x.menu = true; });
    add("menu_back", 1.5f, [=](float, AudioState &a) { a = base(1); a.rpm = 0.12f; a.x.hits = 6; });
    auto echo = [&, base](float cover, float len, int idx) { return [&, base, cover, len, idx](float t, AudioState &a) { a = base(1); a.play = false; a.x.cover = cover; a.x.coverLen = len; if (t >= 0.8f && hits < 4 + idx) hits = 4 + idx; a.x.hits = hits; a.x.hitPower = 0.2f; }; };
    add("echo_open", 2.2f, echo(0, 0, 0));
    add("echo_bridge", 2.2f, echo(1, 0, 1));
    add("echo_tunnel", 3.5f, echo(1, 1, 2));
    auto cruise = [=](float cover) { AudioState a = base(1); a.rpm = 0.55f; a.throttle = 0.6f; a.speed = 25; a.x.cover = cover; a.x.coverLen = cover; a.x.hits = 6; return a; };
    add("tunnel_out", 2.5f, [=](float, AudioState &a) { a = cruise(0); });
    add("tunnel_in", 3.0f, [=](float, AudioState &a) { a = cruise(1); });
    add("tunnel_after", 2.0f, [=](float, AudioState &a) { a = cruise(0); });
    auto town = [=]() { AudioState a = base(1); a.play = false; a.x.hits = 6; return a; };
    add("amb_quiet", 2.5f, [=](float, AudioState &a) { a = town(); });
    add("amb_city", 5.0f, [=](float, AudioState &a) { a = town(); a.city = 1; });
    add("amb_piyo", 3.5f, [=](float, AudioState &a) { a = town(); a.x.piyo = 1; a.x.xingPan = -0.9f; });
    add("amb_kakko", 4.0f, [=](float, AudioState &a) { a = town(); a.x.kakko = 1; a.x.xingPan = 0.9f; });
    add("amb_gap1", 1.5f, [=](float, AudioState &a) { a = town(); });
    add("amb_store", 4.0f, [=](float, AudioState &a) { a = town(); a.x.store = 1; });
    add("amb_gap2", 2.5f, [=](float, AudioState &a) { a = town(); });
    add("amb_pachi", 4.0f, [=](float, AudioState &a) { a = town(); a.x.pachi = 1; });
    add("amb_gap3", 1.5f, [=](float, AudioState &a) { a = town(); });
    add("amb_rain", 3.5f, [=](float, AudioState &a) { a = town(); a.rain = 1; });
    add("amb_rain_cover", 3.5f, [=](float, AudioState &a) { a = town(); a.rain = 1; a.x.cover = 1; a.x.coverLen = 1; });
    add("amb_gap4", 1.5f, [=](float, AudioState &a) { a = town(); });
    auto parked = [=]() { AudioState a = base(1); a.x.hits = 6; return a; };
    add("radio_off", 2.5f, [=](float, AudioState &a) { a = parked(); }, -1);
    for (int s = 0; s < radioStations(); s++) add("radio" + std::to_string(s), 5.0f, [=](float, AudioState &a) { a = parked(); }, s);
    add("radio_paused", 1.5f, [=](float, AudioState &a) { a = parked(); });   // (rendered with master 0: everything, the music too, must stop)
    add("radio_end", 1.5f, [=](float, AudioState &a) { a = parked(); }, -1);
    for (auto &s : segs) {
      double t0 = now; int n = int(s.dur * 60);
      if (s.radio != -2) radioSet(s.radio);
      for (int i = 0; i < n; i++) { AudioState a; s.f(i / 60.f, a); a.x.thumps = thumps; a.x.hits = std::max(a.x.hits, hits); a.shifts = std::max(a.shifts, shiftsN); render(a, s.name == "radio_paused" ? 0.f : 1.f); }
      if (marks) fprintf(marks, "%s %.4f %.4f\n", s.name.c_str(), t0, now);
      if (s.radio >= 0) fprintf(stderr, "radio %d: %s | %s | %s\n", s.radio, radioName(s.radio), radioStyle(s.radio), radioNowPlaying());
    }
  }
  if (marks) fclose(marks);
  printf("synthesiser: %.1f s of sound rendered in %.2f s: %.2f %% of one core (%.1f microseconds per 512-sample block)\n", now, synthSec, 100 * synthSec / now, synthSec / now * 512 / 44100 * 1e6);
  bool ok = wav.write(path) && music.write(path + ".music.wav");
  printf("%s %s (%.1f s) and %s.music.wav, %s.txt\n", ok ? "wrote" : "FAILED to write", path.c_str(), now, path.c_str(), path.c_str());
  radioShutdown();
  return ok ? 0 : 1;
}
