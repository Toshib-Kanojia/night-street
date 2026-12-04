#include "audioradio.h"
#include <AudioToolbox/AudioToolbox.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {
struct Track { std::string file, title, author; float gain = 1; double dur = 0; };
struct Station { std::string name, style; std::vector<Track> tracks; double total = 0, offset = 0; };
const int RING = 32768;   // frames (0.74 s)
struct Radio {
  std::string dir; bool offline = false, ready = false;
  std::vector<Station> st;
  std::mutex mu;                               // guards durations / now-playing (main thread and decoder; never the audio thread)
  std::atomic<int> wantStation{-1}, wantGen{0}, haveGen{0}, ackGen{0};
  std::atomic<unsigned> switches{0}, underruns{0};
  std::atomic<size_t> rd{0}, wr{0};
  std::vector<float> ring = std::vector<float>(RING * 2);
  std::thread th; std::atomic<bool> quit{false};
  // decoder state
  ExtAudioFileRef file = nullptr; int curSt = -1, curTr = 0; float curGain = 1; bool scanned = false;
  std::vector<float> tmp = std::vector<float>(4096 * 2);
  std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
  double offClock = 40;                        // offline: a fixed moment in every station's programme
  std::string nowPlaying;
  double clock() const { return offline ? offClock : std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() + 40; }

  ExtAudioFileRef open(const std::string &path, double *dur, double *fileRate) {
    CFURLRef url = CFURLCreateFromFileSystemRepresentation(nullptr, (const UInt8 *)path.c_str(), CFIndex(path.size()), false);
    ExtAudioFileRef f = nullptr;
    OSStatus e = url ? ExtAudioFileOpenURL(url, &f) : -1;
    if (url) CFRelease(url);
    if (e != noErr || !f) return nullptr;
    AudioStreamBasicDescription in{}; UInt32 sz = sizeof in;
    ExtAudioFileGetProperty(f, kExtAudioFileProperty_FileDataFormat, &sz, &in);
    SInt64 frames = 0; sz = sizeof frames;
    ExtAudioFileGetProperty(f, kExtAudioFileProperty_FileLengthFrames, &sz, &frames);
    if (dur) *dur = in.mSampleRate > 0 ? double(frames) / in.mSampleRate : 0;
    if (fileRate) *fileRate = in.mSampleRate;
    AudioStreamBasicDescription out{};
    out.mSampleRate = 44100; out.mFormatID = kAudioFormatLinearPCM; out.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    out.mChannelsPerFrame = 2; out.mBitsPerChannel = 32; out.mBytesPerFrame = 8; out.mFramesPerPacket = 1; out.mBytesPerPacket = 8;
    if (ExtAudioFileSetProperty(f, kExtAudioFileProperty_ClientDataFormat, sizeof out, &out) != noErr) { ExtAudioFileDispose(f); return nullptr; }
    return f;
  }
  void scan() {   // every track's length, so that a station's programme can be placed against the clock
    for (auto &s : st) {
      double total = 0;
      for (auto &t : s.tracks) { double d = 0; ExtAudioFileRef f = open(dir + "/" + t.file, &d, nullptr); if (f) ExtAudioFileDispose(f); else fprintf(stderr, "radio: cannot read %s\n", t.file.c_str()); std::lock_guard<std::mutex> g(mu); t.dur = d; total += d; }
      std::lock_guard<std::mutex> g(mu); s.total = total;
    }
    scanned = true;
  }
  // which track a station is on at a moment of the clock, and how far into it
  bool locate(const Station &s, double now, int &tr, double &pos) const {
    if (s.total <= 1) return false;
    double p = fmod(now + s.offset, s.total);
    for (size_t i = 0; i < s.tracks.size(); i++) { if (p < s.tracks[i].dur) { tr = int(i); pos = p; return true; } p -= s.tracks[i].dur; }
    tr = 0; pos = 0; return true;
  }
  void openTrack(int tr, double pos) {
    if (file) { ExtAudioFileDispose(file); file = nullptr; }
    const Station &s = st[size_t(curSt)];
    for (size_t tries = 0; tries < s.tracks.size() && !file; tries++) {
      curTr = int((size_t(tr) + tries) % s.tracks.size());
      const Track &t = s.tracks[size_t(curTr)];
      double rate = 44100;
      file = open(dir + "/" + t.file, nullptr, &rate);
      if (file && pos > 0.05 && tries == 0) ExtAudioFileSeek(file, SInt64(pos * rate));
      curGain = t.gain; pos = 0;
    }
  }
  void pump() {
    if (!scanned) scan();
    int want = wantGen.load();
    if (want != haveGen.load()) {
      if (ackGen.load() != want) return;                 // the mixer has not yet let go of the old station's buffer
      rd.store(0); wr.store(0);
      if (file) { ExtAudioFileDispose(file); file = nullptr; }
      curSt = wantStation.load();
      if (curSt >= 0 && curSt < int(st.size())) { int tr = 0; double pos = 0; if (locate(st[size_t(curSt)], clock(), tr, pos)) openTrack(tr, pos); } else curSt = -1;
      fill();
      haveGen.store(want);
      return;
    }
    fill();
  }
  void fill() {
    if (!file || curSt < 0) return;
    for (int guard = 0; guard < 64; guard++) {
      size_t w = wr.load(std::memory_order_relaxed), r = rd.load(std::memory_order_acquire);
      size_t space = RING - (w - r);
      if (space < 2048) return;
      UInt32 n = UInt32(std::min<size_t>(space, 4096));
      AudioBufferList abl; abl.mNumberBuffers = 1; abl.mBuffers[0].mNumberChannels = 2; abl.mBuffers[0].mDataByteSize = n * 8; abl.mBuffers[0].mData = tmp.data();
      OSStatus e = ExtAudioFileRead(file, &n, &abl);
      if (e != noErr || n == 0) {                        // end of the track: the next one on the list
        openTrack(curTr + 1, 0);
        if (!file) return;
        continue;
      }
      for (UInt32 i = 0; i < n; i++) { size_t k = ((w + i) & (RING - 1)) * 2; ring[k] = tmp[i * 2] * curGain; ring[k + 1] = tmp[i * 2 + 1] * curGain; }
      wr.store(w + n, std::memory_order_release);
    }
  }
};
Radio *gR = nullptr;
std::string trim(const std::string &s) { size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n"); return a == std::string::npos ? "" : s.substr(a, b - a + 1); }
}  // namespace

void radioInit(const char *musicDir, bool offline) {
  if (gR) return;
  Radio *R = new Radio; R->dir = musicDir; R->offline = offline;
  if (FILE *f = fopen((R->dir + "/stations.txt").c_str(), "r")) {
    char line[1024];
    while (fgets(line, sizeof line, f)) {
      std::string s = trim(line);
      if (s.empty() || s[0] == '#') continue;
      std::vector<std::string> p; size_t a = 0;
      for (;;) { size_t b = s.find('|', a); p.push_back(trim(s.substr(a, b == std::string::npos ? b : b - a))); if (b == std::string::npos) break; a = b + 1; }
      if (p[0] == "station" && p.size() >= 2) { Station st; st.name = p[1]; st.style = p.size() > 2 ? p[2] : ""; st.offset = 61.0 * double(R->st.size()); R->st.push_back(st); }
      else if (p[0] == "track" && p.size() >= 2 && !R->st.empty()) { Track t; t.file = p[1]; t.title = p.size() > 2 ? p[2] : p[1]; t.author = p.size() > 3 ? p[3] : ""; t.gain = p.size() > 4 ? float(atof(p[4].c_str())) : 1.f; if (!(t.gain > 0 && t.gain < 4)) t.gain = 1; R->st.back().tracks.push_back(t); }
    }
    fclose(f);
  }
  for (size_t i = 0; i < R->st.size();) { if (R->st[i].tracks.empty()) R->st.erase(R->st.begin() + long(i)); else i++; }
  gR = R;
  if (!offline) R->th = std::thread([R] { while (!R->quit.load()) { R->pump(); std::this_thread::sleep_for(std::chrono::milliseconds(R->wantGen.load() != R->haveGen.load() ? 2 : 12)); } });
  else R->scan();
}
void radioShutdown() {
  if (!gR) return;
  gR->quit.store(true); if (gR->th.joinable()) gR->th.join();
  if (gR->file) ExtAudioFileDispose(gR->file);
  Radio *R = gR; gR = nullptr; delete R;
}
int radioStations() { return gR ? int(gR->st.size()) : 0; }
int radioStation() { return gR ? gR->wantStation.load() : -1; }
void radioSet(int station) {
  if (!gR) return;
  if (station < -1 || station >= int(gR->st.size())) station = -1;
  if (station == gR->wantStation.load()) return;
  gR->wantStation.store(station); gR->wantGen.fetch_add(1); gR->switches.fetch_add(1);
}
const char *radioName(int s) { return gR && s >= 0 && s < int(gR->st.size()) ? gR->st[size_t(s)].name.c_str() : ""; }
const char *radioStyle(int s) { return gR && s >= 0 && s < int(gR->st.size()) ? gR->st[size_t(s)].style.c_str() : ""; }
const char *radioNowPlaying() {
  if (!gR) return "";
  int s = gR->wantStation.load();
  std::lock_guard<std::mutex> g(gR->mu);
  gR->nowPlaying.clear();
  if (s >= 0 && s < int(gR->st.size())) { int tr = 0; double pos = 0; if (gR->locate(gR->st[size_t(s)], gR->clock(), tr, pos)) { const Track &t = gR->st[size_t(s)].tracks[size_t(tr)]; gR->nowPlaying = t.title + (t.author.empty() ? "" : "  -  " + t.author); } }
  return gR->nowPlaying.c_str();
}
unsigned radioSwitches() { return gR ? gR->switches.load() : 0; }
int radioRead(float *out, int frames) {
  if (!gR) return 0;
  int g = gR->wantGen.load();
  gR->ackGen.store(g);
  if (gR->haveGen.load() != g || frames <= 0) return 0;
  size_t r = gR->rd.load(std::memory_order_relaxed), w = gR->wr.load(std::memory_order_acquire);
  int n = int(std::min<size_t>(size_t(frames), w - r));
  for (int i = 0; i < n; i++) { size_t k = ((r + size_t(i)) & (RING - 1)) * 2; out[i * 2] = gR->ring[k]; out[i * 2 + 1] = gR->ring[k + 1]; }
  gR->rd.store(r + size_t(n), std::memory_order_release);
  if (n < frames && gR->wantStation.load() >= 0) gR->underruns.fetch_add(1);
  if (gR->offline) gR->offClock += n / 44100.0;
  return n;
}
unsigned radioUnderruns() { return gR ? gR->underruns.load() : 0; }
void radioPump() { if (gR && gR->offline) gR->pump(); }
