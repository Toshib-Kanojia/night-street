// The synthesiser: every sound of the game except the radio's music is generated here, sample by sample, from AudioState.
// Plain C++ with no device behind it, so the same code plays live (audio.mm) and renders to a file for the tests.
#pragma once
#include "sim.h"
#include <atomic>

struct SynthState;
class Synth {
 public:
  explicit Synth(float sampleRate = 44100);
  ~Synth();
  void set(const AudioState &s, float master);   // call from the thread that calls block()
  void ui(int kind);                             // any thread: 0 menu tick, 1 start
  void block(float *L, float *R, int n);         // no allocation, no locks
  bool loadBank(const char *dir);                // the recorded car sounds (<dir>/cars.nsb); call before the first block(). False: the synthesised ones stay
  const char *bankInfo(char *buf, int n) const;  // one line for the log: what was loaded, how big, how long it took
  const char *engineName(int e) const;           // "rb26", ... (tests, file names)
  int engines() const;                           // how many engine characters AudioState::engine can choose from
  float engineRedline(int e, float *idle = nullptr, float *ppr = nullptr) const;   // rev/min at AudioState::rpm = 1 (tests)
  float *tapMusic = nullptr;                     // tests: when set, receives the music bus alone (mono, n samples per block)
 private:
  SynthState *d;
};
