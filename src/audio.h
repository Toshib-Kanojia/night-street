// Sound: the engine, turbo, exhaust, tyres, knocks, echo and the town are generated in code (audiosynth.cpp), driven by
// AudioState; the radio plays the music files in assets/music (audioradio.cpp).
#pragma once
#include "sim.h"
void audioStart();
void audioStop();                                      // before exit: the render thread must not outlive the synth
void audioUpdate(const AudioState &s, float master);   // master 0..1 (lower while paused)
void audioUi(int kind);                                // 0 menu tick, 1 start
void audioRadioStep(int dir);                          // next (+1) / previous (-1) station; one of the stops is "off"
const char *audioRadioToast(float *alpha, const char **sub);   // station name to show for a few seconds after a change (null = nothing); sub: what is playing
// NS_AUDIOTEST=script|drive|scene: render the sound offline to NS_AUDIOWAV (default audiotest.wav) and exit. See audio.mm.
int audioSelfTest(World *world, const Scene &scene);
