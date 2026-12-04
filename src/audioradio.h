// The car radio: stations are lists of music files (assets/music/stations.txt), decoded on a thread of their own into a
// ring buffer the mixer reads from. A station keeps "broadcasting" while you listen to another: tuning back joins it in progress.
#pragma once
void radioInit(const char *musicDir, bool offline);   // offline: no thread and no wall clock (tests); the caller pumps
void radioShutdown();
int radioStations();
int radioStation();                    // -1 = off
void radioSet(int station);            // main thread
const char *radioName(int station);    // "BAY FM 78.0"
const char *radioStyle(int station);   // "City funk"
const char *radioNowPlaying();         // "Title - Author" on the chosen station right now ("" if off); main thread
int radioRead(float *interleaved, int frames);   // audio thread: stereo frames delivered (0 while tuning or off); frames = 0 just keeps the handshake alive
unsigned radioSwitches();              // goes up at every change of station (the mixer plays the tuning noise)
unsigned radioUnderruns();             // how many times the mixer asked for music and the decoder had not kept up
void radioPump();                      // offline only: the decoder thread's work, inline
