// soundbank: turns recordings of real cars (assets/audio_src) into the sample bank the game plays (assets/audio/cars.nsb).
//
//   clang++ -std=c++20 -O2 tools/soundbank.cpp -o build/soundbank
//   build/soundbank scan <audio file> [ppr] [t0 t1]     what is in a recording: the revs over time, steady stretches, sweeps
//   build/soundbank build tools/soundbank.txt assets/audio_src assets/audio      the bank (cars.nsb) and its listing (cars.txt)
//
// Plain C++; decoding of mp3 / flac / wav / m4a is left to macOS's afconvert. What it does for an engine loop:
//   1. follows the firing frequency through the stretch (a harmonic comb on the spectrum, joined up through time);
//   2. "flattens" it: the stretch is resampled so that the firing frequency is constant, which turns a piece of a pull
//      (or a slightly wandering hold) into steady running at one engine speed;
//   3. cuts a loop a whole number of engine cycles long, its ends chosen by correlation and blended over a few cycles,
//      so that it neither clicks nor beats; measures its true engine speed, level, brightness and the seam;
//   4. sets the loudness, and packs everything as IMA ADPCM (4 bits a sample) with a table the game reads.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

static const float SR = 44100, PI = 3.14159265358979f;
typedef std::vector<float> Buf;

// ---------------------------------------------------------------------------------------------------------- files
static bool readWav(const std::string &path, Buf &out) {
  FILE *f = fopen(path.c_str(), "rb"); if (!f) return false;
  std::vector<uint8_t> d; uint8_t tmp[65536]; size_t n;
  while ((n = fread(tmp, 1, sizeof tmp, f)) > 0) d.insert(d.end(), tmp, tmp + n);
  fclose(f);
  if (d.size() < 44 || memcmp(d.data(), "RIFF", 4)) return false;
  size_t p = 12; int ch = 1, bits = 16;
  while (p + 8 <= d.size()) {
    uint32_t len; memcpy(&len, &d[p + 4], 4);
    if (!memcmp(&d[p], "fmt ", 4)) { uint16_t c, b; memcpy(&c, &d[p + 10], 2); memcpy(&b, &d[p + 22], 2); ch = c; bits = b; }
    if (!memcmp(&d[p], "data", 4)) {
      size_t bytes = std::min<size_t>(len, d.size() - p - 8), frames = bytes / size_t(ch * bits / 8);
      out.resize(frames);
      for (size_t i = 0; i < frames; i++) { float s = 0; for (int c = 0; c < ch; c++) { int16_t v; memcpy(&v, &d[p + 8 + (i * size_t(ch) + size_t(c)) * 2], 2); s += v; } out[i] = s / (32768.f * float(ch)); }
      return true;
    }
    p += 8 + len + (len & 1);
  }
  return false;
}
static std::string shq(const std::string &s) { std::string o = "'"; for (char c : s) { if (c == '\'') o += "'\\''"; else o += c; } return o + "'"; }
static bool loadAudio(const std::string &path, Buf &out) {
  char tmp[] = "/tmp/soundbankXXXXXX.wav"; int fd = mkstemps(tmp, 4); if (fd < 0) return false; close(fd);
  std::string cmd = "afconvert -f WAVE -d LEI16@44100 " + shq(path) + " " + shq(tmp) + " >/dev/null 2>&1";   // (channels are mixed down here: afconvert's own -c 1 drops one)
  bool ok = system(cmd.c_str()) == 0 && readWav(tmp, out);
  unlink(tmp);
  return ok;
}
static void writeWav(const std::string &path, const Buf &x) {
  FILE *f = fopen(path.c_str(), "wb"); if (!f) return;
  uint32_t bytes = uint32_t(x.size() * 2), u32; uint16_t u16;
  fwrite("RIFF", 1, 4, f); u32 = 36 + bytes; fwrite(&u32, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f);
  u32 = 16; fwrite(&u32, 4, 1, f); u16 = 1; fwrite(&u16, 2, 1, f); fwrite(&u16, 2, 1, f);
  u32 = 44100; fwrite(&u32, 4, 1, f); u32 = 88200; fwrite(&u32, 4, 1, f); u16 = 2; fwrite(&u16, 2, 1, f); u16 = 16; fwrite(&u16, 2, 1, f);
  fwrite("data", 1, 4, f); fwrite(&bytes, 4, 1, f);
  for (float v : x) { int16_t s = int16_t(lrintf(std::max(-1.f, std::min(1.f, v)) * 32767)); fwrite(&s, 2, 1, f); }
  fclose(f);
}

// ------------------------------------------------------------------------------------------------------------ dsp
static void fft(std::vector<std::complex<float>> &x) {
  size_t n = x.size();
  for (size_t i = 1, j = 0; i < n; i++) { size_t bit = n >> 1; for (; j & bit; bit >>= 1) j ^= bit; j ^= bit; if (i < j) std::swap(x[i], x[j]); }
  for (size_t m = 2; m <= n; m <<= 1) {
    std::complex<float> wm = std::polar(1.f, -2 * PI / float(m));
    for (size_t s = 0; s < n; s += m) { std::complex<float> w = 1; for (size_t k = 0; k < m / 2; k++) { auto t = w * x[s + k + m / 2], u = x[s + k]; x[s + k] = u + t; x[s + k + m / 2] = u - t; w *= wm; } }
  }
}
static float rmsOf(const float *x, size_t n) { double s = 0; for (size_t i = 0; i < n; i++) s += double(x[i]) * x[i]; return n ? float(sqrt(s / double(n))) : 0; }
static float dB(float v) { return 20 * log10f(std::max(v, 1e-9f)); }
static float median(std::vector<float> v) { if (v.empty()) return 0; std::nth_element(v.begin(), v.begin() + long(v.size() / 2), v.end()); return v[v.size() / 2]; }
// 4-point Hermite read at a fractional position
static inline float readAt(const Buf &x, double p) {
  long i = long(floor(p)); float t = float(p - double(i));
  auto at = [&](long k) { return k < 0 || k >= long(x.size()) ? 0.f : x[size_t(k)]; };
  float a = at(i - 1), b = at(i), c = at(i + 1), d = at(i + 2);
  float c1 = 0.5f * (c - a), c2 = a - 2.5f * b + 2 * c - 0.5f * d, c3 = 0.5f * (d - a) + 1.5f * (b - c);
  return ((c3 * t + c2) * t + c1) * t + b;
}
static Buf highpass(const Buf &x, float f) {   // two one-poles: takes out rumble and DC
  Buf y(x.size()); float a = 1 - expf(-2 * PI * f / SR), l1 = 0, l2 = 0;
  for (size_t i = 0; i < x.size(); i++) { l1 += (x[i] - l1) * a; float h = x[i] - l1; l2 += (h - l2) * a; y[i] = h - l2; }
  return y;
}
static float centroidOf(const Buf &x) {
  size_t N = 8192; if (x.size() < N) return 0;
  std::vector<double> acc(N / 2, 0); int cnt = 0;
  for (size_t s = 0; s + N <= x.size() && cnt < 12; s += std::max<size_t>(N / 2, (x.size() - N) / 11 + 1), cnt++) {
    std::vector<std::complex<float>> X(N); for (size_t i = 0; i < N; i++) X[i] = x[s + i] * (0.5f - 0.5f * cosf(2 * PI * float(i) / float(N)));
    fft(X); for (size_t k = 0; k < N / 2; k++) acc[k] += std::norm(X[k]);
  }
  double a = 0, b = 0; for (size_t k = size_t(40 * N / SR); k < size_t(12000 * N / SR); k++) { a += acc[k] * double(k) * SR / double(N); b += acc[k]; }
  return b > 0 ? float(a / b) : 0;
}

// ---- the firing frequency through time ----
struct Track {
  float hop = 0;                 // seconds between frames
  std::vector<float> f, harm, lev, alt;   // firing frequency (Hz), how much of the low spectrum sits on its harmonics (0..1), level (dB), runner-up frequency
  float at(double t) const { if (f.empty()) return 0; double p = t / hop - 0.5; long i = long(floor(p)); float u = float(p - double(i)); long a = std::clamp<long>(i, 0, long(f.size()) - 1), b = std::clamp<long>(i + 1, 0, long(f.size()) - 1); return f[size_t(a)] * (1 - u) + f[size_t(b)] * u; }
};
static const int DEC = 4, TN = 2048, TPAD = 8192, THOP = 256;
static Track trackFiring(const Buf &x, float fmin, float fmax) {
  // down to 11 kHz
  static std::vector<float> fir;
  if (fir.empty()) { int M = 63; fir.resize(size_t(M)); float s = 0; for (int i = 0; i < M; i++) { float t = float(i - M / 2), c = 0.21f; float v = (t == 0 ? 2 * c : sinf(2 * PI * c * t) / (PI * t)) * (0.54f - 0.46f * cosf(2 * PI * float(i) / float(M - 1))); fir[size_t(i)] = v; s += v; } for (auto &v : fir) v /= s; }
  Buf d(x.size() / DEC);
  for (size_t i = 0; i < d.size(); i++) { float s = 0; long c = long(i) * DEC; for (int k = 0; k < 63; k++) { long j = c + k - 31; if (j >= 0 && j < long(x.size())) s += x[size_t(j)] * fir[size_t(k)]; } d[i] = s; }
  const float dsr = SR / DEC, df = dsr / TPAD;
  std::vector<float> cand; for (float f = fmin; f <= fmax; f *= 1.004f) cand.push_back(f);
  size_t C = cand.size(), F = d.size() > size_t(TN) ? (d.size() - TN) / THOP + 1 : 0;
  Track tr; tr.hop = float(THOP) / dsr; tr.f.resize(F); tr.harm.resize(F); tr.lev.resize(F); tr.alt.resize(F);
  std::vector<float> score(F * C), harmAll(F * C);
  std::vector<std::complex<float>> X(TPAD); std::vector<float> A(TPAD / 2), P(TPAD / 2);
  for (size_t fr = 0; fr < F; fr++) {
    for (int i = 0; i < TPAD; i++) X[size_t(i)] = i < TN ? d[fr * THOP + size_t(i)] * (0.5f - 0.5f * cosf(2 * PI * float(i) / float(TN))) : 0.f;
    fft(X);
    double tot = 0;
    for (int k = 0; k < TPAD / 2; k++) { P[size_t(k)] = std::norm(X[size_t(k)]); A[size_t(k)] = powf(P[size_t(k)], 0.25f); }
    tr.lev[fr] = dB(rmsOf(&d[fr * THOP], TN));
    std::vector<double> cum(TPAD / 2 + 1, 0); for (int k = 0; k < TPAD / 2; k++) cum[size_t(k) + 1] = cum[size_t(k)] + P[size_t(k)];
    (void)tot;
    for (size_t c = 0; c < C; c++) {
      float f = cand[c], s = 0, wsum = 0; double hp = 0;
      int kmax = std::min(8, int(dsr * 0.45f / f));
      for (int k = 1; k <= kmax; k++) {
        float b = float(k) * f / df; int bi = int(b); float u = b - float(bi), w = 1.f / sqrtf(float(k));
        s += (A[size_t(bi)] * (1 - u) + A[size_t(bi) + 1] * u) * w; wsum += w;
        int half = std::max(2, int(float(k) * f * 0.03f / df)); hp += cum[size_t(std::min(TPAD / 2, bi + half + 1))] - cum[size_t(std::max(0, bi - half))];
      }
      // the same comb shifted half a tooth: what an octave-low guess would find between the real harmonics
      float between = 0; for (int k = 1; k <= kmax; k++) { float b = (float(k) - 0.5f) * f / df; int bi = int(b); between += A[size_t(bi)] / sqrtf(float(k)); }
      score[fr * C + c] = (s - 0.35f * between) / wsum;
      double span = cum[size_t(std::min(TPAD / 2, int(float(kmax) * f * 1.03f / df) + 1))] - cum[size_t(std::max(0, int(f * 0.5f / df)))];
      harmAll[fr * C + c] = span > 0 ? float(hp / span) : 0;
    }
    float mx = 1e-9f; for (size_t c = 0; c < C; c++) mx = std::max(mx, score[fr * C + c]);
    for (size_t c = 0; c < C; c++) score[fr * C + c] /= mx;
  }
  // join the frames up: the best path, where moving costs (an octave slip costs more than it can gain)
  if (!F) return tr;
  const int REACH = 48; const float MOVE = 0.9f;   // cost per unit of |ln(f ratio)|; one step of the grid is 0.004
  std::vector<float> best(C), next(C); std::vector<int> back(F * C);
  for (size_t c = 0; c < C; c++) best[c] = score[c];
  for (size_t fr = 1; fr < F; fr++) {
    size_t gbest = size_t(std::max_element(best.begin(), best.end()) - best.begin());
    for (size_t c = 0; c < C; c++) {
      float bv = best[gbest] - 0.6f; int bi = int(gbest);   // a jump from anywhere, at a price
      for (int o = -REACH; o <= REACH; o++) { long j = long(c) + o; if (j < 0 || j >= long(C)) continue; float v = best[size_t(j)] - MOVE * 0.004f * float(abs(o)); if (v > bv) { bv = v; bi = int(j); } }
      next[c] = bv + score[fr * C + c]; back[fr * C + c] = bi;
    }
    best.swap(next);
  }
  size_t c = size_t(std::max_element(best.begin(), best.end()) - best.begin());
  for (size_t fr = F; fr-- > 0;) {
    tr.f[fr] = cand[c]; tr.harm[fr] = harmAll[fr * C + c];
    // refine between grid points on the comb score
    if (c > 0 && c + 1 < C) { float a = score[fr * C + c - 1], b = score[fr * C + c], e = score[fr * C + c + 1], den = a - 2 * b + e; if (den < 0) { float o = 0.5f * (a - e) / den; tr.f[fr] = cand[c] * powf(1.004f, std::clamp(o, -1.f, 1.f)); } }
    // the strongest rival an octave or a fifth away (so a wrong branch can be spotted)
    float rv = 0, rf = 0; for (size_t k = 0; k < C; k++) { float r = cand[k] / cand[c]; if (r > 0.8f && r < 1.25f) continue; if (score[fr * C + k] > rv) { rv = score[fr * C + k]; rf = cand[k]; } }
    tr.alt[fr] = rf;
    if (fr) c = size_t(back[fr * C + c]);
  }
  return tr;
}
// exact firing frequency of a (steady) buffer near a guess: the comb again, on a long window
static float firingOf(const Buf &x, float guess, float range = 0.06f) {
  size_t N = 1; while (N * 2 <= std::min<size_t>(x.size(), 65536)) N *= 2;
  if (N < 4096) return guess;
  size_t PADN = N * 4; std::vector<std::complex<float>> X(PADN);
  size_t off = (x.size() - N) / 2;
  for (size_t i = 0; i < N; i++) X[i] = x[off + i] * (0.5f - 0.5f * cosf(2 * PI * float(i) / float(N)));
  fft(X);
  float df = SR / float(PADN), bf = guess, bs = -1;
  for (float f = guess * (1 - range); f <= guess * (1 + range); f *= 1.0005f) {
    float s = 0; for (int k = 1; k <= 6; k++) { size_t b = size_t(float(k) * f / df + 0.5f); if (b + 1 < PADN / 2) s += sqrtf(std::abs(X[b])) / sqrtf(float(k)); }
    if (s > bs) { bs = s; bf = f; }
  }
  return bf;
}

// ---- loops ----
struct Made { Buf pcm; float fire = 0, rpm = 0, corr = 0, seamStep = 0, seamFlux = 0, cen = 0, gainDb = 0, drift = 0; int cycles = 0; bool ok = false; std::string why; };
// seam checks on a finished loop: the step across the wrap against the steps inside, and the change in short-time spectrum
static void seamMeasure(Made &m) {
  const Buf &x = m.pcm; size_t n = x.size(); if (n < 4096) return;
  std::vector<float> steps(n - 1); for (size_t i = 0; i + 1 < n; i++) steps[i] = fabsf(x[i + 1] - x[i]);
  std::vector<float> s2 = steps; size_t q = size_t(double(s2.size()) * 0.999); std::nth_element(s2.begin(), s2.begin() + long(q), s2.end());
  m.seamStep = fabsf(x[0] - x[n - 1]) / std::max(1e-6f, s2[q]);
  // spectral flux between consecutive 1024-frames (hop 256) going round the loop; the frames that straddle the seam against the median
  const size_t N = 1024, H = 256; std::vector<std::vector<float>> mags; std::vector<std::complex<float>> X(N);
  for (size_t s = 0; s < n; s += H) { for (size_t i = 0; i < N; i++) X[i] = x[(s + i) % n] * (0.5f - 0.5f * cosf(2 * PI * float(i) / float(N))); fft(X); std::vector<float> mg(N / 2); for (size_t k = 0; k < N / 2; k++) mg[k] = std::abs(X[k]); mags.push_back(mg); }
  std::vector<float> flux; for (size_t i = 0; i < mags.size(); i++) { const auto &a = mags[i], &b = mags[(i + 1) % mags.size()]; float d = 0, e = 0; for (size_t k = 0; k < N / 2; k++) { d += (a[k] - b[k]) * (a[k] - b[k]); e += a[k] * a[k] + b[k] * b[k]; } flux.push_back(sqrtf(d / std::max(1e-12f, e))); }
  float med = median(flux), seam = 0; size_t F = flux.size(); for (size_t i = F - N / H - 1; i < F; i++) seam = std::max(seam, flux[i % F]);
  m.seamFlux = seam / std::max(1e-6f, med);
}
static void setLevel(Buf &x, float targetDb, float *gainDb) {
  float r = rmsOf(x.data(), x.size()), pk = 0; for (float v : x) pk = std::max(pk, fabsf(v));
  float g = powf(10, targetDb / 20) / std::max(1e-6f, r); if (pk * g > 0.97f) g = 0.97f / pk;
  for (auto &v : x) v *= g;
  if (gainDb) *gainDb = dB(g);
}
// tilt a loop's spectrum (highs against lows about a pivot) until its centroid is near the target: neighbouring loops cut from
// different recordings then cross-fade without the tone lurching
static float tiltTo(Buf &x, float target) {
  float c = centroidOf(x), total = 0; if (c <= 0 || target <= 0) return 0;
  for (int it = 0; it < 3; it++) {
    float ratio = target / c; if (fabsf(logf(ratio)) < 0.12f || (ratio > 1 && total >= 8)) break;   // (brightening lifts the recording's noise with it: 8 dB at most)
    float gdb = std::clamp(9 * log2f(ratio), -7.f, std::max(0.f, 8.f - total)), G = powf(10, gdb / 20), fc = sqrtf(c * target), a = 1 - expf(-2 * PI * fc / SR), lp = 0;
    for (size_t i = x.size() > 8192 ? x.size() - 8192 : 0; i < x.size(); i++) lp += (x[i] - lp) * a;   // (the loop is a circle: the filter comes round into its start already settled)
    for (auto &v : x) { lp += (v - lp) * a; v = lp + (v - lp) * G; }
    total += gdb; c = centroidOf(x);
  }
  return total;
}
// seg: a stretch of recording (with spare either side: pre samples before the useful part). ppr: firing pulses a revolution.
// rpmWant > 0: flatten to exactly that; otherwise to the stretch's own median. maxSec: longest loop wanted.
static Made makeEngineLoop(const Buf &src, double t0, double t1, const Track &tr, float ppr, float rpmWant, float maxSec, float cycRev) {
  Made m;
  // the firing frequency over the stretch, smoothed
  std::vector<float> fs; for (double t = t0; t < t1; t += tr.hop) fs.push_back(tr.at(t));
  if (fs.size() < 4) { m.why = "too short"; return m; }
  float fmed = median(fs), ftar = rpmWant > 0 ? rpmWant / 60 * ppr : fmed;
  float lo = *std::min_element(fs.begin(), fs.end()), hi = *std::max_element(fs.begin(), fs.end()); m.drift = hi / lo - 1;
  // flatten: read the source at a speed that makes the firing frequency ftar everywhere
  Buf y; double p = t0 * SR, pend = t1 * SR; y.reserve(size_t((t1 - t0) * SR * 1.3));
  const float ref = rpmWant > 0 ? ftar : fmed;   // (a frame where the follower slipped an octave must not warp the sound: such frames are read as they are)
  while (p < pend) { y.push_back(readAt(src, p)); float f = tr.at(p / SR); if (fabsf(f / ref - 1) > 0.2f) f = ref; p += double(ftar / f); }
  { float l2 = 1e9f, h2 = 0; for (float f : fs) if (fabsf(f / ref - 1) <= 0.2f) { l2 = std::min(l2, f); h2 = std::max(h2, f); } if (h2 > 0) m.drift = h2 / l2 - 1; }
  y = highpass(y, 22);
  float fire = firingOf(y, ftar, 0.15f);
  if (fabsf(fire / ftar - 1) > 0.08f) { char w[96]; snprintf(w, sizeof w, "the stretch measures %.0f rev/min, not the %.0f it was taken for", fire / ppr * 60, ftar / ppr * 60); m.why = w; return m; }
  double Tc = double(SR) / fire * double(ppr) * double(cycRev);   // samples in one engine cycle (two turns of a four-stroke)
  size_t n = y.size();
  double X = std::min(std::max(2 * Tc, 0.030 * SR), 0.12 * SR);                        // blend length
  if (double(n) < 4 * Tc + X) { m.why = "under four engine cycles of material"; return m; }
  int cyc = int(std::min((double(n) - X - 8) / Tc, double(maxSec) * SR / Tc));
  size_t W = size_t(std::max(2 * Tc, 1024.0));
  // choose the start (after the blend's worth of lead-in) and the end a whole number of cycles later, by correlation
  double bestC = -2; size_t bs = 0, be = 0; int bcyc = cyc;
  for (int cy = cyc; cy >= std::max(4, cyc - 3); cy--) {
    double L = double(cy) * Tc;
    size_t s0 = size_t(X) + 1, s1 = size_t(double(n) - L - 2);
    if (s1 <= s0) continue;
    size_t stepS = std::max<size_t>(1, (s1 - s0) / 24);
    for (size_t s = s0; s <= s1; s += stepS) {
      // (windows run backwards from s and from e: the material that leads into each)
      size_t ec = size_t(double(s) + L); int R = int(std::max(4.0, Tc * 0.02));
      double ea = 0; for (size_t i = 0; i < W && i < s; i++) ea += double(y[s - 1 - i]) * y[s - 1 - i];
      for (int o = -R; o <= R; o++) {
        size_t e = size_t(long(ec) + o); if (e >= n || e < W) continue;
        double ab = 0, eb = 0; size_t wn = std::min(W, s);
        for (size_t i = 0; i < wn; i++) { ab += double(y[s - 1 - i]) * y[e - 1 - i]; eb += double(y[e - 1 - i]) * y[e - 1 - i]; }
        double c = ab / sqrt(std::max(1e-20, ea * eb));
        if (c > bestC) { bestC = c; bs = s; be = e; bcyc = cy; }
      }
    }
    if (bestC > 0.9) break;
  }
  if (bestC < -1) { m.why = "no loop found"; return m; }
  size_t L = be - bs, Xn = std::min(size_t(X), bs);
  if (double(L) < 0.15 * SR) { m.why = "under 0.15 s: too little to be more than a buzz"; return m; }
  m.pcm.assign(y.begin() + long(bs), y.begin() + long(be));
  for (size_t i = 0; i < Xn; i++) {   // the last Xn samples turn into the material that leads into the start
    float t = float(i + 1) / float(Xn + 1), a = cosf(t * PI / 2), b = sinf(t * PI / 2);
    if (bestC > 0.5) { float k = 1 / sqrtf(a * a + b * b + 2 * a * b * float(bestC)); a *= k; b *= k; }   // keep the level through the blend whatever the match
    m.pcm[L - Xn + i] = y[be - Xn + i] * a + y[bs - Xn + i] * b;
  }
  {   // even out swells inside the loop (a gust, a passing reflection): they would come round again and again as a throb
    size_t H = size_t(std::max(2 * Tc, 0.06 * SR)), nb = std::max<size_t>(1, L / H); std::vector<float> ev(nb);
    for (size_t b2 = 0; b2 < nb; b2++) { size_t a0 = b2 * L / nb, a1 = (b2 + 1) * L / nb; ev[b2] = rmsOf(&m.pcm[a0], a1 - a0); }
    float md = median(ev);
    if (nb >= 3 && md > 1e-6f) for (size_t i = 0; i < L; i++) { float p2 = float(i) * float(nb) / float(L) - 0.5f; long k = long(floorf(p2)); float u = p2 - float(k); float e0 = ev[size_t((k + long(nb)) % long(nb))], e1 = ev[size_t((k + 1 + long(nb)) % long(nb))]; m.pcm[i] *= std::clamp(powf(md / std::max(1e-6f, e0 * (1 - u) + e1 * u), 0.85f), 0.5f, 2.f); }
  }
  setLevel(m.pcm, -17, &m.gainDb);
  m.fire = float(double(bcyc) / double(L) * SR * double(ppr) * double(cycRev));   // by construction: a whole number of cycles in the loop
  float chk = firingOf(m.pcm, m.fire); if (fabsf(chk / m.fire - 1) < 0.03f) m.fire = 0.5f * (m.fire + chk);
  m.rpm = m.fire / ppr * 60; m.corr = float(bestC); m.cycles = bcyc; m.cen = centroidOf(m.pcm); m.ok = true;
  seamMeasure(m);
  return m;
}
// a loop of something with no pitch to respect (tyres, road, wind, a horn): ends matched by correlation, a long equal-power blend
static Made makeLoop(const Buf &src, double t0, double t1, float blendSec, float levelDb) {
  Made m; long a = long(t0 * SR), b = std::min(long(t1 * SR), long(src.size())); if (b - a < long(0.3f * SR)) { m.why = "too short"; return m; }
  Buf y(src.begin() + a, src.begin() + b); y = highpass(y, 25);
  size_t n = y.size(), X = std::min(size_t(blendSec * SR), n / 3), W = 2048;
  size_t s = X, e = n; double bestC = -2;
  for (size_t ec = n - 4096 > s + W ? n - 4096 : n; ec <= n; ec++) { double ab = 0, ea = 0, eb = 0; for (size_t i = 0; i < W; i++) { ab += double(y[s - 1 - i]) * y[ec - 1 - i]; ea += double(y[s - 1 - i]) * y[s - 1 - i]; eb += double(y[ec - 1 - i]) * y[ec - 1 - i]; } double c = ab / sqrt(std::max(1e-20, ea * eb)); if (c > bestC) { bestC = c; e = ec; } }
  size_t L = e - s; m.pcm.assign(y.begin() + long(s), y.begin() + long(e));
  for (size_t i = 0; i < X; i++) { float t = float(i + 1) / float(X + 1); m.pcm[L - X + i] = y[e - X + i] * cosf(t * PI / 2) + y[s - X + i] * sinf(t * PI / 2); }
  // even out slow swells so the loop does not pulse: divide by a 0.4 s level envelope, gently
  { size_t H = size_t(0.2f * SR); std::vector<float> ev; for (size_t i = 0; i < L; i += H) ev.push_back(rmsOf(&m.pcm[i], std::min(H, L - i))); float md = median(ev); if (md > 1e-5f && ev.size() > 2) for (size_t i = 0; i < L; i++) { float p = float(i) / float(H) - 0.5f; long k = long(floorf(p)); float u = p - float(k); float e0 = ev[size_t((k + long(ev.size())) % long(ev.size()))], e1 = ev[size_t((k + 1 + long(ev.size())) % long(ev.size()))]; float g = md / std::max(md * 0.4f, e0 * (1 - u) + e1 * u); m.pcm[i] *= powf(g, 0.7f); } }
  setLevel(m.pcm, levelDb, &m.gainDb); m.corr = float(bestC); m.cen = centroidOf(m.pcm); m.ok = true; seamMeasure(m);
  return m;
}
static Made makeShot(const Buf &src, double t0, double t1, float peak, float fadeSec = 0.03f) {
  Made m; long a = long(t0 * SR), b = std::min(long(t1 * SR), long(src.size())); if (b - a < 64) { m.why = "too short"; return m; }
  m.pcm.assign(src.begin() + a, src.begin() + b); m.pcm = highpass(m.pcm, 25);
  size_t n = m.pcm.size(), fi = std::min<size_t>(64, n / 4), fo = std::min<size_t>(size_t(fadeSec * SR), n - fi - 1);
  for (size_t i = 0; i < fi; i++) m.pcm[i] *= float(i) / float(fi);
  for (size_t i = 0; i < fo; i++) { float u = float(i) / float(fo); m.pcm[n - 1 - i] *= fadeSec > 0.05f ? u * u : u; }
  float pk = 0; for (float v : m.pcm) pk = std::max(pk, fabsf(v)); float g = peak / std::max(1e-5f, pk); for (auto &v : m.pcm) v *= g;
  m.gainDb = dB(g); m.cen = centroidOf(m.pcm); m.ok = true;
  return m;
}

// ---- IMA ADPCM, mono, blocks of 1017 samples in 512 bytes (4-byte header: first sample, step index) ----
static const int IMA_STEP[89] = {7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};
static const int IMA_IDX[16] = {-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8};
static const int BLK = 512, BLKS = (BLK - 4) * 2 + 1;
static std::vector<uint8_t> imaEncode(const Buf &x) {
  std::vector<uint8_t> out; int idx = 0;
  for (size_t p = 0; p < x.size(); p += BLKS) {
    auto S = [&](size_t i) { return i < x.size() ? int(lrintf(std::clamp(x[i], -1.f, 1.f) * 32767)) : 0; };
    int pred = S(p); uint8_t blk[BLK]; memset(blk, 0, sizeof blk);
    // start each block with a step that suits it
    { int d = abs(S(p + 1) - pred); idx = 0; while (idx < 88 && IMA_STEP[idx] < d) idx++; }
    int16_t p16 = int16_t(pred); memcpy(blk, &p16, 2); blk[2] = uint8_t(idx);
    for (int i = 0; i < BLKS - 1; i++) {
      int step = IMA_STEP[idx], diff = S(p + 1 + size_t(i)) - pred, code = 0;
      if (diff < 0) { code = 8; diff = -diff; }
      int dq = step >> 3; if (diff >= step) { code |= 4; diff -= step; dq += step; } if (diff >= step >> 1) { code |= 2; diff -= step >> 1; dq += step >> 1; } if (diff >= step >> 2) { code |= 1; dq += step >> 2; }
      pred = std::clamp(pred + (code & 8 ? -dq : dq), -32768, 32767); idx = std::clamp(idx + IMA_IDX[code], 0, 88);
      blk[4 + i / 2] |= uint8_t(code << ((i & 1) * 4));
    }
    out.insert(out.end(), blk, blk + BLK);
  }
  return out;
}

// ------------------------------------------------------------------------------------------------------- the bank
#pragma pack(push, 1)
struct BankHeader { char magic[4]; uint32_t version, nEngines, nSamples, dataBytes; };
struct BankEngine { char id[16], name[48]; float ppr, cycRev, idle, redline; uint32_t flags; float turbo, flutter, pad[5]; };
struct BankSample { char id[24]; uint8_t kind, engine, layer, pad; float rpm, fire, centroid, gainDb, seamStep, seamFlux; uint32_t frames, offset, bytes, rate; };
#pragma pack(pop)
enum { K_ENGINE = 0, K_LOOP = 1, K_SHOT = 2 };

static std::map<std::string, Buf> gCache; static std::map<std::string, Track> gTracks;
static const Buf &source(const std::string &root, const std::string &rel) {
  auto it = gCache.find(rel); if (it != gCache.end()) return it->second;
  Buf b; if (!loadAudio(root + "/" + rel, b)) { fprintf(stderr, "soundbank: cannot read %s/%s\n", root.c_str(), rel.c_str()); exit(1); }
  return gCache[rel] = std::move(b);
}
static const Track &trackOf(const std::string &root, const std::string &rel, float ppr, float fmul) {
  std::string key = rel + "#" + std::to_string(ppr) + "#" + std::to_string(fmul);
  auto it = gTracks.find(key); if (it != gTracks.end()) return it->second;
  // (the search range is in engine speed: 450..10500 rev/min; fmul shifts it for a recording whose strongest comb is not the firing frequency)
  return gTracks[key] = trackFiring(source(root, rel), 450 / 60.f * ppr * fmul, 10500 / 60.f * ppr * fmul);
}

static int scan(int argc, char **argv) {
  Buf x; if (!loadAudio(argv[2], x)) { fprintf(stderr, "cannot read %s\n", argv[2]); return 1; }
  float ppr = argc > 3 ? float(atof(argv[3])) : 2; double w0 = argc > 5 ? atof(argv[4]) : 0, w1 = argc > 5 ? atof(argv[5]) : 1e9;
  float fmul = argc > 6 ? float(atof(argv[6])) : 1;
  Track tr = trackFiring(x, 450 / 60.f * ppr * fmul, 10500 / 60.f * ppr * fmul);
  printf("%s: %.1f s, level %.1f dB RMS, peak %.2f; ppr %.1f\n", argv[2], double(x.size()) / SR, dB(rmsOf(x.data(), x.size())), *std::max_element(x.begin(), x.end()), ppr);
  size_t F = tr.f.size(); auto rpm = [&](size_t i) { return tr.f[i] / ppr / fmul * 60; };
  if (argc > 5) {   // a close look: every 4th frame
    for (size_t i = size_t(w0 / tr.hop); i < F && double(i) * tr.hop < w1; i += 4) printf("  %7.2f s  %5.0f rpm  (%5.1f Hz, rival %5.1f)  harm %.2f  %5.1f dB\n", double(i) * tr.hop, rpm(i), tr.f[i], tr.alt[i], tr.harm[i], tr.lev[i]);
    return 0;
  }
  // stretches: steady (within 4 % for 0.4 s or more) grouped by engine speed, and the longest sweeps
  struct St { double a, b; float r0, r1, harm, lev; };
  std::vector<St> steady, sweeps;
  size_t i = 0; const size_t minN = size_t(0.4f / tr.hop);
  while (i < F) {
    size_t j = i; float lo = tr.f[i], hi = tr.f[i];
    while (j + 1 < F) { float v = tr.f[j + 1]; float l2 = std::min(lo, v), h2 = std::max(hi, v); if (h2 / l2 > 1.04f) break; lo = l2; hi = h2; j++; }
    if (j - i >= minN) {
      std::vector<float> hv(tr.harm.begin() + long(i), tr.harm.begin() + long(j)), lv(tr.lev.begin() + long(i), tr.lev.begin() + long(j));
      float r = (lo + hi) / 2 / ppr / fmul * 60; steady.push_back({double(i) * tr.hop, double(j) * tr.hop, r, r, median(hv), median(lv)});
      i = j + 1; continue;
    }
    size_t k = i; int dir = 0;
    while (k + 6 < F) { float r = tr.f[k + 5] / tr.f[k]; int d = r > 1.008f ? 1 : r < 0.992f ? -1 : 0; if (d == 0 || (dir && d != dir) || r > 1.6f || r < 0.62f) break; dir = d; k++; }
    if (dir && k - i >= size_t(0.35f / tr.hop) && (tr.f[k] / tr.f[i] > 1.2f || tr.f[k] / tr.f[i] < 0.83f)) {
      std::vector<float> hv(tr.harm.begin() + long(i), tr.harm.begin() + long(k)), lv(tr.lev.begin() + long(i), tr.lev.begin() + long(k));
      sweeps.push_back({double(i) * tr.hop, double(k) * tr.hop, rpm(i), rpm(k), median(hv), median(lv)});
      i = k + 1; continue;
    }
    i++;
  }
  printf("steady running by engine speed (total, then the longest stretches: start-end s, harmonicity, level):\n");
  for (int band = 500; band < 10500; band += 500) {
    std::vector<St> in; double tot = 0; for (auto &q : steady) if (q.r0 >= float(band) && q.r0 < float(band + 500)) { in.push_back(q); tot += q.b - q.a; }
    if (in.empty()) continue;
    std::sort(in.begin(), in.end(), [](const St &x, const St &y) { return (x.b - x.a) * x.harm > (y.b - y.a) * y.harm; });
    printf("  %5d-%5d: %5.1f s |", band, band + 500, tot);
    for (size_t q = 0; q < in.size() && q < 4; q++) printf(" %.2f-%.2f (%.0f rpm, h %.2f, %.0f dB)", in[q].a, in[q].b, in[q].r0, in[q].harm, in[q].lev);
    printf("\n");
  }
  std::sort(sweeps.begin(), sweeps.end(), [](const St &x, const St &y) { return fabs(log(x.r1 / x.r0)) * sqrt(x.b - x.a) > fabs(log(y.r1 / y.r0)) * sqrt(y.b - y.a); });
  printf("sweeps (widest first):\n");
  for (size_t q = 0; q < sweeps.size() && q < 14; q++) printf("  %s %7.2f-%7.2f s (%.1f s) %5.0f -> %5.0f rpm  h %.2f  %.0f dB\n", sweeps[q].r1 > sweeps[q].r0 ? "rise" : "fall", sweeps[q].a, sweeps[q].b, sweeps[q].b - sweeps[q].a, sweeps[q].r0, sweeps[q].r1, sweeps[q].harm, sweeps[q].lev);
  if (getenv("SB_TIMELINE")) {
  // and a coarse timeline
  printf("timeline (1 s):\n");
  for (size_t s = 0; s < F; s += size_t(1 / tr.hop)) { size_t e = std::min(F, s + size_t(1 / tr.hop)); std::vector<float> fv, hv, lv; for (size_t q = s; q < e; q++) { fv.push_back(rpm(q)); hv.push_back(tr.harm[q]); lv.push_back(tr.lev[q]); } printf("  %4.0f s %5.0f rpm (%5.0f..%5.0f) harm %.2f %5.1f dB\n", double(s) * tr.hop, median(fv), *std::min_element(fv.begin(), fv.end()), *std::max_element(fv.begin(), fv.end()), median(hv), median(lv)); }
  }
  return 0;
}

static int build(int argc, char **argv) {
  if (argc < 5) { fprintf(stderr, "usage: soundbank build <recipe> <source dir> <out dir> [audition dir]\n"); return 1; }
  std::string root = argv[3], outDir = argv[4], audDir = argc > 5 ? argv[5] : "";
  FILE *rf = fopen(argv[2], "r"); if (!rf) { fprintf(stderr, "cannot read %s\n", argv[2]); return 1; }
  std::vector<BankEngine> engines; std::vector<BankSample> samples; std::vector<uint8_t> data; std::vector<std::string> from;
  std::string src; float fmul = 1; char line[1024]; int ln = 0, bad = 0; size_t pcmBytes = 0;
  FILE *txt = fopen((outDir + "/cars.txt").c_str(), "w"); if (!txt) { fprintf(stderr, "cannot write to %s\n", outDir.c_str()); return 1; }
  fprintf(txt, "# written by tools/soundbank.cpp from tools/soundbank.txt: what is in cars.nsb\n");
  auto put = [&](const std::string &id, int kind, int layer, Made &m, const std::string &what) {
    BankSample s; memset(&s, 0, sizeof s); snprintf(s.id, sizeof s.id, "%s", id.c_str());
    s.kind = uint8_t(kind); s.engine = uint8_t(kind == K_ENGINE ? engines.size() - 1 : 255); s.layer = uint8_t(layer);
    s.rpm = m.rpm; s.fire = m.fire; s.centroid = m.cen; s.gainDb = m.gainDb; s.seamStep = m.seamStep; s.seamFlux = m.seamFlux; s.frames = uint32_t(m.pcm.size()); s.rate = 44100;
    auto enc = imaEncode(m.pcm); s.offset = uint32_t(data.size()); s.bytes = uint32_t(enc.size()); data.insert(data.end(), enc.begin(), enc.end()); pcmBytes += m.pcm.size() * 2;
    samples.push_back(s); from.push_back(what);
    if (!audDir.empty()) writeWav(audDir + "/" + (kind == K_ENGINE ? std::string(engines.back().id) + "_" : std::string()) + id + ".wav", m.pcm);
  };
  struct Pend { std::string id, cmd, src, rep; Made m; };
  std::vector<Pend> pend;
  auto flush = [&]() {   // an engine's loops are finished together: their tone is evened out along a trend of brightness against revs
    for (int layer = 0; layer < 2; layer++) {
      std::vector<Pend *> L; for (auto &q : pend) if ((q.cmd == "on") == (layer == 0)) L.push_back(&q);
      if (L.empty()) continue;
      float slope = 0.5f;
      if (L.size() >= 3) { std::vector<float> sl; for (size_t i = 0; i < L.size(); i++) for (size_t j = i + 1; j < L.size(); j++) if (fabsf(logf(L[j]->m.rpm / L[i]->m.rpm)) > 0.15f && L[i]->m.cen > 0 && L[j]->m.cen > 0) sl.push_back(logf(L[j]->m.cen / L[i]->m.cen) / logf(L[j]->m.rpm / L[i]->m.rpm)); if (!sl.empty()) slope = std::clamp(median(sl), 0.25f, 0.9f); }
      std::vector<float> ic; for (auto *q : L) if (q->m.cen > 0) ic.push_back(logf(q->m.cen) - slope * logf(q->m.rpm));
      float icpt = median(ic);
      for (auto *q : L) {
        float target = expf(icpt + slope * logf(q->m.rpm)), tilt = 0, before = q->m.cen;
        if (q->m.cen > 0 && fabsf(logf(q->m.cen / target)) > 0.10f) { tilt = tiltTo(q->m.pcm, target); float g2; setLevel(q->m.pcm, -17, &g2); q->m.gainDb += g2; q->m.cen = centroidOf(q->m.pcm); seamMeasure(q->m); }
        char rep[640]; snprintf(rep, sizeof rep, "%s  centroid %.0f Hz (%.0f as recorded, tilt %+.0f dB)  seam: match %.2f, step %.2f x the loop's own 99.9th-percentile step, flux %.2f x median", q->rep.c_str(), q->m.cen, before, tilt, q->m.corr, q->m.seamStep, q->m.seamFlux);
        printf("%s\n", rep); fprintf(txt, "%s\n", rep);
        put(q->id, K_ENGINE, layer, q->m, q->src);
      }
    }
    pend.clear();
  };
  while (fgets(line, sizeof line, rf)) {
    ln++; if (char *h = strchr(line, '#')) *h = 0;
    std::istringstream is(line); std::string cmd; if (!(is >> cmd)) continue;
    auto opt = [&](std::istringstream &s, std::map<std::string, std::string> &kv) { std::string w; while (s >> w) { size_t e = w.find('='); if (e != std::string::npos) kv[w.substr(0, e)] = w.substr(e + 1); } };
    if (cmd == "engine" || cmd == "loop" || cmd == "shot") flush();
    if (cmd == "engine") {
      BankEngine e; memset(&e, 0, sizeof e); std::string id; is >> id; std::map<std::string, std::string> kv; opt(is, kv);
      snprintf(e.id, sizeof e.id, "%s", id.c_str()); std::string nm = kv["name"]; std::replace(nm.begin(), nm.end(), '_', ' '); snprintf(e.name, sizeof e.name, "%s", nm.c_str());
      e.ppr = kv.count("ppr") ? float(atof(kv["ppr"].c_str())) : 2; e.cycRev = kv.count("cyc") ? float(atof(kv["cyc"].c_str())) : 2; e.idle = float(atof(kv["idle"].c_str())); e.redline = float(atof(kv["redline"].c_str()));
      e.turbo = float(atof(kv["turbo"].c_str())); e.flutter = float(atof(kv["flutter"].c_str())); e.flags = uint32_t(atoi(kv["flags"].c_str()));
      engines.push_back(e);
      fprintf(txt, "\nengine %zu %s \"%s\": %.1f firing pulses a turn, idle %.0f, redline %.0f rev/min\n", engines.size() - 1, e.id, e.name, e.ppr, e.idle, e.redline);
      printf("engine %s\n", e.id);
    } else if (cmd == "src") { is >> src; std::map<std::string, std::string> kv; opt(is, kv); fmul = kv.count("fmul") ? float(atof(kv["fmul"].c_str())) : 1; }
    else if (cmd == "on" || cmd == "off") {
      if (engines.empty() || src.empty()) { fprintf(stderr, "line %d: no engine / src\n", ln); bad++; continue; }
      double t0, t1; is >> t0 >> t1; std::map<std::string, std::string> kv; { std::istringstream rest(line); opt(rest, kv); }
      const BankEngine &E = engines.back(); const Buf &x = source(root, src); const Track &tr = trackOf(root, src, E.ppr, fmul);
      // fmul: this recording's comb sits on fmul x the firing frequency; work in its terms and convert at the end
      Track t2 = tr; if (fmul != 1) for (auto &f : t2.f) f /= fmul;
      std::vector<float> wants; if (kv.count("rpm")) { std::stringstream ss(kv["rpm"]); std::string w; while (std::getline(ss, w, ',')) wants.push_back(float(atof(w.c_str()))); } else wants.push_back(0);
      float band = kv.count("band") ? float(atof(kv["band"].c_str())) : 0.10f, maxSec = kv.count("max") ? float(atof(kv["max"].c_str())) : 2.5f;
      for (float want : wants) {
        double a = t0, b = t1;
        if (want > 0 && wants.size() > 1) {   // from a sweep: the longest run inside the stretch that stays within the band of this speed
          float ft = want / 60 * E.ppr; double ba = 0, bb = 0, ca = -1;
          for (double t = t0; t <= t1 + 1e-6; t += t2.hop) { bool in = t < t1 && fabsf(t2.at(t) / ft - 1) < band; if (in && ca < 0) ca = t; if (!in && ca >= 0) { if (t - ca > bb - ba) { ba = ca; bb = t; } ca = -1; } }
          a = ba; b = bb;
          if (b - a < 0.05) { printf("  %-3s %5.0f: the sweep %.2f-%.2f s never passes through it\n", cmd.c_str(), want, t0, t1); fprintf(txt, "  (%s %.0f: not in %s %.2f-%.2f)\n", cmd.c_str(), want, src.c_str(), t0, t1); continue; }
        }
        Made m = makeEngineLoop(x, a, b, t2, E.ppr, want, maxSec, E.cycRev);
        if (!m.ok) { printf("  %-3s %5.0f %s %.2f-%.2f: SKIPPED (%s)\n", cmd.c_str(), want, src.c_str(), a, b, m.why.c_str()); fprintf(txt, "  (%s %.0f from %s %.2f-%.2f skipped: %s)\n", cmd.c_str(), want, src.c_str(), a, b, m.why.c_str()); continue; }
        char id[24]; snprintf(id, sizeof id, "%s%04.0f", cmd.c_str(), m.rpm);
        char rep[512]; snprintf(rep, sizeof rep, "  %-3s %5.0f rev/min (firing %.1f Hz)  %.2f s, %d cycles  from %s %.2f-%.2f s (drift %.0f %% flattened)", cmd.c_str(), m.rpm, m.fire, double(m.pcm.size()) / SR, m.cycles, src.c_str(), a, b, m.drift * 100);
        pend.push_back({id, cmd, src, rep, m});
      }
    } else if (cmd == "loop" || cmd == "shot") {
      std::string id, rel; double t0, t1; is >> id >> rel >> t0 >> t1; std::map<std::string, std::string> kv; { std::istringstream rest(line); opt(rest, kv); }
      const Buf &x = source(root, rel);
      Made m = cmd == "loop" ? makeLoop(x, t0, t1, kv.count("blend") ? float(atof(kv["blend"].c_str())) : 0.25f, kv.count("level") ? float(atof(kv["level"].c_str())) : -20.f) : makeShot(x, t0, t1, kv.count("peak") ? float(atof(kv["peak"].c_str())) : 0.8f, kv.count("fade") ? float(atof(kv["fade"].c_str())) : 0.03f);
      if (!m.ok) { printf("  %s %s: SKIPPED (%s)\n", cmd.c_str(), id.c_str(), m.why.c_str()); bad++; continue; }
      if (kv.count("hz")) m.fire = float(atof(kv["hz"].c_str()));   // a pitch the player may want to know (a horn's note, a squeal's howl)
      put(id, cmd == "loop" ? K_LOOP : K_SHOT, 0, m, rel);
      char rep[512]; snprintf(rep, sizeof rep, "%s %-14s %.2f s  from %s %.2f-%.2f s  gain %+.1f dB  centroid %.0f Hz%s", cmd.c_str(), id.c_str(), double(m.pcm.size()) / SR, rel.c_str(), t0, t1, m.gainDb, m.cen, cmd == "loop" ? (std::string("  seam: match ") + std::to_string(m.corr).substr(0, 4) + ", step " + std::to_string(m.seamStep).substr(0, 4) + ", flux " + std::to_string(m.seamFlux).substr(0, 4)).c_str() : "");
      printf("%s\n", rep); fprintf(txt, "%s\n", rep);
    } else { fprintf(stderr, "line %d: what is '%s'?\n", ln, cmd.c_str()); bad++; }
  }
  fclose(rf);
  flush();
  BankHeader h; memcpy(h.magic, "NSB1", 4); h.version = 1; h.nEngines = uint32_t(engines.size()); h.nSamples = uint32_t(samples.size()); h.dataBytes = uint32_t(data.size());
  FILE *o = fopen((outDir + "/cars.nsb").c_str(), "wb"); if (!o) { fprintf(stderr, "cannot write %s/cars.nsb\n", outDir.c_str()); return 1; }
  fwrite(&h, sizeof h, 1, o); fwrite(engines.data(), sizeof(BankEngine), engines.size(), o); fwrite(samples.data(), sizeof(BankSample), samples.size(), o); fwrite(data.data(), 1, data.size(), o); fclose(o);
  double secs = double(pcmBytes) / 2 / SR;
  fprintf(txt, "\n%zu engines, %zu samples, %.1f s of sound: %.2f MB on disk (IMA ADPCM), %.1f MB in memory (16-bit)\n", engines.size(), samples.size(), secs, double(data.size() + sizeof h) / 1e6, double(pcmBytes) / 1e6);
  fclose(txt);
  printf("%zu engines, %zu samples, %.1f s: %.2f MB on disk, %.1f MB decoded; %d problems\n", engines.size(), samples.size(), secs, double(data.size()) / 1e6, double(pcmBytes) / 1e6, bad);
  return bad ? 2 : 0;
}

// where the sound is in a file: stretches louder than (peak - drop dB), with their level and brightness
static int envScan(int argc, char **argv) {
  Buf x; if (!loadAudio(argv[2], x)) { fprintf(stderr, "cannot read %s\n", argv[2]); return 1; }
  float drop = argc > 3 ? float(atof(argv[3])) : 18; size_t H = size_t(0.02f * SR); std::vector<float> e;
  for (size_t i = 0; i + H <= x.size(); i += H) e.push_back(dB(rmsOf(&x[i], H)));
  float pk = *std::max_element(e.begin(), e.end());
  printf("%s: %.1f s, loudest 20 ms %.1f dB, overall %.1f dB\n", argv[2], double(x.size()) / SR, pk, dB(rmsOf(x.data(), x.size())));
  size_t i = 0; int shown = 0;
  while (i < e.size() && shown < 40) {
    if (e[i] < pk - drop) { i++; continue; }
    size_t j = i, quiet = 0; float mx = e[i]; while (j + 1 < e.size() && quiet < 8) { j++; if (e[j] < pk - drop) quiet++; else { quiet = 0; mx = std::max(mx, e[j]); } }
    size_t end = j - quiet; Buf seg(x.begin() + long(i * H), x.begin() + long(std::min(x.size(), (end + 1) * H)));
    printf("  %7.2f - %7.2f s (%5.2f s) peak %.1f dB, mean %.1f dB, centroid %.0f Hz\n", double(i) * 0.02, double(end + 1) * 0.02, double(end + 1 - i) * 0.02, mx, dB(rmsOf(seg.data(), seg.size())), centroidOf(seg));
    shown++; i = j + 1;
  }
  return 0;
}

int main(int argc, char **argv) {
  if (argc >= 3 && !strcmp(argv[1], "env")) return envScan(argc, argv);
  if (argc >= 3 && !strcmp(argv[1], "scan")) return scan(argc, argv);
  if (argc >= 3 && !strcmp(argv[1], "build")) return build(argc, argv);
  fprintf(stderr, "usage: soundbank scan <file> [pulses per rev] [t0 t1 [fmul]]\n       soundbank build <recipe> <source dir> <out dir> [audition dir]\n");
  return 1;
}
