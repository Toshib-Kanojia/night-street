// The sample bank: recordings of real cars, prepared by tools/soundbank.cpp into assets/audio/cars.nsb, and the players
// that turn them into a running engine, tyres, knocks and passing traffic. Included by audiosynth.cpp only (header-only so
// the Makefile's source list is untouched). Everything a player does per sample is allocation-free and lock-free; the bank
// is decoded once, when the synthesiser is created.
//
// An engine is a set of loops, each steady running at one engine speed, in two layers: on the throttle and off it. To play
// an engine speed the two loops either side of it are played together, each resampled by (wanted speed / its own speed),
// and mixed with equal-power weights; the throttle then mixes the two layers. That is the method racing games use.
#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace nsbank {
#pragma pack(push, 1)
struct FileHeader { char magic[4]; uint32_t version, nEngines, nSamples, dataBytes; };
struct FileEngine { char id[16], name[48]; float ppr, cycRev, idle, redline; uint32_t flags; float turbo, flutter, pad[5]; };
struct FileSample { char id[24]; uint8_t kind, engine, layer, pad; float rpm, fire, centroid, gainDb, seamStep, seamFlux; uint32_t frames, offset, bytes, rate; };
#pragma pack(pop)
enum { K_ENGINE = 0, K_LOOP = 1, K_SHOT = 2 };

struct Smp { const int16_t *p = nullptr; uint32_t n = 0; float rpm = 0, hz = 0; uint8_t kind = 0, engine = 255, layer = 0; char id[24] = {0}; };
struct Eng { char id[16] = {0}, name[48] = {0}; float ppr = 2, idle = 900, redline = 8000, turbo = 0, flutter = 0, maxOff = 0; std::vector<int> on, off; };

struct Bank {
  std::vector<int16_t> pcm; std::vector<Smp> smp; std::vector<Eng> eng; double loadMs = 0;
  bool ok() const { return !eng.empty(); }
  size_t bytes() const { return pcm.size() * 2; }
  int find(const char *id) const { for (size_t i = 0; i < smp.size(); i++) if (!strcmp(smp[i].id, id)) return int(i); return -1; }
  int engineIndex(const char *id) const { for (size_t i = 0; i < eng.size(); i++) if (!strcmp(eng[i].id, id)) return int(i); return -1; }
  bool load(const std::string &file) {
    auto t0 = std::chrono::steady_clock::now();
    FILE *f = fopen(file.c_str(), "rb"); if (!f) return false;
    FileHeader h; std::vector<FileEngine> fe; std::vector<FileSample> fs; std::vector<uint8_t> data;
    bool good = fread(&h, sizeof h, 1, f) == 1 && !memcmp(h.magic, "NSB1", 4) && h.version == 1 && h.nEngines < 256 && h.nSamples < 4096 && h.dataBytes < (64u << 20);
    if (good) { fe.resize(h.nEngines); fs.resize(h.nSamples); data.resize(h.dataBytes); good = (fe.empty() || fread(fe.data(), sizeof(FileEngine), fe.size(), f) == fe.size()) && (fs.empty() || fread(fs.data(), sizeof(FileSample), fs.size(), f) == fs.size()) && fread(data.data(), 1, data.size(), f) == data.size(); }
    fclose(f);
    if (!good) return false;
    size_t total = 0; for (auto &s : fs) { if (uint64_t(s.offset) + s.bytes > data.size() || s.frames == 0 || s.frames > s.bytes / 512 * 1017) return false; total += s.frames; }
    if (total > (40u << 20)) return false;                       // 80 MB of 16-bit sound at the very most
    pcm.assign(total, 0); smp.clear(); eng.clear();
    static const int STEP[89] = {7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};
    static const int IDX[16] = {-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8};
    size_t at = 0;
    for (auto &s : fs) {
      int16_t *out = &pcm[at]; uint32_t done = 0;
      for (uint32_t b = 0; b + 512 <= s.bytes && done < s.frames; b += 512) {   // IMA ADPCM, 1017 samples to a 512-byte block
        const uint8_t *blk = &data[s.offset + b]; int16_t p16; memcpy(&p16, blk, 2); int pred = p16, idx = std::min<int>(blk[2], 88);
        out[done++] = int16_t(pred);
        for (int i = 0; i < 1016 && done < s.frames; i++) {
          int code = (blk[4 + i / 2] >> ((i & 1) * 4)) & 15, step = STEP[idx], dq = step >> 3;
          if (code & 4) dq += step; if (code & 2) dq += step >> 1; if (code & 1) dq += step >> 2;
          pred = std::clamp(pred + (code & 8 ? -dq : dq), -32768, 32767); idx = std::clamp(idx + IDX[code], 0, 88);
          out[done++] = int16_t(pred);
        }
      }
      Smp m; m.p = out; m.n = s.frames; m.rpm = s.rpm; m.hz = s.fire; m.kind = s.kind; m.engine = s.engine; m.layer = s.layer; memcpy(m.id, s.id, sizeof m.id); m.id[sizeof m.id - 1] = 0;
      smp.push_back(m); at += s.frames;
    }
    for (auto &e : fe) { Eng g; memcpy(g.id, e.id, sizeof g.id); g.id[15] = 0; memcpy(g.name, e.name, sizeof g.name); g.name[47] = 0; g.ppr = e.ppr; g.idle = e.idle; g.redline = e.redline; g.turbo = e.turbo; g.flutter = e.flutter; eng.push_back(g); }
    for (size_t i = 0; i < smp.size(); i++) if (smp[i].kind == K_ENGINE && smp[i].engine < eng.size() && smp[i].rpm > 100) (smp[i].layer ? eng[smp[i].engine].off : eng[smp[i].engine].on).push_back(int(i));
    for (auto &e : eng) {
      auto byRpm = [&](int a, int b) { return smp[size_t(a)].rpm < smp[size_t(b)].rpm; };
      std::sort(e.on.begin(), e.on.end(), byRpm); std::sort(e.off.begin(), e.off.end(), byRpm);
      if (e.on.empty()) e.on = e.off;
      e.maxOff = e.off.empty() ? 0 : smp[size_t(e.off.back())].rpm;
    }
    eng.erase(std::remove_if(eng.begin(), eng.end(), [](const Eng &e) { return e.on.empty(); }), eng.end());
    loadMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return ok();
  }
};

// one playing loop: a position, a speed, a gain that glides to its target
struct LoopV { int s = -1; double pos = 0; float g = 0, gT = 0, rate = 1; };
inline float readLoop(const Smp &s, double &pos, float rate) {
  uint32_t i = uint32_t(pos); float f = float(pos - double(i));
  float a = s.p[i], b = s.p[i + 1 < s.n ? i + 1 : 0];
  pos += rate; if (pos >= double(s.n)) { pos -= double(s.n); if (pos >= double(s.n)) pos = 0; }
  return (a + (b - a) * f) * (1.f / 32768.f);
}

// one layer of an engine (or the engine of a passing car): up to three loops sounding, normally the two either side of the revs
struct Layer {
  LoopV v[3];
  void set(const Bank &B, const std::vector<int> &list, float rpm, float gain) {
    int a = -1, b = -1; float t = 0;
    if (!list.empty()) {
      size_t hi = 0; while (hi < list.size() && B.smp[size_t(list[hi])].rpm <= rpm) hi++;
      if (hi == 0) a = list[0];
      else if (hi == list.size()) a = list.back();
      else { a = list[hi - 1]; b = list[hi]; float ra = B.smp[size_t(a)].rpm, rb = B.smp[size_t(b)].rpm; t = logf(rpm / ra) / logf(rb / ra); }
    }
    float ga = cosf(t * 1.5707963f) * gain, gb = sinf(t * 1.5707963f) * gain;
    bool haveA = a < 0, haveB = b < 0;
    for (auto &q : v) { if (q.s >= 0 && q.s == a) { q.gT = ga; haveA = true; } else if (q.s >= 0 && q.s == b) { q.gT = gb; haveB = true; } else q.gT = 0; }
    auto take = [&](int s, float g) {   // the quietest loop that is not wanted gives up its place
      LoopV *best = nullptr; for (auto &q : v) if (q.s != a && (b < 0 || q.s != b) && (!best || q.g < best->g)) best = &q;
      if (best) { best->s = s; best->g = 0; best->gT = g; best->pos = 0; }
    };
    if (!haveA) take(a, ga);
    if (!haveB) take(b, gb);
    for (auto &q : v) if (q.s >= 0) q.rate = std::clamp(rpm / B.smp[size_t(q.s)].rpm, 0.4f, 2.5f);
  }
  inline float tick(const Bank &B, float kg, float wobble) {
    float o = 0;
    for (auto &q : v) { if (q.s < 0) continue; q.g += (q.gT - q.g) * kg; if (q.g < 1e-5f && q.gT <= 0) { q.g = 0; continue; } o += readLoop(B.smp[size_t(q.s)], q.pos, q.rate * wobble) * q.g; }
    return o;
  }
  void silence() { for (auto &q : v) { q.gT = 0; } }
};

// one-off sounds: a blow-off, a pop, a gear going in, a crash, a horn
struct Shot { int s = -1; double pos = 0; float rate = 1, gl = 0, gr = 0; };
struct Shots {
  Shot v[12];
  void fire(const Bank &B, int s, float gain, float rate, float pan = 0) {
    if (s < 0 || gain <= 0) return;
    Shot *best = &v[0]; for (auto &q : v) { if (q.s < 0) { best = &q; break; } if (q.pos / double(B.smp[size_t(q.s)].n) > best->pos / double(B.smp[size_t(best->s)].n)) best = &q; }   // a free one, or the one nearest its end
    best->s = s; best->pos = 0; best->rate = rate; best->gl = gain * std::min(1.f, 1 - pan); best->gr = gain * std::min(1.f, 1 + pan);
  }
  inline void tick(const Bank &B, float &l, float &r) {
    for (auto &q : v) {
      if (q.s < 0) continue;
      const Smp &m = B.smp[size_t(q.s)]; uint32_t i = uint32_t(q.pos); if (i + 1 >= m.n) { q.s = -1; continue; }
      float f = float(q.pos - double(i)), x = (float(m.p[i]) + float(m.p[i + 1] - m.p[i]) * f) * (1.f / 32768.f);
      l += x * q.gl; r += x * q.gr; q.pos += q.rate;
    }
  }
};

// a passing vehicle: one loop, its level, pitch, side and dullness set by where it is
struct TrafficV { int id = -1, s = -1; double pos = 0; float g = 0, gT = 0, rate = 1, pan = 0, panT = 0, lp = 0, lpA = 1, dist = 0, vr = 0, honkWait = 0; bool honkWas = false; };
}  // namespace nsbank
