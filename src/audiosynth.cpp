#include "audiosynth.h"
#include "audioradio.h"
#include "audiobank.h"
#include "traffic.h"
#include <string>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace {
const float TAU = 6.2831853f, PI = 3.14159265f;
struct Rng {
  uint32_t s = 0x9e3779b9u;
  uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
  float n() { return float(int32_t(next())) * (1.f / 2147483648.f); }   // -1..1
  float u() { return float(next() >> 8) * (1.f / 16777216.f); }         // 0..1
};
struct OnePole { float y = 0; float lp(float x, float a) { y += (x - y) * a; return y; } };
// state-variable filter (Chamberlin). w = 2 sin(pi f / sr), computed at control rate; d = 1 / Q
struct SVF {
  float lo = 0, bd = 0;
  float bp(float x, float w, float d) { lo += w * bd; float hi = x - lo - d * bd; bd += w * hi; return bd; }
  float lpf(float x, float w, float d) { lo += w * bd; float hi = x - lo - d * bd; bd += w * hi; return lo; }
};
inline float sat(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
inline float smooth(float a, float b, float v) { float t = sat((v - a) / (b - a)); return t * t * (3 - 2 * t); }
float gSin[2049]; bool gSinInit = false;
inline float fsin(float ph) {   // ph in turns, any value >= 0
  ph -= float(int(ph)); float f = ph * 2048.f; int i = int(f); f -= float(i);
  return gSin[i] + (gSin[i + 1] - gSin[i]) * f;
}
inline float softclip(float x) { float a = fabsf(x); if (a < 0.75f) return x; float y = 0.75f + 0.24f * tanhf((a - 0.75f) * 4.f); return x < 0 ? -y : y; }

// ---- the four engines ----
struct EngineSpec {
  float idle, redline;            // rev/min
  int pulses; float cycleRevs;    // exhaust pulses per engine cycle, and crank turns per cycle
  float uneven[6];                // how each cylinder's pulse differs from the average (what gives an engine its beat)
  float rough, sharp;             // how much of that shows; how short and hard each pulse is (buzz)
  float formF[3], formQ[3], formG[3];   // the pipes: fixed resonances the pulse train sweeps through
  float lpBase, lpRpm, lpThr;     // how far the throttle and the revs open the tone (Hz)
  float sub, intake, crackle;     // low throb, induction roar, how much it spits on the overrun
  float turbo, turboLag, whF0, whF1, flutter;   // boost: loudness, lag (s), whistle range (Hz), 1 = compressor flutter .. 0 = a clean blow-off whoosh
  float gain;
};
const EngineSpec ENGINES[4] = {
    // 0: twin-rotor rotary (RX-7). Two hard pulses a turn, revs to 9000: a high, hollow, buzzing note with a lumpy idle.
    {900, 9000, 2, 1, {0.24f, -0.24f, 0, 0, 0, 0}, 1.0f, 10.5f, {720, 1750, 3500}, {3.0f, 4.0f, 4.0f}, {0.75f, 0.95f, 0.80f}, 950, 5200, 4600, 0.05f, 0.50f, 1.6f, 0.70f, 0.45f, 3200, 7000, 0.2f, 0.92f},
    // 1: 2.6 straight six, twin turbo (Skyline GT-R). Six even pulses: smooth, with a metallic rasp at the top.
    {950, 8000, 6, 2, {0.05f, -0.04f, 0.03f, -0.05f, 0.04f, -0.03f}, 0.5f, 5.5f, {450, 1250, 2700}, {3.0f, 3.5f, 4.0f}, {0.90f, 0.70f, 0.45f}, 700, 3800, 3600, 0.12f, 0.40f, 0.85f, 0.80f, 0.50f, 3000, 6500, 0.5f, 1.0f},
    // 2: 3.0 straight six, one big turbo (Supra). Deeper and lazier, a long whistle and a fluttering lift-off.
    {780, 7000, 6, 2, {0.08f, -0.06f, 0.05f, -0.08f, 0.06f, -0.05f}, 0.6f, 4.2f, {300, 820, 1900}, {3.0f, 3.0f, 3.5f}, {1.00f, 0.70f, 0.50f}, 550, 3000, 3400, 0.25f, 0.45f, 1.0f, 1.00f, 0.85f, 2200, 5200, 1.0f, 1.05f},
    // 3: 2.0 turbo four (Lancer Evo). Four pulses: gruff and hard-edged, a quick turbo with a sharp blow-off.
    {900, 7600, 4, 2, {0.12f, -0.10f, 0.08f, -0.10f, 0, 0}, 0.8f, 7.0f, {380, 1050, 2300}, {2.5f, 3.0f, 3.5f}, {0.90f, 0.85f, 0.60f}, 750, 3600, 4200, 0.18f, 0.55f, 1.2f, 1.20f, 0.40f, 3600, 8000, 0.15f, 1.0f},
};
struct Pop { float env = 0, dec = 0.99f, w = 0.1f, thEnv = 0, thPh = 0, thF = 100; SVF f; };
struct Chirp { float env = 0, ph = 0, f = 0, f1 = 0, t = 0; };
const int RV[4] = {1447, 1801, 2251, 2687}, RVMAX = 4096, CTRL = 32;
}  // namespace

struct SynthState {
  float sr = 44100;
  AudioState t; float master = 1, masterS = 0;
  std::atomic<int> ui{-1};
  Rng r1, r2, r3;
  bool first = true;
  int ctl = 0;
  // smoothed controls
  float rpm = 0.15f, thr = 0, spd = 0, slip = 0, skid = 0, off = 0, rain = 0, sea = 0, city = 0, bell = 0, train = 0, cheer = 0, engOn = 0, playS = 0;
  float sqA[2] = {0, 0}, grip = 1, cover = 0, coverLen = 0, wet = 0.2f;
  float piyo = 0, kakko = 0, xpan = 0, store = 0, spanS = 0, pachi = 0, ppan = 0;
  // ---- engine ----
  int eng = 1, cyl = 0;
  float ph = 0, pulse = 0, amp = 1, ampNext = 1, dec = 0.99f, dph = 0.001f, subPh = 0, idleLfo = 0;
  float engLpA = 0.1f, fw[3] = {0, 0, 0}, inW = 0.1f, drive = 1, vol = 0, load = 0, jitter = 0.05f;
  OnePole engLP1, engLP2, dcLP, mechLP, exLP, carDC, whN;
  SVF form[3], intakeF;
  float limPh = 0, limCut = 0, limLP = 0; bool limOn = false, limWas = false;
  // turbo
  float spool = 0, whPh = 0, whInc = 0, whW = 0.3f, thrHold = 0, bovCool = 0, bov = 0, flut = 0, flEnv = 0, flPh = 0, bovW = 0.3f, flW = 0.2f, overrun = 0, crackP = 0;
  SVF whF, bovF, flF; OnePole bovLP;
  Pop pop[4]; int popI = 0, popPending = 0; float popWait = 0;
  float shiftEnv = 0; OnePole shiftLP;
  // ---- tyres, road, wind, knocks ----
  float sqPh[2] = {0, 0}, sqInc[2] = {0, 0}, sqW1[2] = {0.1f, 0.1f}, sqW2[2] = {0.1f, 0.1f}, sqAmp[2] = {0, 0};
  SVF sqT[2], sqN[2], sk, gravel, wetF, windF; OnePole sqJit[2], roadLP, windLP, wetLP, hissLP;
  float windW = 0.05f, windA = 0, windB = 0, roadA = 0, wetA = 0, wetSlide = 0;
  int thumps = 0; float thEnv = 0, thEnv2 = 0, thPh = 0, thF = 80; OnePole thLP;
  // ---- other cars ----
  float oAmp[3] = {0, 0, 0}, oRpm[3] = {0.2f, 0.2f, 0.2f}, oPh[3] = {0, 0, 0}; OnePole oLP[3];
  // ---- the town ----
  OnePole cityLP, seaLP, trainLP, rainLP, rainLP2, cheerLP, roofLP, trafLP[3];
  SVF cheer1, cheer2, traf[3], roof1, roof2, pachA, pachB, pachC;
  float bellT = 0, bellEnv = 0, bellPh[3] = {0, 0, 0}, clackT = 0, clackEnv = 0, seaPh = 0, cheerPh[3] = {0, 0, 0};
  float trafPh[3] = {0.1f, 0.45f, 0.8f}, trafRate[3] = {0.13f, 0.09f, 0.17f}, trafW[3] = {0.03f, 0.03f, 0.03f}, trafG[3] = {0, 0, 0};
  float roofEnv = 0, roofA = 0, roofW1 = 0.12f, roofW2 = 0.3f, roofRate = 0;
  Chirp chirp; float xingT = 0; int xingStep = 0;
  float dingT = 1.2f, dingEnv[2] = {0, 0}, dingPh[2][3] = {{0, 0, 0}, {0, 0, 0}}, dingWait = -1;
  float pachPh[2] = {0, 0}, pachNote = 0, pachNoteT = 0, pachDoor = 0, pachDoorT = 3, pachBall = 0, pachW[3] = {0.4f, 0.6f, 0.08f}; OnePole pachLP; int pachSeq = 0;
  // ---- impacts ----
  int crashes = 0, smashes = 0, pops = 0, shifts = 0;
  float crashEnv = 0, crashEnv2 = 0, crashPh = 0, crashDec = 0.999f, ringEnv = 0, ringPh[4] = {0, 0, 0, 0}, smashEnv = 0, smashPh = 0, smashEnv2 = 0;
  OnePole crashLP, smashLP;
  float uiEnv = 0, uiPh = 0, uiF = 880, uiSweep = 0;
  // ---- echo: four delay lines feeding one another (a small room that can be stretched into a tunnel) ----
  float rv[4][RVMAX]; int rvI = 0; float rvLP[4] = {0, 0, 0, 0}, rvG = 0.7f, rvDamp = 0.4f, rvWet = 0.3f, pre[2048]; int preI = 0;
  // ---- radio ----
  float mus[CTRL * 2]; int musN = 0; float musEnv = 0, musGain = 0; unsigned sw = 0; float staticEnv = 0; SVF staticF; float staticW = 0.3f;

  // ---- the recorded car sounds (audiobank.h); useBank is false when assets/audio/cars.nsb is missing, and the synthesiser above plays instead ----
  nsbank::Bank bank; bool useBank = false;
  nsbank::Layer eOn, eOff; nsbank::Shots shots; nsbank::TrafficV tv[6]; nsbank::Layer tvL[6];
  int bEng = -1, gearWas = 0;
  float bLoad = 0, bOnG = 0, bOffG = 1, bCover = 1, bLpA = 1, bVol = 0, bWob = 1, bWobT = 1, blip = 0, carDuck = 1, carPanS = 0, carLpA = 1, bRpmAbs = 900;
  OnePole bLP1, bLP2, carFar;
  int sBov = -1, sPop[8], nPop = 0, sShift[4], nShift = 0, sCrash[4], nCrash = 0, sClank = -1, sGlass = -1, sHorn[3], nHorn = 0, sSqA = -1, sSqB = -1, sSpin = -1, sSkidWet = -1, sRoad = -1, sWind = -1, sGravel = -1, sTraf[TK_KINDS];
  nsbank::LoopV tyre[4], roadV, windV, gravelV;
  float limEnv = 0, limGain = 1;
  bool trafBank = false;
  void loadBank(const std::string &dir) {
    useBank = bank.load(dir + "/cars.nsb");
    if (!useBank) return;
    char id[24];
    for (int k = 1; k <= 8; k++) { snprintf(id, sizeof id, "pop%d", k); int q = bank.find(id); if (q >= 0) sPop[nPop++] = q; }
    for (int k = 1; k <= 4; k++) { snprintf(id, sizeof id, "shift%d", k); int q = bank.find(id); if (q >= 0) sShift[nShift++] = q; }
    for (const char *c : {"crash_a", "crash_b", "crash_c"}) { int q = bank.find(c); if (q >= 0) sCrash[nCrash++] = q; }
    for (const char *c : {"horn_a", "horn_b", "horn_c"}) { int q = bank.find(c); if (q >= 0) sHorn[nHorn++] = q; }
    sBov = bank.find("bov"); sClank = bank.find("clank"); sGlass = bank.find("glass");
    sSqA = bank.find("squeal_a"); sSqB = bank.find("squeal_b"); if (sSqB < 0) sSqB = sSqA; sSpin = bank.find("spin"); sSkidWet = bank.find("skid_wet");
    sRoad = bank.find("road"); sWind = bank.find("wind"); sGravel = bank.find("gravel");
    // each kind of traffic has an engine of its own in the bank ("t_kei", ...); a kind without one borrows its neighbour's
    static const char *TN[TK_KINDS] = {"t_kei", "t_kei", "t_kei", "t_car", "t_car", "t_car", "t_van", "t_car", "t_van", "t_truck", "t_bus", "t_scooter", "t_moto"};
    int car = bank.engineIndex("t_car");
    for (int k = 0; k < TK_KINDS; k++) { sTraf[k] = bank.engineIndex(TN[k]); if (sTraf[k] < 0) sTraf[k] = k == TK_MOTO ? bank.engineIndex("t_scooter") : k == TK_BUS ? bank.engineIndex("t_truck") : k == TK_TRUCK ? bank.engineIndex("t_bus") : -1; if (sTraf[k] < 0) sTraf[k] = car; if (sTraf[k] >= 0) trafBank = true; }
  }
  int playerEngines() const { int n = 0; for (auto &e : bank.eng) if (strncmp(e.id, "t_", 2)) n++; return n; }

  SynthState() { r2.s = 0x85ebca6bu; r3.s = 0xc2b2ae35u; memset(rv, 0, sizeof rv); memset(pre, 0, sizeof pre); memset(mus, 0, sizeof mus); }
  float W(float f) const { return 2 * sinf(PI * std::min(f, sr * 0.16f) / sr); }
  float K(float seconds) const { return 1 - expf(-1.f / (seconds * sr)); }
  float D(float seconds) const { return expf(-1.f / (seconds * sr)); }

  void firePop(float power, bool big) {
    if (useBank && nPop) { shots.fire(bank, sPop[r3.next() % unsigned(nPop)], power * (big ? 1.0f : 0.7f) * engOn * carDuck, (big ? 1.3f : 1.7f) + 0.7f * r3.u(), carPanS * 0.3f); return; }
    Pop &p = pop[popI]; popI = (popI + 1) & 3;
    p.env = power; p.dec = D(0.0008f + 0.0016f * r3.u() + (big ? 0.0012f : 0)); p.w = W(260 + 1100 * r3.u() * r3.u() + (big ? 0 : 350));   // a crack: a millisecond of noise ringing in the pipe
    p.thEnv = big ? power : power * 0.25f; p.thPh = 0; p.thF = 70 + 70 * r3.u();
  }

  // the nearest other vehicles: each keeps a voice while it stays in the list; pitch from its speed and from how fast it closes (Doppler)
  void controlTraffic(float dt) {
    const AudioExt &x = t.x;
    if (!trafBank || !x.valid) { for (auto &q : tv) q.gT = 0; return; }
    for (auto &q : tv) { if (q.id < 0) continue; bool seen = false; for (auto &o : x.other) if (o.id == q.id) seen = true; if (!seen) { q.gT = 0; if (q.g < 1e-4f) q.id = -1; } }
    for (auto &o : x.other) {
      if (o.id < 0 || o.dist > 150) continue;
      nsbank::TrafficV *q = nullptr; int qi = 0; for (int k = 0; k < 6; k++) if (tv[k].id == o.id) { q = &tv[k]; qi = k; }
      if (!q) { for (int k = 0; k < 6; k++) if (tv[k].id < 0) { q = &tv[k]; qi = k; break; } if (!q) continue; *q = nsbank::TrafficV(); q->id = o.id; q->dist = o.dist; q->pan = o.pan; for (auto &v : tvL[qi].v) v = nsbank::LoopV(); q->honkWait = 1.5f + 3 * r3.u(); }
      int kind = o.kind >= 0 && o.kind < TK_KINDS ? o.kind : -1, ei = kind >= 0 ? sTraf[kind] : (bank.engineIndex("t_sport") >= 0 ? bank.engineIndex("t_sport") : sTraf[TK_SALOON]);
      if (ei < 0) { q->gT = 0; continue; }
      const nsbank::Eng &E = bank.eng[size_t(ei)];
      q->vr = std::clamp((o.dist - q->dist) / 0.15f, -60.f, 60.f);                             // how fast it is closing: q->dist trails the true distance by 0.15 s
      q->dist += (o.dist - q->dist) * (1 - expf(-dt / 0.15f));
      float dop = 1 / (1 + 1.4f * q->vr / 343.f);                                              // (a little more than nature gives)
      float revs = E.idle + (E.redline * 0.62f - E.idle) * sat(o.speed / 24.f) * (0.75f + 0.25f * fsin(float(o.id) * 0.37f + o.speed * 0.11f + 1));   // a guess at its revs from its speed; the gears make it wander
      tvL[qi].set(bank, E.on, revs * dop, 1);
      float near = 1 / (1 + (o.dist / 9.f) * (o.dist / 9.f));
      q->gT = (0.16f + 0.5f * sat(o.speed / 16.f)) * near * (kind == TK_BUS || kind == TK_TRUCK ? 1.5f : kind == TK_SCOOTER ? 0.8f : 1.f);
      q->panT = o.pan * sat(o.dist / 5.f);
      q->lpA = 1 - expf(-TAU * (9000.f / (1 + o.dist / 16.f)) / sr);
      // a horn, now and then, from somebody stuck behind the player
      q->honkWait -= dt;
      if (o.honk && q->honkWait <= 0 && nHorn) { shots.fire(bank, sHorn[unsigned(o.id) % unsigned(nHorn)], 0.95f * near + 0.10f, 0.9f + 0.03f * float(o.id % 7), q->panT * 0.8f); q->honkWait = 5 + 6 * r3.u(); }
    }
  }

  // everything that changes slowly is worked out here, once every CTRL samples
  void control() {
    const EngineSpec &E = ENGINES[eng];
    const float kc = 1 - expf(-float(CTRL) / (0.04f * sr)), ks = 1 - expf(-float(CTRL) / (0.25f * sr)), dt = float(CTRL) / sr;
    rpm += (t.rpm - rpm) * kc; thr += (t.throttle - thr) * kc; spd += (t.speed - spd) * kc; slip += (t.slip - slip) * kc; skid += (t.skid - skid) * kc; off += (t.offroad - off) * kc;
    rain += (t.rain - rain) * ks; sea += (t.sea - sea) * ks; city += (t.city - city) * ks; bell += (t.bell - bell) * ks; train += (t.train - train) * ks; cheer += (t.cheer - cheer) * ks;
    engOn += ((t.play ? 1.f : 0.f) - engOn) * ks; if (engOn < 1e-4f && !t.play) engOn = 0;
    playS = engOn;
    masterS += (master - masterS) * (master < masterS ? 1 - expf(-dt / 0.06f) : ks); if (masterS < 1e-4f && master <= 0) masterS = 0;   // (a pause is quick; coming back is gentle)
    const AudioExt &x = t.x;
    cover += ((x.valid ? x.cover : 0) - cover) * (1 - expf(-dt / 0.18f)); coverLen += ((x.valid ? x.coverLen : 0) - coverLen) * (1 - expf(-dt / 0.3f));
    float wetT = 0.22f + 0.78f * rain; wet += (wetT - wet) * (1 - expf(-dt / (wetT > wet ? 0.6f : 6.f)));   // the road is never dry here; it takes a while to drain after a shower
    piyo += ((x.valid ? x.piyo : 0) - piyo) * ks; kakko += ((x.valid ? x.kakko : 0) - kakko) * ks; store += ((x.valid ? x.store : 0) - store) * ks; pachi += ((x.valid ? x.pachi : 0) - pachi) * ks;
    if (x.valid) { xpan += (x.xingPan - xpan) * ks; spanS += (x.storePan - spanS) * ks; ppan += (x.pachiPan - ppan) * ks; }

    // ---- engine ----
    load = thr * (0.55f + 0.45f * rpm);
    limOn = rpm > 0.972f && thr > 0.5f && t.play;
    idleLfo += dt * 1.7f; if (idleLfo > 1) idleLfo -= 1;
    float hunt = (1 - smooth(0.1f, 0.3f, rpm)) * E.rough * 0.02f * fsin(idleLfo);                 // a cold idle is never quite steady
    float rpmEff = rpm * (1 - 0.04f * limLP) + hunt;
    float rev = std::max(E.idle, rpmEff * E.redline) / 60.f, fFire = rev * float(E.pulses) / E.cycleRevs;
    dph = fFire / sr;
    float sharp = E.sharp * (0.75f + 0.5f * thr);
    dec = expf(-sharp * dph);
    jitter = 0.03f + 0.10f * E.rough * (1 - rpm) + 0.22f * overrun * (1 - thr);                     // cycle-to-cycle scatter: most at idle and on the overrun
    float cut = E.lpBase + E.lpRpm * rpm * 0.5f + E.lpThr * thr * (0.5f + 0.8f * rpm);   // shut, the throttle muffles it; open, the whole rasp comes through
    engLpA = 1 - expf(-TAU * std::min(cut, sr * 0.45f) / sr);
    for (int k = 0; k < 3; k++) fw[k] = W(E.formF[k]);
    inW = W(700 + 1900 * rpm);
    drive = 1.1f + 2.4f * load;
    vol = (0.27f + 0.07f * rpm + 0.66f * load) * engOn * E.gain;
    float eTurbo = E.turbo, eFlutter = E.flutter;
    if (useBank) {
      int n = std::max(1, playerEngines()), ei = ((t.engine % n) + n) % n;      // the car's engine character: an index into the bank's table
      if (ei != bEng) { bEng = ei; for (auto &q : eOn.v) q = nsbank::LoopV(); for (auto &q : eOff.v) q = nsbank::LoopV(); }
      const nsbank::Eng &B = bank.eng[size_t(bEng)]; eTurbo = B.turbo; eFlutter = B.flutter;
      bRpmAbs = std::max(B.idle, rpmEff * B.redline);
      if (x.valid && x.gear > 0 && gearWas > 0 && x.gear < gearWas && t.play) blip = 1;      // a change down: the revs are blipped to meet the lower gear
      if (x.valid) gearWas = x.gear;
      blip *= expf(-dt / 0.16f);
      float ld = std::max(smooth(0.03f, 0.75f, thr), 0.8f * blip);
      bLoad += (ld - bLoad) * (1 - expf(-dt / (ld > bLoad ? 0.045f : 0.09f)));
      bOnG = sqrtf(bLoad); bOffG = sqrtf(1 - bLoad);
      bCover = 0;   // how well the off-throttle recordings cover these revs: a loop is good from about 0.7 to 1.4 times its own speed; further off, the on-throttle one stands in, muffled
      for (int q : B.off) { float o = fabsf(log2f(bRpmAbs / bank.smp[size_t(q)].rpm)); bCover = std::max(bCover, 1 - smooth(0.45f, 0.8f, o)); }
      eOn.set(bank, B.on, bRpmAbs, 1); eOff.set(bank, B.off, bRpmAbs, 1);
      bVol = (0.30f + 0.10f * rpm + 0.60f * bLoad * (0.55f + 0.45f * rpm)) * engOn;           // quieter on a steady cruise than under load
      float cutB = 650 + 1700 * rpm + (6500 + 9000 * rpm) * bLoad;                            // shut, the throttle muffles it
      bLpA = 1 - expf(-TAU * std::min(cutB, sr * 0.45f) / sr);
      bWobT = 1 + 0.004f * r3.n() + (1 - smooth(0.1f, 0.3f, rpm)) * 0.012f * fsin(idleLfo);   // no two engine cycles are alike: the loops are never read at a dead-steady speed
      carDuck += ((x.valid && x.menu ? 0.04f : 1.f) - carDuck) * (1 - expf(-dt / 0.25f));
      float pan = x.valid ? x.carPan : 0, far = x.valid ? x.carDist : 6;
      carPanS += (pan * sat(far / 6.f) - carPanS) * (1 - expf(-dt / 0.1f));
      carLpA = 1 - expf(-TAU * (17000.f / (1 + std::max(0.f, far - 7) / 14.f)) / sr);          // further off, the car is duller
    }
    // ---- turbo ----
    float boost = thr * smooth(0.22f, 0.72f, rpm);
    spool += (boost - spool) * (1 - expf(-dt / (boost > spool ? E.turboLag : 0.22f)));
    whInc = (E.whF0 + (E.whF1 - E.whF0) * spool) / sr; whW = W(E.whF0 + (E.whF1 - E.whF0) * spool);
    thrHold = std::max(t.throttle, thrHold - dt * 4.f); bovCool -= dt;
    if (thrHold - t.throttle > 0.45f && bovCool <= 0 && t.play) {
      if (spool > 0.2f) {
        float p = powf(spool, 0.7f) * eTurbo;
        if (useBank && sBov >= 0) { shots.fire(bank, sBov, p * (1.1f - 0.3f * eFlutter) * engOn * carDuck, 0.85f + 0.3f * r3.u() + 0.25f * (1 - eFlutter), carPanS * 0.3f); bov = p * (1.2f - 0.7f * eFlutter); flut = p * eFlutter * 0.9f; flPh = 1; }   // the recording gives the body of the sound, the synthesised hiss its sharp front
        else { bov = p * (1 - E.flutter); flut = p * E.flutter; flPh = 1; }
        spool *= 0.25f;
      }
      if (rpm > 0.42f) overrun = 1;
      bovCool = 0.45f; thrHold = t.throttle;
    }
    if (t.throttle > 0.25f) overrun = 0;
    overrun *= expf(-dt / 1.3f);
    crackP = thr < 0.1f ? (useBank ? 0.5f : 1.f) * E.crackle * overrun * smooth(0.3f, 0.75f, rpm) * 13.f / sr : 0;   // chance of a pop in any one sample
    bovW = W(1600 + 4200 * sat(bov)); flW = W(1100 + 900 * sat(flut));
    // ---- tyres ----
    float sF = 0, sR = 0;
    if (x.valid) {
      // (slip figures mean nothing at a standstill - they are ratios against a speed of zero - unless the engine is spinning the wheels)
      float sp = sat((spd - 2.5f) / 5.f), spin = std::max(sat((spd - 1.5f) / 3.f), sat((thr - 0.3f) / 0.4f) * sat((rpm - 0.14f) / 0.12f));
      sF = std::max(smooth(0.07f, 0.33f, x.latF) * sp, smooth(0.15f, 0.75f, x.longF) * spin) * x.grounded;   // a tyre starts to sing at four or five degrees of slip and is howling by twenty
      sR = std::max(smooth(0.07f, 0.33f, x.latR) * sp, smooth(0.15f, 0.75f, x.longR) * spin) * x.grounded;
    } else sR = slip * sat(spd / 9.f);
    const float base[2] = {790, 640};
    float sqT2[2] = {sF, sR};
    for (int a = 0; a < 2; a++) {
      sqA[a] += (sqT2[a] - sqA[a]) * (1 - expf(-dt / 0.05f));
      float f = base[a] * (0.82f + 0.55f * sqA[a]) + 2.5f * spd;                                // the howl climbs as the slide deepens
      sqInc[a] = f / sr; sqW1[a] = W(f * 2.05f); sqW2[a] = W(f);
      sqAmp[a] = powf(sqA[a], 1.25f) * (1 - 0.62f * sat((wet - 0.22f) / 0.78f)) * engOn;        // rubber does not sing on standing water: it hisses
    }
    wetSlide = (sqA[0] + sqA[1]) * sat((wet - 0.22f) / 0.78f) * engOn;
    if (useBank && sSqA >= 0) {
      float spinR = x.valid ? smooth(0.35f, 1.1f, x.longR) * sat((thr - 0.3f) / 0.4f) * x.grounded : 0;   // wheels spinning under power rather than sliding sideways
      const int ss[4] = {sSqA, sSqB, sSpin, sSkidWet};
      const float gg[4] = {sqAmp[1] * 0.50f * (1 - 0.6f * spinR), sqAmp[0] * 0.42f, spinR * sqAmp[1] * 0.45f, std::min(1.f, wetSlide) * 0.16f};
      const float rr[4] = {0.70f + 0.52f * sqA[1] + 0.004f * spd, 0.78f + 0.52f * sqA[0] + 0.004f * spd, 0.8f + 0.3f * sat(spd / 30.f) + 0.2f * rpm, 0.85f + 0.3f * sat(spd / 30.f)};
      for (int a = 0; a < 4; a++) { tyre[a].s = ss[a]; tyre[a].gT = ss[a] >= 0 ? gg[a] * carDuck : 0; tyre[a].rate = rr[a]; }
    }
    if (useBank) {
      roadV.s = sRoad; roadV.gT = sat(spd / 45.f) * 0.55f * engOn * carDuck; roadV.rate = 0.7f + 0.6f * sat(spd / 50.f);
      windV.s = sWind; float w = sat(spd / 55.f); windV.gT = w * w * 0.5f * engOn * carDuck; windV.rate = 0.75f + 0.5f * w;
      gravelV.s = sGravel; gravelV.gT = off * 0.5f * engOn * carDuck; gravelV.rate = 0.7f + 0.5f * sat(spd / 20.f);
      controlTraffic(dt);
    }
    roadA = sat(spd / 45.f) * 0.9f * engOn;
    wetA = wet * powf(sat(spd / 32.f), 1.4f) * engOn;
    float ws = sat(spd / 55.f); windA = ws * ws * engOn; windB = ws * ws * ws * engOn; windW = W(260 + 16 * spd);
    // ---- echo ----
    float rt = 0.7f + 1.8f * coverLen;                                                          // seconds for the echo to die: an underpass .. a long tunnel
    rvG = powf(10.f, -3.f * (float(RV[0] + RV[1] + RV[2] + RV[3]) * 0.25f / sr) / rt); rvDamp = 0.55f - 0.25f * coverLen;
    rvWet = 0.7f * powf(1 - rvG * rvG, 0.4f);                                                    // (a long tail must not pile up louder than a short one)
    // ---- the town ----
    for (int k = 0; k < 3; k++) {
      trafPh[k] += trafRate[k] * dt; if (trafPh[k] >= 1) { trafPh[k] -= 1; trafRate[k] = 0.08f + 0.12f * r3.u(); }
      float e = fsin(trafPh[k] * 0.5f); trafG[k] = e * e * e * e; trafW[k] = W(210 - 70 * trafPh[k] + 30 * k);   // a car somewhere: swells, drops in pitch as it goes
    }
    float roof = x.valid ? rain * (1 - cover) : rain;
    roofRate = roof * (40 + 260 * roof) / sr; roofA = roof;
    musGain = 0.62f * playS;
  }

  void block(float *L, float *R, int n) {
    if (first) { crashes = t.x.valid ? t.x.hits : t.crashes; smashes = t.smashes; pops = t.pops; shifts = t.shifts; thumps = t.x.thumps; sw = radioSwitches(); first = false; control(); }
    if ((t.engine & 3) != eng) { eng = t.engine & 3; cyl = 0; }
    const EngineSpec &E = ENGINES[eng];
    int hitN = t.x.valid ? t.x.hits : t.crashes; float hitP = t.x.valid ? t.x.hitPower : t.crashPower;   // (the physics' own jolt when we have it: every knock, sized by how hard)
    if (hitN != crashes && useBank) {   // a knock: the recording that suits its size, over the low thud the synthesiser still supplies
      float pw = sat(hitP), g = (0.27f + 0.73f * pw * sqrtf(pw)) * (0.25f + 0.75f * carDuck), rt = 0.9f + 0.2f * r3.u();
      if (pw < 0.3f || !nCrash) shots.fire(bank, sClank >= 0 ? sClank : (nCrash ? sCrash[0] : -1), g * 0.8f, rt * 1.1f, carPanS * 0.3f);
      else { shots.fire(bank, sCrash[pw > 0.62f ? 0 : std::min(1, nCrash - 1)], g * 0.6f, rt, carPanS * 0.3f); if (pw > 0.8f && nCrash > 2) shots.fire(bank, sCrash[2], g * 0.35f, rt, -carPanS * 0.3f); }
    }
    if (hitN != crashes) { crashes = hitN; float pw = sat(hitP); crashEnv = pw * sqrtf(pw) * 1.3f + 0.1f; crashEnv2 = 0.15f + pw; crashDec = D(0.05f + 0.13f * pw); ringEnv = pw > 0.45f ? pw * 0.8f : 0; crashPh = 0; }
    if (t.smashes != smashes) { smashes = t.smashes; if (useBank && sGlass >= 0) shots.fire(bank, sGlass, 0.5f, 0.9f + 0.2f * r3.u()); else { smashEnv = 1; smashEnv2 = 1; } }
    if (t.pops != pops) { popPending += std::min(5, t.pops - pops); pops = t.pops; }
    if (t.shifts != shifts) { shifts = t.shifts; if (useBank && nShift) shots.fire(bank, sShift[r3.next() % unsigned(nShift)], 0.30f * engOn * carDuck, 0.95f + 0.15f * r3.u()); else shiftEnv = 1; }
    if (t.x.thumps != thumps) { thumps = t.x.thumps; float p = sat(t.x.thumpPower); thEnv = 0.25f + 0.75f * p; thEnv2 = thEnv; thPh = 0; thF = 95 - 25 * p; }
    unsigned s2 = radioSwitches(); if (s2 != sw) { sw = s2; staticEnv = 1; musEnv = 0; }
    int u = ui.exchange(-1);
    if (u == 0) { uiEnv = 0.5f; uiF = 1180; uiSweep = 0; } else if (u == 1) { uiEnv = 0.9f; uiF = 220; uiSweep = 2600; }
    const float dPop = D(0.03f), dTh = D(0.05f), dTh2 = D(0.012f), dBov = D(0.14f), dFlut = D(0.42f), dFl = D(0.012f), dShift = D(0.03f), dRoof = D(0.004f), dStatic = D(0.10f);
    const float kLim = K(0.004f), kLimLP = K(0.03f), kMus = K(0.12f), dDing = D(0.55f), dChirpOff = D(0.01f);
    const float isr = 1.f / sr, kLimRel = K(0.15f);

    for (int i = 0; i < n; i++) {
      if (ctl <= 0) {
        control(); ctl = CTRL;
        // the radio is read a slice at a time (silence while paused: the programme waits)
        bool want = masterS > 0 && playS > 0.001f;
        musN = radioRead(mus, want ? CTRL : 0);
        for (int q = musN * 2; q < CTRL * 2; q++) mus[q] = 0;
      }
      int ci = CTRL - ctl; ctl--;
      float w1 = r1.n(), w2 = r2.n();
      float car = 0;        // the player's own car: in the middle, and what a tunnel throws back
      float aL = 0, aR = 0;   // everything around it

      // ================= engine =================
      {
        // rev limiter: the spark is cut in bursts, so the note stutters and the revs sag and recover
        if (limOn) { limPh += 12.5f * isr; if (limPh >= 1) { limPh -= 1; if (r3.u() < 0.5f) firePop(0.35f + 0.3f * r3.u(), false); } } else limPh = 0.5f;
        float cutT = limOn && limPh < 0.46f ? 1.f : 0.f;
        limCut += (cutT - limCut) * kLim; limLP += (limCut - limLP) * kLimLP;
        if (useBank) {
          bWob += (bWobT - bWob) * 0.002f;
          float on = eOn.tick(bank, 0.006f, bWob), offl = eOff.tick(bank, 0.006f, bWob);
          float s = on * bOnG + (offl * bCover + on * (1 - bCover) * 0.7f) * bOffG;
          s = bLP2.lp(bLP1.lp(s, bLpA), bLpA) * (1 - 0.8f * limCut);
          car += s * bVol * 1.6f;
        } else {
        // the exhaust pulse train: one decaying pulse per firing, each a little different from the last
        ph += dph;
        float blep = 0;
        if (ph >= 1) {
          ph -= 1; cyl = (cyl + 1) % E.pulses;
          float before = pulse * dec;
          amp = ampNext;
          float uneven = E.uneven[cyl] * E.rough * (0.35f + 0.65f * (1 - rpm) + 0.5f * overrun);
          ampNext = (1 + uneven + jitter * r3.n()) * (1 - 0.9f * limCut);
          if (overrun > 0.05f && thr < 0.1f && r3.u() < 0.18f * overrun) ampNext *= 0.3f;        // a misfire on the overrun: the burble
          pulse = amp;
          float tt = ph / dph; blep = (amp - before) * 0.5f * (tt + tt - tt * tt - 1);            // band-limit the step (polyBLEP)
        } else {
          pulse *= dec;
          if (ph > 1 - dph) { float tt = (ph - 1) / dph; blep = (ampNext - pulse * dec) * 0.5f * (tt * tt + tt + tt + 1); }
        }
        float raw = pulse + blep;
        raw -= dcLP.lp(raw, 0.002f);
        float body = engLP2.lp(engLP1.lp(raw, engLpA), engLpA);
        float fm = 0;
        for (int k = 0; k < 3; k++) fm += form[k].bp(raw, fw[k], 1.f / E.formQ[k]) * E.formG[k];
        float s = tanhf((body * 1.5f + fm * (0.10f + 0.80f * load)) * drive);
        subPh += dph * 0.5f; if (subPh >= 1) subPh -= 1;
        s += fsin(subPh) * E.sub * (1.2f - 0.7f * rpm);
        float gate = 0.35f + 0.65f * pulse / (amp + 0.2f);
        s += intakeF.bp(w1, inW, 0.8f) * E.intake * thr * thr * (0.3f + 0.7f * rpm) * gate * 0.7f;   // induction roar, breathing in time with the engine
        s += (w2 - mechLP.lp(w2, 0.4f)) * 0.018f * rpm * gate;                                           // valve gear and chain
        car += s * 0.40f * vol;
        }
        // turbo: the compressor's whistle climbs with boost...
        if (spool > 0.01f) {
          float wj = whN.lp(w2, 0.004f);                                                          // the whistle is breathy: its pitch and strength waver with the air
          whPh += whInc * (1 + 0.1f * wj); if (whPh >= 1) whPh -= 1;
          float sp2 = spool * spool;
          car += (fsin(whPh) * 0.05f * (1 + 5.f * wj) + exLP.lp(w1, 0.5f) * 0.008f * spool) * sp2 * E.turbo * engOn * (useBank ? 0.45f : 1.f);
        }
        // ...and lets go when the throttle shuts: a whoosh from the valve, or the flutter of air stalling back through the compressor
        if (bov > 0.002f) { float nz = w2 - bovLP.lp(w2, 0.1f); car += bovF.bp(nz, bovW, 0.9f) * bov * 1.2f * engOn * carDuck; bov *= dBov; }
        if (flut > 0.004f) {
          flPh += (9.f + 16.f * sat(flut)) * isr;
          if (flPh >= 1) { flPh -= 1; flEnv = flut; }
          car += flF.bp(w1, flW, 0.7f) * flEnv * 3.0f * engOn;
          flEnv *= dFl; flut *= dFlut;
        }
        // overrun: unburnt fuel going off in the exhaust
        if (crackP > 0 && r3.u() < crackP) { float pw = r3.u(); firePop(0.35f + 0.65f * pw * pw, pw > 0.8f); }
        if (popPending > 0 && (popWait -= isr) <= 0) { popPending--; firePop(0.6f + 0.25f * r3.u(), true); popWait = 0.05f + 0.11f * r3.u(); }
        for (auto &p : pop) if (p.env > 0.0005f || p.thEnv > 0.001f || fabsf(p.f.bd) > 1e-4f) {
          p.thPh += p.thF * isr;
          car += (p.f.bp(w1 * p.env, p.w, 0.3f) * 3.0f + w1 * p.env * 0.3f + fsin(p.thPh) * p.thEnv * 0.4f) * engOn;
          p.env *= p.dec; p.thEnv *= dPop;
        }
        if (shiftEnv > 0.001f) { car += shiftLP.lp(w2, 0.05f) * shiftEnv * 0.25f * engOn; shiftEnv *= dShift; }
      }
      // ================= tyres, road, wind, knocks =================
      {
        if (useBank && sSqA >= 0) {
          for (auto &q : tyre) { q.g += (q.gT - q.g) * 0.003f; if (q.s >= 0 && q.g > 1e-4f) car += nsbank::readLoop(bank.smp[size_t(q.s)], q.pos, q.rate) * q.g; }
        } else for (int a = 0; a < 2; a++) if (sqAmp[a] > 0.0015f) {
          float j = sqJit[a].lp(a ? w1 : w2, 0.02f);
          sqPh[a] += sqInc[a] * (1 + 0.5f * j); if (sqPh[a] >= 1) sqPh[a] -= 1;
          float tone = sqT[a].bp(2 * sqPh[a] - 1, sqW1[a], 0.16f), nz = sqN[a].bp(a ? w2 : w1, sqW2[a], 0.07f);
          car += (tone * 0.070f + nz * 0.100f) * sqAmp[a];
        }
        float hp = w1 - hissLP.lp(w1, 0.35f);
        if (wetSlide > 0.01f) car += hp * wetSlide * (useBank && sSkidWet >= 0 ? 0.015f : 0.035f);
        if (skid > 0.01f) car += sk.bp(w2, 0.061f, 0.4f) * skid * sat(spd / 12.f) * 0.22f * engOn;
        if (useBank && sRoad >= 0) { roadV.g += (roadV.gT - roadV.g) * 0.001f; if (roadV.g > 1e-4f) car += nsbank::readLoop(bank.smp[size_t(sRoad)], roadV.pos, roadV.rate) * roadV.g; car += roadLP.lp(w1, 0.02f) * roadA * 0.5f; }
        else car += roadLP.lp(w1, 0.02f) * roadA;
        if (useBank && sGravel >= 0) { gravelV.g += (gravelV.gT - gravelV.g) * 0.002f; if (gravelV.g > 1e-4f) car += nsbank::readLoop(bank.smp[size_t(sGravel)], gravelV.pos, gravelV.rate) * gravelV.g; }
        else if (off > 0.01f) car += gravel.bp(w1 * (fabsf(w2) > 0.7f ? 1.f : 0.15f), 0.24f, 0.83f) * off * 0.25f * engOn;
        float spray = wetF.bp(hp, 0.62f, 1.3f) * wetA * (useBank ? 0.11f : 0.085f);                                   // tyres on a wet road: a steady hiss that rises with speed
        if (useBank && sWind >= 0) { windV.g += (windV.gT - windV.g) * 0.001f; if (windV.g > 1e-4f) { float wv = nsbank::readLoop(bank.smp[size_t(sWind)], windV.pos, windV.rate) * windV.g; aL += wv; aR += wv * 0.85f; } }
        float wn = windF.bp(w2, windW, 1.2f) * windA * (useBank && sWind >= 0 ? 0.15f : 0.30f), wh = (w2 - windLP.lp(w2, 0.2f)) * windB * 0.05f;
        aL += spray + wn + wh * 0.7f; aR += wetLP.lp(spray, 0.7f) + wn * 0.8f + (w1 - hissLP.y) * windB * 0.036f;
        if (thEnv > 0.001f) {
          thPh += (thF * (0.55f + 0.45f * thEnv2)) * isr;
          car += (fsin(thPh) * thEnv * 0.42f + thLP.lp(w1, 0.08f) * thEnv2 * 0.5f) * engOn * (useBank ? 1.5f : 1.f);
          thEnv *= dTh; thEnv2 *= dTh2;
        }
      }
      // ================= impacts =================
      if (crashEnv > 0.001f || ringEnv > 0.001f || crashEnv2 > 0.001f) {
        crashPh += (38.f + 45.f * sat(crashEnv2)) * isr;
        float c = crashLP.lp(w1, 0.2f) * crashEnv * 0.9f + fsin(crashPh) * crashEnv2 * 0.6f;
        static const float RF[4] = {523, 1187, 2011, 3310};
        if (ringEnv > 0.001f) for (int q = 0; q < 4; q++) { ringPh[q] += RF[q] * isr; if (ringPh[q] >= 1) ringPh[q] -= 1; c += fsin(ringPh[q]) * ringEnv * 0.07f; }
        car += c * 0.7f;
        crashEnv *= crashDec; crashEnv2 *= D(0.09f); ringEnv *= D(0.3f);
      }
      if (smashEnv > 0.001f || smashEnv2 > 0.001f) {
        smashPh += (180 + 300 * smashEnv2) * isr; if (smashPh >= 1) smashPh -= 1;
        car += ((w2 - smashLP.lp(w2, 0.2f)) * smashEnv * 0.5f + fsin(smashPh) * smashEnv2 * 0.5f) * 0.5f;
        smashEnv *= D(0.035f); smashEnv2 *= D(0.06f);
      }
      car -= carDC.lp(car, 0.0025f);   // (the clipped exhaust pulse is lopsided: keep the loudspeaker cones centred)
      float shL = 0, shR = 0;
      if (useBank) { car = carFar.lp(car * carDuck, carLpA); shots.tick(bank, shL, shR); }
      // ================= other cars going by =================
      float others = 0;
      if (trafBank && t.x.valid) {
        for (int c = 0; c < 6; c++) {
          nsbank::TrafficV &q = tv[c]; if (q.id < 0) continue;
          q.g += (q.gT - q.g) * 0.0006f; q.pan += (q.panT - q.pan) * 0.001f;
          if (q.g < 1e-4f) continue;
          q.lp += (tvL[c].tick(bank, 0.004f, 1) * q.g - q.lp) * q.lpA;
          aL += q.lp * std::min(1.f, 1 - q.pan) * 2.0f; aR += q.lp * std::min(1.f, 1 + q.pan) * 2.0f; others += q.lp * 0.7f;
        }
      } else for (int c = 0; c < 3; c++) {
        float am = 0.5f / (1 + (t.otherDist[c] / 7.f) * (t.otherDist[c] / 7.f));
        oAmp[c] += (am - oAmp[c]) * 0.0001f; oRpm[c] += (t.otherRpm[c] - oRpm[c]) * 0.0001f;
        if (!(oAmp[c] >= 0.004f)) { if (!std::isfinite(oAmp[c])) oAmp[c] = 0; continue; }
        oPh[c] += (55 + 210 * oRpm[c]) * isr; if (oPh[c] >= 1) oPh[c] -= 1;
        float s = oLP[c].lp(2 * oPh[c] - 1 + 0.4f * fsin(oPh[c] * 2), 0.06f + 0.1f * oRpm[c]);
        (c & 1 ? aR : aL) += s * oAmp[c] * 0.55f; (c & 1 ? aL : aR) += s * oAmp[c] * 0.25f; others += s * oAmp[c] * 0.4f;
      }
      // ================= the town =================
      {
        float hum = cityLP.lp(w2, 0.004f) * 2.2f * city * 0.05f;
        // distant traffic: three far-off cars, each swelling up and falling away in its own time
        float tl = 0, tr = 0;
        for (int k = 0; k < 3; k++) { float s = traf[k].bp(trafLP[k].lp(k == 1 ? w1 : w2, 0.12f), trafW[k], 1.1f) * trafG[k]; tl += s * (k == 0 ? 1.f : k == 1 ? 0.25f : 0.6f); tr += s * (k == 0 ? 0.3f : k == 1 ? 1.f : 0.6f); }
        tl *= city * 0.34f; tr *= city * 0.34f;
        float shelter = 1 - 0.75f * cover;                                                        // under a roof the rain is somebody else's
        float rn = (w1 - rainLP.lp(w1, 0.35f)) * rain * 0.07f * shelter, rnR = (w2 - rainLP2.lp(w2, 0.35f)) * rain * 0.07f * shelter;
        seaPh += 0.105f * isr; if (seaPh >= 1) seaPh -= 1;
        float sw01 = 0.5f + 0.5f * fsin(seaPh), swell = 0.35f + 0.65f * sw01 * sw01;
        float wave = seaLP.lp(w1, 0.045f) * sea * swell * 0.55f;
        aL += hum + tl + rn + wave; aR += hum + tr + rnR + wave * 0.8f;
        // rain on the roof: single drops on sheet metal, thickening into a drumming
        if (roofA > 0.01f) {
          if (r3.u() < roofRate) roofEnv += 0.4f + 0.6f * r3.u();
          float dn = w1 * roofEnv; roofEnv *= dRoof;
          float d = (roof1.bp(dn, roofW1, 0.3f) * 0.8f + roof2.bp(dn, roofW2, 0.4f) * 0.5f + roofLP.lp(dn, 0.02f) * 1.5f) * 0.10f * (0.4f + 0.6f * playS);
          aL += d; aR += d * 0.85f;
        }
        if (bell > 0.01f) {
          bellT -= isr;
          if (bellT <= 0) { bellT = 0.46f; bellEnv = 1; }
          static const float BF[3] = {700, 1410, 2150};
          float b = 0;
          for (int q = 0; q < 3; q++) { bellPh[q] += BF[q] * isr; if (bellPh[q] >= 1) bellPh[q] -= 1; b += fsin(bellPh[q]) * (q == 0 ? 1.f : q == 1 ? 0.45f : 0.2f); }
          aL += b * bellEnv * bell * 0.10f; aR += b * bellEnv * bell * 0.08f;
          bellEnv *= D(0.13f);
        }
        if (train > 0.01f) {
          clackT -= isr; if (clackT <= 0) { clackT = 0.42f; clackEnv = 1; }
          float trn = trainLP.lp(w2, 0.012f) * 2.5f * train * 0.5f + trainLP.y * clackEnv * train * 1.5f;
          clackEnv *= D(0.05f);
          aL += trn; aR += trn;
        }
        if (cheer > 0.01f) {
          float m = 0;
          static const float CF[3] = {0.9f, 1.7f, 2.9f};
          for (int q = 0; q < 3; q++) { cheerPh[q] += CF[q] * isr; if (cheerPh[q] >= 1) cheerPh[q] -= 1; m += 0.5f + 0.5f * fsin(cheerPh[q]); }
          float c1 = cheer1.bp(w1, W(950 + 250 * fsin(cheerPh[0])), 0.45f), c2 = cheer2.bp(w2, 0.226f, 0.55f);
          aL += (c1 + 0.6f * c2) * cheer * (0.3f + 0.25f * m) * 0.09f; aR += (c2 + 0.6f * c1) * cheer * (0.3f + 0.25f * m) * 0.09f;
        }
        // the walk signal at a crossing: "piyo, piyo" one way and "kak-koo" the other, as the real ones do
        float xl = std::max(piyo, kakko);
        if (xl > 0.01f) {
          xingT -= isr;
          if (xingT <= 0) {
            if (piyo >= kakko) { chirp.f = 2750; chirp.f1 = 1750; chirp.t = 0.075f; xingT = (xingStep++ & 1) ? 0.62f : 0.16f; }     // two quick falling chirps, a breath, again
            else { bool hi = !(xingStep++ & 1); chirp.f = chirp.f1 = hi ? 1245.f : 988.f; chirp.t = hi ? 0.16f : 0.30f; xingT = hi ? 0.30f : 1.15f; }   // a falling third, held on the second note
            chirp.env = 1;
          }
        }
        if (chirp.env > 0.001f) {
          chirp.ph += chirp.f * isr; if (chirp.ph >= 1) chirp.ph -= 1; chirp.f += (chirp.f1 - chirp.f) * (isr / 0.045f);
          chirp.t -= isr; if (chirp.t <= 0) chirp.env *= dChirpOff;
          float c = (fsin(chirp.ph) + 0.25f * fsin(chirp.ph * 2)) * chirp.env * xl * 0.075f;
          aL += c * (1 - 0.7f * sat(xpan)); aR += c * (1 - 0.7f * sat(-xpan));
        }
        // a convenience store: the two-note chime as its door slides open for somebody
        if (store > 0.02f) {
          if (dingT > 0 && (dingT -= isr) <= 0) { dingEnv[0] = 1; dingPh[0][0] = dingPh[0][1] = dingPh[0][2] = 0; dingWait = 0.42f; }
          if (dingWait > 0 && (dingWait -= isr) <= 0) { dingEnv[1] = 1; dingPh[1][0] = dingPh[1][1] = dingPh[1][2] = 0; dingT = 5.f + 7.f * r3.u(); }
        } else if (store < 0.005f) dingT = 1.0f;                                                  // (the next visit starts with the door)
        if (dingEnv[0] > 0.001f || dingEnv[1] > 0.001f) {
          static const float NF[2] = {659.3f, 523.3f};
          float c = 0;
          for (int q = 0; q < 2; q++) if (dingEnv[q] > 0.001f) {
            dingPh[q][0] += NF[q] * isr; dingPh[q][1] += NF[q] * 2.f * isr; dingPh[q][2] += NF[q] * 3.01f * isr;
            c += (fsin(dingPh[q][0]) + 0.35f * fsin(dingPh[q][1]) * dingEnv[q] + 0.15f * fsin(dingPh[q][2]) * dingEnv[q] * dingEnv[q]) * dingEnv[q];
            dingEnv[q] *= dDing;
          }
          c *= store * 0.085f;
          aL += c * (1 - 0.7f * sat(spanS)); aR += c * (1 - 0.7f * sat(-spanS));
        }
        // a pachinko hall: thousands of steel balls, the machines' jingles, all of it louder each time the doors open
        if (pachi > 0.01f) {
          pachDoorT -= isr; if (pachDoorT <= 0) { pachDoorT = 6.f + 6.f * r3.u(); pachDoor = 1; }
          pachDoor *= D(1.4f);
          float open = 0.45f + 0.55f * sat(pachDoor * 1.6f);
          if (r3.u() < 900.f * isr) pachBall += 0.3f + 0.7f * r3.u();
          float bn = w1 * pachBall; pachBall *= D(0.0012f);
          float balls = pachA.bp(bn, pachW[0], 0.35f) * 0.6f + pachB.bp(bn, pachW[1], 0.4f) * 0.45f;
          float roar = pachC.bp(w2, pachW[2], 1.4f) * 0.5f;
          pachNoteT -= isr;
          if (pachNoteT <= 0) { static const float PN[8] = {1047, 1319, 1568, 2093, 1568, 1319, 1760, 1397}; pachNote = PN[(pachSeq++ + int(r3.u() * 1.3f)) & 7]; pachNoteT = 0.085f; }
          pachPh[0] += pachNote * isr; pachPh[1] += pachNote * 1.006f * isr; if (pachPh[0] >= 1) pachPh[0] -= 1; if (pachPh[1] >= 1) pachPh[1] -= 1;
          float jing = pachLP.lp((pachPh[0] < 0.5f ? 1.f : -1.f) + (pachPh[1] < 0.5f ? 1.f : -1.f), 0.10f + 0.25f * open) * 0.10f;
          float c = (balls * (0.5f + 0.5f * open) + roar + jing * open) * pachi * 0.16f;
          aL += c * (1 - 0.6f * sat(ppan)); aR += c * (1 - 0.6f * sat(-ppan));
        }
      }
      if (uiEnv > 0.001f) { uiF += uiSweep * isr; uiPh += uiF * isr; if (uiPh >= 1) uiPh -= 1; float c = fsin(uiPh) * uiEnv * 0.2f; aL += c; aR += c; uiEnv *= D(uiSweep > 0 ? 0.25f : 0.05f); }

      // ================= echo under a roof =================
      float rL = 0, rR = 0;
      {
        float in = (car + others + (shL + shR) * 0.5f) * cover;
        pre[preI] = in; float early = pre[(preI + 2048 - 970) & 2047] * 0.7f, early2 = pre[(preI + 2048 - 1560) & 2047] * 0.55f; preI = (preI + 1) & 2047;   // first reflections: the walls, 22 and 35 ms away
        float o[4], sum = 0;
        for (int k = 0; k < 4; k++) { o[k] = rv[k][(rvI + RVMAX - RV[k]) & (RVMAX - 1)]; rvLP[k] += (o[k] - rvLP[k]) * rvDamp; o[k] = rvLP[k]; sum += o[k]; }
        sum *= 0.5f;
        for (int k = 0; k < 4; k++) { float v = in + (o[k] - sum) * rvG; rv[k][rvI] = fabsf(v) > 1e-9f ? v : 0; }
        rvI = (rvI + 1) & (RVMAX - 1);
        rL = (o[0] + o[2]) * rvWet + early; rR = (o[1] + o[3]) * rvWet + early2;
      }
      // ================= the radio =================
      float mL = 0, mR = 0;
      {
        bool have = ci < musN;
        musEnv += ((have ? 1.f : 0.f) - musEnv) * kMus;
        if (have) { mL = mus[ci * 2] * musEnv * musGain; mR = mus[ci * 2 + 1] * musEnv * musGain; }
        if (tapMusicP) tapMusicP[i] = (mL + mR) * 0.5f * masterS;
        if (staticEnv > 0.002f) { float st = staticF.bp(w1, W(900 + 2600 * staticEnv), 1.0f) * staticEnv * 0.05f * playS; mL += st; mR += st; staticEnv *= dStatic; }
      }
      float l, r;
      if (useBank) {
        // the master bus: a limiter (instant attack, 0.15 s release, soft knee from 0.5 towards 0.9) in place of the old tanh, which coloured everything loud
        l = (car * (1 - 0.3f * carPanS) + shL + aL + rL) * masterS; r = (car * (1 + 0.3f * carPanS) + shR + aR + rR) * masterS;
        float pk = std::max(fabsf(l), fabsf(r));
        limEnv = pk > limEnv ? pk : limEnv + (pk - limEnv) * kLimRel;
        float want = limEnv > 0.5f ? (0.5f + (limEnv - 0.5f) / (1 + (limEnv - 0.5f) / 0.4f)) / limEnv : 1.f;
        limGain += (want - limGain) * (want < limGain ? 0.5f : 0.002f);
        l = softclip(l * limGain + mL * masterS); r = softclip(r * limGain + mR * masterS);
      } else {
        l = tanhf((car + aL + rL) * 0.9f * masterS); r = tanhf((car + aR + rR) * 0.9f * masterS);
        l = softclip(l * 0.86f + mL * masterS); r = softclip(r * 0.86f + mR * masterS);
      }
      L[i] = std::isfinite(l) ? l : 0; R[i] = std::isfinite(r) ? r : 0;
    }
    // a bad number must never stay in a filter for good
    if (!std::isfinite(car0check())) reset();
  }
  float *tapMusicP = nullptr;
  float car0check() const { return engLP1.y + engLP2.y + form[0].bd + form[1].bd + form[2].bd + rvLP[0] + rvLP[1] + rvLP[2] + rvLP[3] + dcLP.y + pulse; }
  void reset() {
    engLP1 = engLP2 = dcLP = OnePole(); for (auto &f : form) f = SVF(); intakeF = whF = bovF = flF = SVF(); pulse = 0; amp = ampNext = 1; ph = 0;
    memset(rv, 0, sizeof rv); memset(pre, 0, sizeof pre); for (auto &v : rvLP) v = 0;
    for (int a = 0; a < 2; a++) { sqT[a] = sqN[a] = SVF(); }
    for (auto &p : pop) p = Pop();
    wetF = windF = sk = gravel = roof1 = roof2 = pachA = pachB = pachC = cheer1 = cheer2 = staticF = SVF(); for (auto &f : traf) f = SVF();
  }
};

Synth::Synth(float sampleRate) {
  if (!gSinInit) { for (int i = 0; i <= 2048; i++) gSin[i] = sinf(TAU * float(i) / 2048.f); gSinInit = true; }
  d = new SynthState; d->sr = sampleRate;
  d->roofW1 = d->W(950); d->roofW2 = d->W(2500); d->pachW[0] = d->W(3300); d->pachW[1] = d->W(5600); d->pachW[2] = d->W(520);
}
Synth::~Synth() { delete d; }
void Synth::ui(int kind) { d->ui.store(kind); }
bool Synth::loadBank(const char *dir) { d->loadBank(dir); return d->useBank; }
const char *Synth::bankInfo(char *buf, int n) const {
  if (!d->useBank) { snprintf(buf, size_t(n), "no sample bank: synthesised car sounds"); return buf; }
  snprintf(buf, size_t(n), "sample bank: %zu engines (%d for player cars), %zu samples, %.1f MB in memory, decoded in %.1f ms", d->bank.eng.size(), d->playerEngines(), d->bank.smp.size(), double(d->bank.bytes()) / 1e6, d->bank.loadMs);
  return buf;
}
const char *Synth::engineName(int e) const { static const char *N[4] = {"rotary", "six", "bigsix", "four"}; if (d->useBank) { int n = d->playerEngines(); return d->bank.eng[size_t(((e % n) + n) % n)].id; } return N[e & 3]; }
int Synth::engines() const { return d->useBank ? d->playerEngines() : 4; }
float Synth::engineRedline(int e, float *idle, float *ppr) const {
  if (d->useBank) { int n = d->playerEngines(); const nsbank::Eng &B = d->bank.eng[size_t(((e % n) + n) % n)]; if (idle) *idle = B.idle; if (ppr) *ppr = B.ppr; return B.redline; }
  const EngineSpec &E = ENGINES[e & 3]; if (idle) *idle = E.idle; if (ppr) *ppr = float(E.pulses) / E.cycleRevs; return E.redline;
}
void Synth::set(const AudioState &s, float master) {
  AudioState c = s;
  auto ok = [](float &v, float def) { if (!std::isfinite(v)) v = def; };   // one bad number must never poison the filters
  ok(c.rpm, 0.15f); ok(c.throttle, 0); ok(c.speed, 0); ok(c.slip, 0); ok(c.skid, 0); ok(c.offroad, 0); ok(c.rain, 0); ok(c.sea, 0); ok(c.city, 1); ok(c.bell, 0); ok(c.train, 0); ok(c.cheer, 0); ok(c.crashPower, 0);
  for (int k = 0; k < 3; k++) { ok(c.otherDist[k], 999); ok(c.otherRpm[k], 0); }
  AudioExt &x = c.x;
  ok(x.latF, 0); ok(x.latR, 0); ok(x.longF, 0); ok(x.longR, 0); ok(x.grounded, 1); ok(x.impact, 0); ok(x.thumpPower, 0); ok(x.hitPower, 0); ok(x.cover, 0); ok(x.coverLen, 0);
  ok(x.piyo, 0); ok(x.kakko, 0); ok(x.xingPan, 0); ok(x.store, 0); ok(x.storePan, 0); ok(x.pachi, 0); ok(x.pachiPan, 0);
  c.rpm = sat(c.rpm); c.throttle = sat(c.throttle);
  d->t = c; d->master = std::isfinite(master) ? master : 0;
}
void Synth::block(float *L, float *R, int n) { if (n <= 0) return; d->tapMusicP = tapMusic; d->block(L, R, n); }
