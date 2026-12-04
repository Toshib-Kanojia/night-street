// People moved by motion capture. See crowd.h; the data comes from tools/peoplepack.mm.
//
// Each character is a skinned mesh in three levels of detail on the 81-bone Biped skeleton the Rocketbox library
// uses for every avatar and every clip, so a clip plays on any character with no retargeting: rotations come from
// the clip, bone lengths from the character. Clips are stored at their own 30 frames a second and played back with
// interpolation; walking moves the person by the distance the capture itself travelled, so feet do not slide.
#include "crowd.h"
#include "occupants.h"
#include "meshbuild.h"
#include <dispatch/dispatch.h>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <map>
#include <string>
#include <unordered_map>

namespace crowd {
namespace {
using mb::V3;
using mb::v3;
const float PI = 3.14159265f;

// ---------------------------------------------------------------- packed data (layout shared with tools/peoplepack.mm)
#pragma pack(push, 1)
struct ClipHdr { char name[40]; uint32_t frames; float fps; uint32_t kind; float stride, legLen, netYaw, hipH; uint32_t propHand; float pad[2]; };
struct PVert { float p[3]; float n[3]; float uv[2]; uint8_t col[4]; uint8_t bone[4]; uint8_t w[4]; uint32_t cut; };
struct BoneRec { int16_t canon, parent; float t[3], q[4], inv[12]; };
struct CharHdr { char magic[4]; uint32_t version; char name[32]; uint32_t female; float legLen, height, groundY; uint32_t nBones, nLods, layer; char tex[32]; };
#pragma pack(pop)

enum { F_ROOT = 0, F_ADV = 3, F_YAW = 4, F_FOOT = 5, F_TR = 6, F_N = 15 };   // per-frame numbers of a clip
const int MAXB = 84;

struct Clip {
  std::string name;
  int frames = 0, kind = 0, propHand = 0;
  float stride = 0, legLen = 80, netYaw = 0;
  std::vector<uint8_t> moving;      // bones that change during the clip
  std::vector<int16_t> q0, qa;      // every bone once; the moving ones for every frame
  std::vector<float> fl;            // F_N numbers per frame
  float dur() const { return float(frames - 1) / 30.f; }
  float num(float t, int k) const {
    t = std::clamp(t, 0.f, float(frames - 1));
    int i0 = std::min(int(t), frames - 1), i1 = std::min(i0 + 1, frames - 1);
    float f = t - float(i0);
    return fl[size_t(i0) * F_N + k] * (1 - f) + fl[size_t(i1) * F_N + k] * f;
  }
};
struct SV { simd_float4 p, n; float w[4]; uint8_t bone[4]; int nb; };   // a vertex as the skinning loop wants it
struct LodMesh { std::vector<SV> v; std::vector<Vertex> tmpl, tmplFar; MeshRange range; };
struct Character {
  std::string name;
  bool female = false;
  float legLen = 80, height = 1.7f;
  int nBones = 0, head = -1, lHand = -1, rHand = -1, spine = -1, lThigh = -1, rThigh = -1;
  int limb[8] = {-1, -1, -1, -1, -1, -1, -1, -1}, limbEnd[8] = {-1, -1, -1, -1, -1, -1, -1, -1};   // upper arm, forearm (left, right), thigh, calf (left, right): the bone, and the bone at its far end
  std::vector<int16_t> canon, parent;
  std::vector<simd_float3> restT;
  std::vector<simd_quatf> restQ;
  std::vector<simd_float4x4> inv;
  LodMesh lod[3];
};
// the clips one sex uses, by purpose
struct Set {
  std::vector<int> walks, idle, wait, look, talk, listen, phone, sit;
  int jog = -1, run = -1, sprint = -1, start = -1, stop = -1, turnL180 = -1, turnR180 = -1, turnL90 = -1, turnR90 = -1;
  int text = -1, umbrella = -1, bag = -1, drink = -1, photo = -1, wave = -1, clap = -1, cheer = -1, laugh = -1, back = -1;
};
struct Pose { simd_quatf q[MAXB]; float root[3], yaw, tr[9]; };

std::vector<Clip> clips;
std::vector<std::string> boneNames;
std::vector<Character> chars;
Set sets[2];
uint64_t maskL = 0, maskR = 0, maskHead = 0;   // canonical bones of the left arm, the right arm, neck and head (bit sets over two words)
uint64_t maskLhi = 0, maskRhi = 0, maskHeadHi = 0;
MeshRange phoneMesh, cupMesh, bagMesh, caseMesh;
bool loaded = false;

inline bool inMask(uint64_t lo, uint64_t hi, int b) { return b < 64 ? (lo >> b) & 1 : (hi >> (b - 64)) & 1; }
inline uint32_t hash(uint32_t x) { x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16; return x; }
inline float frand(uint32_t &s) { s = s * 1664525u + 1013904223u; return float(hash(s) >> 8) / 16777216.f; }
inline float wrapPi(float a) { return atan2f(sinf(a), cosf(a)); }

int clipId(const std::string &n) { for (size_t i = 0; i < clips.size(); i++) if (clips[i].name == n) return int(i); return -1; }

simd_quatf rdq(const int16_t *p) { return simd_quaternion(p[0] / 32767.f, p[1] / 32767.f, p[2] / 32767.f, p[3] / 32767.f); }
inline simd_quatf mix(simd_quatf a, simd_quatf b, float t) {
  if (simd_dot(a.vector, b.vector) < 0) b.vector = -b.vector;
  return simd_quaternion(simd_fast_normalize(a.vector + (b.vector - a.vector) * t));
}

// the pose of a clip at frame position t (canonical bones)
void evalClip(const Clip &c, float t, Pose &o) {
  int nb = int(boneNames.size());
  t = std::clamp(t, 0.f, float(c.frames - 1));
  int i0 = std::min(int(t), c.frames - 1), i1 = std::min(i0 + 1, c.frames - 1);
  float f = t - float(i0);
  for (int b = 0; b < nb; b++) o.q[b] = rdq(&c.q0[size_t(b) * 4]);
  size_t nm = c.moving.size();
  const int16_t *a = &c.qa[size_t(i0) * nm * 4], *bq = &c.qa[size_t(i1) * nm * 4];
  for (size_t k = 0; k < nm; k++) {
    simd_float4 x = simd_make_float4(a[k * 4], a[k * 4 + 1], a[k * 4 + 2], a[k * 4 + 3]), y = simd_make_float4(bq[k * 4], bq[k * 4 + 1], bq[k * 4 + 2], bq[k * 4 + 3]);
    o.q[c.moving[k]] = simd_quaternion(simd_fast_normalize(x + (y - x) * f));
  }
  const float *p0 = &c.fl[size_t(i0) * F_N], *p1 = &c.fl[size_t(i1) * F_N];
  for (int k = 0; k < 3; k++) o.root[k] = p0[k] + (p1[k] - p0[k]) * f;
  o.yaw = p0[F_YAW] + (p1[F_YAW] - p0[F_YAW]) * f;
  for (int k = 0; k < 9; k++) o.tr[k] = p0[F_TR + k] + (p1[F_TR + k] - p0[F_TR + k]) * f;
}

// the frame of a loop whose feet are where (and moving as) another clip's are: used to pass from one clip into a stride
float matchPhase(const Clip &loop, float foot, float slope) {
  float best = 0, be = 1e9f;
  for (int i = 0; i + 1 < loop.frames; i++) {
    float fi = loop.fl[size_t(i) * F_N + F_FOOT], si = loop.fl[size_t(i + 1) * F_N + F_FOOT] - fi;
    float e = fabsf(fi - foot) + (si * slope < 0 ? 40.f : 0.f);
    if (e < be) { be = e; best = float(i); }
  }
  return best;
}
void setClip(Agent &a, int clip, float blend, float t = 0) {
  if (clip < 0 || a.clip == clip) return;
  a.clip = int16_t(clip); a.t = t; a.blendT = a.posed ? blend : 0;
}
// from one stride into another without breaking step
void setLoop(Agent &a, int clip, float blend) {
  if (clip < 0 || a.clip == clip) return;
  float t = 0;
  if (a.clip >= 0 && clips[size_t(a.clip)].kind == 1) { const Clip &o = clips[size_t(a.clip)]; float f = o.num(a.t, F_FOOT); t = matchPhase(clips[size_t(clip)], f, o.num(std::min(a.t + 1, float(o.frames - 1)), F_FOOT) - f); }
  setClip(a, clip, blend, t);
}
float speedOf(const Clip &c) { return c.stride * 0.01f / std::max(0.1f, c.dur()); }

// ---------------------------------------------------------------- per-frame work list
struct Job {
  Agent *a; const Character *c;
  int lod; bool farTmpl;
  float dt, lookYaw, lookPitch;
  simd_float4x4 model;
  Vertex *out;
  uint32_t vbase;
  int prop;                       // 1 phone, 2 cup, 3 bag
  bool umbrella;
  bool thrown; float ground, scale; simd_float3x3 rot;   // knocked down: the limbs are limp (the trunk's turn in the world, for gravity)
  simd_float4x4 handL, handR; simd_float3 head;
};
std::vector<Job> jobs;
Camera cam;
float now = 0, camTan = 0.55f;
V3 camFwd = {0, 0, 1};
struct GroupAcc { V3 sum = {0, 0, 0}, mid = {0, 0, 0}; int n = 0, last = 0; };
std::unordered_map<uint32_t, GroupAcc> groups;
int frameNo = 0;
double statWall = 0, statCpu = 0, statPose = 0; long statFrames = 0, statPeople = 0, statVerts = 0, statLod[3] = {0, 0, 0}; double statWorst = 0;

simd_float4x4 local(simd_quatf q, simd_float3 t) { simd_float4x4 m = simd_matrix4x4(q); m.columns[3] = simd_make_float4(t.x, t.y, t.z, 1); return m; }
simd_float4x4 rotY(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(c, 0, -s, 0), simd_make_float4(0, 1, 0, 0), simd_make_float4(s, 0, c, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 rotX(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(1, 0, 0, 0), simd_make_float4(0, c, s, 0), simd_make_float4(0, -s, c, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 rotZ(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(c, s, 0, 0), simd_make_float4(-s, c, 0, 0), simd_make_float4(0, 0, 1, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 xlate(V3 p) { simd_float4x4 m = matrix_identity_float4x4; m.columns[3] = simd_make_float4(p.x, p.y, p.z, 1); return m; }

double threadCpu() { timespec ts; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts); return double(ts.tv_sec) * 1e3 + double(ts.tv_nsec) * 1e-6; }
double wallMs() { timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return double(ts.tv_sec) * 1e3 + double(ts.tv_nsec) * 1e-6; }

// pose one person and skin their mesh; runs on any core
void runJob(void *, size_t index) {
  Job &j = jobs[index];
  Agent &a = *j.a;
  const Character &c = *j.c;
  const Set &S = sets[c.female];
  int nb = int(boneNames.size());
  Pose P;
  const Clip &cl = clips[size_t(a.clip)];
  evalClip(cl, a.t, P);
  if (cl.kind == 3) P.yaw *= a.turnScale;
  // ease out of whatever was showing before
  if (a.posed && a.blendT > 0) {
    float k = std::min(1.f, j.dt / a.blendT);
    for (int b = 0; b < nb; b++) P.q[b] = mix(rdq(a.snap[b]), P.q[b], k);
    for (int i = 0; i < 3; i++) P.root[i] = a.snapRoot[i] + (P.root[i] - a.snapRoot[i]) * k;
    for (int i = 0; i < 9; i++) P.tr[i] = a.snapTr[i] + (P.tr[i] - a.snapTr[i]) * k;
    P.yaw = a.snapYaw + (P.yaw - a.snapYaw) * k;
    a.blendT = std::max(0.f, a.blendT - j.dt);
  } else a.blendT = 0;
  for (int b = 0; b < nb; b++) { simd_float4 v = P.q[b].vector * 32767.f; a.snap[b][0] = int16_t(v.x); a.snap[b][1] = int16_t(v.y); a.snap[b][2] = int16_t(v.z); a.snap[b][3] = int16_t(v.w); }
  memcpy(a.snapRoot, P.root, sizeof(P.root)); memcpy(a.snapTr, P.tr, sizeof(P.tr)); a.snapYaw = P.yaw;
  a.posed = true;
  // arm actions laid over the body: something carried, then the umbrella
  if (a.over >= 0 && a.overW > 0.01f) {
    Pose O; evalClip(clips[size_t(a.over)], a.overT, O);
    bool both = a.carry == C_TEXT, left = a.carry == C_BAG && clips[size_t(a.over)].propHand == 2;
    for (int b = 0; b < nb; b++) {
      bool in = left ? inMask(maskL, maskLhi, b) : inMask(maskR, maskRhi, b);
      if (both && (inMask(maskHead, maskHeadHi, b) || inMask(maskL, maskLhi, b))) in = true;
      if (in) P.q[b] = mix(P.q[b], O.q[b], a.overW);
    }
  }
  if (S.umbrella >= 0 && a.umbW > 0.01f) {
    Pose O; evalClip(clips[size_t(S.umbrella)], a.umbT, O);
    for (int b = 0; b < nb; b++) if (inMask(maskL, maskLhi, b)) P.q[b] = mix(P.q[b], O.q[b], a.umbW);
  }
  // skeleton: rotations from the clip, lengths from the character; hips and spine keep the capture's own offsets
  simd_float4x4 Wm[MAXB];
  simd_float4 pal[MAXB][3];
  simd_float3 lastDir[8]; for (auto &ld : lastDir) ld = simd_make_float3(0, -1, 0);
  float ls = c.legLen / cl.legLen;
  for (int b = 0; b < c.nBones; b++) {
    int cn = c.canon[size_t(b)];
    simd_quatf q = cn >= 0 ? P.q[cn] : c.restQ[size_t(b)];
    simd_float3 t = c.restT[size_t(b)];
    if (b == c.spine) t = simd_make_float3(P.tr[0], P.tr[1], P.tr[2]) * ls;
    else if (b == c.lThigh) t = simd_make_float3(P.tr[3], P.tr[4], P.tr[5]) * ls;
    else if (b == c.rThigh) t = simd_make_float3(P.tr[6], P.tr[7], P.tr[8]) * ls;
    if (b == 0) { t = simd_make_float3(P.root[0], P.root[1], P.root[2]) * ls; q = simd_mul(simd_quaternion(P.yaw, simd_make_float3(0, 1, 0)), q); }
    simd_float4x4 L = local(q, t);
    Wm[b] = c.parent[size_t(b)] >= 0 ? simd_mul(Wm[c.parent[size_t(b)]], L) : L;
    if (j.thrown) for (int k = 0; k < 8; k++) if (c.limb[k] == b && c.limbEnd[k] > b) {
      // A limp limb: its far end is a weight on a string from the joint. It keeps the speed it had, falls, cannot go through the
      // ground or bend further than a joint bends, and the bone is turned to point at it.
      simd_float3 J = simd_make_float3(Wm[b].columns[3].x, Wm[b].columns[3].y, Wm[b].columns[3].z);
      simd_float3 e0 = c.restT[size_t(c.limbEnd[k])], off = simd_make_float3(Wm[b].columns[0].x, Wm[b].columns[0].y, Wm[b].columns[0].z) * e0.x + simd_make_float3(Wm[b].columns[1].x, Wm[b].columns[1].y, Wm[b].columns[1].z) * e0.y + simd_make_float3(Wm[b].columns[2].x, Wm[b].columns[2].y, Wm[b].columns[2].z) * e0.z;
      float Lc = simd_length(off);
      if (Lc < 1) break;
      simd_float3 d0 = off / Lc;
      simd_float4 jw4 = simd_mul(j.model, simd_make_float4(J.x * 0.01f, J.y * 0.01f, J.z * 0.01f, 1));
      simd_float3 Jw = simd_make_float3(jw4.x, jw4.y, jw4.z), d0w = simd_mul(j.rot, d0);
      float Lw = Lc * 0.01f * j.scale;
      simd_float3 x = simd_make_float3(a.ragP[k][0], a.ragP[k][1], a.ragP[k][2]), xp = simd_make_float3(a.ragQ[k][0], a.ragQ[k][1], a.ragQ[k][2]);
      if (!a.ragInit) x = xp = Jw + d0w * Lw;
      float dts = std::min(j.dt, 1 / 30.f);
      simd_float3 xn = x + (x - xp) * 0.975f + simd_make_float3(0, -9.81f * dts * dts, 0);
      simd_float3 dw = xn - Jw; float dl = simd_length(dw); dw = dl > 1e-5f ? dw / dl : d0w;
      // how far a joint goes: an arm swings almost anywhere but not through the chest, a thigh not past the horizontal behind, an elbow or a knee not double
      simd_float3 ref = (k & 1) ? lastDir[k - 1] : simd_mul(j.rot, simd_make_float3(0, -1, 0));
      float lim = (k & 1) ? -0.80f : k < 4 ? -0.85f : -0.10f, cd = simd_dot(dw, ref);
      if (cd < lim) { simd_float3 perp = dw - ref * cd; float pl = simd_length(perp); perp = pl > 1e-4f ? perp / pl : simd_mul(j.rot, simd_make_float3(0, 0, 1)); dw = ref * lim + perp * sqrtf(1 - lim * lim); }
      xn = Jw + dw * Lw;
      float floorY = j.ground + ((k & 1) ? 0.07f : 0.1f);
      if (xn.y < floorY) { xn.y = floorY; simd_float3 d2 = xn - Jw; float l2 = simd_length(d2); if (l2 > 1e-5f) { dw = d2 / l2; xn = Jw + dw * Lw; } x = x + (xn - x) * 0.6f; }   // lying on the road: it drags
      a.ragQ[k][0] = x.x; a.ragQ[k][1] = x.y; a.ragQ[k][2] = x.z; a.ragP[k][0] = xn.x; a.ragP[k][1] = xn.y; a.ragP[k][2] = xn.z;
      lastDir[k] = dw;
      simd_float3 d1 = simd_mul(simd_transpose(j.rot), dw);
      d1 = simd_normalize(d0 + (d1 - d0) * a.rag + simd_make_float3(1e-5f, 0, 0));
      simd_quatf R = simd_quaternion(d0, d1);
      simd_float4x4 Rm = simd_matrix4x4(R);
      simd_float4 o = Wm[b].columns[3];
      Wm[b] = simd_mul(Rm, Wm[b]); Wm[b].columns[3] = o;
      break;
    }
    if (b == c.head && (fabsf(j.lookYaw) > 0.01f || fabsf(j.lookPitch) > 0.01f)) {   // the head turns to look, about its own joint
      simd_float4 o = Wm[b].columns[3];
      simd_float4x4 R = simd_mul(rotY(j.lookYaw + P.yaw), simd_mul(rotX(j.lookPitch), rotY(-P.yaw)));
      Wm[b] = simd_mul(R, Wm[b]);
      Wm[b].columns[3] = o;
    }
    simd_float4x4 M = simd_mul(Wm[b], c.inv[size_t(b)]);
    for (int r = 0; r < 3; r++) pal[b][r] = simd_make_float4(M.columns[0][r], M.columns[1][r], M.columns[2][r], M.columns[3][r]) * simd_make_float4(0.01f, 0.01f, 0.01f, 0.01f);
  }
  if (j.thrown) a.ragInit = true;
  auto hand = [&](int b) { simd_float4x4 m = b >= 0 ? Wm[b] : matrix_identity_float4x4; m.columns[3] = simd_make_float4(m.columns[3].x * 0.01f, m.columns[3].y * 0.01f, m.columns[3].z * 0.01f, 1); return m; };
  j.handL = hand(c.lHand); j.handR = hand(c.rHand);
  j.head = c.head >= 0 ? simd_make_float3(Wm[c.head].columns[3].x, Wm[c.head].columns[3].y, Wm[c.head].columns[3].z) * 0.01f : simd_make_float3(0, 1.6f, 0);
  // skin
  const LodMesh &m = c.lod[j.lod];
  const std::vector<Vertex> &tm = j.farTmpl ? m.tmplFar : m.tmpl;
  size_t n = m.v.size();
  memcpy(j.out, tm.data(), n * sizeof(Vertex));
  for (size_t i = 0; i < n; i++) {
    const SV &v = m.v[i];
    simd_float4 r0 = pal[v.bone[0]][0] * v.w[0], r1 = pal[v.bone[0]][1] * v.w[0], r2 = pal[v.bone[0]][2] * v.w[0];
    for (int k = 1; k < v.nb; k++) { r0 += pal[v.bone[k]][0] * v.w[k]; r1 += pal[v.bone[k]][1] * v.w[k]; r2 += pal[v.bone[k]][2] * v.w[k]; }
    Vertex &o = j.out[i];
    o.p[0] = simd_dot(r0, v.p); o.p[1] = simd_dot(r1, v.p); o.p[2] = simd_dot(r2, v.p);
    simd_float3 nn = simd_fast_normalize(simd_make_float3(simd_dot(r0, v.n), simd_dot(r1, v.n), simd_dot(r2, v.n))) * 127.f;
    o.n[0] = int8_t(nn.x); o.n[1] = int8_t(nn.y); o.n[2] = int8_t(nn.z);
  }
}

bool readAll(const std::string &path, std::vector<uint8_t> &d) {
  FILE *f = fopen(path.c_str(), "rb");
  if (!f) return false;
  fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
  d.resize(size_t(std::max(0L, n)));
  bool ok = n > 0 && fread(d.data(), 1, size_t(n), f) == size_t(n);
  fclose(f);
  return ok;
}
struct Rd {   // bounds-checked reader: a short or damaged file reads as failure, never as someone else's memory
  const std::vector<uint8_t> &d; size_t at = 0; bool ok = true;
  template <class T> bool get(T *o, size_t n = 1) { if (!ok || n > (d.size() - at) / sizeof(T)) { ok = false; return false; } memcpy(o, d.data() + at, n * sizeof(T)); at += n * sizeof(T); return true; }
};
}  // namespace

bool ready() { return loaded; }

bool load(Scene &S, const char *dir) {
  std::string base = dir;
  std::vector<uint8_t> d;
  if (!readAll(base + "/clips.bin", d)) return false;
  {
    Rd r{d};
    uint32_t head[4];
    if (!r.get(head, 4) || head[0] != 0x4C43534E || head[2] > MAXB || head[2] < 20) return false;
    for (uint32_t i = 0; i < head[2]; i++) { char nm[32]; if (!r.get(nm, 32)) return false; nm[31] = 0; boneNames.push_back(nm); }
    for (uint32_t i = 0; i < head[3]; i++) {
      ClipHdr h; uint32_t nm = 0;
      if (!r.get(&h) || !r.get(&nm) || h.frames < 2 || h.frames > 100000 || nm > head[2]) return false;
      Clip c;
      h.name[39] = 0; c.name = h.name; c.frames = int(h.frames); c.kind = int(h.kind); c.propHand = int(h.propHand);
      c.stride = h.stride; c.legLen = std::max(10.f, h.legLen); c.netYaw = h.netYaw;
      c.moving.resize(nm); c.q0.resize(size_t(head[2]) * 4); c.fl.resize(size_t(h.frames) * F_N); c.qa.resize(size_t(h.frames) * nm * 4);
      if (!r.get(c.moving.data(), nm) || !r.get(c.q0.data(), c.q0.size()) || !r.get(c.fl.data(), c.fl.size()) || !r.get(c.qa.data(), c.qa.size())) return false;
      for (uint8_t b : c.moving) if (b >= head[2]) return false;
      clips.push_back(std::move(c));
    }
  }
  int nb = int(boneNames.size());
  for (int b = 0; b < nb; b++) {
    const std::string &n = boneNames[size_t(b)];
    auto has = [&](const char *k) { return n.find(k) != std::string::npos; };
    uint64_t bit = 1ull << (b & 63);
    bool arm = has("Clavicle") || has("UpperArm") || has("Forearm") || has("Hand") || has("Finger");
    if (arm && has(" L ")) (b < 64 ? maskL : maskLhi) |= bit;
    if (arm && has(" R ")) (b < 64 ? maskR : maskRhi) |= bit;
    if (n == "Bip01 Head" || n == "Bip01 Neck") (b < 64 ? maskHead : maskHeadHi) |= bit;
  }
  for (int sx = 0; sx < 2; sx++) {
    Set &s = sets[sx];
    std::string p = sx ? "f_" : "m_";
    auto id = [&](const char *n) { return clipId(p + n); };
    auto add = [&](std::vector<int> &v, std::initializer_list<const char *> names) { for (const char *n : names) { int i = id(n); if (i >= 0) v.push_back(i); } };
    add(s.walks, {"walk_stroll_02", "walk_stroll_01", "walk_slow_01", "walk_slow_02", "walk_neutral_01", "walk_neutral_02", "walk_neutral_03", "walk_fast_01", "walk_fast_02"});
    std::sort(s.walks.begin(), s.walks.end(), [](int a, int b) { return speedOf(clips[size_t(a)]) < speedOf(clips[size_t(b)]); });
    add(s.idle, {"idle_neutral_01", "idle_neutral_02", "idle_neutral_03", "idle_breathe_01"});
    add(s.wait, {"idle_waiting_01", "idle_waiting_02", "idle_look_around_01", "idle_shake_leg_01", "idle_scratch_head_01", "idle_yawn_01", "idle_neutral_02", "idle_touch_hair_01"});
    add(s.look, {"idle_look_around_01", "idle_look_around_02", "idle_neutral_01", "idle_waiting_01"});
    add(s.talk, {"gestic_talk_neutral_01", "gestic_talk_neutral_02", "gestic_talk_relaxed_01"});
    add(s.listen, {"gestic_listen_neutral_01", "gestic_listen_relaxed_01"});
    add(s.phone, {"cell_phone_talk_01", "cell_phone_talk_02", "cell_phone_listen_01"});
    add(s.sit, {"sit_chair_idle_neutral_01", "sit_chair_idle_look_around", "sit_chair_idle_waiting_01"});
    s.jog = id("run_slow_01"); s.run = id("run_neutral_01"); s.sprint = id("run_fast_01"); s.start = id("walk_start"); s.stop = id("walk_stop");
    s.turnL180 = id("turn_left_180"); s.turnR180 = id("turn_right_180"); s.turnL90 = id("turn_left_90"); s.turnR90 = id("turn_right_90");
    s.text = id("cell_phone_textmessage"); s.umbrella = id("umbrella_idle_01"); s.bag = id(sx ? "hold_bag_idle_01" : "hold_bag_idle"); s.drink = id("drink_idle");
    s.photo = id("take_picture"); s.wave = id("wave_01"); s.clap = id("claphands_01"); s.cheer = id("cheer_01"); s.laugh = id("gestic_laugh_low"); s.back = id("walk_slow_01");
    if (s.walks.empty() || s.idle.empty() || s.run < 0 || s.jog < 0) { fprintf(stderr, "people: the clip set is incomplete\n"); return false; }
    if (s.sprint < 0) s.sprint = s.run;
    if (s.wait.empty()) s.wait = s.idle; if (s.look.empty()) s.look = s.idle; if (s.talk.empty()) s.talk = s.idle; if (s.listen.empty()) s.listen = s.idle; if (s.phone.empty()) s.phone = s.idle; if (s.sit.empty()) s.sit = s.idle;
  }
  // characters
  std::vector<uint8_t> listData;
  if (!readAll(base + "/characters.txt", listData)) return false;
  std::string list(listData.begin(), listData.end());
  size_t at = 0;
  while (at < list.size()) {
    size_t e = list.find('\n', at); if (e == std::string::npos) e = list.size();
    std::string file = list.substr(at, e - at); at = e + 1;
    if (file.empty() || !readAll(base + "/" + file, d)) continue;
    Rd r{d};
    CharHdr h;
    if (!r.get(&h) || memcmp(h.magic, "NSPK", 4) != 0 || h.nBones > MAXB || h.nBones < 20 || h.nLods != 3) { fprintf(stderr, "people: %s is not a character file\n", file.c_str()); continue; }
    Character c;
    h.name[31] = 0; h.tex[31] = 0;
    c.name = h.name; c.female = h.female != 0; c.legLen = h.legLen; c.height = h.height; c.nBones = int(h.nBones);
    std::vector<BoneRec> bones(h.nBones);
    if (!r.get(bones.data(), h.nBones)) continue;
    bool bad = false;
    for (int b = 0; b < c.nBones; b++) {
      const BoneRec &br = bones[size_t(b)];
      if (br.parent >= b || br.canon >= nb) bad = true;
      c.canon.push_back(br.canon); c.parent.push_back(br.parent);
      c.restT.push_back(simd_make_float3(br.t[0], br.t[1], br.t[2])); c.restQ.push_back(simd_quaternion(br.q[0], br.q[1], br.q[2], br.q[3]));
      simd_float4x4 m = matrix_identity_float4x4;
      for (int k = 0; k < 4; k++) m.columns[k] = simd_make_float4(br.inv[k * 3], br.inv[k * 3 + 1], br.inv[k * 3 + 2], k == 3 ? 1.f : 0.f);
      c.inv.push_back(m);
      const std::string &bn = br.canon >= 0 ? boneNames[size_t(br.canon)] : std::string();
      if (bn == "Bip01 Head") c.head = b; else if (bn == "Bip01 L Hand") c.lHand = b; else if (bn == "Bip01 R Hand") c.rHand = b;
      else if (bn == "Bip01 Spine") c.spine = b; else if (bn == "Bip01 L Thigh") c.lThigh = b; else if (bn == "Bip01 R Thigh") c.rThigh = b;
      static const char *LIMB[8][2] = {{"Bip01 L UpperArm", "Bip01 L Forearm"}, {"Bip01 L Forearm", "Bip01 L Hand"}, {"Bip01 R UpperArm", "Bip01 R Forearm"}, {"Bip01 R Forearm", "Bip01 R Hand"},
                                       {"Bip01 L Thigh", "Bip01 L Calf"}, {"Bip01 L Calf", "Bip01 L Foot"}, {"Bip01 R Thigh", "Bip01 R Calf"}, {"Bip01 R Calf", "Bip01 R Foot"}};
      for (int k = 0; k < 8; k++) { if (bn == LIMB[k][0]) c.limb[k] = b; if (bn == LIMB[k][1]) c.limbEnd[k] = b; }
    }
    if (bad || c.canon[0] != 0) continue;
    // the picture layer this character's column lives in (the renderer loads model pictures relative to its models folder)
    std::string tex = std::string("../people_packed/") + h.tex;
    int layer = -1;
    for (size_t i = 0; i < S.modelTex.size(); i++) if (S.modelTex[i] == tex) layer = int(i);
    if (layer < 0) { S.modelTex.push_back(tex); layer = int(S.modelTex.size()) - 1; }
    for (int l = 0; l < 3 && !bad; l++) {
      uint32_t n[3];
      if (!r.get(n, 3) || n[0] > 200000 || n[1] > 2000000) { bad = true; break; }
      std::vector<PVert> pv(n[0]); std::vector<uint32_t> ix(n[1]);
      if (!r.get(pv.data(), n[0]) || !r.get(ix.data(), n[1])) { bad = true; break; }
      LodMesh &m = c.lod[l];
      for (const PVert &p : pv) {
        SV v;
        v.p = simd_make_float4(p.p[0], p.p[1], p.p[2], 1); v.n = simd_make_float4(p.n[0], p.n[1], p.n[2], 0);
        v.nb = 0;
        for (int k = 0; k < 4; k++) { v.bone[k] = uint8_t(std::min<int>(p.bone[k], c.nBones - 1)); v.w[k] = p.w[k] / 255.f; if (p.w[k]) v.nb = k + 1; }
        if (!v.nb) { v.nb = 1; v.w[0] = 1; }
        m.v.push_back(v);
        Vertex t = {};
        t.mat = p.cut ? MAT_TREECUT : MAT_TREE;
        t.col[0] = t.col[1] = t.col[2] = p.cut ? 212 : 255;   // (the cut-out material brightens its picture by half: taken back out here)
        t.col[3] = uint8_t(layer);
        t.uv[0] = p.uv[0]; t.uv[1] = p.uv[1];
        m.tmpl.push_back(t);
        t.mat = MAT_PLAIN; t.col[0] = p.col[0]; t.col[1] = p.col[1]; t.col[2] = p.col[2]; t.col[3] = 217;
        m.tmplFar.push_back(t);
      }
      for (uint32_t i : ix) if (i >= n[0]) bad = true;
      m.range.first = uint32_t(S.idx.size()); m.range.count = n[1];
      S.idx.insert(S.idx.end(), ix.begin(), ix.end());   // (indices are relative to the person's own block of vertices: drawn with a base vertex)
    }
    if (bad) { fprintf(stderr, "people: %s is damaged\n", file.c_str()); continue; }
    chars.push_back(std::move(c));
  }
  if (chars.size() < 2) return false;
  // things in hands
  using namespace mb;
  phoneMesh.first = uint32_t(S.idx.size());
  box(S, v3(0, 0, 0), 0.068f, 0.142f, 0.008f, 0, {hex(0x101114), 0.35f}, 0, true);
  quad(S, v3(-0.031f, -0.066f, 0.0045f), v3(0.031f, -0.066f, 0.0045f), v3(0.031f, 0.066f, 0.0045f), v3(-0.031f, 0.066f, 0.0045f), v3(0, 0, 1), {hex(0x0a0c10), 0.15f, MAT_PLAIN, hex(0xcfe0ff), 1.4f});
  phoneMesh.count = uint32_t(S.idx.size()) - phoneMesh.first;
  cupMesh.first = uint32_t(S.idx.size());
  for (int i = 0; i < 10; i++) {
    float a0 = float(i) / 10 * 2 * PI, a1 = float(i + 1) / 10 * 2 * PI;
    V3 n0 = v3(cosf(a0), 0, sinf(a0)), n1 = v3(cosf(a1), 0, sinf(a1));
    Surf side{hex(0xe9e4da), 0.6f}, lid{hex(0x2a2420), 0.5f};
    uint32_t i0 = addVert(S, n0 * 0.03f + v3(0, -0.055f, 0), n0, side), i1 = addVert(S, n1 * 0.03f + v3(0, -0.055f, 0), n1, side), i2 = addVert(S, n1 * 0.04f + v3(0, 0.055f, 0), n1, side), i3 = addVert(S, n0 * 0.04f + v3(0, 0.055f, 0), n0, side);
    S.idx.insert(S.idx.end(), {i0, i2, i1, i0, i3, i2});
    tri(S, v3(0, 0.058f, 0), n1 * 0.041f + v3(0, 0.056f, 0), n0 * 0.041f + v3(0, 0.056f, 0), v3(0, 1, 0), lid);
  }
  cupMesh.count = uint32_t(S.idx.size()) - cupMesh.first;
  bagMesh.first = uint32_t(S.idx.size());   // a shopping bag hanging from the hand: origin at the grip
  box(S, v3(0, -0.36f, 0), 0.30f, 0.34f, 0.11f, 0, {hex(0xffffff), 0.7f}, 0, true);
  for (float sx : {-0.07f, 0.07f}) box(S, v3(sx, -0.1f, 0), 0.006f, 0.2f, 0.006f, 0, {hex(0x202020), 0.6f}, 0, true);
  bagMesh.count = uint32_t(S.idx.size()) - bagMesh.first;
  caseMesh.first = uint32_t(S.idx.size());   // a briefcase
  box(S, v3(0, -0.24f, 0), 0.40f, 0.29f, 0.09f, 0, {hex(0x1a1512), 0.45f}, 0, true);
  box(S, v3(0, -0.06f, 0), 0.11f, 0.012f, 0.02f, 0, {hex(0x0c0c0c), 0.4f}, 0, true);
  for (float sx : {-0.05f, 0.05f}) box(S, v3(sx, -0.08f, 0), 0.012f, 0.05f, 0.02f, 0, {hex(0x0c0c0c), 0.4f}, 0, true);
  caseMesh.count = uint32_t(S.idx.size()) - caseMesh.first;
  loaded = true;
  if (getenv("NS_DEBUG") || getenv("NS_STATS")) {
    size_t cb = 0, vb = 0;
    for (auto &c : clips) cb += c.qa.size() * 2 + c.q0.size() * 2 + c.fl.size() * 4;
    for (auto &c : chars) for (auto &l : c.lod) vb += l.v.size() * (sizeof(SV) + 2 * sizeof(Vertex)) + l.range.count * 4;
    fprintf(stderr, "people: %zu characters, %zu clips (%.1f MB of motion, %.1f MB of meshes)\n", chars.size(), clips.size(), cb / 1048576.0, vb / 1048576.0);
  }
  occupants::build(S);   // the people who sit in and on vehicles (occupants.inc)
  return true;
}

void spawn(Agent &a, uint32_t seed, Kind kind, uint32_t group, int slot, int n) {
  if (!loaded) return;
  a = Agent();
  for (auto &q : a.snap) { q[0] = q[1] = q[2] = 0; q[3] = 32767; }
  a.seed = hash(seed * 2654435761u + 77u) | 1u; a.group = group; a.slot = uint8_t(slot); a.groupN = uint8_t(std::max(1, n));
  uint32_t r = a.seed;
  static const int force = getenv("NS_PEDCHAR") ? atoi(getenv("NS_PEDCHAR")) : -1;
  uint32_t base = group ? hash(group) : hash(a.seed);
  a.chr = int16_t(force >= 0 ? size_t(force) % chars.size() : (base + uint32_t(slot) * 5u) % chars.size());
  const Character &c = chars[size_t(a.chr)];
  const Set &S = sets[c.female];
  // heights of a Japanese street rather than of the (tall) originals
  float want = c.female ? 1.52f + 0.13f * frand(r) : 1.63f + 0.15f * frand(r);
  a.scale = want / std::max(1.2f, c.height);
  a.umb = frand(r) < 0.72f;
  a.pace = 0.95f + 0.12f * frand(r);
  float k = frand(r);
  size_t nw = S.walks.size();
  // mostly an ordinary walk; some stroll, some hurry
  size_t wi = k < 0.08f ? 0 : k < 0.2f ? std::min(nw - 1, size_t(1 + frand(r) * 2.99f)) : k < 0.86f ? std::min(nw - 1, size_t(nw * 0.45f + frand(r) * nw * 0.33f)) : nw - 1 - size_t(frand(r) * 1.99f);
  a.walkClip = int16_t(S.walks[std::min(nw - 1, wi)]);
  a.role = R_WALK;
  float cr = frand(r);
  switch (kind) {
    case K_JOGGER: a.role = R_JOG; a.walkClip = int16_t(frand(r) < 0.6f ? S.jog : S.run); a.umb = false; break;
    case K_GROUP: {
      uint32_t g = hash(group ^ 0x9e3779b9u) % 100;
      if (g < 52 || n < 2) a.role = R_TALK;
      else if (g < 64 && n == 2) a.role = slot == 0 ? R_PHOTO : R_POSE;
      else a.role = cr < 0.28f ? R_PHONE : cr < 0.56f ? R_TEXT : cr < 0.7f ? R_DRINK : R_WAIT;
      break;
    }
    case K_AUDIENCE: a.role = R_WATCH; break;
    case K_SITTER: a.role = R_SIT; a.umb = true; a.scale = std::max(a.scale, 0.97f); break;
    default: a.carry = cr < 0.11f ? C_PHONE : cr < 0.22f ? C_TEXT : cr < 0.42f ? C_BAG : C_NONE; break;
  }
  static const char *forceRole = getenv("NS_PEDROLE");
  if (forceRole && kind != K_JOGGER) { int v = atoi(forceRole); if (v >= 100) { a.role = R_WALK; a.carry = uint8_t(v - 100); } else if (kind == K_GROUP) a.role = uint8_t(v); }
  if (a.carry == C_TEXT) a.walkClip = int16_t(S.walks[std::min(nw - 1, size_t(1 + frand(r) * 2.5f))]);   // nobody strides out while typing
  a.speed = speedOf(clips[size_t(a.walkClip)]) * a.scale * a.pace * c.legLen / clips[size_t(a.walkClip)].legLen;
  a.overT = frand(r) * 300; a.umbT = frand(r) * 600;
}

float walk(Agent &a, float dt, bool want, float faceErr, float *turned) {
  *turned = 0;
  if (!loaded || a.chr < 0) return want ? a.speed * dt : 0;
  a.walked = true;
  const Character &c = chars[size_t(a.chr)];
  const Set &S = sets[c.female];
  bool jog = a.role == R_JOG;
  auto travel = [&](const Clip &cl, float t0, float t1) { return (cl.num(t1, F_ADV) - cl.num(t0, F_ADV)) * 0.01f * a.scale * c.legLen / cl.legLen; };
  switch (a.state) {
    case S_STAND: {
      if (fabsf(faceErr) > 0.7f && a.age > 0.6f && S.turnL180 >= 0 && S.turnR180 >= 0 && S.turnL90 >= 0 && S.turnR90 >= 0) {
        bool big = fabsf(faceErr) > 2.2f;
        int t = faceErr > 0 ? (big ? S.turnL180 : S.turnL90) : (big ? S.turnR180 : S.turnR90);
        a.turnScale = fabsf(faceErr) / std::max(0.3f, fabsf(clips[size_t(t)].netYaw));
        a.clip = -1; setClip(a, t, 0.25f); a.state = S_TURN;
      } else if (want) {
        if (jog || S.start < 0) { setClip(a, a.walkClip, 0.3f); a.state = S_WALK; }
        else { a.clip = -1; setClip(a, S.start, 0.22f); a.state = S_START; }
        a.waitT = 0;
      }
      return 0;
    }
    case S_START:
    case S_STOP: {
      const Clip &cl = clips[size_t(a.clip)];
      float t0 = a.t;
      // these two clips were captured at an ordinary walking pace: someone strolling plays them slower, so they do not lurch
      const Clip &wk = clips[size_t(a.walkClip)];
      int e0 = a.state == S_START ? cl.frames - 8 : 0;
      float vClip = (cl.fl[size_t(e0 + 7) * F_N + F_ADV] - cl.fl[size_t(e0) * F_N + F_ADV]) / 7 * 30, vWalk = wk.stride / std::max(0.1f, wk.dur());
      float rate = cl.frames > 12 && vClip > 10 ? std::clamp(vWalk / vClip, 0.5f, 1.25f) : 1.f;
      a.t = std::min(a.t + dt * 30 * a.pace * rate, float(cl.frames - 1));
      float d = travel(cl, t0, a.t);
      if (a.t >= float(cl.frames - 1) - 1e-3f) {
        if (a.state == S_START) {
          float f = cl.num(a.t, F_FOOT), sl = f - cl.num(a.t - 1, F_FOOT);
          setClip(a, a.walkClip, 0.25f, matchPhase(clips[size_t(a.walkClip)], f, sl));
          a.state = S_WALK; a.waitT = 0;
        } else a.state = S_STAND;
      }
      return d;
    }
    case S_WALK: {
      if (a.clip != a.walkClip) setLoop(a, a.walkClip, 0.3f);
      const Clip &cl = clips[size_t(a.clip)];
      float t0 = a.t, t1 = a.t + dt * 30 * a.pace, d;
      float last = float(cl.frames - 1);
      if (t1 >= last) { d = travel(cl, t0, last) + travel(cl, 0, t1 - last); t1 -= last; } else d = travel(cl, t0, t1);
      a.t = t1;
      if (!want) {
        if (jog || S.stop < 0) a.state = S_STAND;
        else {   // break into the stopping steps when the feet are where that clip begins
          const Clip &st = clips[size_t(S.stop)];
          float f = cl.num(a.t, F_FOOT), sl = cl.num(std::min(a.t + 1, last), F_FOOT) - f, f0 = st.fl[F_FOOT], s0 = st.fl[F_N + F_FOOT] - f0;
          a.waitT += dt;
          if ((fabsf(f - f0) < 7 && sl * s0 >= 0) || a.waitT > cl.dur()) { a.clip = -1; setClip(a, S.stop, 0.25f); a.state = S_STOP; a.waitT = 0; }
        }
      } else a.waitT = 0;
      return d;
    }
    case S_TURN: {
      const Clip &cl = clips[size_t(a.clip)];
      a.t += dt * 30;
      if (a.t >= float(cl.frames - 1)) {
        *turned = cl.netYaw * a.turnScale;
        a.snapYaw -= *turned;   // the heading takes the turn over from the clip
        a.state = S_STAND; a.t = float(cl.frames - 1);
      }
      return 0;
    }
  }
  return 0;
}

float groupFacing(const Agent &a, simd_float3 pos, float heading) {
  if (!loaded || !a.group || (a.role != R_TALK && a.role != R_PHOTO && a.role != R_POSE)) return heading;
  GroupAcc &g = groups[a.group];
  if (g.last != frameNo) { if (g.n > 1) g.mid = g.sum / float(g.n); g.sum = v3(0, 0, 0); g.n = 0; g.last = frameNo; }
  g.sum += pos; g.n++;
  V3 to = g.mid - pos;
  if (g.mid.x == 0 && g.mid.z == 0) return heading;
  if (to.x * to.x + to.z * to.z < 0.01f) return heading;
  return atan2f(to.x, to.z);
}

void begin(const Camera &c, float time) {
  cam = c; now = time; frameNo++;
  static const char *pc = getenv("NS_PEDCAM");   // test shots: the free camera the picture is taken from ("x,y,z,tx,ty,tz"), which the simulation does not know about
  if (pc) { float v[6]; if (sscanf(pc, "%f,%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) { cam.pos = simd_make_float3(v[0], v[1], v[2]); cam.target = simd_make_float3(v[3], v[4], v[5]); cam.fovY = 55; } }
  const Camera &c2 = cam;
  V3 f = c2.target - c2.pos; float l = simd_length(f);
  camFwd = l > 1e-4f ? f / l : v3(0, 0, 1);
  camTan = tanf(std::clamp(c2.fovY, 5.f, 120.f) * PI / 360.f);
  jobs.clear();
}

void pose(Agent &a, const Frame &f) {
  if (!loaded || a.chr < 0) return;
  double tp0 = wallMs();
  const Character &c = chars[size_t(a.chr)];
  const Set &S = sets[c.female];
  if (f.thrown) {   // knocked down: the pose they were struck in, going limp; the trunk is the physics' (crash_sim.inc)
    if (a.clip < 0) a.clip = int16_t(S.idle[0]);
    if (a.rag <= 0) a.ragInit = false;
    a.rag = std::min(1.f, a.rag + f.dt * 9);
    a.walked = false; a.state = S_STAND; a.overW = 0; a.umbW = 0; a.lookYaw *= 0.8f; a.lookPitch *= 0.8f; a.blendT = 0;
    V3 to = f.pos + v3(0, 0.4f, 0) - cam.pos;
    float dist = simd_length(to), ahead = simd_dot(to, camFwd);
    bool seen = dist < 6 || (dist < 100 && ahead > -2 && simd_length(to - camFwd * ahead) < ahead * camTan * 2.6f + 4);
    if (!seen) { a.ragInit = false; return; }
    float eff = dist * camTan / 0.554f;
    Job j = {};
    j.a = &a; j.c = &c; j.lod = eff < 11 ? 0 : eff < 36 ? 1 : 2; j.farTmpl = dist > 74; j.dt = f.dt;
    j.thrown = true; j.ground = f.ground; j.scale = a.scale;
    j.rot = simd_matrix(simd_make_float3(f.xf.columns[0].x, f.xf.columns[0].y, f.xf.columns[0].z), simd_make_float3(f.xf.columns[1].x, f.xf.columns[1].y, f.xf.columns[1].z), simd_make_float3(f.xf.columns[2].x, f.xf.columns[2].y, f.xf.columns[2].z));
    j.model = simd_mul(f.xf, simd_diagonal_matrix(simd_make_float4(a.scale, a.scale, a.scale, 1)));
    jobs.push_back(j);
    return;
  }
  a.rag = 0;
  bool driven = a.walked;
  a.age += f.dt;
  a.walked = false;
  if (!driven && a.state != S_STAND) a.state = S_STAND;   // the simulation has taken over (running from a car, gathering round one)
  uint32_t &r = a.seed;
  bool moving = false;
  if (driven && a.state != S_STAND) moving = true;   // walk() has already moved the clip on
  else if (f.speed > 0.05f) {
    moving = true;
    int cl;
    if (f.backward) cl = S.back;
    else if (f.running || f.speed > 2.15f) cl = f.speed < 2.6f * a.scale ? S.jog : f.speed < 4.3f * a.scale ? S.run : S.sprint;
    else {
      cl = a.walkClip;
      float nat = speedOf(clips[size_t(cl)]) * a.scale;
      if (clips[size_t(cl)].kind != 1 || f.speed > nat * 1.3f || f.speed < nat * 0.75f) { float be = 1e9f; for (int w : S.walks) { float e = fabsf(speedOf(clips[size_t(w)]) * a.scale - f.speed); if (e < be) { be = e; cl = w; } } }
    }
    const Clip &C = clips[size_t(cl)];
    setLoop(a, cl, 0.22f);
    float rate = std::clamp(f.speed / std::max(0.2f, speedOf(C) * a.scale * c.legLen / C.legLen), 0.55f, 1.7f) * (f.backward ? -1.f : 1.f);
    float last = float(C.frames - 1);
    a.t += rate * 30 * f.dt;
    while (a.t >= last) a.t -= last;
    while (a.t < 0) a.t += last;
  } else {
    // standing: what the person is doing decides the clip; when one ends another of the same kind follows
    const std::vector<int> *list = &S.idle;
    int one = -1;
    bool umbUp = f.wet && a.umb;
    if (f.cheer == 2 && S.cheer >= 0 && !umbUp) one = S.cheer;
    else if (f.cheer == 1 && S.clap >= 0 && !umbUp) one = S.clap;
    else if (f.kerb) list = &S.wait;
    else switch (a.role) {
      case R_TALK: {
        uint32_t turn = uint32_t((now + float(hash(a.group) % 97)) / 7.f), h = hash(a.group * 31u + turn);
        if (h % 6 == 0 && S.laugh >= 0 && fmodf(now + float(hash(a.group) % 97), 7.f) < 5.f) one = S.laugh;
        else list = int(h % a.groupN) == a.slot ? &S.talk : &S.listen;
        break;
      }
      case R_WAIT: list = &S.wait; break;
      case R_PHONE: list = &S.phone; break;
      case R_TEXT: one = S.text; break;
      case R_DRINK: one = S.drink; break;
      case R_PHOTO: one = S.photo; break;
      case R_POSE: if (S.wave >= 0 && fmodf(now + float(a.seed % 13), 14.f) < float(clips[size_t(S.wave)].dur())) one = S.wave; else list = &S.idle; break;
      case R_SIT: list = &S.sit; break;
      case R_WALK: list = &S.look; break;
      default: break;
    }
    if (one < 0 && list->empty()) list = &S.idle;
    bool fits = a.clip >= 0 && (one >= 0 ? a.clip == one : std::find(list->begin(), list->end(), int(a.clip)) != list->end());
    bool ended = a.clip >= 0 && a.t >= float(clips[size_t(a.clip)].frames - 1);
    if (!fits || ended) {
      int nx = one >= 0 ? one : (*list)[std::min(list->size() - 1, size_t(frand(r) * float(list->size())))];
      bool first = a.clip < 0 && !a.posed;
      if (nx == a.clip) a.t = 0;
      else { a.clip = -1; setClip(a, nx, 0.4f); }
      if (first) a.t = frand(r) * float(clips[size_t(nx)].frames - 2);   // people do not all begin together
    }
    a.t = std::min(a.t + 30 * f.dt, float(clips[size_t(a.clip)].frames - 1));
  }
  // what the arms are doing on top of that
  bool busy = f.running || f.cheer != 0 || f.backward;
  int over = a.carry == C_PHONE ? S.phone[0] : a.carry == C_TEXT ? S.text : a.carry == C_BAG ? S.bag : -1;
  if (a.role != R_WALK) over = -1;
  a.over = int16_t(over);
  float ease = 1 - expf(-f.dt * 4);
  a.overW += ((over >= 0 && !busy ? 1.f : 0.f) - a.overW) * ease;
  if (over >= 0) { a.overT += 30 * f.dt; float n = float(clips[size_t(over)].frames - 1); if (a.overT >= n) a.overT = fmodf(a.overT, n); }
  bool umbOn = f.wet && a.umb && !f.running && a.role != R_JOG && a.role != R_PHOTO && S.umbrella >= 0;
  a.umbW += ((umbOn ? 1.f : 0.f) - a.umbW) * ease;
  if (S.umbrella >= 0) { a.umbT += 30 * f.dt; float n = float(clips[size_t(S.umbrella)].frames - 1); if (a.umbT >= n) a.umbT = fmodf(a.umbT, n); }
  // the head turns to whatever is worth a look, as far as a neck goes
  float wantYaw = 0, wantPitch = 0;
  if (f.hasLook && a.role != R_SIT) {
    float rel = wrapPi(atan2f(f.look.x - f.pos.x, f.look.z - f.pos.z) - (f.heading + a.snapYaw));
    if (fabsf(rel) < 2.0f) { wantYaw = std::clamp(rel, -1.2f, 1.2f); wantPitch = 0.12f; }
  }
  float le = 1 - expf(-f.dt * 5);
  a.lookYaw += (wantYaw - a.lookYaw) * le; a.lookPitch += (wantPitch - a.lookPitch) * le;
  (void)moving;
  statPose += wallMs() - tp0;
  static const char *listEnv = getenv("NS_PEDLIST");   // diagnostics: where everybody is and what they are doing, once
  if (listEnv && frameNo == atoi(listEnv)) fprintf(stderr, "PED %s role %d carry %d state %d clip %s at %.1f %.1f %.1f heading %.2f group %u/%d look %.2f back %d run %d speed %.2f\n", c.name.c_str(), a.role, a.carry, a.state, a.clip >= 0 ? clips[size_t(a.clip)].name.c_str() : "-", f.pos.x, f.pos.y, f.pos.z, f.heading, a.group, a.slot, a.lookYaw, int(f.backward), int(f.running), f.speed);
  // is this person in the picture?
  V3 to = f.pos + v3(0, 0.9f, 0) - cam.pos;
  float dist = simd_length(to), ahead = simd_dot(to, camFwd);
  bool seen = dist < 5 || (dist < 100 && ahead > -1 && simd_length(to - camFwd * ahead) < ahead * camTan * 2.6f + 3);
  if (!seen) { a.posed = false; a.blendT = 0; return; }
  float eff = dist * camTan / 0.554f;   // a long lens brings people closer
  static const float lodBias = getenv("NS_PEDLOD") ? float(atof(getenv("NS_PEDLOD"))) : 1.f;
  eff *= lodBias;
  Job j = {};
  j.a = &a; j.c = &c;
  j.lod = eff < 11 ? 0 : eff < 36 ? 1 : 2;
  j.farTmpl = dist > 74;   // (the model material stops at 78 m: beyond that people are drawn in plain colours)
  j.dt = f.dt; j.lookYaw = a.lookYaw; j.lookPitch = a.lookPitch;
  j.model = simd_mul(xlate(f.pos), simd_mul(rotY(f.heading), simd_diagonal_matrix(simd_make_float4(a.scale, a.scale, a.scale, 1))));
  bool standingRole = !(driven && a.state != S_STAND) && f.speed <= 0.05f;
  j.prop = busy ? 0 : a.role == R_WALK ? (a.carry == C_PHONE || a.carry == C_TEXT ? 1 : a.carry == C_BAG ? 3 : 0) : !standingRole ? 0 : (a.role == R_PHONE || a.role == R_TEXT || a.role == R_PHOTO) ? 1 : a.role == R_DRINK ? 2 : 0;
  if (j.prop == 3 && a.overW < 0.5f) j.prop = 0;
  j.umbrella = a.umbW > 0.5f;
  jobs.push_back(j);
}

void flush(const Scene &S, FrameData &out) {
  out.dynVerts.clear(); out.dynDraws.clear();
  if (!loaded || jobs.empty()) return;
  size_t total = 0;
  for (auto &j : jobs) { j.vbase = uint32_t(total); total += j.c->lod[j.lod].v.size(); }
  out.dynVerts.resize(total);
  for (auto &j : jobs) j.out = out.dynVerts.data() + j.vbase;
  static const bool single = getenv("NS_PED1T") != nullptr;
  double w0 = wallMs(), c0 = threadCpu();
  if (single) for (size_t i = 0; i < jobs.size(); i++) runJob(nullptr, i);
  else dispatch_apply_f(jobs.size(), dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0), nullptr, runJob);
  double w = wallMs() - w0;
  statWall += w; statWorst = std::max(statWorst, w); if (single) statCpu += threadCpu() - c0;
  statFrames++; statPeople += long(jobs.size()); statVerts += long(total);
  std::vector<InstanceData> umb, phone, cup, bag, cas;
  static const uint32_t UMB[] = {0xe8eef2, 0xe8eef2, 0xe8eef2, 0x15161a, 0x1c3a8a, 0xb01828, 0xe8c020, 0x2f4a2f};
  static const uint32_t BAG[] = {0xf2efe6, 0xd8c7a0, 0x2a2a30, 0xb8242c, 0x2c4a7a, 0xe9e0c8};
  for (auto &j : jobs) {
    statLod[j.lod]++;
    uint32_t inst = uint32_t(out.inst.size());
    out.inst.push_back({j.model, j.model, simd_make_float4(1, 1, 1, 1)});
    out.dynDraws.push_back({j.c->lod[j.lod].range, j.vbase, inst});
    const Agent &a = *j.a;
    if (j.umbrella) {
      // the shaft runs up through the left fist and leans a little towards the head, as a carried umbrella does
      V3 h = simd_make_float3(j.handL.columns[3].x, j.handL.columns[3].y, j.handL.columns[3].z);
      V3 top = j.head + v3(0, 0.34f, 0), ax = simd_normalize(simd_normalize(top + v3(0, 0.45f, 0) - h) * 0.45f + v3(0, 0.55f, 0));
      V3 sx = simd_normalize(simd_cross(ax, v3(0, 0, 1))), sz = simd_cross(sx, ax);
      simd_float4x4 m = simd_matrix(simd_make_float4(sx.x, sx.y, sx.z, 0), simd_make_float4(ax.x, ax.y, ax.z, 0), simd_make_float4(sz.x, sz.y, sz.z, 0), simd_make_float4(h.x, h.y, h.z, 1));
      float up = std::max(0.f, top.y + 0.08f - (h.y + ax.y * 0.76f));   // the canopy clears the head whatever the arm is doing
      m = simd_mul(m, xlate(v3(0, up + 0.02f, 0)));
      mb::Col uc = mb::hex(UMB[hash(a.group ? a.group * 7u + a.slot : uint32_t(a.chr) * 977u + uint32_t(a.scale * 9000)) % 8]);
      simd_float4x4 w = simd_mul(j.model, m);
      umb.push_back({w, w, simd_make_float4(uc.r, uc.g, uc.b, 1)});
    }
    if (j.prop) {
      bool left = j.prop == 3 && a.over >= 0 && clips[size_t(a.over)].propHand == 2;
      const simd_float4x4 &H = left ? j.handL : j.handR;
      float sg = left ? -1.f : 1.f;
      (void)sg;
      // (a Biped hand: x runs out along the fingers, z across the knuckles towards the thumb, +y is the palm side)
      if (j.prop == 1) {   // a phone lying in the palm, its length along the fingers and its screen facing out of the palm
        const simd_float4x4 R = simd_matrix(simd_make_float4(0, 0, 1, 0), simd_make_float4(1, 0, 0, 0), simd_make_float4(0, 1, 0, 0), simd_make_float4(0, 0, 0, 1));
        simd_float4x4 w = simd_mul(j.model, simd_mul(H, simd_mul(xlate(v3(0.075f, 0.026f, 0.0f)), R)));
        phone.push_back({w, w, simd_make_float4(1, 1, 1, 1)});
      } else if (j.prop == 2) {
        const simd_float4x4 R = simd_matrix(simd_make_float4(1, 0, 0, 0), simd_make_float4(0, 0, 1, 0), simd_make_float4(0, -1, 0, 0), simd_make_float4(0, 0, 0, 1));   // upright in the fist, thumb side up
        simd_float4x4 w = simd_mul(j.model, simd_mul(H, simd_mul(xlate(v3(0.085f, 0.045f, 0.0f)), R)));
        cup.push_back({w, w, simd_make_float4(1, 1, 1, 1)});
      } else {   // a bag hangs straight down from the fist whatever the hand's angle
        V3 g = simd_make_float3(H.columns[3].x, H.columns[3].y, H.columns[3].z) + simd_make_float3(H.columns[0].x, H.columns[0].y, H.columns[0].z) * 0.08f;
        simd_float4x4 w = simd_mul(j.model, simd_mul(xlate(g), rotY(PI / 2)));
        mb::Col bc = mb::hex(BAG[hash(uint32_t(a.chr) * 131u + uint32_t(a.scale * 7000)) % 6]);
        bool brief = j.c->name.find("Business") != std::string::npos;
        (brief ? cas : bag).push_back({w, w, simd_make_float4(bc.r, bc.g, bc.b, 1)});
      }
    }
  }
  auto put = [&](std::vector<InstanceData> &v, MeshRange range) {
    if (v.empty() || !range.count) return;
    uint32_t first = uint32_t(out.inst.size());
    out.inst.insert(out.inst.end(), v.begin(), v.end());
    out.draws.push_back({range, first, uint32_t(v.size()), false});
  };
  put(umb, S.umbrella); put(phone, phoneMesh); put(cup, cupMesh); put(bag, bagMesh); put(cas, caseMesh);
  static const bool stats = getenv("NS_STATS") != nullptr;
  if (stats && statFrames % 120 == 0) {
    fprintf(stderr, "people: %.1f drawn per frame (%.1f near, %.1f mid, %.1f far), %.0fk vertices skinned; animation %.3f ms, skinning %.3f ms wall%s (worst %.2f)\n", double(statPeople) / statFrames, double(statLod[0]) / statFrames,
            double(statLod[1]) / statFrames, double(statLod[2]) / statFrames, double(statVerts) / statFrames / 1000, statPose / statFrames, statWall / statFrames, single ? " on one core" : " across cores", statWorst);
    statWall = statCpu = statPose = statWorst = 0; statFrames = statPeople = statVerts = 0; statLod[0] = statLod[1] = statLod[2] = 0;
  }
}

}  // namespace crowd

#include "occupants.inc"   // riders, drivers and passengers: posed from the same characters
