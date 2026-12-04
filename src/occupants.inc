// The people in and on vehicles (see occupants.h). Included at the end of crowd.cpp: it works on the characters, skeletons and
// clips that file loads.
//
// A seated pose is made in four steps:
//   1. the motion-capture sitting pose (frame 0 of sit_chair_idle_neutral) gives a believable pelvis, spine, shoulders and neck;
//   2. the whole figure is squared up and moved so that its hip joint sits on the seat, then the trunk is leaned to the seat's
//      angle (spread over pelvis and spine for a motorcycle crouch) and the neck brought back so the eyes stay on the road;
//   3. arms and legs are solved analytically (two bones, a pole direction for the elbow / knee, the hinge kept true) so the
//      wrists land on the steering wheel's rim or the handlebar grips and the soles on the pedals, the footboard or the pegs;
//      hands and feet are then given an exact orientation and the fingers are curled round whatever they hold;
//   4. the figure is skinned: once into the static buffers for traffic (one mesh per character, seat shape and level of detail),
//      every frame for the player's driver.
// Bone axes of the Biped skeleton (all right-handed, the same on both sides): x runs along the bone; a hand's +y is its palm,
// a finger curls about its +z; a foot's x points down through the sole and its y to the toes; a head's x is up, y forward.
#include "occupants.h"
#include "traffic.h"
#include <functional>

namespace occupants {
using namespace crowd;
namespace {

const float DEG = PI / 180;
inline simd_quatf qAxis(float angle, V3 axis) { return simd_quaternion(angle, axis); }
inline simd_quatf qArc(V3 from, V3 to) {
  float d = simd_dot(from, to);
  if (d < -0.9999f) { V3 o = fabsf(from.x) < 0.8f ? v3(1, 0, 0) : v3(0, 1, 0); return simd_quaternion(PI, simd_normalize(simd_cross(from, o))); }
  return simd_quaternion(from, to);
}
inline V3 norm(V3 v) { float l = simd_length(v); return l > 1e-6f ? v / l : v3(0, 1, 0); }

// which bone is which, per character
struct Bn {
  int root = 0, pelvis = -1, spine = -1, spine1 = -1, spine2 = -1, neck = -1, head = -1;
  int upper[2] = {-1, -1}, fore[2] = {-1, -1}, hand[2] = {-1, -1}, thigh[2] = {-1, -1}, calf[2] = {-1, -1}, foot[2] = {-1, -1};
  std::vector<std::pair<int, int>> fingers[2];   // bone, digit (0 = thumb)
  uint8_t isHead[MAXB] = {0}, isHand[MAXB] = {0};
  float ankleH = 10;                             // ankle joint above the sole (cm)
  float twist0[2] = {0, 0};                      // how far the hand is rolled round the forearm in the bind pose (rad)
  V3 headJoint = {0, 0, 0}, headC = {0, 10.5f, 1};   // the head joint in bind space; the middle of the skull from there (x left, y up, z forward; cm)
  bool ok = false;
};
std::vector<Bn> bns;

struct Rig {
  const Character *c = nullptr;
  simd_float4x4 W[MAXB];
  V3 pos(int b) const { return simd_make_float3(W[b].columns[3].x, W[b].columns[3].y, W[b].columns[3].z); }
  V3 axis(int b, int k) const { return simd_make_float3(W[b].columns[k].x, W[b].columns[k].y, W[b].columns[k].z); }
  // turn bone j and everything hanging from it about a point
  void rot(int j, simd_quatf q, V3 pv) {
    simd_float3x3 R = simd_matrix3x3(q);
    bool mark[MAXB];
    for (int b = j; b < c->nBones; b++) {
      int p = c->parent[size_t(b)];
      mark[b] = b == j || (p >= j && mark[p]);
      if (!mark[b]) continue;
      for (int k = 0; k < 3; k++) { V3 a = simd_mul(R, axis(b, k)); W[b].columns[k] = simd_make_float4(a.x, a.y, a.z, 0); }
      V3 p2 = pv + simd_mul(R, pos(b) - pv);
      W[b].columns[3] = simd_make_float4(p2.x, p2.y, p2.z, 1);
    }
  }
  void rot(int j, simd_quatf q) { rot(j, q, pos(j)); }
  void shift(V3 d) { for (int b = 0; b < c->nBones; b++) { W[b].columns[3].x += d.x; W[b].columns[3].y += d.y; W[b].columns[3].z += d.z; } }
  // roll bone j about its own length until its hinge axis (z) lies along `want`
  void twistTo(int j, V3 want) {
    V3 ax = axis(j, 0), z = axis(j, 2), w = want - ax * simd_dot(want, ax);
    if (simd_length(w) < 1e-3f) return;
    w = norm(w);
    rot(j, qAxis(atan2f(simd_dot(simd_cross(z, w), ax), simd_dot(z, w)), ax));
  }
  // a hand or foot: x along f, y as near p as that allows
  void frame(int j, V3 f, V3 p) {
    f = norm(f); p = norm(p - f * simd_dot(p, f));
    V3 z = simd_cross(f, p);
    simd_float3x3 T = simd_matrix(f, p, z), C = simd_matrix(axis(j, 0), axis(j, 1), axis(j, 2));
    rot(j, simd_quaternion(simd_mul(T, simd_transpose(C))));
  }
  // two bones A-B ending at E: put E's joint on `target`, the middle joint towards `pole`. hinge: which way the middle joint's axis runs (+1 / -1 times the plane's normal)
  void limb(int A, int B, int E, V3 target, V3 pole, float hinge) {
    V3 pa = pos(A);
    float l1 = simd_distance(pos(B), pa), l2 = simd_distance(pos(E), pos(B));
    V3 d = target - pa;
    float L = simd_length(d), Lc = std::clamp(L, fabsf(l1 - l2) + 0.5f, (l1 + l2) * 0.995f);
    V3 dir = L > 1e-3f ? d / L : v3(0, -1, 0);
    float ca = std::clamp((l1 * l1 + Lc * Lc - l2 * l2) / (2 * l1 * Lc), -1.f, 1.f), along = l1 * ca, h = l1 * sqrtf(std::max(0.f, 1 - ca * ca));
    V3 pp = pole - dir * simd_dot(pole, dir);
    pp = simd_length(pp) > 1e-3f ? norm(pp) : norm(simd_cross(dir, v3(1, 0, 0)));
    V3 nb = pa + dir * along + pp * h, ne = pa + dir * Lc, n = simd_cross(nb - pa, ne - nb);
    rot(A, qArc(norm(pos(B) - pa), norm(nb - pa)));
    if (simd_length(n) > 1e-2f) twistTo(A, norm(n) * hinge);
    rot(B, qArc(norm(pos(E) - pos(B)), norm(ne - pos(B))));
    if (simd_length(n) > 1e-2f) twistTo(B, norm(n) * hinge);
  }
};

// what a pose is solved for: everything in the character's own space (cm, hip joint at the origin, facing +z, +x its left)
struct Want {
  Kind kind = DRIVER;
  float recline = 0.3f;
  V3 wheel = {0, 25, 42}; float wheelR = 18, tilt = 0.42f, steer = 0;   // steer: the wheel's angle (rad, + = clockwise as the driver sees it)
  V3 grip = {28, 30, 50};
  V3 foot[2] = {{12, -30, 60}, {-12, -30, 60}}; float footPitch = 0;
  float roll = 0, headYaw = 0, headPitch = 0;   // the player's driver: trunk leaning to its right (rad), head turned to its left
};

// the sitting pose, squared up, hip joint at the origin
void basePose(const Character &c, const Bn &B, Rig &R) {
  R.c = &c;
  const Set &S = sets[c.female];
  const Clip &cl = clips[size_t(S.sit[0])];
  crowd::Pose P;
  evalClip(cl, 0, P);
  float ls = c.legLen / cl.legLen;
  for (int b = 0; b < c.nBones; b++) {
    int cn = c.canon[size_t(b)];
    simd_quatf q = cn >= 0 ? P.q[cn] : c.restQ[size_t(b)];
    simd_float3 t = c.restT[size_t(b)];
    if (b == c.spine) t = simd_make_float3(P.tr[0], P.tr[1], P.tr[2]) * ls;
    else if (b == c.lThigh) t = simd_make_float3(P.tr[3], P.tr[4], P.tr[5]) * ls;
    else if (b == c.rThigh) t = simd_make_float3(P.tr[6], P.tr[7], P.tr[8]) * ls;
    if (b == 0) t = simd_make_float3(P.root[0], P.root[1], P.root[2]) * ls;
    simd_float4x4 L = local(q, t);
    R.W[b] = c.parent[size_t(b)] >= 0 ? simd_mul(R.W[c.parent[size_t(b)]], L) : L;
  }
  V3 across = R.pos(B.thigh[0]) - R.pos(B.thigh[1]);
  across.y = 0;
  R.rot(0, qArc(norm(across), v3(1, 0, 0)), v3(0, 0, 0));
  R.shift(-(R.pos(B.thigh[0]) + R.pos(B.thigh[1])) * 0.5f);
}

void solve(const Character &c, const Bn &B, const Want &T, Rig &R) {
  basePose(c, B, R);
  const V3 O = v3(0, 0, 0), X = v3(1, 0, 0);
  // which way the elbows hinge, read off the captured pose before anything is moved
  float armHinge[2];
  for (int s = 0; s < 2; s++) {
    V3 n = simd_cross(R.pos(B.fore[s]) - R.pos(B.upper[s]), R.pos(B.hand[s]) - R.pos(B.fore[s]));
    armHinge[s] = simd_length(n) > 20 ? (simd_dot(n, R.axis(B.upper[s], 2)) > 0 ? 1.f : -1.f) : (s ? -1.f : 1.f);
  }
  // ---- the trunk
  V3 up = R.pos(B.neck) - O;
  float lean = -T.recline, p0 = atan2f(up.z, up.y), turn = lean - p0;
  if (lean > 0.15f) {   // a crouch: the back rounds, the head comes up
    R.rot(0, qAxis(turn * 0.62f, X), O);
    R.rot(B.spine1, qAxis(turn * 0.2f, X));
    R.rot(B.spine2, qAxis(turn * 0.18f, X));
    R.rot(B.neck, qAxis(-lean * 0.5f, X));
    R.rot(B.head, qAxis(-lean * 0.42f, X));
  } else {
    R.rot(0, qAxis(turn, X), O);
    R.rot(B.neck, qAxis(-lean * 0.45f, X));
    R.rot(B.head, qAxis(-lean * 0.4f, X));
  }
  if (T.roll != 0) { R.rot(B.spine, qAxis(T.roll * 0.5f, v3(0, 0, 1))); R.rot(B.spine2, qAxis(T.roll * 0.5f, v3(0, 0, 1))); R.rot(B.head, qAxis(-T.roll * 0.8f, v3(0, 0, 1))); }
  if (T.headYaw != 0 || T.headPitch != 0) { R.rot(B.neck, qAxis(T.headYaw * 0.35f, v3(0, 1, 0))); R.rot(B.head, simd_mul(qAxis(T.headYaw * 0.65f, v3(0, 1, 0)), qAxis(T.headPitch, X))); }
  // ---- legs
  for (int s = 0; s < 2; s++) {
    float sg = s ? -1.f : 1.f, out = T.kind == RIDER ? 0.1f : 0.06f;
    V3 toe = norm(v3(sg * sinf(out), -sinf(T.footPitch), cosf(out) * cosf(T.footPitch))), down = norm(v3(0, -1, 0) - toe * simd_dot(v3(0, -1, 0), toe));
    V3 ankle = T.foot[s] - down * B.ankleH - toe * 5.f;
    R.limb(B.thigh[s], B.calf[s], B.foot[s], ankle, v3(sg * (T.kind == RIDER ? 0.22f : 0.3f), 0.5f, 1), -1);
    R.frame(B.foot[s], down, toe);
  }
  // ---- arms
  for (int s = 0; s < 2; s++) {
    float sg = s ? -1.f : 1.f;
    V3 wrist, f, p, pole;
    float curl = 0.9f;
    if (T.kind == DRIVER) {
      V3 a = v3(0, sinf(T.tilt), -cosf(T.tilt)), u = v3(0, cosf(T.tilt), sinf(T.tilt));
      float al = (s ? 162 : 18) * DEG + T.steer;
      V3 r = X * cosf(al) + u * sinf(al), g = T.wheel + r * T.wheelR;
      f = norm(-a - r * 0.3f + u * 0.25f); p = -r;
      wrist = g + r * 3.2f - f * 7.4f;
      pole = v3(sg * 0.55f, -1, -0.2f);
    } else if (T.kind == RIDER) {
      V3 g = v3(sg * T.grip.x, T.grip.y, T.grip.z);
      f = norm(v3(-sg * 0.1f, -0.28f, 1)); p = v3(0, -1, -0.25f);
      wrist = g - f * 7.2f + v3(0, 3.4f, 0);
      pole = v3(sg * 0.7f, -1, -0.25f);
    } else {   // hands resting on the thighs
      V3 hipJ = R.pos(B.thigh[s]), knee = R.pos(B.calf[s]), along = norm(knee - hipJ);
      V3 topN = norm(v3(0, 1, 0) - along * simd_dot(v3(0, 1, 0), along));
      f = norm(along + v3(-sg * 0.25f, 0, 0)); p = -topN;
      wrist = hipJ + (knee - hipJ) * 0.5f + topN * 9.5f + v3(-sg * 1.5f, 0, 0);
      pole = v3(sg * 0.8f, -0.4f, -1);
      curl = 0.25f;
    }
    R.limb(B.upper[s], B.fore[s], B.hand[s], wrist, pole, armHinge[s]);
    R.frame(B.hand[s], f, p);
    // the forearm turns half-way to the hand, as a real one does (the skin twists along its length, not at the wrist alone)
    { V3 want = R.axis(B.hand[s], 2), ax = R.axis(B.fore[s], 0), z = R.axis(B.fore[s], 2), w = want - ax * simd_dot(want, ax);
      if (simd_length(w) > 0.2f) {
        w = norm(w);
        float a = wrapPi(atan2f(simd_dot(simd_cross(z, w), ax), simd_dot(z, w)) - B.twist0[s]);
        simd_float4x4 keep[MAXB];
        memcpy(keep, R.W, sizeof keep);
        R.rot(B.fore[s], qAxis(a * 0.5f, ax));
        for (int b = B.hand[s]; b < c.nBones; b++) if (B.isHand[b] == s + 1) R.W[b] = keep[b];
      } }
    for (auto &fb : B.fingers[s]) {
      float a = fb.second == 0 ? 0.3f * curl : (0.62f + 0.05f * fb.second) * curl;
      R.rot(fb.first, qAxis(a, R.axis(fb.first, 2)));
    }
  }
}

// skinning matrices for a solved pose: character centimetres -> metres at `scale`, moved by `off`
void palette(const Character &c, const Rig &R, float scale, V3 off, simd_float4 pal[][3]) {
  float k = 0.01f * scale;
  for (int b = 0; b < c.nBones; b++) {
    simd_float4x4 M = simd_mul(R.W[b], c.inv[size_t(b)]);
    for (int r = 0; r < 3; r++) pal[b][r] = simd_make_float4(M.columns[0][r], M.columns[1][r], M.columns[2][r], M.columns[3][r]) * k;
    pal[b][0].w += off.x; pal[b][1].w += off.y; pal[b][2].w += off.z;
  }
}
void skinInto(const std::vector<SV> &sv, const simd_float4 pal[][3], Vertex *out) {
  for (size_t i = 0; i < sv.size(); i++) {
    const SV &v = sv[i];
    simd_float4 r0 = pal[v.bone[0]][0] * v.w[0], r1 = pal[v.bone[0]][1] * v.w[0], r2 = pal[v.bone[0]][2] * v.w[0];
    for (int k = 1; k < v.nb; k++) { r0 += pal[v.bone[k]][0] * v.w[k]; r1 += pal[v.bone[k]][1] * v.w[k]; r2 += pal[v.bone[k]][2] * v.w[k]; }
    Vertex &o = out[i];
    o.p[0] = simd_dot(r0, v.p); o.p[1] = simd_dot(r1, v.p); o.p[2] = simd_dot(r2, v.p);
    simd_float3 nn = simd_fast_normalize(simd_make_float3(simd_dot(r0, v.n), simd_dot(r1, v.n), simd_dot(r2, v.n))) * 127.f;
    o.n[0] = int8_t(nn.x); o.n[1] = int8_t(nn.y); o.n[2] = int8_t(nn.z);
  }
}

// ---------------------------------------------------------------------------------------------------------------- helmets
// A helmet is drawn round the middle of the skull in the head's own upright frame (cm: x left, y up, z forward) and carried by
// the head bone. kind: 1 half helmet, 2 open-face, 3 open-face with a clear visor, 4 full-face with a dark visor.
const V3 HEL_OUT = {12.2f, 13.2f, 14.2f}, HEL_IN = {10.4f, 11.6f, 12.3f};
float helmetRim(int kind, float az) {   // how far down the shell comes at this bearing (0 = straight ahead)
  float a = fabsf(az), back = std::clamp((a - 60 * DEG) / (30 * DEG), 0.f, 1.f);
  back = back * back * (3 - 2 * back);
  if (kind == 1) return 4.6f + (-3.2f - 4.6f) * back + (-2.0f) * std::clamp((a - 120 * DEG) / (60 * DEG), 0.f, 1.f);
  if (kind == 4) return -11.8f;
  return 5.0f + (-9.2f - 5.0f) * back;
}
bool helmetCovers(int kind, V3 q) {     // is this point of the head under the shell (so hair there must be pressed flat)?
  return q.y > helmetRim(kind, atan2f(q.x, q.z)) + 0.6f;
}
struct HeadXf { V3 joint, c; simd_float4 row[3]; };   // bind-space head joint, skull centre from it, the head bone's skinning rows
inline V3 headPoint(const HeadXf &H, V3 q) {            // helmet space -> where it is drawn
  V3 l = H.c + q;
  simd_float4 b = simd_make_float4(H.joint.x + l.x, H.joint.y - l.z, H.joint.z + l.y, 1);
  return simd_make_float3(simd_dot(H.row[0], b), simd_dot(H.row[1], b), simd_dot(H.row[2], b));
}
inline V3 headDir(const HeadXf &H, V3 n) {
  simd_float4 b = simd_make_float4(n.x, -n.z, n.y, 0);
  return norm(simd_make_float3(simd_dot(H.row[0], b), simd_dot(H.row[1], b), simd_dot(H.row[2], b)));
}
void addHelmet(Scene &S, const HeadXf &H, int kind, int detail) {
  using namespace mb;
  const Surf shell{hex(0xffffff), 0.24f, MAT_CARPAINT}, edge{hex(0x0b0b0c), 0.7f}, dark{hex(0x06070a), 0.06f, MAT_METAL}, lining{hex(0x101012), 0.9f};
  int A = detail == 0 ? 28 : detail == 1 ? 18 : 10, Rw = detail == 0 ? 9 : detail == 1 ? 6 : 4;
  auto pt = [&](float az, float y, V3 rad) {   // the point of an ellipsoid at bearing az and height y
    float cy = std::clamp(y / rad.y, -1.f, 1.f), sr = sqrtf(std::max(0.f, 1 - cy * cy));
    return v3(rad.x * sr * sinf(az), y, rad.z * sr * cosf(az));
  };
  auto nrm = [&](V3 p, V3 rad) { return norm(v3(p.x / (rad.x * rad.x), p.y / (rad.y * rad.y), p.z / (rad.z * rad.z))); };
  auto strip = [&](float az0, float az1, int na, const std::function<float(float)> &yTop, const std::function<float(float)> &yBot, int rows, V3 rad, const Surf &sf, bool byAngle) {
    uint32_t base = uint32_t(S.verts.size());
    for (int i = 0; i <= na; i++) {
      float az = az0 + (az1 - az0) * i / na, yt = yTop(az), yb = yBot(az);
      for (int j = 0; j <= rows; j++) {
        float t = float(j) / rows, y;
        if (byAngle) { float th0 = acosf(std::clamp(yt / rad.y, -1.f, 1.f)), th1 = acosf(std::clamp(yb / rad.y, -1.f, 1.f)); y = rad.y * cosf(th0 + (th1 - th0) * t); } else y = yt + (yb - yt) * t;
        V3 q = pt(az, y, rad), w = headPoint(H, q);
        addVert(S, w, headDir(H, nrm(q, rad)), sf, w.x + w.z + 0.013f, w.y + 0.007f);
      }
    }
    for (int i = 0; i < na; i++) for (int j = 0; j < rows; j++) {
      uint32_t a = base + uint32_t(i * (rows + 1) + j), b = a + uint32_t(rows + 1);
      S.idx.insert(S.idx.end(), {a, b, a + 1, a + 1, b, b + 1});
    }
  };
  auto top = [&](float) { return HEL_OUT.y; };
  auto rim = [&](float az) { return helmetRim(kind, az); };
  strip(-PI, PI, A, top, rim, Rw, HEL_OUT, shell, true);
  V3 proud = HEL_OUT + v3(0.25f, 0.25f, 0.25f);
  strip(-PI, PI, A, [&](float az) { return rim(az) + 1.1f; }, [&](float az) { return rim(az) - 0.15f; }, 1, proud, edge, false);   // the rubber edge
  if (detail < 2) strip(-PI, PI, A, [&](float az) { return rim(az) + 3.5f; }, rim, 1, HEL_OUT - v3(1.3f, 1.3f, 1.3f), lining, false);   // the padding seen from below
  if (kind == 3) strip(-66 * DEG, 66 * DEG, std::max(4, A / 3), [&](float) { return 6.2f; }, [&](float) { return -1.5f; }, std::max(2, Rw / 2), HEL_OUT + v3(0.5f, 0.2f, 0.9f), dark, false);   // a smoked half visor over the eyes
  if (kind == 4) {
    strip(-64 * DEG, 64 * DEG, std::max(4, A / 3), [&](float) { return 5.4f; }, [&](float) { return -3.0f; }, std::max(2, Rw / 2), HEL_OUT + v3(0.35f, 0.2f, 0.45f), dark, false);
    strip(-40 * DEG, 40 * DEG, std::max(2, A / 6), [&](float) { return -5.5f; }, [&](float) { return -8.5f; }, 1, HEL_OUT + v3(0.3f, 0.2f, 0.4f), edge, false);   // the chin vent
  }
}

// ---------------------------------------------------------------------------------------------------------------- baked meshes
struct Variant { int chr = 0; float scale = 1; int helmet = 0; bool box = false; MeshRange lod[3]; };
struct SeatRt { Seat seat; std::vector<Variant> *vars = nullptr; bool inVehicleSpace = false; };
struct VehicleRt { std::vector<SeatRt> seats; };
std::unordered_map<int, VehicleRt> vehicles;
std::unordered_map<int, std::vector<Seat>> defined;
std::map<std::string, std::vector<Variant>> bakes;
bool built = false;
size_t bakedVerts = 0, bakedTris = 0;
MeshRange wheelMesh;

float scaleFor(const Character &c, uint32_t seed) {   // the heights of a Japanese street (as crowd::spawn)
  uint32_t r = hash(seed * 2654435761u + 99u);
  float want = c.female ? 1.52f + 0.13f * frand(r) : 1.64f + 0.13f * frand(r);
  return want / std::max(1.2f, c.height);
}
Want wantFor(const Seat &s, float scale) {
  Want T;
  float k = 100.f / scale;
  T.kind = s.kind; T.recline = s.recline;
  T.wheel = (s.wheel - s.hip) * k; T.wheelR = s.wheelR * k; T.tilt = s.wheelTilt;
  T.grip = (s.grip - s.hip) * k; T.grip.x = s.grip.x * k;
  // the soles: mirrored about the seat's own centre line
  V3 f = (s.foot - s.hip) * k;
  float half = fabsf(s.foot.x - s.hip.x) * k;
  T.foot[0] = v3(half, f.y, f.z); T.foot[1] = v3(-half, f.y, f.z);
  if (s.kind == DRIVER) { T.foot[1].z += 6; T.foot[0].z -= 4; }   // right foot on the throttle, left on the rest
  T.footPitch = s.footPitch;
  return T;
}

// one character, posed for a seat, skinned into the static buffers. `off`: where the hip joint goes in the mesh's own space
const uint8_t CABIN_GLOW = 8;
MeshRange bakeLod(Scene &S, int chr, int lod, const Rig &R, float scale, V3 off, int helmet, bool gloves, const Seat *boxSeat, uint8_t cabinGlow) {
  const Character &c = chars[size_t(chr)];
  const Bn &B = bns[size_t(chr)];
  const LodMesh &m = c.lod[lod];
  static simd_float4 pal[MAXB][3];
  palette(c, R, scale, off, pal);
  std::vector<SV> sv = m.v;
  HeadXf H{B.headJoint, B.headC, {pal[B.head][0], pal[B.head][1], pal[B.head][2]}};
  if (helmet) for (SV &v : sv) {   // hair under the shell is pressed inside it
    int bb = v.bone[0]; float bw = v.w[0];
    for (int k = 1; k < v.nb; k++) if (v.w[k] > bw) { bw = v.w[k]; bb = v.bone[k]; }
    if (!B.isHead[bb]) continue;
    V3 q = v3(v.p.x - B.headJoint.x, v.p.z - B.headJoint.z, -(v.p.y - B.headJoint.y)) - B.headC;
    if (!helmetCovers(helmet, q)) continue;
    float e = simd_length(q / HEL_IN);
    if (e <= 1) continue;
    q = q / e + B.headC;
    v.p = simd_make_float4(B.headJoint.x + q.x, B.headJoint.y - q.z, B.headJoint.z + q.y, 1);
  }
  uint32_t vbase = uint32_t(S.verts.size());
  MeshRange r;
  r.first = uint32_t(S.idx.size());
  S.verts.resize(vbase + sv.size());
  memcpy(&S.verts[vbase], m.tmpl.data(), sv.size() * sizeof(Vertex));
  skinInto(sv, pal, &S.verts[vbase]);
  for (size_t i = 0; i < sv.size(); i++) {
    Vertex &v = S.verts[vbase + i];
    if (v.mat == MAT_TREE && cabinGlow) { v.emi[0] = 0; v.emi[1] = 255; v.emi[2] = 0; v.emi[3] = cabinGlow; }   // (see the shader: a little self-colour, standing in for dashboard and street light inside a dark cabin)
    if (v.col[0] > 250) v.col[0] = v.col[1] = v.col[2] = 250;   // (pure white is what an instance's tint recolours: the helmet, not the person)
    if (gloves && B.isHand[sv[i].bone[0]]) { v.mat = MAT_PLAIN; v.col[0] = v.col[1] = v.col[2] = 236; v.col[3] = 200; }   // white cotton gloves
  }
  for (uint32_t i = 0; i < m.range.count; i++) S.idx.push_back(vbase + S.idx[m.range.first + i]);
  if (helmet) { size_t h0 = S.verts.size(); addHelmet(S, H, helmet, lod); if (getenv("NS_OCCDBG") && lod == 0) { V3 hj = headPoint(H, -H.c); fprintf(stderr, "helmet %d on %s: %zu verts, first at %.2f %.2f %.2f, head joint at %.2f %.2f %.2f\n", helmet, c.name.c_str(), S.verts.size() - h0, S.verts[h0].p[0], S.verts[h0].p[1], S.verts[h0].p[2], hj.x, hj.y, hj.z); } }
  if (boxSeat) {   // a delivery box on the carrier
    using namespace mb;
    V3 at = boxSeat->boxAt;
    static const uint32_t BOXC[] = {0xb01c1c, 0x16171a, 0xe9e6dc, 0x1f5a3a};
    const Surf body{hex(BOXC[size_t(chr) % 4]), 0.55f}, lid{hex(0x101012), 0.6f}, rack{hex(0x1a1a1c), 0.5f, MAT_METAL};
    box(S, at, 0.42f, 0.36f, 0.44f, 0, body, 0, true);
    box(S, at + v3(0, 0.195f, 0), 0.44f, 0.035f, 0.46f, 0, lid, 0, true);
    box(S, at + v3(0, -0.2f, 0.02f), 0.3f, 0.03f, 0.4f, 0, rack, 0, true);
  }
  r.count = uint32_t(S.idx.size()) - r.first;
  bakedVerts += S.verts.size() - vbase; bakedTris += r.count / 3;
  return r;
}

std::string seatKey(const Seat &s) {
  char b[256];
  if (s.kind == RIDER) snprintf(b, sizeof b, "R %.3f %.3f %.3f|%.3f %.3f %.3f|%.3f %.3f %.3f|%.2f %.2f|%d %.2f %.2f %.2f %.2f", s.hip.x, s.hip.y, s.hip.z, s.grip.x, s.grip.y, s.grip.z, s.foot.x, s.foot.y, s.foot.z, s.recline, s.footPitch, int(s.helmet), s.box, s.boxAt.x, s.boxAt.y, s.boxAt.z);
  else if (s.kind == PASSENGER) snprintf(b, sizeof b, "P %.2f %.2f %.2f|%.2f", fabsf(s.foot.x - s.hip.x), s.foot.y - s.hip.y, s.foot.z - s.hip.z, s.recline);
  else snprintf(b, sizeof b, "D %.2f %.2f %.2f|%.3f %.2f|%.2f %.2f %.2f|%.2f %d", s.wheel.x - s.hip.x, s.wheel.y - s.hip.y, s.wheel.z - s.hip.z, s.wheelR, s.wheelTilt, fabsf(s.foot.x - s.hip.x), s.foot.y - s.hip.y, s.foot.z - s.hip.z, s.recline, int(s.look));
  return b;
}

std::vector<Variant> &bakeSeat(Scene &S, const Seat &s, uint32_t salt, int most) {
  std::string key = seatKey(s);
  auto it = bakes.find(key);
  if (it != bakes.end()) return it->second;
  std::vector<Variant> &out = bakes[key];
  std::vector<int> pool;
  if (s.look == UNIFORM) { for (size_t i = 0; i < chars.size(); i++) if (chars[i].name.find("Business_Male") != std::string::npos) pool.push_back(int(i)); }
  if (pool.empty()) for (size_t i = 0; i < chars.size(); i++) pool.push_back(int(i));
  int n = int(pool.size());
  if (s.kind == RIDER) n = 6;
  n = std::min(n, most);
  for (int k = 0; k < n; k++) {
    Variant v;
    v.chr = s.kind == RIDER ? pool[(hash(salt * 77u + 5u) + uint32_t(k) * 4u) % pool.size()] : pool[(size_t(k) + (most < int(pool.size()) ? salt : 0u)) % pool.size()];
    const Character &c = chars[size_t(v.chr)];
    v.scale = scaleFor(c, salt * 131u + uint32_t(k));
    if (s.helmet == H_FULL) v.helmet = k % 4 == 3 ? 3 : 4;
    else if (s.helmet == H_SCOOTER) v.helmet = 1 + k % 3;
    v.box = s.kind == RIDER && float(k) < s.box * float(n) - 0.01f;
    if (v.box) v.helmet = k % 2 ? 3 : 2;
    Rig R;
    solve(c, bns[size_t(v.chr)], wantFor(s, v.scale), R);
    V3 off = s.kind == RIDER ? s.hip : v3(0, 0, 0);
    for (int l = s.kind == RIDER ? 0 : 1; l < 3; l++) v.lod[l] = bakeLod(S, v.chr, l, R, v.scale, off, v.helmet, s.look == UNIFORM, v.box ? &s : nullptr, s.kind == RIDER || s.far ? 0 : CABIN_GLOW);
    out.push_back(v);
  }
  return out;
}

// ---------------------------------------------------------------------------------------------------------------- per frame
struct Rec { int key; uint32_t seed, inst, flags; bool own = false; simd_float4x4 m = matrix_identity_float4x4; };
std::vector<Rec> recs;
struct PlayerState { bool on = false, had = false; int car = -1; simd_float4x4 body, prev; float steer = 0, roll = 0, look = 0, t = 0; } pl;
double stN = 0, stTris = 0, stMs = 0, stLive = 0, stLod[3] = {0, 0, 0}; long stFrames = 0;

// the player's cars: where the driver sits (right-hand drive) and where the wheel is. One row per entry of Scene::cars; a car
// without a row gets carSeat()'s estimate from its wheelbase. {used, hip x y z, wheel x y z, rim radius, column tilt, recline}
struct PlayerSeat { bool used; float hip[3], wheel[3], r, tilt, recline; const char *chr; };
std::vector<PlayerSeat> playerSeats = {
    {false, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, "Male_Adult_01"},
    {false, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, "Male_Adult_03"},
    {false, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, "Male_Adult_06"},
    {false, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, "Female_Adult_02"},
};
std::vector<Seat> playerSeat;   // resolved, per car
std::vector<int> playerChr;

}  // namespace

Seat carSeat(const CarModel &M) {
  Seat s;
  float mid = (M.zF + M.zR) * 0.5f;
  s.kind = DRIVER;
  s.hip = v3(-0.215f * M.W, 0.36f, mid - 0.22f);
  s.wheel = s.hip + v3(0, 0.26f, 0.44f); s.wheelR = 0.175f; s.wheelTilt = 0.36f;
  s.foot = s.hip + v3(0.11f, -0.2f, 0.72f);
  s.recline = 0.36f;
  return s;
}

void define(int key, const std::vector<Seat> &seats) { defined[key] = seats; }
bool ready() { return built; }

static void wheelGeom(Scene &S, V3 centre, V3 x, V3 u, V3 a, float radius) {   // x: the driver's right, u: up the wheel's face, a: the axis, towards the driver
  using namespace mb;
  const Surf rim{hex(0x0c0c0d), 0.55f}, hub{hex(0x101012), 0.6f};
  auto P = [&](V3 l) { return centre + x * l.x + u * l.y + a * l.z; };
  auto D = [&](V3 l) { return x * l.x + u * l.y + a * l.z; };
  const int N = 18, Mt = 6;
  const float tube = 0.014f;
  uint32_t base = uint32_t(S.verts.size());
  for (int i = 0; i <= N; i++) for (int j = 0; j <= Mt; j++) {
    float A1 = float(i) / N * 2 * PI, A2 = float(j) / Mt * 2 * PI;
    V3 r = v3(cosf(A1), sinf(A1), 0), n = r * cosf(A2) + v3(0, 0, sinf(A2));
    addVert(S, P(r * radius + n * tube), D(n), rim);
  }
  for (int i = 0; i < N; i++) for (int j = 0; j < Mt; j++) { uint32_t p = base + uint32_t(i * (Mt + 1) + j), q = p + uint32_t(Mt + 1); S.idx.insert(S.idx.end(), {p, q, p + 1, p + 1, q, q + 1}); }
  for (float sp : {0.f, PI, -PI / 2}) {   // spokes at 3, 9 and 6 o'clock
    V3 d = v3(cosf(sp), sinf(sp), 0), sd = v3(-d.y, d.x, 0);
    V3 c0 = d * 0.035f + v3(0, 0, -0.03f), c1 = d * (radius - 0.008f) + v3(0, 0, -0.004f);
    quad(S, P(c0 - sd * 0.02f), P(c0 + sd * 0.02f), P(c1 + sd * 0.014f), P(c1 - sd * 0.014f), D(v3(0, 0, 1)), hub);
  }
  for (int i = 0; i < 10; i++) {   // the boss
    float A1 = float(i) / 10 * 2 * PI, A2 = float(i + 1) / 10 * 2 * PI;
    tri(S, P(v3(0, 0, -0.025f)), P(v3(cosf(A1) * 0.05f, sinf(A1) * 0.05f, -0.032f)), P(v3(cosf(A2) * 0.05f, sinf(A2) * 0.05f, -0.032f)), D(v3(0, 0, 1)), hub);
  }
  V3 c0 = P(v3(0, 0, -0.03f)), c1 = P(v3(0, 0, -0.3f));   // the column, running down and forward out of sight
  for (float s : {-1.f, 1.f}) quad(S, c0 + x * 0.02f * s, c0 + u * 0.02f * s, c1 + u * 0.02f * s, c1 + x * 0.02f * s, norm(x * s + u * s), hub);
}
void addSteeringWheel(Scene &S, simd_float3 centre, float radius, float tilt) { wheelGeom(S, centre, v3(-1, 0, 0), v3(0, cosf(tilt), sinf(tilt)), v3(0, sinf(tilt), -cosf(tilt)), radius); }
MeshRange steeringWheelMesh(Scene &S, float radius) {
  MeshRange r;
  r.first = uint32_t(S.idx.size());
  wheelGeom(S, v3(0, 0, 0), v3(1, 0, 0), v3(0, 1, 0), v3(0, 0, 1), radius);
  r.count = uint32_t(S.idx.size()) - r.first;
  return r;
}

void build(Scene &S) {
  if (built || !loaded || getenv("NS_NOOCCUPANTS")) return;
  double t0 = wallMs();
  int nb = int(boneNames.size());
  // ---- the skeleton, per character
  bns.assign(chars.size(), Bn());
  for (size_t ci = 0; ci < chars.size(); ci++) {
    const Character &c = chars[ci];
    Bn &B = bns[ci];
    auto find = [&](const char *name) { for (int b = 0; b < c.nBones; b++) { int cn = c.canon[size_t(b)]; if (cn >= 0 && cn < nb && boneNames[size_t(cn)] == name) return b; } return -1; };
    B.pelvis = find("Bip01 Pelvis"); B.spine = find("Bip01 Spine"); B.spine1 = find("Bip01 Spine1"); B.spine2 = find("Bip01 Spine2"); B.neck = find("Bip01 Neck"); B.head = find("Bip01 Head");
    static const char *SIDE[2] = {"L", "R"};
    bool ok = B.spine >= 0 && B.spine1 >= 0 && B.spine2 >= 0 && B.neck >= 0 && B.head >= 0;
    for (int s = 0; s < 2; s++) {
      auto nm = [&](const char *part) { return std::string("Bip01 ") + SIDE[s] + " " + part; };
      B.upper[s] = find(nm("UpperArm").c_str()); B.fore[s] = find(nm("Forearm").c_str()); B.hand[s] = find(nm("Hand").c_str());
      B.thigh[s] = find(nm("Thigh").c_str()); B.calf[s] = find(nm("Calf").c_str()); B.foot[s] = find(nm("Foot").c_str());
      ok = ok && B.upper[s] >= 0 && B.fore[s] >= 0 && B.hand[s] >= 0 && B.thigh[s] >= 0 && B.calf[s] >= 0 && B.foot[s] >= 0;
    }
    if (!ok) continue;
    for (int b = 0; b < c.nBones; b++) {
      int p = c.parent[size_t(b)];
      B.isHead[b] = b == B.head || (p >= 0 && B.isHead[p]);
      for (int s = 0; s < 2; s++) if (b == B.hand[s] || (p >= 0 && B.isHand[p] == s + 1)) B.isHand[b] = uint8_t(s + 1);
      int cn = c.canon[size_t(b)];
      if (cn >= 0 && B.isHand[b] && b != B.hand[0] && b != B.hand[1]) { const std::string &n = boneNames[size_t(cn)]; size_t f = n.find("Finger"); if (f != std::string::npos && f + 6 < n.size()) B.fingers[B.isHand[b] - 1].push_back({b, n[f + 6] - '0'}); }
    }
    simd_float4x4 hb = simd_inverse(c.inv[size_t(B.head)]), fb = simd_inverse(c.inv[size_t(B.foot[0])]);
    B.headJoint = simd_make_float3(hb.columns[3].x, hb.columns[3].y, hb.columns[3].z);
    // the sole: the lowest point of the body; the nose: the foremost point of the face; the crown: the top of the head without loose hair
    float ground = 1e9f, nose = -1e9f, crown = -1e9f;
    const LodMesh &m = c.lod[0];
    for (size_t i = 0; i < m.v.size(); i++) {
      const SV &v = m.v[i];
      ground = std::min(ground, v.p.z);
      if (!B.isHead[v.bone[0]]) continue;
      float up = v.p.z - B.headJoint.z, fw = -(v.p.y - B.headJoint.y);
      if (up > 5 && up < 13 && fabsf(v.p.x) < 2.5f) nose = std::max(nose, fw);
      if (m.tmpl[i].mat != MAT_TREECUT) crown = std::max(crown, up);
    }
    B.ankleH = std::clamp(fb.columns[3].z - ground, 6.f, 16.f);
    for (int sd = 0; sd < 2; sd++) {
      simd_float4x4 fo = simd_inverse(c.inv[size_t(B.fore[sd])]), ha = simd_inverse(c.inv[size_t(B.hand[sd])]);
      V3 ax = simd_make_float3(fo.columns[0].x, fo.columns[0].y, fo.columns[0].z), z = simd_make_float3(fo.columns[2].x, fo.columns[2].y, fo.columns[2].z), want = simd_make_float3(ha.columns[2].x, ha.columns[2].y, ha.columns[2].z);
      V3 w = norm(want - ax * simd_dot(want, ax));
      B.twist0[sd] = atan2f(simd_dot(simd_cross(z, w), ax), simd_dot(z, w));
    }
    B.headC = v3(0, std::clamp(crown - 12.3f, 8.5f, 12.5f), std::clamp(nose - 12.6f, -2.f, 3.f));
    B.ok = true;
    if (getenv("NS_OCCDBG")) fprintf(stderr, "occupant %s: head joint %.1f %.1f %.1f, nose %.1f crown %.1f -> skull centre up %.1f fwd %.1f, ankle %.1f, fingers %zu %zu\n", c.name.c_str(), B.headJoint.x, B.headJoint.y, B.headJoint.z, nose, crown, B.headC.y, B.headC.z, B.ankleH, B.fingers[0].size(), B.fingers[1].size());
  }
  for (auto &B : bns) if (!B.ok) { fprintf(stderr, "occupants: a character lacks the bones a seated pose needs; vehicles stay empty\n"); return; }
  // ---- the racers' cars: the table above, or an estimate
  playerSeat.clear(); playerChr.clear();
  for (size_t i = 0; i < S.cars.size(); i++) {
    Seat s = carSeat(S.cars[i]);
    const char *want = "Male_Adult_01";
    if (i < playerSeats.size()) {
      const PlayerSeat &p = playerSeats[i];
      want = p.chr;
      if (p.used) { s.hip = v3(p.hip[0], p.hip[1], p.hip[2]); s.wheel = v3(p.wheel[0], p.wheel[1], p.wheel[2]); s.wheelR = p.r; s.wheelTilt = p.tilt; s.recline = p.recline; s.foot = s.hip + v3(0.11f, -0.2f, 0.72f); }
    }
    int chr = int(i * 5 % chars.size());
    for (size_t k = 0; k < chars.size(); k++) if (chars[k].name == want) chr = int(k);
    playerSeat.push_back(s); playerChr.push_back(chr);
    if (!defined.count(PLAYER + int(i))) defined[PLAYER + int(i)] = {s};
  }
  // ---- every seat of every vehicle: its people, posed and skinned once
  for (auto &kv : defined) {
    VehicleRt &V = vehicles[kv.first];
    for (size_t si = 0; si < kv.second.size(); si++) {
      SeatRt rt;
      rt.seat = kv.second[si];
      rt.inVehicleSpace = rt.seat.kind == RIDER;
      rt.vars = &bakeSeat(S, rt.seat, uint32_t(kv.first) * 7u + (rt.seat.kind == RIDER ? uint32_t(si) : 0u), kv.first >= PLAYER ? 7 : 99);
      V.seats.push_back(rt);
    }
  }
  wheelMesh = steeringWheelMesh(S, 0.175f);
  built = true;
  if (getenv("NS_DEBUG") || getenv("NS_STATS")) fprintf(stderr, "occupants: %zu vehicles with seats, %zu seat shapes, %zuk vertices / %zuk triangles of seated people baked (%.1f MB) in %.0f ms\n", vehicles.size(), bakes.size(), bakedVerts / 1000, bakedTris / 1000, (bakedVerts * sizeof(Vertex) + bakedTris * 12) / 1048576.0, wallMs() - t0);
}

void vehicle(int key, uint32_t seed, uint32_t inst, uint32_t flags) { if (built) recs.push_back({key, seed, inst, flags}); }
void vehicleAt(int key, uint32_t seed, const simd_float4x4 &body, uint32_t flags) { if (built) recs.push_back({key, seed, 0, flags, true, body}); }

void player(int car, const simd_float4x4 &body, float steer, float latAcc, float speed, float dt) {
  if (!built) return;
  if (pl.car != car) pl.had = false;
  pl.on = true; pl.car = car;
  pl.prev = pl.had ? pl.body : body; pl.body = body; pl.had = true;
  float k = 1 - expf(-dt * 9), k2 = 1 - expf(-dt * 3.5f);
  pl.steer += (steer - pl.steer) * k;
  // (the lean and the look are taken from the steering and the speed, whose signs are certain; latAcc is accepted for a later, finer version)
  float g = steer * std::clamp(speed / 22.f, 0.f, 1.f) * std::clamp(speed / 22.f, 0.f, 1.f);
  (void)latAcc;
  pl.roll += (std::clamp(-g * 0.11f, -0.12f, 0.12f) - pl.roll) * k2;                                           // the trunk is carried to the outside of the corner
  pl.look += (std::clamp(-steer * 0.5f * std::clamp(speed / 6.f, 0.f, 1.f), -0.55f, 0.55f) - pl.look) * k2;    // the eyes go to the inside
  pl.t += dt;
}

void flush(const Scene &S, FrameData &out) {
  if (!built) { recs.clear(); pl.on = false; return; }
  double t0 = wallMs();
  static const float lodBias = getenv("NS_PEDLOD") ? float(atof(getenv("NS_PEDLOD"))) : 1.f;
  V3 cp = out.cam.pos, f = out.cam.target - out.cam.pos;
  float fl = simd_length(f);
  V3 fwd = fl > 1e-4f ? f / fl : v3(0, 0, 1);
  float tanH = tanf(std::clamp(out.cam.fovY, 5.f, 120.f) * PI / 360.f);
  static const uint32_t HELMET[] = {0xf2f2ee, 0xf2f2ee, 0x101012, 0x101012, 0xa9adb2, 0xb01828, 0x1c3a8a, 0xe0c040, 0x4a4d52, 0xe8e2d0};
  int n = 0; double tris = 0;
  for (const Rec &r : recs) {
    auto it = vehicles.find(r.key);
    if (it == vehicles.end() || r.inst >= out.inst.size()) continue;
    const simd_float4x4 M = r.own ? r.m : out.inst[r.inst].model, Pm = r.own ? r.m : out.inst[r.inst].prev;
    V3 at = simd_make_float3(M.columns[3].x, M.columns[3].y + 0.9f, M.columns[3].z), to = at - cp;
    float dist = simd_length(to), ahead = simd_dot(to, fwd);
    if (dist > 80 || (dist > 8 && (ahead < -2 || simd_length(to - fwd * ahead) > ahead * tanH * 2.6f + 6))) continue;
    float eff = dist * tanH / 0.554f * lodBias;
    if (eff > 74) continue;   // (the characters' material stops at 78 m)
    for (size_t si = 0; si < it->second.seats.size(); si++) {
      const SeatRt &sr = it->second.seats[si];
      const Seat &s = sr.seat;
      if (s.kind == RIDER && (r.flags & NO_RIDER)) continue;
      uint32_t h = hash(r.seed * 2246822519u + uint32_t(si) * 3266489917u + 1u);
      if (s.chance < 1 && float(h & 0xffff) / 65536.f >= s.chance) continue;
      if (s.far && eff > 60) continue;
      const Variant &v = (*sr.vars)[(h >> 16) % sr.vars->size()];
      int lod = eff < 9 ? 0 : eff < 34 ? 1 : 2;
      if (s.far && eff > 10) lod = 2;
      while (lod < 2 && !v.lod[lod].count) lod++;
      if (!v.lod[lod].count) continue;
      simd_float4x4 T = sr.inVehicleSpace ? matrix_identity_float4x4 : xlate(s.hip);
      mb::Col hc = mb::hex(HELMET[hash(h ^ 0x51ed27u) % 10]);
      uint32_t ii = uint32_t(out.inst.size());
      out.inst.push_back({simd_mul(M, T), simd_mul(Pm, T), simd_make_float4(hc.r, hc.g, hc.b, 1)});
      out.draws.push_back({v.lod[lod], ii, 1, false});
      n++; tris += v.lod[lod].count / 3; stLod[lod]++;
    }
  }
  recs.clear();
  // ---- the player's driver: posed and skinned now
  if (pl.on && pl.car >= 0 && size_t(pl.car) < playerSeat.size()) {
    const Seat &s = playerSeat[size_t(pl.car)];
    int chr = playerChr[size_t(pl.car)];
    const Character &c = chars[size_t(chr)];
    V3 at = simd_make_float3(pl.body.columns[3].x, pl.body.columns[3].y + 0.9f, pl.body.columns[3].z);
    float eff = simd_distance(at, cp) * tanH / 0.554f * lodBias;
    if (eff < 74) {
      float scale = scaleFor(c, 4242u + uint32_t(pl.car));
      Want T = wantFor(s, scale);
      T.steer = pl.steer * 1.75f;   // 100 degrees of wheel at full lock: the hands stay on the rim
      T.roll = pl.roll; T.headYaw = pl.look; T.headPitch = 0;
      Rig R;
      solve(c, bns[size_t(chr)], T, R);
      static simd_float4 pal[MAXB][3];
      palette(c, R, scale, s.hip, pal);
      int lod = eff < 14 ? 0 : eff < 36 ? 1 : 2;
      const LodMesh &m = c.lod[lod];
      size_t vb = out.dynVerts.size();
      out.dynVerts.resize(vb + m.v.size());
      memcpy(&out.dynVerts[vb], m.tmpl.data(), m.v.size() * sizeof(Vertex));
      skinInto(m.v, pal, &out.dynVerts[vb]);
      for (size_t i = 0; i < m.v.size(); i++) { Vertex &v = out.dynVerts[vb + i]; if (v.mat == MAT_TREE) { v.emi[0] = 0; v.emi[1] = 255; v.emi[2] = 0; v.emi[3] = CABIN_GLOW; } }
      uint32_t ii = uint32_t(out.inst.size());
      out.inst.push_back({pl.body, out.cut ? pl.body : pl.prev, simd_make_float4(1, 1, 1, 1)});
      out.dynDraws.push_back({m.range, uint32_t(vb), ii});
      // the steering wheel, turning
      float ct = cosf(s.wheelTilt), sn = sinf(s.wheelTilt);
      simd_float4x4 Fr = simd_matrix(simd_make_float4(-1, 0, 0, 0), simd_make_float4(0, ct, sn, 0), simd_make_float4(0, sn, -ct, 0), simd_make_float4(0, 0, 0, 1));
      simd_float4x4 Lw = simd_mul(xlate(s.wheel), simd_mul(Fr, rotZ(-T.steer)));
      simd_float4x4 Wm = simd_mul(pl.body, Lw), Wp = simd_mul(out.cut ? pl.body : pl.prev, Lw);
      uint32_t wi = uint32_t(out.inst.size());
      out.inst.push_back({Wm, Wp, simd_make_float4(1, 1, 1, 1)});
      out.draws.push_back({wheelMesh, wi, 1, false});
      stLive += 1; tris += m.range.count / 3;
    }
  }
  pl.on = false;
  stN += n; stTris += tris; stMs += wallMs() - t0; stFrames++;
  static const bool stats = getenv("NS_STATS") != nullptr;
  if (stats && stFrames % 120 == 0) {
    fprintf(stderr, "occupants: %.1f seated people drawn per frame as baked meshes (%.1f near, %.1f mid, %.1f far), %.1f skinned live (the player's driver), %.0fk triangles; %.3f ms CPU\n", stN / stFrames, stLod[0] / stFrames, stLod[1] / stFrames,
            stLod[2] / stFrames, stLive / stFrames, stTris / stFrames / 1000, stMs / stFrames);
    stN = stTris = stMs = stLive = 0; stLod[0] = stLod[1] = stLod[2] = 0; stFrames = 0;
  }
}

}  // namespace occupants
