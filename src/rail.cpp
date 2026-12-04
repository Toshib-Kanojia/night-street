// The railway: commuter trains running to a timetable in both directions, calling at Central Station, and the
// level crossings that close for them. Also builds every moving mesh of the town package (buildTownMeshes).
#include "town.h"
#include "physics.h"
#include "meshbuild.h"
#include <cstdlib>
using namespace mb;

namespace {
const float PI = float(M_PI);
float clampf(float v, float a, float b) { return std::min(b, std::max(a, v)); }
simd_float4x4 T(V3 p) { simd_float4x4 m = matrix_identity_float4x4; m.columns[3] = simd_make_float4(p.x, p.y, p.z, 1); return m; }
simd_float4x4 RY(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(c, 0, -s, 0), simd_make_float4(0, 1, 0, 0), simd_make_float4(s, 0, c, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 RZ(float a) { float c = cosf(a), s = sinf(a); return simd_matrix(simd_make_float4(c, s, 0, 0), simd_make_float4(-s, c, 0, 0), simd_make_float4(0, 0, 1, 0), simd_make_float4(0, 0, 0, 1)); }
simd_float4x4 SC(float x, float y, float z) { return simd_diagonal_matrix(simd_make_float4(x, y, z, 1)); }
simd_float4x4 operator*(const simd_float4x4 &a, const simd_float4x4 &b) { return simd_mul(a, b); }
const simd_float4 WHITE = {1, 1, 1, 1};

TownMeshes gM;

// ---- timetable ----
const float PERIOD = 140.f;          // a train each way every 140 s
const float DWELL = 14.f;            // seconds at the platform
const float ACCEL = 0.95f, BRAKE = 0.85f;
const float RAIL_TOP = 0.265f;
const float FDT = 0.1f;              // forecast step
const int FN = 160;                  // 16 s ahead

void stepTrain(Town::Train &t, float dt) {
  if (t.phase == 1) { t.v = 0; t.dwell -= dt; if (t.dwell <= 0) t.phase = 2; return; }
  float vt = TRAIN_VMAX;
  if (t.phase == 0) {
    float d = (STATION_Z - t.z) * t.dir;
    if (d <= 0.03f && t.v < 0.4f) { t.phase = 1; t.dwell = DWELL; t.v = 0; t.z = STATION_Z; return; }
    vt = std::min(vt, sqrtf(2 * BRAKE * std::max(d, 0.f)) + 0.18f);
  }
  t.v += clampf(vt - t.v, -1.4f * dt, ACCEL * dt);
  t.z += t.dir * t.v * dt;
}

// ---- mesh helpers ----
void bx(Scene &S, float x, float y, float z, float w, float h, float d, const Surf &s) { box(S, v3(x, y, z), w, h, d, 0, s, 0, true); }
void beam(Scene &S, V3 a, V3 b, float t, const Surf &s) {
  V3 d = simd_normalize(b - a), u = simd_normalize(simd_cross(d, fabsf(d.y) > 0.9f ? v3(1, 0, 0) : v3(0, 1, 0))) * (t / 2), v = simd_normalize(simd_cross(d, u)) * (t / 2);
  const V3 o[4] = {u + v, v - u, -u - v, u - v};
  for (int k = 0; k < 4; k++) { V3 o0 = o[k], o1 = o[(k + 1) % 4], n = simd_normalize(o0 + o1); quad(S, a + o0, a + o1, b + o1, b + o0, n, s); }
}
struct Range { Scene &S; MeshRange &r; Range(Scene &s, MeshRange &m) : S(s), r(m) { r.first = uint32_t(S.idx.size()); } ~Range() { r.count = uint32_t(S.idx.size()) - r.first; } };

const float HW = 1.45f, HL = 9.8f, FLOOR = 1.15f, DOOR_TOP = 3.0f, SILL = 1.95f, BODY_TOP = 3.5f;
const float DOORS[4] = {-7.2f, -2.4f, 2.4f, 7.2f};

// One car of the train: 19.6 m of stainless steel on two bogies, four doors a side, the saloon visible through the window openings
// (benches, poles, hanging straps, people), self-lit so that it reads as a lit interior. cab: a driving cab at the +z end.
void trainCar(Scene &S, RNG &R, bool cab) {
  const Surf steel{hex(0xc6cacd), 0.34f, MAT_CARPAINT}, roof{hex(0x8a8f93), 0.6f}, under{hex(0x17181b), 0.85f}, dark{hex(0x0b0c0e), 0.25f};
  const Surf line1{hex(0x16a57a), 0.45f, MAT_PLAIN, hex(0x16a57a), 0.06f}, line2{hex(0x1d4fa0), 0.45f, MAT_PLAIN, hex(0x1d4fa0), 0.05f};
  const Surf lining{hex(0xd9d8d0), 0.7f, MAT_PLAIN, hex(0xe6ecea), 0.34f}, floorS{hex(0x6c7175), 0.7f, MAT_PLAIN, hex(0x8c9296), 0.22f};
  const Surf ceil{hex(0xf0f0ec), 0.6f, MAT_PLAIN, hex(0xf2f6f8), 0.6f}, tube{hex(0xffffff), 0.3f, MAT_PLAIN, hex(0xf0f6ff), 5.5f};
  const Surf seat{hex(0x1d6c72), 0.95f, MAT_PLAIN, hex(0x1d6c72), 0.42f}, seatB{hex(0x185a60), 0.95f, MAT_PLAIN, hex(0x185a60), 0.36f};
  const Surf pole{hex(0xc8ccd0), 0.3f, MAT_METAL, hex(0xd8dce0), 0.4f}, strapS{hex(0xf2f2ee), 0.6f, MAT_PLAIN, hex(0xf2f2ee), 0.6f}, frame{hex(0x2a2c30), 0.4f, MAT_METAL};
  const Surf advert{hex(0xf0f0f0), 0.5f, MAT_PLAIN, hex(0xd8ecff), 0.9f};
  auto wall = [&](float z0, float z1, float y0, float y1) {   // both sides: the steel skin, and the lit lining inside it
    for (float sx : {-1.f, 1.f}) {
      bx(S, sx * 1.43f, (y0 + y1) / 2, (z0 + z1) / 2, 0.04f, y1 - y0, z1 - z0, steel);
      bx(S, sx * 1.3975f, (y0 + y1) / 2, (z0 + z1) / 2, 0.025f, y1 - y0, z1 - z0, lining);
    }
  };
  const float cabZ = 7.85f;   // the saloon ends here in a driving car
  // ---- body shell ----
  wall(-HL, HL, 1.0f, FLOOR); wall(-HL, HL, DOOR_TOP, BODY_TOP);
  float spans[5][2] = {{-HL, DOORS[0] - 0.65f}, {DOORS[0] + 0.65f, DOORS[1] - 0.65f}, {DOORS[1] + 0.65f, DOORS[2] - 0.65f}, {DOORS[2] + 0.65f, DOORS[3] - 0.65f}, {DOORS[3] + 0.65f, HL}};
  for (int i = 0; i < 5; i++) {
    float z0 = spans[i][0], z1 = spans[i][1];
    bool end = i == 0 || i == 4, isCab = cab && i == 4;
    wall(z0, z1, FLOOR, SILL);
    float w0 = z0 + (end ? 0.4f : 0.45f), w1 = z1 - (end ? 0.4f : 0.45f), top = DOOR_TOP;
    if (isCab) { w0 = 8.55f; w1 = 9.4f; wall(z0, z1, 2.9f, DOOR_TOP); top = 2.9f; }                  // the cab's small side window
    wall(z0, w0, SILL, top); wall(w1, z1, SILL, top);
    for (float sx : {-1.f, 1.f}) {
      if (!end) bx(S, sx * 1.42f, 2.72f, (w0 + w1) / 2, 0.03f, 0.035f, w1 - w0, frame);            // the bar of the opening top light
      if (!end) bx(S, sx * 1.42f, SILL + 0.52f, (w0 + w1) / 2, 0.03f, 1.05f, 0.04f, frame);         // centre mullion
      bx(S, sx * 1.455f, 1.66f, (z0 + z1) / 2, 0.012f, 0.13f, z1 - z0, line1);                        // the line's colours: green over a pinstripe of blue
      bx(S, sx * 1.455f, 1.56f, (z0 + z1) / 2, 0.012f, 0.035f, z1 - z0, line2);
    }
  }
  for (float sx : {-1.f, 1.f}) { bx(S, sx * 1.455f, 3.36f, 0, 0.012f, 0.13f, 2 * HL, line1); bx(S, sx * 1.455f, 3.27f, 0, 0.012f, 0.03f, 2 * HL, line2); }
  // side destination displays
  for (float sx : {-1.f, 1.f}) {
    float x = sx * 1.456f, zc = -4.8f, w = 0.9f, y = 3.15f, h = 0.16f;
    bx(S, sx * 1.452f, y, zc, 0.012f, h + 0.05f, w + 0.08f, dark);
    if (!S.townSigns.empty()) quadUV(S, v3(x + sx * 0.008f, y - h / 2, zc + sx * w / 2), v3(x + sx * 0.008f, y - h / 2, zc - sx * w / 2), v3(x + sx * 0.008f, y + h / 2, zc - sx * w / 2), v3(x + sx * 0.008f, y + h / 2, zc + sx * w / 2), v3(sx, 0, 0),
                                     {hex(0xffffff), 0.5f, MAT_SIGN, {1, 1, 1}, 1.5f}, S.townSigns[0]);
  }
  // ends: a bulkhead with the gangway, or the cab
  for (float sz : {-1.f, 1.f}) {
    if (cab && sz > 0) continue;
    bx(S, 0, (1.0f + BODY_TOP) / 2, sz * (HL - 0.02f), 2 * HW, BODY_TOP - 1.0f, 0.04f, steel);
    bx(S, 0, (FLOOR + BODY_TOP) / 2, sz * (HL - 0.055f), 2 * HW - 0.1f, BODY_TOP - FLOOR, 0.02f, lining);
    bx(S, 0, 2.1f, sz * (HL + 0.14f), 1.15f, 2.0f, 0.3f, under);                                        // gangway bellows
    bx(S, 0, 2.15f, sz * (HL - 0.07f), 0.8f, 1.85f, 0.02f, {hex(0x9a9ea2), 0.4f, MAT_METAL, hex(0xa8acb0), 0.25f});   // the door through to the next car
  }
  // roof with its air-conditioning units
  bx(S, 0, BODY_TOP + 0.07f, 0, 2 * HW - 0.08f, 0.14f, 2 * HL - 0.06f, roof);
  bx(S, 0, BODY_TOP + 0.2f, 0, 2 * HW - 0.7f, 0.14f, 2 * HL - 0.3f, roof);
  for (float az : {-5.9f, 5.9f}) {
    if (cab && az > 0) az = 4.6f;
    bx(S, 0, BODY_TOP + 0.43f, az, 1.9f, 0.34f, 3.2f, {hex(0xa2a6aa), 0.55f});
    bx(S, 0, BODY_TOP + 0.61f, az, 1.5f, 0.03f, 2.4f, {hex(0x3a3d40), 0.7f});
  }
  // ---- the saloon ----
  float zEnd = cab ? cabZ : HL - 0.07f;
  bx(S, 0, FLOOR - 0.03f, 0, 2 * HW - 0.1f, 0.06f, 2 * HL - 0.1f, floorS);
  bx(S, 0, 3.4f, (zEnd - HL) / 2, 2 * HW - 0.1f, 0.04f, zEnd + HL - 0.1f, ceil);
  for (float sx : {-0.55f, 0.55f}) bx(S, sx, 3.37f, (zEnd - HL) / 2, 0.12f, 0.03f, zEnd + HL - 0.8f, tube);   // two rows of ceiling lights
  for (float sx : {-1.f, 1.f}) bx(S, sx * 1.34f, 3.14f, (zEnd - HL) / 2, 0.02f, 0.2f, zEnd + HL - 0.6f, advert);   // the adverts above the windows
  if (cab) {   // the wall behind the driver, with its window, and a dark cab beyond it
    bx(S, 0, (FLOOR + 3.4f) / 2, cabZ, 2 * HW - 0.1f, 3.4f - FLOOR, 0.04f, lining);
    bx(S, 0.55f, 2.4f, cabZ - 0.025f, 0.9f, 0.8f, 0.01f, dark);
    bx(S, 0, (FLOOR + 3.4f) / 2, cabZ + 0.04f, 2 * HW - 0.1f, 3.4f - FLOOR, 0.02f, dark);
    bx(S, 0, 1.75f, 9.2f, 2.3f, 0.5f, 0.5f, {hex(0x1c1e22), 0.6f});                                    // the desk
    bx(S, -0.6f, 2.2f, 8.75f, 0.42f, 0.62f, 0.28f, {hex(0x14161c), 0.8f}); bx(S, -0.6f, 2.62f, 8.75f, 0.2f, 0.22f, 0.2f, {hex(0x2a221c), 0.7f});   // the driver
  }
  const uint32_t COATS[] = {0x1b1d22, 0x2a2f3a, 0x3a3a3a, 0x1f3a5a, 0xd8d4cc, 0x6a5a40, 0x8a8f98, 0x3a6ea5, 0x7a1f2a, 0x2f4a2f}, HAIR[] = {0x14110f, 0x1c1814, 0x2a2018, 0x3a3a3c};
  auto person = [&](float x, float z, float face, bool seated) {   // a few boxes: enough for a silhouette in the window
    Col c = hex(R.pick(COATS)), hc = hex(R.pick(HAIR));
    Surf coat{c, 0.9f, MAT_PLAIN, c, 0.3f}, hair{hc, 0.8f, MAT_PLAIN, hc, 0.3f}, skin{hex(0xc8a288), 0.7f, MAT_PLAIN, hex(0xc8a288), 0.4f};
    float hgt = R.range(0.94f, 1.05f);
    if (seated) {
      bx(S, x, 1.6f + 0.27f * hgt, z, 0.26f, 0.54f * hgt, 0.42f, coat);
      bx(S, x - face * 0.2f, 1.63f, z, 0.42f, 0.15f, 0.36f, coat); bx(S, x - face * 0.38f, 1.4f, z, 0.13f, 0.48f, 0.34f, coat);
      bx(S, x, 1.6f + 0.54f * hgt + 0.12f, z, 0.2f, 0.23f, 0.19f, hair); bx(S, x - face * 0.1f, 1.6f + 0.54f * hgt + 0.1f, z, 0.02f, 0.15f, 0.15f, skin);
    } else {
      bx(S, x, FLOOR + 0.43f * hgt, z, 0.3f, 0.86f * hgt, 0.34f, {hex(0x17181c), 0.9f, MAT_PLAIN, hex(0x17181c), 0.3f});
      bx(S, x, FLOOR + 1.16f * hgt, z, 0.32f, 0.6f * hgt, 0.44f, coat);
      bx(S, x, FLOOR + 1.58f * hgt, z, 0.2f, 0.23f, 0.19f, hair); bx(S, x + face * 0.1f, FLOOR + 1.57f * hgt, z, 0.02f, 0.15f, 0.15f, skin);
      bx(S, x + face * 0.06f, FLOOR + 1.62f * hgt, z + 0.24f, 0.08f, 0.5f, 0.08f, coat);                // an arm up to the strap
    }
  };
  for (int i = 1; i <= 3; i++) {   // long benches between the doors, the rail above them hung with straps
    float z0 = spans[i][0] + 0.12f, z1 = spans[i][1] - 0.12f, zm = (z0 + z1) / 2, len = z1 - z0;
    for (float sx : {-1.f, 1.f}) {
      bx(S, sx * 1.13f, FLOOR + 0.23f, zm, 0.46f, 0.46f, len, seat);
      bx(S, sx * 1.31f, FLOOR + 0.66f, zm, 0.09f, 0.42f, len, seatB);
      for (float e : {z0, z1}) { bx(S, sx * 1.12f, FLOOR + 0.55f, e, 0.5f, 1.1f, 0.03f, lining); bx(S, sx * 0.9f, (FLOOR + 3.38f) / 2, e, 0.035f, 3.38f - FLOOR, 0.035f, pole); }   // end screens and the poles at the doors
      bx(S, sx * 0.82f, 2.98f, zm, 0.03f, 0.03f, len + 0.3f, pole);
      for (float z = z0 + 0.3f; z < z1 - 0.2f; z += 0.5f) { bx(S, sx * 0.82f, 2.85f, z, 0.015f, 0.24f, 0.03f, strapS); bx(S, sx * 0.82f, 2.7f, z, 0.02f, 0.09f, 0.11f, strapS); }
      bx(S, sx * 1.22f, 3.05f, zm, 0.32f, 0.02f, len, pole);                                              // luggage rack
      for (float z = z0 + 0.27f; z < z1 - 0.2f; z += 0.47f) if (R.chance(0.42f)) person(sx * 1.1f, z, sx, true);
    }
  }
  for (int k = R.irange(2, 5); k > 0; k--) { float z = DOORS[R.irange(0, cab ? 2 : 3)] + R.range(-0.5f, 0.5f), x = R.range(-0.45f, 0.45f); person(x, z, R.chance(0.5f) ? 1.f : -1.f, false); }
  // ---- under the floor ----
  for (float sz : {-1.f, 1.f}) {
    bx(S, 0, 0.6f, sz * 6.6f, 2.2f, 0.42f, 3.0f, under);
    for (float sx : {-1.f, 1.f}) bx(S, sx * 1.12f, 0.55f, sz * 6.6f, 0.12f, 0.3f, 2.5f, {hex(0x2a2c30), 0.7f});                         // bogie side frames
    for (float az : {-1.05f, 1.05f}) {
      for (float sx : {-1.f, 1.f}) cylX(S, v3(sx * 0.72f, 0.43f, sz * 6.6f + az), 0.43f, 0.13f, 16, {hex(0x2e3033), 0.5f, MAT_METAL}, {hex(0x4a4d52), 0.45f, MAT_METAL});
      bx(S, 0, 0.43f, sz * 6.6f + az, 1.4f, 0.12f, 0.12f, under);
    }
  }
  bx(S, 0, 0.82f, 0, 2.5f, 0.36f, 9.2f, under);
  for (int k = 0; k < 5; k++) bx(S, R.chance(0.5f) ? -0.75f : 0.75f, 0.62f, -3.6f + k * 1.8f + R.range(-0.2f, 0.2f), R.range(0.8f, 1.2f), 0.42f, R.range(0.9f, 1.5f), {hex(R.chance(0.5f) ? 0x24262a : 0x33363a), 0.75f});
  bx(S, 0, 0.75f, -HL - 0.2f, 0.26f, 0.22f, 0.5f, {hex(0x3a3d40), 0.5f, MAT_METAL});                    // couplers
  if (!cab) bx(S, 0, 0.75f, HL + 0.2f, 0.26f, 0.22f, 0.5f, {hex(0x3a3d40), 0.5f, MAT_METAL});
  if (!cab) return;
  // ---- the driving end: black mask round the windscreen, destination board, lamp housings, skirt, coupler ----
  const float F = HL;
  bx(S, 0, (1.0f + 1.9f) / 2, F - 0.02f, 2 * HW, 0.9f, 0.04f, steel);
  bx(S, 0, (1.9f + BODY_TOP) / 2, F - 0.02f, 2 * HW, BODY_TOP - 1.9f, 0.04f, {hex(0x0c0d10), 0.22f});
  bx(S, -0.02f, 2.5f, F + 0.005f, 2.5f, 0.98f, 0.012f, {hex(0x070a0e), 0.05f, MAT_GLASS});            // windscreen
  bx(S, 0.72f, 2.5f, F + 0.014f, 0.035f, 0.98f, 0.01f, {hex(0x0c0d10), 0.3f});                         // the pillar beside the emergency door
  for (float sx : {-0.55f, 0.1f}) beam(S, v3(sx, 2.05f, F + 0.03f), v3(sx + 0.42f, 2.75f, F + 0.03f), 0.022f, {hex(0x050505), 0.5f});   // wipers
  bx(S, 0, 3.27f, F + 0.004f, 1.5f, 0.3f, 0.012f, {hex(0x050506), 0.3f});
  if (!S.townSigns.empty()) {
    float h = 0.24f, w = std::min(1.4f, h * S.townSigns[0].aspect), y = 3.27f, z = F + 0.013f;
    quadUV(S, v3(-w / 2, y - h / 2, z), v3(w / 2, y - h / 2, z), v3(w / 2, y + h / 2, z), v3(-w / 2, y + h / 2, z), v3(0, 0, 1), {hex(0xffffff), 0.5f, MAT_SIGN, {1, 1, 1}, 1.8f}, S.townSigns[0]);
  } else bx(S, 0, 3.27f, F + 0.012f, 1.2f, 0.2f, 0.004f, {hex(0x101010), 0.3f, MAT_PLAIN, hex(0xffa030), 2.2f});
  bx(S, 0, 1.69f, F + 0.004f, 2 * HW - 0.04f, 0.13f, 0.012f, line1); bx(S, 0, 1.59f, F + 0.004f, 2 * HW - 0.04f, 0.035f, 0.012f, line2);
  for (float sx : {-1.f, 1.f}) {
    bx(S, sx * 0.95f, 1.36f, F + 0.012f, 0.5f, 0.3f, 0.03f, {hex(0x1a1c20), 0.25f, MAT_METAL});         // lamp housing: headlamp over tail lamp
    bx(S, sx * 1.3f, 2.3f, F + 0.03f, 0.03f, 0.9f, 0.03f, {hex(0xd8dce0), 0.3f, MAT_METAL});            // grab rail
  }
  bx(S, 0, 0.62f, F - 0.35f, 2.7f, 0.62f, 0.7f, {hex(0x2c2f33), 0.6f});                                // skirt
  bx(S, 0, 0.42f, F + 0.04f, 2.3f, 0.2f, 0.1f, {hex(0x2c2f33), 0.6f});
  bx(S, 0, 0.78f, F + 0.25f, 0.3f, 0.26f, 0.55f, {hex(0x3a3d40), 0.5f, MAT_METAL});                     // coupler
  bx(S, 0.5f, BODY_TOP + 0.5f, 8.9f, 0.03f, 0.55f, 0.03f, {hex(0x2a2c30), 0.5f, MAT_METAL});            // radio aerial
}
}  // namespace

const TownMeshes &townMeshes() { return gM; }
void buildPlaceMeshes(Scene &S, TownMeshes &M);   // places.cpp

void buildTownMeshes(Scene &S) {
  RNG R(8086);
  { Range g(S, gM.cab); trainCar(S, R, true); }
  { Range g(S, gM.mid[0]); trainCar(S, R, false); }
  { Range g(S, gM.mid[1]); trainCar(S, R, false); }
  S.trainCar = gM.mid[0];   // (the renderer already knows this one; the other two join it through extraRT)
  S.extraRT.push_back(gM.cab); S.extraRT.push_back(gM.mid[1]);
  {   // one leaf of a sliding door on the +x side: bare stainless, a window in the upper half (it runs between the skin and the lining)
    Range g(S, gM.door);
    const Surf leaf{hex(0xb6babd), 0.3f, MAT_METAL, hex(0xb6babd), 0.1f}, rubber{hex(0x0c0c0d), 0.8f};
    const float x = 1.372f, w = 0.025f;
    bx(S, x, (FLOOR + 2.05f) / 2, 0, w, 2.05f - FLOOR, 0.65f, leaf);
    bx(S, x, (2.88f + DOOR_TOP) / 2, 0, w, DOOR_TOP - 2.88f, 0.65f, leaf);
    for (float e : {-1.f, 1.f}) bx(S, x, (2.05f + 2.88f) / 2, e * 0.2675f, w, 0.83f, 0.115f, leaf);
    bx(S, x + 0.004f, (FLOOR + DOOR_TOP) / 2, 0.318f, w, DOOR_TOP - FLOOR, 0.016f, rubber); bx(S, x + 0.004f, (FLOOR + DOOR_TOP) / 2, -0.318f, w, DOOR_TOP - FLOOR, 0.016f, rubber);
  }
  {   // single-arm pantograph, standing on its insulators at the middle of the roof
    Range g(S, gM.panto);
    const Surf iron{hex(0x3a3d42), 0.5f, MAT_METAL}, ins{hex(0xd8d4c8), 0.4f}, strip{hex(0x6a4a30), 0.5f, MAT_METAL};
    float y0 = BODY_TOP + 0.34f;
    for (float sx : {-0.5f, 0.5f}) for (float sz : {-0.7f, 0.7f}) bx(S, sx, y0 + 0.08f, sz, 0.1f, 0.16f, 0.1f, ins);
    bx(S, 0, y0 + 0.19f, 0, 1.2f, 0.06f, 1.6f, iron);
    beam(S, v3(0, y0 + 0.22f, -0.65f), v3(0, y0 + 0.82f, 0.55f), 0.07f, iron);
    beam(S, v3(0.12f, y0 + 0.22f, -0.3f), v3(0.08f, y0 + 0.6f, 0.15f), 0.035f, iron);
    beam(S, v3(0, y0 + 0.82f, 0.55f), v3(0, 5.14f, -0.15f), 0.05f, iron);
    for (float sz : {-0.3f, 0.f}) { bx(S, 0, 5.18f, sz, 1.5f, 0.035f, 0.05f, strip); for (float sx : {-1.f, 1.f}) beam(S, v3(sx * 0.75f, 5.18f, sz), v3(sx * 0.98f, 5.02f, sz), 0.03f, iron); }
    bx(S, 0, 5.14f, -0.15f, 0.9f, 0.03f, 0.34f, iron);
  }
  {   // lamps at the driving end (cab space): white LED headlamps for the leading car, red for the last
    Range g(S, gM.lampHead);
    for (float sx : {-1.f, 1.f}) bx(S, sx * 0.95f, 1.43f, HL + 0.03f, 0.4f, 0.1f, 0.012f, {hex(0xffffff), 0.2f, MAT_PLAIN, hex(0xf4f8ff), 7.9f});
  }
  {
    Range g(S, gM.lampTail);
    for (float sx : {-1.f, 1.f}) bx(S, sx * 0.95f, 1.29f, HL + 0.03f, 0.4f, 0.08f, 0.012f, {hex(0x400404), 0.2f, MAT_PLAIN, hex(0xff1a0a), 5.5f});
  }
  {   // barrier arm: pivot at the origin, one unit long toward +x (scaled to the road); a counterweight behind the pivot, red lamps along it
    Range g(S, gM.arm);
    for (int k = 0; k < 10; k++) bx(S, (k + 0.5f) / 10, 0, 0, 0.1f, 0.085f, 0.085f, {hex(k % 2 ? 0x101010 : 0xf2c21a), 0.5f, MAT_PLAIN, hex(k % 2 ? 0x000000 : 0xf2c21a), k % 2 ? 0.f : 0.07f});
    bx(S, -0.06f, 0, 0, 0.12f, 0.16f, 0.2f, {hex(0x2a2c30), 0.6f, MAT_METAL});
    for (float x : {0.3f, 0.62f, 0.94f}) bx(S, x, 0.075f, 0, 0.012f, 0.07f, 0.07f, {hex(0x300404), 0.3f, MAT_PLAIN, hex(0xff1408), 2.2f});
    bx(S, 0.5f, -0.12f, 0, 0.5f, 0.012f, 0.012f, {hex(0x101010), 0.6f}); for (float x : {0.3f, 0.5f, 0.7f}) bx(S, x, -0.07f, 0, 0.004f, 0.1f, 0.01f, {hex(0x101010), 0.6f});   // the hanging skirt wire
  }
  {   // one lit arrow of the direction indicator: points toward +x, faces +z
    Range g(S, gM.arrow);
    const Surf lit{hex(0x401000), 0.3f, MAT_PLAIN, hex(0xff3a10), 5.f};
    bx(S, -0.05f, 0, 0, 0.2f, 0.05f, 0.004f, lit);
    tri(S, v3(0.05f, -0.09f, 0.002f), v3(0.17f, 0, 0.002f), v3(0.05f, 0.09f, 0.002f), v3(0, 0, 1), lit);
  }
  buildPlaceMeshes(S, gM);
}

// ================================================================== the timetable and the crossings
Town::Town(const Scene &scene) : S(scene) {
  // the line comes in over the bay on its trestle and leaves through the hill to the south
  zNorth = S.z0 - 400 + 0; zSouth = S.z1 + 60;
  for (float z = 0; z < S.z1 + 400; z += 2) if (S.hillAt(RAIL_X, z) > 12.f) { zSouth = z + 40; break; }   // out of sight once well inside the hillside
  trains[0].dir = 1; trains[1].dir = -1;
  trains[0].next = 22; trains[1].next = 92;
  if (const char *e = getenv("NS_TRAIN")) { float v = float(atof(e)); trains[0].next = 1; trains[1].next = v > 1.5f ? v : 60; }
  xings.resize(S.crossings.size());
  void initPlaces(Town &);
  initPlaces(*this);
  if (getenv("NS_DEBUG")) fprintf(stderr, "rail: z %.0f .. %.0f, hill at the south end %.1f, %zu crossings\n", zNorth, zSouth, S.hillAt(RAIL_X, zSouth), xings.size());
}

void Town::updateRail(float dt) {
  for (auto &t : trains) {
    t.prevZ = t.z;
    if (!t.active) {
      if (clock >= t.next) {
        t.active = true; t.phase = 0; t.v = TRAIN_VMAX; t.doors = 0; t.next = clock + PERIOD;
        t.z = t.dir > 0 ? zNorth - TRAIN_LENGTH / 2 : zSouth + TRAIN_LENGTH / 2; t.prevZ = t.z;
      }
      continue;
    }
    stepTrain(t, dt);
    float want = t.phase == 1 && t.dwell < DWELL - 0.9f && t.dwell > 2.8f ? 1.f : 0.f;
    t.doors += clampf(want - t.doors, -dt / 1.3f, dt / 1.3f);
    if ((t.dir > 0 && t.z - TRAIN_LENGTH / 2 > zSouth) || (t.dir < 0 && t.z + TRAIN_LENGTH / 2 < zNorth)) t.active = false;
  }
  // where each train will be over the next seconds (it knows it is going to stop, and for how long)
  for (int i = 0; i < 2; i++) {
    foreN[i] = 0;
    if (!trains[i].active) continue;
    Train c = trains[i];
    for (int k = 0; k < FN; k++) { fore[i][0][k] = c.z + c.dir * TRAIN_LENGTH / 2; fore[i][1][k] = c.z - c.dir * TRAIN_LENGTH / 2; stepTrain(c, FDT); }
    foreN[i] = FN;
  }
  bells.clear();
  for (size_t ci = 0; ci < xings.size(); ci++) {
    Xing &x = xings[ci]; const Crossing &c = S.crossings[ci];
    x.dirs = 0; x.tA = 99; x.tB = 0;
    for (int i = 0; i < 2; i++) {
      if (!foreN[i]) continue;
      float d = trains[i].dir, tA = 99, tB = 99;
      for (int k = 0; k < FN; k++) if ((fore[i][0][k] - c.z) * d >= 0) { tA = k * FDT; break; }
      if (tA > 90) continue;
      for (int k = 0; k < FN; k++) if ((fore[i][1][k] - c.z) * d >= 8) { tB = k * FDT; break; }
      if (tA == 0) tA = -((fore[i][0][0] - c.z) * d) / TRAIN_VMAX;
      if (tB <= 0) continue;
      if (tA < 10) x.dirs |= i == 0 ? 1 : 2;
      x.tA = std::min(x.tA, tA); x.tB = std::max(x.tB, tB);
    }
    x.ring = x.tB > 0 && x.tA < 9.f;
    bool down = x.tB > 0 && x.tA < 6.5f;
    x.prevArm = x.arm;
    x.arm += clampf((down ? 0.f : 1.4f) - x.arm, -dt * 0.7f, dt * 0.7f);
    if (x.ring) bells.push_back(simd_make_float3(c.x, 2.5f, c.z));
  }
}

bool Town::window(float z, float &tA, float &tB) const {
  const Xing *best = nullptr; float bd = 12;
  for (size_t ci = 0; ci < xings.size(); ci++) { float d = fabsf(S.crossings[ci].z - z); if (d < bd) { bd = d; best = &xings[ci]; } }
  if (best) { tA = best->tA; tB = best->tB; return tB > 0 && tA < 10; }
  // not at a crossing (the camera asking about a stretch of open track): straight from the forecast
  bool any = false; tA = 99; tB = 0;
  for (int i = 0; i < 2; i++) {
    if (!foreN[i]) continue;
    float d = trains[i].dir, a = 99, b = 99;
    for (int k = 0; k < FN; k++) if ((fore[i][0][k] - z) * d >= 0) { a = k * FDT; break; }
    if (a > 90) continue;
    for (int k = 0; k < FN; k++) if ((fore[i][1][k] - z) * d >= 8) { b = k * FDT; break; }
    if (a == 0) a = -((fore[i][0][0] - z) * d) / TRAIN_VMAX;
    if (b <= 0) continue;
    tA = std::min(tA, a); tB = std::max(tB, b); any = true;
  }
  return any && tA < 10;
}

bool Town::pedHold(float x0, float z0, float x1) const {
  if (!(fabsf(x0 - RAIL_X) >= 7.0f && fabsf(x1 - RAIL_X) < 7.0f)) return false;   // only someone about to step past the barrier
  for (size_t ci = 0; ci < xings.size(); ci++) { const Crossing &c = S.crossings[ci]; if (fabsf(c.z - z0) < c.halfW + c.walk + 4 && xings[ci].ring) { static int said = 0; if (said < 3 && getenv("NS_DEBUG")) { said++; fprintf(stderr, "t=%.1f someone on foot waits at the barrier, %.1f %.1f\n", clock, x0, z0); } return true; } }
  return false;
}

const Town::Train *Town::nearTrain(simd_float3 p) const {
  const Train *best = nullptr; float bd = 1e9f;
  for (auto &t : trains) { if (!t.active) continue; float d = hypotf(RAIL_X - p.x, clampf(p.z, t.z - TRAIN_LENGTH / 2, t.z + TRAIN_LENGTH / 2) - p.z); if (d < bd) { bd = d; best = &t; } }
  return best;
}

void Town::railBodies(Physics &P) { for (auto &t : trains) t.body = P.addObstacle(HW, 1.9f, TRAIN_LENGTH / 2 - 0.2f); }
void Town::moveRail(Physics &P, float dt) {
  for (auto &t : trains) {
    if (t.body < 0) continue;
    if (t.active) P.moveObstacle(t.body, RAIL_X + t.dir * TRACK_OFF, RAIL_TOP + 2.0f, t.z, 0, dt); else P.moveObstacle(t.body, 0, -300, 0, 0, dt);
  }
}

void Town::drawRail(FrameData &out, simd_float3 cam) {
  const TownMeshes &M = gM;
  auto add = [&](std::vector<InstanceData> &v, const simd_float4x4 &m, const simd_float4x4 &prev) { v.push_back({m, cut ? m : prev, WHITE}); };
  auto flush = [&](std::vector<InstanceData> &v, MeshRange r, bool rt) {
    if (v.empty() || !r.count) return;
    uint32_t first = uint32_t(out.inst.size());
    out.inst.insert(out.inst.end(), v.begin(), v.end());
    out.draws.push_back({r, first, uint32_t(v.size()), rt});
  };
  std::vector<InstanceData> cabs, mids[2], doors, pantos, heads, tails;
  for (auto &t : trains) {
    if (!t.active) continue;
    float dCam = hypotf(RAIL_X - cam.x, clampf(cam.z, t.z - TRAIN_LENGTH / 2, t.z + TRAIN_LENGTH / 2) - cam.z);
    if (dCam > 900) continue;
    float tx = RAIL_X + t.dir * TRACK_OFF, back = t.prevZ - t.z;
    for (int i = 0; i < TRAIN_CARS; i++) {
      float zc = t.z + t.dir * (TRAIN_CARS / 2 - 0.5f - i) * TRAIN_PITCH;
      bool lead = i == 0, last = i == TRAIN_CARS - 1;
      float yaw = (t.dir > 0) == (lead || (!last && i % 2 == 0)) ? 0.f : PI;
      simd_float4x4 m = T(v3(tx, RAIL_TOP, zc)) * RY(yaw), pm = T(v3(tx, RAIL_TOP, zc + back)) * RY(yaw);
      if (lead || last) { add(cabs, m, pm); add(lead ? heads : tails, m, pm); }
      else add(mids[i % 2], m, pm);
      if (dCam > 260) continue;
      if (i == 1 || i == 4) add(pantos, m, pm);
      for (float side : {-1.f, 1.f}) for (float dz : DOORS) for (float e : {-1.f, 1.f}) {
        float open = side == t.dir ? t.doors : 0.f, o = e * (0.325f + 0.6f * open * open * (3 - 2 * open));
        simd_float4x4 r = RY(side > 0 ? 0.f : PI);
        add(doors, T(v3(tx, RAIL_TOP, zc + dz + o)) * r, T(v3(tx, RAIL_TOP, zc + back + dz + o)) * r);
      }
    }
    // the headlamp beam
    if (dCam < 400 && out.spots.size() < 8) {
      V3 hp = v3(tx, 1.75f, t.z + t.dir * (TRAIN_LENGTH / 2 + 0.3f));
      out.spots.push_back({simd_make_float4(hp.x, hp.y, hp.z, 95), simd_make_float4(0, -0.07f, t.dir, cosf(0.5f)), simd_make_float4(0.95f, 0.97f, 1.0f, 0) * 1300.f});
    }
  }
  flush(cabs, M.cab, true); flush(mids[0], M.mid[0], true); flush(mids[1], M.mid[1], true);
  flush(doors, M.door, false); flush(pantos, M.panto, false); flush(heads, M.lampHead, false); flush(tails, M.lampTail, false);
  // barrier arms, and the direction arrows on the posts
  std::vector<InstanceData> arms, arrows;
  for (size_t ci = 0; ci < xings.size(); ci++) {
    const Crossing &c = S.crossings[ci]; const Xing &x = xings[ci];
    for (int k = 0; k < 4; k++) {
      simd_float4x4 base = T(v3(c.arm[k].x, c.arm[k].y, c.arm[k].z)) * RY(c.arm[k].w);
      add(arms, base * RZ(x.arm) * SC(c.armLen, 1, 1), base * RZ(x.prevArm) * SC(c.armLen, 1, 1));
      if (!x.ring) continue;
      float sgn = k < 2 ? -1.f : 1.f;
      V3 f = v3(c.tx * sgn, 0, c.tz * sgn), p = v3(c.arm[k].x + f.x * 0.22f, c.arm[k].y - 1.02f, c.arm[k].z + f.z * 0.22f);
      float a = atan2f(f.x, f.z);
      for (int tr = 0; tr < 2; tr++) {
        if (!(x.dirs & (1 << tr))) continue;
        float s = -sinf(a) * (tr == 0 ? 1.f : -1.f);   // which way along the board this train is heading
        simd_float4x4 m = T(p + v3(0, 1.93f, 0) + f * 0.105f) * RY(a) * T(v3(s > 0 ? 0.2f : -0.2f, 0, 0)) * RZ(s > 0 ? 0.f : PI);
        add(arrows, m, m);
      }
    }
  }
  flush(arms, M.arm, false); flush(arrows, M.arrow, false);
}

void Town::railSprites(FrameData &out, simd_float3 right, simd_float3 up, simd_float3 cam) {
  auto sprite = [&](V3 c, V3 ax, V3 ay, simd_float4 col) {
    static const float Q[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    for (auto &q : Q) { V3 p = c + ax * q[0] + ay * q[1]; out.particles.push_back({{p.x, p.y, p.z}, 3, {q[0] * 0.5f + 0.5f, q[1] * 0.5f + 0.5f}, {0, 0}, {col.x, col.y, col.z, col.w}}); }
  };
  for (auto &t : trains) {
    if (!t.active) continue;
    float tx = RAIL_X + t.dir * TRACK_OFF;
    for (float e : {1.f, -1.f}) {
      V3 p = v3(tx, RAIL_TOP + (e > 0 ? 1.43f : 1.29f), t.z + t.dir * e * (TRAIN_LENGTH / 2 - 0.3f + 0.06f));
      if (simd_distance_squared(p, cam) > 320 * 320) continue;
      float facing = (cam.z - p.z) * t.dir * e;   // only from in front of that end
      if (facing < 0) continue;
      float a = clampf(facing / 12.f, 0, 1);
      for (float sx : {-0.95f, 0.95f}) {
        float sz = e > 0 ? 0.6f : 0.3f;
        sprite(p + v3(sx, 0, 0), right * sz, up * sz, e > 0 ? simd_make_float4(1.5f * a, 1.55f * a, 1.6f * a, 0) : simd_make_float4(0.9f * a, 0.05f * a, 0.03f * a, 0));
      }
    }
  }
  int on = int(clock * 2.1f) & 1;
  for (size_t ci = 0; ci < xings.size(); ci++) {
    const Crossing &c = S.crossings[ci];
    if (!xings[ci].ring) continue;
    for (int l = 0; l < 8; l++) if ((l & 1) == on) sprite(c.lamp[l], right * 0.34f, up * 0.34f, simd_make_float4(2.4f, 0.12f, 0.06f, 0));
  }
}
