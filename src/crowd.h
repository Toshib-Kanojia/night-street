// The people in the street: realistic characters (Microsoft Rocketbox, MIT) moved by motion capture.
// tools/peoplepack.mm prepares the data; this module plays it back on a real skeleton, skins everyone near
// the camera on the CPU each frame, and decides what each person is doing with their body.
#pragma once
#include "scene.h"

namespace crowd {

enum Kind { K_WALKER, K_JOGGER, K_GROUP, K_CROSSER, K_AUDIENCE, K_SITTER };
enum Role : uint8_t { R_WALK, R_JOG, R_TALK, R_WAIT, R_PHONE, R_TEXT, R_DRINK, R_PHOTO, R_POSE, R_WATCH, R_SIT };
enum Carry : uint8_t { C_NONE, C_PHONE, C_TEXT, C_BAG };
enum State : uint8_t { S_STAND, S_START, S_WALK, S_STOP, S_TURN };

// One person's animation state. It lives inside the simulation's own record of that person and is plain data.
struct Agent {
  int16_t chr = -1;            // which character (-1: none loaded)
  uint8_t role = R_WALK, carry = C_NONE, state = S_STAND, slot = 0, groupN = 1;
  bool walked = false, posed = false, umb = true;
  uint32_t seed = 0, group = 0;
  int16_t clip = -1, walkClip = -1, over = -1;   // what is playing; the stride this person walks with; the arm action laid over it
  float t = 0, overT = 0, overW = 0, umbW = 0, umbT = 0;   // positions in frames; how far the overlays are faded in
  float pace = 1, scale = 1, speed = 1.2f;       // playback rate; height factor; natural walking speed (m/s)
  float blendT = 0;            // seconds left of easing from the last pose into the current clip
  float turnScale = 1, waitT = 0, age = 0, lookYaw = 0, lookPitch = 0;
  // the pose last shown (what a new clip eases from)
  int16_t snap[84][4];
  float snapRoot[3] = {0, 90, 0}, snapYaw = 0, snapTr[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  // knocked down (crash_sim.inc): how limp the limbs are (0..1), and where the elbows, hands, knees and feet were, in the world
  float rag = 0; bool ragInit = false; float ragP[8][3], ragQ[8][3];
};

// what the simulation knows about a person this frame
struct Frame {
  simd_float3 pos;             // feet, in the world
  float heading = 0, speed = 0, dt = 0;
  bool running = false, backward = false, wet = false, kerb = false, hasLook = false;
  int cheer = 0;               // 1 clapping, 2 cheering
  simd_float3 look = {0, 0, 0};   // something worth turning the head to
  // knocked down by a car: the trunk is wherever the physics has thrown it (xf: the figure's own frame, feet at the origin); the
  // limbs hang from it and swing under their own weight, and come to rest on the ground (its height: ground)
  bool thrown = false; simd_float4x4 xf = matrix_identity_float4x4; float ground = 0;
};

bool load(Scene &S, const char *dir);   // read the packed characters and clips (false: not there, the old figures are used)
bool ready();
void spawn(Agent &a, uint32_t seed, Kind kind, uint32_t group = 0, int slot = 0, int n = 1);
// Walking driven by the motion capture itself: returns how far (m) the person travels this frame. `want` asks them to
// walk, `faceErr` is how far their heading is from where they should face (rad); a turn made on the spot is reported
// through `turned` when it ends, for the caller to add to the heading.
float walk(Agent &a, float dt, bool want, float faceErr, float *turned);
inline bool standing(const Agent &a) { return a.state == S_STAND; }
inline bool turning(const Agent &a) { return a.state == S_TURN; }
float groupFacing(const Agent &a, simd_float3 pos, float heading);   // people talking face the middle of their group

void begin(const Camera &cam, float time);
void pose(Agent &a, const Frame &f);     // choose and advance the animation, queue the figure for drawing
void flush(const Scene &S, FrameData &out);   // skin everyone queued (all cores) and add them, and what they hold, to the frame

}  // namespace crowd
