// Poses, joint limits and moves. No Arduino dependencies, so the same code is
// compiled on the host and its output is swept through the CAD collision tests.
//
// Angles are in degrees. Left and right are the robot's own.
//   hip:   0 = foot straight ahead, positive = toes turned outward
//   ankle: 0 = sole flat, positive = outer edge of the sole lifted
#pragma once
#include <math.h>

#include "limits.h"

struct Pose {
  float hipL, hipR, ankleL, ankleR;
};

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Pull any pose back inside the range proven collision-free in tests/verify.py.
static inline Pose clampPose(Pose p) {
  p.hipL = clampf(p.hipL, -HIP_MAX_DEG, HIP_MAX_DEG);
  p.hipR = clampf(p.hipR, -HIP_MAX_DEG, HIP_MAX_DEG);
  p.ankleL = clampf(p.ankleL, -ANKLE_MAX_DEG, ANKLE_MAX_DEG);
  p.ankleR = clampf(p.ankleR, -ANKLE_MAX_DEG, ANKLE_MAX_DEG);
  float splay = p.hipL + p.hipR;  // negative = toes in
  if (-splay > TOE_IN_SUM_MAX_DEG) {
    float d = (-splay - TOE_IN_SUM_MAX_DEG) / 2;
    p.hipL += d;
    p.hipR += d;
  } else if (splay > TOE_OUT_SUM_MAX_DEG) {
    float d = (splay - TOE_OUT_SUM_MAX_DEG) / 2;
    p.hipL -= d;
    p.hipR -= d;
  }
  float innerUp = -(p.ankleL + p.ankleR);
  if (innerUp > INNER_UP_SUM_MAX_DEG) {
    float d = (innerUp - INNER_UP_SUM_MAX_DEG) / 2;
    p.ankleL += d;
    p.ankleR += d;
  }
  return p;
}

enum Move { MOVE_HOME, MOVE_FORWARD, MOVE_BACK, MOVE_LEFT, MOVE_RIGHT, MOVE_SWAY, MOVE_BOUNCE, MOVE_SHIMMY, MOVE_COUNT };

static const char *const MOVE_NAMES[MOVE_COUNT] = {"home", "forward", "back", "left", "right", "sway", "bounce", "shimmy"};
// Milliseconds per cycle. A walk cycle is one stride (both feet step once).
static const int MOVE_PERIOD_MS[MOVE_COUNT] = {500, 1200, 1200, 1200, 1200, 1400, 700, 450};

#define GAIT_LEAN_DEG 22.0f   // ankle swing that puts the weight on one foot
#define GAIT_STEP_DEG 25.0f   // hip swing; 35 mm forward per stride
#define GAIT_TURN_DEG 10.0f   // hip swing of the slower side when turning

// Pose of a move at `phase` cycles into it (fraction part is used). `gain` 0..1 scales the amplitude.
static inline Pose movePose(Move m, float phase, float gain) {
  const float t = 2.0f * (float)M_PI * (phase - floorf(phase));
  const float s = sinf(t), c = cosf(t);
  Pose p = {0, 0, 0, 0};
  switch (m) {
    case MOVE_FORWARD:
    case MOVE_BACK: {
      const float step = (m == MOVE_FORWARD ? 1.0f : -1.0f) * GAIT_STEP_DEG * c;
      p = {step, -step, GAIT_LEAN_DEG * s, -GAIT_LEAN_DEG * s};
      break;
    }
    case MOVE_LEFT:  // the left hip swings further, so the robot turns to its left
      p = {GAIT_STEP_DEG * c, -GAIT_TURN_DEG * c, GAIT_LEAN_DEG * s, -GAIT_LEAN_DEG * s};
      break;
    case MOVE_RIGHT:
      p = {GAIT_TURN_DEG * c, -GAIT_STEP_DEG * c, GAIT_LEAN_DEG * s, -GAIT_LEAN_DEG * s};
      break;
    case MOVE_SWAY:
      p = {0, 0, 20.0f * s, -20.0f * s};
      break;
    case MOVE_BOUNCE: {  // up onto the inner edges of both feet and back
      const float a = 18.0f * (0.5f - 0.5f * c);
      p = {0, 0, a, a};
      break;
    }
    case MOVE_SHIMMY:
      p = {15.0f * s, -15.0f * s, 0, 0};
      break;
    default:
      break;
  }
  p.hipL *= gain;
  p.hipR *= gain;
  p.ankleL *= gain;
  p.ankleR *= gain;
  return clampPose(p);
}
