// Host-side check of the firmware's motion code. Prints every pose the moves
// produce as JSON; tests/verify.py sweeps them through the CAD collision model.
// Also hammers clampPose with random input and fails if a limit is ever exceeded.
#include <cstdio>
#include <initializer_list>
#include <cstdlib>

#include "../include/gait.h"

static bool inside(const Pose &p) {
  const float e = 1e-3f;
  if (fabsf(p.hipL) > HIP_MAX_DEG + e || fabsf(p.hipR) > HIP_MAX_DEG + e) return false;
  if (fabsf(p.ankleL) > ANKLE_MAX_DEG + e || fabsf(p.ankleR) > ANKLE_MAX_DEG + e) return false;
  if (-(p.hipL + p.hipR) > TOE_IN_SUM_MAX_DEG + e || (p.hipL + p.hipR) > TOE_OUT_SUM_MAX_DEG + e) return false;
  return -(p.ankleL + p.ankleR) <= INNER_UP_SUM_MAX_DEG + e;
}

int main() {
  int bad = 0;
  srand(7);
  for (int i = 0; i < 200000; i++) {
    Pose p = {(rand() % 1800 - 900) / 10.0f, (rand() % 1800 - 900) / 10.0f, (rand() % 1800 - 900) / 10.0f,
              (rand() % 1800 - 900) / 10.0f};
    if (!inside(clampPose(p))) bad++;
  }
  printf("{\"clamp_failures\": %d, \"moves\": {", bad);
  for (int m = 0; m < MOVE_COUNT; m++) {
    printf("%s\"%s\": [", m ? ", " : "", MOVE_NAMES[m]);
    bool first = true;
    for (float gain : {0.5f, 1.0f}) {
      for (int i = 0; i < 24; i++) {
        Pose p = movePose((Move)m, i / 24.0f, gain);
        printf("%s[%.2f, %.2f, %.2f, %.2f]", first ? "" : ", ", p.hipL, p.hipR, p.ankleL, p.ankleR);
        first = false;
      }
    }
    printf("]");
  }
  printf("}}\n");
  return bad ? 1 : 0;
}
