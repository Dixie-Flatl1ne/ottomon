// Joint limits proven collision-free by tests/verify.py. Keep the two in step:
// the test bench reads these numbers and sweeps every combination inside them.
#pragma once

#define HIP_MAX_DEG 30        // hip yaw either way from straight ahead
#define ANKLE_MAX_DEG 25      // ankle roll either way from flat
#define TOE_IN_SUM_MAX_DEG 15 // both feet turned inward, angles added
#define TOE_OUT_SUM_MAX_DEG 20
#define INNER_UP_SUM_MAX_DEG 10 // both inner sole edges lifted, angles added
