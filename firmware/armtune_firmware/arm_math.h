// Arm kinematics with no Arduino dependencies, so the test suite can compile it on a computer
// and compare it with the Python version.
#pragma once
#include <math.h>
#include "calibration.h"

namespace arm {
const float DEG = 57.29577951f;

inline float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

inline bool servosFor(const float q[4], float s[4]) {
  bool ok = true;
  for (int i = 0; i < 4; i++) {
    s[i] = cal::SERVO_ZERO[i] + cal::SERVO_DIR[i] * q[i];
    if (s[i] < -0.001f || s[i] > 180.001f) ok = false;
  }
  return ok;
}

// Joint angles (yaw, shoulder, elbow, wrist) in degrees for one exact hand pitch. False if too far.
inline bool pose(float x, float y, float z, float pitch, float q[4]) {
  const float a = pitch / DEG;
  const float wr = sqrtf(x * x + y * y) - cal::HAND * cosf(a);
  const float wz = z - cal::SHOULDER_HEIGHT - cal::HAND * sinf(a);
  const float c = (wr * wr + wz * wz - cal::UPPER * cal::UPPER - cal::FORE * cal::FORE) / (2 * cal::UPPER * cal::FORE);
  if (!(c >= -1.0f && c <= 1.0f)) return false;
  const float e = -acosf(c);
  const float s = atan2f(wz, wr) - atan2f(cal::FORE * sinf(e), cal::UPPER + cal::FORE * cosf(e));
  q[0] = atan2f(x, y) * DEG;
  q[1] = wrap180(s * DEG);
  q[2] = e * DEG;
  q[3] = wrap180((a - s - e) * DEG);
  return true;
}

// Turn wanted joint angles into commands that cancel the learned errors.
// Sag depends on where the joints land before sagging, the same rule as in Python.
inline void correct(const float q[4], float cmd[4]) {
  const float full = cal::UPPER + cal::FORE + cal::HAND;
  for (int i = 0; i < 4; i++) cmd[i] = q[i] - cal::OFFSET[i];
  for (int k = 0; k < 6; k++) {
    const float s = (cmd[1] + cal::OFFSET[1]) / DEG;
    const float se = s + (cmd[2] + cal::OFFSET[2]) / DEG;
    const float r = fabsf(cal::UPPER * cosf(s) + cal::FORE * cosf(se) + cal::HAND * cosf(se + (cmd[3] + cal::OFFSET[3]) / DEG));
    cmd[1] = q[1] - cal::OFFSET[1] + cal::SAG * r / full;
  }
}

inline bool solveAtPitch(float x, float y, float z, float pitch, float servo[4]) {
  float q[4], cmd[4];
  if (pitch < -90 || pitch > 45 || !pose(x, y, z, pitch, q)) return false;
  correct(q, cmd);
  return servosFor(cmd, servo);
}

// Corrected servo angles for a point, with the hand as close to `pitch` as the servos allow.
inline bool solve(float x, float y, float z, float pitch, float servo[4]) {
  for (int d = 0; d <= 180; d++) {
    if (solveAtPitch(x, y, z, pitch + d, servo)) return true;
    if (d && solveAtPitch(x, y, z, pitch - d, servo)) return true;
  }
  return false;
}
}  // namespace arm
