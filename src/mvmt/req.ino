#include "req.h"
#include <cmath>

Steps Move::toSteps() const {
  float dist = by;
  constexpr float wheel_perimeter = M_PI * WHEEL_DIAMETER;
  constexpr float dstep = wheel_perimeter / STEPS_PER_ROTATION;
  if (k == MvmtKind::Rotation) {
    constexpr float perimeter = WHEEL_DISTANCE * 2.0 * M_PI;
    dist = perimeter / 2.0 * (by / 360.0);
  }
}

int leftFactor(MvmtKind k) { return k == MvmtKind::Rotation ? 1 : -1; }
