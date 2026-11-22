// INACTIVE bench candidate: not loaded by either robot. No I/O.
#pragma once
#include <algorithm>
#include <cstdint>
// Only the normal, positive forward bounded-command path may use this envelope.
// Safety zero, inactive authority, rotation, strafe and guided updates bypass it.
inline double normal_forward_envelope(bool active, double x, double y, double yaw,
    int64_t now, int64_t accepted_start, int64_t deadline, int64_t window) {
  if (!active || now >= deadline || now < accepted_start) return 0.0;
  if (x <= 0 || y != 0 || yaw != 0 || window <= 0) return 1.0;
  const double u=std::max(0.0,std::min(1.0,
      double(std::min(now-accepted_start,deadline-now))/double(window)));
  return u*u*(3.0-2.0*u);
}
