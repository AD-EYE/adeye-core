#ifndef ADEYE_NORMAL_STEERING_LIMITS_H
#define ADEYE_NORMAL_STEERING_LIMITS_H

#include <algorithm>
#include <cmath>

namespace adeye {
// Normal planner steering is limited to 35 degrees, expressed in radians.
constexpr double kNormalSteeringLimitRad = 0.6108652381980153;

inline bool limitNormalSteering(double requested, double& limited) {
    if (!std::isfinite(requested)) return false;
    limited = std::max(-kNormalSteeringLimitRad, std::min(requested, kNormalSteeringLimitRad));
    return true;
}
}

#endif
