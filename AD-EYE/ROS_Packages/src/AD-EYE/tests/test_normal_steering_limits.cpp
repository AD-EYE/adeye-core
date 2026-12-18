#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include "normal_steering_limits.h"

int main() {
    const double limit = adeye::kNormalSteeringLimitRad;
    assert(std::abs(limit * 180.0 / std::acos(-1.0) - 35.0) < 1e-12);
    for (double input : {-10.0, -0.85, -0.8, -limit, -0.2, 0.0, 0.2, limit, 0.8, 0.85, 10.0}) {
        double result = 123.0;
        assert(adeye::limitNormalSteering(input, result));
        assert(result >= -limit && result <= limit);
        assert(result == std::max(-limit, std::min(input, limit)));
        double second = 0.0;
        assert(adeye::limitNormalSteering(result, second));
        assert(result == second);
    }
    double output = 0.2;
    for (double input : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
        assert(!adeye::limitNormalSteering(input, output));
        assert(output == 0.2);
    }
    const double one_step_over = std::nextafter(limit, std::numeric_limits<double>::infinity());
    assert(adeye::limitNormalSteering(one_step_over, output));
    assert(output == limit);
    assert(adeye::limitNormalSteering(-one_step_over, output));
    assert(output == -limit);
    std::cout << "Normal steering checks passed\n";
}
