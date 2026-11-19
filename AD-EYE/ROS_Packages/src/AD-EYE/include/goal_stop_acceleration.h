#ifndef ADEYE_GOAL_STOP_ACCELERATION_H
#define ADEYE_GOAL_STOP_ACCELERATION_H
#include <algorithm>
#include <cmath>
#include <stdexcept>

// Only used while a goal-stop speed limit is active. No brake-hold request.
class GoalStopAcceleration {
public:
    GoalStopAcceleration(double deceleration = 0.5, double gain = 1.0,
                         double jerk = 0.5, double stopped_speed = 0.1)
        : deceleration_(deceleration), gain_(gain), jerk_(jerk), stopped_speed_(stopped_speed) {
        if (!std::isfinite(deceleration) || deceleration <= 0 || !std::isfinite(gain) || gain <= 0 ||
            !std::isfinite(jerk) || jerk <= 0 || !std::isfinite(stopped_speed) || stopped_speed < 0)
            throw std::invalid_argument("Invalid goal-stop acceleration settings");
    }
    void reset() { started_ = false; command_ = 0.0; previous_target_ = 0.0; }
    double update(double target, double speed, double now) {
        if (!std::isfinite(target) || target < 0 || !std::isfinite(speed) || !std::isfinite(now))
            throw std::invalid_argument("Invalid goal-stop target, speed or time");
        const double magnitude = std::abs(speed);
        const double elapsed = started_ ? std::max(0.0, std::min(0.2, now - last_time_)) : 0.0;
        const double error = std::max(0.0, magnitude - target);
        // Help follow a falling speed target instead of relying on a small P gain.
        const double feedforward = started_ && target < previous_target_ && error > 0 ? deceleration_ : 0.0;
        const double slowing = std::min(deceleration_, gain_ * error + feedforward);
        double desired = speed >= 0 ? -slowing : slowing;
        // Never request propulsion towards the goal. Near standstill, remove the
        // deceleration request; this is not a verified brake-hold function.
        if (magnitude <= stopped_speed_ || error == 0.0) desired = 0.0;
        if (magnitude <= stopped_speed_ || command_ * speed > 0.0) command_ = 0.0;
        else command_ += std::max(-jerk_ * elapsed, std::min(desired - command_, jerk_ * elapsed));
        command_ = std::max(-deceleration_, std::min(deceleration_, command_));
        started_ = true; previous_target_ = target; last_time_ = now;
        return command_;
    }
private:
    double deceleration_, gain_, jerk_, stopped_speed_;
    bool started_ = false;
    double command_ = 0.0, previous_target_ = 0.0, last_time_ = 0.0;
};
#endif
