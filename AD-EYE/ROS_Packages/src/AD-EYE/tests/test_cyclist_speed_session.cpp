#include "cyclist_speed_session.h"
#include "goal_stop_acceleration.h"
#include <iostream>
#include <limits>

void check(bool value) { if (!value) throw std::runtime_error("Cyclist C++ test failed"); }
template<class Function> void rejected(Function call) {
    bool failed = false;
    try { call(); } catch (const std::invalid_argument&) { failed = true; }
    check(failed);
}
CyclistSpeedRecord active() {
    CyclistSpeedRecord value;
    value.active = true; value.blocked = false;
    value.session = std::string(32, 'a'); value.owner = std::string(32, 'b'); value.limit = 2.0;
    return value;
}
int main() {
    try {
        CyclistSpeedSession session;
        check(session.record.blocked);
        rejected([&]() { session.clear(); });
        session.observe("ENABLED", "123-1793711544000", false);
        session.clear();
        rejected([&]() { session.start(active()); });
        session.observe("ENGAGED", "123-1793711544000", true);
        session.start(active());
        check(session.target(1.0) == 1.0 && session.target(4.0) == 2.0);
        rejected([&]() { session.clear(); });
        session.update(1.5, "SLOWING", 1, std::string(32, 'b'));
        rejected([&]() { session.update(1.6, "SLOWING", 2, std::string(32, 'b')); });
        rejected([&]() { session.update(1.0, "FOLLOWING", 2, std::string(32, 'b')); });
        rejected([&]() { session.update(1.0, "SLOWING", 1, std::string(32, 'b')); });
        rejected([&]() { session.update(1.0, "SLOWING", 2, std::string(32, 'c')); });
        session.update(0, "ZERO_SPEED_REQUESTED", 2, std::string(32, 'b'));
        check(session.target(10) == 0);
        rejected([&]() { session.update(.1, "SLOWING", 3, std::string(32, 'b')); });
        CyclistSpeedSession restored;
        restored.restore(session.record);
        check(restored.interrupted && restored.target(10) == 0);
        rejected([&]() { restored.update(0, "ZERO_SPEED_REQUESTED", 3, std::string(32, 'b')); });
        restored.observe("ENGAGED", "123-1793711544000", true);
        rejected([&]() { restored.clear(); });
        restored.observe("FAULT", "123-1793711544000", false);
        check(!restored.record.active);
        restored.clear();
        restored.observe("ENGAGED", "124-1793711545000", true);
        check(!restored.record.active);
        restored.start(active());
        restored.interrupt("Component restart");
        check(restored.target(5) == 2 && restored.interrupted);
        rejected([&]() { restored.update(1, "SLOWING", 1, std::string(32, 'b')); });
        auto invalid = active(); invalid.limit = std::numeric_limits<double>::quiet_NaN();
        rejected([&]() { CyclistSpeedSession::validate(invalid); });
        rejected([&]() { restored.target(-1); });
        GoalStopAcceleration slowing(.5, 1, .5, .1);
        double velocity = 2;
        for (int step = 0; step < 300; ++step) {
            double command = slowing.update(0, velocity, step * .1);
            check(command <= 0 && command >= -.5);
            velocity += command * .1;
            check(velocity >= 0);
        }
        check(velocity <= .1);
        std::cout << "Cyclist state, restart, zero latch and slowing checks passed\n";
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
