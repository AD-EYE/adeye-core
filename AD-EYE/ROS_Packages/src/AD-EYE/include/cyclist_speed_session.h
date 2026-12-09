#ifndef ADEYE_CYCLIST_SPEED_SESSION_H
#define ADEYE_CYCLIST_SPEED_SESSION_H
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

// Speed ceilings only. No CAN calls, command timeouts or emergency handling.
struct CyclistSpeedRecord {
    bool active = false, blocked = true;
    std::string session, owner, stage = "FOLLOWING";
    double limit = 0.0, deceleration = 0.5, jerk = 0.5, stopped_speed = 0.1;
    unsigned long sequence = 0;
};

class CyclistSpeedSession {
public:
    CyclistSpeedRecord record;
    bool interrupted = false, vehicle_known = false, engaged = false;
    std::string vehicle_state, vehicle_boot, reason = "Saved state missing; clear explicitly while disengaged";

    static bool id(const std::string& value) {
        return value.size() == 32 && value.find_first_not_of("0123456789abcdef") == std::string::npos;
    }
    static bool stage(const std::string& value) {
        return value == "FOLLOWING" || value == "SLOWING" || value == "ZERO_SPEED_REQUESTED";
    }
    static void validate(const CyclistSpeedRecord& value) {
        if (!std::isfinite(value.limit) || value.limit < 0 || !std::isfinite(value.deceleration) || value.deceleration <= 0 ||
            !std::isfinite(value.jerk) || value.jerk <= 0 || !std::isfinite(value.stopped_speed) || value.stopped_speed < 0 ||
            !stage(value.stage) || (value.active && (!id(value.session) || !id(value.owner))) ||
            (value.stage == "ZERO_SPEED_REQUESTED" && value.limit != 0))
            throw std::invalid_argument("Invalid retained cyclist speed state");
    }
    void restore(const CyclistSpeedRecord& saved) {
        validate(saved);
        record = saved;
        interrupted = saved.active;
        reason = saved.blocked ? "Saved state needs explicit clearance while disengaged" :
            saved.active ? "Controller restarted; last ceiling retained, script not resumed" : "No active cyclist test";
    }
    void observe(const std::string& state, const std::string& boot, bool can_engaged) {
        if (boot.empty() || boot.size() > 128 || (state != "INITIALIZING" && state != "ENABLED" && state != "ENGAGED" && state != "FAULT"))
            throw std::invalid_argument("Invalid ros2can software state");
        if (state == "ENGAGED" && !can_engaged) {
            vehicle_known = false;
            return;
        }
        if (record.active && !vehicle_boot.empty() && vehicle_boot != boot) interrupt("ros2can restarted; explicit new trial required");
        vehicle_known = true; vehicle_state = state; vehicle_boot = boot; engaged = state == "ENGAGED";
        if (record.active && !engaged) {
            record.active = false;
            interrupted = false;
            reason = "ros2can left ENGAGED; cyclist test ended";
        }
    }
    void start(const CyclistSpeedRecord& proposed) {
        if (record.blocked || record.active || !vehicle_known || !engaged)
            throw std::invalid_argument("Clear the saved state first and confirm ros2can ENGAGED before activation");
        validate(proposed);
        if (!proposed.active || proposed.blocked || proposed.stage != "FOLLOWING" || proposed.sequence != 0)
            throw std::invalid_argument("New cyclist tests must start in FOLLOWING with sequence zero");
        record = proposed; interrupted = false; reason = "Cyclist ceiling active";
    }
    void update(double limit, const std::string& next_stage, unsigned long sequence, const std::string& owner) {
        if (!record.active || interrupted || record.blocked || owner != record.owner || !vehicle_known || !engaged)
            throw std::invalid_argument("No matching running cyclist test");
        if (!std::isfinite(limit) || limit < 0 || !stage(next_stage) || sequence <= record.sequence ||
            (next_stage == "ZERO_SPEED_REQUESTED" && limit != 0) ||
            (record.stage != "FOLLOWING" && (next_stage == "FOLLOWING" || limit > record.limit)) ||
            (record.stage == "ZERO_SPEED_REQUESTED" && next_stage != "ZERO_SPEED_REQUESTED"))
            throw std::invalid_argument("Invalid, old or increasing cyclist speed update");
        record.limit = limit; record.stage = next_stage; record.sequence = sequence;
    }
    void interrupt(const std::string& why) {
        if (record.active) { interrupted = true; reason = why; }
    }
    void clear() {
        if (!vehicle_known || engaged) throw std::invalid_argument("Clear requires confirmed ros2can disengagement");
        record = CyclistSpeedRecord(); record.blocked = false;
        interrupted = false; reason = "Explicitly cleared while disengaged; no test resumed";
    }
    bool slowing() const { return record.active && record.stage != "FOLLOWING"; }
    double target(double nominal) const {
        if (!record.active) return nominal;
        if (!std::isfinite(nominal) || nominal < 0) throw std::invalid_argument("Cyclist scenario supports forward speed only");
        return std::min(nominal, record.limit);
    }
    std::string state() const {
        return record.blocked ? "BLOCKED" : record.active ? (interrupted ? "INTERRUPTED" : "ACTIVE") : "INACTIVE";
    }
};
#endif
