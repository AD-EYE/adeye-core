#include <algorithm>
#include <cmath>
#include <exception>
#include <sstream>
#include <string>

#include <ros/ros.h>
#include "recovery_gate.h"
#include "normal_steering_limits.h"
std::unique_ptr<RecoveryGate> recovery_gate;
#include <geometry_msgs/TwistStamped.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include "PID.h"
#include "goal_stop_acceleration.h"
#include "goal_stop_release_ack.h"
#include "cyclist_speed_control.h"
// #include <PID.h>
#include <functional>

std::string topic_acceleration_request;
std::string topic_steering_request;
ros::Publisher acceleration_fault_status_pub;
bool enable_internal_acceleration_faults = true;

// ===== AD-EYE fault-injection change: physical acceleration faults =====
double acceleration_offset = 0.0;
double acceleration_saturation = 0.0;
double acceleration_oscillation = 0.0;
bool acceleration_freeze_enabled = false;
bool has_frozen_acceleration = false;
double frozen_acceleration = 0.0;
double max_acceleration_offset = 0.2;
double max_acceleration_saturation = 0.5;
double max_acceleration_oscillation = 0.1;
double fault_timeout_s = 5.0;
double max_fault_timeout_s = 300.0;
ros::WallTime fault_deadline;
bool fault_deadline_active = false;
std::string active_acceleration_fault;
double last_unfaulted_acceleration = 0.0;
bool has_last_unfaulted_acceleration = false;

void publishAccelerationFaultStatus(
    const std::string& event,
    const std::string& fault,
    bool active,
    double value,
    const std::string& detail
) {
    double remaining_s = 0.0;
    if (active && fault_deadline_active) {
        remaining_s = std::max(0.0, (fault_deadline - ros::WallTime::now()).toSec());
    }

    std_msgs::String status;
    std::ostringstream json;
    json << "{\"source\":\"acceleration\",\"event\":\"" << event
         << "\",\"fault\":\"" << fault << "\",\"active\":"
         << (active ? "true" : "false") << ",\"value\":" << value
         << ",\"timeout_s\":" << fault_timeout_s
         << ",\"remaining_s\":" << remaining_s
         << ",\"detail\":\"" << detail << "\"}";
    status.data = json.str();
    acceleration_fault_status_pub.publish(status);
}

bool canActivateAccelerationFault(const std::string& fault)
{
    return active_acceleration_fault.empty() || active_acceleration_fault == fault;
}

void activateAccelerationFault(const std::string& fault, double value)
{
    active_acceleration_fault = fault;
    fault_deadline = ros::WallTime::now() + ros::WallDuration(fault_timeout_s);
    fault_deadline_active = true;
    publishAccelerationFaultStatus("accepted", fault, true, value, "fault accepted");
}

void deactivateAccelerationFault(const std::string& fault)
{
    if (active_acceleration_fault == fault) {
        active_acceleration_fault.clear();
        fault_deadline_active = false;
    }
    publishAccelerationFaultStatus("reset", fault, false, 0.0, "fault reset");
}

bool parseAccelerationFaultValue(
    const std::string& command,
    const std::string& prefix,
    double* value
) {
    if (command.compare(0, prefix.length(), prefix) != 0) {
        return false;
    }

    try {
        const double parsed = std::stod(command.substr(prefix.length()));
        if (!std::isfinite(parsed)) {
            ROS_WARN("Ignoring non-finite acceleration fault command: %s", command.c_str());
            return false;
        }
        *value = parsed;
        return true;
    } catch (const std::exception&) {
        ROS_WARN("Ignoring invalid acceleration fault command: %s", command.c_str());
        return false;
    }
}

void physicalFaultConfigCallback(const std_msgs::String::ConstPtr& message) {
    if (!enable_internal_acceleration_faults) {
        return;
    }
    double value = 0.0;
    const std::string command = "PHYSICAL_FAULT_TIMEOUT_command";
    if (!parseAccelerationFaultValue(message->data, command + "=", &value)) {
        return;
    }

    if (!std::isfinite(value)) {
        publishAccelerationFaultStatus(
            "rejected", command, false, 0.0, "timeout must be a finite number"
        );
    } else if (fault_deadline_active) {
        publishAccelerationFaultStatus(
            "rejected", command, false, value, "cannot change timeout while an acceleration fault is active"
        );
    } else if (value <= 0.0 || value > max_fault_timeout_s) {
        publishAccelerationFaultStatus(
            "rejected", command, false, value, "timeout outside configured limits"
        );
    } else {
        fault_timeout_s = value;
        publishAccelerationFaultStatus(
            "configured", command, false, value, "physical fault timeout updated"
        );
    }
}

void vehicleCommandCallback(const std_msgs::String::ConstPtr& message) {
    if (recovery_gate && recovery_gate->blocked()) return;
    if (!enable_internal_acceleration_faults) {
        return;
    }
    double value = 0.0;

    if (parseAccelerationFaultValue(message->data, "ACCELOFFSET_command=", &value)) {
        const std::string fault = "ACCELOFFSET_command";
        if (value == 0.0) {
            acceleration_offset = 0.0;
            deactivateAccelerationFault(fault);
        } else if (!std::isfinite(value)) {
            publishAccelerationFaultStatus("rejected", fault, false, 0.0, "value must be finite");
        } else if (std::abs(value) > max_acceleration_offset) {
            ROS_WARN("Rejected acceleration offset outside physical limit: %f", value);
            publishAccelerationFaultStatus("rejected", fault, false, value, "outside physical limit");
        } else if (!canActivateAccelerationFault(fault)) {
            publishAccelerationFaultStatus("rejected", fault, false, value, "another acceleration fault is active");
        } else {
            acceleration_offset = value;
            activateAccelerationFault(fault, value);
        }
    } else if (message->data == "ACCELFREEZE_command=1") {
        const std::string fault = "ACCELFREEZE_command";
        if (!canActivateAccelerationFault(fault)) {
            publishAccelerationFaultStatus("rejected", fault, false, 1.0, "another acceleration fault is active");
        } else {
            acceleration_freeze_enabled = true;
            has_frozen_acceleration = false;
            activateAccelerationFault(fault, 1.0);
        }
    } else if (message->data == "ACCELFREEZE_command=0") {
        acceleration_freeze_enabled = false;
        has_frozen_acceleration = false;
        deactivateAccelerationFault("ACCELFREEZE_command");
    } else if (parseAccelerationFaultValue(message->data, "ACCELSAT_command=", &value)) {
        const std::string fault = "ACCELSAT_command";
        if (value == 0.0) {
            acceleration_saturation = 0.0;
            deactivateAccelerationFault(fault);
        } else if (!std::isfinite(value)) {
            publishAccelerationFaultStatus("rejected", fault, false, 0.0, "value must be finite");
        } else if (value < 0.0 || value > max_acceleration_saturation) {
            ROS_WARN("Rejected acceleration saturation outside physical limit: %f", value);
            publishAccelerationFaultStatus("rejected", fault, false, value, "outside physical limit");
        } else if (!canActivateAccelerationFault(fault)) {
            publishAccelerationFaultStatus("rejected", fault, false, value, "another acceleration fault is active");
        } else {
            acceleration_saturation = std::abs(value);
            activateAccelerationFault(fault, acceleration_saturation);
        }
    } else if (parseAccelerationFaultValue(message->data, "ACCELOSC_command=", &value)) {
        const std::string fault = "ACCELOSC_command";
        if (value == 0.0) {
            acceleration_oscillation = 0.0;
            deactivateAccelerationFault(fault);
        } else if (!std::isfinite(value)) {
            publishAccelerationFaultStatus("rejected", fault, false, 0.0, "value must be finite");
        } else if (value < 0.0 || value > max_acceleration_oscillation) {
            ROS_WARN("Rejected acceleration oscillation outside physical limit: %f", value);
            publishAccelerationFaultStatus("rejected", fault, false, value, "outside physical limit");
        } else if (!canActivateAccelerationFault(fault)) {
            publishAccelerationFaultStatus("rejected", fault, false, value, "another acceleration fault is active");
        } else {
            acceleration_oscillation = value;
            activateAccelerationFault(fault, value);
        }
    } else if (message->data == "ACCELRUNAWAY_command=1") {
        ROS_WARN("ACCELRUNAWAY is not applied on the physical actuator path");
        publishAccelerationFaultStatus(
            "rejected", "ACCELRUNAWAY_command", false, 1.0, "simulation only"
        );
    }
}

bool clearExpiredAccelerationFaults()
{
    if (!fault_deadline_active || ros::WallTime::now() < fault_deadline) {
        return false;
    }

    const std::string expired_fault = active_acceleration_fault;
    acceleration_offset = 0.0;
    acceleration_saturation = 0.0;
    acceleration_oscillation = 0.0;
    acceleration_freeze_enabled = false;
    has_frozen_acceleration = false;
    fault_deadline_active = false;
    active_acceleration_fault.clear();
    ROS_ERROR("Physical acceleration fault timeout expired; reset to normal command.");
    publishAccelerationFaultStatus(
        "timeout", expired_fault, false, 0.0, "hard timeout expired"
    );
    return true;
}
// ===== End AD-EYE fault-injection change =====

class VehicleController {
public:
    VehicleController(ros::NodeHandle *nh, double P = 0.1, double I = 0.0, double D = 0.0)
        : P_(P), I_(I), D_(D), accelPIDController(P_, I_, D_, std::bind(&VehicleController::pidSource, this), std::bind(&VehicleController::pidOutput, this, std::placeholders::_1)) {

        linear_speed_target_ = 0.0,
        angular_speed_target_ = 0.0;
        linear_speed_current_ = 0.0;
        angular_speed_current_ = 0.0;

        accelPIDController.registerTimeFunction(&VehicleController::pidTimeFunction);
        pub_acceleration = nh->advertise<std_msgs::Float64>(topic_acceleration_request, 1);
        pub_steering_angle = nh->advertise<std_msgs::Float64>(topic_steering_request, 1);
    }

    void velocityRequestedCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
        if (recovery_gate && recovery_gate->blocked()) return;
        if (cyclist_) {
            if (cyclist_->session.record.active && !std::isfinite(msg->twist.linear.x)) {
                cyclist_->last_error = "Invalid speed target rejected; last accepted target retained";
                return;
            }
            cyclist_->have_target = std::isfinite(msg->twist.linear.x);
        }
        ROS_DEBUG("Desired TwistS: Long. Vel. = %f, Rot. Spd. = %f", msg->twist.linear.x, msg->twist.angular.z);
        linear_speed_target_ = msg->twist.linear.x;
        angular_speed_target_ = msg->twist.angular.z;

        if (goal_release_target_log_ == 1 ||
            (goal_release_target_log_ == 2 && linear_speed_target_ > 0.0)) {
            ROS_INFO("Goal-stop release: planner target=%.3f m/s; current speed=%.3f m/s",
                     linear_speed_target_, linear_speed_current_);
            goal_release_target_log_ = linear_speed_target_ > 0.0 ? 0 : 2;
        }

        // updatePID applies the goal-stop speed limit before passing the target to the controller.
    }

    void velocityCurrentCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
        if (cyclist_) {
            if (cyclist_->session.record.active && !std::isfinite(msg->twist.linear.x)) {
                cyclist_->last_error = "Invalid CAN speed rejected; last accepted feedback retained";
                return;
            }
            cyclist_->have_speed = std::isfinite(msg->twist.linear.x);
        }
        ROS_DEBUG("Current velocity: Long. Vel. = %f, Rot. Spd. = %f", msg->twist.linear.x, msg->twist.angular.z);
        linear_speed_current_ = msg->twist.linear.x;
        angular_speed_current_ = msg->twist.angular.z;
    }

    void updatePID() {
        if (recovery_gate && recovery_gate->blocked()) { reportGoalStop("blocked_recovery"); return; }
        if (cyclist_) {
            cyclist_->nominal = linear_speed_target_;
            cyclist_->speed = linear_speed_current_;
            cyclist_->goal_stop = goal_stop_enabled_ && has_goal_speed_limit_;
            // Scenario protection stays first. Goal stop must report, not hide, this block.
            if (cyclist_->session.record.blocked) { reportGoalStop("blocked_scenario_retained"); cyclist_->status(); return; }
            if (cyclist_->session.record.active && (!cyclist_->have_target || !cyclist_->have_speed)) {
                reportGoalStop("blocked_scenario_inputs"); cyclist_->status(); return;
            }
            if (cyclist_->reset_target || (cyclist_was_active_ && !cyclist_->session.record.active)) {
                // A finished test must not reuse its stored cruising target.
                linear_speed_target_ = 0.0;
                accelPIDController.resetForRecovery();
                cyclist_->reset_target = false;
            }
            cyclist_was_active_ = cyclist_->session.record.active;
        }
        // Check the limit on every update so repeated old /TwistS messages cannot undo the stop.
        double target = linear_speed_target_;
        if (cyclist_ && cyclist_->session.record.active) {
            try { target = cyclist_->session.target(target); }
            catch (const std::exception& error) {
                reportGoalStop("blocked_scenario_target"); cyclist_->last_error = error.what(); cyclist_->status(); return;
            }
            if (linear_speed_current_ < 0 || !std::isfinite(linear_speed_current_)) {
                cyclist_->last_error = "Cyclist scenario cannot use reverse or invalid speed feedback";
                reportGoalStop("blocked_scenario_speed");
                cyclist_->status(); return;
            }
        }
        if (cyclist_) cyclist_->effective = target;
        if (goal_stop_enabled_ && has_goal_speed_limit_) {
            target = std::copysign(std::min(std::abs(target), goal_speed_limit_), target);
            if (cyclist_) cyclist_->effective = target;
            changeCyclistMode(3);
            try {
                sendAcceleration(goal_stop_acceleration_.update(std::abs(target), linear_speed_current_, ros::WallTime::now().toSec()));
            } catch (const std::exception& error) {
                reportGoalStop("controller_error");
                ROS_ERROR_THROTTLE(5.0, "Goal-stop acceleration not sent: %s", error.what());
            }
            return;
        }
        reportGoalStop("no_stop_requested");
        if (cyclist_ && cyclist_->session.slowing()) {
            changeCyclistMode(2);
            try { sendAcceleration(cyclist_acceleration_.update(target, linear_speed_current_, ros::WallTime::now().toSec())); }
            catch (const std::exception& error) { cyclist_->last_error = error.what(); cyclist_->status(); }
            return;
        }
        changeCyclistMode(cyclist_ && cyclist_->session.record.active ? 1 : 0);
        accelPIDController.setTarget(target);
        accelPIDController.tick();
    }

    void enableCyclistControl(bool enabled, ros::NodeHandle* nh) {
        if (enabled) cyclist_.reset(new CyclistSpeedControl(*nh));
    }

    void cyclistTelemetry() {
        if (!cyclist_) return;
        cyclist_->recovery = recovery_gate && recovery_gate->blocked();
        if (cyclist_->recovery) cyclist_->interrupt("Manual recovery requested; script will not resume");
        cyclist_->status();
    }

    void enableGoalStop(bool enabled, ros::NodeHandle* nh, double deceleration = 0.5,
                        double gain = 1.0, double jerk = 0.5, double stopped_speed = 0.1) {
        goal_stop_enabled_ = enabled;
        if (enabled) {
            goal_release_ack_.reset(new GoalStopReleaseAck(*nh, "controller"));
            goal_stop_acceleration_ = GoalStopAcceleration(deceleration, gain, jerk, stopped_speed);
            pub_goal_stop_acceleration = nh->advertise<std_msgs::Float64>(
                "/adeye/goal_stop_acceleration", 1);
        }
    }

    void goalSpeedLimitCallback(const std_msgs::Float64::ConstPtr& msg) {
        if (recovery_gate && recovery_gate->blocked()) return;
        if (!goal_stop_enabled_) {
            return;
        }
        // -1 on the speed-limit topic means a new goal removed the old stop limit.
        if (msg->data == -1.0) {
            if (has_goal_speed_limit_) {
                // Do not immediately reuse the previous goal's stored target.
                linear_speed_target_ = 0.0;
                goal_stop_acceleration_.reset();
                accelPIDController.resetForRecovery();
                goal_release_target_log_ = goal_release_output_log_ = 1;
                ROS_INFO("Goal-stop release: controller cleared stop limit; target reset to zero, waiting for planner input");
            }
            has_goal_speed_limit_ = false;
            goal_speed_limit_ = 0.0;
            if (goal_release_ack_) goal_release_ack_->observe(msg->data);
            return;
        }
        if (!std::isfinite(msg->data) || msg->data < 0.0) {
            ROS_WARN("Ignored invalid goal-stop speed limit");
            return;
        }
        // For the same goal, the speed limit may go down but not back up.
        if (!has_goal_speed_limit_) {
            goal_stop_acceleration_.reset();
            accelPIDController.resetForRecovery();
            goal_release_target_log_ = goal_release_output_log_ = 0;
        }
        goal_speed_limit_ = has_goal_speed_limit_
            ? std::min(goal_speed_limit_, msg->data) : msg->data;
        has_goal_speed_limit_ = true;
        if (goal_release_ack_) goal_release_ack_->observe(msg->data);
    }

    void updateSteering() {
        if (recovery_gate && recovery_gate->blocked()) return;
        double steering_angle_command = steering(angular_speed_target_);
        sendSteeringAngle(steering_angle_command);
    }

    void accelerationFaultWatchdogCallback(const ros::WallTimerEvent&) {
        if (recovery_gate && recovery_gate->blocked()) return;
        if (!enable_internal_acceleration_faults) {
            return;
        }
        if (clearExpiredAccelerationFaults() && has_last_unfaulted_acceleration) {
            std_msgs::Float64 msg;
            msg.data = last_unfaulted_acceleration;
            pub_acceleration.publish(msg);
        } else if (fault_deadline_active) {
            double active_value = 1.0;
            if (active_acceleration_fault == "ACCELOFFSET_command") {
                active_value = acceleration_offset;
            } else if (active_acceleration_fault == "ACCELSAT_command") {
                active_value = acceleration_saturation;
            } else if (active_acceleration_fault == "ACCELOSC_command") {
                active_value = acceleration_oscillation;
            }
            publishAccelerationFaultStatus(
                "active", active_acceleration_fault, true, active_value, "fault active"
            );
        }
    }

private:
    void reportGoalStop(const std::string& phase) {
        if (goal_release_ack_) goal_release_ack_->report(phase);
    }
    void changeCyclistMode(int mode) {
        if (!cyclist_ || cyclist_mode_ == mode) return;
        accelPIDController.resetForRecovery();
        if (mode == 2) {
            const auto& settings = cyclist_->session.record;
            cyclist_acceleration_ = GoalStopAcceleration(settings.deceleration, 1.0, settings.jerk, settings.stopped_speed);
        } else cyclist_acceleration_.reset();
        if (mode == 3) goal_stop_acceleration_.reset();
        cyclist_mode_ = mode;
    }

    void sendAcceleration(double req) {
        if (!has_goal_speed_limit_ && (goal_release_output_log_ == 1 ||
            (goal_release_output_log_ == 2 && req > 0.0))) {
            ROS_INFO("Goal-stop release: controller request=%.3f m/s2; target=%.3f m/s; current speed=%.3f m/s",
                     req, linear_speed_target_, linear_speed_current_);
            goal_release_output_log_ = req > 0.0 ? 0 : 2;
        }
        if (cyclist_) { cyclist_->acceleration = req; cyclist_->have_output = true; }
        if (goal_stop_enabled_ && has_goal_speed_limit_) {
            // The separate goal-stop controller produced this request; it bypasses faults.
            std_msgs::Float64 goal_command;
            goal_command.data = req;
            pub_goal_stop_acceleration.publish(goal_command);
            pub_acceleration.publish(goal_command);
            if (goal_release_ack_) goal_release_ack_->report("controller_output", req);
            return;
        }
        // ===== AD-EYE fault-injection change: apply GUI fault state =====
        clearExpiredAccelerationFaults();
        last_unfaulted_acceleration = req;
        has_last_unfaulted_acceleration = true;
        double faulted_acceleration = req;

        if (acceleration_freeze_enabled) {
            if (!has_frozen_acceleration) {
                frozen_acceleration = faulted_acceleration;
                has_frozen_acceleration = true;
            }
            faulted_acceleration = frozen_acceleration;
        }

        faulted_acceleration += acceleration_offset;

        if (acceleration_saturation > 0.0 && faulted_acceleration > acceleration_saturation) {
            faulted_acceleration = acceleration_saturation;
        }

        if (acceleration_oscillation != 0.0) {
            faulted_acceleration += acceleration_oscillation * std::sin(ros::Time::now().toSec());
        }

        std_msgs::Float64 msg;
        // Legacy, pre-fault behaviour: msg.data = req;
        msg.data = faulted_acceleration;
        // ===== End AD-EYE fault-injection change =====
        pub_acceleration.publish(msg);
    }

    void sendSteeringAngle(double req) {
        std_msgs::Float64 msg;
        if (!adeye::limitNormalSteering(req, msg.data)) {
            ROS_WARN_THROTTLE(5.0, "Normal steering ignored: the angle is not a finite number");
            return;
        }
        if (std::abs(req - msg.data) > 1e-12) {
            ROS_WARN_THROTTLE(5.0, "Normal steering %.9f rad limited to %.9f rad (35-degree range)", req, msg.data);
        }
        pub_steering_angle.publish(msg);
    }

    double steering(double angular_vel) {
        using namespace std;

        static const double WHEELBASE = 2.984;
        static const double MAX_STEERING_ANGLE = adeye::kNormalSteeringLimitRad;
        static const double MAX_STEERING_TAN = tan(MAX_STEERING_ANGLE);

        double steer_ag_req = 0.0;
        if (linear_speed_current_ != 0.0) {
            steer_ag_req = atan(max(min(WHEELBASE * angular_vel / linear_speed_current_, MAX_STEERING_TAN), -MAX_STEERING_TAN));
        }
        return steer_ag_req;
    }

    double pidSource() {
        return linear_speed_current_;
    }

    void pidOutput(double acceleration) {
        if (! std::isnan(acceleration)) {
            sendAcceleration(acceleration);
        }
    }

    static unsigned long pidTimeFunction() {
        return static_cast<unsigned long>(ros::Time::now().toSec() * 1000);
    }

public:
    void clearForRecovery() {
        if (cyclist_) cyclist_->interrupt("Manual recovery requested; retained speed ceiling requires clearance");
        linear_speed_target_ = angular_speed_target_ = 0.0;
        accelPIDController.resetForRecovery();
        has_goal_speed_limit_ = false; goal_speed_limit_ = 0.0;
        goal_release_target_log_ = goal_release_output_log_ = 0;
        goal_stop_acceleration_.reset();
        if (goal_release_ack_) goal_release_ack_->reset();
        const std::string cancelled = active_acceleration_fault;
        active_acceleration_fault.clear();
        acceleration_offset = acceleration_saturation = acceleration_oscillation = frozen_acceleration = last_unfaulted_acceleration = 0.0;
        acceleration_freeze_enabled = has_frozen_acceleration = has_last_unfaulted_acceleration = fault_deadline_active = false;
        if (!cancelled.empty()) publishAccelerationFaultStatus("reset", cancelled, false, 0.0, "cancelled for manual reset");
    }
private:
    double linear_speed_target_;
    double linear_speed_current_;
    double angular_speed_target_;
    double angular_speed_current_;

    bool goal_stop_enabled_ = false;
    // Log the first reading after release, and the first positive value if it comes later.
    int goal_release_target_log_ = 0;
    int goal_release_output_log_ = 0;
    bool has_goal_speed_limit_ = false;
    double goal_speed_limit_ = 0.0;
    GoalStopAcceleration goal_stop_acceleration_;
    std::unique_ptr<GoalStopReleaseAck> goal_release_ack_;
    GoalStopAcceleration cyclist_acceleration_;
    std::unique_ptr<CyclistSpeedControl> cyclist_;
    bool cyclist_was_active_ = false;
    int cyclist_mode_ = -1;

    double P_, I_, D_;

    ros::Publisher pub_acceleration;
    ros::Publisher pub_goal_stop_acceleration;
    ros::Publisher pub_steering_angle;
    PIDController<double> accelPIDController;
};

int main(int argc, char** argv) {

    ros::init(argc, argv, "vehicle_controller");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string topic_velocity_current;

    private_nh.getParam("topic_velocity_current", topic_velocity_current);
    private_nh.getParam("topic_acceleration_request", topic_acceleration_request);
    private_nh.getParam("topic_steering_request", topic_steering_request);
    private_nh.param("enable_internal_acceleration_faults",
                     enable_internal_acceleration_faults, true);
    private_nh.param("max_acceleration_offset", max_acceleration_offset, 0.2);
    private_nh.param("max_acceleration_saturation", max_acceleration_saturation, 0.5);
    private_nh.param("max_acceleration_oscillation", max_acceleration_oscillation, 0.1);
    private_nh.param("fault_timeout_s", fault_timeout_s, 5.0);
    private_nh.param("max_fault_timeout_s", max_fault_timeout_s, 300.0);
    if (max_fault_timeout_s <= 0.0) {
        ROS_WARN("Invalid maximum acceleration fault timeout; using 300 seconds.");
        max_fault_timeout_s = 300.0;
    }
    if (fault_timeout_s <= 0.0) {
        ROS_WARN("Invalid acceleration fault timeout; using 5 seconds.");
        fault_timeout_s = 5.0;
    } else if (fault_timeout_s > max_fault_timeout_s) {
        ROS_WARN("Acceleration fault timeout exceeds maximum; using maximum.");
        fault_timeout_s = max_fault_timeout_s;
    }

    double P;
    double I;
    double D;
    if (argc > 3 )
    {
        P = atof(argv[1]);
        I = atof(argv[2]);
        D = atof(argv[3]);
    }
    else {
        P = 0.1;
        I = 0.0;
        D = 0.0;
    }
    VehicleController ttv(&nh,P,I,D);
    bool enable_goal_stop = false;
    private_nh.param("enable_goal_stop", enable_goal_stop, false);
    double goal_deceleration, goal_gain, goal_jerk, goal_stopped_speed;
    private_nh.param("goal_stop_deceleration_mps2", goal_deceleration, 0.5);
    private_nh.param("goal_stop_speed_gain", goal_gain, 1.0);
    private_nh.param("goal_stop_jerk_mps3", goal_jerk, 0.5);
    private_nh.param("goal_stop_stopped_speed_mps", goal_stopped_speed, 0.1);
    ttv.enableGoalStop(enable_goal_stop, &nh, goal_deceleration, goal_gain, goal_jerk, goal_stopped_speed);
    bool enable_cyclist_control = false;
    private_nh.param("enable_cyclist_control", enable_cyclist_control, false);
    ttv.enableCyclistControl(enable_cyclist_control, &nh);
    ros::Subscriber sub_goal_speed_limit;
    if (enable_goal_stop) {
        sub_goal_speed_limit = nh.subscribe(
            "/adeye/goal_stop_speed_limit", 1,
            &VehicleController::goalSpeedLimitCallback, &ttv);
    }
    acceleration_fault_status_pub = nh.advertise<std_msgs::String>(
        "/adeye/physical_fault_status", 10
    );
    recovery_gate.reset(new RecoveryGate(nh, [&ttv]() { ttv.clearForRecovery(); }, true));
    ros::Subscriber sub_velocity_requested = nh.subscribe("TwistS", 2, &VehicleController::velocityRequestedCallback, &ttv);
    ros::Subscriber sub_velocity_current = nh.subscribe(topic_velocity_current, 2, &VehicleController::velocityCurrentCallback, &ttv);
    // AD-EYE fault-injection change: GUI fault-control subscription.
    ros::Subscriber sub_vehicle_commands = nh.subscribe("/vehicle_commands", 10, vehicleCommandCallback);
    ros::Subscriber sub_physical_fault_config = nh.subscribe(
        "/adeye/physical_fault_config", 10, physicalFaultConfigCallback
    );
    ros::WallTimer acceleration_fault_watchdog = nh.createWallTimer(
        ros::WallDuration(0.1),
        &VehicleController::accelerationFaultWatchdogCallback,
        &ttv
    );
    ros::Rate r(10);
    while (ros::ok()) {
        ros::spinOnce();
        ttv.updatePID();
        ttv.updateSteering();
        ttv.cyclistTelemetry();
        r.sleep();
    }
    return 0;
}
