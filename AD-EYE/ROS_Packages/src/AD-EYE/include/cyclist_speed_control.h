#ifndef ADEYE_CYCLIST_SPEED_CONTROL_H
#define ADEYE_CYCLIST_SPEED_CONTROL_H
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <iomanip>
#include <random>
#include <sstream>
#include <ros/ros.h>
#include <ros/message_event.h>
#include <std_msgs/String.h>
#include "cyclist_speed_session.h"

class CyclistSpeedControl {
    typedef boost::property_tree::ptree Tree;
public:
    CyclistSpeedSession session;
    std::string boot = makeId(), token = makeId(), last_request, last_error;
    bool last_success = false;
    double nominal = 0, effective = 0, speed = 0, acceleration = 0;
    bool goal_stop = false, recovery = false;
    bool have_target = false, have_speed = false, have_output = false, reset_target = false;
    unsigned long changes = 0;

    explicit CyclistSpeedControl(ros::NodeHandle& nh) : nh_(nh) {
        std::string saved;
        if (nh_.getParam(saved_param_, saved)) {
            try { session.restore(readRecord(parse(saved))); }
            catch (const std::exception& error) { session.reason = std::string("Saved cyclist state invalid: ") + error.what(); }
        }
        pub_ = nh_.advertise<std_msgs::String>("/adeye/cyclist_control/controller_status", 1, true);
        commands_ = nh_.subscribe("/adeye/cyclist_control/controller_request", 10, &CyclistSpeedControl::command, this);
        vehicle_ = nh_.subscribe("/adeye/vehicle_fault_status", 10, &CyclistSpeedControl::vehicle, this);
        status(true);
    }
    void status(bool force = false) {
        double now = ros::WallTime::now().toSec();
        if (!force && now - last_status_ < 0.5) return;
        last_status_ = now;
        std::ostringstream out;
        out << std::setprecision(17) << "{\"schema_version\":1,\"source\":\"vehicle_controller\",\"boot_id\":" << quote(boot)
            << ",\"request_token\":" << quote(token) << ",\"state\":" << quote(session.state())
            << ",\"reason\":" << quote(session.reason) << ",\"record\":" << recordJson(session.record)
            << ",\"vehicle_known\":" << boolean(session.vehicle_known) << ",\"engaged\":" << boolean(session.engaged)
            << ",\"vehicle_boot\":" << quote(session.vehicle_boot) << ",\"vehicle_state\":" << quote(session.vehicle_state)
            << ",\"normal_speed_mps\":" << (have_target ? numeric(nominal) : "null") << ",\"effective_speed_mps\":" << (have_target ? numeric(effective) : "null")
            << ",\"measured_speed_mps\":" << (have_speed ? numeric(speed) : "null") << ",\"acceleration_requested_mps2\":" << (have_output ? numeric(acceleration) : "null")
            << ",\"goal_stop_active\":" << boolean(goal_stop) << ",\"recovery_held\":" << boolean(recovery)
            << ",\"last_request_id\":" << quote(last_request) << ",\"last_success\":" << boolean(last_success)
            << ",\"last_error\":" << quote(last_error) << ",\"wall_time_s\":" << now << "}";
        std_msgs::String message; message.data = out.str(); pub_.publish(message);
    }
    void interrupt(const std::string& why) {
        if (!session.record.active || session.interrupted) return;
        session.interrupt(why); token = makeId(); ++changes; status(true);
    }
    static std::string makeId() {
        std::random_device random;
        std::ostringstream out;
        for (int i = 0; i < 4; ++i) out << std::hex << std::setw(8) << std::setfill('0') << random();
        return out.str();
    }
private:
    ros::NodeHandle nh_;
    ros::Publisher pub_;
    ros::Subscriber commands_, vehicle_;
    double last_status_ = 0, vehicle_stamp_ = -1;
    const std::string saved_param_ = "/adeye/cyclist_control/retained";
    static const char* boolean(bool value) { return value ? "true" : "false"; }
    static std::string numeric(double value) {
        if (!std::isfinite(value)) return "null";
        std::ostringstream out; out << std::setprecision(17) << value; return out.str();
    }
    static std::string quote(const std::string& value) {
        std::string result = "\"";
        for (unsigned char ch : value) {
            if (ch == '\\' || ch == '"') { result += '\\'; result += ch; }
            else if (ch == '\n') result += "\\n";
            else if (ch == '\r') result += "\\r";
            else if (ch == '\t') result += "\\t";
            else if (ch >= 32) result += ch;
        }
        return result + "\"";
    }
    static Tree parse(const std::string& text) {
        Tree data; std::istringstream input(text); boost::property_tree::read_json(input, data); return data;
    }
    static std::string recordJson(const CyclistSpeedRecord& value) {
        std::ostringstream out;
        out << std::setprecision(17) << "{\"schema_version\":1,\"active\":" << boolean(value.active)
            << ",\"blocked\":" << boolean(value.blocked) << ",\"session\":" << quote(value.session)
            << ",\"owner\":" << quote(value.owner) << ",\"stage\":" << quote(value.stage)
            << ",\"limit\":" << value.limit << ",\"deceleration\":" << value.deceleration
            << ",\"jerk\":" << value.jerk << ",\"stopped_speed\":" << value.stopped_speed
            << ",\"sequence\":" << value.sequence << "}";
        return out.str();
    }
    static CyclistSpeedRecord readRecord(const Tree& data) {
        if (data.get<std::string>("schema_version") != "1") throw std::invalid_argument("Unknown cyclist state version");
        CyclistSpeedRecord value;
        const auto active = data.get<std::string>("active"), blocked = data.get<std::string>("blocked");
        if ((active != "true" && active != "false") || (blocked != "true" && blocked != "false"))
            throw std::invalid_argument("Invalid saved cyclist flags");
        value.active = active == "true"; value.blocked = blocked == "true";
        value.session = data.get<std::string>("session"); value.owner = data.get<std::string>("owner");
        value.stage = data.get<std::string>("stage"); value.limit = data.get<double>("limit");
        value.deceleration = data.get<double>("deceleration"); value.jerk = data.get<double>("jerk");
        value.stopped_speed = data.get<double>("stopped_speed"); value.sequence = readSequence(data);
        CyclistSpeedSession::validate(value); return value;
    }
    static unsigned long readSequence(const Tree& data) {
        const auto text = data.get<std::string>("sequence");
        if (text.empty() || text.size() > 15 || text.find_first_not_of("0123456789") != std::string::npos)
            throw std::invalid_argument("Invalid cyclist sequence number");
        return data.get<unsigned long>("sequence");
    }
    void save(const CyclistSpeedRecord& value) {
        const std::string wire = recordJson(value);
        nh_.setParam(saved_param_, wire);
        std::string received;
        if (!nh_.getParam(saved_param_, received) || received != wire)
            throw std::runtime_error("Cyclist state could not be saved and read back");
    }
    void vehicle(const std_msgs::String::ConstPtr& message) {
        try {
            Tree data = parse(message->data);
            if (data.get<std::string>("source") != "ros2can") return;
            const std::string vehicle_boot = data.get<std::string>("boot_id");
            double stamp = data.get<double>("wall_time_s");
            if (!std::isfinite(stamp) || (session.vehicle_boot == vehicle_boot && stamp < vehicle_stamp_)) return;
            CyclistSpeedSession next = session;
            next.observe(data.get<std::string>("state"), vehicle_boot, data.get<std::string>("ad_mode_state", "") == "1");
            bool ended = session.record.active && !next.record.active;
            if (ended) { save(next.record); reset_target = true; }
            bool changed = next.state() != session.state() || next.vehicle_state != session.vehicle_state || next.vehicle_boot != session.vehicle_boot;
            session = next; vehicle_stamp_ = stamp;
            if (changed) { token = makeId(); ++changes; status(true); }
        } catch (const std::exception& error) {
            session.vehicle_known = false; last_error = error.what();
        }
    }
    void command(const ros::MessageEvent<std_msgs::String const>& event) {
        const auto message = event.getMessage();
        last_request.clear(); last_success = false;
        try {
            Tree data = parse(message->data);
            last_request = data.get<std::string>("request_id");
            auto header = event.getConnectionHeaderPtr();
            if (header && header->count("latching") && header->at("latching") == "1")
                throw std::invalid_argument("Latched cyclist commands are not accepted");
            if (data.get<std::string>("schema_version") != "1" || !CyclistSpeedSession::id(last_request) ||
                data.get<std::string>("controller_boot") != boot || data.get<std::string>("controller_token") != token)
                throw std::invalid_argument("Cyclist controller identity changed");
            if (recovery) throw std::invalid_argument("Manual recovery currently owns the controller");
            CyclistSpeedSession next = session;
            const std::string action = data.get<std::string>("action");
            if (action == "clear") next.clear();
            else if (action == "start") next.start(readRecord(data.get_child("record")));
            else {
                if (data.get<std::string>("session") != next.record.session) throw std::invalid_argument("Wrong cyclist session");
                if (action == "limit") next.update(data.get<double>("limit"), data.get<std::string>("stage"),
                    readSequence(data), data.get<std::string>("owner"));
                else if (action == "interrupt") next.interrupt(data.get<std::string>("reason", "Scenario interrupted"));
                else throw std::invalid_argument("Unknown cyclist controller command");
            }
            // Confirm storage before allowing a changed ceiling to reach the next output.
            save(next.record);
            session = next; ++changes;
            if (action == "clear") reset_target = true;
            if (action != "limit") token = makeId();
            last_success = true; last_error.clear();
        } catch (const std::exception& error) { last_error = error.what(); }
        status(!last_success || parseActionForStatus(message->data) != "limit");
    }
    static std::string parseActionForStatus(const std::string& value) {
        try { return parse(value).get<std::string>("action", ""); } catch (...) { return ""; }
    }
};
#endif
