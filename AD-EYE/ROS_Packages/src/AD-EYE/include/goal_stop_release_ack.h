#ifndef ADEYE_GOAL_STOP_RELEASE_ACK_H
#define ADEYE_GOAL_STOP_RELEASE_ACK_H
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <cmath>
#include <algorithm>
#include <iomanip>
#include <limits>
#include <sstream>

// Publishes goal-stop receipts and consumer status.
class GoalStopReleaseAck {
public:
    explicit GoalStopReleaseAck(ros::NodeHandle& nh, const std::string& role = "proxy") : role_(role) {
        pub_ = nh.advertise<std_msgs::String>("/adeye/goal_stop_release_ack", 1, true);
        status_pub_ = nh.advertise<std_msgs::String>("/adeye/goal_stop_consumer_status", 1, true);
        sub_ = nh.subscribe("/adeye/goal_stop_release_request", 1, &GoalStopReleaseAck::request, this);
        publish("available");
        report("available");
    }
    void observe(double limit) {
        if (!std::isfinite(limit) || (limit < 0.0 && limit != -1.0)) return;
        const bool was_active = active_;
        active_ = limit >= 0.0;
        limit_ = active_ ? (was_active ? std::min(limit_, limit) : limit) : 0.0;
        released_ = limit == -1.0;
        if (released_ && !id_.empty()) publish("released");
        if (released_ || !was_active) report(released_ ? "released" : "limit_received");
        else publishStatus();
    }
    void reset() {
        released_ = false; active_ = false; limit_ = 0.0; id_.clear();
        report("reset");
    }
    void report(const std::string& phase, double acceleration = std::numeric_limits<double>::quiet_NaN()) {
        phase_ = phase;
        acceleration_ = acceleration;
        output_time_ = std::isfinite(acceleration) ? ros::WallTime::now().toSec() : 0.0;
        publishStatus();
    }
    void refresh() { publishStatus(); }
private:
    void publishStatus() {
        std::ostringstream text;
        text << std::setprecision(17) << "{\"component\":\"" << ros::this_node::getName()
             << "\",\"role\":\"" << role_ << "\",\"phase\":\"" << phase_ << "\",\"wall_time_s\":" << ros::WallTime::now().toSec()
             << ",\"limit_active\":" << (active_ ? "true" : "false") << ",\"speed_limit_mps\":";
        if (active_) text << limit_; else text << "null";
        text << ",\"acceleration_mps2\":";
        if (std::isfinite(acceleration_)) text << acceleration_; else text << "null";
        text << ",\"output_wall_time_s\":" << output_time_ << "}";
        std_msgs::String message; message.data = text.str(); status_pub_.publish(message);
    }
    void request(const std_msgs::String::ConstPtr& message) {
        const std::string& id = message->data;
        if (id.size() != 32 || id.find_first_not_of("0123456789abcdef") != std::string::npos) return;
        id_ = id;
        // The release and its ID can arrive in either order on their two topics.
        if (released_) publish("released");
    }
    void publish(const std::string& phase) {
        std_msgs::String message;
        message.data = "{\"component\":\"" + ros::this_node::getName() +
            "\",\"release_id\":\"" + id_ + "\",\"phase\":\"" + phase + "\"}";
        pub_.publish(message);
    }
    bool released_ = false;
    bool active_ = false;
    double limit_ = 0.0;
    double acceleration_ = std::numeric_limits<double>::quiet_NaN();
    double output_time_ = 0.0;
    std::string phase_ = "available";
    std::string role_;
    std::string id_;
    ros::Publisher pub_;
    ros::Publisher status_pub_;
    ros::Subscriber sub_;
};
#endif
