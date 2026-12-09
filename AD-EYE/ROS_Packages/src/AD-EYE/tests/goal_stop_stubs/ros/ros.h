#ifndef ADEYE_TEST_ROS_H
#define ADEYE_TEST_ROS_H
#include <functional>
#include <string>
#include <vector>
#include <std_msgs/String.h>
namespace ros {
struct WallTime {
    static WallTime now() { return WallTime(); }
    double toSec() const { return 100.0; }
};
namespace test {
static std::vector<std::string> messages, publications, subscriptions;
static std::vector<std::string> status_messages;
static std::function<void(const std_msgs::String::ConstPtr&)> receive;
}
namespace this_node { inline std::string getName() { return "/test_consumer"; } }
struct Subscriber {};
struct Publisher {
    std::string topic;
    explicit Publisher(const std::string& name = "") : topic(name) {}
    void publish(const std_msgs::String& message) {
        if (topic == "/adeye/goal_stop_consumer_status") test::status_messages.push_back(message.data);
        else test::messages.push_back(message.data);
    }
};
struct NodeHandle {
    template <class Message> Publisher advertise(const std::string& topic, unsigned, bool) {
        test::publications.push_back(topic); return Publisher(topic);
    }
    template <class Owner> Subscriber subscribe(const std::string& topic, unsigned,
        void (Owner::*callback)(const std_msgs::String::ConstPtr&), Owner* owner) {
        test::subscriptions.push_back(topic);
        test::receive = [callback, owner](const std_msgs::String::ConstPtr& message) { (owner->*callback)(message); };
        return Subscriber();
    }
};
}
#endif
