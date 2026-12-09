#include <cassert>
#include <iostream>
#include "goal_stop_release_ack.h"

static void request(const std::string& id) {
    std::shared_ptr<std_msgs::String> message(new std_msgs::String());
    message->data = id;
    ros::test::receive(message);
}
static void expectReleased(const std::string& id) {
    const auto& text = ros::test::messages.back();
    assert(text.find("\"phase\":\"released\"") != std::string::npos);
    assert(text.find(id) != std::string::npos);
}
int main() {
    ros::NodeHandle nh;
    GoalStopReleaseAck receipts(nh, "controller");
    assert(ros::test::messages.size() == 1);
    assert(ros::test::messages.back().find("available") != std::string::npos);
    const std::string first(32, 'a'), second(32, 'b');
    request("bad");
    request(first);
    receipts.observe(0.0);
    assert(ros::test::messages.size() == 1);
    receipts.observe(-1.0);
    expectReleased(first);
    const auto count = ros::test::messages.size();
    receipts.observe(-1.0);
    assert(ros::test::messages.size() == count + 1);
    receipts.observe(0.0);
    request(second);
    assert(ros::test::messages.size() == count + 1);
    receipts.reset();
    receipts.observe(-1.0); // Limit arrived first: wait for its ID.
    assert(ros::test::messages.size() == count + 1);
    request(second);
    expectReleased(second);
    receipts.reset();
    request(first); // A reset must forget the earlier release.
    assert(ros::test::messages.size() == count + 2);
    assert(ros::test::publications == std::vector<std::string>({"/adeye/goal_stop_release_ack", "/adeye/goal_stop_consumer_status"}));
    assert(ros::test::subscriptions == std::vector<std::string>({"/adeye/goal_stop_release_request"}));
    receipts.observe(0.5);
    receipts.observe(2.0);
    assert(ros::test::status_messages.back().find("\"speed_limit_mps\":0.5") != std::string::npos);
    receipts.report("controller_output", -0.5);
    assert(ros::test::status_messages.back().find("\"acceleration_mps2\":-0.5") != std::string::npos);
    receipts.observe(0.1);
    assert(ros::test::status_messages.back().find("controller_output") != std::string::npos);
    receipts.report("blocked_scenario_retained");
    assert(ros::test::status_messages.back().find("\"acceleration_mps2\":null") != std::string::npos);
    assert(ros::test::status_messages.back().find("\"limit_active\":true") != std::string::npos);
    receipts.reset();
    assert(ros::test::status_messages.back().find("\"limit_active\":false") != std::string::npos);
    for (const auto& status : ros::test::status_messages) std::cout << status << "\n";
    std::cout << "release receipt checks passed\n";
}
