#ifndef ADEYE_TEST_STRING_H
#define ADEYE_TEST_STRING_H
#include <memory>
#include <string>
namespace std_msgs {
struct String {
    typedef std::shared_ptr<const String> ConstPtr;
    std::string data;
};
}
#endif
