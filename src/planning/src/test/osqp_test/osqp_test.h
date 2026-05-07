#ifndef TEST_H_ 
#define TEST_H_ 

#include "rclcpp/rclcpp.hpp"
#include <Eigen/Dense>
#include <OsqpEigen/OsqpEigen.h>

namespace Planning
{
    class OsqpTest : public rclcpp::Node
    {
        public:
            OsqpTest();
            void test_problem();
    };
}  // namespace /* namespace_name */
#endif  // TEST_H _