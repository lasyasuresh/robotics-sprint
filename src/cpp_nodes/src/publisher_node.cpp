#include <chrono>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class RobotPublisher : public rclcpp::Node
{
public:
    RobotPublisher() : Node("cpp_robot_publisher"), count_(0)
    {
        publisher_ = this->create_publisher<std_msgs::msg::String>(
            "robot_status", 10);
        
        timer_ = this->create_wall_timer(
            1000ms,
            std::bind(&RobotPublisher::timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "C++ Publisher started!");
    }

private:
    void timer_callback()
    {
        auto message = std_msgs::msg::String();
        message.data = "Robot alive from C++! Count: " + 
                       std::to_string(count_++);
        
        publisher_->publish(message);
        RCLCPP_INFO(this->get_logger(), 
                    "Publishing: '%s'", message.data.c_str());
    }
    
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
    size_t count_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotPublisher>());
    rclcpp::shutdown();
    return 0;
}
