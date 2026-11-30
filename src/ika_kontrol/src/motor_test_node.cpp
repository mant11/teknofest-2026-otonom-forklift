#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

class MotorTestNode : public rclcpp::Node
{
public:
  MotorTestNode() : Node("motor_test_node")
  {
    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Hiz Komutu -> Ileri: %.2f m/s | Donus: %.2f rad/s",
                    msg->linear.x, msg->angular.z);
      });
  }

private:
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorTestNode>());
  rclcpp::shutdown();
  return 0;
}
