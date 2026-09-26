#include <rclcpp/rclcpp.hpp>

#include "antidrone_turret/msg/servo_command.hpp"

namespace
{
   constexpr auto kServoTopic = "/servo/cmd";
   const char* to_char_message_direction(const antidrone_turret::msg::ServoCommand &cmd)
   {
      if (cmd.direction == antidrone_turret::msg::ServoCommand::LEFT)
      {
         return "LEFT";
      }
      else if (cmd.direction == antidrone_turret::msg::ServoCommand::RIGHT)
      {
         return "RIGHT";
      }
      else
      {
         return "CENTER";
      }
   }
} // anonymous namespace

class YawServoDriverNode final : public rclcpp::Node
{
public:
   YawServoDriverNode()
   : Node("yaw_servo_driver_node")
   {
      command_subscription_ = 
               create_subscription<antidrone_turret::msg::ServoCommand>(
               kServoTopic,
               10,
               [this](const antidrone_turret::msg::ServoCommand &cmd) {
               on_servo_command(cmd);
            });
   }

private:
   void on_servo_command(const antidrone_turret::msg::ServoCommand &cmd)
   {
      RCLCPP_INFO(
               get_logger(),
               "servo command: direction = %s target_x = %.2f error_x = %.2f",
                to_char_message_direction(cmd),
                cmd.target_x,
                cmd.error_x
            );
   }
   // subscriptions
   rclcpp::Subscription<antidrone_turret::msg::ServoCommand>::SharedPtr command_subscription_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<YawServoDriverNode>());
  rclcpp::shutdown();
  return 0;
}