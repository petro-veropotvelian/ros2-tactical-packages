#include <rclcpp/rclcpp.hpp>

#include "antidrone_turret/msg/gimbal_command.hpp"

namespace
{
   constexpr auto kGimbalTopic = "/gimbal/cmd";
   const char* to_char_message_direction(const antidrone_turret::msg::GimbalCommand &cmd)
   {
      if (cmd.direction == antidrone_turret::msg::GimbalCommand::DOWN)
      {
         return "DOWN";
      }
      else if (cmd.direction == antidrone_turret::msg::GimbalCommand::UP)
      {
         return "UP";
      }
      else
      {
         return "CENTER";
      }
   }
} // anonymous namespace


class GimbalDriverNode  final : public rclcpp::Node
{
public:
   GimbalDriverNode()
   : Node("gimbal_driver_node")
   {
      command_subscription_ = 
               create_subscription<antidrone_turret::msg::GimbalCommand>(
               kGimbalTopic,
               10,
               [this](const antidrone_turret::msg::GimbalCommand &cmd) {
               on_gimbal_command(cmd);
            });
   }

private:
   void on_gimbal_command(const antidrone_turret::msg::GimbalCommand &cmd)
   {
      RCLCPP_INFO(
               get_logger(),
               "gimbal command: direction = %s target_y = %.2f error_y = %.2f",
                to_char_message_direction(cmd),
                cmd.target_y,
                cmd.error_y
            );
   }
   // subscriptions
   rclcpp::Subscription<antidrone_turret::msg::GimbalCommand>::SharedPtr command_subscription_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GimbalDriverNode>());
  rclcpp::shutdown();
  return 0;
}