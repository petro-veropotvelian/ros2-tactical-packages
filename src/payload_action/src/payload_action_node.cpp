#include <memory>
#include "rclcpp/rclcpp.hpp"

#include "underground_world/msg/enemy_down.hpp"
#include "underground_world/srv/payload_trigger.hpp"

#include "payload_action/ros_adapters.hpp"
#include "payload_action/target_verificator.hpp"

namespace 
{
   constexpr auto kTriggerService = "/payload/trigger";
   constexpr auto kEnemyDownTopic = "/payload/enemy_down";
}

class PayloadActionNode final : public rclcpp::Node {
public:
   PayloadActionNode() : Node("payload_action_node")
   {
      trigger_service_ = create_service<underground_world::srv::PayloadTrigger>(
         kTriggerService,
         [this](
            const std::shared_ptr<underground_world::srv::PayloadTrigger::Request> request,
            std::shared_ptr<underground_world::srv::PayloadTrigger::Response> response) {
               on_trigger(request, response);
            });
      enemy_down_pub_ = create_publisher<underground_world::msg::EnemyDown>(
         kEnemyDownTopic, rclcpp::QoS{10});
      RCLCPP_INFO(get_logger(), "payload_action_node started");
   }

private:
   void on_trigger(
                   const std::shared_ptr<underground_world::srv::PayloadTrigger::Request> request,
                   std::shared_ptr<underground_world::srv::PayloadTrigger::Response> response
                  )
   {
      if (!verificator_.try_accept(request->contact_id))
      {
         response->accepted = false;
         response->reason = "already processed";
         return;
      }

      enemy_down_pub_->publish(
         payload_action::to_enemy_down(request->contact_id, request->x, request->y));
      response->accepted = true;
   }
   payload_action::TargetVerificator verificator_;
   rclcpp::Service<underground_world::srv::PayloadTrigger>::SharedPtr trigger_service_;
   rclcpp::Publisher<underground_world::msg::EnemyDown>::SharedPtr enemy_down_pub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PayloadActionNode>());
  rclcpp::shutdown();
  return 0;
}
