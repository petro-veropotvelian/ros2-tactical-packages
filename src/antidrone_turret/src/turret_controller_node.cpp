#include <rclcpp/rclcpp.hpp>

#include "antidrone_turret/turret_decision.hpp"
#include "antidrone_turret/msg/turret_status.hpp"
#include "antidrone_turret/msg/actuator_status.hpp"
#include "antidrone_turret/msg/target.hpp"
#include "antidrone_turret/msg/gimbal_command.hpp"
#include "antidrone_turret/msg/servo_command.hpp"
#include "antidrone_turret/srv/trigger_actuator.hpp"
namespace
{
   constexpr auto kActuatorStatusTopic = "/actuator/status";
   constexpr auto kTargetTopic = "/perception/target";
   constexpr auto kGimbalTopic = "/gimbal/cmd";
   constexpr auto kServoTopic = "/servo/cmd";
   constexpr auto kTurretStatusTopic = "/turret/status";

   std::uint8_t to_message_target_state(const antidrone_turret::TargetState state)
   {
      using TurretStatus = antidrone_turret::msg::TurretStatus;
      switch (state)
      {
         case antidrone_turret::TargetState::kNone:
            return TurretStatus::TARGET_NONE;
         case antidrone_turret::TargetState::kLowConfidence:
            return TurretStatus::TARGET_LOW_CONFIDENCE;
         case antidrone_turret::TargetState::kLocked:
            return TurretStatus::TARGET_LOCKED;
      }
      return TurretStatus::TARGET_NONE;
   }

   std::uint8_t to_message_trigger_state(const antidrone_turret::TriggerDecision trigger_state)
   {
      using TurretStatus = antidrone_turret::msg::TurretStatus;
      switch (trigger_state)
      {
         case antidrone_turret::TriggerDecision::kSkip:
            return TurretStatus::TRIGGER_SKIP;
         case antidrone_turret::TriggerDecision::kRequested:
            return TurretStatus::TRIGGER_REQUESTED;
         case antidrone_turret::TriggerDecision::kReloading:
            return TurretStatus::TRIGGER_RELOADING;
      }
      return TurretStatus::TRIGGER_SKIP;
   }

   std::uint8_t to_message_action(const antidrone_turret::TurretAction action)
   {
      using TurretStatus = antidrone_turret::msg::TurretStatus;
      return action == antidrone_turret::TurretAction::kTrack
         ? TurretStatus::ACTION_TRACK
         : TurretStatus::ACTION_IDLE;
   }

   antidrone_turret::msg::TurretStatus to_status_message(
                        const antidrone_turret::TurretDecisionResult &result,
                        const float confidence,
                        const float distance_m)
   {
      auto message = antidrone_turret::msg::TurretStatus{};
      message.target_state = to_message_target_state(result.target_state);
      message.action = to_message_action(result.action);
      message.trigger_state = to_message_trigger_state(result.trigger_state);
      message.confidence = confidence;
      message.distance_m = distance_m;
      return message;
   }

   std::int8_t to_message_gimbal_direction(const antidrone_turret::GimbalDirection direction)
   {
      using GimbalCommand = antidrone_turret::msg::GimbalCommand;
      switch (direction)
      {
         case antidrone_turret::GimbalDirection::kDown: return GimbalCommand::DOWN;
         case antidrone_turret::GimbalDirection::kCenter: return GimbalCommand::CENTER;
         case antidrone_turret::GimbalDirection::kUp: return GimbalCommand::UP;
      }
      return GimbalCommand::CENTER;
   }

   antidrone_turret::msg::GimbalCommand to_message_gimbal_command(
                                          const antidrone_turret::GimbalCommandDecision &gcd)
   {
      auto message = antidrone_turret::msg::GimbalCommand{};
      message.direction = to_message_gimbal_direction(gcd.direction);
      message.target_y = gcd.target_y;
      message.error_y = gcd.error_y;
      return message;
   }

   std::int8_t to_message_servo_direction(const antidrone_turret::ServoDirection direction)
   {
      using ServoCommand = antidrone_turret::msg::ServoCommand;
      switch (direction)
      {
         case antidrone_turret::ServoDirection::kLeft: return ServoCommand::LEFT;
         case antidrone_turret::ServoDirection::kCenter: return ServoCommand::CENTER;
         case antidrone_turret::ServoDirection::kRight: return ServoCommand::RIGHT;
      }
      return ServoCommand::CENTER;
   }

   antidrone_turret::msg::ServoCommand to_message_servo_command(
                                          const antidrone_turret::ServoCommandDecision &scd)
   {
      auto message = antidrone_turret::msg::ServoCommand{};
      message.direction = to_message_servo_direction(scd.direction);
      message.target_x = scd.target_x;
      message.error_x = scd.error_x;
      return message;
   }
} // anonymous namespace;

class TurretControllerNode  final : public rclcpp::Node
{
public:
   TurretControllerNode()
   : Node("turret_controller_node")
   {
      actuator_status_subscription_ =
            create_subscription<antidrone_turret::msg::ActuatorStatus>(
               kActuatorStatusTopic,
               10,
               [this](const antidrone_turret::msg::ActuatorStatus& status) {
               on_actuator_status(status);
            });
      target_subscription_ =
            create_subscription<antidrone_turret::msg::Target>(
               kTargetTopic,
               10,
               [this](const antidrone_turret::msg::Target& target) {
               on_target(target);
            });
      gimbal_publisher_ = create_publisher<antidrone_turret::msg::GimbalCommand>(kGimbalTopic, 10);
      servo_publisher_ = create_publisher<antidrone_turret::msg::ServoCommand>(kServoTopic, 10);
      status_publisher_ = create_publisher<antidrone_turret::msg::TurretStatus>(kTurretStatusTopic, 10);
      trigger_client_ = create_client<antidrone_turret::srv::TriggerActuator>("/actuator/trigger");
      config_.confidence_threshold = static_cast<float>(
               declare_parameter<double>("confidence_threshold", config_.confidence_threshold));
      config_.max_distance_m = static_cast<float>(
               declare_parameter<double>("max_distance_m", config_.max_distance_m));

   }

private:
   void on_target(const antidrone_turret::msg::Target &target)
   {
      antidrone_turret::TurretDecisionResult result = antidrone_turret::decide(
                                             target.visible, target.x,
                                             target.y, target.distance_m,
                                             target.confidence,
                                             last_actuator_readiness_, config_);

      status_publisher_->publish(to_status_message(result, target.confidence, target.distance_m));
      if (result.has_gimbal_command)
      {
         gimbal_publisher_->publish(to_message_gimbal_command(result.gimbal_command));
      }
      if (result.has_servo_command)
      {
         servo_publisher_->publish(to_message_servo_command(result.servo_command));
      }
      if (antidrone_turret::TriggerDecision::kRequested == result.trigger_state)
      {
         request_trigger(target);
      }
   }

   void on_actuator_status(const antidrone_turret::msg::ActuatorStatus &status)
   {
      last_actuator_readiness_ = (status.state == antidrone_turret::msg::ActuatorStatus::READY)
                           ? antidrone_turret::ActuatorReadiness::kReady
                           : antidrone_turret::ActuatorReadiness::kReloading;
   }
   void request_trigger(const antidrone_turret::msg::Target &target)
   {
      if (!trigger_client_->service_is_ready())
      {
         RCLCPP_WARN(get_logger(), "actuator trigger service not ready, skipping");
         return;
      }
      auto request = std::make_shared<antidrone_turret::srv::TriggerActuator::Request>();
      request->confidence = target.confidence;
      request->distance_m = target.distance_m;
      trigger_client_->async_send_request(
         request,
         [this](rclcpp::Client<antidrone_turret::srv::TriggerActuator>::SharedFuture future)
         {
            const auto response = future.get();
            RCLCPP_INFO(
               get_logger(),
               "response accepted: = %s trigger_count = %u",
               response->accepted ? "true" : "false",
               response->trigger_count
            );
         });
   }

   // subscriptions
   rclcpp::Subscription<antidrone_turret::msg::Target>::SharedPtr target_subscription_;
   rclcpp::Subscription<antidrone_turret::msg::ActuatorStatus>::SharedPtr actuator_status_subscription_;

   // publishers
   rclcpp::Publisher<antidrone_turret::msg::GimbalCommand>::SharedPtr gimbal_publisher_;
   rclcpp::Publisher<antidrone_turret::msg::ServoCommand>::SharedPtr servo_publisher_;
   rclcpp::Publisher<antidrone_turret::msg::TurretStatus>::SharedPtr status_publisher_;
   // client
   rclcpp::Client<antidrone_turret::srv::TriggerActuator>::SharedPtr trigger_client_;
   // last known actuator state
   antidrone_turret::ActuatorReadiness last_actuator_readiness_ {
                                                      antidrone_turret::ActuatorReadiness::kReady };
   antidrone_turret::TurretDecisionConfig config_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurretControllerNode>());
  rclcpp::shutdown();
  return 0;
}