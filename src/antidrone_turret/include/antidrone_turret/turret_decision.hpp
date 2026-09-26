#pragma once

#include <cstdint>

// Pure C++ logic of the turret controller. No rclcpp, publisher/subscriber,
// service client, or Node — only types and functions that can be tested
// with plain gtest without running the ROS 2 graph.
//
// The ROS 2 wrapper (turret_controller_node.cpp) is responsible for:
//   - subscribing to /perception/target and /actuator/status
//   - calling decide(...) below
//   - translating the result into GimbalCommand/ServoCommand/TurretStatus
//   - calling the /actuator/trigger service when trigger_state == kRequested

namespace antidrone_turret
{

enum class TargetState : std::uint8_t 
{
  kNone,           // Target.msg TARGET_NONE
  kLowConfidence,  // Target.msg TARGET_LOW_CONFIDENCE
  kLocked,         // Target.msg TARGET_LOCKED
};

enum class TurretAction : std::uint8_t
{
  kIdle,   // TurretStatus ACTION_IDLE
  kTrack,  // TurretStatus ACTION_TRACK
};

enum class TriggerDecision : std::uint8_t
{
  kSkip,       // TurretStatus TRIGGER_SKIP
  kRequested,  // TurretStatus TRIGGER_REQUESTED
  kReloading,  // TurretStatus TRIGGER_RELOADING
};

enum class ServoDirection : std::int8_t
{
  kLeft = -1,
  kCenter = 0,
  kRight = 1,
};

enum class GimbalDirection : std::int8_t
{
  kDown = -1,
  kCenter = 0,
  kUp = 1,
};

// The last known actuator state from /actuator/status.
// The controller must rely on this, not on the service response.
enum class ActuatorReadiness : std::uint8_t
{
  kReady,
  kReloading,
};

struct ServoCommandDecision
{
  ServoDirection direction{ServoDirection::kCenter};
  float target_x{0.0F};
  float error_x{0.0F};
};
 
struct GimbalCommandDecision
{
  GimbalDirection direction{GimbalDirection::kCenter};
  float target_y{0.0F};
  float error_y{0.0F};
};
 
struct TurretDecisionConfig
{
  float confidence_threshold{0.80F};
  float max_distance_m{30.0F};
};

struct TurretDecisionResult
{
  TargetState target_state{TargetState::kNone};
  TurretAction action{TurretAction::kIdle};
  TriggerDecision trigger_state{TriggerDecision::kSkip};
 
  // Valid only when action == kTrack (that is, target_state == kLocked).
  bool has_gimbal_command{false};
  GimbalCommandDecision gimbal_command;
  bool has_servo_command{false};
  ServoCommandDecision servo_command;
};

[[nodiscard]] inline TargetState evaluate_target(
                                    const bool visible,
                                    const float confidence,
                                    const float confidence_threshold = 0.8f
                                                )
{
   if (!visible)
   {
      return TargetState::kNone;
   }
   if (confidence < confidence_threshold)
   {
      return TargetState::kLowConfidence;
   }
   return TargetState::kLocked;
}

[[nodiscard]] inline ServoCommandDecision compute_servo_command(
                                                         const float target_x
                                                               )
{
   ServoCommandDecision command;
   command.target_x = target_x;
   command.error_x = target_x - 320.0f;
   if (command.error_x > 0.0f)
   {
      command.direction = ServoDirection::kRight;
   }
   else if (command.error_x < 0.0f)
   {
      command.direction = ServoDirection::kLeft;
   }
   else
   {
      command.direction= ServoDirection::kCenter;
   }
   return command;
}

[[nodiscard]] inline GimbalCommandDecision compute_gimbal_command(
                                                         const float target_y
                                                                  )
{
   GimbalCommandDecision command;
   command.target_y = target_y;
   command.error_y = 240.0f - target_y;
   if (command.error_y > 0.0f)
   {
      command.direction = GimbalDirection::kUp;
   }
   else if (command.error_y < 0.0f)
   {
      command.direction = GimbalDirection::kDown;
   }
   else
   {
      command.direction = GimbalDirection::kCenter;
   }
   return command;
}

[[nodiscard]] inline TriggerDecision decide_trigger(
                                    const float distance_m,
                                    const float max_distance_m,
                                    const ActuatorReadiness actuator_readiness
                                                   )
{
   if (distance_m > max_distance_m)
   {
      return TriggerDecision::kSkip;
   }
   return actuator_readiness == ActuatorReadiness::kReady
                                 ? TriggerDecision::kRequested
                                 : TriggerDecision::kReloading;
}

// Main entry point: one Target message + current parameters + 
// last known actuator state -> complete controller decision.
[[nodiscard]] inline TurretDecisionResult decide(
                                    const bool visible,
                                    const float x,
                                    const float y,
                                    const float distance_m,
                                    const float confidence,
                                    const ActuatorReadiness actuator_readiness,
                                    const TurretDecisionConfig &config
                                                )
{
   TurretDecisionResult result;
   result.target_state = evaluate_target(visible, confidence,
                                                  config.confidence_threshold);
   if (result.target_state != TargetState::kLocked)
   {
      // if TARGET_NONE or TARGET_LOW_CONFIDENCE -> do not move the aim;
      // do not call the trigger service.
      result.action = TurretAction::kIdle;
      result.trigger_state = TriggerDecision::kSkip;
      return result;
   }
   result.action = TurretAction::kTrack;

   result.has_gimbal_command = true;
   result.gimbal_command = compute_gimbal_command(y);

   result.has_servo_command = true;
   result.servo_command = compute_servo_command(x);

   result.trigger_state = decide_trigger(distance_m, config.max_distance_m, actuator_readiness);
   return result;
}

} // namespace antidrone_turret