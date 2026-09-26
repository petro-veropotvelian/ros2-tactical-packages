#include <gtest/gtest.h>
#include "antidrone_turret/turret_decision.hpp"

namespace
{
   using namespace antidrone_turret;
   TEST(TurretDecisionTest, TestTargetEvaluation)
   {
      const auto state1 = evaluate_target(/*visible*/false, /*confidence*/0.85f);
      EXPECT_EQ(state1, TargetState::kNone);
      // check confidence < confidence_threshold (0.8f by default)
      const auto state2 = evaluate_target(/*visible*/true, /*confidence*/0.65f);
      EXPECT_EQ(state2, TargetState::kLowConfidence);
      // check decision, when confidence > confidence_threshold && target is visible
      const auto state3 = evaluate_target(/*visible*/true, /*confidence*/0.81f);
      EXPECT_EQ(state3, TargetState::kLocked);
   }

   TEST(TurretDecisionTest, TestServoCommandComputation)
   {
      const auto srvcom1 = compute_servo_command(/*target X*/ 12.25f);
      EXPECT_EQ(srvcom1.direction, ServoDirection::kLeft);
      const auto srvcom2 = compute_servo_command(/*target X*/ 336.5f);
      EXPECT_EQ(srvcom2.direction, ServoDirection::kRight);
      const auto srvcom3 = compute_servo_command(/*target X*/ 320.0f);
      EXPECT_EQ(srvcom3.direction, ServoDirection::kCenter);
   }

   TEST(TurretDecisionTest, TestGimbalCommandComputation)
   {
      const auto gmblcom1 = compute_gimbal_command(/*taget Y*/65.5f);
      EXPECT_EQ(gmblcom1.direction, GimbalDirection::kUp);
      const auto gmblcom2 = compute_gimbal_command(/*taget Y*/273.25f);
      EXPECT_EQ(gmblcom2.direction, GimbalDirection::kDown);
      const auto gmblcom3 = compute_gimbal_command(/*taget Y*/240.0f);
      EXPECT_EQ(gmblcom3.direction, GimbalDirection::kCenter);
   }

   TEST(TurretDecisionTest, TestTriggerDecision)
   {
      const auto trgrdec1 = decide_trigger(/*distance*/     25.0f,
                                           /*max distance*/ 30.0f,
                                           /*readiness*/ ActuatorReadiness::kReady);
      EXPECT_EQ(trgrdec1, TriggerDecision::kRequested);
      const auto trgrdec2 = decide_trigger(/*distance*/     45.0f,
                                           /*max distance*/ 30.0f,
                                           /*readiness*/ ActuatorReadiness::kReady);
      EXPECT_EQ(trgrdec2, TriggerDecision::kSkip);
      const auto trgrdec3 = decide_trigger(/*distance*/     25.0f,
                                           /*max distance*/ 30.0f,
                                           /*readiness*/ ActuatorReadiness::kReloading);
      EXPECT_EQ(trgrdec3, TriggerDecision::kReloading);
   }
/*
[[nodiscard]] inline TurretDecisionResult decide(
                                    const bool visible,
                                    const float x,
                                    const float y,
                                    const float distance_m,
                                    const float confidence,
                                    const ActuatorReadiness actuator_readiness,
                                    const TurretDecisionConfig &config
                                                )
*/
   TEST(TurretDecisionTest, TestDecisionIntegrated)
   {
      const TurretDecisionConfig cfg{0.85f, 0.45f};
      // suitable conditions to make a shot
      const auto tdr1 = decide(/*vidible*/  true,
                               /*coord x*/  30.0f,
                               /*coord y*/  250.f,
                               /*distance*/ 0.30f,
                              /*confidence*/ 0.90f,
                              /*readiness*/ ActuatorReadiness::kReady,
                              /*config*/ cfg);
      EXPECT_EQ(tdr1.target_state, TargetState::kLocked);
      EXPECT_EQ(tdr1.trigger_state, TriggerDecision::kRequested);
      // fly too far
      const auto tdr2 = decide(/*vidible*/  true,
                               /*coord x*/  30.0f,
                               /*coord y*/  250.f,
                               /*distance*/  0.51f,
                              /*confidence*/ 0.90f,
                              /*readiness*/ ActuatorReadiness::kReady,
                              /*config*/ cfg);
      EXPECT_EQ(tdr2.trigger_state, TriggerDecision::kSkip);
      // low confidence
      const auto tdr3 = decide(/*vidible*/  true,
                               /*coord x*/  30.0f,
                               /*coord y*/  250.f,
                               /*distance*/  0.21f,
                              /*confidence*/ 0.73f,
                              /*readiness*/ ActuatorReadiness::kReady,
                              /*config*/ cfg);
      EXPECT_EQ(tdr3.target_state, TargetState::kLowConfidence);
      // reloading
      const auto tdr4 = decide(/*vidible*/  true,
                               /*coord x*/  30.0f,
                               /*coord y*/  250.f,
                               /*distance*/  0.21f,
                              /*confidence*/ 0.86f,
                              /*readiness*/ ActuatorReadiness::kReloading,
                              /*config*/ cfg);
      EXPECT_EQ(tdr4.trigger_state, TriggerDecision::kReloading);
   }

} // anonymous namespace