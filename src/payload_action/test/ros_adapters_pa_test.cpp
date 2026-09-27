#include <gtest/gtest.h>
#include <cstdlib>
#include "payload_action/ros_adapters.hpp"
#include "underground_world/msg/enemy_down.hpp"

namespace
{
   TEST(RosAdaptersTest, TestConversionToEnemyDows)
   {
      int32_t targetId = 33;
      int32_t target_1_x = 2;
      int32_t target_1_y = 4;
      underground_world::msg::EnemyDown enemyDown = payload_action::to_enemy_down(targetId, target_1_x, target_1_y);
      EXPECT_EQ(targetId, enemyDown.contact_id);
      EXPECT_EQ(target_1_x, enemyDown.x);
      EXPECT_EQ(target_1_y, enemyDown.y);
   }
}