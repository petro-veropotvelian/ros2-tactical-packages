#include <gtest/gtest.h>
#include <cstdlib>
#include "payload_action/target_verificator.hpp"

namespace
{
   TEST(TargetVerificatorTest, CheckPreventionOfRecurrentProcessing)
   {
      int32_t target_index1 = 22;
      int32_t target_index2 = 44;
      payload_action::TargetVerificator verificator;
      EXPECT_TRUE(verificator.try_accept(target_index1));
      EXPECT_TRUE(verificator.try_accept(target_index2));
      EXPECT_FALSE(verificator.try_accept(target_index1));
   }
} // anonymous namespace