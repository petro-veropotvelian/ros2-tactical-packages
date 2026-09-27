//
#include "payload_action/ros_adapters.hpp"
#include "underground_world/msg/enemy_down.hpp"

namespace payload_action 
{

   underground_world::msg::EnemyDown to_enemy_down(int32_t contact_id, int32_t x, int32_t y)
   {
      underground_world::msg::EnemyDown response;
      response.contact_id = contact_id;
      response.x = x;
      response.y = y;
      return response;
   }

}