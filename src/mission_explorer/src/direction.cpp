#include "mission_explorer/direction.hpp"
#include <ranges>
#include "underground_world/scenario.hpp"        // Position

namespace mission_explorer
{
Direction opposite(Direction direction)
{
   switch (direction)
   {
      case Direction::Up:
         return Direction::Down;
      case Direction::Right:
         return Direction::Left;
      case Direction::Down:
         return Direction::Up;
      case Direction::Left:
         return Direction::Right;
   }
   return Direction::Up;
}

underground_world::Position neighbor_in(underground_world::Position from, Direction direction)
{
   switch (direction)
   {
      case Direction::Up:
         return underground_world::Position {from.x, from.y-1};
      case Direction::Right:
         return underground_world::Position {from.x+1, from.y};
      case Direction::Down:
         return underground_world::Position {from.x, from.y+1};
      case Direction::Left:
         return underground_world::Position {from.x-1, from.y};
   }
   return from;
}

} // namespace mission_explorer