// include/mission_explorer/direction.hpp
#pragma once

#include "underground_world/scenario.hpp"

namespace mission_explorer
{

enum class Direction { Up, Right, Down, Left };

Direction opposite(Direction direction);   // for backtracking in DfsPlanner

underground_world::Position neighbor_in(underground_world::Position from, Direction direction);

}  // namespace mission_explorer