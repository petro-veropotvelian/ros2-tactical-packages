// include/mission_explorer/planner_action.hpp
#pragma once
#include <cstdint>
#include <vector>
#include <string>
#include "mission_explorer/scan_snapshot.hpp"
#include "mission_explorer/direction.hpp"
#include "underground_world/scenario.hpp"   // Position, Contact

namespace mission_explorer
{

enum class ActionKind { Move, Trigger, Done, Failed };

struct PlannerAction
{
   ActionKind kind;
   Direction  direction;
   std::vector<mission_explorer::ContactRef> contacts_to_trigger;  // valid: kind == Trigger, can be > 1
   std::string reason;                                             // for Failed / logs
};

}  // namespace mission_explorer