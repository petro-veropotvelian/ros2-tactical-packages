// include/mission_explorer/dfs_planner.hpp
#pragma once
#include <set>
#include <vector>
#include "underground_world/scenario.hpp"
#include "mission_explorer/map_memory.hpp"
#include "mission_explorer/planner_action.hpp"
#include "mission_explorer/contact_tracker.hpp"
#include "mission_explorer/direction.hpp"

namespace mission_explorer
{

class DfsPlanner
{
public:
   PlannerAction decide(const ScanSnapshot & snapshot, const MapMemory & map);

private:
   ContactTracker contacts_;
   std::vector<Direction> path_;
   std::set<underground_world::Position> visited_;
   Direction evaluate_best_direction(const ScanSnapshot & snapshot, const MapMemory & map);
};

}  // namespace mission_explorerer