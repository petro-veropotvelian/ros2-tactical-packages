#include "mission_explorer/dfs_planner.hpp"
#include <underground_world/scenario.hpp>
#include "mission_explorer/direction.hpp"
#include "mission_explorer/planner_action.hpp"

using namespace mission_explorer;

PlannerAction DfsPlanner::decide(const ScanSnapshot & snapshot, const MapMemory & map)
{
   visited_.insert(snapshot.robot_position);
   PlannerAction action;
   action.kind = ActionKind::Done;
   // check the existence of contacts
   std::vector<ContactRef> v_contacts = contacts_.observe(snapshot);
   if (!v_contacts.empty())
   {
      action.kind = ActionKind::Trigger;
      action.contacts_to_trigger = v_contacts;
   }
   else
   {
      // check the upper neighbor
      underground_world::Position upNeighbor = neighbor_in(snapshot.robot_position, Direction::Up);
      if (map.is_passable(upNeighbor) && !visited_.contains(upNeighbor))
      {
         action.kind = ActionKind::Move;
         action.direction = Direction::Up;
         path_.push_back(Direction::Up);
         return action;
      }
      // check the position to the right
      underground_world::Position rghtNeighbor = neighbor_in(snapshot.robot_position, Direction::Right);
      if (map.is_passable(rghtNeighbor) && !visited_.contains(rghtNeighbor))
      {
         action.kind = ActionKind::Move;
         action.direction = Direction::Right;
         path_.push_back(Direction::Right);
         return action;
      }
      // check the position downwards
      underground_world::Position dwnNeighbor = neighbor_in(snapshot.robot_position, Direction::Down);
      if (map.is_passable(dwnNeighbor) && !visited_.contains(dwnNeighbor))
      {
         action.kind = ActionKind::Move;
         action.direction = Direction::Down;
         path_.push_back(Direction::Down);
         return action;
      }
      // check the position to the left
      underground_world::Position lftNeighbor = neighbor_in(snapshot.robot_position, Direction::Left);
      if (map.is_passable(lftNeighbor) && !visited_.contains(lftNeighbor))
      {
         action.kind = ActionKind::Move;
         action.direction = Direction::Left;
         path_.push_back(Direction::Left);
         return action;
      }
      if (path_.empty())
      {
         action.kind = ActionKind::Done;
         return action;
      }
      else
      {
         Direction last = path_.back();
         path_.pop_back();
         action.kind = ActionKind::Move;
         action.direction = opposite(last);
         return action;
      }
   }
   return action;
}
