#include "mission_explorer/map_memory.hpp"
#include "mission_explorer/scan_snapshot.hpp"
#include "underground_world/scenario.hpp"

using namespace mission_explorer;

void MapMemory::update(const mission_explorer::ScanSnapshot &scan)
{
   for (const auto &cell : scan.cells)
   {
      cells_[cell.position] = cell.kind;
   }
}

bool MapMemory::is_known(underground_world::Position p) const
{
   auto found = cells_.find(p);
   return (found != cells_.end());
}

underground_world::CellKind MapMemory::kind_at(underground_world::Position p) const
{
   return cells_.at(p);
}

bool MapMemory::is_passable(underground_world::Position p) const
{
   return is_known(p) && underground_world::CellKind::Wall != kind_at(p) &&
                         underground_world::CellKind::Contact != kind_at(p);
}
