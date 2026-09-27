// include/mission_explorer/map_memory.hpp
#pragma once
#include <map>
#include "underground_world/scenario.hpp"        // Position, CellKind
#include "mission_explorer/scan_snapshot.hpp"

namespace mission_explorer
{

class MapMemory
{
public:
   // Вносить усі клітинки з нового скану. Викликається рівно раз на кожен LocalScan,
   // до виклику планувальника.
   void update(const mission_explorer::ScanSnapshot &scan);

   bool is_known(underground_world::Position p) const;
   underground_world::CellKind kind_at(underground_world::Position p) const; // pre: is_known(p)
   bool is_passable(underground_world::Position p) const;                    // known && != Wall
                                                                             //  && != Contact

private:
   std::map<underground_world::Position, underground_world::CellKind> cells_;
};

}  // namespace mission_explorer