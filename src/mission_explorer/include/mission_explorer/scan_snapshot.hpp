// include/mission_explorer/scan_snapshot.hpp
#pragma once
#include <cstdint>
#include <vector>
#include "underground_world/scenario.hpp"  // Position, CellKind

namespace mission_explorer
{

struct ObservedCell
{
   underground_world::Position position;
   underground_world::CellKind kind;
   int32_t contact_id = 0;
};

struct ScanSnapshot
{
   underground_world::Position robot_position;
   std::vector<ObservedCell> cells;
};

struct ContactRef
{
   int32_t contact_id = 0;
   underground_world::Position position;
};

}  // namespace mission_explorer