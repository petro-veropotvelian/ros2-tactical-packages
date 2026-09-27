// test/direction_test.cpp
#include <gtest/gtest.h>
#include "mission_explorer/direction.hpp"
#include "mission_explorer/scan_snapshot.hpp"
#include <underground_world/scenario.hpp>

namespace
{

   const mission_explorer::ScanSnapshot snap0
   {
      {1,1},
      {
         {{0, 0},
               underground_world::CellKind::Wall, 0 },
         {{1, 0},
               underground_world::CellKind::Free, 0 },
         {{2, 0},
               underground_world::CellKind::Wall, 0 },
         {{0, 1},
               underground_world::CellKind::Free, 0 },
         {{1, 1},
               underground_world::CellKind::Start, 0 },
         {{2, 1},
               underground_world::CellKind::Free, 44 },
         {{0, 2},
               underground_world::CellKind::Wall, 0 },
         { {1, 2},
               underground_world::CellKind::Free, 0 },
         {{2, 2},
               underground_world::CellKind::Wall, 0 }
      }
   };

   TEST(DirectionTest, CheckOppositeFunction)
   {
      EXPECT_EQ(mission_explorer::Direction::Down, mission_explorer::opposite(mission_explorer::Direction::Up));
      EXPECT_EQ(mission_explorer::Direction::Left, mission_explorer::opposite(mission_explorer::Direction::Right));
      EXPECT_EQ(mission_explorer::Direction::Up, mission_explorer::opposite(mission_explorer::Direction::Down));
      EXPECT_EQ(mission_explorer::Direction::Right, mission_explorer::opposite(mission_explorer::Direction::Left));
   }

   TEST(DirectionTest, CheckNeighborInFunction)
   {
      EXPECT_EQ(snap0.cells[1].position, mission_explorer::neighbor_in(snap0.robot_position, mission_explorer::Direction::Up));
      EXPECT_EQ(snap0.cells[5].position, mission_explorer::neighbor_in(snap0.robot_position, mission_explorer::Direction::Right));
      EXPECT_EQ(snap0.cells[7].position, mission_explorer::neighbor_in(snap0.robot_position, mission_explorer::Direction::Down));
      EXPECT_EQ(snap0.cells[3].position, mission_explorer::neighbor_in(snap0.robot_position, mission_explorer::Direction::Left));
   }
}
