// test/map_memory_test.cpp
#include <gtest/gtest.h>
#include <underground_world/scenario.hpp>
#include "mission_explorer/map_memory.hpp"
#include "mission_explorer/scan_snapshot.hpp"

namespace
{
   const mission_explorer::ScanSnapshot snap0
   {
      {1,1},
      {
         {{0, 0},
               underground_world::CellKind::Wall, 0 },
         {{1, 0},
               underground_world::CellKind::Wall, 0 },
         {{2, 0},
               underground_world::CellKind::Wall, 0 },
         {{0, 1},
               underground_world::CellKind::Wall, 0 },
         {{1, 1},
               underground_world::CellKind::Start, 0 },
         {{2, 1},
               underground_world::CellKind::Free, 0 },
         {{0, 2},
               underground_world::CellKind::Wall, 0 },
         { {1, 2},
               underground_world::CellKind::Wall, 0 },
         {{2, 2},
               underground_world::CellKind::Wall, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap1
   {
      {2,1},
      {
         {{1, 0},
               underground_world::CellKind::Wall, 0 },
         {{2, 0},
               underground_world::CellKind::Wall, 0 },
         {{3, 0},
               underground_world::CellKind::Free, 0 },
         {{1, 1},
               underground_world::CellKind::Start, 0 },
         {{2, 1},
               underground_world::CellKind::Free, 0 },
         {{3, 1},
               underground_world::CellKind::Contact, 111 },
         {{1, 2},
               underground_world::CellKind::Wall, 0 },
         { {2, 2},
               underground_world::CellKind::Wall, 0 },
         {{3, 2},
               underground_world::CellKind::Free, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap2
   {
      {2,1},
      {
         {{1, 0},
               underground_world::CellKind::Wall, 0 },
         {{2, 0},
               underground_world::CellKind::Wall, 0 },
         {{3, 0},
               underground_world::CellKind::Free, 0 },
         {{1, 1},
               underground_world::CellKind::Start, 0 },
         {{2, 1},
               underground_world::CellKind::Free, 0 },
         {{3, 1},
               underground_world::CellKind::ProcessedContact, 111 },
         {{1, 2},
               underground_world::CellKind::Wall, 0 },
         { {2, 2},
               underground_world::CellKind::Wall, 0 },
         {{3, 2},
               underground_world::CellKind::Free, 0 }
      }
   };

   TEST(MapMemoryTest, UnknownBeforeAnyUpdate)
   {
      mission_explorer::MapMemory map;
      EXPECT_FALSE(map.is_known({0, 0}));
   }

   TEST(MapMemoryTest, CoreFunctionality)
   {
      mission_explorer::MapMemory map;
      map.update(snap0);
      EXPECT_TRUE(map.is_known({0, 0}));
      EXPECT_EQ(map.kind_at({0, 1}), underground_world::CellKind::Wall);
      EXPECT_EQ(map.kind_at({1, 1}), underground_world::CellKind::Start);
      EXPECT_EQ(map.kind_at({2, 1}), underground_world::CellKind::Free);

   }
   TEST(MapMemoryTest, TestIfCellIsPassable)
   {
      mission_explorer::MapMemory map;
      map.update(snap0);
      EXPECT_FALSE(map.is_passable({0, 1}));
      EXPECT_TRUE(map.is_passable({2, 1}));
      EXPECT_FALSE(map.is_passable({4, 4}));
      map.update(snap1);
      EXPECT_EQ(map.kind_at({3, 1}), underground_world::CellKind::Contact);
      EXPECT_FALSE(map.is_passable({3, 1}));
      EXPECT_EQ(map.kind_at({1, 1}), underground_world::CellKind::Start);
      EXPECT_TRUE(map.is_passable({1,1}));
   }

   TEST(MapMemoryTest, ContactBecomesProcessed)
   {
      mission_explorer::MapMemory map;
      map.update(snap1);
      EXPECT_EQ(map.kind_at({3, 1}), underground_world::CellKind::Contact);
      EXPECT_FALSE(map.is_passable({3, 1}));
      map.update(snap2);
      EXPECT_EQ(map.kind_at({3, 1}), underground_world::CellKind::ProcessedContact);
      EXPECT_TRUE(map.is_passable({3, 1}));
   }
}


