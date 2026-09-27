// test/dfs_planner_test.cpp
#include <gtest/gtest.h>
#include <underground_world/scenario.hpp>
#include "mission_explorer/dfs_planner.hpp"
#include "mission_explorer/direction.hpp"
#include "mission_explorer/planner_action.hpp"
#include "mission_explorer/map_memory.hpp"
#include "mission_explorer/scan_snapshot.hpp"

namespace
{
   const mission_explorer::ScanSnapshot snap0
   {
      {3,3},
      {
         {{2, 2},
               underground_world::CellKind::Wall, 0 },
         {{3, 2},
               underground_world::CellKind::Free, 0 },
         {{4, 2},
               underground_world::CellKind::Wall, 0 },
         {{2, 3},
               underground_world::CellKind::Free, 0 },
         {{3, 3},
               underground_world::CellKind::Start, 0 },
         {{4, 3},
               underground_world::CellKind::Wall, 0 },
         {{2, 4},
               underground_world::CellKind::Wall, 0 },
         { {3, 4},
               underground_world::CellKind::Wall, 0 },
         {{4, 4},
               underground_world::CellKind::Wall, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap1
   {
      {3,2},
      {
         {{2, 1},
               underground_world::CellKind::Wall, 0 },
         {{3, 1},
               underground_world::CellKind::Wall, 0 },
         {{4, 1},
               underground_world::CellKind::Wall, 0 },
         {{2, 2},
               underground_world::CellKind::Wall, 0 },
         {{3, 2},
               underground_world::CellKind::Free, 0 },
         {{4, 2},
               underground_world::CellKind::Wall, 0 },
         {{2, 3},
               underground_world::CellKind::Free, 0 },
         { {3, 3},
               underground_world::CellKind::Start, 0 },
         {{4, 3},
               underground_world::CellKind::Wall, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap2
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
               underground_world::CellKind::Free, 0 },
         {{1, 1},
               underground_world::CellKind::Start, 0 },
         {{2, 1},
               underground_world::CellKind::Free, 0 },
         {{0, 2},
               underground_world::CellKind::Wall, 0 },
         { {1, 2},
               underground_world::CellKind::Wall, 0 },
         {{2, 2},
               underground_world::CellKind::Free, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap3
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
               underground_world::CellKind::Free, 0 },
         {{1, 2},
               underground_world::CellKind::Wall, 0 },
         { {2, 2},
               underground_world::CellKind::Free, 0 },
         {{3, 2},
               underground_world::CellKind::Wall, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap4
   {
      {3,1},
      {
         {{2, 0},
               underground_world::CellKind::Wall, 0 },
         {{3, 0},
               underground_world::CellKind::Free, 0 },
         {{4, 0},
               underground_world::CellKind::Wall, 0 },
         {{2, 1},
               underground_world::CellKind::Free, 0 },
         {{3, 1},
               underground_world::CellKind::Free, 0 },
         {{4, 1},
               underground_world::CellKind::Contact, 42 },
         {{2, 2},
               underground_world::CellKind::Free, 0 },
         { {3, 2},
               underground_world::CellKind::Wall, 0 },
         {{4, 2},
               underground_world::CellKind::Free, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap20
   {
      {0,1},
      {
         {{-1, 0},
               underground_world::CellKind::Wall, 0 },
         {{0, 0},
               underground_world::CellKind::Wall, 0 },
         {{1, 0},
               underground_world::CellKind::Wall, 0 },
         {{-1, 1},
               underground_world::CellKind::Wall, 0 },
         {{0, 1},
               underground_world::CellKind::Free, 0 },
         {{1, 1},
               underground_world::CellKind::Start, 0 },
         {{-1, 2},
               underground_world::CellKind::Wall, 0 },
         { {0, 2},
               underground_world::CellKind::Wall, 0 },
         {{1, 2},
               underground_world::CellKind::Wall, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap21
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
               underground_world::CellKind::Free, 0 },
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

   const mission_explorer::ScanSnapshot snap22
   {
      {2,1},
      {
         {{1, 0},
               underground_world::CellKind::Wall, 0 },
         {{2, 0},
               underground_world::CellKind::Wall, 0 },
         {{3, 0},
               underground_world::CellKind::Wall, 0 },
         {{1, 1},
               underground_world::CellKind::Start, 0 },
         {{2, 1},
               underground_world::CellKind::Free, 0 },
         {{3, 1},
               underground_world::CellKind::Wall, 0 },
         {{1, 2},
               underground_world::CellKind::Wall, 0 },
         { {2, 2},
               underground_world::CellKind::Wall, 0 },
         {{3, 2},
               underground_world::CellKind::Wall, 0 }
      }
   };

   TEST(DfsPlannerTest, TestDecideToMoveInCorrectDirection)
   {
      mission_explorer::DfsPlanner planner;
      mission_explorer::MapMemory map;
      map.update(snap0);
      mission_explorer::PlannerAction action = planner.decide(snap0, map);
      EXPECT_EQ(mission_explorer::Direction::Up, action.direction);
      EXPECT_EQ(mission_explorer::ActionKind::Move, action.kind);
   }

   TEST(DfsPlannerTest, TestOppositeMovementInDeadEnd)
   {
      mission_explorer::DfsPlanner planner;
      mission_explorer::MapMemory map;
      map.update(snap0);
      mission_explorer::PlannerAction action1 = planner.decide(snap0, map);
      map.update(snap1);
      mission_explorer::PlannerAction action2 = planner.decide(snap1, map);
      EXPECT_EQ(mission_explorer::Direction::Down, action2.direction);
      EXPECT_EQ(mission_explorer::ActionKind::Move, action2.kind);
   }

   TEST(DfsPlannerTest, TestTriggerHasPriorityOverMoving)
   {
      mission_explorer::DfsPlanner planner;
      mission_explorer::MapMemory map;
      map.update(snap2);
      mission_explorer::PlannerAction action2 = planner.decide(snap2, map);
      EXPECT_EQ(mission_explorer::Direction::Right, action2.direction);
      EXPECT_EQ(mission_explorer::ActionKind::Move, action2.kind);
      map.update(snap3);
      mission_explorer::PlannerAction action3 = planner.decide(snap3, map);
      EXPECT_EQ(mission_explorer::Direction::Right, action3.direction);
      EXPECT_EQ(mission_explorer::ActionKind::Move, action3.kind);
      map.update(snap4);
      mission_explorer::PlannerAction action4 = planner.decide(snap4, map);
      EXPECT_EQ(mission_explorer::ActionKind::Trigger, action4.kind);
   }

   TEST(DfsPlannerTest, TestDoneWhenAllCellsVisited)
   {
      mission_explorer::DfsPlanner planner;
      mission_explorer::MapMemory map;
      map.update(snap21);
      mission_explorer::PlannerAction action1 = planner.decide(snap21, map);
      EXPECT_EQ(mission_explorer::Direction::Right, action1.direction);
      EXPECT_EQ(mission_explorer::ActionKind::Move, action1.kind);
      map.update(snap22);
      mission_explorer::PlannerAction action2 = planner.decide(snap22, map);
      EXPECT_EQ(mission_explorer::Direction::Left, action2.direction);
      EXPECT_EQ(mission_explorer::ActionKind::Move, action2.kind);
      map.update(snap21);
      mission_explorer::PlannerAction action3 = planner.decide(snap21, map);
      EXPECT_EQ(mission_explorer::Direction::Left, action3.direction);
      EXPECT_EQ(mission_explorer::ActionKind::Move, action3.kind);
      map.update(snap20);
      mission_explorer::PlannerAction action4 = planner.decide(snap20, map);
      EXPECT_EQ(mission_explorer::Direction::Right, action4.direction);
      EXPECT_EQ(mission_explorer::ActionKind::Move, action4.kind);
      map.update(snap21);
      mission_explorer::PlannerAction action5 = planner.decide(snap21, map);
      EXPECT_EQ(mission_explorer::ActionKind::Done, action5.kind);
   }
} // anonymous namespace