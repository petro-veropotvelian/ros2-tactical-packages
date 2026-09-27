// test/ros_adapters_test.cpp
#include <gtest/gtest.h>
#include "mission_explorer/ros_adapters.hpp"
#include "underground_world/msg/local_scan.hpp"
#include "underground_world/msg/move_command.hpp"
#include "underground_world/msg/student_status.hpp"
#include "underground_world/srv/payload_trigger.hpp"

#include "mission_explorer/scan_snapshot.hpp"
#include "mission_explorer/direction.hpp"
#include "mission_explorer/planner_action.hpp"

namespace
{
   underground_world::msg::CellObservation cell(int x, int y,
                                                const std::string & type,
                                                int contact_id = 0)
   {
      underground_world::msg::CellObservation c;
      c.x = x;
      c.y = y;
      c.cell_type = type;
      c.contact_id = contact_id;
      return c;
   }

   underground_world::msg::LocalScan make_scan(int robot_x, int robot_y,
                                             std::vector<underground_world::msg::CellObservation> cells)
   {
      underground_world::msg::LocalScan scan;
      scan.robot_x = robot_x;
      scan.robot_y = robot_y;
      scan.cells = std::move(cells);
      return scan;
   }

   TEST(RosAdaptersTest, TestLocalScanToScanSnapshotConverter)
   {
      auto scan = make_scan(1, 1, {
         cell(1, 0, "#"),
         cell(1, 1, "S"),
         cell(2, 1, "C", 7),
      });

      auto snapshot = mission_explorer::to_snapshot(scan);

      EXPECT_EQ(snapshot.robot_position, (underground_world::Position{1, 1}));
      ASSERT_EQ(snapshot.cells.size(), 3u);
      EXPECT_EQ(snapshot.cells[2].kind, underground_world::CellKind::Contact);
      EXPECT_EQ(snapshot.cells[2].contact_id, 7);
   }

   TEST(RosAdaptersTest, TestConversionDirectionToMoveCommand)
   {
      auto movecommand1 = mission_explorer::to_move_command(mission_explorer::Direction::Up);
      EXPECT_EQ(underground_world::msg::MoveCommand::UP, movecommand1.direction);
      auto movecommand2 = mission_explorer::to_move_command(mission_explorer::Direction::Right);
      EXPECT_EQ(underground_world::msg::MoveCommand::RIGHT, movecommand2.direction);
      auto movecommand3 = mission_explorer::to_move_command(mission_explorer::Direction::Down);
      EXPECT_EQ(underground_world::msg::MoveCommand::DOWN, movecommand3.direction);
      auto movecommand4 = mission_explorer::to_move_command(mission_explorer::Direction::Left);
      EXPECT_EQ(underground_world::msg::MoveCommand::LEFT, movecommand4.direction);
   }

   TEST(RosAdaptersTest, TestConversionContactRefToPayloadTriggerRequest)
   {
      mission_explorer::ContactRef cr1{44, {3, 5}};
      mission_explorer::ContactRef cr2{ 55, {6,7}};
      auto ptr1 = mission_explorer::to_trigger_request(cr1);
      EXPECT_EQ(44, ptr1.contact_id);
      EXPECT_EQ(3, ptr1.x);
      EXPECT_EQ(5, ptr1.y);
      auto ptr2 = mission_explorer::to_trigger_request(cr2);
      EXPECT_EQ(55, ptr2.contact_id);
      EXPECT_EQ(6, ptr2.x);
      EXPECT_EQ(7, ptr2.y);
   }

   TEST(RosAdaptersTest, TestConversionActionKindToStudentStatus)
   {
      auto ss1 = mission_explorer::to_student_status(mission_explorer::ActionKind::Done);
      EXPECT_EQ(underground_world::msg::StudentStatus::DONE, ss1.state);
      auto ss2 = mission_explorer::to_student_status(mission_explorer::ActionKind::Move);
      EXPECT_EQ(underground_world::msg::StudentStatus::EXPLORING, ss2.state);
      auto ss3 = mission_explorer::to_student_status(mission_explorer::ActionKind::Failed);
      EXPECT_EQ(underground_world::msg::StudentStatus::FAILED, ss3.state);
      auto ss4 = mission_explorer::to_student_status(mission_explorer::ActionKind::Trigger);
      EXPECT_EQ(underground_world::msg::StudentStatus::ENGAGING, ss4.state);
   }

   TEST(RosAdaptersTest, ToSnapshotMapsAllCellKinds)
   {
      auto scan = make_scan(0, 0, {
         cell(0, 0, "#"),
         cell(1, 0, "."),
         cell(2, 0, "S"),
         cell(3, 0, "C", 9),
         cell(4, 0, "x", 7),
      });

      auto snapshot = mission_explorer::to_snapshot(scan);

      EXPECT_EQ(snapshot.cells[0].kind, underground_world::CellKind::Wall);
      EXPECT_EQ(snapshot.cells[1].kind, underground_world::CellKind::Free);
      EXPECT_EQ(snapshot.cells[2].kind, underground_world::CellKind::Start);
      EXPECT_EQ(snapshot.cells[3].kind, underground_world::CellKind::Contact);
      EXPECT_EQ(snapshot.cells[4].kind, underground_world::CellKind::ProcessedContact);
   }
} // anonymous namespace