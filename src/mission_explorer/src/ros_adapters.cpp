#include "mission_explorer/ros_adapters.hpp"
#include "mission_explorer/direction.hpp"
#include "mission_explorer/planner_action.hpp"
#include "mission_explorer/scan_snapshot.hpp"
#include "underground_world/msg/local_scan.hpp"
#include "underground_world/msg/move_command.hpp"
#include "underground_world/msg/student_status.hpp"
#include "underground_world/srv/payload_trigger.hpp"

namespace
{
   underground_world::CellKind cell_type_to_CellKind(const std::string &str)
   {
      if (str == "S") return underground_world::CellKind::Start;
      if (str == ".") return underground_world::CellKind::Free;
      if (str == "#") return underground_world::CellKind::Wall;
      if (str == "C") return underground_world::CellKind::Contact;
      if (str == "x") return underground_world::CellKind::ProcessedContact;
      return underground_world::CellKind::Wall;
   }

} // anonymous namespace

namespace mission_explorer
{
   ScanSnapshot to_snapshot(const underground_world::msg::LocalScan &msg)
   {
      ScanSnapshot snapshot;
      snapshot.robot_position = underground_world::Position{msg.robot_x, msg.robot_y};
      for (const underground_world::msg::CellObservation &c : msg.cells)
      {
         ObservedCell obc{};
         obc.position =  underground_world::Position{c.x, c.y};
         obc.contact_id = c.contact_id;
         obc.kind = cell_type_to_CellKind(c.cell_type);
         snapshot.cells.push_back(obc);
      }
      return snapshot;
   }

   underground_world::msg::MoveCommand to_move_command(Direction direction)
   {
      underground_world::msg::MoveCommand msg;
      switch (direction)
      {
         case Direction::Up:
            msg.direction = underground_world::msg::MoveCommand::UP;
            break;
         case Direction::Right:
            msg.direction = underground_world::msg::MoveCommand::RIGHT;
            break;
         case Direction::Down:
            msg.direction = underground_world::msg::MoveCommand::DOWN;
            break;
         case Direction::Left:
            msg.direction = underground_world::msg::MoveCommand::LEFT;
            break;
      }
      return msg;
   }

   underground_world::srv::PayloadTrigger::Request to_trigger_request(const ContactRef &contact)
   {
      underground_world::srv::PayloadTrigger::Request request;
      request.contact_id = contact.contact_id;
      request.x  = contact.position.x;
      request.y = contact.position.y;
      return request;
   }

   underground_world::msg::StudentStatus to_student_status(ActionKind kind)
   {
      underground_world::msg::StudentStatus status;
      status.state = underground_world::msg::StudentStatus::FAILED;
      switch (kind) 
      {
         case mission_explorer::ActionKind::Done:
            status.state = underground_world::msg::StudentStatus::DONE;
            break;
         case mission_explorer::ActionKind::Failed:
            status.state = underground_world::msg::StudentStatus::FAILED;
            break;
         case mission_explorer::ActionKind::Move:
            status.state = underground_world::msg::StudentStatus::EXPLORING;
            break;
         case mission_explorer::ActionKind::Trigger:
            status.state =  underground_world::msg::StudentStatus::ENGAGING;
            break;
      }
      return status;
   }
} // namespace mission_explorer
