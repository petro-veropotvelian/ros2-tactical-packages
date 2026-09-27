// include/mission_explorer/ros_adapters.hpp
#pragma once

#include "underground_world/msg/local_scan.hpp"
#include "underground_world/msg/move_command.hpp"
#include "underground_world/msg/student_status.hpp"
#include "underground_world/srv/payload_trigger.hpp"

#include "mission_explorer/scan_snapshot.hpp"
#include "mission_explorer/direction.hpp"
#include "mission_explorer/planner_action.hpp"

namespace mission_explorer
{

ScanSnapshot to_snapshot(const underground_world::msg::LocalScan & msg);
underground_world::msg::MoveCommand to_move_command(Direction direction);
underground_world::srv::PayloadTrigger::Request to_trigger_request(const ContactRef & contact);
underground_world::msg::StudentStatus to_student_status(ActionKind kind);

}  // namespace mission_explorer