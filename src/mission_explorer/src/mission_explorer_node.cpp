#include "rclcpp/rclcpp.hpp"
#include "underground_world/state_qos.hpp"
#include "underground_world/msg/local_scan.hpp"
#include "underground_world/msg/move_command.hpp"
#include "underground_world/msg/student_status.hpp"
#include "underground_world/srv/payload_trigger.hpp"

#include "mission_explorer/map_memory.hpp"
#include "mission_explorer/dfs_planner.hpp"
#include "mission_explorer/ros_adapters.hpp"

class MissionExplorerNode final : public rclcpp::Node
{
public:
   MissionExplorerNode() : Node("mission_explorer_node")
   {
      move_pub_ = create_publisher<underground_world::msg::MoveCommand>(
         "/robot/cmd_move", rclcpp::QoS{10});
      status_pub_ = create_publisher<underground_world::msg::StudentStatus>(
         "/student/status", underground_world::make_state_qos());
      trigger_client_ = create_client<underground_world::srv::PayloadTrigger>("/payload/trigger");

      scan_sub_ = create_subscription<underground_world::msg::LocalScan>(
         "/robot/local_scan", underground_world::make_state_qos(),
         std::bind(&MissionExplorerNode::on_local_scan, this, std::placeholders::_1));
      RCLCPP_INFO(get_logger(), "mission_explorer_node started");
   }

private:
   void on_local_scan(const underground_world::msg::LocalScan::SharedPtr msg)
   {
      auto snapshot = mission_explorer::to_snapshot(*msg);
      map_.update(snapshot);
      auto action = planner_.decide(snapshot, map_);

      switch (action.kind)
      {
         case mission_explorer::ActionKind::Trigger:
            for (const auto & contact : action.contacts_to_trigger)
            {
               auto request = std::make_shared<underground_world::srv::PayloadTrigger::Request>(
                  mission_explorer::to_trigger_request(contact));
               trigger_client_->async_send_request(request,
                  [this](rclcpp::Client<underground_world::srv::PayloadTrigger>::SharedFuture future)
                  {
                     auto response = future.get();
                     if (!response->accepted)
                     {
                        RCLCPP_WARN(get_logger(), "payload/trigger rejected: %s", response->reason.c_str());
                     }
                  });
            }
            break;
         case mission_explorer::ActionKind::Move:
            move_pub_->publish(mission_explorer::to_move_command(action.direction));
            break;
         case mission_explorer::ActionKind::Done:
         case mission_explorer::ActionKind::Failed:
            break;   // do not publish anything to /robot/cmd_move — mission completed
      }

      status_pub_->publish(mission_explorer::to_student_status(action.kind));
   }

   mission_explorer::MapMemory map_;
   mission_explorer::DfsPlanner planner_;

   rclcpp::Subscription<underground_world::msg::LocalScan>::SharedPtr scan_sub_;
   rclcpp::Publisher<underground_world::msg::MoveCommand>::SharedPtr move_pub_;
   rclcpp::Publisher<underground_world::msg::StudentStatus>::SharedPtr status_pub_;
   rclcpp::Client<underground_world::srv::PayloadTrigger>::SharedPtr trigger_client_;
};

int main(int argc, char** argv)
{
   rclcpp::init(argc, argv);
   rclcpp::spin(std::make_shared<MissionExplorerNode>());
   rclcpp::shutdown();
   return 0;
}
