// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <chrono>
#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rmp_planner_ros/planner_server.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions planner_options;
  planner_options.use_intra_process_comms(false);

  auto planner = std::make_shared<rmp_planner_ros::RmpPlannerNode>(planner_options, "map");

  rclcpp::executors::MultiThreadedExecutor planner_executor;
  planner_executor.add_node(planner);

  // Give TF and subscriptions a moment to connect before planning starts.
  rclcpp::sleep_for(std::chrono::milliseconds(500));
  planner->startPlanningAsync();

  std::thread planner_thread([&planner_executor]()
                             { planner_executor.spin(); });

  rclcpp::on_shutdown([]
                      { RCLCPP_INFO(rclcpp::get_logger("rmp_planner_node"), "Shutting down."); });

  while (rclcpp::ok())
  {
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  planner->stopPlanningAsync();
  rclcpp::shutdown();
  planner_thread.join();

  return 0;
}
