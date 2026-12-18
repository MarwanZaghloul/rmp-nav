// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rmp_wavemap_node/wavemap_node.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rmp_wavemap_node::WavemapNode>(rclcpp::NodeOptions{});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
