#pragma once

#include <string>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace nav2_costmap_panel
{
nav_msgs::msg::OccupancyGrid readMask(const std::string & yaml_path, const std::string & frame);
// Raw PGM encoding preserves every -1..100 cell, unlike a trinary map export.
// Returns the absolute YAML path. Image filenames are versioned so an atomic
// YAML replacement never points an existing reader at a half-written image.
std::string writeMask(const nav_msgs::msg::OccupancyGrid & grid, const std::string & yaml_path);
}  // namespace nav2_costmap_panel
