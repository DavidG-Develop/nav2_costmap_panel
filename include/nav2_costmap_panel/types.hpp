#pragma once

#include <map>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/parameter.hpp>

namespace nav2_costmap_panel
{

enum class ParameterMutability
{
  kUnknown,
  kInitializationOnly
};

struct ParameterInfo
{
  std::string name;
  rclcpp::Parameter value;
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  ParameterMutability mutability{ParameterMutability::kUnknown};
};

struct CostmapPluginInfo
{
  std::string name;
  std::string type;
  bool enabled{false};
  bool has_enabled_parameter{false};
  bool is_filter{false};
  bool modified{false};
};

struct CostmapInfo
{
  std::string node_name;
  bool available{false};
  std::string error;
  std::vector<CostmapPluginInfo> plugins;
  std::vector<CostmapPluginInfo> filters;
  std::map<std::string, rclcpp::Parameter> parameters;
};

}  // namespace nav2_costmap_panel
