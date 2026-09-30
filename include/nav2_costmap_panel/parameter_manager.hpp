#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <QObject>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/describe_parameters.hpp>
#include <rcl_interfaces/srv/list_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/node.hpp>

#include "nav2_costmap_panel/types.hpp"

namespace nav2_costmap_panel
{

class ParameterManager : public QObject
{
  Q_OBJECT

public:
  using LoadCallback = std::function<void(std::vector<ParameterInfo>, const std::string &)>;
  using SetCallback = std::function<void(bool, const std::string &)>;

  explicit ParameterManager(rclcpp::Node::SharedPtr node, QObject * parent = nullptr);
  void loadPrefix(const std::string & node_name, const std::string & prefix, LoadCallback callback);
  void loadCostmap(const std::string & node_name, LoadCallback callback);
  void loadNamed(const std::string & node_name, const std::vector<std::string> & names,
    LoadCallback callback);
  void setAtomically(
    const std::string & node_name, const std::vector<rclcpp::Parameter> & parameters,
    SetCallback callback);

Q_SIGNALS:
  void parameterChanged(QString node_name, QString parameter_name);

private:
  using GetCallback = std::function<void(std::vector<rclcpp::Parameter>, const std::string &)>;
  void getParameters(
    const std::string & node_name, const std::vector<std::string> & names,
    GetCallback callback);
  void listParameters(
    const std::string & node_name, const std::string & prefix,
    std::function<void(std::vector<std::string>, const std::string &)> callback);
  void describeParameters(
    const std::string & node_name, const std::vector<std::string> & names,
    std::function<void(
      std::vector<rcl_interfaces::msg::ParameterDescriptor>, const std::string &)> callback);
  void getParametersBatched(
    const std::string & node_name, std::vector<std::string> names, std::size_t offset,
    std::vector<rclcpp::Parameter> values, GetCallback callback);
  void describeParametersBatched(
    const std::string & node_name, std::vector<std::string> names, std::size_t offset,
    std::vector<rcl_interfaces::msg::ParameterDescriptor> descriptors,
    std::function<void(
      std::vector<rcl_interfaces::msg::ParameterDescriptor>, const std::string &)> callback);
  void loadListed(
    const std::string & node_name, const std::vector<std::string> & names,
    LoadCallback callback);
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr event_subscription_;
};

}  // namespace nav2_costmap_panel
