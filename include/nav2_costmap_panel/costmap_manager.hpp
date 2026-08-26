#pragma once

#include <map>
#include <memory>
#include <string>

#include <QObject>
#include <rclcpp/client.hpp>
#include <rclcpp/node.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "nav2_costmap_panel/parameter_manager.hpp"
#include "nav2_costmap_panel/types.hpp"

namespace nav2_costmap_panel
{

class CostmapManager : public QObject
{
  Q_OBJECT

public:
  explicit CostmapManager(rclcpp::Node::SharedPtr node, QObject * parent = nullptr);
  static std::string normalizeNamespace(const std::string & input);
  static std::string costmapNode(const std::string & robot_namespace, const std::string & kind);
  void refresh(const std::string & robot_namespace);
  void reloadCostmap(const std::string & node_name);
  void setEnabled(
    const std::string & node_name, const std::string & plugin_name, bool enabled,
    bool is_filter);
  ParameterManager * parameters() const {return parameters_.get();}
  const CostmapInfo & local() const {return local_;}
  const CostmapInfo & global() const {return global_;}
  bool discoveryComplete() const {return pending_requests_ == 0;}

Q_SIGNALS:
  void costmapsChanged();
  void operationFailed(QString message);

private:
  void loadOne(const std::string & node_name, bool local);
  void receiveOne(bool local, std::vector<ParameterInfo> values, const std::string & error);
  void updateModified(CostmapInfo & info);

  std::unique_ptr<ParameterManager> parameters_;
  rclcpp::Node::SharedPtr node_;
  CostmapInfo local_;
  CostmapInfo global_;
  std::map<std::string, std::map<std::string, rclcpp::Parameter>> snapshots_;
  std::map<std::string, rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr> filter_clients_;
  std::map<std::string, bool> filter_runtime_states_;
  int pending_requests_{0};
  std::uint64_t refresh_generation_{0};
};

}  // namespace nav2_costmap_panel
