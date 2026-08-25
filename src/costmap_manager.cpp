#include "nav2_costmap_panel/costmap_manager.hpp"

#include <algorithm>
#include <utility>

#include <QMetaObject>
#include <QPointer>
#include <QString>
#include <QTimer>
#include <rclcpp/expand_topic_or_service_name.hpp>

namespace nav2_costmap_panel
{

CostmapManager::CostmapManager(rclcpp::Node::SharedPtr node, QObject * parent)
: QObject(parent), parameters_(std::make_unique<ParameterManager>(node, this)), node_(std::move(node))
{
  connect(
    parameters_.get(), &ParameterManager::parameterChanged, this,
    [this](const QString & node, const QString &) {
      const auto name = node.toStdString();
      if (name == local_.node_name || name == global_.node_name) {
        loadOne(name, name == local_.node_name);
      }
    });
}

std::string CostmapManager::normalizeNamespace(const std::string & input)
{
  std::string value = input;
  value.erase(std::remove_if(value.begin(), value.end(), ::isspace), value.end());
  if (value.empty() || value == "/") {return {};}
  if (value.front() != '/') {value.insert(value.begin(), '/');}
  while (value.size() > 1 && value.back() == '/') {value.pop_back();}
  return value;
}

std::string CostmapManager::costmapNode(
  const std::string & robot_namespace, const std::string & kind)
{
  const auto ns = normalizeNamespace(robot_namespace);
  return rclcpp::expand_topic_or_service_name(
    kind + "_costmap/" + kind + "_costmap", "nav2_costmap_panel", ns.empty() ? "/" : ns);
}

void CostmapManager::refresh(const std::string & robot_namespace)
{
  const auto generation = ++refresh_generation_;
  pending_requests_ = 2;
  local_ = CostmapInfo{};
  global_ = CostmapInfo{};
  try {
    local_.node_name = costmapNode(robot_namespace, "local");
    global_.node_name = costmapNode(robot_namespace, "global");
  } catch (const std::exception & error) {
    local_.error = error.what();
    global_.error = error.what();
    Q_EMIT operationFailed(QString::fromStdString(error.what()));
    Q_EMIT costmapsChanged();
    return;
  }
  loadOne(local_.node_name, true);
  loadOne(global_.node_name, false);
  RCLCPP_INFO(
    node_->get_logger(), "Costmap panel discovery started: local='%s', global='%s'",
    local_.node_name.c_str(), global_.node_name.c_str());
  QTimer::singleShot(10000, this, [this, generation]() {
    if (generation != refresh_generation_ || pending_requests_ == 0) {return;}
    const std::string message =
      "Timed out waiting for costmap parameter service responses. See RViz terminal logs.";
    if (!local_.available && local_.error.empty()) {local_.error = message;}
    if (!global_.available && global_.error.empty()) {global_.error = message;}
    pending_requests_ = 0;
    RCLCPP_ERROR(node_->get_logger(), "%s", message.c_str());
    Q_EMIT costmapsChanged();
  });
}

void CostmapManager::loadOne(const std::string & node_name, bool local)
{
  QPointer<CostmapManager> self(this);
  parameters_->loadCostmap(
    node_name, [self, local](std::vector<ParameterInfo> values, const std::string & error) {
      if (!self) {return;}
      QMetaObject::invokeMethod(
        self, [self, local, values = std::move(values), error]() mutable {
          if (self) {self->receiveOne(local, std::move(values), error);}
        }, Qt::QueuedConnection);
    });
}

void CostmapManager::receiveOne(
  bool local, std::vector<ParameterInfo> values, const std::string & error)
{
  auto & info = local ? local_ : global_;
  if (pending_requests_ > 0) {--pending_requests_;}
  RCLCPP_INFO(
    node_->get_logger(), "Costmap panel received %zu parameters from '%s'%s%s",
    values.size(), info.node_name.c_str(), error.empty() ? "" : ": ", error.c_str());
  info.available = error.empty();
  info.error = error;
  info.parameters.clear();
  info.plugins.clear();
  info.filters.clear();
  for (auto & value : values) {info.parameters.emplace(value.name, std::move(value.value));}

  auto populate = [this, &info](const std::string & list_name, bool filter) {
      const auto list = info.parameters.find(list_name);
      if (list == info.parameters.end() ||
        list->second.get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
      {
        return;
      }
      auto & destination = filter ? info.filters : info.plugins;
      for (const auto & name : list->second.as_string_array()) {
        CostmapPluginInfo plugin;
        plugin.name = name;
        plugin.is_filter = filter;
        const auto type = info.parameters.find(name + ".plugin");
        if (type != info.parameters.end() &&
          type->second.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
        {
          plugin.type = type->second.as_string();
        }
        const auto enabled = info.parameters.find(name + ".enabled");
        if (enabled != info.parameters.end() &&
          enabled->second.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
        {
          plugin.has_enabled_parameter = true;
          plugin.enabled = enabled->second.as_bool();
        }
        if (filter) {
          const auto runtime = filter_runtime_states_.find(info.node_name + "/" + name);
          if (runtime != filter_runtime_states_.end()) {plugin.enabled = runtime->second;}
        }
        destination.push_back(std::move(plugin));
      }
    };
  populate("plugins", false);
  populate("filters", true);
  if (info.available && snapshots_.find(info.node_name) == snapshots_.end()) {
    snapshots_[info.node_name] = info.parameters;
  }
  updateModified(info);
  Q_EMIT costmapsChanged();
}

void CostmapManager::updateModified(CostmapInfo & info)
{
  const auto snapshot = snapshots_.find(info.node_name);
  if (snapshot == snapshots_.end()) {return;}
  auto mark = [&](auto & plugins) {
      for (auto & plugin : plugins) {
        const std::string prefix = plugin.name + ".";
        plugin.modified = std::any_of(
          info.parameters.begin(), info.parameters.end(), [&](const auto & item) {
            if (item.first.rfind(prefix, 0) != 0) {return false;}
            const auto original = snapshot->second.find(item.first);
            return original == snapshot->second.end() || original->second != item.second;
          });
      }
    };
  mark(info.plugins);
  mark(info.filters);
}

void CostmapManager::setEnabled(
  const std::string & node_name, const std::string & plugin_name, bool enabled,
  bool is_filter)
{
  QPointer<CostmapManager> self(this);
  auto completed =
    [self, node_name](bool success, const std::string & reason) {
      if (!self) {return;}
      QMetaObject::invokeMethod(
        self, [self, node_name, success, reason]() {
          if (!self) {return;}
          if (!success) {Q_EMIT self->operationFailed(QString::fromStdString(reason));}
          self->loadOne(node_name, node_name == self->local_.node_name);
        }, Qt::QueuedConnection);
    };
  if (is_filter) {
    const auto separator = node_name.find_last_of('/');
    const std::string node_namespace = separator == 0 ? "/" : node_name.substr(0, separator);
    const std::string node_base_name = node_name.substr(separator + 1);
    std::string service_name;
    try {
      service_name = rclcpp::expand_topic_or_service_name(
        plugin_name + "/toggle_filter", node_base_name, node_namespace, true);
    } catch (const std::exception & error) {
      completed(false, error.what());
      return;
    }

    auto & client = filter_clients_[service_name];
    if (!client) {client = node_->create_client<std_srvs::srv::SetBool>(service_name);}
    if (!client->service_is_ready()) {
      const std::string reason = "Filter toggle service is unavailable: " + service_name;
      RCLCPP_ERROR(node_->get_logger(), "%s", reason.c_str());
      completed(false, reason);
      return;
    }
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = enabled;
    const std::string state_key = node_name + "/" + plugin_name;
    RCLCPP_INFO(
      node_->get_logger(), "Calling filter toggle service '%s' with enabled=%s",
      service_name.c_str(), enabled ? "true" : "false");
    client->async_send_request(
      request,
      [self, completed = std::move(completed), state_key, enabled, service_name](
        rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future)
      {
        try {
          const auto response = future.get();
          if (self && response->success) {
            QMetaObject::invokeMethod(
              self, [self, state_key, enabled]() {
                if (self) {self->filter_runtime_states_[state_key] = enabled;}
              }, Qt::QueuedConnection);
          }
          completed(response->success, response->message);
        } catch (const std::exception & error) {
          if (self) {
            RCLCPP_ERROR(
              self->node_->get_logger(), "Filter toggle service '%s' failed: %s",
              service_name.c_str(), error.what());
          }
          completed(false, error.what());
        }
      });
    return;
  }
  parameters_->setAtomically(
    node_name, {rclcpp::Parameter(plugin_name + ".enabled", enabled)},
    std::move(completed));
}

void CostmapManager::reloadCostmap(const std::string & node_name)
{
  loadOne(node_name, node_name == local_.node_name);
}

}  // namespace nav2_costmap_panel
