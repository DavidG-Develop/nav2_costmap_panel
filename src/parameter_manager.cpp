#include "nav2_costmap_panel/parameter_manager.hpp"

#include <algorithm>
#include <iterator>
#include <utility>

#include <QMetaObject>
#include <QPointer>
#include <QString>
#include <rclcpp/qos.hpp>

namespace nav2_costmap_panel
{
void ParameterManager::loadNamed(const std::string & node_name,
  const std::vector<std::string> & names, LoadCallback callback)
{
  loadListed(node_name, names, std::move(callback));
}

ParameterManager::ParameterManager(rclcpp::Node::SharedPtr node, QObject * parent)
: QObject(parent), node_(std::move(node))
{
  event_subscription_ = node_->create_subscription<rcl_interfaces::msg::ParameterEvent>(
    "/parameter_events", rclcpp::ParameterEventsQoS(),
    [this](const rcl_interfaces::msg::ParameterEvent::SharedPtr event) {
      auto publish = [this, &event](const auto & values) {
          for (const auto & value : values) {
            const QString node = QString::fromStdString(event->node);
            const QString name = QString::fromStdString(value.name);
            QMetaObject::invokeMethod(
              this, [this, node, name]() {Q_EMIT parameterChanged(node, name);},
              Qt::QueuedConnection);
          }
        };
      publish(event->new_parameters);
      publish(event->changed_parameters);
      publish(event->deleted_parameters);
    });
}

void ParameterManager::listParameters(
  const std::string & node_name, const std::string & prefix,
  std::function<void(std::vector<std::string>, const std::string &)> callback)
{
  using Service = rcl_interfaces::srv::ListParameters;
  auto client = node_->create_client<Service>(node_name + "/list_parameters");
  if (!client->service_is_ready()) {
    callback({}, "ListParameters service is unavailable for " + node_name);
    return;
  }
  auto request = std::make_shared<Service::Request>();
  if (!prefix.empty()) {request->prefixes = {prefix};}
  request->depth = 0;
  client->async_send_request(
    request,
    [client, callback = std::move(callback)](
      rclcpp::Client<Service>::SharedFuture future) {
      try {
        callback(future.get()->result.names, {});
      } catch (const std::exception & error) {
        callback({}, error.what());
      }
    });
}

void ParameterManager::getParameters(
  const std::string & node_name, const std::vector<std::string> & names,
  GetCallback callback)
{
  using Service = rcl_interfaces::srv::GetParameters;
  auto client = node_->create_client<Service>(node_name + "/get_parameters");
  if (!client->service_is_ready()) {
    callback({}, "GetParameters service is unavailable for " + node_name);
    return;
  }
  auto request = std::make_shared<Service::Request>();
  request->names = names;
  client->async_send_request(
    request,
    [client, names, callback = std::move(callback)](
      rclcpp::Client<Service>::SharedFuture future) {
      try {
        const auto response = future.get();
        if (response->values.size() != names.size()) {
          callback({}, "GetParameters returned an unexpected number of values");
          return;
        }
        std::vector<rclcpp::Parameter> values;
        values.reserve(names.size());
        for (std::size_t i = 0; i < names.size(); ++i) {
          values.emplace_back(names[i], rclcpp::ParameterValue(response->values[i]));
        }
        callback(std::move(values), {});
      } catch (const std::exception & error) {
        callback({}, error.what());
      }
    });
}

void ParameterManager::describeParameters(
  const std::string & node_name, const std::vector<std::string> & names,
  std::function<void(
    std::vector<rcl_interfaces::msg::ParameterDescriptor>, const std::string &)> callback)
{
  using Service = rcl_interfaces::srv::DescribeParameters;
  auto client = node_->create_client<Service>(node_name + "/describe_parameters");
  if (!client->service_is_ready()) {
    callback({}, "DescribeParameters service is unavailable for " + node_name);
    return;
  }
  auto request = std::make_shared<Service::Request>();
  request->names = names;
  client->async_send_request(
    request,
    [client, names, callback = std::move(callback)](
      rclcpp::Client<Service>::SharedFuture future) {
      try {
        auto descriptors = future.get()->descriptors;
        if (descriptors.size() != names.size()) {
          callback({}, "DescribeParameters returned an unexpected number of descriptors");
          return;
        }
        callback(std::move(descriptors), {});
      } catch (const std::exception & error) {
        callback({}, error.what());
      }
    });
}

void ParameterManager::getParametersBatched(
  const std::string & node_name, std::vector<std::string> names, std::size_t offset,
  std::vector<rclcpp::Parameter> values, GetCallback callback)
{
  constexpr std::size_t batch_size = 12;
  if (offset >= names.size()) {callback(std::move(values), {}); return;}
  const std::size_t count = std::min(batch_size, names.size() - offset);
  const std::vector<std::string> batch(names.begin() + offset, names.begin() + offset + count);
  QPointer<ParameterManager> self(this);
  getParameters(
    node_name, batch,
    [self, node_name, names = std::move(names), offset, count, values = std::move(values),
      callback = std::move(callback)](
      std::vector<rclcpp::Parameter> batch_values, const std::string & error) mutable {
      if (!self) {return;}
      if (!error.empty()) {callback({}, error); return;}
      values.insert(
        values.end(), std::make_move_iterator(batch_values.begin()),
        std::make_move_iterator(batch_values.end()));
      self->getParametersBatched(
        node_name, std::move(names), offset + count, std::move(values), std::move(callback));
    });
}

void ParameterManager::describeParametersBatched(
  const std::string & node_name, std::vector<std::string> names, std::size_t offset,
  std::vector<rcl_interfaces::msg::ParameterDescriptor> descriptors,
  std::function<void(
    std::vector<rcl_interfaces::msg::ParameterDescriptor>, const std::string &)> callback)
{
  constexpr std::size_t batch_size = 8;
  if (offset >= names.size()) {callback(std::move(descriptors), {}); return;}
  const std::size_t count = std::min(batch_size, names.size() - offset);
  const std::vector<std::string> batch(names.begin() + offset, names.begin() + offset + count);
  QPointer<ParameterManager> self(this);
  describeParameters(
    node_name, batch,
    [self, node_name, names = std::move(names), offset, count,
      descriptors = std::move(descriptors), callback = std::move(callback)](
      std::vector<rcl_interfaces::msg::ParameterDescriptor> batch_descriptors,
      const std::string & error) mutable {
      if (!self) {return;}
      if (!error.empty()) {callback({}, error); return;}
      descriptors.insert(
        descriptors.end(), std::make_move_iterator(batch_descriptors.begin()),
        std::make_move_iterator(batch_descriptors.end()));
      self->describeParametersBatched(
        node_name, std::move(names), offset + count, std::move(descriptors),
        std::move(callback));
    });
}

void ParameterManager::loadPrefix(
  const std::string & node_name, const std::string & prefix, LoadCallback callback)
{
  QPointer<ParameterManager> self(this);
  RCLCPP_INFO(
    node_->get_logger(), "Listing parameters for plugin '%s' on '%s'",
    prefix.c_str(), node_name.c_str());
  listParameters(
    node_name, prefix,
    [self, node_name, callback = std::move(callback)](
      std::vector<std::string> names, const std::string & error) mutable {
      if (!self) {return;}
      if (!error.empty()) {callback({}, error); return;}
      self->loadListed(node_name, names, std::move(callback));
    });
}

void ParameterManager::loadCostmap(const std::string & node_name, LoadCallback callback)
{
  RCLCPP_INFO(node_->get_logger(), "Discovering plugins and filters for '%s'", node_name.c_str());
  QPointer<ParameterManager> self(this);
  const std::vector<std::string> list_names{"plugins", "filters"};
  getParameters(
    node_name, list_names,
    [self, node_name, list_names, callback = std::move(callback)](
      std::vector<rclcpp::Parameter> lists, const std::string & get_error) mutable {
      if (!self) {return;}
      try {
        if (!get_error.empty()) {callback({}, get_error); return;}
        if (lists.size() != list_names.size()) {
          callback({}, "GetParameters returned an unexpected number of plugin lists");
          return;
        }

        std::vector<ParameterInfo> output;
        output.reserve(2);
        std::vector<std::string> detail_names;
        for (std::size_t i = 0; i < lists.size(); ++i) {
          rcl_interfaces::msg::ParameterDescriptor descriptor;
          output.push_back({list_names[i], lists[i], std::move(descriptor)});
          if (lists[i].get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {continue;}
          for (const auto & instance : lists[i].as_string_array()) {
            detail_names.push_back(instance + ".plugin");
            detail_names.push_back(instance + ".enabled");
          }
        }

        if (detail_names.empty()) {
          callback(std::move(output), {});
          return;
        }
        // This request contains only two small values per configured instance.
        self->getParameters(
          node_name, detail_names,
          [detail_names, output = std::move(output), callback = std::move(callback)](
            std::vector<rclcpp::Parameter> details, const std::string & detail_error) mutable {
            try {
              if (!detail_error.empty()) {callback({}, detail_error); return;}
              if (details.size() != detail_names.size()) {
                callback({}, "GetParameters returned an unexpected number of plugin details");
                return;
              }
              output.reserve(output.size() + details.size());
              for (std::size_t i = 0; i < details.size(); ++i) {
                rcl_interfaces::msg::ParameterDescriptor descriptor;
                output.push_back({detail_names[i], details[i], std::move(descriptor)});
              }
              callback(std::move(output), {});
            } catch (const std::exception & error) {
              callback({}, error.what());
            }
          });
      } catch (const std::exception & error) {
        callback({}, error.what());
      }
    });
}

void ParameterManager::loadListed(
  const std::string & node_name, const std::vector<std::string> & names,
  LoadCallback callback)
{
  if (names.empty()) {
    callback({}, {});
    return;
  }
  QPointer<ParameterManager> self(this);
  RCLCPP_INFO(
    node_->get_logger(), "Loading %zu parameters for plugin on '%s'",
    names.size(), node_name.c_str());
  getParametersBatched(
    node_name, names, 0, {},
    [self, node_name, names, callback = std::move(callback)](
      std::vector<rclcpp::Parameter> values, const std::string & value_error) mutable {
      if (!self) {return;}
      if (!value_error.empty()) {callback({}, value_error); return;}
      RCLCPP_INFO(
        self->node_->get_logger(), "Loaded plugin values; requesting descriptors in batches");
      self->describeParametersBatched(
        node_name, names, 0, {},
        [names, values = std::move(values), callback = std::move(callback)](
          std::vector<rcl_interfaces::msg::ParameterDescriptor> descriptors,
          const std::string & descriptor_error) mutable {
          if (!descriptor_error.empty()) {callback({}, descriptor_error); return;}
          std::vector<ParameterInfo> output;
          output.reserve(names.size());
          for (std::size_t i = 0; i < names.size(); ++i) {
            output.push_back({names[i], values[i], descriptors[i]});
          }
          callback(std::move(output), {});
        });
    });
}

void ParameterManager::setAtomically(
  const std::string & node_name, const std::vector<rclcpp::Parameter> & parameters,
  SetCallback callback)
{
  // Rolling/Nav2 combinations have been observed to process an atomic request
  // without delivering its rejection response to an in-process RViz client.
  // SetParameters returns one result per parameter, allowing the editor to
  // identify and disable precisely the parameters rejected as non-dynamic.
  using Service = rcl_interfaces::srv::SetParameters;
  auto client = node_->create_client<Service>(node_name + "/set_parameters");
  if (!client->service_is_ready()) {
    callback(false, "SetParameters service is unavailable for " + node_name);
    return;
  }
  auto request = std::make_shared<Service::Request>();
  request->parameters.reserve(parameters.size());
  for (const auto & parameter : parameters) {
    request->parameters.push_back(parameter.to_parameter_msg());
  }
  QPointer<ParameterManager> self(this);
  client->async_send_request(
    request,
    [self, client, node_name, parameters, callback = std::move(callback)](
      rclcpp::Client<Service>::SharedFuture future) {
      try {
        const auto results = future.get()->results;
        if (results.size() != parameters.size()) {
          callback(false, "SetParameters returned an unexpected number of results");
          return;
        }
        bool successful = true;
        std::string reasons;
        for (std::size_t i = 0; i < results.size(); ++i) {
          if (results[i].successful) {continue;}
          successful = false;
          if (!reasons.empty()) {reasons += "\n";}
          reasons += parameters[i].get_name() + ": ";
          reasons += results[i].reason.empty() ? "parameter update rejected" : results[i].reason;
        }
        if (!successful) {
          callback(false, reasons);
          return;
        }
        if (!self) {return;}
        std::vector<std::string> names;
        names.reserve(parameters.size());
        for (const auto & parameter : parameters) {names.push_back(parameter.get_name());}
        self->getParameters(
          node_name, names,
          [parameters, callback = std::move(callback)](
            std::vector<rclcpp::Parameter> actual, const std::string & read_error) {
            if (!read_error.empty()) {
              callback(false, "Update result could not be verified: " + read_error);
              return;
            }
            std::string mismatches;
            for (std::size_t i = 0; i < parameters.size(); ++i) {
              if (actual[i] == parameters[i]) {continue;}
              if (!mismatches.empty()) {mismatches += "\n";}
              mismatches += parameters[i].get_name() +
                ": requested value was not accepted by the running node";
            }
            callback(mismatches.empty(), mismatches);
          });
      } catch (const std::exception & error) {
        callback(false, error.what());
      }
    });
}

}  // namespace nav2_costmap_panel
