#include "nav2_costmap_panel/mask_transport.hpp"
#include <atomic>

#include <chrono>
#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

#include <QTimer>

#include "nav2_costmap_panel/mask_model.hpp"

namespace nav2_costmap_panel
{
std::vector<std::string> MaskTransport::saverServices() const
{
  std::vector<std::string> result;
  for (const auto & service : node_->get_service_names_and_types()) {
    if (std::find(service.second.begin(), service.second.end(), "nav2_msgs/srv/SaveMap") != service.second.end()) {
      result.push_back(service.first);
    }
  }
  return result;
}

void MaskTransport::saveAndReload(const std::string & topic, const std::string & saver,
  const std::string & loader, const std::string & path,
  const nav_msgs::msg::OccupancyGrid & expected)
{
  if (busy_) {return;}
  try {
    MaskModel::validate(expected);
    if (path.size() <= 5 || path.front() != '/' || path.substr(path.size() - 5) != ".yaml") {
      throw std::runtime_error("MapSaver requires an absolute server-side .yaml path");
    }
    if (std::abs(expected.info.origin.orientation.z) > 1e-6 || std::abs(expected.info.origin.position.z) > 1e-6) {
      throw std::runtime_error("Nav2 masks must have an axis-aligned planar origin");
    }
    using Service = nav2_msgs::srv::SaveMap;
    struct Operation {
      rclcpp::Client<Service>::SharedPtr client;
      rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher;
      std::shared_future<Service::Response::SharedPtr> future;
      std::int64_t request_id{0};
      bool sent{false};
    };
    auto operation = std::make_shared<Operation>();
    operation->client = node_->create_client<Service>(saver);
    static std::atomic<std::uint64_t> sequence{0};
    const auto upload_topic = std::string(node_->get_fully_qualified_name()) +
      "/mask_save_upload_" + std::to_string(++sequence);
    operation->publisher = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
      upload_topic, rclcpp::QoS(1).reliable().transient_local());
    busy_ = true;
    auto * timer = new QTimer(this); timer->setInterval(100);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    connect(timer, &QTimer::timeout, this,
      [this, timer, operation, deadline, expected, upload_topic, topic, loader, path]() {
        try {
          if (std::chrono::steady_clock::now() >= deadline) {
            if (operation->sent) {operation->client->remove_pending_request(operation->request_id);}
            throw std::runtime_error("Timed out waiting for MapSaver; a sent request may still finish writing files. Edits remain staged.");
          }
          auto grid = expected; grid.header.stamp = node_->now(); operation->publisher->publish(grid);
          if (!operation->sent) {
            if (!operation->client->service_is_ready()) {return;}
            auto request = std::make_shared<Service::Request>();
            request->map_topic = upload_topic; request->map_url = path.substr(0, path.size() - 5);
            request->image_format = "pgm"; request->map_mode = "raw";
            request->free_thresh = 0.25; request->occupied_thresh = 0.65;
            auto future = operation->client->async_send_request(request);
            operation->request_id = future.request_id; operation->future = future.share(); operation->sent = true;
            return;
          }
          if (operation->future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {return;}
          if (!operation->future.get()->result) {
            throw std::runtime_error("MapSaver failed. Check its filesystem permissions and logs; files may have been partially written.");
          }
          timer->stop(); timer->deleteLater(); busy_ = false;
          Q_EMIT status(tr("Mask saved by MapSaver. Reloading mask server; if reload fails, the saved files remain changed."));
          reloadServer(topic, loader, path, expected);
        } catch (const std::exception & error) {
          timer->stop(); timer->deleteLater(); busy_ = false;
          Q_EMIT operationFinished(false, QString::fromUtf8(error.what()), nullptr);
        }
      });
    timer->start();
  } catch (const std::exception & error) {Q_EMIT operationFinished(false, QString::fromUtf8(error.what()), nullptr);}
}
MaskTransport::MaskTransport(rclcpp::Node::SharedPtr node, QObject * parent)
: QObject(parent), node_(std::move(node))
{
  auto * timer = new QTimer(this);
  timer->setInterval(50);
  connect(timer, &QTimer::timeout, this, &MaskTransport::drain);
  timer->start();
}

void MaskTransport::disconnectEditor()
{
  background_subscription_.reset(); background_inbox_.reset();
  mask_subscription_.reset(); volatile_subscription_.reset();
  mask_inbox_.reset(); info_inbox_.reset();
  info_subscription_.reset();
}

void MaskTransport::subscribeMask(const std::string & topic, bool reference)
{
  try {
    auto inbox = std::make_shared<Inbox>(); inbox->reference = reference;
    auto callback = [inbox](nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
        std::lock_guard<std::mutex> guard(inbox->mutex); inbox->mask = std::move(grid);
      };
    // Durable subscription receives Nav2's retained mask. A volatile best-effort
    // subscription also accepts custom mask sources with weaker QoS.
    auto durable = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      topic, rclcpp::QoS(1).reliable().transient_local(), callback);
    auto volatile_sub = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      topic, rclcpp::QoS(1).best_effort().durability_volatile(), callback);
    mask_subscription_ = std::move(durable); volatile_subscription_ = std::move(volatile_sub);
    mask_inbox_ = std::move(inbox);
    Q_EMIT status(tr("Waiting for mask on %1...").arg(QString::fromStdString(topic)));
  } catch (const std::exception & error) {Q_EMIT status(QString::fromUtf8(error.what()));}
}

void MaskTransport::subscribeInfo(const std::string & topic)
{
  try {
    auto inbox = std::make_shared<Inbox>();
    info_subscription_ = node_->create_subscription<nav2_msgs::msg::CostmapFilterInfo>(
      topic, rclcpp::QoS(1).reliable().transient_local(),
      [inbox](nav2_msgs::msg::CostmapFilterInfo::ConstSharedPtr info) {
        std::lock_guard<std::mutex> guard(inbox->mutex);
        inbox->has_info = true; inbox->mask_topic = info->filter_mask_topic;
        inbox->type = info->type; inbox->base = info->base; inbox->multiplier = info->multiplier;
      });
    info_inbox_ = std::move(inbox);
    Q_EMIT status(tr("Waiting for filter information on %1...").arg(QString::fromStdString(topic)));
  } catch (const std::exception & error) {Q_EMIT status(QString::fromUtf8(error.what()));}
}

void MaskTransport::drain()
{
  if (background_inbox_) {
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
    {std::lock_guard<std::mutex> guard(background_inbox_->mutex); grid.swap(background_inbox_->mask);}
    if (grid) {Q_EMIT backgroundReceived(std::move(grid));}
  }
  if (info_inbox_) {
    std::string topic; int type = 0; double base = 0, multiplier = 1; bool ready = false;
    {
      std::lock_guard<std::mutex> guard(info_inbox_->mutex);
      ready = info_inbox_->has_info; info_inbox_->has_info = false;
      topic = info_inbox_->mask_topic; type = info_inbox_->type;
      base = info_inbox_->base; multiplier = info_inbox_->multiplier;
    }
    if (ready) {Q_EMIT infoReceived(QString::fromStdString(topic), type, base, multiplier);}
  }
  if (mask_inbox_) {
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
    {
      std::lock_guard<std::mutex> guard(mask_inbox_->mutex);
      grid.swap(mask_inbox_->mask);
    }
    if (grid) {Q_EMIT maskReceived(std::move(grid), mask_inbox_->reference);}
  }
}

void MaskTransport::subscribeBackground(const std::string & topic)
{
  auto inbox = std::make_shared<Inbox>();
  background_subscription_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    topic, rclcpp::QoS(1).reliable().transient_local(),
    [inbox](nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
      std::lock_guard<std::mutex> guard(inbox->mutex); inbox->mask = std::move(grid);
    });
  background_inbox_ = std::move(inbox);
}

std::size_t MaskTransport::externalPublisherCount(const std::string & topic) const
{
  std::size_t count = 0;
  const auto mine = publishers_.find(topic);
  for (const auto & endpoint : node_->get_publishers_info_by_topic(topic)) {
    const auto & gid = endpoint.endpoint_gid();
    if (mine != publishers_.end() && std::equal(gid.begin(), gid.end(), mine->second->get_gid().data)) {continue;}
    ++count;
  }
  return count;
}

std::string MaskTransport::sourceService(const std::string & topic) const
{
  std::set<std::string> services;
  const auto available = node_->get_service_names_and_types();
  for (const auto & endpoint : node_->get_publishers_info_by_topic(topic)) {
    if (endpoint.node_name() == node_->get_name() && endpoint.node_namespace() == node_->get_namespace()) {continue;}
    const auto service = (endpoint.node_namespace() == "/" ? std::string{} : endpoint.node_namespace()) +
      "/" + endpoint.node_name() + "/load_map";
    const auto it = available.find(service);
    if (it != available.end() && std::find(it->second.begin(), it->second.end(), "nav2_msgs/srv/LoadMap") != it->second.end()) {
      services.insert(service);
    }
  }
  return services.size() == 1 ? *services.begin() : std::string{};
}

void MaskTransport::publish(const std::string & topic, nav_msgs::msg::OccupancyGrid grid, bool allow)
{
  try {
    MaskModel::validate(grid);
    if (!allow && externalPublisherCount(topic)) {
      throw std::runtime_error("Another node publishes this mask. Use its load_map service, or explicitly allow a session override.");
    }
    if (std::abs(grid.info.origin.orientation.z) > 1e-6) {
      throw std::runtime_error("Nav2 filter masks need an axis-aligned origin; rotated masks cannot be applied.");
    }
    auto & publisher = publishers_[topic];
    if (!publisher) {publisher = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(topic, rclcpp::QoS(1).reliable().transient_local());}
    grid.header.stamp = node_->now();
    publisher->publish(grid);
    Q_EMIT operationFinished(true,
      tr("Mask published. Nav2 consumption is not acknowledged; RViz retains this mask until the panel closes."),
      std::make_shared<nav_msgs::msg::OccupancyGrid>(std::move(grid)));
  } catch (const std::exception & error) {
    Q_EMIT operationFinished(false, QString::fromUtf8(error.what()), nullptr);
  }
}

void MaskTransport::reloadServer(const std::string & topic, const std::string & service, const std::string & path,
  const nav_msgs::msg::OccupancyGrid & expected)
{
  if (busy_) {return;}
  try {
    MaskModel::validate(expected);
    if (std::abs(expected.info.origin.orientation.z) > 1e-6) {
      throw std::runtime_error("Nav2 filter masks need an axis-aligned origin");
    }
    using Service = nav2_msgs::srv::LoadMap;
    auto client = node_->create_client<Service>(service);
    if (!client->service_is_ready()) {throw std::runtime_error("Mask server load_map service is unavailable");}
    auto request = std::make_shared<Service::Request>(); request->map_url = path;
    auto future = client->async_send_request(request);
    const auto id = future.request_id;
    auto shared = future.share();
    busy_ = true;
    auto * timer = new QTimer(this); timer->setInterval(50);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    connect(timer, &QTimer::timeout, this, [this, timer, client, shared, id, deadline, expected, topic]() {
      if (shared.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        if (std::chrono::steady_clock::now() < deadline) {return;}
        client->remove_pending_request(id); timer->stop(); timer->deleteLater(); busy_ = false;
        Q_EMIT operationFinished(false, tr("Timed out waiting for the mask server."), nullptr); return;
      }
      timer->stop(); timer->deleteLater(); busy_ = false;
      try {
        auto response = shared.get();
        if (response->result != Service::Response::RESULT_SUCCESS) {
          throw std::runtime_error("Mask server rejected the map (result " + std::to_string(response->result) +
            "). Check that the YAML and image paths exist inside the navigation container.");
        }
        if (response->map.data != expected.data || !MaskModel::sameGeometry(response->map, expected))
        {throw std::runtime_error("The server loaded different mask cells, geometry, or frame; edits remain staged.");}
        // A successful server handoff supersedes this panel's session publisher.
        publishers_.erase(topic);
        Q_EMIT operationFinished(true, tr("Mask server loaded and published the edited mask."),
          std::make_shared<nav_msgs::msg::OccupancyGrid>(std::move(response->map)));
      } catch (const std::exception & error) {
        Q_EMIT operationFinished(false, QString::fromUtf8(error.what()), nullptr);
      }
    });
    timer->start();
  } catch (const std::exception & error) {Q_EMIT operationFinished(false, QString::fromUtf8(error.what()), nullptr);}
}
}  // namespace nav2_costmap_panel
