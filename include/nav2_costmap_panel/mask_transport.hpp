#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <QObject>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav2_msgs/msg/costmap_filter_info.hpp>
#include <nav2_msgs/srv/load_map.hpp>
#include <nav2_msgs/srv/save_map.hpp>

namespace nav2_costmap_panel
{

// ROS callbacks write only to an inbox; Qt's timer drains it on the GUI thread.
// Publishers live with the panel so closing an editor does not lose DDS history.
class MaskTransport : public QObject
{
  Q_OBJECT
public:
  explicit MaskTransport(rclcpp::Node::SharedPtr node, QObject * parent = nullptr);
  void subscribeMask(const std::string & topic, bool reference = false);
  void subscribeInfo(const std::string & topic);
  void subscribeBackground(const std::string & topic);
  void disconnectEditor();
  void publish(const std::string & topic, nav_msgs::msg::OccupancyGrid grid, bool allow_other_publishers);
  void reloadServer(const std::string & topic, const std::string & service, const std::string & path,
    const nav_msgs::msg::OccupancyGrid & expected);
  void saveAndReload(const std::string & topic, const std::string & saver,
    const std::string & loader, const std::string & path,
    const nav_msgs::msg::OccupancyGrid & expected);
  std::vector<std::string> saverServices() const;
  std::string sourceService(const std::string & topic) const;
  std::size_t externalPublisherCount(const std::string & topic) const;
  bool busy() const {return busy_;}

Q_SIGNALS:
  void backgroundReceived(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid);
  void maskReceived(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid, bool reference);
  void infoReceived(QString topic, int type, double base, double multiplier);
  void status(QString text);
  void operationFinished(bool success, QString message,
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid);

private:
  struct Inbox
  {
    std::mutex mutex;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr mask;
    bool reference{false};
    bool has_info{false};
    std::string mask_topic;
    int type{0};
    double base{0};
    double multiplier{1};
  };
  void drain();
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<Inbox> mask_inbox_;
  std::shared_ptr<Inbox> info_inbox_;
  std::shared_ptr<Inbox> background_inbox_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr background_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr mask_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr volatile_subscription_;
  std::map<std::string, rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr> publishers_;
  rclcpp::Subscription<nav2_msgs::msg::CostmapFilterInfo>::SharedPtr info_subscription_;
  bool busy_{false};
};
}  // namespace nav2_costmap_panel
