#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <thread>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QMouseEvent>
#include <QPushButton>
#include <QSpinBox>
#include <rclcpp/rclcpp.hpp>
#include "nav2_costmap_panel/mask_canvas.hpp"
#include "nav2_costmap_panel/mask_editor.hpp"
#include "nav2_costmap_panel/mask_transport.hpp"

namespace
{
void ensureApp()
{
  static int argc = 1;
  static char name[] = "mask_editor_test";
  static char * argv[] = {name, nullptr};
  static std::unique_ptr<QApplication> app;
  if (!QCoreApplication::instance()) {app = std::make_unique<QApplication>(argc, argv);}
}

bool waitFor(const std::function<bool()> & predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  do {
    QCoreApplication::processEvents();
    if (predicate()) {return true;}
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  } while (std::chrono::steady_clock::now() < deadline);
  return false;
}

nav_msgs::msg::OccupancyGrid map()
{
  nav_msgs::msg::OccupancyGrid result;
  result.header.frame_id = "map";
  result.info.width = 12; result.info.height = 10; result.info.resolution = 0.05;
  result.info.origin.orientation.w = 1; result.data.resize(120, 0);
  return result;
}

class MaskIntegration : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ensureApp();
    context_ = std::make_shared<rclcpp::Context>(); context_->init(0, nullptr);
    const auto options = rclcpp::NodeOptions().context(context_).use_global_arguments(false);
    node_ = std::make_shared<rclcpp::Node>("editor", "/mask_editor_test", options);
    peer_ = std::make_shared<rclcpp::Node>("source", "/mask_editor_test", options);
    rclcpp::ExecutorOptions executor_options; executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_); executor_->add_node(peer_);
    spin_ = std::thread([this]() {executor_->spin();});
  }
  void TearDown() override
  {
    if (executor_) {executor_->cancel();}
    if (spin_.joinable()) {spin_.join();}
    executor_.reset(); node_.reset(); peer_.reset();
    if (context_ && context_->is_valid()) {context_->shutdown("test complete");}
    context_.reset();
  }
  std::shared_ptr<rclcpp::Context> context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr peer_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_;
};

void clickCell(nav2_costmap_panel::MaskCanvas * canvas, double x, double y)
{
  const auto local = canvas->mapFromScene(QPointF(x, 10 - y));
  const QPointF global = canvas->viewport()->mapToGlobal(local);
  QMouseEvent down(QEvent::MouseButtonPress, QPointF(local), global,
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QApplication::sendEvent(canvas->viewport(), &down);
  QMouseEvent up(QEvent::MouseButtonRelease, QPointF(local), global,
    Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
  QApplication::sendEvent(canvas->viewport(), &up);
}
}  // namespace

TEST_F(MaskIntegration, RasterCanBeEditedThroughRealCanvasEventsAndPublished)
{
  const std::string topic = "/mask_editor_test/canvas_mask";
  auto source = peer_->create_publisher<nav_msgs::msg::OccupancyGrid>(topic, rclcpp::QoS(1).reliable().transient_local());
  source->publish(map());
  nav2_costmap_panel::MaskTransport transport(node_);
  nav2_costmap_panel::MaskEditor dialog(nullptr, node_, &transport, nullptr,
    "/global_costmap/global_costmap", {});
  dialog.show();
  dialog.findChild<QComboBox *>("maskTopic")->setEditText(QString::fromStdString(topic));
  dialog.findChild<QPushButton *>("loadMaskButton")->click();
  auto * status = dialog.findChild<QLabel *>("maskStatus");
  ASSERT_TRUE(waitFor([status]() {return status->text().startsWith("Loaded mask.");}));
  auto * canvas = dialog.findChild<nav2_costmap_panel::MaskCanvas *>("maskCanvas");
  // Paint an existing region using the same select/recolour path as a user.
  dialog.findChild<QComboBox *>("maskEditMode")->setCurrentIndex(1);
  clickCell(canvas, 1.5, 1.5);
  dialog.findChild<QSpinBox *>("maskCellValue")->setValue(42);
  dialog.findChild<QPushButton *>("paintSelectionButton")->click();
  dialog.findChild<QCheckBox *>("allowMaskOverride")->setChecked(true);
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr applied;
  QObject::connect(&transport, &nav2_costmap_panel::MaskTransport::operationFinished,
    [&applied](bool success, QString, nav_msgs::msg::OccupancyGrid::ConstSharedPtr mask) {if (success) {applied = std::move(mask);}});
  dialog.findChild<QPushButton *>("applyMaskButton")->click();
  ASSERT_TRUE(applied); EXPECT_EQ(std::count(applied->data.begin(), applied->data.end(), 42), 120);
  EXPECT_FALSE(dialog.modified());
  EXPECT_TRUE(dialog.isVisible());  // Apply must leave the editor open.
  // A vertex press without movement is not an unapplied geometric edit.
  dialog.findChild<QComboBox *>("maskEditMode")->setCurrentIndex(1);
  clickCell(canvas, 1.5, 1.5);
  EXPECT_FALSE(dialog.modified());
  dialog.close();  // No discard prompt may be displayed after successful Apply.
  EXPECT_FALSE(dialog.isVisible());
}

TEST_F(MaskIntegration, ExternalUpdatesDoNotDiscardStagedBrushEdits)
{
  const std::string topic = "/mask_editor_test/external_mask";
  auto source = peer_->create_publisher<nav_msgs::msg::OccupancyGrid>(topic, rclcpp::QoS(1).reliable().transient_local());
  source->publish(map());
  nav2_costmap_panel::MaskTransport transport(node_);
  nav2_costmap_panel::MaskEditor dialog(nullptr, node_, &transport, nullptr,
    "/global_costmap/global_costmap", {});
  dialog.show(); dialog.findChild<QComboBox *>("maskTopic")->setEditText(QString::fromStdString(topic));
  dialog.findChild<QPushButton *>("loadMaskButton")->click();
  auto * status = dialog.findChild<QLabel *>("maskStatus");
  ASSERT_TRUE(waitFor([status]() {return status->text().startsWith("Loaded mask.");}));
  dialog.findChild<QComboBox *>("maskEditMode")->setCurrentIndex(2);
  clickCell(dialog.findChild<nav2_costmap_panel::MaskCanvas *>("maskCanvas"), 5, 5);
  ASSERT_TRUE(dialog.modified());
  auto external = map(); external.data.back() = 50; source->publish(external);
  ASSERT_TRUE(waitFor([status]() {return status->text().startsWith("Mask changed externally.");}));
  EXPECT_TRUE(dialog.modified());
}

TEST_F(MaskIntegration, SessionPublisherRetainsMaskAfterEditorDisconnects)
{
  nav2_costmap_panel::MaskTransport transport(node_);
  const std::string topic = "/mask_editor_test/retained_mask";
  auto mask = map(); mask.data[7] = 75;
  transport.publish(topic, mask, false); transport.disconnectEditor();
  std::mutex mutex; nav_msgs::msg::OccupancyGrid::ConstSharedPtr received;
  auto subscription = peer_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    topic, rclcpp::QoS(1).reliable().transient_local(),
    [&mutex, &received](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
      std::lock_guard<std::mutex> guard(mutex); received = std::move(message);
    });
  ASSERT_TRUE(waitFor([&mutex, &received]() {std::lock_guard<std::mutex> guard(mutex); return static_cast<bool>(received);}));
  std::lock_guard<std::mutex> guard(mutex); EXPECT_EQ(received->data, mask.data);
}

TEST_F(MaskIntegration, ExistingPublisherRequiresExplicitOverride)
{
  const std::string topic = "/mask_editor_test/conflict_mask";
  auto source = peer_->create_publisher<nav_msgs::msg::OccupancyGrid>(topic, rclcpp::QoS(1).transient_local());
  nav2_costmap_panel::MaskTransport transport(node_);
  ASSERT_TRUE(waitFor([&transport, &topic]() {return transport.externalPublisherCount(topic) != 0;}));
  bool successful = true; QString message;
  QObject::connect(&transport, &nav2_costmap_panel::MaskTransport::operationFinished,
    [&successful, &message](bool success, QString reason, nav_msgs::msg::OccupancyGrid::ConstSharedPtr) {successful = success; message = std::move(reason);});
  transport.publish(topic, map(), false);
  EXPECT_FALSE(successful); EXPECT_TRUE(message.contains("Another node publishes"));
}
