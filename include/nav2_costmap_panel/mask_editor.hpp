#pragma once

#include <memory>
#include <string>
#include <QDialog>
#include <QPointer>
#include <rclcpp/rclcpp.hpp>
#include "nav2_costmap_panel/mask_model.hpp"
#include "nav2_costmap_panel/mask_transport.hpp"
#include "nav2_costmap_panel/parameter_manager.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
namespace rviz_common {class Display; class DisplayContext; class DisplayGroup;}

namespace nav2_costmap_panel
{
class MaskCanvas;
class MaskEditor : public QDialog
{
  Q_OBJECT
public:
  MaskEditor(rviz_common::DisplayContext * context, rclcpp::Node::SharedPtr node,
    MaskTransport * transport, ParameterManager * parameters,
    std::string costmap_node, std::string plugin, QWidget * parent = nullptr);
  ~MaskEditor() override;
  bool modified() const {return model_.dirty() || geometry_edited_ || stroke_ || new_mask_;}
protected:
  void closeEvent(QCloseEvent * event) override;
  void reject() override;
private:
  void receiveMask(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid, bool reference);
  void loadGrid(const nav_msgs::msg::OccupancyGrid & grid);
  void connectMask();
  void connectInfo();
  void refreshView();
  void refreshOutline();
  void pointerEvent(QPointF point, int phase);
  void finishPolygon();
  bool paintSelection();
  void eraseSelection();
  void clearSelection();
  void apply();
  bool saveMask();
  std::string resolveTopic(const std::string & topic) const;
  void selectSource();
  void openNodeParameters(const std::string & node, const std::string & prefix);

  rviz_common::DisplayContext * context_;
  rclcpp::Node::SharedPtr node_;
  QPointer<MaskTransport> transport_;
  QPointer<ParameterManager> parameters_;
  std::string costmap_node_;
  std::string plugin_;
  MaskModel model_;
  std::vector<std::int8_t> outlined_cells_;
  QLineEdit * background_topic_;
  void connectBackground();
  MaskRings rings_;
  std::vector<std::size_t> selected_cells_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr external_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr last_received_;
  bool closed_{false};
  bool geometry_edited_{false};
  bool stroke_{false};
  bool redraw_{false};
  bool new_mask_{false};
  bool awaiting_{false};
  std::uint64_t connection_generation_{0};
  int drag_ring_{-1};
  int drag_vertex_{-1};
  MaskPoint previous_{0, 0};
  std::string saved_yaml_;
  MaskCanvas * canvas_;
  QLabel * status_;
  QLabel * geometry_;
  QLineEdit * info_topic_;
  QComboBox * mask_topic_;
  QComboBox * mode_;
  QComboBox * encoding_;
  QSpinBox * value_;
  QSpinBox * erase_value_;
  QDoubleSpinBox * radius_;
  QDoubleSpinBox * physical_;
  QDoubleSpinBox * base_;
  QDoubleSpinBox * multiplier_;
  QComboBox * delivery_;
  QLineEdit * source_service_;
  QLineEdit * server_path_;
  QComboBox * saver_service_;
  std::string discovered_service_;
  QCheckBox * allow_override_;
  QPushButton * apply_button_;
  QPushButton * undo_button_;
  QPushButton * redo_button_;
  QPointer<rviz_common::Display> preview_display_;
  QPointer<rviz_common::DisplayGroup> display_group_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr preview_publisher_;
};
}  // namespace nav2_costmap_panel
