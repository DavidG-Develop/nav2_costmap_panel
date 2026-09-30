#pragma once

#include <QGraphicsView>
#include "nav2_costmap_panel/mask_model.hpp"

class QGraphicsPixmapItem;
class QGraphicsPathItem;

namespace nav2_costmap_panel
{
class MaskCanvas : public QGraphicsView
{
  Q_OBJECT
public:
  explicit MaskCanvas(QWidget * parent = nullptr);
  void setMask(const nav_msgs::msg::OccupancyGrid & grid, bool fit = false);
  void setBackground(const nav_msgs::msg::OccupancyGrid & grid);
  void setRegions(const MaskRings & rings);
  void setRings(const MaskRings & rings, bool closed);
  void fitMask();
Q_SIGNALS:
  void pointerEvent(QPointF point, int phase);
  void finishRequested();
  void cancelRequested();
  void deleteRequested();
protected:
  void mousePressEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void mouseReleaseEvent(QMouseEvent * event) override;
  void wheelEvent(QWheelEvent * event) override;
  void keyPressEvent(QKeyEvent * event) override;
private:
  QPointF gridPoint(QMouseEvent * event) const;
  QGraphicsPixmapItem * image_;
  QGraphicsPixmapItem * background_;
  QGraphicsPathItem * regions_;
  nav_msgs::msg::OccupancyGrid::SharedPtr background_grid_;
  nav_msgs::msg::OccupancyGrid::SharedPtr mask_grid_;
  void alignBackground();
  QGraphicsPathItem * outline_;
  double height_{0};
};
}  // namespace nav2_costmap_panel
