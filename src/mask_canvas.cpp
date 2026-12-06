#include "nav2_costmap_panel/mask_canvas.hpp"

#include <QGraphicsPathItem>
#include <QGraphicsPixmapItem>
#include <QGraphicsScene>
#include <QImage>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainterPath>
#include <QWheelEvent>
#include <cmath>

namespace nav2_costmap_panel
{
MaskCanvas::MaskCanvas(QWidget * parent) : QGraphicsView(parent)
{
  setScene(new QGraphicsScene(this));
  background_ = scene()->addPixmap(QPixmap()); background_->setZValue(-1);
  image_ = scene()->addPixmap(QPixmap());
  regions_ = scene()->addPath(QPainterPath());
  QPen region_pen(QColor(230, 145, 40), 1); region_pen.setCosmetic(true);
  regions_->setPen(region_pen);
  outline_ = scene()->addPath(QPainterPath());
  QPen pen(QColor(61, 174, 233), 2); pen.setCosmetic(true);
  outline_->setPen(pen); outline_->setBrush(QColor(61, 174, 233, 30));
  setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
  setMinimumSize(300, 200); setMouseTracking(true);
  setToolTip(tr("Left click edits; right click finishes a polygon. Wheel zooms; scrollbars pan."));
}

void MaskCanvas::setMask(const nav_msgs::msg::OccupancyGrid & grid, bool fit)
{
  height_ = grid.info.height;
  auto next_mask = std::make_shared<nav_msgs::msg::OccupancyGrid>(grid);
  QImage image(grid.info.width, grid.info.height, QImage::Format_ARGB32);
  for (std::uint32_t y = 0; y < grid.info.height; ++y) {
    auto * row = reinterpret_cast<QRgb *>(image.scanLine(grid.info.height - y - 1));
    for (std::uint32_t x = 0; x < grid.info.width; ++x) {
      const int value = grid.data[static_cast<std::size_t>(y) * grid.info.width + x];
      const int shade = value < 0 ? 127 : 255 - value * 255 / 100;
      row[x] = background_grid_ && background_grid_->header.frame_id == grid.header.frame_id ?
        (value > 0 ? qRgba(230, 70, 45, 70 + value) : qRgba(0, 0, 0, 0)) :
        (value < 0 ? qRgb(100, 120, 130) : qRgb(shade, shade, shade));
    }
  }
  // setBackground passes *mask_grid_; keep that storage alive until all reads finish.
  mask_grid_ = std::move(next_mask);
  image_->setPixmap(QPixmap::fromImage(image)); scene()->setSceneRect(image_->boundingRect());
  alignBackground();
  if (fit) {fitMask();}
}

void MaskCanvas::setBackground(const nav_msgs::msg::OccupancyGrid & grid)
{
  MaskModel::validate(grid);
  background_grid_ = std::make_shared<nav_msgs::msg::OccupancyGrid>(grid);
  QImage image(grid.info.width, grid.info.height, QImage::Format_RGB32);
  for (std::uint32_t y = 0; y < grid.info.height; ++y) {
    auto * row = reinterpret_cast<QRgb *>(image.scanLine(grid.info.height - y - 1));
    for (std::uint32_t x = 0; x < grid.info.width; ++x) {
      const int value = grid.data[y * grid.info.width + x];
      const int shade = value < 0 ? 127 : 255 - value * 255 / 100;
      row[x] = qRgb(shade, shade, shade);
    }
  }
  background_->setPixmap(QPixmap::fromImage(image));
  if (mask_grid_) {setMask(*mask_grid_);} else {background_->setVisible(false);}
}

void MaskCanvas::alignBackground()
{
  if (!background_grid_ || !mask_grid_) {return;}
  const auto & map = *background_grid_; const auto & mask = *mask_grid_;
  if (map.header.frame_id != mask.header.frame_id) {background_->setVisible(false); return;}
  const auto yaw = [](const auto & q) {return std::atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z);};
  const double angle = yaw(map.info.origin.orientation) - yaw(mask.info.origin.orientation);
  const double ratio = map.info.resolution / mask.info.resolution;
  const double dx = map.info.origin.position.x - mask.info.origin.position.x;
  const double dy = map.info.origin.position.y - mask.info.origin.position.y;
  const double c = std::cos(yaw(mask.info.origin.orientation)), s = std::sin(yaw(mask.info.origin.orientation));
  const double tx = (c * dx + s * dy) / mask.info.resolution;
  const double ty = (-s * dx + c * dy) / mask.info.resolution;
  const double a = ratio * std::cos(angle), b = ratio * std::sin(angle);
  background_->setTransform(QTransform(a, -b, b, a, tx - b * map.info.height,
    mask.info.height - ty - a * map.info.height));
  background_->setVisible(true);
  scene()->setSceneRect(image_->sceneBoundingRect().united(background_->sceneBoundingRect()));
}

void MaskCanvas::setRegions(const MaskRings & rings)
{
  QPainterPath path;
  for (const auto & ring : rings) {
    if (ring.empty()) {continue;}
    path.moveTo(ring.front().x, height_ - ring.front().y);
    for (const auto & p : ring) {path.lineTo(p.x, height_ - p.y);}
    path.closeSubpath();
  }
  regions_->setPath(path);
}

void MaskCanvas::setRings(const MaskRings & rings, bool closed)
{
  QPainterPath path; path.setFillRule(Qt::OddEvenFill);
  for (const auto & ring : rings) {
    if (ring.empty()) {continue;}
    path.moveTo(ring[0].x, height_ - ring[0].y);
    for (std::size_t i = 1; i < ring.size(); ++i) {path.lineTo(ring[i].x, height_ - ring[i].y);}
    if (closed) {path.closeSubpath();}
  }
  // Handles are represented by small outlines so they remain visible under QSS themes.
  for (const auto & ring : rings) {
    for (const auto & point : ring) {path.addEllipse(QPointF(point.x, height_ - point.y), 0.7, 0.7);}
  }
  outline_->setPath(path);
}

void MaskCanvas::fitMask() {fitInView(scene()->sceneRect(), Qt::KeepAspectRatio);}

QPointF MaskCanvas::gridPoint(QMouseEvent * event) const
{
  const auto point = mapToScene(event->pos()); return QPointF(point.x(), height_ - point.y());
}
void MaskCanvas::mousePressEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton) {Q_EMIT pointerEvent(gridPoint(event), 0); event->accept();}
  else if (event->button() == Qt::RightButton) {Q_EMIT finishRequested(); event->accept();}
  else {QGraphicsView::mousePressEvent(event);}
}
void MaskCanvas::mouseMoveEvent(QMouseEvent * event)
{
  if (event->buttons() & Qt::LeftButton) {Q_EMIT pointerEvent(gridPoint(event), 1); event->accept();}
  else {QGraphicsView::mouseMoveEvent(event);}
}
void MaskCanvas::mouseReleaseEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton) {Q_EMIT pointerEvent(gridPoint(event), 2); event->accept();}
  else {QGraphicsView::mouseReleaseEvent(event);}
}
void MaskCanvas::wheelEvent(QWheelEvent * event)
{
  const double factor = event->angleDelta().y() > 0 ? 1.2 : 1 / 1.2;
  if (transform().m11() * factor > 0.01 && transform().m11() * factor < 200) {scale(factor, factor);}
  event->accept();
}
void MaskCanvas::keyPressEvent(QKeyEvent * event)
{
  switch (event->key()) {
    case Qt::Key_Return: case Qt::Key_Enter: Q_EMIT finishRequested(); break;
    case Qt::Key_Escape: Q_EMIT cancelRequested(); break;
    case Qt::Key_Delete: Q_EMIT deleteRequested(); break;
    default: QGraphicsView::keyPressEvent(event); return;
  }
  event->accept();
}
}  // namespace nav2_costmap_panel
