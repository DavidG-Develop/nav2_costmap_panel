#include <algorithm>
#include <gtest/gtest.h>
#include <QApplication>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QGraphicsScene>
#include <QGraphicsPixmapItem>
#include <pluginlib/class_loader.hpp>
#include "nav2_costmap_panel/mask_canvas.hpp"

namespace
{
void ensureApp()
{
  ASSERT_NE(QCoreApplication::instance(), nullptr);
}

nav_msgs::msg::OccupancyGrid map()
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = "map"; grid.info.width = 12; grid.info.height = 10;
  grid.info.resolution = 0.05; grid.info.origin.orientation.w = 1; grid.data.resize(120, 0);
  return grid;
}

void click(nav2_costmap_panel::MaskCanvas & canvas, double x, double y)
{
  const auto local = canvas.mapFromScene(QPointF(x, 10 - y));
  const QPointF global = canvas.viewport()->mapToGlobal(local);
  QMouseEvent down(QEvent::MouseButtonPress, QPointF(local), global,
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QApplication::sendEvent(canvas.viewport(), &down);
  QMouseEvent up(QEvent::MouseButtonRelease, QPointF(local), global,
    Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
  QApplication::sendEvent(canvas.viewport(), &up);
}
}

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(MaskCanvas, MouseCoordinatesUseBottomLeftGridOrigin)
{
  ensureApp();
  nav2_costmap_panel::MaskCanvas canvas; canvas.resize(640, 480); canvas.show();
  canvas.setMask(map(), true); QApplication::processEvents();
  std::vector<QPointF> positions; std::vector<int> phases;
  QObject::connect(&canvas, &nav2_costmap_panel::MaskCanvas::pointerEvent,
    [&positions, &phases](QPointF point, int phase) {positions.push_back(point); phases.push_back(phase);});
  click(canvas, 2.5, 8.5);
  ASSERT_EQ(positions.size(), 2u); EXPECT_EQ(phases, (std::vector<int>{0, 2}));
  EXPECT_NEAR(positions[0].x(), 2.5, 0.04); EXPECT_NEAR(positions[0].y(), 8.5, 0.04);
}

TEST(MaskCanvas, BackgroundAlignsOriginAndResolutionAndHidesDifferentFrames)
{
  ensureApp();
  nav2_costmap_panel::MaskCanvas canvas;
  auto mask = map(); canvas.setMask(mask);
  auto background = map(); background.info.resolution = 0.1;
  background.info.origin.position.x = 0.1;
  canvas.setBackground(background);
  QGraphicsPixmapItem * item = nullptr;
  for (auto * candidate : canvas.scene()->items()) {
    if (candidate->zValue() == -1) {item = dynamic_cast<QGraphicsPixmapItem *>(candidate);}
  }
  ASSERT_NE(item, nullptr); EXPECT_TRUE(item->isVisible());
  const auto bottom_left = item->mapToScene(QPointF(0, background.info.height));
  EXPECT_NEAR(bottom_left.x(), 2, 1e-6);
  EXPECT_NEAR(bottom_left.y(), mask.info.height, 1e-6);
  EXPECT_NEAR(item->transform().m11(), 2, 1e-6);
  background.header.frame_id = "different_frame";
  canvas.setBackground(background); EXPECT_FALSE(item->isVisible());
}

TEST(MaskCanvas, RepeatedBackgroundUpdatesPreserveMaskPixels)
{
  ensureApp();
  nav2_costmap_panel::MaskCanvas canvas;
  auto mask = map(); mask.data.front() = 100; mask.data.back() = 50;
  canvas.setMask(mask);
  QGraphicsPixmapItem * overlay = nullptr;
  for (auto * item : canvas.scene()->items()) {
    auto * pixmap = dynamic_cast<QGraphicsPixmapItem *>(item);
    if (pixmap && pixmap->zValue() == 0) {overlay = pixmap;}
  }
  ASSERT_NE(overlay, nullptr);
  for (int i = 0; i < 10; ++i) {
    auto background = map(); background.info.origin.position.x = i * 0.1;
    canvas.setBackground(background);
    const auto pixels = overlay->pixmap().toImage();
    ASSERT_EQ(pixels.width(), static_cast<int>(mask.info.width));
    ASSERT_EQ(pixels.height(), static_cast<int>(mask.info.height));
    EXPECT_EQ(qAlpha(pixels.pixel(0, mask.info.height - 1)), 170);
    EXPECT_EQ(qAlpha(pixels.pixel(mask.info.width - 1, 0)), 120);
    EXPECT_EQ(qAlpha(pixels.pixel(1, mask.info.height - 1)), 0);
  }
}

TEST(MaskCanvas, PolygonClicksRasterizeWithoutChangingUnselectedCells)
{
  ensureApp();
  nav2_costmap_panel::MaskCanvas canvas; canvas.resize(640, 480); canvas.show();
  auto grid = map(); grid.data.back() = -1;
  canvas.setMask(grid, true); QApplication::processEvents();
  nav2_costmap_panel::MaskRing vertices;
  QObject::connect(&canvas, &nav2_costmap_panel::MaskCanvas::pointerEvent,
    [&vertices](QPointF point, int phase) {if (phase == 0) {vertices.push_back({point.x(), point.y()});}});
  click(canvas, 2, 2); click(canvas, 6, 2); click(canvas, 6, 5); click(canvas, 2, 5);
  nav2_costmap_panel::MaskModel model; model.load(grid); model.beginEdit(); model.paint({vertices}, 70); model.endEdit();
  EXPECT_EQ(std::count(model.grid().data.begin(), model.grid().data.end(), 70), 12);
  EXPECT_EQ(model.grid().data.back(), -1);
}

TEST(MaskCanvas, KeyboardCommandsAreForwardedToEditor)
{
  ensureApp(); nav2_costmap_panel::MaskCanvas canvas;
  bool finish = false, cancel = false, erase = false;
  QObject::connect(&canvas, &nav2_costmap_panel::MaskCanvas::finishRequested, [&finish]() {finish = true;});
  QObject::connect(&canvas, &nav2_costmap_panel::MaskCanvas::cancelRequested, [&cancel]() {cancel = true;});
  QObject::connect(&canvas, &nav2_costmap_panel::MaskCanvas::deleteRequested, [&erase]() {erase = true;});
  for (auto key : {Qt::Key_Return, Qt::Key_Escape, Qt::Key_Delete}) {
    QKeyEvent event(QEvent::KeyPress, key, Qt::NoModifier); QApplication::sendEvent(&canvas, &event);
  }
  EXPECT_TRUE(finish); EXPECT_TRUE(cancel); EXPECT_TRUE(erase);
}
