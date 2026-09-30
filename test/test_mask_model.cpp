#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <QCoreApplication>
#include <QTemporaryDir>
#include <QFile>
#include "nav2_costmap_panel/mask_model.hpp"
#include "nav2_costmap_panel/mask_io.hpp"

namespace
{
nav_msgs::msg::OccupancyGrid grid(unsigned width = 12, unsigned height = 10)
{
  nav_msgs::msg::OccupancyGrid result;
  result.header.frame_id = "map"; result.info.width = width; result.info.height = height;
  result.info.resolution = 0.05; result.info.origin.orientation.w = 1;
  result.data.resize(width * height, 0); return result;
}
using nav2_costmap_panel::MaskModel;
using nav2_costmap_panel::MaskRings;
}

TEST(MaskModel, PaintsCellCentresAndPreservesOutsideCells)
{
  MaskModel model; auto map = grid(); map.data.back() = -1; model.load(map);
  model.beginEdit(); model.paint({{{2, 2}, {6, 2}, {6, 5}, {2, 5}}}, 100);
  EXPECT_TRUE(model.endEdit()); EXPECT_TRUE(model.dirty());
  EXPECT_EQ(std::count(model.grid().data.begin(), model.grid().data.end(), 100), 12);
  EXPECT_EQ(model.grid().data.back(), -1);
  EXPECT_TRUE(model.undo()); EXPECT_EQ(model.grid().data, map.data); EXPECT_FALSE(model.dirty());
  EXPECT_TRUE(model.redo()); EXPECT_TRUE(model.dirty());
  model.markCommitted(); EXPECT_FALSE(model.dirty());
}

TEST(MaskModel, RasterRegionContoursPreserveHolesExactly)
{
  MaskModel model; model.load(grid());
  const MaskRings rings{{{1, 1}, {10, 1}, {10, 9}, {1, 9}}, {{3, 3}, {7, 3}, {7, 7}, {3, 7}}};
  model.beginEdit(); model.paint(rings, 75); model.endEdit();
  const auto selection = model.region({1.5, 1.5});
  EXPECT_EQ(selection.size(), 9u * 8 - 4 * 4);
  const auto outlines = model.contours(selection); ASSERT_EQ(outlines.size(), 2u);
  MaskModel copy; copy.load(grid()); copy.beginEdit(); copy.paint(outlines, 75); copy.endEdit();
  EXPECT_EQ(copy.grid().data, model.grid().data);
  model.beginEdit(); model.paintCells(selection, 0); model.endEdit();
  EXPECT_EQ(std::count(model.grid().data.begin(), model.grid().data.end(), 75), 0);
  model.undo(); EXPECT_EQ(model.grid().data, copy.grid().data);
}

TEST(MaskModel, RegionSelectionUsesFourConnectivityAndHandlesBorders)
{
  auto map = grid(4, 4); map.data[0] = 100; map.data[5] = 100; map.data[15] = 100;
  MaskModel model; model.load(map);
  EXPECT_EQ(model.region({0.5, 0.5}), std::vector<std::size_t>{0});
  EXPECT_EQ(model.region({3.5, 3.5}), std::vector<std::size_t>{15});
  EXPECT_TRUE(model.region({-0.1, 0}).empty()); EXPECT_TRUE(model.region({4, 0}).empty());
  EXPECT_EQ(model.contours(model.region({0, 0})).front().size(), 4u);
}

TEST(MaskModel, TouchingHoleCornersProduceSeparateEditableBoundaries)
{
  auto map = grid(5, 5); std::fill(map.data.begin(), map.data.end(), 100);
  map.data[6] = 0; map.data[12] = 0;
  MaskModel model; model.load(map);
  const auto rings = model.contours(model.region({0.5, 0.5}));
  ASSERT_EQ(rings.size(), 3u);
  for (const auto & ring : rings) {EXPECT_TRUE(MaskModel::validPolygon(ring));}
  MaskModel rebuilt; rebuilt.load(grid(5, 5)); rebuilt.beginEdit(); rebuilt.paint(rings, 100); rebuilt.endEdit();
  EXPECT_EQ(rebuilt.grid().data, map.data);
}

TEST(MaskModel, BrushInterpolatesStrokeAndClipsAtMapEdges)
{
  MaskModel model; model.load(grid()); model.beginEdit();
  model.brush({-5, 2.5}, {20, 2.5}, 0.5, 42); model.endEdit();
  EXPECT_EQ(std::count(model.grid().data.begin(), model.grid().data.end(), 42), 12);
  model.undo(); EXPECT_EQ(std::count(model.grid().data.begin(), model.grid().data.end(), 42), 0);
  model.redo(); EXPECT_EQ(std::count(model.grid().data.begin(), model.grid().data.end(), 42), 12);
}

TEST(MaskModel, RejectsInvalidAndIntersectingPolygonsWithoutCommitting)
{
  EXPECT_FALSE(MaskModel::validPolygon({{0, 0}, {4, 4}, {0, 4}, {4, 0}}));
  EXPECT_FALSE(MaskModel::validPolygon({{0, 0}, {1, 0}, {2, 0}}));
  MaskModel model; model.load(grid()); model.beginEdit();
  EXPECT_THROW(model.paint({{{0, 0}, {4, 4}, {0, 4}, {4, 0}}}, 100), std::invalid_argument);
  model.cancelEdit(); EXPECT_FALSE(model.dirty()); EXPECT_FALSE(model.canUndo());
  EXPECT_THROW(model.brush({0, 0}, {1, 1}, 1, 101), std::invalid_argument);
}

TEST(MaskModel, RejectsMalformedMasks)
{
  auto map = grid(); map.data.pop_back(); EXPECT_THROW(MaskModel::validate(map), std::invalid_argument);
  map = grid(); map.info.resolution = 0; EXPECT_THROW(MaskModel::validate(map), std::invalid_argument);
  map = grid(); map.info.origin.orientation.w = 0; EXPECT_THROW(MaskModel::validate(map), std::invalid_argument);
  map = grid(); map.data[0] = 127; EXPECT_THROW(MaskModel::validate(map), std::invalid_argument);
}

TEST(MaskIO, RawExportRoundTripsEveryCellValueAndMetadata)
{
  // Qt image readers do not require a running QApplication or ROS node.
  int argc = 1; char program[] = "mask_io_test"; char * argv[] = {program, nullptr};
  std::unique_ptr<QCoreApplication> app;
  if (!QCoreApplication::instance()) {app = std::make_unique<QCoreApplication>(argc, argv);}
  QTemporaryDir directory; ASSERT_TRUE(directory.isValid());
  auto map = grid(17, 9);
  for (std::size_t i = 0; i < map.data.size(); ++i) {map.data[i] = static_cast<int>(i % 102) - 1;}
  map.info.origin.position.x = -4.125; map.info.origin.position.y = 2.5;
  map.info.origin.orientation.z = std::sin(0.3); map.info.origin.orientation.w = std::cos(0.3);
  map.header.frame_id = "fleet_map";
  const auto path = nav2_costmap_panel::writeMask(map, (directory.path() + "/mask.yaml").toStdString());
  const auto loaded = nav2_costmap_panel::readMask(path, {});
  EXPECT_EQ(loaded.data, map.data); EXPECT_EQ(loaded.info.width, map.info.width);
  EXPECT_EQ(loaded.info.height, map.info.height); EXPECT_EQ(loaded.header.frame_id, map.header.frame_id);
  EXPECT_FLOAT_EQ(loaded.info.resolution, map.info.resolution);
  EXPECT_DOUBLE_EQ(loaded.info.origin.position.x, map.info.origin.position.x);
  EXPECT_NEAR(loaded.info.origin.orientation.z, map.info.origin.orientation.z, 1e-12);
}

TEST(MaskIO, OverwritingYamlPreservesBackupAndPreviousImage)
{
  QTemporaryDir directory; ASSERT_TRUE(directory.isValid());
  auto original = grid(); original.data[0] = 75;
  const auto path = nav2_costmap_panel::writeMask(original,
    (directory.path() + "/mask.yaml").toStdString());
  const auto backup = QString::fromStdString(path) + ".backup";
  ASSERT_TRUE(QFile::copy(QString::fromStdString(path), backup));
  auto edited = original; edited.data[0] = 100; edited.data[1] = 50;
  EXPECT_EQ(nav2_costmap_panel::writeMask(edited, path), path);
  EXPECT_EQ(nav2_costmap_panel::readMask(path, {}).data, edited.data);
  EXPECT_EQ(nav2_costmap_panel::readMask(backup.toStdString(), {}).data, original.data);
}
