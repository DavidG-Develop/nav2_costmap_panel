#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>

namespace nav2_costmap_panel
{

struct MaskPoint {double x; double y;};
using MaskRing = std::vector<MaskPoint>;
using MaskRings = std::vector<MaskRing>;

// Geometry is expressed in grid coordinates (cell boundaries, not world metres).
// All operations preserve the original metadata and cells outside the edit.
class MaskModel
{
public:
  void load(const nav_msgs::msg::OccupancyGrid & grid);
  bool empty() const {return grid_.data.empty();}
  const nav_msgs::msg::OccupancyGrid & grid() const {return grid_;}
  bool dirty() const {return grid_.data != committed_;}
  void markCommitted() {committed_ = grid_.data;}
  void beginEdit();
  bool endEdit();
  void cancelEdit();
  void brush(MaskPoint from, MaskPoint to, double radius, int value);
  void paint(const MaskRings & rings, int value);
  void paintCells(const std::vector<std::size_t> & cells, int value);
  std::vector<std::size_t> region(MaskPoint point) const;
  MaskRings contours(const std::vector<std::size_t> & cells) const;
  bool undo();
  bool redo();
  bool canUndo() const {return !undo_.empty();}
  bool canRedo() const {return !redo_.empty();}
  static bool contains(const MaskRings & rings, MaskPoint point);
  static bool validPolygon(const MaskRing & ring);
  static void validate(const nav_msgs::msg::OccupancyGrid & grid);
  static bool sameGeometry(const nav_msgs::msg::OccupancyGrid & a,
    const nav_msgs::msg::OccupancyGrid & b);

private:
  struct Change {std::size_t index; std::int8_t before; std::int8_t after;};
  using Command = std::vector<Change>;
  void trimHistory();
  static std::int8_t checkedValue(int value);
  nav_msgs::msg::OccupancyGrid grid_;
  std::vector<std::int8_t> committed_;
  std::vector<std::int8_t> before_;
  std::vector<Command> undo_;
  std::vector<Command> redo_;
};

}  // namespace nav2_costmap_panel
