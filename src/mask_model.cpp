#include "nav2_costmap_panel/mask_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace nav2_costmap_panel
{
namespace
{
double cross(MaskPoint a, MaskPoint b, MaskPoint c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
bool onSegment(MaskPoint a, MaskPoint b, MaskPoint p)
{
  return std::abs(cross(a, b, p)) < 1e-9 &&
         p.x >= std::min(a.x, b.x) - 1e-9 && p.x <= std::max(a.x, b.x) + 1e-9 &&
         p.y >= std::min(a.y, b.y) - 1e-9 && p.y <= std::max(a.y, b.y) + 1e-9;
}
bool intersects(MaskPoint a, MaskPoint b, MaskPoint c, MaskPoint d)
{
  return (cross(a, b, c) * cross(a, b, d) < 0 &&
         cross(c, d, a) * cross(c, d, b) < 0) ||
         onSegment(a, b, c) || onSegment(a, b, d) ||
         onSegment(c, d, a) || onSegment(c, d, b);
}
}  // namespace

void MaskModel::validate(const nav_msgs::msg::OccupancyGrid & grid)
{
  const auto count = static_cast<std::uint64_t>(grid.info.width) * grid.info.height;
  if (!count || count > 16 * 1024 * 1024 || count != grid.data.size() ||
    !std::isfinite(grid.info.resolution) || grid.info.resolution <= 0 ||
    grid.header.frame_id.empty())
  {
    throw std::invalid_argument("Invalid mask dimensions, frame, or resolution (limit: 16 million cells)");
  }
  const auto & p = grid.info.origin;
  const auto & q = p.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
    !std::isfinite(p.position.z) || !std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3 ||
    std::abs(q.x) > 1e-6 || std::abs(q.y) > 1e-6)
  {
    throw std::invalid_argument("Mask origin must be finite with a normalized planar quaternion");
  }
  if (std::any_of(grid.data.begin(), grid.data.end(), [](int v) {return v < -1 || v > 100;})) {
    throw std::invalid_argument("Mask values must be -1 (unknown) or 0 through 100");
  }
}

void MaskModel::load(const nav_msgs::msg::OccupancyGrid & grid)
{
  validate(grid);
  grid_ = grid;
  committed_ = grid.data;
  before_.clear(); undo_.clear(); redo_.clear();
}

bool MaskModel::sameGeometry(const nav_msgs::msg::OccupancyGrid & a,
  const nav_msgs::msg::OccupancyGrid & b)
{
  return a.header.frame_id == b.header.frame_id && a.info.width == b.info.width &&
         a.info.height == b.info.height && a.info.resolution == b.info.resolution &&
         a.info.origin == b.info.origin;
}

std::int8_t MaskModel::checkedValue(int value)
{
  if (value < -1 || value > 100) {throw std::invalid_argument("Mask value outside [-1, 100]");}
  return static_cast<std::int8_t>(value);
}

void MaskModel::beginEdit()
{
  if (empty()) {throw std::logic_error("No mask loaded");}
  if (before_.empty()) {before_ = grid_.data;}
}

bool MaskModel::endEdit()
{
  if (before_.empty()) {return false;}
  Command command;
  for (std::size_t i = 0; i < before_.size(); ++i) {
    if (before_[i] != grid_.data[i]) {command.push_back({i, before_[i], grid_.data[i]});}
  }
  before_.clear();
  if (command.empty()) {return false;}
  undo_.push_back(std::move(command)); redo_.clear(); trimHistory();
  return true;
}

void MaskModel::cancelEdit()
{
  if (!before_.empty()) {grid_.data.swap(before_); before_.clear();}
}

void MaskModel::trimHistory()
{
  std::size_t bytes = 0;
  for (const auto & command : undo_) {bytes += command.size() * sizeof(Change);}
  while (undo_.size() > 1 && (bytes > 32 * 1024 * 1024 || undo_.size() > 50)) {
    bytes -= undo_.front().size() * sizeof(Change);
    undo_.erase(undo_.begin());
  }
}

bool MaskModel::undo()
{
  cancelEdit();
  if (undo_.empty()) {return false;}
  auto command = std::move(undo_.back()); undo_.pop_back();
  for (const auto & change : command) {grid_.data[change.index] = change.before;}
  redo_.push_back(std::move(command)); return true;
}

bool MaskModel::redo()
{
  cancelEdit();
  if (redo_.empty()) {return false;}
  auto command = std::move(redo_.back()); redo_.pop_back();
  for (const auto & change : command) {grid_.data[change.index] = change.after;}
  undo_.push_back(std::move(command)); return true;
}

void MaskModel::brush(MaskPoint a, MaskPoint b, double radius, int value)
{
  const auto v = checkedValue(value);
  if (!std::isfinite(radius) || radius <= 0 ||
    !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y))
  {throw std::invalid_argument("Invalid brush coordinates or radius");}
  const int x0 = static_cast<int>(std::clamp(std::floor(std::min(a.x, b.x) - radius), 0.0, static_cast<double>(grid_.info.width)));
  const int y0 = static_cast<int>(std::clamp(std::floor(std::min(a.y, b.y) - radius), 0.0, static_cast<double>(grid_.info.height)));
  const int x1 = static_cast<int>(std::clamp(std::ceil(std::max(a.x, b.x) + radius), 0.0, static_cast<double>(grid_.info.width)));
  const int y1 = static_cast<int>(std::clamp(std::ceil(std::max(a.y, b.y) + radius), 0.0, static_cast<double>(grid_.info.height)));
  const double dx = b.x - a.x, dy = b.y - a.y, length = dx * dx + dy * dy;
  for (int y = y0; y < y1; ++y) {
    for (int x = x0; x < x1; ++x) {
      const double t = length == 0 ? 0 : std::clamp(
        ((x + 0.5 - a.x) * dx + (y + 0.5 - a.y) * dy) / length, 0.0, 1.0);
      if (std::hypot(x + 0.5 - a.x - t * dx, y + 0.5 - a.y - t * dy) <= radius) {
        grid_.data[static_cast<std::size_t>(y) * grid_.info.width + x] = v;
      }
    }
  }
}

bool MaskModel::contains(const MaskRings & rings, MaskPoint p)
{
  bool inside = false;
  for (const auto & ring : rings) {
    if (ring.size() < 3) {continue;}
    for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
      const auto a = ring[j], b = ring[i];
      if ((a.y > p.y) != (b.y > p.y) &&
        p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)
      {inside = !inside;}
    }
  }
  return inside;
}

bool MaskModel::validPolygon(const MaskRing & ring)
{
  if (ring.size() < 3 || ring.size() > 4096) {return false;}
  double area = 0;
  for (std::size_t i = 0; i < ring.size(); ++i) {
    const auto a = ring[i], b = ring[(i + 1) % ring.size()];
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || std::hypot(a.x - b.x, a.y - b.y) < 1e-9) {
      return false;
    }
    area += a.x * b.y - b.x * a.y;
    for (std::size_t j = i + 1; j < ring.size(); ++j) {
      if (j == i + 1 || (i == 0 && j == ring.size() - 1)) {continue;}
      if (intersects(a, b, ring[j], ring[(j + 1) % ring.size()])) {return false;}
    }
  }
  return std::abs(area) > 1e-9;
}

void MaskModel::paint(const MaskRings & rings, int value)
{
  const auto v = checkedValue(value);
  if (rings.empty()) {return;}
  double min_x = grid_.info.width, max_x = 0, min_y = grid_.info.height, max_y = 0;
  for (const auto & ring : rings) {
    if (!validPolygon(ring)) {throw std::invalid_argument("Polygon is degenerate, self-intersecting, or exceeds 4096 vertices");}
    for (auto p : ring) {
      min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
      min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
    }
  }
  const int x0 = static_cast<int>(std::clamp(std::floor(min_x), 0.0, static_cast<double>(grid_.info.width)));
  const int y0 = static_cast<int>(std::clamp(std::floor(min_y), 0.0, static_cast<double>(grid_.info.height)));
  const int x1 = static_cast<int>(std::clamp(std::ceil(max_x), 0.0, static_cast<double>(grid_.info.width)));
  const int y1 = static_cast<int>(std::clamp(std::ceil(max_y), 0.0, static_cast<double>(grid_.info.height)));
  for (int y = y0; y < y1; ++y) {
    for (int x = x0; x < x1; ++x) {
      if (contains(rings, {x + 0.5, y + 0.5})) {
        grid_.data[static_cast<std::size_t>(y) * grid_.info.width + x] = v;
      }
    }
  }
}

void MaskModel::paintCells(const std::vector<std::size_t> & cells, int value)
{
  const auto v = checkedValue(value);
  for (auto index : cells) {
    if (index >= grid_.data.size()) {throw std::out_of_range("Selected cell outside mask");}
    grid_.data[index] = v;
  }
}

std::vector<std::size_t> MaskModel::region(MaskPoint p) const
{
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0 || p.y < 0 ||
    p.x >= grid_.info.width || p.y >= grid_.info.height) {return {};}
  const auto w = grid_.info.width;
  const std::size_t start = static_cast<std::size_t>(p.y) * w + static_cast<std::size_t>(p.x);
  std::vector<std::uint8_t> visited(grid_.data.size(), 0);
  std::vector<std::size_t> result{start}; visited[start] = 1;
  for (std::size_t i = 0; i < result.size(); ++i) {
    const auto index = result[i];
    auto add = [&](std::size_t next) {
        if (!visited[next] && grid_.data[next] == grid_.data[start]) {
          visited[next] = 1; result.push_back(next);
        }
      };
    if (index % w) {add(index - 1);}
    if (index % w + 1 < w) {add(index + 1);}
    if (index >= w) {add(index - w);}
    if (index + w < grid_.data.size()) {add(index + w);}
  }
  return result;
}

MaskRings MaskModel::contours(const std::vector<std::size_t> & cells) const
{
  using Vertex = std::pair<int, int>;
  std::vector<std::uint8_t> selected(grid_.data.size(), 0);
  for (auto cell : cells) {selected.at(cell) = 1;}
  std::multimap<Vertex, Vertex> edges;
  const auto w = grid_.info.width;
  for (auto index : cells) {
    const int x = index % w, y = index / w;
    if (index < w || !selected[index - w]) {edges.emplace(Vertex{x, y}, Vertex{x + 1, y});}
    if (index % w + 1 == w || !selected[index + 1]) {edges.emplace(Vertex{x + 1, y}, Vertex{x + 1, y + 1});}
    if (index + w >= selected.size() || !selected[index + w]) {edges.emplace(Vertex{x + 1, y + 1}, Vertex{x, y + 1});}
    if (index % w == 0 || !selected[index - 1]) {edges.emplace(Vertex{x, y + 1}, Vertex{x, y});}
    // Exact cell editing still works when an outline would be too costly to render.
    if (edges.size() > 200000) {return {};}
  }
  MaskRings rings;
  while (!edges.empty()) {
    const auto first = edges.begin()->first;
    auto point = first;
    auto previous = first;
    MaskRing ring;
    do {
      ring.push_back({static_cast<double>(point.first), static_cast<double>(point.second)});
      const auto candidates = edges.equal_range(point);
      if (candidates.first == candidates.second) {return {};}
      auto edge = candidates.first;
      if (ring.size() > 1) {
        double best_turn = 4;
        const double dx = point.first - previous.first, dy = point.second - previous.second;
        for (auto candidate = candidates.first; candidate != candidates.second; ++candidate) {
          const double ex = candidate->second.first - point.first, ey = candidate->second.second - point.second;
          const double turn = std::atan2(dx * ey - dy * ex, dx * ex + dy * ey);
          if (turn < best_turn) {best_turn = turn; edge = candidate;}
        }
      }
      previous = point; point = edge->second; edges.erase(edge);
    } while (point != first);
    MaskRing simplified;
    for (std::size_t i = 0; i < ring.size(); ++i) {
      if (std::abs(cross(ring[(i + ring.size() - 1) % ring.size()], ring[i], ring[(i + 1) % ring.size()])) > 1e-9) {
        simplified.push_back(ring[i]);
      }
    }
    if (simplified.size() >= 3) {rings.push_back(std::move(simplified));}
  }
  return rings;
}
}  // namespace nav2_costmap_panel
