#include "nav2_costmap_panel/mask_io.hpp"

#include <cmath>
#include <stdexcept>

#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QImageReader>
#include <QSaveFile>
#include <QUuid>
#include <yaml-cpp/yaml.h>

#include "nav2_costmap_panel/mask_model.hpp"

namespace nav2_costmap_panel
{
nav_msgs::msg::OccupancyGrid readMask(const std::string & yaml_path, const std::string & frame)
{
  const auto yaml = YAML::LoadFile(yaml_path);
  const auto directory = QFileInfo(QString::fromStdString(yaml_path)).absoluteDir();
  const QString image_path = directory.absoluteFilePath(QString::fromStdString(yaml["image"].as<std::string>()));
  QImageReader reader(image_path);
  const QSize size = reader.size();
  if (!size.isValid() || static_cast<std::uint64_t>(size.width()) * size.height() > 16 * 1024 * 1024) {
    throw std::runtime_error("Invalid image dimensions or mask exceeds 16 million cells");
  }
  const QImage image = reader.read();
  if (image.isNull()) {throw std::runtime_error(reader.errorString().toStdString());}
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = frame.empty() ? yaml["frame_id"].as<std::string>("map") : frame;
  grid.info.width = image.width(); grid.info.height = image.height();
  grid.info.resolution = yaml["resolution"].as<double>();
  const auto origin = yaml["origin"].as<std::vector<double>>();
  if (origin.size() != 3 || !std::isfinite(origin[2])) {throw std::runtime_error("Invalid map origin");}
  grid.info.origin.position.x = origin[0]; grid.info.origin.position.y = origin[1];
  grid.info.origin.orientation.z = std::sin(origin[2] / 2);
  grid.info.origin.orientation.w = std::cos(origin[2] / 2);
  const std::string mode = yaml["mode"].as<std::string>("trinary");
  if (mode != "trinary" && mode != "scale" && mode != "raw") {throw std::runtime_error("Unknown map image mode");}
  bool negate = false;
  try {negate = yaml["negate"].as<int>(0) != 0;}
  catch (const YAML::BadConversion &) {negate = yaml["negate"].as<bool>();}
  const double occupied = yaml["occupied_thresh"].as<double>(0.65);
  const double free = yaml["free_thresh"].as<double>(0.196);
  if (!(0 <= free && free < occupied && occupied <= 1)) {throw std::runtime_error("Invalid map thresholds");}
  grid.data.resize(static_cast<std::size_t>(grid.info.width) * grid.info.height);
  for (int y = 0; y < image.height(); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      const auto color = image.pixelColor(x, image.height() - y - 1);
      // Grayscale masks avoid version-dependent ImageMagick colour conversion.
      if (color.red() != color.green() || color.red() != color.blue()) {
        throw std::runtime_error("Import a grayscale mask image, or load the running server's OccupancyGrid to preserve its colour conversion");
      }
      double shade = color.red();
      if (negate && mode != "raw") {shade = 255 - shade;}
      const double occupancy = (255 - shade) / 255;
      int value = -1;
      if (mode == "raw") {value = shade <= 100 ? static_cast<int>(shade) : -1;}
      else if (color.alpha() != 255) {value = -1;}
      else if (occupancy >= occupied) {value = 100;}
      else if (occupancy <= free) {value = 0;}
      else if (mode == "scale") {value = std::lround(100 * (occupancy - free) / (occupied - free));}
      grid.data[static_cast<std::size_t>(y) * grid.info.width + x] = value;
    }
  }
  MaskModel::validate(grid);
  return grid;
}

std::string writeMask(const nav_msgs::msg::OccupancyGrid & grid, const std::string & yaml_path)
{
  MaskModel::validate(grid);
  if (std::abs(grid.info.origin.position.z) > 1e-9) {
    throw std::runtime_error("Standard map YAML cannot preserve a nonzero origin Z; use a planar mask frame");
  }
  const QFileInfo file(QString::fromStdString(yaml_path));
  const QString image_name = file.completeBaseName() + "-" +
    QUuid::createUuid().toString(QUuid::WithoutBraces) + ".pgm";
  QSaveFile image(file.absoluteDir().absoluteFilePath(image_name));
  if (!image.open(QIODevice::WriteOnly)) {throw std::runtime_error(image.errorString().toStdString());}
  QByteArray bytes = "P5\n" + QByteArray::number(grid.info.width) + " " +
    QByteArray::number(grid.info.height) + "\n255\n";
  bytes.reserve(bytes.size() + static_cast<int>(grid.data.size()));
  for (std::uint32_t y = grid.info.height; y > 0; --y) {
    for (std::uint32_t x = 0; x < grid.info.width; ++x) {
      const int value = grid.data[static_cast<std::size_t>(y - 1) * grid.info.width + x];
      bytes.append(static_cast<char>(value < 0 ? 255 : value));
    }
  }
  if (image.write(bytes) != bytes.size() || !image.commit()) {
    throw std::runtime_error(image.errorString().toStdString());
  }
  YAML::Node yaml;
  yaml["image"] = image_name.toStdString(); yaml["mode"] = "raw";
  yaml["resolution"] = static_cast<double>(grid.info.resolution);
  const auto & p = grid.info.origin;
  yaml["origin"].push_back(p.position.x); yaml["origin"].push_back(p.position.y);
  yaml["origin"].push_back(2 * std::atan2(p.orientation.z, p.orientation.w));
  yaml["negate"] = 0; yaml["occupied_thresh"] = 0.65; yaml["free_thresh"] = 0.196;
  yaml["frame_id"] = grid.header.frame_id;
  YAML::Emitter emitter; emitter << yaml;
  QSaveFile output(file.absoluteFilePath());
  if (!output.open(QIODevice::WriteOnly) ||
    output.write(emitter.c_str(), emitter.size()) != static_cast<qint64>(emitter.size()) || !output.commit())
  {throw std::runtime_error(output.errorString().toStdString());}
  return file.absoluteFilePath().toStdString();
}
}  // namespace nav2_costmap_panel
