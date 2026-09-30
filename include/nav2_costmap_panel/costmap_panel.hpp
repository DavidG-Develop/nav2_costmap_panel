#pragma once

#include <memory>
#include <string>

#include <rviz_common/panel.hpp>
#include <QPointer>

#include "nav2_costmap_panel/costmap_manager.hpp"

class QComboBox;
class QLabel;
class QToolButton;
class QVBoxLayout;

namespace nav2_costmap_panel
{
class MaskEditor;
class MaskTransport;

class CostmapPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit CostmapPanel(QWidget * parent = nullptr);
  ~CostmapPanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private:
  void refresh();
  void rebuild();
  void buildCostmap(const QString & title, const CostmapInfo & info, QVBoxLayout * layout);
  void openSettings(const std::string & node_name, const CostmapPluginInfo & plugin);
  void exportYaml(int scope);
  void discoverNamespaces();
  void openMask(const std::string & node_name, const std::string & plugin);

  QComboBox * namespace_box_;
  QVBoxLayout * content_layout_;
  QLabel * status_label_;
  QToolButton * export_button_;
  std::unique_ptr<CostmapManager> manager_;
  std::unique_ptr<MaskTransport> mask_transport_;
  QPointer<MaskEditor> mask_editor_;
  std::string selected_node_;
  std::string selected_plugin_;
};

}  // namespace nav2_costmap_panel
