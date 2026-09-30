#pragma once

#include <QFrame>

#include "nav2_costmap_panel/types.hpp"

class QLabel;
class QToolButton;

namespace nav2_costmap_panel
{

class LayerCard : public QFrame
{
  Q_OBJECT

public:
  explicit LayerCard(const CostmapPluginInfo & plugin, QWidget * parent = nullptr);
  void setPlugin(const CostmapPluginInfo & plugin);

Q_SIGNALS:
  void toggleRequested(bool enabled);
  void settingsRequested();
  void maskEditRequested();

protected:
  void mouseReleaseEvent(QMouseEvent * event) override;

private:
  CostmapPluginInfo plugin_;
  QLabel * name_label_;
  QLabel * type_label_;
  QLabel * modified_label_;
  QToolButton * settings_button_;
  QToolButton * mask_button_;
};

}  // namespace nav2_costmap_panel
