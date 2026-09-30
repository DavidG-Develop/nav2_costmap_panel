#include "nav2_costmap_panel/layer_card.hpp"

#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QStyle>
#include <QToolButton>
#include <QVBoxLayout>

namespace nav2_costmap_panel
{

LayerCard::LayerCard(const CostmapPluginInfo & plugin, QWidget * parent)
: QFrame(parent), name_label_(new QLabel(this)), type_label_(new QLabel(this)),
  modified_label_(new QLabel(QStringLiteral("●"), this)), settings_button_(new QToolButton(this)),
  mask_button_(new QToolButton(this))
{
  setObjectName(QStringLiteral("costmapLayerCard"));
  setFrameShape(QFrame::StyledPanel);
  setCursor(Qt::PointingHandCursor);
  auto * text = new QVBoxLayout;
  text->setContentsMargins(0, 0, 0, 0);
  text->setSpacing(1);
  text->addWidget(name_label_);
  text->addWidget(type_label_);
  auto * layout = new QHBoxLayout(this);
  layout->setContentsMargins(12, 8, 8, 8);
  layout->setSpacing(8);
  layout->addLayout(text, 1);
  modified_label_->setToolTip(tr("Runtime parameters differ from the initial snapshot"));
  layout->addWidget(modified_label_);
  mask_button_->setText(tr("Mask"));
  mask_button_->setAutoRaise(true);
  mask_button_->setToolTip(tr("Draw polygons and edit this filter's raster mask"));
  layout->addWidget(mask_button_);
  connect(mask_button_, &QToolButton::clicked, this, &LayerCard::maskEditRequested);
  settings_button_->setObjectName(QStringLiteral("layerSettingsButton"));
  settings_button_->setText(QStringLiteral("⚙"));
  settings_button_->setAutoRaise(true);
  settings_button_->setFixedSize(32, 32);
  settings_button_->setStyleSheet(
    QStringLiteral("QToolButton { font-size: 20px; border: none; border-radius: 4px; }"
      "QToolButton:hover { background-color: rgba(127, 127, 127, 45); }"));
  settings_button_->setToolTip(tr("Edit parameters"));
  layout->addWidget(settings_button_);
  connect(settings_button_, &QToolButton::clicked, this, &LayerCard::settingsRequested);
  setPlugin(plugin);
}

void LayerCard::setPlugin(const CostmapPluginInfo & plugin)
{
  plugin_ = plugin;
  mask_button_->setVisible(plugin.is_filter);
  name_label_->setText(QString::fromStdString(plugin.name));
  name_label_->setStyleSheet(QStringLiteral("font-size: 13px; font-weight: 600;"));
  type_label_->setText(
    plugin.type.empty() ? tr("Plugin type parameter unavailable") : QString::fromStdString(plugin.type));
  type_label_->setStyleSheet(QStringLiteral("font-size: 10px;"));
  modified_label_->setVisible(plugin.modified);
  setToolTip(
    plugin.has_enabled_parameter ? tr("Click to enable or disable") :
    tr("This plugin does not expose a Boolean enabled parameter"));
  setEnabled(true);
  setProperty("active", plugin.enabled);
  style()->unpolish(this);
  style()->polish(this);
}

void LayerCard::mouseReleaseEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton && plugin_.has_enabled_parameter &&
    !settings_button_->geometry().contains(event->pos()) &&
    !(mask_button_->isVisible() && mask_button_->geometry().contains(event->pos())))
  {
    Q_EMIT toggleRequested(!plugin_.enabled);
    event->accept();
    return;
  }
  QFrame::mouseReleaseEvent(event);
}

}  // namespace nav2_costmap_panel
