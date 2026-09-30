#include "nav2_costmap_panel/costmap_panel.hpp"

#include <algorithm>
#include <set>
#include <utility>

#include <QComboBox>
#include <QFileDialog>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QToolButton>
#include <QTimer>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <yaml-cpp/yaml.h>

#include "nav2_costmap_panel/layer_card.hpp"
#include "nav2_costmap_panel/parameter_dialog.hpp"
#include "nav2_costmap_panel/mask_editor.hpp"
#include "nav2_costmap_panel/mask_transport.hpp"

namespace nav2_costmap_panel
{
namespace
{
YAML::Node parameterValue(const rclcpp::Parameter & parameter)
{
  YAML::Node node;
  switch (parameter.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL: node = parameter.as_bool(); break;
    case rclcpp::ParameterType::PARAMETER_INTEGER: node = parameter.as_int(); break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE: node = parameter.as_double(); break;
    case rclcpp::ParameterType::PARAMETER_STRING: node = parameter.as_string(); break;
    case rclcpp::ParameterType::PARAMETER_BYTE_ARRAY:
      for (auto value : parameter.as_byte_array()) {node.push_back(value);} break;
    case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY:
      for (auto value : parameter.as_bool_array()) {node.push_back(value);} break;
    case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
      for (auto value : parameter.as_integer_array()) {node.push_back(value);} break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
      for (auto value : parameter.as_double_array()) {node.push_back(value);} break;
    case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
      for (const auto & value : parameter.as_string_array()) {node.push_back(value);} break;
    default: node = YAML::Null; break;
  }
  return node;
}

void insertNested(YAML::Node root, const std::string & name, const YAML::Node & value)
{
  std::size_t begin = 0;
  YAML::Node cursor = root;
  while (true) {
    const auto dot = name.find('.', begin);
    const auto key = name.substr(begin, dot == std::string::npos ? dot : dot - begin);
    if (dot == std::string::npos) {cursor[key] = value; return;}
    cursor = cursor[key];
    begin = dot + 1;
  }
}

YAML::Node costmapYaml(const CostmapInfo & info, const std::string & only_plugin = {})
{
  YAML::Node parameters;
  for (const auto & item : info.parameters) {
    if (!only_plugin.empty() && item.first != only_plugin &&
      item.first.rfind(only_plugin + ".", 0) != 0)
    {
      continue;
    }
    insertNested(parameters, item.first, parameterValue(item.second));
  }
  return parameters;
}
}  // namespace

CostmapPanel::CostmapPanel(QWidget * parent)
: rviz_common::Panel(parent), namespace_box_(new QComboBox(this)),
  content_layout_(new QVBoxLayout), status_label_(new QLabel(this)),
  export_button_(new QToolButton(this))
{
  namespace_box_->setEditable(true);
  namespace_box_->setInsertPolicy(QComboBox::NoInsert);
  namespace_box_->setToolTip(tr("Robot namespace; empty and / select the root namespace"));
  auto * refresh_button = new QPushButton(tr("Refresh"), this);
  auto * header = new QHBoxLayout;
  header->addWidget(new QLabel(tr("Namespace:"), this));
  header->addWidget(namespace_box_, 1);
  header->addWidget(refresh_button);
  auto * content_widget = new QWidget(this);
  content_widget->setObjectName(QStringLiteral("costmapPanelContent"));
  content_widget->setLayout(content_layout_);
  content_layout_->setAlignment(Qt::AlignTop);
  content_layout_->setContentsMargins(4, 8, 4, 8);
  content_layout_->setSpacing(12);
  auto * scroll = new QScrollArea(this);
  scroll->setObjectName(QStringLiteral("costmapPanelScroll"));
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setWidgetResizable(true);
  scroll->setWidget(content_widget);
  export_button_->setText(tr("Export"));
  export_button_->setPopupMode(QToolButton::MenuButtonPopup);
  auto * menu = new QMenu(export_button_);
  menu->addAction(tr("Current layer/filter"), this, [this]() {exportYaml(0);});
  menu->addSeparator();
  menu->addAction(tr("Local costmap"), this, [this]() {exportYaml(1);});
  menu->addAction(tr("Global costmap"), this, [this]() {exportYaml(2);});
  menu->addAction(tr("Both costmaps"), this, [this]() {exportYaml(3);});
  export_button_->setMenu(menu);
  connect(export_button_, &QToolButton::clicked, this, [this]() {exportYaml(3);});
  auto * layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 10, 10, 10);
  layout->setSpacing(8);
  layout->addLayout(header);
  layout->addWidget(status_label_);
  layout->addWidget(scroll, 1);
  auto * footer = new QHBoxLayout;
  auto * mask_button = new QPushButton(tr("Edit filter mask"), this);
  footer->addWidget(mask_button); footer->addWidget(export_button_);
  layout->addLayout(footer);
  connect(mask_button, &QPushButton::clicked, this, [this]() {
    openMask(CostmapManager::costmapNode(namespace_box_->currentText().toStdString(), "global"), {});
  });
  connect(refresh_button, &QPushButton::clicked, this, &CostmapPanel::refresh);
  connect(namespace_box_->lineEdit(), &QLineEdit::returnPressed, this, &CostmapPanel::refresh);
  setStyleSheet(QStringLiteral(
    "QWidget#costmapPanelContent, QScrollArea#costmapPanelScroll,"
    " QScrollArea#costmapPanelScroll > QWidget > QWidget { background-color: transparent; }"
    "QScrollArea#costmapPanelScroll { border: none; }"
    "QGroupBox { background-color: transparent; font-weight: 700;"
    " border: 1px solid palette(mid); border-radius: 7px;"
    " margin-top: 10px; padding-top: 10px; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }"
    "QFrame#costmapLayerCard { border: 1px solid palette(mid); border-radius: 7px; }"
    "QFrame#costmapLayerCard[active=\"true\"] { background-color: transparent;"
    " border-left: 4px solid #3daee9; color: palette(text); }"
    "QFrame#costmapLayerCard[active=\"false\"] { background-color: rgba(127, 127, 127, 35);"
    " border-left: 4px solid palette(mid); color: palette(mid); }"));
}

CostmapPanel::~CostmapPanel()
{
  // Editors must detach their tools/displays while their ROS managers still exist.
  if (mask_editor_) {delete mask_editor_.data();}
}

void CostmapPanel::onInitialize()
{
  auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  manager_ = std::make_unique<CostmapManager>(node, this);
  mask_transport_ = std::make_unique<MaskTransport>(node, this);
  connect(manager_.get(), &CostmapManager::costmapsChanged, this, &CostmapPanel::rebuild);
  connect(manager_.get(), &CostmapManager::operationFailed, this, [this](const QString & reason) {
    QMessageBox::warning(this, tr("Costmap parameter update failed"), reason);
  });
  discoverNamespaces();
  refresh();
}

void CostmapPanel::discoverNamespaces()
{
  if (!manager_) {return;}
  const auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  std::set<std::string> namespaces;
  const std::string local_suffix = "/local_costmap/local_costmap";
  const std::string global_suffix = "/global_costmap/global_costmap";
  for (const auto & entry : node->get_node_graph_interface()->get_node_names_and_namespaces()) {
    std::string full = entry.second == "/" ? "/" + entry.first : entry.second + "/" + entry.first;
    for (const auto & suffix : {local_suffix, global_suffix}) {
      if (full.size() >= suffix.size() && full.compare(full.size() - suffix.size(), suffix.size(), suffix) == 0) {
        std::string ns = full.substr(0, full.size() - suffix.size());
        namespaces.insert(ns.empty() ? "/" : ns);
      }
    }
  }
  const QString current = namespace_box_->currentText();
  namespace_box_->clear();
  namespace_box_->addItem(QStringLiteral("/"));
  for (const auto & ns : namespaces) {if (ns != "/") namespace_box_->addItem(QString::fromStdString(ns));}
  namespace_box_->setEditText(current.isEmpty() ? QStringLiteral("/") : current);
}

void CostmapPanel::refresh()
{
  if (!manager_) {return;}
  discoverNamespaces();
  status_label_->setText(tr("Discovering costmap parameters..."));
  manager_->refresh(namespace_box_->currentText().toStdString());
}

void CostmapPanel::rebuild()
{
  const bool any = manager_->local().available || manager_->global().available;
  const bool root_selected =
    CostmapManager::normalizeNamespace(namespace_box_->currentText().toStdString()).empty();
  if (!any && manager_->discoveryComplete() && root_selected && namespace_box_->count() > 1) {
    namespace_box_->setCurrentIndex(1);
    status_label_->setText(
      tr("No root costmap found; discovering %1...").arg(namespace_box_->currentText()));
    QTimer::singleShot(0, this, &CostmapPanel::refresh);
    return;
  }

  while (QLayoutItem * item = content_layout_->takeAt(0)) {
    delete item->widget();
    delete item;
  }
  buildCostmap(tr("GLOBAL COSTMAP"), manager_->global(), content_layout_);
  buildCostmap(tr("LOCAL COSTMAP"), manager_->local(), content_layout_);
  status_label_->setText(any ? QString() : tr("No costmap parameter services are currently available."));
  export_button_->setEnabled(any);
}

void CostmapPanel::buildCostmap(const QString & title, const CostmapInfo & info, QVBoxLayout * layout)
{
  auto * box = new QGroupBox(title, this);
  auto * box_layout = new QVBoxLayout(box);
  box_layout->setContentsMargins(10, 14, 10, 10);
  box_layout->setSpacing(7);
  if (!info.available) {
    auto * unavailable = new QLabel(
      tr("Unavailable: %1").arg(QString::fromStdString(info.error)), box);
    unavailable->setWordWrap(true); box_layout->addWidget(unavailable);
  } else {
    auto add = [this, &info, box_layout, box](const QString & heading, const auto & plugins) {
        auto * label = new QLabel(heading, box); label->setStyleSheet(QStringLiteral("font-weight: bold;"));
        box_layout->addWidget(label);
        if (plugins.empty()) {box_layout->addWidget(new QLabel(tr("None configured"), box));}
        for (const auto & plugin : plugins) {
          auto * card = new LayerCard(plugin, box);
          connect(card, &LayerCard::toggleRequested, this, [this, &info, plugin](bool enabled) {
            manager_->setEnabled(info.node_name, plugin.name, enabled, plugin.is_filter);
          });
          connect(card, &LayerCard::settingsRequested, this, [this, &info, plugin]() {
            openSettings(info.node_name, plugin);
          });
          connect(card, &LayerCard::maskEditRequested, this, [this, &info, plugin]() {
            openMask(info.node_name, plugin.name);
          });
          box_layout->addWidget(card);
        }
      };
    add(tr("Layers"), info.plugins);
    add(tr("Filters"), info.filters);
  }
  layout->addWidget(box);
}

void CostmapPanel::openSettings(const std::string & node_name, const CostmapPluginInfo & plugin)
{
  selected_node_ = node_name;
  selected_plugin_ = plugin.name;
  auto * dialog = new ParameterDialog(manager_->parameters(), node_name, plugin.name, this);
  dialog->setAttribute(Qt::WA_DeleteOnClose);
  connect(dialog, &ParameterDialog::applied, this, [this, node_name]() {
    manager_->reloadCostmap(node_name);
  });
  dialog->open();
}

void CostmapPanel::openMask(const std::string & node_name, const std::string & plugin)
{
  if (!manager_ || !mask_transport_) {return;}
  // One editor owns the panel's active subscriptions and drawing tool at a time.
  if (mask_editor_) {mask_editor_->show(); mask_editor_->raise(); mask_editor_->activateWindow(); return;}
  auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  mask_editor_ = new MaskEditor(getDisplayContext(), node, mask_transport_.get(),
    manager_->parameters(), node_name, plugin, this);
  mask_editor_->setAttribute(Qt::WA_DeleteOnClose);
  mask_editor_->show();
}

void CostmapPanel::exportYaml(int scope)
{
  YAML::Node root;
  auto add = [&root](const CostmapInfo & info, const std::string & kind) {
      if (info.available) {root[kind + "_costmap"][kind + "_costmap"]["ros__parameters"] = costmapYaml(info);}
    };
  if (scope == 0) {
    const CostmapInfo * info = selected_node_ == manager_->local().node_name ? &manager_->local() :
      selected_node_ == manager_->global().node_name ? &manager_->global() : nullptr;
    if (!info || selected_plugin_.empty()) {
      QMessageBox::information(this, tr("Export"), tr("Open a layer or filter settings dialog first.")); return;
    }
    root = costmapYaml(*info, selected_plugin_);
  } else {
    if (scope == 1 || scope == 3) {add(manager_->local(), "local");}
    if (scope == 2 || scope == 3) {add(manager_->global(), "global");}
  }
  const QString filename = QFileDialog::getSaveFileName(
    this, tr("Export costmap YAML"), QStringLiteral("costmaps.yaml"), tr("YAML files (*.yaml *.yml)"));
  if (filename.isEmpty()) {return;}
  QFile file(filename);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
    QMessageBox::warning(this, tr("Export failed"), file.errorString()); return;
  }
  YAML::Emitter emitter; emitter.SetIndent(2); emitter << root;
  file.write(emitter.c_str()); file.write("\n");
}

void CostmapPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue(QStringLiteral("namespace"), namespace_box_->currentText());
}

void CostmapPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString value;
  if (config.mapGetString(QStringLiteral("namespace"), &value)) {namespace_box_->setEditText(value);}
}

}  // namespace nav2_costmap_panel

PLUGINLIB_EXPORT_CLASS(nav2_costmap_panel::CostmapPanel, rviz_common::Panel)
