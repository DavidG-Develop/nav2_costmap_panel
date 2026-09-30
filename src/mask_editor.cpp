#include "nav2_costmap_panel/mask_editor.hpp"

#include <algorithm>
#include <cmath>
#include <set>

#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTimer>
#include <QUuid>
#include <QVBoxLayout>
#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/visualization_manager.hpp>

#include "nav2_costmap_panel/mask_canvas.hpp"
#include "nav2_costmap_panel/mask_io.hpp"
#include "nav2_costmap_panel/parameter_dialog.hpp"

namespace nav2_costmap_panel
{
MaskEditor::MaskEditor(rviz_common::DisplayContext * context, rclcpp::Node::SharedPtr node,
  MaskTransport * transport, ParameterManager * parameters,
  std::string costmap_node, std::string plugin, QWidget * parent)
: QDialog(parent), context_(context), node_(std::move(node)), transport_(transport),
  parameters_(parameters), costmap_node_(std::move(costmap_node)), plugin_(std::move(plugin))
{
  setWindowTitle(tr("%1 — filter mask editor").arg(plugin_.empty() ? tr("Raster") : QString::fromStdString(plugin_)));
  setModal(false); resize(980, 760);
  auto * layout = new QVBoxLayout(this);
  auto * topics = new QHBoxLayout;
  mask_topic_ = new QComboBox(this); mask_topic_->setEditable(true);
  mask_topic_->setObjectName("maskTopic");
  for (const auto & topic : node_->get_topic_names_and_types()) {
    if (std::find(topic.second.begin(), topic.second.end(), "nav_msgs/msg/OccupancyGrid") != topic.second.end()) {
      mask_topic_->addItem(QString::fromStdString(topic.first));
    }
  }
  mask_topic_->setCurrentIndex(-1);
  auto * connect_button = new QPushButton(tr("Load topic"), this);
  connect_button->setObjectName("loadMaskButton");
  auto * open = new QPushButton(tr("Open mask YAML"), this);
  auto * new_mask = new QPushButton(tr("New from map"), this);
  topics->addWidget(new QLabel(tr("Mask:"), this)); topics->addWidget(mask_topic_, 1);
  topics->addWidget(connect_button); topics->addWidget(open); topics->addWidget(new_mask);
  layout->addLayout(topics);
  auto * info = new QHBoxLayout;
  info_topic_ = new QLineEdit(this); info_topic_->setPlaceholderText(tr("CostmapFilterInfo topic (optional)"));
  auto * info_connect = new QPushButton(tr("Discover mask"), this);
  auto * plugin_settings = new QPushButton(tr("Filter parameters"), this);
  plugin_settings->setEnabled(!plugin_.empty());
  auto * info_settings = new QPushButton(tr("Info server parameters"), this);
  info->addWidget(info_topic_, 1); info->addWidget(info_connect);
  info->addWidget(plugin_settings); info->addWidget(info_settings); layout->addLayout(info);
  geometry_ = new QLabel(tr("Load an existing mask, or use a map's geometry to create an empty mask."), this);
  layout->addWidget(geometry_);
  auto * tools = new QHBoxLayout;
  mode_ = new QComboBox(this);
  mode_->setObjectName("maskEditMode");
  mode_->addItems({tr("Polygon"), tr("Select region"), tr("Brush"), tr("Eraser"), tr("Edit vertices")});
  mode_->setCurrentIndex(1);
  auto * finish = new QPushButton(tr("Finish polygon"), this);
  auto * paint = new QPushButton(tr("Paint selection"), this);
  paint->setObjectName("paintSelectionButton");
  auto * erase = new QPushButton(tr("Erase selection"), this);
  auto * clear = new QPushButton(tr("Clear selection"), this);
  tools->addWidget(mode_); tools->addWidget(finish);
  tools->addWidget(paint); tools->addWidget(erase); tools->addWidget(clear); layout->addLayout(tools);
  auto * values = new QHBoxLayout;
  encoding_ = new QComboBox(this);
  encoding_->addItems({tr("Keepout"), tr("Speed (%)"), tr("Speed (m/s)"), tr("Binary"), tr("Zone state"), tr("Raw cells")});
  value_ = new QSpinBox(this); value_->setRange(-1, 100); value_->setValue(100);
  value_->setObjectName("maskCellValue");
  value_->setToolTip(tr("Mask cell value. -1 is unknown. The encoding controls depend on filter information."));
  erase_value_ = new QSpinBox(this); erase_value_->setRange(-1, 100); erase_value_->setValue(0);
  erase_value_->setToolTip(tr("Value used to erase a zone. Choose the neutral value for your filter; erased raster cells cannot recover hidden historical data."));
  radius_ = new QDoubleSpinBox(this); radius_->setRange(0.01, 20); radius_->setValue(0.15); radius_->setSuffix(tr(" m"));
  physical_ = new QDoubleSpinBox(this); physical_->setRange(0, 10000); physical_->setDecimals(3); physical_->setEnabled(false);
  base_ = new QDoubleSpinBox(this); multiplier_ = new QDoubleSpinBox(this);
  for (auto * box : {base_, multiplier_}) {box->setRange(-10000, 10000); box->setDecimals(6);}
  multiplier_->setValue(1);
  base_->setToolTip(tr("Encoding coefficient for painting only; changing it does not configure a running info server."));
  multiplier_->setToolTip(base_->toolTip());
  values->addWidget(encoding_); values->addWidget(new QLabel(tr("Cell:"), this)); values->addWidget(value_);
  values->addWidget(new QLabel(tr("Erase:"), this)); values->addWidget(erase_value_);
  values->addWidget(new QLabel(tr("Radius:"), this)); values->addWidget(radius_);
  values->addWidget(new QLabel(tr("Limit:"), this)); values->addWidget(physical_); layout->addLayout(values);
  auto * coefficients = new QHBoxLayout;
  coefficients->addWidget(new QLabel(tr("Encoding: value = base + multiplier × cell"), this));
  coefficients->addWidget(base_); coefficients->addWidget(multiplier_);
  coefficients->addStretch();
  undo_button_ = new QPushButton(tr("Undo"), this); undo_button_->setShortcut(QKeySequence::Undo);
  redo_button_ = new QPushButton(tr("Redo"), this); redo_button_->setShortcut(QKeySequence::Redo);
  auto * fit = new QPushButton(tr("Fit mask"), this);
  coefficients->addWidget(undo_button_); coefficients->addWidget(redo_button_); coefficients->addWidget(fit);
  layout->addLayout(coefficients);
  canvas_ = new MaskCanvas(this); layout->addWidget(canvas_, 1);
  auto * background_row = new QHBoxLayout;
  background_topic_ = new QLineEdit(QString::fromStdString(resolveTopic("map")), this);
  auto * load_background = new QPushButton(tr("Load map background"), this);
  background_row->addWidget(new QLabel(tr("Map:"), this));
  background_row->addWidget(background_topic_, 1); background_row->addWidget(load_background);
  layout->addLayout(background_row);
  connect(load_background, &QPushButton::clicked, this, &MaskEditor::connectBackground);
  connect(transport_, &MaskTransport::backgroundReceived, this,
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
      try {
        canvas_->setBackground(*grid);
        if (!model_.empty() && grid->header.frame_id != model_.grid().header.frame_id) {
          status_->setText(tr("Map and mask frames differ. Select a map in the mask frame; background was hidden."));
        }
      } catch (const std::exception & error) {status_->setText(QString::fromUtf8(error.what()));}
    });
  canvas_->setObjectName("maskCanvas");
  auto * delivery = new QHBoxLayout;
  delivery_ = new QComboBox(this); delivery_->addItems({tr("Existing mask server"), tr("RViz session publisher")});
  source_service_ = new QLineEdit(this); source_service_->setPlaceholderText(tr("Mask server /load_map service"));
  server_path_ = new QLineEdit(this); server_path_->setPlaceholderText(tr("Exported YAML path inside navigation container"));
  saver_service_ = new QComboBox(this); saver_service_->setEditable(true);
  for (const auto & service : transport_->saverServices()) {saver_service_->addItem(QString::fromStdString(service));}
  saver_service_->setToolTip(tr("MapSaver must run in Nav2's filesystem environment. Required for persistent Apply."));
  auto * find_source = new QPushButton(tr("Find server"), this);
  delivery->addWidget(delivery_); delivery->addWidget(source_service_, 1); delivery->addWidget(find_source);
  layout->addLayout(delivery); layout->addWidget(new QLabel(tr("Mask YAML path (Nav2 filesystem):"), this)); layout->addWidget(server_path_);
  layout->addWidget(new QLabel(tr("MapSaver SaveMap service (required for persistent Apply):"), this)); layout->addWidget(saver_service_);
  allow_override_ = new QCheckBox(tr("Allow session publishing alongside an existing source (it may overwrite edits on reload/restart)"), this);
  allow_override_->setObjectName("allowMaskOverride");
  layout->addWidget(allow_override_);
  status_ = new QLabel(this); status_->setWordWrap(true); status_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  status_->setObjectName("maskStatus");
  layout->addWidget(status_);
  auto * buttons = new QHBoxLayout;
  auto * reload = new QPushButton(tr("Reload mask"), this);
  auto * save = new QPushButton(tr("Export mask"), this);
  apply_button_ = new QPushButton(tr("Apply"), this);
  apply_button_->setObjectName("applyMaskButton");
  auto * close = new QPushButton(tr("Close"), this);
  buttons->addWidget(reload); buttons->addWidget(save); buttons->addStretch();
  buttons->addWidget(apply_button_); buttons->addWidget(close); layout->addLayout(buttons);

  connect(connect_button, &QPushButton::clicked, this, &MaskEditor::connectMask);
  connect(info_connect, &QPushButton::clicked, this, &MaskEditor::connectInfo);
  connect(find_source, &QPushButton::clicked, this, &MaskEditor::selectSource);
  connect(finish, &QPushButton::clicked, this, &MaskEditor::finishPolygon);
  connect(paint, &QPushButton::clicked, this, [this]() {paintSelection();});
  connect(erase, &QPushButton::clicked, this, &MaskEditor::eraseSelection);
  connect(clear, &QPushButton::clicked, this, &MaskEditor::clearSelection);
  connect(fit, &QPushButton::clicked, canvas_, &MaskCanvas::fitMask);
  connect(close, &QPushButton::clicked, this, &MaskEditor::reject);
  connect(save, &QPushButton::clicked, this, [this]() {saveMask();});
  connect(apply_button_, &QPushButton::clicked, this, &MaskEditor::apply);
  connect(undo_button_, &QPushButton::clicked, this, [this]() {clearSelection(); model_.undo(); redraw_ = true;});
  connect(redo_button_, &QPushButton::clicked, this, [this]() {clearSelection(); model_.redo(); redraw_ = true;});
  connect(reload, &QPushButton::clicked, this, [this]() {
    if (model_.dirty() && QMessageBox::question(this, tr("Reload mask"), tr("Discard staged mask edits?")) != QMessageBox::Yes) {return;}
    if (external_) {loadGrid(*external_); external_.reset();}
    else {connectMask();}
  });
  connect(open, &QPushButton::clicked, this, [this]() {
    if (model_.dirty() && QMessageBox::question(this, tr("Open mask"), tr("Discard staged mask edits?")) != QMessageBox::Yes) {return;}
    const auto file = QFileDialog::getOpenFileName(this, tr("Open filter mask"), {}, tr("Map YAML (*.yaml *.yml)"));
    if (file.isEmpty()) {return;}
    try {
      auto grid = readMask(file.toStdString(), {});
      transport_->disconnectEditor(); awaiting_ = false; last_received_.reset();
      loadGrid(grid); saved_yaml_ = file.toStdString(); new_mask_ = true; refreshView();
    }
    catch (const std::exception & error) {status_->setText(QString::fromUtf8(error.what()));}
  });
  connect(new_mask, &QPushButton::clicked, this, [this]() {
    if (model_.dirty() && QMessageBox::question(this, tr("New mask"), tr("Discard staged mask edits?")) != QMessageBox::Yes) {return;}
    bool ok = false;
    const auto topic = QInputDialog::getText(this, tr("Reference map"), tr("OccupancyGrid topic used for geometry:"), QLineEdit::Normal,
      QString::fromStdString(resolveTopic("map")), &ok);
    if (!ok || topic.isEmpty()) {return;}
    if (mask_topic_->currentText().isEmpty()) {mask_topic_->setEditText(QString::fromStdString(resolveTopic("edited_filter_mask")));}
    try {
      const auto resolved = resolveTopic(topic.toStdString());
      clearSelection(); awaiting_ = true; last_received_.reset(); ++connection_generation_;
      transport_->disconnectEditor(); transport_->subscribeMask(resolved, true);
    } catch (const std::exception & error) {awaiting_ = false; status_->setText(QString::fromUtf8(error.what())); return;}
    const auto generation = connection_generation_;
    QTimer::singleShot(10000, this, [this, generation]() {
      if (awaiting_ && generation == connection_generation_) {status_->setText(tr("No reference map received. Check topic, namespace, and QoS."));}
    });
  });
  connect(plugin_settings, &QPushButton::clicked, this, [this]() {openNodeParameters(costmap_node_, plugin_);});
  connect(info_settings, &QPushButton::clicked, this, [this]() {
    try {
      const auto endpoints = node_->get_publishers_info_by_topic(resolveTopic(info_topic_->text().toStdString()));
      std::set<std::string> nodes;
      for (const auto & endpoint : endpoints) {
        nodes.insert((endpoint.node_namespace() == "/" ? std::string{} : endpoint.node_namespace()) + "/" + endpoint.node_name());
      }
      if (nodes.size() != 1) {status_->setText(tr("Choose an info topic with exactly one publisher to edit its server parameters.")); return;}
      openNodeParameters(*nodes.begin(), {});
    } catch (const std::exception & error) {status_->setText(QString::fromUtf8(error.what()));}
  });
  connect(canvas_, &MaskCanvas::pointerEvent, this, &MaskEditor::pointerEvent);
  connect(canvas_, &MaskCanvas::finishRequested, this, &MaskEditor::finishPolygon);
  connect(canvas_, &MaskCanvas::cancelRequested, this, &MaskEditor::clearSelection);
  connect(canvas_, &MaskCanvas::deleteRequested, this, &MaskEditor::eraseSelection);
  connect(transport_, &MaskTransport::maskReceived, this, &MaskEditor::receiveMask);
  connect(transport_, &MaskTransport::status, status_, &QLabel::setText);
  connect(transport_, &MaskTransport::infoReceived, this, [this](QString topic, int type, double base, double multiplier) {
    try {
    if (awaiting_ || model_.empty()) {
      const QSignalBlocker blocker(encoding_);
      encoding_->setCurrentIndex(type >= 0 && type <= 4 ? type : 5);
      base_->setValue(base); multiplier_->setValue(multiplier);
      base_->setReadOnly(true); multiplier_->setReadOnly(true);
      mask_topic_->setEditText(QString::fromStdString(resolveTopic(topic.toStdString()))); connectMask();
      physical_->setEnabled(type == 1 || type == 2);
    } else {status_->setText(tr("Filter metadata changed externally. Discover the mask again to reload its encoding."));}
    } catch (const std::exception & error) {awaiting_ = false; status_->setText(QString::fromUtf8(error.what()));}
  });
  connect(transport_, &MaskTransport::operationFinished, this,
    [this](bool success, const QString & message, nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
      awaiting_ = false; setEnabled(true); status_->setText(message);
      if (success && grid && grid->data == model_.grid().data && MaskModel::sameGeometry(*grid, model_.grid())) {
        model_.endEdit();
        model_.markCommitted(); new_mask_ = false; external_.reset();
        clearSelection();
      }
      refreshView();
    });
  auto update_limit = [this]() {
      const bool speed = encoding_->currentIndex() == 1 || encoding_->currentIndex() == 2;
      physical_->setEnabled(speed);
      physical_->setSuffix(encoding_->currentIndex() == 1 ? tr(" %") : tr(" m/s"));
      const QSignalBlocker blocker(physical_);
      physical_->setValue(value_->value() == 0 ? 0 : base_->value() + multiplier_->value() * value_->value());
    };
  connect(encoding_, qOverload<int>(&QComboBox::currentIndexChanged), this, [update_limit](int) {update_limit();});
  connect(value_, qOverload<int>(&QSpinBox::valueChanged), this, [update_limit](int) {update_limit();});
  connect(base_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [update_limit](double) {update_limit();});
  connect(multiplier_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [update_limit](double) {update_limit();});
  connect(physical_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double limit) {
    if (limit == 0) {value_->setValue(0); return;}
    if (std::abs(multiplier_->value()) < 1e-9) {status_->setText(tr("A zero multiplier cannot encode different speed limits.")); return;}
    const double cell = (limit - base_->value()) / multiplier_->value();
    if (!std::isfinite(cell) || cell < 1 || cell > 100) {
      status_->setText(tr("That limit is outside this mask's encoding range (nonzero cells 1–100).")); return;
    }
    value_->setValue(std::lround(cell));
    status_->setText(tr("Encoded limit: %1 (cell %2)").arg(base_->value() + multiplier_->value() * value_->value()).arg(value_->value()));
  });

  if (context_) {
    if (auto * manager = dynamic_cast<rviz_common::VisualizationManager *>(context_)) {
      display_group_ = context_->getRootDisplayGroup();
      preview_display_ = manager->createDisplay("rviz_default_plugins/Map", tr("Filter mask preview"), false);
      if (preview_display_) {
        preview_display_->setShouldBeSaved(false);
        const auto topic = std::string(node_->get_fully_qualified_name()) + "/filter_mask_preview_" +
          QUuid::createUuid().toString(QUuid::WithoutBraces).remove('-').toStdString();
        preview_publisher_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(topic, rclcpp::QoS(1).reliable().transient_local());
        preview_display_->subProp("Topic")->setValue(QString::fromStdString(topic));
        preview_display_->subProp("Alpha")->setValue(0.35f); preview_display_->setEnabled(true);
      }
    }
  }
  auto * timer = new QTimer(this); timer->setInterval(75);
  connect(timer, &QTimer::timeout, this, [this]() {if (redraw_) {redraw_ = false; refreshView();}}); timer->start();
  refreshView();
  if (!plugin_.empty() && parameters_) {
    QPointer<MaskEditor> self(this);
    parameters_->loadPrefix(costmap_node_, plugin_, [self](std::vector<ParameterInfo> parameters, const std::string & error) {
      if (!self) {return;}
      QMetaObject::invokeMethod(self, [self, parameters = std::move(parameters), error]() {
        if (!self) {return;}
        if (!error.empty()) {self->status_->setText(QString::fromStdString(error)); return;}
        for (const auto & parameter : parameters) {
          if (parameter.name == self->plugin_ + ".filter_info_topic" && parameter.value.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
            try {
              self->info_topic_->setText(QString::fromStdString(self->resolveTopic(parameter.value.as_string())));
              self->connectInfo();
            } catch (const std::exception & exception) {
              self->status_->setText(QString::fromUtf8(exception.what()));
            }
            return;
          }
        }
        self->status_->setText(tr("No filter_info_topic parameter. Select a mask topic manually."));
      }, Qt::QueuedConnection);
    });
  }
}

MaskEditor::~MaskEditor()
{
  if (preview_display_ && display_group_) {delete display_group_->takeDisplay(preview_display_);}
  if (transport_) {transport_->disconnectEditor();}
}

void MaskEditor::closeEvent(QCloseEvent * event)
{
  if (transport_ && transport_->busy()) {event->ignore(); return;}
  if (modified() && QMessageBox::question(this, tr("Close mask editor"), tr("Discard unapplied mask edits? Changes already applied to Nav2 are not undone.")) != QMessageBox::Yes) {
    event->ignore(); return;
  }
  event->accept();
}

void MaskEditor::reject() {close();}

std::string MaskEditor::resolveTopic(const std::string & topic) const
{
  if (topic.empty()) {throw std::invalid_argument("Enter a topic name");}
  const auto slash = costmap_node_.rfind('/');
  const auto name = costmap_node_.substr(slash + 1);
  const auto ns = slash == 0 ? std::string("/") : costmap_node_.substr(0, slash);
  const auto expanded = rclcpp::expand_topic_or_service_name(topic, name, ns);
  if (topic.front() == '/') {return expanded;}
  // Prefer the actual endpoint subscribed to by this costmap, including launch remappings.
  for (const auto & entry : node_->get_topic_names_and_types()) {
    if (entry.first.size() < topic.size() || entry.first.compare(entry.first.size() - topic.size(), topic.size(), topic) != 0) {continue;}
    for (const auto & endpoint : node_->get_subscriptions_info_by_topic(entry.first)) {
      if (endpoint.node_name() == name && endpoint.node_namespace() == ns) {return entry.first;}
    }
  }
  return expanded;
}

void MaskEditor::connectMask()
{
  if (!transport_) {return;}
  try {
    if (model_.dirty() && QMessageBox::question(this, tr("Load mask"), tr("Discard staged edits?")) != QMessageBox::Yes) {return;}
    clearSelection(); awaiting_ = true; external_.reset(); last_received_.reset();
    mask_topic_->setEditText(QString::fromStdString(resolveTopic(mask_topic_->currentText().toStdString())));
    transport_->subscribeMask(mask_topic_->currentText().toStdString());
    const auto generation = ++connection_generation_;
    QTimer::singleShot(10000, this, [this, generation]() {
      if (awaiting_ && generation == connection_generation_) {status_->setText(tr("No mask received. Check the topic and whether its server is active. You can also open a mask YAML."));}
    });
  } catch (const std::exception & error) {status_->setText(QString::fromUtf8(error.what()));}
}

void MaskEditor::connectInfo()
{
  try {
    if (modified() && QMessageBox::question(this, tr("Discover mask"), tr("Discard staged edits and load the filter's current mask?")) != QMessageBox::Yes) {return;}
    const auto topic = resolveTopic(info_topic_->text().toStdString());
    awaiting_ = true;
    transport_->disconnectEditor(); last_received_.reset();
    transport_->subscribeInfo(topic);
    const auto generation = ++connection_generation_;
    QTimer::singleShot(10000, this, [this, generation]() {
      if (awaiting_ && generation == connection_generation_) {status_->setText(tr("Filter info or mask was not received. Select the mask topic manually or check the info server."));}
    });
  } catch (const std::exception & error) {status_->setText(QString::fromUtf8(error.what()));}
}

void MaskEditor::receiveMask(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid, bool reference)
{
  try {
    MaskModel::validate(*grid);
    if (!awaiting_ && last_received_ && grid->data == last_received_->data && MaskModel::sameGeometry(*grid, *last_received_)) {return;}
    last_received_ = grid;
    if (awaiting_ && !(transport_ && transport_->busy())) {
      awaiting_ = false;
      if (reference) {
        auto empty = *grid; std::fill(empty.data.begin(), empty.data.end(), erase_value_->value());
        loadGrid(empty); new_mask_ = true; refreshView();
      }
      else {loadGrid(*grid); selectSource();}
    } else if (grid->data == model_.grid().data && MaskModel::sameGeometry(*grid, model_.grid())) {
      return;
    } else if (model_.dirty() || !rings_.empty() || stroke_ || transport_->busy()) {
      external_ = std::move(grid); status_->setText(tr("Mask changed externally. Staged edits were preserved; Reload mask loads the external version."));
    } else {loadGrid(*grid);}
  } catch (const std::exception & error) {awaiting_ = false; status_->setText(QString::fromUtf8(error.what()));}
}

void MaskEditor::loadGrid(const nav_msgs::msg::OccupancyGrid & grid)
{
  outlined_cells_.clear();
  model_.load(grid); clearSelection(); new_mask_ = false; saved_yaml_.clear();
  canvas_->setMask(grid, true); refreshView();
  status_->setText(tr("Loaded mask. Select an existing region or draw a new polygon; edits are staged until Apply."));
  external_.reset();
  connectBackground();
}

void MaskEditor::connectBackground()
{
  try {transport_->subscribeBackground(resolveTopic(background_topic_->text().toStdString()));}
  catch (const std::exception & error) {status_->setText(QString::fromUtf8(error.what()));}
}

void MaskEditor::selectSource()
{
  try {
    const auto selected_saver = saver_service_->currentText();
    saver_service_->clear();
    for (const auto & name : transport_->saverServices()) {saver_service_->addItem(QString::fromStdString(name));}
    if (!selected_saver.isEmpty()) {saver_service_->setEditText(selected_saver);}
    const auto service = transport_->sourceService(resolveTopic(mask_topic_->currentText().toStdString()));
    source_service_->setText(QString::fromStdString(service));
    delivery_->setCurrentIndex(service.empty() ? 1 : 0);
    if (!service.empty() && parameters_ && service != discovered_service_) {
      discovered_service_ = service;
      const auto slash = service.rfind('/');
      const auto server = service.substr(0, slash);
      QPointer<MaskEditor> self(this);
      parameters_->loadNamed(server, {"yaml_filename"},
        [self, service](std::vector<ParameterInfo> values, const std::string & error) {
          if (!self) {return;}
          QMetaObject::invokeMethod(self, [self, service, values = std::move(values), error]() {
            if (!self || self->source_service_->text().toStdString() != service) {return;}
            if (!error.empty() || values.empty() ||
              values.front().value.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
              values.front().value.as_string().empty()) {
              self->status_->setText(tr("Could not read mask server yaml_filename. Enter the server YAML path before Apply."));
              self->discovered_service_.clear(); return;
            }
            const auto path = QString::fromStdString(values.front().value.as_string());
            if (self->server_path_->text().isEmpty()) {self->server_path_->setText(path);}
            self->status_->setText(tr("Mask YAML discovered: %1. Apply uses MapSaver to overwrite it and reloads the server.").arg(path));
          }, Qt::QueuedConnection);
        });
    }
  } catch (const std::exception & error) {status_->setText(QString::fromUtf8(error.what()));}
}

void MaskEditor::refreshView()
{
  const bool loaded = !model_.empty();
  apply_button_->setEnabled(loaded && (model_.dirty() || new_mask_ || !rings_.empty()));
  undo_button_->setEnabled(model_.canUndo()); redo_button_->setEnabled(model_.canRedo());
  if (!loaded) {return;}
  const auto & grid = model_.grid();
  geometry_->setText(tr("Frame: %1 | %2 × %3 cells | %4 m/cell | %5")
    .arg(QString::fromStdString(grid.header.frame_id)).arg(grid.info.width).arg(grid.info.height)
    .arg(grid.info.resolution).arg(model_.dirty() ? tr("modified") : tr("committed")));
  canvas_->setMask(grid); refreshOutline();
  if (outlined_cells_ != grid.data) {
    MaskRings outlines;
    std::vector<bool> visited(grid.data.size(), false);
    std::size_t vertices = 0;
    for (std::size_t i = 0; i < grid.data.size(); ++i) {
      if (visited[i] || grid.data[i] <= 0) {continue;}
      const auto cells = model_.region({static_cast<double>(i % grid.info.width) + 0.5,
        static_cast<double>(i / grid.info.width) + 0.5});
      for (auto cell : cells) {visited[cell] = true;}
      auto boundaries = model_.contours(cells);
      for (auto & boundary : boundaries) {
        vertices += boundary.size(); outlines.push_back(std::move(boundary));
      }
      if (vertices > 100000) {break;}
    }
    canvas_->setRegions(outlines); outlined_cells_ = grid.data;
  }
  if (preview_publisher_) {auto preview = grid; preview.header.stamp = node_->now(); preview_publisher_->publish(preview);}
}

void MaskEditor::refreshOutline()
{
  canvas_->setRings(rings_, closed_);
}

void MaskEditor::clearSelection()
{
  model_.cancelEdit(); stroke_ = false; rings_.clear(); selected_cells_.clear(); closed_ = false;
  geometry_edited_ = false;
  drag_ring_ = drag_vertex_ = -1; refreshOutline(); redraw_ = true;
}

void MaskEditor::pointerEvent(QPointF point, int phase)
{
  if (model_.empty() || (transport_ && transport_->busy())) {return;}
  const MaskPoint p{point.x(), point.y()};
  try {
    if (phase == 2) {
      if (stroke_) {model_.endEdit(); stroke_ = false; redraw_ = true;}
      drag_ring_ = drag_vertex_ = -1; return;
    }
    const int mode = mode_->currentIndex();
    if (mode == 2 || mode == 3) {
      if (phase == 0) {clearSelection(); model_.beginEdit(); stroke_ = true; previous_ = p;}
      if (stroke_) {model_.brush(previous_, p, radius_->value() / model_.grid().info.resolution,
        mode == 3 ? erase_value_->value() : value_->value()); previous_ = p; redraw_ = true;}
      return;
    }
    if (mode == 1 && phase == 0) {
      clearSelection(); selected_cells_ = model_.region(p); rings_ = model_.contours(selected_cells_); closed_ = true;
      if (!selected_cells_.empty()) {value_->setValue(model_.grid().data[selected_cells_[0]]);}
      if (!rings_.empty()) {mode_->setCurrentIndex(4);}
      status_->setText(tr("Selected %1 cells with %2 boundaries. Paint changes its value; Edit vertices reshapes it; Erase deletes it.")
        .arg(selected_cells_.size()).arg(rings_.size()));
      refreshOutline(); return;
    }
    if (mode == 0 && phase == 0) {
      if (closed_) {clearSelection();}
      if (rings_.empty()) {rings_.emplace_back();}
      geometry_edited_ = true;
      if (rings_[0].empty() || std::hypot(rings_[0].back().x - p.x, rings_[0].back().y - p.y) > 1e-6) {rings_[0].push_back(p);}
      refreshOutline(); return;
    }
    if (mode == 4) {
      if (phase == 0) {
        double closest = 3.0;
        for (std::size_t r = 0; r < rings_.size(); ++r) {
          for (std::size_t i = 0; i < rings_[r].size(); ++i) {
            const double distance = std::hypot(rings_[r][i].x - p.x, rings_[r][i].y - p.y);
            if (distance < closest) {closest = distance; drag_ring_ = r; drag_vertex_ = i;}
          }
        }
      }
      if (drag_ring_ >= 0) {
        const auto & previous = rings_[drag_ring_][drag_vertex_];
        if (std::hypot(previous.x - p.x, previous.y - p.y) > 1e-6) {
          geometry_edited_ = true; rings_[drag_ring_][drag_vertex_] = p; refreshOutline();
        }
      }
    }
  } catch (const std::exception & error) {model_.cancelEdit(); stroke_ = false; status_->setText(QString::fromUtf8(error.what()));}
}

void MaskEditor::finishPolygon()
{
  if (rings_.empty()) {return;}
  for (const auto & ring : rings_) {
    if (!MaskModel::validPolygon(ring)) {status_->setText(tr("Polygon needs at least three vertices and must not intersect itself.")); return;}
  }
  closed_ = true; mode_->setCurrentIndex(4); refreshOutline();
  status_->setText(tr("Drag vertices to adjust the outline, then Paint selection or Apply."));
}

bool MaskEditor::paintSelection()
{
  if (stroke_) {model_.endEdit(); stroke_ = false;}
  if (model_.empty() || (rings_.empty() && selected_cells_.empty())) {return true;}
  try {
    model_.beginEdit();
    if (!selected_cells_.empty() && !geometry_edited_) {model_.paintCells(selected_cells_, value_->value());}
    else {
      if (!selected_cells_.empty()) {model_.paintCells(selected_cells_, erase_value_->value());}
      model_.paint(rings_, value_->value());
    }
    model_.endEdit();
    rings_.clear(); selected_cells_.clear(); closed_ = false; geometry_edited_ = false; refreshView(); return true;
  } catch (const std::exception & error) {model_.cancelEdit(); status_->setText(QString::fromUtf8(error.what())); return false;}
}

void MaskEditor::eraseSelection()
{
  if (model_.empty()) {return;}
  try {
    model_.beginEdit();
    if (!selected_cells_.empty()) {model_.paintCells(selected_cells_, erase_value_->value());}
    else {model_.paint(rings_, erase_value_->value());}
    model_.endEdit(); rings_.clear(); selected_cells_.clear(); closed_ = false; geometry_edited_ = false; refreshView();
  } catch (const std::exception & error) {model_.cancelEdit(); status_->setText(QString::fromUtf8(error.what()));}
}

bool MaskEditor::saveMask()
{
  if (model_.empty() || !paintSelection()) {return false;}
  auto file = QFileDialog::getSaveFileName(this, tr("Export lossless filter mask"),
    QString::fromStdString(saved_yaml_), tr("Map YAML (*.yaml *.yml)"));
  if (file.isEmpty()) {return false;}
  if (!file.endsWith(".yaml") && !file.endsWith(".yml")) {file += ".yaml";}
  try {
    saved_yaml_ = writeMask(model_.grid(), file.toStdString());
    status_->setText(tr("Exported YAML and raw PGM. This saves edits but does not apply them to Nav2.")); return true;
  } catch (const std::exception & error) {status_->setText(QString::fromUtf8(error.what())); return false;}
}

void MaskEditor::apply()
{
  if (!transport_ || model_.empty() || transport_->busy() || !paintSelection()) {return;}
  if (external_ && QMessageBox::question(this, tr("Mask changed externally"),
      tr("Apply your staged mask over the external update? Reload mask instead to use the external version.")) != QMessageBox::Yes) {return;}
  try {
    const auto topic = resolveTopic(mask_topic_->currentText().toStdString());
    if (delivery_->currentIndex() == 1) {transport_->publish(topic, model_.grid(), allow_override_->isChecked()); return;}
    if (source_service_->text().isEmpty()) {status_->setText(tr("Select the mask server's load_map service first.")); return;}
    if (server_path_->text().isEmpty() || saver_service_->currentText().isEmpty()) {
      status_->setText(tr("Persistent Apply requires a running Nav2 MapSaver and a server-side YAML path. Start map_saver_server in the Nav2 environment, then Find server.")); return;
    }
    awaiting_ = true; setEnabled(false);
    status_->setText(tr("Waiting for mask-server response..."));
    transport_->saveAndReload(topic, saver_service_->currentText().toStdString(), source_service_->text().toStdString(), server_path_->text().toStdString(), model_.grid());
  } catch (const std::exception & error) {awaiting_ = false; setEnabled(true); status_->setText(QString::fromUtf8(error.what()));}
}

void MaskEditor::openNodeParameters(const std::string & node, const std::string & prefix)
{
  if (!parameters_) {return;}
  auto * dialog = new ParameterDialog(parameters_, node, prefix, this);
  dialog->setAttribute(Qt::WA_DeleteOnClose); dialog->open();
}
}  // namespace nav2_costmap_panel
