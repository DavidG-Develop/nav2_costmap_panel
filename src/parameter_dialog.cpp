#include "nav2_costmap_panel/parameter_dialog.hpp"

#include <limits>
#include <utility>

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMetaObject>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QPointer>
#include <QScrollArea>
#include <QSpinBox>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <yaml-cpp/yaml.h>

namespace nav2_costmap_panel
{
namespace
{
QPixmap lockPixmap(const QColor & color)
{
  QPixmap pixmap(14, 14);
  pixmap.fill(Qt::transparent);
  QPainter painter(&pixmap);
  painter.setRenderHint(QPainter::Antialiasing);
  QPen pen(color, 1.5);
  painter.setPen(pen);
  painter.setBrush(color);
  painter.drawRoundedRect(QRectF(2.5, 6.0, 9.0, 7.0), 1.2, 1.2);
  painter.setBrush(Qt::NoBrush);
  painter.drawArc(QRectF(4.0, 1.5, 6.0, 8.0), 0, 180 * 16);
  return pixmap;
}

QString arrayText(const rclcpp::Parameter & parameter)
{
  YAML::Emitter out;
  out << YAML::Flow << YAML::BeginSeq;
  switch (parameter.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY:
      for (bool value : parameter.as_bool_array()) {out << value;}
      break;
    case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
      for (auto value : parameter.as_integer_array()) {out << value;}
      break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
      for (auto value : parameter.as_double_array()) {out << value;}
      break;
    case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
      for (const auto & value : parameter.as_string_array()) {out << value;}
      break;
    default: break;
  }
  out << YAML::EndSeq;
  return QString::fromStdString(out.c_str());
}
}  // namespace

ParameterDialog::ParameterDialog(
  ParameterManager * manager, std::string node_name, std::string plugin_name, QWidget * parent)
: QDialog(parent), manager_(manager), node_name_(std::move(node_name)),
  plugin_name_(std::move(plugin_name)), search_(new QLineEdit(this)),
  sections_layout_(nullptr),
  status_(new QLabel(tr("Loading..."), this))
{
  setWindowTitle(tr("%1 parameters").arg(QString::fromStdString(plugin_name_.empty() ? node_name_ : plugin_name_)));
  resize(620, 520);
  auto * layout = new QVBoxLayout(this);
  layout->addWidget(status_);
  search_->setPlaceholderText(tr("Search parameters..."));
  search_->setClearButtonEnabled(true);
  search_->setEnabled(false);
  layout->addWidget(search_);
  auto * tree_controls = new QHBoxLayout;
  tree_controls->addStretch(1);
  auto * expand_all = new QPushButton(tr("Expand all"), this);
  auto * collapse_all = new QPushButton(tr("Collapse all"), this);
  expand_all->setFlat(true);
  collapse_all->setFlat(true);
  tree_controls->addWidget(expand_all);
  tree_controls->addWidget(collapse_all);
  layout->addLayout(tree_controls);
  auto * scroll = new QScrollArea(this);
  scroll->setObjectName(QStringLiteral("parameterScroll"));
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setWidgetResizable(true);
  auto * sections = new QWidget(scroll);
  sections->setObjectName(QStringLiteral("parameterSections"));
  sections_layout_ = new QVBoxLayout(sections);
  sections_layout_->setContentsMargins(4, 4, 4, 4);
  sections_layout_->setSpacing(3);
  sections_layout_->addStretch(1);
  scroll->setWidget(sections);
  layout->addWidget(scroll, 1);
  setStyleSheet(QStringLiteral(
    "QScrollArea#parameterScroll, QScrollArea#parameterScroll > QWidget > QWidget,"
    " QWidget#parameterSections, QWidget#parameterGroup, QWidget#parameterGroupBody,"
    " QWidget#parameterRow, QWidget#parameterLabel { background-color: transparent; }"
    "QScrollArea#parameterScroll { border: none; }"));
  connect(search_, &QLineEdit::textChanged, this, &ParameterDialog::filterParameters);
  connect(expand_all, &QPushButton::clicked, this, [this]() {
    for (const auto & group : group_buttons_) {group.second->setChecked(true);}
  });
  connect(collapse_all, &QPushButton::clicked, this, [this]() {
    for (const auto & group : group_buttons_) {group.second->setChecked(false);}
  });
  auto * buttons = new QDialogButtonBox(
    QDialogButtonBox::Apply | QDialogButtonBox::Cancel, this);
  buttons->button(QDialogButtonBox::Apply)->setEnabled(false);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  connect(buttons->button(QDialogButtonBox::Apply), &QPushButton::clicked, this, &ParameterDialog::apply);
  layout->addWidget(buttons);
  QPointer<ParameterDialog> self(this);
  manager_->loadPrefix(
    node_name_, plugin_name_, [self, buttons](std::vector<ParameterInfo> values, const std::string & error) {
      if (!self) {return;}
      QMetaObject::invokeMethod(
        self, [self, buttons, values = std::move(values), error]() mutable {
          if (!self) {return;}
          self->loaded(std::move(values), error);
          buttons->button(QDialogButtonBox::Apply)->setEnabled(error.empty());
        }, Qt::QueuedConnection);
    });
  QTimer::singleShot(10000, this, [this]() {
    if (!load_finished_) {
      status_->setText(
        tr("Timed out while loading this plugin's parameters. Check the RViz terminal for the last completed stage."));
    }
  });
}

QVBoxLayout * ParameterDialog::group(const QString & name)
{
  const auto found = groups_.find(name);
  if (found != groups_.end()) {return found->second;}
  auto * container = new QWidget(this);
  container->setObjectName(QStringLiteral("parameterGroup"));
  auto * container_layout = new QVBoxLayout(container);
  container_layout->setContentsMargins(0, 0, 0, 0);
  container_layout->setSpacing(0);
  auto * button = new QToolButton(container);
  button->setText(name);
  button->setCheckable(true);
  button->setChecked(name == tr("General"));
  button->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  button->setArrowType(button->isChecked() ? Qt::DownArrow : Qt::RightArrow);
  button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  button->setStyleSheet(QStringLiteral(
    "QToolButton { border: 0; padding: 5px; font-weight: 600; text-align: left; }"));
  auto * body = new QWidget(container);
  body->setObjectName(QStringLiteral("parameterGroupBody"));
  auto * rows = new QVBoxLayout(body);
  rows->setContentsMargins(18, 5, 8, 9);
  rows->setSpacing(5);
  container_layout->addWidget(button);
  container_layout->addWidget(body);
  body->setVisible(button->isChecked());
  sections_layout_->insertWidget(sections_layout_->count() - 1, container);
  connect(button, &QToolButton::toggled, body, &QWidget::setVisible);
  connect(button, &QToolButton::toggled, this, [button](bool expanded) {
    button->setArrowType(expanded ? Qt::DownArrow : Qt::RightArrow);
  });
  groups_[name] = rows;
  group_containers_[name] = container;
  group_buttons_[name] = button;
  return rows;
}

void ParameterDialog::filterParameters(const QString & text)
{
  const QString needle = text.trimmed();
  const std::string plugin_prefix = plugin_name_ + ".";
  std::map<QString, bool> section_matches;
  for (const auto & entry : values_) {
    const std::string relative_name = entry.first.rfind(plugin_prefix, 0) == 0 ?
      entry.first.substr(plugin_prefix.size()) : entry.first;
    const QString name = QString::fromStdString(relative_name);
    const QString description = QString::fromStdString(entry.second.descriptor.description);
    const bool visible = needle.isEmpty() || name.contains(needle, Qt::CaseInsensitive) ||
      description.contains(needle, Qt::CaseInsensitive);
    rows_.at(entry.first)->setVisible(visible);
    section_matches[parameter_sections_.at(entry.first)] |= visible;
  }

  for (const auto & group : group_containers_) {
    const bool matches = section_matches[group.first];
    group.second->setVisible(matches);
    if (!needle.isEmpty() && matches && !group_buttons_.at(group.first)->isChecked()) {
      group_buttons_.at(group.first)->setChecked(true);
    }
  }
}

void ParameterDialog::loaded(std::vector<ParameterInfo> values, const std::string & error)
{
  load_finished_ = true;
  if (!error.empty()) {status_->setText(QString::fromStdString(error)); return;}
  status_->setText(
    tr("Descriptor read-only fields are locked. All other changes are staged until Apply;"
      " runtime support is decided by the running plugin."));
  const std::string prefix = plugin_name_.empty() ? std::string{} : plugin_name_ + ".";
  for (auto & parameter : values) {
    if (parameter.name.rfind(prefix, 0) != 0) {continue;}
    const std::string relative = parameter.name.substr(prefix.size());
    const auto dot = relative.find('.');
    const QString section = dot == std::string::npos ? tr("General") :
      QString::fromStdString(relative.substr(0, dot));
    const QString label = QString::fromStdString(
      dot == std::string::npos ? relative : relative.substr(dot + 1));
    parameter.mutability = parameter.descriptor.read_only ?
      ParameterMutability::kInitializationOnly : ParameterMutability::kUnknown;
    QWidget * editor = makeEditor(parameter);
    const bool editable = parameter.mutability != ParameterMutability::kInitializationOnly;
    editor->setEnabled(editable);
    QString tooltip = QString::fromStdString(parameter.descriptor.description);
    if (!tooltip.isEmpty()) {tooltip += QStringLiteral("\n\n");}
    tooltip += parameter.descriptor.read_only ?
      tr("This parameter is marked read-only by its ROS descriptor.") :
      tr("Runtime mutability is not advertised; the running plugin decides on Apply.");
    editor->setToolTip(tooltip);
    auto * row = new QWidget(this);
    row->setObjectName(QStringLiteral("parameterRow"));
    auto * row_layout = new QHBoxLayout(row);
    row_layout->setContentsMargins(0, 0, 0, 0);
    row_layout->setSpacing(10);
    auto * field_label = new QWidget(row);
    field_label->setObjectName(QStringLiteral("parameterLabel"));
    field_label->setMinimumWidth(190);
    auto * field_label_layout = new QHBoxLayout(field_label);
    field_label_layout->setContentsMargins(0, 0, 0, 0);
    field_label_layout->setSpacing(5);
    if (!editable) {
      auto * lock = new QLabel(field_label);
      lock->setPixmap(lockPixmap(palette().color(QPalette::Mid)));
      lock->setToolTip(tooltip);
      field_label_layout->addWidget(lock);
    }
    auto * field_name = new QLabel(label, field_label);
    field_name->setToolTip(tooltip);
    field_label_layout->addWidget(field_name, 1);
    if (!editable) {
      editor->setStyleSheet(
        QStringLiteral("color: palette(mid); background-color: rgba(127, 127, 127, 35);"));
      field_name->setStyleSheet(QStringLiteral("color: palette(mid);"));
    }
    row_layout->addWidget(field_label);
    row_layout->addWidget(editor, 1);
    group(section)->addWidget(row);
    editors_[parameter.name] = editor;
    rows_[parameter.name] = row;
    parameter_sections_[parameter.name] = section;
    values_[parameter.name] = std::move(parameter);
  }
  if (values_.empty()) {
    status_->setText(tr("No parameters were found below this plugin prefix."));
  } else {
    search_->setEnabled(true);
  }
}

QWidget * ParameterDialog::makeEditor(const ParameterInfo & parameter)
{
  switch (parameter.value.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL: {
      auto * widget = new QCheckBox(this); widget->setChecked(parameter.value.as_bool()); return widget;
    }
    case rclcpp::ParameterType::PARAMETER_INTEGER: {
      auto * widget = new QSpinBox(this);
      widget->setRange(std::numeric_limits<int>::min(), std::numeric_limits<int>::max());
      if (!parameter.descriptor.integer_range.empty()) {
        const auto & range = parameter.descriptor.integer_range.front();
        widget->setRange(
          static_cast<int>(std::max<int64_t>(range.from_value, std::numeric_limits<int>::min())),
          static_cast<int>(std::min<int64_t>(range.to_value, std::numeric_limits<int>::max())));
        if (range.step > 0) {widget->setSingleStep(static_cast<int>(range.step));}
      }
      widget->setValue(static_cast<int>(parameter.value.as_int())); return widget;
    }
    case rclcpp::ParameterType::PARAMETER_DOUBLE: {
      auto * widget = new QDoubleSpinBox(this);
      widget->setDecimals(8); widget->setRange(-1e12, 1e12);
      if (!parameter.descriptor.floating_point_range.empty()) {
        const auto & range = parameter.descriptor.floating_point_range.front();
        widget->setRange(range.from_value, range.to_value);
        if (range.step > 0.0) {widget->setSingleStep(range.step);}
      }
      widget->setValue(parameter.value.as_double()); return widget;
    }
    case rclcpp::ParameterType::PARAMETER_STRING: {
      auto * widget = new QLineEdit(QString::fromStdString(parameter.value.as_string()), this); return widget;
    }
    case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY:
    case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
    case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
      return new QLineEdit(arrayText(parameter.value), this);
    default: {
      auto * unsupported = new QLineEdit(tr("Unsupported parameter type"), this);
      unsupported->setEnabled(false); return unsupported;
    }
  }
}

bool ParameterDialog::editorValue(
  const ParameterInfo & original, rclcpp::Parameter & output, QString & error) const
{
  QWidget * widget = editors_.at(original.name);
  try {
    switch (original.value.get_type()) {
      case rclcpp::ParameterType::PARAMETER_BOOL:
        output = rclcpp::Parameter(original.name, qobject_cast<QCheckBox *>(widget)->isChecked()); break;
      case rclcpp::ParameterType::PARAMETER_INTEGER:
        output = rclcpp::Parameter(original.name, qobject_cast<QSpinBox *>(widget)->value()); break;
      case rclcpp::ParameterType::PARAMETER_DOUBLE:
        output = rclcpp::Parameter(original.name, qobject_cast<QDoubleSpinBox *>(widget)->value()); break;
      case rclcpp::ParameterType::PARAMETER_STRING:
        output = rclcpp::Parameter(original.name, qobject_cast<QLineEdit *>(widget)->text().toStdString()); break;
      case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY: {
        const auto node = YAML::Load(qobject_cast<QLineEdit *>(widget)->text().toStdString());
        output = rclcpp::Parameter(original.name, node.as<std::vector<bool>>()); break;
      }
      case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY: {
        const auto node = YAML::Load(qobject_cast<QLineEdit *>(widget)->text().toStdString());
        output = rclcpp::Parameter(original.name, node.as<std::vector<int64_t>>()); break;
      }
      case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY: {
        const auto node = YAML::Load(qobject_cast<QLineEdit *>(widget)->text().toStdString());
        output = rclcpp::Parameter(original.name, node.as<std::vector<double>>()); break;
      }
      case rclcpp::ParameterType::PARAMETER_STRING_ARRAY: {
        const auto node = YAML::Load(qobject_cast<QLineEdit *>(widget)->text().toStdString());
        output = rclcpp::Parameter(original.name, node.as<std::vector<std::string>>()); break;
      }
      default: return false;
    }
  } catch (const std::exception & exception) {
    error = tr("%1: %2").arg(QString::fromStdString(original.name), exception.what());
    return false;
  }
  return true;
}

void ParameterDialog::apply()
{
  std::vector<rclcpp::Parameter> changed;
  for (const auto & entry : values_) {
    if (entry.second.mutability == ParameterMutability::kInitializationOnly ||
      !editors_.at(entry.first)->isEnabled()) {continue;}
    rclcpp::Parameter value;
    QString error;
    if (!editorValue(entry.second, value, error)) {
      if (!error.isEmpty()) {QMessageBox::warning(this, tr("Invalid value"), error); return;}
      continue;
    }
    if (value != entry.second.value) {changed.push_back(std::move(value));}
  }
  if (changed.empty()) {
    status_->setText(tr("No changes to apply."));
    return;
  }
  QPointer<ParameterDialog> self(this);
  manager_->setAtomically(
    node_name_, changed, [self, changed](bool success, const std::string & reason) {
      if (!self) {return;}
      QMetaObject::invokeMethod(
        self, [self, success, reason, changed]() {
          if (!self) {return;}
          if (!success) {
            bool identified_parameter = false;
            for (const auto & entry : self->editors_) {
              if (reason.find(entry.first) == std::string::npos) {continue;}
              entry.second->setEnabled(false);
              entry.second->setToolTip(
                tr("The running node rejected this parameter as non-dynamic: %1")
                .arg(QString::fromStdString(reason)));
              entry.second->setStyleSheet(
                QStringLiteral("color: palette(mid); background: palette(alternate-base);"));
              identified_parameter = true;
            }
            const QString guidance = identified_parameter ?
              tr("\n\nThe rejected field has been disabled. Other staged changes are preserved;"
                " press Apply again to submit the remaining changes.") : QString();
            QMessageBox::warning(
              self, tr("Parameters rejected"), QString::fromStdString(reason) + guidance);
            if (identified_parameter) {
              self->status_->setText(
                tr("A non-dynamic parameter was rejected and has been disabled."
                  " Other edits remain staged."));
            }
            return;
          }
          for (const auto & parameter : changed) {
            const auto value = self->values_.find(parameter.get_name());
            if (value != self->values_.end()) {value->second.value = parameter;}
          }
          Q_EMIT self->applied();
          self->status_->setText(
            tr("ROS accepted and stored the requested values. Runtime effect depends on the plugin."));
        }, Qt::QueuedConnection);
    });
}

}  // namespace nav2_costmap_panel
