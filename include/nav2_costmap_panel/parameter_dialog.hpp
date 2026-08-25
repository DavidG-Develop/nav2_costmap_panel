#pragma once

#include <map>
#include <string>
#include <vector>

#include <QDialog>
#include <rclcpp/parameter.hpp>

#include "nav2_costmap_panel/parameter_manager.hpp"
#include "nav2_costmap_panel/types.hpp"

class QFormLayout;
class QLabel;
class QLineEdit;
class QToolButton;
class QVBoxLayout;
class QWidget;

namespace nav2_costmap_panel
{

class ParameterDialog : public QDialog
{
  Q_OBJECT

public:
  ParameterDialog(
    ParameterManager * manager, std::string node_name, std::string plugin_name,
    QWidget * parent = nullptr);

Q_SIGNALS:
  void applied();

private Q_SLOTS:
  void apply();

private:
  void loaded(std::vector<ParameterInfo> values, const std::string & error);
  QWidget * makeEditor(const ParameterInfo & parameter);
  bool editorValue(const ParameterInfo & original, rclcpp::Parameter & output, QString & error) const;
  QFormLayout * group(const QString & name);
  void filterParameters(const QString & text);

  ParameterManager * manager_;
  std::string node_name_;
  std::string plugin_name_;
  QLineEdit * search_;
  QVBoxLayout * sections_layout_;
  QLabel * status_;
  std::map<std::string, ParameterInfo> values_;
  std::map<std::string, QWidget *> editors_;
  std::map<QString, QFormLayout *> groups_;
  std::map<QString, QWidget *> group_containers_;
  std::map<QString, QToolButton *> group_buttons_;
  std::map<std::string, QWidget *> labels_;
  std::map<std::string, QString> parameter_sections_;
  bool load_finished_{false};
};

}  // namespace nav2_costmap_panel
