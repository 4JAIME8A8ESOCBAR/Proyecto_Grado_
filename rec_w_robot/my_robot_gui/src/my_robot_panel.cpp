#include "my_robot_gui/my_robot_panel.hpp"

#include <rviz_common/panel.hpp>
#include <QtWidgets/QWidget>
#include <QtWidgets/QVBoxLayout>
#include <QtWidgets/QPushButton>
#include <pluginlib/class_list_macros.hpp>

namespace my_robot_gui
{
MyRobotPanel::MyRobotPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  QVBoxLayout * layout = new QVBoxLayout(this);
  button_ = new QPushButton("Iniciar Control", this);
  label_ = new QLabel("Estado: Listo", this);

  layout->addWidget(button_);
  layout->addWidget(label_);
  setLayout(layout);
}

void MyRobotPanel::onInitialize()
{
  // Lógica de suscripción/publicación cuando se cargue en RViz
}
}  // namespace my_robot_gui

PLUGINLIB_EXPORT_CLASS(my_robot_gui::MyRobotPanel, rviz_common::Panel)