#ifndef MY_ROBOT_GUI__MY_ROBOT_PANEL_HPP_
#define MY_ROBOT_GUI__MY_ROBOT_PANEL_HPP_

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <QtWidgets/QLabel>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QVBoxLayout>

namespace my_robot_gui
{
class MyRobotPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit MyRobotPanel(QWidget * parent = nullptr);
  virtual ~MyRobotPanel() = default;

  void onInitialize() override;

private:
  rclcpp::Node::SharedPtr node_;
  QPushButton * button_;
  QLabel * label_;
};
}  // namespace my_robot_gui

#endif  // MY_ROBOT_GUI__MY_ROBOT_PANEL_HPP_