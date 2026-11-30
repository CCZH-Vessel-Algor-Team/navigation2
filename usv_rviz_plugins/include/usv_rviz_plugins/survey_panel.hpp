#ifndef USV_RVIZ_PLUGINS__SURVEY_PANEL_HPP_
#define USV_RVIZ_PLUGINS__SURVEY_PANEL_HPP_

#include <chrono>
#include <memory>
#include <string>

#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "usv_interfaces/msg/autonomy_state.hpp"
#include "usv_interfaces/srv/manage_mission.hpp"

namespace usv_rviz_plugins
{

class SurveyPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SurveyPanel(QWidget * parent = nullptr);
  ~SurveyPanel() override;

private Q_SLOTS:
  void bind();
  void poll();
  void sendSurvey();

private:
  QString prefix() const;

  QLineEdit * namespace_edit_{nullptr};
  QLineEdit * task_id_{nullptr};
  QLabel * status_{nullptr};
  QPushButton * survey_{nullptr};
  QTimer * timer_{nullptr};

  QString namespace_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<usv_interfaces::srv::ManageMission>::SharedPtr manager_;
  rclcpp::Subscription<usv_interfaces::msg::AutonomyState>::SharedPtr state_sub_;
  rclcpp::Client<usv_interfaces::srv::ManageMission>::SharedFuture future_;
  usv_interfaces::msg::AutonomyState state_;
  bool have_state_{false};
  bool pending_{false};
  std::chrono::steady_clock::time_point received_{};
  std::chrono::steady_clock::time_point sent_{};
};

}  // namespace usv_rviz_plugins

#endif  // USV_RVIZ_PLUGINS__SURVEY_PANEL_HPP_
