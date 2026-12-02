#include "usv_rviz_plugins/survey_panel.hpp"

#include <QUuid>
#include "pluginlib/class_list_macros.hpp"

namespace usv_rviz_plugins
{

SurveyPanel::SurveyPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto layout = new QVBoxLayout(this);
  namespace_edit_ = new QLineEdit;
  namespace_edit_->setPlaceholderText("船舶命名空间，空表示根命名空间");
  task_id_ = new QLineEdit;
  task_id_->setPlaceholderText("任务 ID，空则自动生成");
  survey_ = new QPushButton("进入测绘循线");
  survey_->setToolTip("驶向固定测线起点后沿参考路径执行，失败或等待超时切入人工接管");
  status_ = new QLabel("尚未收到自主状态");
  status_->setWordWrap(true);
  layout->addWidget(namespace_edit_);
  layout->addWidget(task_id_);
  layout->addWidget(survey_);
  layout->addWidget(status_);
  connect(namespace_edit_, &QLineEdit::editingFinished, this, &SurveyPanel::bind);
  connect(survey_, &QPushButton::clicked, this, &SurveyPanel::sendSurvey);
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &SurveyPanel::poll);
  bind();
  timer_->start(100);
}

SurveyPanel::~SurveyPanel()
{
  timer_->stop();
}

QString SurveyPanel::prefix() const
{
  return namespace_.isEmpty() ? QString() : "/" + namespace_;
}

void SurveyPanel::bind()
{
  auto value = namespace_edit_->text().trimmed();
  while (value.startsWith('/')) {
    value.remove(0, 1);
  }
  while (value.endsWith('/')) {
    value.chop(1);
  }
  namespace_ = value;
  namespace_edit_->setText(value);
  have_state_ = false;
  pending_ = false;
  auto options = rclcpp::NodeOptions().use_global_arguments(false);
  node_ = std::make_shared<rclcpp::Node>(
    "rviz_usv_survey_" + QUuid::createUuid().toString(QUuid::Id128).left(8).toStdString(),
    options);
  manager_ = node_->create_client<usv_interfaces::srv::ManageMission>(
    (prefix() + "/autonomy/manage").toStdString());
  state_sub_ = node_->create_subscription<usv_interfaces::msg::AutonomyState>(
    (prefix() + "/autonomy/state").toStdString(), 1,
    [this](usv_interfaces::msg::AutonomyState::ConstSharedPtr state) {
      state_ = *state;
      have_state_ = true;
      received_ = std::chrono::steady_clock::now();
    });
}

void SurveyPanel::sendSurvey()
{
  if (!have_state_ || pending_ || !manager_ || !manager_->service_is_ready()) {
    status_->setText("自主状态或管理服务未就绪");
    return;
  }
  if (std::chrono::steady_clock::now() - received_ > std::chrono::seconds(2)) {
    status_->setText("自主状态已过期");
    return;
  }
  auto request = std::make_shared<usv_interfaces::srv::ManageMission::Request>();
  request->command = "switch";
  request->mode = "SURVEY";
  request->request_id = ("survey-" + QUuid::createUuid().toString(QUuid::Id128)).toStdString();
  request->expected_boot_id = state_.boot_id;
  request->expected_revision = state_.revision;
  const auto typed = task_id_->text().trimmed();
  request->task_id = (typed.isEmpty() ? QString::fromStdString(request->request_id) : typed).toStdString();
  auto sent = manager_->async_send_request(request);
  future_ = sent.share();
  pending_ = true;
  sent_ = std::chrono::steady_clock::now();
  status_->setText("测绘切换已发送");
}

void SurveyPanel::poll()
{
  if (!rclcpp::ok()) {
    timer_->stop();
    survey_->setEnabled(false);
    status_->setText("ROS 已关闭");
    return;
  }
  if (node_) {
    rclcpp::spin_some(node_);
  }
  if (!pending_) {
    return;
  }
  if (future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    const auto result = future_.get();
    status_->setText(QString("管理确认 %1: %2").arg(result->code).arg(
        QString::fromStdString(result->reason)));
    pending_ = false;
  } else if (std::chrono::steady_clock::now() - sent_ > std::chrono::seconds(2)) {
    status_->setText("管理服务响应超时，结果以自主状态为准");
    pending_ = false;
  }
}

}  // namespace usv_rviz_plugins

PLUGINLIB_EXPORT_CLASS(usv_rviz_plugins::SurveyPanel, rviz_common::Panel)
