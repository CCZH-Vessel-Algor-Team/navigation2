// Copyright 2026 USV team. Licensed under Apache-2.0.
#include "nav2_rviz_plugins/usv_placement_tool.hpp"
#include <cmath>
#include <QUuid>
#include "rviz_common/display_context.hpp"
#include "rviz_common/load_resource.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_rviz_plugins
{
UsvPlacementTool::UsvPlacementTool()
{
  shortcut_key_ = 'p';
  auto options = rclcpp::NodeOptions().use_global_arguments(false);
  node_ = std::make_shared<rclcpp::Node>(
    "rviz_usv_place_" + QUuid::createUuid().toString(QUuid::Id128).left(8).toStdString(), options);
  topic_ = new rviz_common::properties::StringProperty(
    "Topic", "/usv_1/sim/initialpose", "Simulation-only vessel placement pose.",
    getPropertyContainer(), SLOT(updateTopic()), this);
}

void UsvPlacementTool::onInitialize()
{
  PoseTool::onInitialize();
  setName("改变船位置");
  setIcon(rviz_common::loadPixmap("package://rviz_default_plugins/icons/classes/SetInitialPose.png"));
  updateTopic();
}

void UsvPlacementTool::updateTopic()
{
  try {
    publisher_ = node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic_->getStdString(), 10);
  } catch (const std::exception & e) {
    publisher_.reset();
    RCLCPP_ERROR(node_->get_logger(), "Invalid USV placement topic: %s", e.what());
  }
}

void UsvPlacementTool::onPoseSet(double x, double y, double theta)
{
  if (!publisher_ || !rclcpp::ok()) {return;}
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.stamp = node_->now();
  pose.header.frame_id = context_->getFixedFrame().toStdString();
  pose.pose.pose.position.x = x;
  pose.pose.pose.position.y = y;
  pose.pose.pose.orientation.z = std::sin(theta / 2.);
  pose.pose.pose.orientation.w = std::cos(theta / 2.);
  pose.pose.covariance[0] = .25;
  pose.pose.covariance[7] = .25;
  pose.pose.covariance[35] = .06853891909122467;
  publisher_->publish(pose);
}
}  // namespace nav2_rviz_plugins
PLUGINLIB_EXPORT_CLASS(nav2_rviz_plugins::UsvPlacementTool, rviz_common::Tool)
