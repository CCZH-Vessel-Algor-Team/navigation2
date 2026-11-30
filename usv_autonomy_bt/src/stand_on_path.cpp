// Copyright 2026 USV team. Licensed under Apache-2.0.
#include <chrono>
#include <memory>
#include <string>
#include "behaviortree_cpp_v3/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "usv_interfaces/srv/get_stand_on_path.hpp"

namespace
{
using Service = usv_interfaces::srv::GetStandOnPath;

class StandOnPath : public BT::StatefulActionNode
{
public:
  StandOnPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config)
  {
    node_ = this->config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    client_ = node_->create_client<Service>(
      "autonomy/stand_on_path", rmw_qos_profile_services_default, group_);
  }

  static BT::PortsList providedPorts() {return {BT::OutputPort<nav_msgs::msg::Path>("path")};}

  BT::NodeStatus onStart() override
  {
    if (!client_->service_is_ready()) {return BT::NodeStatus::FAILURE;}
    auto request = std::make_shared<Service::Request>();
    config().blackboard->get<std::string>("usv_execution_id", request->execution_id);
    config().blackboard->get<std::string>("usv_attempt_id", request->attempt_id);
    config().blackboard->get<uint64_t>("usv_epoch", request->epoch);
    if (request->execution_id.empty() || request->attempt_id.empty()) {return BT::NodeStatus::FAILURE;}
    auto future = client_->async_send_request(request);
    request_id_ = future.request_id;
    future_ = future.share();
    sent_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    executor_.spin_some();
    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      if (std::chrono::steady_clock::now() - sent_ > std::chrono::seconds(2)) {
        onHalted();
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    const auto response = future_.get();
    if (!response->accepted || response->path.poses.size() < 2) {
      RCLCPP_WARN(node_->get_logger(), "Stand-on route refused: %s", response->reason.c_str());
      return BT::NodeStatus::FAILURE;
    }
    setOutput("path", response->path);
    return BT::NodeStatus::SUCCESS;
  }

  void onHalted() override
  {
    if (future_.valid()) {client_->remove_pending_request(request_id_);}
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<Service>::SharedPtr client_;
  rclcpp::Client<Service>::SharedFuture future_;
  int64_t request_id_{0};
  std::chrono::steady_clock::time_point sent_;
};
}  // namespace

BT_REGISTER_NODES(factory) {factory.registerNodeType<StandOnPath>("StandOnPath");}
