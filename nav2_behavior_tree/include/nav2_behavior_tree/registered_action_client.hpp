// Copyright 2026 USV team. Licensed under Apache-2.0.
#ifndef NAV2_BEHAVIOR_TREE__REGISTERED_ACTION_CLIENT_HPP_
#define NAV2_BEHAVIOR_TREE__REGISTERED_ACTION_CLIENT_HPP_

#include <memory>
#include <optional>
#include <string>

#include "rclcpp_action/rclcpp_action.hpp"

namespace nav2_behavior_tree
{

// Reserve the actual wire UUID before the registration handshake. The mission
// can then query/cancel this exact goal even if the leaf never receives SendGoal's
// reply. Never substitute an independently generated UUID for the client's UUID.
template<class ActionT>
class RegisteredActionClient : public rclcpp_action::Client<ActionT>
{
public:
  using Base = rclcpp_action::Client<ActionT>;
  using Base::Base;

  rclcpp_action::GoalUUID prepare_goal_id()
  {
    prepared_ = Base::generate_goal_id();
    return *prepared_;
  }

  static std::shared_ptr<RegisteredActionClient> create(
    const rclcpp::Node::SharedPtr & node, const std::string & name,
    const rclcpp::CallbackGroup::SharedPtr & group)
  {
    using Waitables = rclcpp::node_interfaces::NodeWaitablesInterface;
    std::weak_ptr<Waitables> waitables = node->get_node_waitables_interface();
    std::weak_ptr<rclcpp::CallbackGroup> weak_group = group;
    auto client = std::shared_ptr<RegisteredActionClient>(
      new RegisteredActionClient(
        node->get_node_base_interface(), node->get_node_graph_interface(),
        node->get_node_logging_interface(), name, rcl_action_client_get_default_options()),
      [waitables, weak_group](RegisteredActionClient * ptr) {
        auto owner = waitables.lock();
        auto callback_group = weak_group.lock();
        if (owner && callback_group) {
          owner->remove_waitable(
            std::shared_ptr<RegisteredActionClient>(ptr, [](RegisteredActionClient *) {}),
            callback_group);
        }
        delete ptr;
      });
    node->get_node_waitables_interface()->add_waitable(client, group);
    return client;
  }

protected:
  rclcpp_action::GoalUUID generate_goal_id() override
  {
    if (!prepared_) {
      return Base::generate_goal_id();
    }
    auto uuid = *prepared_;
    prepared_.reset();
    return uuid;
  }

private:
  std::optional<rclcpp_action::GoalUUID> prepared_;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__REGISTERED_ACTION_CLIENT_HPP_
