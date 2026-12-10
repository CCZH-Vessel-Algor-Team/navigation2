#include "nav2_colregs_costmap_layers/ts_projection_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"

namespace nav2_colregs_costmap_layers
{

TSProjectionLayer::TSProjectionLayer()
{
}

void TSProjectionLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock node in TSProjectionLayer::onInitialize");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  node->get_parameter(name_ + "." + "enabled", enabled_);
  declareParameter("track_timeout", rclcpp::ParameterValue(3.0));
  track_timeout_ = node->get_parameter(name_ + "." + "track_timeout").as_double();
  declareParameter("tracked_ship_topic", rclcpp::ParameterValue(tracked_ship_topic_));
  node->get_parameter(name_ + "." + "tracked_ship_topic", tracked_ship_topic_);
  sub_ = node->create_subscription<nav2_colregs_msgs::msg::TrackedShipList>(
    tracked_ship_topic_, rclcpp::SystemDefaultsQoS(),
    std::bind(&TSProjectionLayer::trackedShipCallback, this, std::placeholders::_1));

  global_frame_ = layered_costmap_->getGlobalFrameID();
  current_ = true;
  RCLCPP_INFO(logger_, "TSProjectionLayer initialized, subscribed to %s "
    "(track_timeout=%.1fs)", tracked_ship_topic_.c_str(), track_timeout_);
}

void TSProjectionLayer::trackedShipCallback(
  nav2_colregs_msgs::msg::TrackedShipList::ConstSharedPtr msg)
{
  const auto node = node_.lock();
  if (!node) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = node->get_clock()->now();
  // TrackedShipList is a complete snapshot, not a series of per-ship updates.
  // In particular, an empty snapshot immediately removes every target.
  ships_.clear();
  tf_frame_ = msg->header.frame_id;
  if (tf_frame_.empty()) {
    return;
  }
  for (const auto & ship : msg->ships) {
    if (!std::isfinite(ship.pose.position.x) || !std::isfinite(ship.pose.position.y) ||
      !std::isfinite(ship.radius) || ship.radius < 0.0)
    {
      continue;
    }
    ShipEntry entry;
    entry.x = ship.pose.position.x;
    entry.y = ship.pose.position.y;
    entry.radius = ship.radius;
    entry.last_seen = now;
    ships_[uuidToString(ship.target_id.uuid.data())] = entry;
  }
}

void TSProjectionLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Always withdraw the previous footprint, including on delete, timeout,
  // reset, disable or TF failure. Never erase costs belonging to other layers.
  if (have_previous_bounds_) {
    *min_x = std::min(*min_x, previous_min_x_);
    *min_y = std::min(*min_y, previous_min_y_);
    *max_x = std::max(*max_x, previous_max_x_);
    *max_y = std::max(*max_y, previous_max_y_);
  }
  have_previous_bounds_ = false;
  render_ships_.clear();
  const auto node = node_.lock();
  if (!node || !enabled_) {
    return;
  }
  const auto now = node->get_clock()->now();
  for (auto it = ships_.begin(); it != ships_.end(); ) {
    const auto age = (now - it->second.last_seen).seconds();
    if (age < 0.0 || age > track_timeout_) {
      it = ships_.erase(it);
    } else {
      ++it;
    }
  }
  if (ships_.empty()) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform;
  transform.transform.rotation.w = 1.0;
  if (tf_frame_ != global_frame_) {
    try {
      transform = tf_->lookupTransform(global_frame_, tf_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      // A missing transform must not relabel source coordinates as global.
      return;
    }
  }
  previous_min_x_ = previous_min_y_ = std::numeric_limits<double>::max();
  previous_max_x_ = previous_max_y_ = -std::numeric_limits<double>::max();
  const double resolution = layered_costmap_->getCostmap()->getResolution();
  for (const auto & pair : ships_) {
    geometry_msgs::msg::PointStamped source, target;
    source.point.x = pair.second.x;
    source.point.y = pair.second.y;
    tf2::doTransform(source, target, transform);
    auto entry = pair.second;
    entry.x = target.point.x;
    entry.y = target.point.y;
    if (!std::isfinite(entry.x) || !std::isfinite(entry.y)) {
      continue;
    }
    render_ships_.push_back(entry);
    // Account for rounded raster radii and cell edges, not just metric radius.
    const double padding = (std::ceil(entry.radius / resolution) + 2.0) * resolution;
    previous_min_x_ = std::min(previous_min_x_, entry.x - padding);
    previous_min_y_ = std::min(previous_min_y_, entry.y - padding);
    previous_max_x_ = std::max(previous_max_x_, entry.x + padding);
    previous_max_y_ = std::max(previous_max_y_, entry.y + padding);
  }
  have_previous_bounds_ = !render_ships_.empty();
  if (have_previous_bounds_) {
    *min_x = std::min(*min_x, previous_min_x_);
    *min_y = std::min(*min_y, previous_min_y_);
    *max_x = std::max(*max_x, previous_max_x_);
    *max_y = std::max(*max_y, previous_max_y_);
  }
}

void TSProjectionLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) {
    return;
  }
  // Paint the same snapshot used by updateBounds, even if a callback arrived
  // between the two calls. Respect the update window of the layered costmap.
  for (const auto & entry : render_ships_) {
    unsigned int mx, my;
    if (!master_grid.worldToMap(entry.x, entry.y, mx, my)) {
      continue;
    }
    const double radius = std::ceil(entry.radius / master_grid.getResolution());
    const double radius_sq = (radius + 1.0) * (radius + 1.0);
    const int x0 = static_cast<int>(std::max(
        {0.0, static_cast<double>(min_i), mx - radius}));
    const int y0 = static_cast<int>(std::max(
        {0.0, static_cast<double>(min_j), my - radius}));
    const int x1 = static_cast<int>(std::min(
        {static_cast<double>(master_grid.getSizeInCellsX()),
          static_cast<double>(max_i), mx + radius + 1.0}));
    const int y1 = static_cast<int>(std::min(
        {static_cast<double>(master_grid.getSizeInCellsY()),
          static_cast<double>(max_j), my + radius + 1.0}));
    for (int y = y0; y < y1; ++y) {
      for (int x = x0; x < x1; ++x) {
        const double dx = x - static_cast<double>(mx);
        const double dy = y - static_cast<double>(my);
        if (dx * dx + dy * dy <= radius_sq) {
          master_grid.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }
}

void TSProjectionLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  ships_.clear();
  render_ships_.clear();
  // Keep previous bounds until updateBounds can withdraw the painted cells.
}

bool TSProjectionLayer::isClearable()
{
  return false;
}

}  // namespace nav2_colregs_costmap_layers

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  nav2_colregs_costmap_layers::TSProjectionLayer,
  nav2_costmap_2d::Layer)
