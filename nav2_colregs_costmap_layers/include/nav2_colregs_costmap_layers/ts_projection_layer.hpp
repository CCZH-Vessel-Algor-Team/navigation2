#ifndef NAV2_COLREGS_COSTMAP_LAYERS__TS_PROJECTION_LAYER_HPP_
#define NAV2_COLREGS_COSTMAP_LAYERS__TS_PROJECTION_LAYER_HPP_

#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_colregs_msgs/msg/tracked_ship_list.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nav2_colregs_costmap_layers
{

inline std::string uuidToString(const uint8_t * data)
{
  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (size_t i = 0; i < 16; ++i) {
    if (i == 4 || i == 6 || i == 8 || i == 10) oss << '-';
    oss << std::setw(2) << static_cast<int>(data[i]);
  }
  return oss.str();
}

struct ShipEntry
{
  double x, y, radius;
  rclcpp::Time last_seen;
  std::string frame;
};

class TSProjectionLayer : public nav2_costmap_2d::Layer
{
public:
  TSProjectionLayer();

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  bool isClearable() override;

protected:
  void trackedShipCallback(
    nav2_colregs_msgs::msg::TrackedShipList::ConstSharedPtr msg);

private:
  rclcpp::Subscription<nav2_colregs_msgs::msg::TrackedShipList>::SharedPtr sub_;
  std::string global_frame_;
  void checkClock(const rclcpp::Time & now);
  int64_t last_clock_ns_{-1};
  int64_t latest_stamp_ns_{-1};

  std::unordered_map<std::string, ShipEntry> ships_;
  // Retain the last painted global bounds even after the input becomes empty.
  // LayeredCostmap resets that region and reapplies all layers on the next cycle.
  std::vector<ShipEntry> render_ships_;
  std::mutex mutex_;
  bool have_previous_bounds_{false};
  double previous_min_x_, previous_min_y_, previous_max_x_, previous_max_y_;
  double track_timeout_{3.0};
  std::string tracked_ship_topic_{"/dynamic_ship/tracked_ships"};
};

}  // namespace nav2_colregs_costmap_layers

#endif  // NAV2_COLREGS_COSTMAP_LAYERS__TS_PROJECTION_LAYER_HPP_
