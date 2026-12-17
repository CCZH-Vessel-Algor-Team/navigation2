#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>

#include "nav2_colregs_costmap_layers/ts_projection_layer.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "rcl/time.h"
#include "tf2_ros/buffer.h"

using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_colregs_msgs::msg::TrackedShipList;

class AccessibleTSLayer : public nav2_colregs_costmap_layers::TSProjectionLayer
{
public:
  using TSProjectionLayer::trackedShipCallback;
};

class FixedTSObstacleLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override {enabled_ = true; current_ = true;}
  void reset() override {}
  bool isClearable() override {return false;}
  void updateBounds(double, double, double, double * x0, double * y0, double * x1, double * y1)
  override
  {
    *x0 = std::min(*x0, 10.0); *y0 = std::min(*y0, 10.0);
    *x1 = std::max(*x1, 11.0); *y1 = std::max(*y1, 11.0);
  }
  void updateCosts(nav2_costmap_2d::Costmap2D & map, int, int, int, int) override
  {
    map.setCost(10, 10, LETHAL_OBSTACLE);
  }
};

class TSProjectionTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    node_ = std::make_shared<nav2_util::LifecycleNode>("ts_projection_test");
    ASSERT_EQ(RCL_RET_OK, rcl_enable_ros_time_override(node_->get_clock()->get_clock_handle()));
    setTime(10.0);
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    map_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", false, false);
    map_->resizeMap(40, 40, 1.0, 0.0, 0.0);
    layer_ = std::make_shared<AccessibleTSLayer>();
    layer_->initialize(map_.get(), "ts_projection", tf_.get(), node_, nullptr);
    map_->addPlugin(layer_);
  }

  void setTime(double seconds)
  {
    ASSERT_EQ(RCL_RET_OK, rcl_set_ros_time_override(
        node_->get_clock()->get_clock_handle(), static_cast<int64_t>(seconds * 1e9)));
  }

  TrackedShipList::SharedPtr snapshot(double x = 10.5, double y = 10.5, double radius = 2.0)
  {
    auto msg = std::make_shared<TrackedShipList>();
    msg->header.frame_id = "map";
    msg->header.stamp = node_->get_clock()->now();
    nav2_colregs_msgs::msg::TrackedShip ship;
    ship.target_id.uuid[0] = 1;
    ship.pose.position.x = x;
    ship.pose.position.y = y;
    ship.radius = radius;
    msg->ships.push_back(ship);
    return msg;
  }

  unsigned char cost(double x, double y)
  {
    unsigned int mx, my;
    EXPECT_TRUE(map_->getCostmap()->worldToMap(x, y, mx, my));
    return map_->getCostmap()->getCost(mx, my);
  }

  void paint() {map_->updateMap(20.0, 20.0, 0.0);}

  std::shared_ptr<nav2_util::LifecycleNode> node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> map_;
  std::shared_ptr<AccessibleTSLayer> layer_;
};

TEST_F(TSProjectionTest, EmptySnapshotsHoldUntilLastObservationExpires)
{
  layer_->trackedShipCallback(snapshot());
  paint();
  ASSERT_EQ(LETHAL_OBSTACLE, cost(10.5, 10.5));
  for (double time : {10.1, 12.9, 13.0}) {
    setTime(time);
    auto empty = snapshot();
    empty->ships.clear();
    layer_->trackedShipCallback(empty);
    paint();
    EXPECT_EQ(LETHAL_OBSTACLE, cost(10.5, 10.5));
  }
  setTime(13.1);
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
  EXPECT_EQ(FREE_SPACE, cost(12.5, 10.5));
}

TEST_F(TSProjectionTest, MissingShipExpiresIndependently)
{
  auto both = snapshot();
  auto other = both->ships.front();
  other.target_id.uuid[0] = 2;
  other.pose.position.x = 25.5;
  both->ships.push_back(other);
  layer_->trackedShipCallback(both);
  paint();
  both->ships.erase(both->ships.begin());
  setTime(12.0);
  both->header.stamp = node_->get_clock()->now();
  layer_->trackedShipCallback(both);
  paint();
  EXPECT_EQ(LETHAL_OBSTACLE, cost(10.5, 10.5));
  setTime(13.1);
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
  EXPECT_EQ(LETHAL_OBSTACLE, cost(25.5, 10.5));
}

TEST_F(TSProjectionTest, SilentPublisherExpiresWithoutAnotherCallback)
{
  layer_->trackedShipCallback(snapshot());
  paint();
  ASSERT_EQ(LETHAL_OBSTACLE, cost(10.5, 10.5));
  setTime(13.1);
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
}

TEST_F(TSProjectionTest, MoveAndShrinkLeaveNoTrail)
{
  layer_->trackedShipCallback(snapshot());
  paint();
  layer_->trackedShipCallback(snapshot(10.5, 10.5, 0.1));
  paint();
  EXPECT_EQ(FREE_SPACE, cost(12.5, 10.5));
  layer_->trackedShipCallback(snapshot(25.5, 25.5));
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
  EXPECT_EQ(LETHAL_OBSTACLE, cost(25.5, 25.5));
}

TEST_F(TSProjectionTest, ResetWithdrawsPreviousFootprint)
{
  layer_->trackedShipCallback(snapshot());
  paint();
  layer_->reset();
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
}

TEST_F(TSProjectionTest, UnknownFrameDoesNotPaintAtRawCoordinates)
{
  auto msg = snapshot();
  msg->header.frame_id = "missing_frame";
  layer_->trackedShipCallback(msg);
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
}

TEST_F(TSProjectionTest, FrameChangeClearsOldGlobalCoordinates)
{
  layer_->trackedShipCallback(snapshot());
  paint();
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "shifted";
  transform.transform.translation.x = 15.0;
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf_->setTransform(transform, "test", true));
  auto msg = snapshot();
  msg->header.frame_id = "shifted";
  layer_->trackedShipCallback(msg);
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
  EXPECT_EQ(LETHAL_OBSTACLE, cost(25.5, 10.5));
}

TEST_F(TSProjectionTest, CallbackBetweenBoundsAndCostsUsesBoundedSnapshot)
{
  layer_->trackedShipCallback(snapshot());
  paint();
  layer_->trackedShipCallback(snapshot(25.5, 25.5));
  // updateCosts must not paint the new unbounded snapshot before updateBounds.
  layer_->updateCosts(*map_->getCostmap(), 0, 0, 15, 15);
  EXPECT_EQ(FREE_SPACE, cost(25.5, 25.5));
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
  EXPECT_EQ(LETHAL_OBSTACLE, cost(25.5, 25.5));
}

TEST_F(TSProjectionTest, ClockRewindWithdrawsPreviousFootprint)
{
  layer_->trackedShipCallback(snapshot());
  paint();
  setTime(5.0);
  paint();
  EXPECT_EQ(FREE_SPACE, cost(10.5, 10.5));
}

TEST_F(TSProjectionTest, ClearingShipsPreservesOtherLayersObstacles)
{
  auto fixed = std::make_shared<FixedTSObstacleLayer>();
  fixed->initialize(map_.get(), "fixed", tf_.get(), node_, nullptr);
  map_->addPlugin(fixed);
  layer_->trackedShipCallback(snapshot());
  paint();
  auto empty = snapshot();
  empty->ships.clear();
  layer_->trackedShipCallback(empty);
  setTime(13.1);
  paint();
  EXPECT_EQ(LETHAL_OBSTACLE, cost(10.5, 10.5));
  EXPECT_EQ(FREE_SPACE, cost(12.5, 10.5));
}
