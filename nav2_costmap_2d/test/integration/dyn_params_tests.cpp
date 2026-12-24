// Copyright (c) 2021 Wyca Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/utilities.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_ros_common/tf2_factories.hpp"

class DynParamTestNode
{
public:
  DynParamTestNode() {}
  ~DynParamTestNode() {}
};

class SpinWaitCostmap : public nav2_costmap_2d::Costmap2DROS
{
public:
  using nav2_costmap_2d::Costmap2DROS::Costmap2DROS;

  bool waitForExecutorSpin(std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!executor_->is_spinning()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
  }
};

// Returns how many CostmapLayers use supercover; costmap_layers gets how many there are
int layersUsingSupercover(nav2_costmap_2d::Costmap2DROS & costmap, int & costmap_layers)
{
  int enabled = 0;
  costmap_layers = 0;
  for (auto & layer : *costmap.getLayeredCostmap()->getPlugins()) {
    auto costmap_layer = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(layer);
    if (costmap_layer) {
      ++costmap_layers;
      enabled += costmap_layer->getUseSupercover() ? 1 : 0;
    }
  }
  return enabled;
}

TEST(DynParamTestNode, testDynParamsSet)
{
  auto node = std::make_shared<nav2::LifecycleNode>("dyn_param_tester");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_costmap");
  rclcpp::executors::SingleThreadedExecutor node_executor;
  node_executor.add_node(node->get_node_base_interface());
  rclcpp::executors::SingleThreadedExecutor costmap_executor;
  costmap_executor.add_node(costmap->get_node_base_interface());
  costmap->on_configure(rclcpp_lifecycle::State());

  // Set tf between default global_frame and robot_base_frame in order not to block in on_activate
  nav2::TransformBroadcaster::SharedPtr tf_broadcaster_ =
    nav2::create_transform_broadcaster(node);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = node->get_clock()->now();
  t.header.frame_id = "map";
  t.child_frame_id = "base_link";
  tf_broadcaster_->sendTransform(t);
  t.header.frame_id = "map";
  t.child_frame_id = "test_frame";
  tf_broadcaster_->sendTransform(t);

  costmap->on_activate(rclcpp_lifecycle::State());

  EXPECT_FALSE(costmap->getCostmap()->getUseSupercover());

  auto parameter_client = std::make_shared<rclcpp::AsyncParametersClient>(
    costmap->get_node_base_interface(), costmap->get_node_topics_interface(),
    costmap->get_node_graph_interface(),
    costmap->get_node_services_interface());

  auto results1 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("robot_radius", 1.234),
    rclcpp::Parameter("footprint_padding", 2.345),
    rclcpp::Parameter("transform_tolerance", 3.456),
    rclcpp::Parameter("publish_frequency", 4.567),
    rclcpp::Parameter("resolution", 5.678),
    rclcpp::Parameter("origin_x", 6.789),
    rclcpp::Parameter("origin_y", 7.891),
    rclcpp::Parameter("width", 2),
    rclcpp::Parameter("height", 3),
    rclcpp::Parameter(
      "footprint",
      "[[-0.325, -0.325], [-0.325, 0.325], [0.325, 0.325], [0.46, 0.0], [0.325, -0.325]]"),
    rclcpp::Parameter("robot_base_frame", "test_frame"),
    rclcpp::Parameter("use_supercover", true),
  });

  // Try setting robot_base_frame to an invalid frame, should be rejected
  auto results2 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("robot_base_frame", "wrong_test_frame"),
  });

  node_executor.spin_all(std::chrono::milliseconds(50));
  costmap_executor.spin_all(std::chrono::milliseconds(50));

  EXPECT_EQ(costmap->get_parameter("robot_radius").as_double(), 1.234);
  EXPECT_EQ(costmap->get_parameter("footprint_padding").as_double(), 2.345);
  EXPECT_EQ(costmap->get_parameter("transform_tolerance").as_double(), 3.456);
  EXPECT_EQ(costmap->get_parameter("publish_frequency").as_double(), 4.567);
  EXPECT_EQ(costmap->get_parameter("resolution").as_double(), 5.678);
  EXPECT_EQ(costmap->get_parameter("origin_x").as_double(), 6.789);
  EXPECT_EQ(costmap->get_parameter("origin_y").as_double(), 7.891);
  EXPECT_EQ(costmap->get_parameter("width").as_int(), 2);
  EXPECT_EQ(costmap->get_parameter("height").as_int(), 3);
  EXPECT_EQ(
    costmap->get_parameter("footprint").as_string(),
    "[[-0.325, -0.325], [-0.325, 0.325], [0.325, 0.325], [0.46, 0.0], [0.325, -0.325]]");
  EXPECT_EQ(costmap->get_parameter("robot_base_frame").as_string(), "test_frame");
  EXPECT_TRUE(costmap->get_parameter("use_supercover").as_bool());
  EXPECT_TRUE(costmap->getCostmap()->getUseSupercover());
  int costmap_layers = 0;
  EXPECT_EQ(layersUsingSupercover(*costmap, costmap_layers), costmap_layers);
  EXPECT_GT(costmap_layers, 0);

  // Try setting publish frequency to 0, should be rejected
  auto results3 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("publish_frequency", 0.0),
  });

  node_executor.spin_all(std::chrono::milliseconds(50));
  costmap_executor.spin_all(std::chrono::milliseconds(50));

  EXPECT_EQ(costmap->get_parameter("publish_frequency").as_double(), 4.567);

  // Try setting robot_radius to a negative value, should be rejected
  auto results4 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("robot_radius", -1.0),
  });

  node_executor.spin_all(std::chrono::milliseconds(50));
  costmap_executor.spin_all(std::chrono::milliseconds(50));

  EXPECT_EQ(costmap->get_parameter("robot_radius").as_double(), 1.234);

  // Try setting width and height to 0, should be rejected
  auto results5 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("width", 0),
    rclcpp::Parameter("height", 0),
  });

  node_executor.spin_all(std::chrono::milliseconds(50));
  costmap_executor.spin_all(std::chrono::milliseconds(50));

  EXPECT_EQ(costmap->get_parameter("width").as_int(), 2);
  EXPECT_EQ(costmap->get_parameter("height").as_int(), 3);

  costmap->on_deactivate(rclcpp_lifecycle::State());
  costmap->on_cleanup(rclcpp_lifecycle::State());
  costmap->on_shutdown(rclcpp_lifecycle::State());
}

TEST(DynParamTestNode, testUseSupercoverAtConfigure)
{
  rclcpp::NodeOptions options;
  // Costmap2DROS drops parameter_overrides and keeps only the arguments
  options.arguments({"--ros-args", "-p", "use_supercover:=true"});
  auto costmap = std::make_shared<SpinWaitCostmap>("supercover_costmap", "/", false, options);
  costmap->on_configure(rclcpp_lifecycle::State());

  EXPECT_TRUE(costmap->getCostmap()->getUseSupercover());
  int costmap_layers = 0;
  EXPECT_EQ(layersUsingSupercover(*costmap, costmap_layers), costmap_layers);
  EXPECT_GT(costmap_layers, 0);

  // nav2::NodeThread loses a cancel() sent before spin() starts, and join() then hangs
  ASSERT_TRUE(costmap->waitForExecutorSpin(std::chrono::seconds(5)));
  costmap->on_cleanup(rclcpp_lifecycle::State());
  costmap->on_shutdown(rclcpp_lifecycle::State());
}

// Robot footprint cost with or without supercover, leaving the costmap's flag unchanged
double combinedFootprintCost(nav2_costmap_2d::Costmap2DROS & costmap, bool supercover)
{
  nav2_costmap_2d::Costmap2D * master = costmap.getCostmap();
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*master->getMutex());
  if (supercover == master->getUseSupercover()) {
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(master);
    return checker.footprintCost(costmap.getRobotFootprint());
  }
  nav2_costmap_2d::Costmap2D copy(*master);
  copy.setUseSupercover(supercover);
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(&copy);
  return checker.footprintCost(costmap.getRobotFootprint());
}

template<typename Predicate>
bool waitUntil(Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!predicate()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return true;
}

TEST(DynParamTestNode, testUseSupercoverWaitsForUpdate)
{
  rclcpp::NodeOptions options;
  // Edge (7.5, 4.5)-(2.5, 2.5) clips cell (6, 3), which only supercover checks and clears
  options.arguments(
    {"--ros-args", "-p", "plugins:=[obstacle_layer]",
      "-p", "obstacle_layer.plugin:='nav2_costmap_2d::ObstacleLayer'",
      "-p", "resolution:=1.0", "-p", "width:=10", "-p", "height:=10",
      "-p", "footprint:='[[2.5, 2.5], [7.5, 4.5], [2.5, 7.5]]'", "-p", "footprint_padding:=0.0",
      "-p", "initial_transform_timeout:=5.0"});
  auto node = std::make_shared<nav2::LifecycleNode>("supercover_order_tester");
  auto costmap = std::make_shared<SpinWaitCostmap>(
    "supercover_order_costmap", "/", false, options);
  costmap->on_configure(rclcpp_lifecycle::State());

  nav2::TransformBroadcaster::SharedPtr tf_broadcaster =
    nav2::create_transform_broadcaster(node);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = node->get_clock()->now();
  t.header.frame_id = "map";
  t.child_frame_id = "base_link";
  tf_broadcaster->sendTransform(t);

  ASSERT_EQ(costmap->on_activate(rclcpp_lifecycle::State()), nav2::CallbackReturn::SUCCESS);
  int costmap_layers = 0;
  ASSERT_EQ(layersUsingSupercover(*costmap, costmap_layers), 0);
  ASSERT_EQ(costmap_layers, 1);

  auto obstacle_layer = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(
    costmap->getLayeredCostmap()->getPlugins()->front());
  ASSERT_NE(obstacle_layer, nullptr);
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*obstacle_layer->getMutex());
    obstacle_layer->setCost(6, 3, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  auto master_cost = [&costmap]() {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(
        *costmap->getCostmap()->getMutex());
      return costmap->getCostmap()->getCost(6, 3);
    };
  ASSERT_TRUE(waitUntil([&]() {return master_cost() == nav2_costmap_2d::LETHAL_OBSTACLE;}));
  const double lethal = nav2_costmap_2d::LETHAL_OBSTACLE;
  EXPECT_LT(combinedFootprintCost(*costmap, false), lethal);
  // So enabling before the next update would report a collision at the robot's own pose
  EXPECT_EQ(combinedFootprintCost(*costmap, true), lethal);

  costmap->pause();
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("use_supercover", true)).successful);
  EXPECT_EQ(layersUsingSupercover(*costmap, costmap_layers), costmap_layers);
  EXPECT_FALSE(costmap->getCostmap()->getUseSupercover());
  EXPECT_LT(combinedFootprintCost(*costmap, costmap->getCostmap()->getUseSupercover()), lethal);

  costmap->resume();
  EXPECT_TRUE(waitUntil([&]() {return costmap->getCostmap()->getUseSupercover();}));
  EXPECT_EQ(master_cost(), nav2_costmap_2d::FREE_SPACE);
  EXPECT_LT(combinedFootprintCost(*costmap, true), lethal);

  costmap->pause();
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("use_supercover", false)).successful);
  EXPECT_EQ(layersUsingSupercover(*costmap, costmap_layers), 0);
  EXPECT_FALSE(costmap->getCostmap()->getUseSupercover());
  costmap->resume();

  // No waitUntil() needed below: on_activate() returns only after the first update
  costmap->on_deactivate(rclcpp_lifecycle::State());
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("use_supercover", true)).successful);
  EXPECT_EQ(layersUsingSupercover(*costmap, costmap_layers), 0);
  ASSERT_EQ(costmap->on_activate(rclcpp_lifecycle::State()), nav2::CallbackReturn::SUCCESS);
  EXPECT_EQ(layersUsingSupercover(*costmap, costmap_layers), costmap_layers);
  EXPECT_TRUE(costmap->getCostmap()->getUseSupercover());

  costmap->on_deactivate(rclcpp_lifecycle::State());
  ASSERT_TRUE(costmap->waitForExecutorSpin(std::chrono::seconds(5)));
  costmap->on_cleanup(rclcpp_lifecycle::State());
  costmap->on_shutdown(rclcpp_lifecycle::State());
}

TEST(DynParamTestNode, testDynFootprintReplacesRadius)
{
  auto node = std::make_shared<nav2::LifecycleNode>("dyn_footprint_tester");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_footprint_costmap");
  costmap->on_configure(rclcpp_lifecycle::State());

  nav2::TransformBroadcaster::SharedPtr tf_broadcaster_ =
    nav2::create_transform_broadcaster(node);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = node->get_clock()->now();
  t.header.frame_id = "map";
  t.child_frame_id = "base_link";
  tf_broadcaster_->sendTransform(t);

  costmap->on_activate(rclcpp_lifecycle::State());

  // No footprint configured, so the robot radius is used
  ASSERT_TRUE(costmap->getUseRadius());

  const std::string footprint =
    "[[-0.325, -0.325], [-0.325, 0.325], [0.325, 0.325], [0.46, 0.0], [0.325, -0.325]]";
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("footprint", footprint)).successful);
  EXPECT_FALSE(costmap->getUseRadius());
  EXPECT_EQ(costmap->getUnpaddedRobotFootprint().size(), 5u);

  // Setting the radius afterwards switches back to it
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("robot_radius", 0.5)).successful);
  EXPECT_TRUE(costmap->getUseRadius());
  EXPECT_EQ(
    costmap->getUnpaddedRobotFootprint().size(),
    nav2_costmap_2d::makeFootprintFromRadius(0.5).size());

  // And the footprint again replaces it
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("footprint", footprint)).successful);
  EXPECT_FALSE(costmap->getUseRadius());
  EXPECT_EQ(costmap->getUnpaddedRobotFootprint().size(), 5u);

  costmap->on_deactivate(rclcpp_lifecycle::State());
  costmap->on_cleanup(rclcpp_lifecycle::State());
  costmap->on_shutdown(rclcpp_lifecycle::State());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
