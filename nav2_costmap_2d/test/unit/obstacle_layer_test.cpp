// Copyright 2025 Kudan Ltd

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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "laser_geometry/laser_geometry.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "../testing_helper.hpp"
#include "nav2_ros_common/tf2_factories.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"


class TestLifecycleNode : public nav2::LifecycleNode
{
public:
  explicit TestLifecycleNode(const std::string & name)
  : nav2::LifecycleNode(name)
  {
  }

  nav2::CallbackReturn on_configure(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn on_activate(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn onShutdown(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn onError(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }
};

class ObstacleLayerTest : public ::testing::Test
{
public:
  explicit ObstacleLayerTest(
    double resolution = 0.1, bool exact_raytrace = false, unsigned int size = 20)
  : layers_("frame", false, false)
  {
    node_ = std::make_shared<TestLifecycleNode>("obstacle_cell_distance_test_node");
    node_->declare_parameter("map_topic", rclcpp::ParameterValue(std::string("map")));
    node_->declare_parameter("track_unknown_space", rclcpp::ParameterValue(false));
    node_->declare_parameter("use_maximum", rclcpp::ParameterValue(false));
    node_->declare_parameter("lethal_cost_threshold", rclcpp::ParameterValue(100));
    node_->declare_parameter("inscribed_obstacle_cost_value", rclcpp::ParameterValue(99));
    node_->declare_parameter(
      "unknown_cost_value",
      rclcpp::ParameterValue(static_cast<unsigned char>(0xff)));
    node_->declare_parameter("trinary_costmap", rclcpp::ParameterValue(true));
    node_->declare_parameter("transform_tolerance", rclcpp::ParameterValue(0.3));
    node_->declare_parameter("observation_sources", rclcpp::ParameterValue(std::string("")));
    if (exact_raytrace) {
      node_->declare_parameter("obstacles.exact_raytrace", rclcpp::ParameterValue(true));
    }

    layers_.resizeMap(size, size, resolution, 0, 0);
    nav2::TransformBuffer tf(node_->get_clock());
    addObstacleLayer(layers_, tf, node_, obstacle_layer_);
  }

  ~ObstacleLayerTest() {}

  void update()
  {
    double min_x, min_y, max_x, max_y;
    obstacle_layer_->updateBounds(0.0, 0.0, 0.0, &min_x, &min_y, &max_x, &max_y);
  }

  void printMap()
  {
    printf("Printing map:\n");
    for (unsigned int y = 0; y < obstacle_layer_->getSizeInCellsY(); y++) {
      for (unsigned int x = 0; x < obstacle_layer_->getSizeInCellsX(); x++) {
        printf("%4d", static_cast<int>(obstacle_layer_->getCost(x, y)));
      }
      printf("\n");
    }
  }

protected:
  std::shared_ptr<nav2_costmap_2d::ObstacleLayer> obstacle_layer_;
  std::shared_ptr<TestLifecycleNode> node_;

private:
  nav2_costmap_2d::LayeredCostmap layers_;
};

class ObstacleLayerExactRaytraceTest : public ObstacleLayerTest
{
public:
  ObstacleLayerExactRaytraceTest()
  : ObstacleLayerTest(0.1, true) {}
};

// 6 m map, wide enough for the departed-object scene
class ObstacleLayerWideBresenhamTest : public ObstacleLayerTest
{
public:
  ObstacleLayerWideBresenhamTest()
  : ObstacleLayerTest(0.025, false, 240) {}
};

class ObstacleLayerWideExactRaytraceTest : public ObstacleLayerTest
{
public:
  ObstacleLayerWideExactRaytraceTest()
  : ObstacleLayerTest(0.025, true, 240) {}
};

class ObstacleLayerFineResolutionTest : public ObstacleLayerTest
{
public:
  ObstacleLayerFineResolutionTest()
  : ObstacleLayerTest(0.05) {}
};

/**
 * Test that a point within cell_max_range is marked as obstacle
 */
TEST_F(ObstacleLayerTest, testPointWithinCellMaxRange)
{
  // Add observation: point at (0.55, 0.0)
  // obstacle_max_range = 1.0m
  addObservation(obstacle_layer_, 0.55, 0.0, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
    true, true, 100.0, 0.0, 1.0, 0.0);
  update();

  unsigned int mx, my;
  obstacle_layer_->worldToMap(0.55, 0.0, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);

  ASSERT_EQ(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test that a point beyond cell_max_range is NOT marked as obstacle
 */
TEST_F(ObstacleLayerTest, testPointBeyondCellMaxRange)
{
  // Add observation: point at (1.55, 0.0)
  // obstacle_max_range = 1.0m
  addObservation(obstacle_layer_, 1.55, 0.0, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
    true, true, 100.0, 0.0, 1.0, 0.0);
  update();

  unsigned int mx, my;
  obstacle_layer_->worldToMap(1.55, 0.0, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);

  ASSERT_NE(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test that a point below cell_min_range is NOT marked as obstacle
 */
TEST_F(ObstacleLayerTest, testPointWithinCellMinRange)
{
  // Add observation: point at (0.35, 0.0)
  // obstacle_min_range = 0.5m, obstacle_max_range = 10.0m
  addObservation(obstacle_layer_, 0.35, 0.0, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
    true, true, 100.0, 0.0, 10.0, 0.5);
  update();

  unsigned int mx, my;
  obstacle_layer_->worldToMap(0.35, 0.0, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);

  ASSERT_NE(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test that points within diagonal distance are marked as obstacles
 */
TEST_F(ObstacleLayerTest, testDiagonalDistanceWithinRange)
{
  // Add observation: point at (0.701, 0.701)
  // obstacle_max_range = 1.0m
  // obstacle range = sqrt(7^2 + 7^2) = 9.9 cells
  addObservation(obstacle_layer_, 0.701, 0.701, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
                 true, true, 100.0, 0.0, 1.0, 0.0);
  update();
  unsigned int mx, my;
  obstacle_layer_->worldToMap(0.701, 0.701, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);

  ASSERT_EQ(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * World distance beyond obstacle_max_range must not mark, even if the hit
 * shares the same map cell as a point at the range boundary (resolution 0.1 m).
 */
TEST_F(ObstacleLayerTest, testPointBeyondObstacleMaxRangeNotMarkedWhenSameMapCell)
{
  constexpr double k_obstacle_max_range = 0.72;
  // (0.79, 0) and (0.72, 0) both map to mx == 7; world distance 0.79 m > 0.72 m.
  addObservation(obstacle_layer_, 0.79, 0.0, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
    true, true, 100.0, 0.0, k_obstacle_max_range, 0.0);
  update();

  unsigned int mx, my;
  obstacle_layer_->worldToMap(0.79, 0.0, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);

  ASSERT_NE(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test diagonal distance beyond range
 */
TEST_F(ObstacleLayerTest, testDiagonalDistanceBeyondRange)
{
  // Add observation: point at (1.0, 1.0)
  // obstacle_max_range = 1.2m
  // Distance: sqrt(10^2 + 10^2) = 14.14 cells, 14 cells > 12 cells, so should
  // NOT be marked
  addObservation(obstacle_layer_, 1.0, 1.0, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
                 true, true, 100.0, 0.0, 1.2, 0.0);
  update();

  unsigned int mx, my;
  obstacle_layer_->worldToMap(1.0, 1.0, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);

  ASSERT_NE(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test edge case: point exactly at cell_max_range boundary
 */
TEST_F(ObstacleLayerTest, testPointAtCellMaxRangeBoundary)
{
  // Add observation: point at (1.0, 0.0)
  // obstacle_max_range = 1.0m
  addObservation(obstacle_layer_, 1.0, 0.0, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
    true, true, 100.0, 0.0, 1.0, 0.0);
  update();
  unsigned int mx, my;
  obstacle_layer_->worldToMap(1.0, 0.0, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);

  ASSERT_EQ(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test edge case: point exactly at cell_min_range boundary
 */
TEST_F(ObstacleLayerTest, testPointAtCellMinRangeBoundary)
{
  // Add observation: point at (0.5, 0.0)
  // obstacle_min_range = 0.5m
  addObservation(obstacle_layer_, 0.5, 0.0, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
    true, true, 100.0, 0.0, 10.0, 0.5);
  update();

  unsigned int mx, my;
  obstacle_layer_->worldToMap(0.5, 0.0, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);

  ASSERT_EQ(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test with different resolution
 */
TEST_F(ObstacleLayerFineResolutionTest, testDifferentResolution)
{
  // Add observation: point at (0.52, 0.28)
  // Resolution: 0.05m/cell
  // Cell index: (10, 5)
  addObservation(obstacle_layer_, 0.52, 0.28, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
                 true, true, 100.0, 0.0, 1.0, 0.0);
  update();

  unsigned char cost = obstacle_layer_->getCost(10, 5);
  ASSERT_EQ(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test with origin offset
 */
TEST_F(ObstacleLayerTest, testOriginOffset)
{
  // Add observation: point at (1.75, 1.85) with origin at (0.5, 1.5)
  // obstacle_max_range = 2.0m
  addObservation(obstacle_layer_, 1.75, 1.85, MAX_Z / 2, 0.5, 1.5, MAX_Z / 2,
                 true, true, 100.0, 0.0, 2.0, 0.0);
  update();

  unsigned int mx, my;
  obstacle_layer_->worldToMap(1.75, 1.85, mx, my);
  unsigned char cost = obstacle_layer_->getCost(mx, my);
  ASSERT_EQ(cost, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test that raytracing clears cells along the path and the endpoint is marked
 * as obstacle.
 */
TEST_F(ObstacleLayerTest, testRaytraceClearsPathAndMarksEndpoint)
{
  // Mark a few cells along the path as obstacles, excluding the endpoint
  for (unsigned int x = 0; x < 4; ++x) {
    obstacle_layer_->setCost(x, 0, nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  // Add observation at (0.85, 0.0)
  addObservation(obstacle_layer_, 0.85, 0.0, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
    true, true, 2.0, 0.0, 2.0, 0.0);
  update();

  unsigned int mx_end;
  unsigned int my_end;
  obstacle_layer_->worldToMap(0.85, 0.0, mx_end, my_end);

  // Check that cells before endpoint are cleared (FREE_SPACE)
  for (unsigned int x = 0; x < mx_end; ++x) {
    unsigned char cost = obstacle_layer_->getCost(x, 0);
    ASSERT_EQ(cost, nav2_costmap_2d::FREE_SPACE);
  }

  // Check that the endpoint cell is LETHAL_OBSTACLE
  unsigned char cost_endpoint = obstacle_layer_->getCost(mx_end, my_end);
  ASSERT_EQ(cost_endpoint, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test diagonal raytracing does not clear endpoint
 */
TEST_F(ObstacleLayerTest, testDiagonalRaytraceDoesNotClearEndpoint)
{
  // Mark the endpoint as obstacle
  unsigned int mx_end, my_end;
  obstacle_layer_->worldToMap(0.75, 0.75, mx_end, my_end);
  obstacle_layer_->setCost(mx_end, my_end, nav2_costmap_2d::LETHAL_OBSTACLE);
  // Mark a cell along the diagonal path
  unsigned int mx_mid, my_mid;
  obstacle_layer_->worldToMap(0.45, 0.45, mx_mid, my_mid);
  obstacle_layer_->setCost(mx_mid, my_mid, nav2_costmap_2d::LETHAL_OBSTACLE);

  // Add observation at (0.75, 0.75)
  addObservation(obstacle_layer_, 0.75, 0.75, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
    true, true, 2.0, 0.0, 100.0, 0.0);
  update();

  // The endpoint cell should still be LETHAL_OBSTACLE
  unsigned char cost_endpoint = obstacle_layer_->getCost(mx_end, my_end);
  ASSERT_EQ(cost_endpoint, nav2_costmap_2d::LETHAL_OBSTACLE);

  // The intermediate cell should be cleared
  unsigned char cost_mid = obstacle_layer_->getCost(mx_mid, my_mid);
  ASSERT_EQ(cost_mid, nav2_costmap_2d::FREE_SPACE);
}

/**
 * Test diagonal clearing up to max range
 */
TEST_F(ObstacleLayerTest, testClearDiagonalDistance) {
  // Mark all points as obstacles
  for (unsigned int x = 0; x < obstacle_layer_->getSizeInCellsX(); x++) {
    for (unsigned int y = 0; y < obstacle_layer_->getSizeInCellsY(); y++) {
      obstacle_layer_->setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  // Add observation at (1.55, 1.55) with max clearing range of 1.0m
  // This should clear the diagonal distance up to range of 1.0m, cells (0, 0)
  // to (7, 7)
  addObservation(obstacle_layer_, 1.55, 1.55, MAX_Z / 2, 0.0, 0.0, MAX_Z / 2,
                 true, true, 1.0, 0.0, 100.0, 0.0);
  update();

  for (unsigned int i = 0; i < 8; i++) {
    ASSERT_EQ(obstacle_layer_->getCost(i, i), nav2_costmap_2d::FREE_SPACE);
  }
  ASSERT_EQ(countValues(*obstacle_layer_, nav2_costmap_2d::FREE_SPACE), 8);
  ASSERT_EQ(countValues(*obstacle_layer_, nav2_costmap_2d::LETHAL_OBSTACLE),
            20 * 20 - 8);
}

// The ray crosses cell (2, 1) but not (2, 0); Bresenham does the opposite.
static void markAndClearRayCase(std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer)
{
  layer->setCost(2, 1, nav2_costmap_2d::LETHAL_OBSTACLE);
  layer->setCost(2, 0, nav2_costmap_2d::LETHAL_OBSTACLE);
  addObservation(layer, 0.55, 0.15, MAX_Z / 2, 0.02, 0.08, MAX_Z / 2,
    false, true, 2.0, 0.0, 2.0, 0.0);
}

/**
 * Test that the default (Bresenham) raytrace misses the crossed cell
 */
TEST_F(ObstacleLayerTest, testBresenhamRaytraceMissesCrossedCell)
{
  markAndClearRayCase(obstacle_layer_);
  update();

  ASSERT_EQ(obstacle_layer_->getCost(2, 1), nav2_costmap_2d::LETHAL_OBSTACLE);
  ASSERT_EQ(obstacle_layer_->getCost(2, 0), nav2_costmap_2d::FREE_SPACE);
}

/**
 * Test that exact_raytrace clears the crossed cells only
 */
TEST_F(ObstacleLayerExactRaytraceTest, testExactRaytraceClearsCrossedCells)
{
  markAndClearRayCase(obstacle_layer_);
  update();

  ASSERT_EQ(obstacle_layer_->getCost(2, 1), nav2_costmap_2d::FREE_SPACE);
  ASSERT_EQ(obstacle_layer_->getCost(2, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test that exact_raytrace stops clearing at raytrace_max_range and still marks the end point
 */
TEST_F(ObstacleLayerExactRaytraceTest, testExactRaytraceRangesAndMarking)
{
  for (unsigned int x = 0; x < 10; ++x) {
    obstacle_layer_->setCost(x, 0, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  // 0.52 m from x = 0.05 ends in cell 5
  addObservation(obstacle_layer_, 0.95, 0.05, MAX_Z / 2, 0.05, 0.05, MAX_Z / 2,
    false, true, 0.52, 0.0, 2.0, 0.0);
  // Marks (3, 1); the ray to it also clears (1, 1)
  addObservation(obstacle_layer_, 0.35, 0.15, MAX_Z / 2, 0.05, 0.15, MAX_Z / 2,
    true, true, 2.0, 0.0, 2.0, 0.0);
  obstacle_layer_->setCost(1, 1, nav2_costmap_2d::LETHAL_OBSTACLE);
  update();

  for (unsigned int x = 0; x <= 5; ++x) {
    ASSERT_EQ(obstacle_layer_->getCost(x, 0), nav2_costmap_2d::FREE_SPACE) << "x " << x;
  }
  for (unsigned int x = 6; x < 10; ++x) {
    ASSERT_EQ(obstacle_layer_->getCost(x, 0), nav2_costmap_2d::LETHAL_OBSTACLE) << "x " << x;
  }
  ASSERT_EQ(obstacle_layer_->getCost(1, 1), nav2_costmap_2d::FREE_SPACE);
  ASSERT_EQ(obstacle_layer_->getCost(3, 1), nav2_costmap_2d::LETHAL_OBSTACLE);
}

// In rows y_lo..y_hi, expects only the cells in `free` to be cleared.
static void expectClearedCells(
  std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer, unsigned int y_lo, unsigned int y_hi,
  const std::set<std::pair<unsigned int, unsigned int>> & free)
{
  for (unsigned int y = y_lo; y <= y_hi; ++y) {
    for (unsigned int x = 0; x < layer->getSizeInCellsX(); ++x) {
      const unsigned char cost = free.count({x, y}) ?
        nav2_costmap_2d::FREE_SPACE : nav2_costmap_2d::LETHAL_OBSTACLE;
      EXPECT_EQ(layer->getCost(x, y), cost) << "cell " << x << ", " << y;
    }
  }
}

/**
 * Test that exact_raytrace starts clearing at raytrace_min_range
 */
TEST_F(ObstacleLayerExactRaytraceTest, testExactRaytraceMinRange)
{
  for (unsigned int x = 0; x < 20; ++x) {
    obstacle_layer_->setCost(x, 0, nav2_costmap_2d::LETHAL_OBSTACLE);
    obstacle_layer_->setCost(x, 1, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  // At 0.3 m this ray is in (3, 1); Bresenham starts in (2, 0) and misses (3, 1).
  addObservation(obstacle_layer_, 0.55, 0.15, MAX_Z / 2, 0.02, 0.08, MAX_Z / 2,
    false, true, 2.0, 0.3, 2.0, 0.0);
  update();

  expectClearedCells(obstacle_layer_, 0, 1, {{3, 1}, {4, 1}, {5, 1}});
}

/**
 * Test that exact_raytrace clears up to the map edge for a point outside the map
 */
TEST_F(ObstacleLayerExactRaytraceTest, testExactRaytracePointOutsideMap)
{
  for (unsigned int x = 0; x < 20; ++x) {
    for (unsigned int y = 5; y <= 7; ++y) {
      obstacle_layer_->setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  // The ray leaves the map in (19, 7). Bresenham misses (11..12, 6) and (17..19, 6).
  addObservation(obstacle_layer_, 3.05, 0.85, MAX_Z / 2, 1.05, 0.58, MAX_Z / 2,
    false, true, 5.0, 0.0, 5.0, 0.0);
  update();

  expectClearedCells(
    obstacle_layer_, 5, 7,
    {{10, 5}, {11, 5}, {11, 6}, {12, 6}, {13, 6}, {14, 6}, {15, 6}, {16, 6}, {17, 6}, {18, 6},
      {19, 6}, {19, 7}});
}

/**
 * Test that exact_raytrace can be switched on while the layer is active
 */
TEST_F(ObstacleLayerTest, testExactRaytraceDynamicParameter)
{
  obstacle_layer_->activate();
  node_->set_parameter(rclcpp::Parameter("obstacles.exact_raytrace", true));
  markAndClearRayCase(obstacle_layer_);
  update();
  obstacle_layer_->deactivate();

  ASSERT_EQ(obstacle_layer_->getCost(2, 1), nav2_costmap_2d::FREE_SPACE);
  ASSERT_EQ(obstacle_layer_->getCost(2, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
}

// Marks an object, sweeps beams past it as if it had left, and returns the lethal cells left.
static int objectCellsLeft(std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer, double res)
{
  const double sx = 0.11, sy = 0.113, deg = M_PI / 180.0;
  const double cx = sx + 4.5 * std::cos(37 * deg), cy = sy + 4.5 * std::sin(37 * deg);
  for (unsigned int y = 0; y < layer->getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < layer->getSizeInCellsX(); ++x) {
      if (std::hypot((x + 0.5) * res - cx, (y + 0.5) * res - cy) < 0.25) {
        layer->setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  for (int k = 0; k <= 48; ++k) {
    const double th = (31.0 + 0.25 * k) * deg;
    addObservation(layer, sx + 5.4 * std::cos(th), sy + 5.4 * std::sin(th), MAX_Z / 2,
      sx, sy, MAX_Z / 2, false, true, 5.5, 0.0, 5.5, 0.0);
  }
  double min_x, min_y, max_x, max_y;
  layer->updateBounds(0.0, 0.0, 0.0, &min_x, &min_y, &max_x, &max_y);
  return countValues(*layer, nav2_costmap_2d::LETHAL_OBSTACLE);
}

/**
 * Test that Bresenham leaves some cells of a departed object
 */
TEST_F(ObstacleLayerWideBresenhamTest, testBresenhamLeavesObjectCells)
{
  ASSERT_GT(objectCellsLeft(obstacle_layer_, 0.025), 0);
}

/**
 * Test that exact_raytrace clears every cell of an object that left
 */
TEST_F(ObstacleLayerWideExactRaytraceTest, testExactRaytraceClearsObjectCells)
{
  ASSERT_EQ(objectCellsLeft(obstacle_layer_, 0.025), 0);
}

constexpr double SCAN_X = 0.11, SCAN_Y = 0.113;

// Adds a clearing-only scan that starts at angle_min, projected like the layer does it.
static void addScan(
  std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer, double angle_min, double angle_step,
  const std::vector<float> & ranges)
{
  sensor_msgs::msg::LaserScan scan;
  scan.angle_min = angle_min;
  scan.angle_increment = angle_step;
  scan.angle_max = angle_min + angle_step * (ranges.size() - 1);
  scan.range_max = 30.0;
  scan.ranges = ranges;
  sensor_msgs::msg::PointCloud2 cloud;
  laser_geometry::LaserProjection().projectLaser(scan, cloud);
  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x"), iter_y(cloud, "y");
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
    *iter_x += SCAN_X;
    *iter_y += SCAN_Y;
  }
  geometry_msgs::msg::Point origin;
  origin.x = SCAN_X;
  origin.y = SCAN_Y;
  origin.z = MAX_Z / 2;
  nav2_costmap_2d::Observation obs(origin, cloud, 5.5, 0.0, 5.5, 0.0);
  layer->addStaticObservation(std::move(obs), false, true);
}

static void fillLethal(std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer)
{
  for (unsigned int y = 0; y < layer->getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < layer->getSizeInCellsX(); ++x) {
      layer->setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
}

static void updateLayer(std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer)
{
  double min_x, min_y, max_x, max_y;
  layer->updateBounds(0.0, 0.0, 0.0, &min_x, &min_y, &max_x, &max_y);
}

// Lethal cells left with their center 3.5 to 5 m away, at least 1 degree inside the given angles
static int cellsLeftInSector(
  std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer, double res, double from, double to)
{
  const double margin = M_PI / 180.0;
  int left = 0;
  for (unsigned int y = 0; y < layer->getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < layer->getSizeInCellsX(); ++x) {
      const double dx = (x + 0.5) * res - SCAN_X, dy = (y + 0.5) * res - SCAN_Y;
      const double dist = std::hypot(dx, dy), angle = std::atan2(dy, dx);
      const bool inside = std::fabs(dist - 4.25) < 0.75 &&
        std::fabs(angle - (from + to) / 2) < (to - from) / 2 - margin;
      left += inside && layer->getCost(x, y) == nav2_costmap_2d::LETHAL_OBSTACLE;
    }
  }
  return left;
}

/**
 * Test that exact_raytrace clears between scan beams that are more than a cell apart
 */
TEST_F(ObstacleLayerWideExactRaytraceTest, testExactRaytraceClearsBetweenScanBeams)
{
  // 0.5 degree steps: 3.9 cm between beams at 4.5 m, with 2.5 cm cells
  const double step = 0.5 * M_PI / 180.0;
  fillLethal(obstacle_layer_);
  addScan(obstacle_layer_, 0.3, step, std::vector<float>(80, 5.4));
  updateLayer(obstacle_layer_);

  ASSERT_EQ(cellsLeftInSector(obstacle_layer_, 0.025, 0.3, 0.3 + 79 * step), 0);
}

/**
 * Test that exact_raytrace doesn't clear between beams with a missing beam between them
 */
TEST_F(ObstacleLayerWideExactRaytraceTest, testExactRaytraceKeepsCellsBehindMissingBeams)
{
  const double step = 0.5 * M_PI / 180.0;
  std::vector<float> ranges(80, 5.4);
  std::fill(ranges.begin() + 35, ranges.begin() + 45, std::numeric_limits<float>::quiet_NaN());
  fillLethal(obstacle_layer_);
  addScan(obstacle_layer_, 0.3, step, ranges);
  updateLayer(obstacle_layer_);

  ASSERT_EQ(cellsLeftInSector(obstacle_layer_, 0.025, 0.3, 0.3 + 34 * step), 0);
  ASSERT_EQ(cellsLeftInSector(obstacle_layer_, 0.025, 0.3 + 45 * step, 0.3 + 79 * step), 0);
  ASSERT_GT(cellsLeftInSector(obstacle_layer_, 0.025, 0.3 + 34 * step, 0.3 + 45 * step), 100);
}

/**
 * Test that exact_raytrace doesn't clear the wall cells that neighboring beams graze
 */
TEST_F(ObstacleLayerWideExactRaytraceTest, testExactRaytraceKeepsGrazedWall)
{
  // Wall along y = 1.01 m, seen from 0.9 m aside at a shallow angle
  const double step = 0.25 * M_PI / 180.0, wall_y = 1.01;
  std::vector<float> ranges;
  for (int i = 0; i < 100; ++i) {
    ranges.push_back((wall_y - SCAN_Y) / std::sin(0.2 + i * step));
  }
  fillLethal(obstacle_layer_);
  addScan(obstacle_layer_, 0.2, step, ranges);
  updateLayer(obstacle_layer_);

  // The first and last beam have a neighbor on one side only, so their lines clear wall cells
  const unsigned int row = static_cast<unsigned int>(wall_y / 0.025);
  for (int i = 2; i < 98; ++i) {
    const double x = SCAN_X + ranges[i] * std::cos(0.2 + i * step);
    ASSERT_EQ(
      obstacle_layer_->getCost(static_cast<unsigned int>(x / 0.025), row),
      nav2_costmap_2d::LETHAL_OBSTACLE) << "beam " << i;
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

/**
 * Test that laser scans buffered from two threads at once, as the message filters deliver them from the executor and
 * the TF listener thread, do not corrupt the shared projector
 */
TEST(ObstacleLayerConcurrencyTest, testLaserScansFromTwoThreads)
{
  auto node = std::make_shared<TestLifecycleNode>("obstacle_concurrency_test_node");
  node->declare_parameter("map_topic", rclcpp::ParameterValue(std::string("map")));
  node->declare_parameter("track_unknown_space", rclcpp::ParameterValue(false));
  node->declare_parameter("use_maximum", rclcpp::ParameterValue(false));
  node->declare_parameter("lethal_cost_threshold", rclcpp::ParameterValue(100));
  node->declare_parameter("inscribed_obstacle_cost_value", rclcpp::ParameterValue(99));
  node->declare_parameter(
    "unknown_cost_value",
    rclcpp::ParameterValue(static_cast<unsigned char>(0xff)));
  node->declare_parameter("trinary_costmap", rclcpp::ParameterValue(true));
  node->declare_parameter("transform_tolerance", rclcpp::ParameterValue(0.3));
  node->declare_parameter("observation_sources", rclcpp::ParameterValue(std::string("")));

  nav2_costmap_2d::LayeredCostmap layers("frame", false, false);
  layers.resizeMap(20, 20, 0.1, 0, 0);
  nav2::TransformBuffer tf(node->get_clock());
  std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer;
  addObstacleLayer(layers, tf, node, layer);
  auto buffer = std::make_shared<nav2_costmap_2d::ObservationBuffer>(
    node, "scan", 0.0, 0.0, -1.0, 1.0, 3.0, 0.0, 3.0, 0.0, tf, "frame", "frame",
    tf2::durationFromSec(0.3));

  // scans of different sizes: the projector rebuilds its cached angles at each change
  const auto scan = [](int size) {
      auto message = std::make_shared<sensor_msgs::msg::LaserScan>();
      message->header.frame_id = "frame";
      message->angle_min = -M_PI;
      message->angle_max = M_PI;
      message->angle_increment = 2 * M_PI / size;
      message->range_min = 0.05;
      message->range_max = 10.0;
      message->ranges.assign(size, 1.0f);
      return sensor_msgs::msg::LaserScan::ConstSharedPtr(message);
    };
  const auto feed = [&](int size, bool valid_inf) {
      const auto a = scan(size);
      const auto b = scan(size + 37);
      for (int i = 0; i < 2000; i++) {
        const auto & message = i % 2 ? a : b;
        if (valid_inf) {
          layer->laserScanValidInfCallback(message, buffer);
        } else {
          layer->laserScanCallback(message, buffer);
        }
      }
    };
  std::thread executor(feed, 500, false);
  std::thread tf_listener(feed, 720, true);
  executor.join();
  tf_listener.join();

  std::vector<nav2_costmap_2d::Observation::ConstSharedPtr> observations;
  buffer->lock();
  buffer->getObservations(observations);
  buffer->unlock();
  EXPECT_FALSE(observations.empty());
}
