// Copyright (c) 2020 Shivang Patel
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

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <utility>
#include <vector>
#include <memory>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_costmap_2d/footprint.hpp"

TEST(collision_footprint, test_basic)
{
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_ =
    std::make_shared<nav2_costmap_2d::Costmap2D>(100, 100, 0.1, 0, 0, 0);

  geometry_msgs::msg::Point p1;
  p1.x = -0.5;
  p1.y = 0.0;
  geometry_msgs::msg::Point p2;
  p2.x = 0.0;
  p2.y = 0.5;
  geometry_msgs::msg::Point p3;
  p3.x = 0.5;
  p3.y = 0.0;
  geometry_msgs::msg::Point p4;
  p4.x = 0.0;
  p4.y = -0.5;

  nav2_costmap_2d::Footprint footprint = {p1, p2, p3, p4};

  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap_);

  auto value = collision_checker.footprintCostAtPose(5.0, 5.0, 0.0, footprint);

  EXPECT_NEAR(value, 0.0, 0.001);
}

TEST(collision_footprint, test_footprint_cost_lethal_precedence)
{
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_ =
    std::make_shared<nav2_costmap_2d::Costmap2D>(10, 10, 1.0, 0, 0, 0);

  geometry_msgs::msg::Point p1;
  p1.x = 2.5;
  p1.y = 2.5;
  geometry_msgs::msg::Point p2;
  p2.x = 6.5;
  p2.y = 2.5;
  geometry_msgs::msg::Point p3;
  p3.x = 6.5;
  p3.y = 6.5;
  geometry_msgs::msg::Point p4;
  p4.x = 2.5;
  p4.y = 6.5;

  nav2_costmap_2d::Footprint footprint = {p1, p2, p3, p4};
  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap_);

  costmap_->setCost(4, 2, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_EQ(collision_checker.footprintCost(footprint), 255.0);

  costmap_->setCost(6, 4, nav2_costmap_2d::LETHAL_OBSTACLE);
  // Check every starting vertex, including when the lethal edge is the closing edge.
  for (size_t i = 0; i < footprint.size(); ++i) {
    EXPECT_EQ(collision_checker.footprintCost(footprint), 254.0);
    std::rotate(footprint.begin(), footprint.begin() + 1, footprint.end());
  }
}

TEST(collision_footprint, test_point_cost)
{
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_ =
    std::make_shared<nav2_costmap_2d::Costmap2D>(100, 100, 0.1, 0, 0, 0);

  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap_);

  auto value = collision_checker.pointCost(50, 50);

  EXPECT_NEAR(value, 0.0, 0.001);
}

TEST(collision_footprint, test_world_to_map)
{
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_ =
    std::make_shared<nav2_costmap_2d::Costmap2D>(100, 100, 0.1, 0, 0, 0);

  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap_);

  unsigned int x, y;

  collision_checker.worldToMap(1.0, 1.0, x, y);

  auto value = collision_checker.pointCost(x, y);

  EXPECT_NEAR(value, 0.0, 0.001);

  costmap_->setCost(50, 50, 200);
  collision_checker.worldToMap(5.0, 5.0, x, y);

  EXPECT_NEAR(collision_checker.pointCost(x, y), 200.0, 0.001);
}

TEST(collision_footprint, test_footprint_at_pose_with_movement)
{
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_ =
    std::make_shared<nav2_costmap_2d::Costmap2D>(100, 100, 0.1, 0, 0, 254);

  for (unsigned int i = 40; i <= 60; ++i) {
    for (unsigned int j = 40; j <= 60; ++j) {
      costmap_->setCost(i, j, 0);
    }
  }

  geometry_msgs::msg::Point p1;
  p1.x = -1.0;
  p1.y = 1.0;
  geometry_msgs::msg::Point p2;
  p2.x = 1.0;
  p2.y = 1.0;
  geometry_msgs::msg::Point p3;
  p3.x = 1.0;
  p3.y = -1.0;
  geometry_msgs::msg::Point p4;
  p4.x = -1.0;
  p4.y = -1.0;

  nav2_costmap_2d::Footprint footprint = {p1, p2, p3, p4};

  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap_);

  auto value = collision_checker.footprintCostAtPose(5.0, 5.0, 0.0, footprint);
  EXPECT_NEAR(value, 0.0, 0.001);

  auto up_value = collision_checker.footprintCostAtPose(5.0, 4.9, 0.0, footprint);
  EXPECT_NEAR(up_value, 254.0, 0.001);

  auto down_value = collision_checker.footprintCostAtPose(5.0, 5.2, 0.0, footprint);
  EXPECT_NEAR(down_value, 254.0, 0.001);
}

TEST(collision_footprint, test_point_and_line_cost)
{
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_ =
    std::make_shared<nav2_costmap_2d::Costmap2D>(100, 100, 0.10000, 0, 0.0, 0.0);

  costmap_->setCost(62, 50, 254);
  costmap_->setCost(39, 60, 254);

  geometry_msgs::msg::Point p1;
  p1.x = -1.0;
  p1.y = 1.0;
  geometry_msgs::msg::Point p2;
  p2.x = 1.0;
  p2.y = 1.0;
  geometry_msgs::msg::Point p3;
  p3.x = 1.0;
  p3.y = -1.0;
  geometry_msgs::msg::Point p4;
  p4.x = -1.0;
  p4.y = -1.0;

  nav2_costmap_2d::Footprint footprint = {p1, p2, p3, p4};

  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap_);

  auto value = collision_checker.footprintCostAtPose(5.0, 5.0, 0.0, footprint);
  EXPECT_NEAR(value, 0.0, 0.001);

  auto left_value = collision_checker.footprintCostAtPose(4.9, 5.0, 0.0, footprint);
  EXPECT_NEAR(left_value, 254.0, 0.001);

  auto right_value = collision_checker.footprintCostAtPose(5.2, 5.0, 0.0, footprint);
  EXPECT_NEAR(right_value, 254.0, 0.001);
}

TEST(collision_footprint, not_enough_points)
{
  geometry_msgs::msg::Point p1;
  p1.x = 2.0;
  p1.y = 2.0;

  geometry_msgs::msg::Point p2;
  p2.x = -2.0;
  p2.y = -2.0;

  std::vector<geometry_msgs::msg::Point> footprint = {p1, p2};
  double min_dist = 0.0;
  double max_dist = 0.0;

  std::tie(min_dist, max_dist) = nav2_costmap_2d::calculateMinAndMaxDistances(footprint);
  EXPECT_EQ(min_dist, std::numeric_limits<double>::max());
  EXPECT_EQ(max_dist, 0.0f);
}

TEST(collision_footprint, to_point_32) {
  geometry_msgs::msg::Point p;
  p.x = 123.0;
  p.y = 456.0;
  p.z = 789.0;

  geometry_msgs::msg::Point32 p32;
  p32 = nav2_costmap_2d::toPoint32(p);
  EXPECT_NEAR(p.x, p32.x, 1e-5);
  EXPECT_NEAR(p.y, p32.y, 1e-5);
  EXPECT_NEAR(p.z, p32.z, 1e-5);
}

TEST(collision_footprint, to_polygon) {
  geometry_msgs::msg::Point p1;
  p1.x = 1.2;
  p1.y = 3.4;
  p1.z = 5.1;

  geometry_msgs::msg::Point p2;
  p2.x = -5.6;
  p2.y = -7.8;
  p2.z = -9.1;
  std::vector<geometry_msgs::msg::Point> pts = {p1, p2};

  geometry_msgs::msg::Polygon poly;
  poly = nav2_costmap_2d::toPolygon(pts);

  EXPECT_EQ(2u, sizeof(poly.points) / sizeof(poly.points[0]));
  EXPECT_NEAR(poly.points[0].x, p1.x, 1e-5);
  EXPECT_NEAR(poly.points[0].y, p1.y, 1e-5);
  EXPECT_NEAR(poly.points[0].z, p1.z, 1e-5);
  EXPECT_NEAR(poly.points[1].x, p2.x, 1e-5);
  EXPECT_NEAR(poly.points[1].y, p2.y, 1e-5);
  EXPECT_NEAR(poly.points[1].z, p2.z, 1e-5);
}

TEST(collision_footprint, make_footprint_from_string) {
  std::vector<geometry_msgs::msg::Point> footprint;
  bool result = nav2_costmap_2d::makeFootprintFromString(
    "[[1, 2.2], [.3, -4e4], [-.3, -4e4], [-1, 2.2]]", footprint);
  EXPECT_EQ(result, true);
  EXPECT_EQ(4u, footprint.size());
  EXPECT_NEAR(footprint[0].x, 1.0, 1e-5);
  EXPECT_NEAR(footprint[0].y, 2.2, 1e-5);
  EXPECT_NEAR(footprint[1].x, 0.3, 1e-5);
  EXPECT_NEAR(footprint[1].y, -4e4, 1e-5);
  EXPECT_NEAR(footprint[2].x, -0.3, 1e-5);
  EXPECT_NEAR(footprint[2].y, -4e4, 1e-5);
  EXPECT_NEAR(footprint[3].x, -1.0, 1e-5);
  EXPECT_NEAR(footprint[3].y, 2.2, 1e-5);
}

TEST(collision_footprint, make_footprint_from_string_parse_error) {
  std::vector<geometry_msgs::msg::Point> footprint;
  bool result = nav2_costmap_2d::makeFootprintFromString(
    "[[bad_string", footprint);
  EXPECT_EQ(result, false);
}

TEST(collision_footprint, make_footprint_from_string_two_points_error) {
  std::vector<geometry_msgs::msg::Point> footprint;
  bool result = nav2_costmap_2d::makeFootprintFromString(
    "[[1, 2.2], [.3, -4e4]", footprint);
  EXPECT_EQ(result, false);
}

TEST(collision_footprint, make_footprint_from_string_not_pairs) {
  std::vector<geometry_msgs::msg::Point> footprint;
  bool result = nav2_costmap_2d::makeFootprintFromString(
    "[[1, 2.2], [.3, -4e4], [-.3, -4e4], [-1, 2.2, 5.6]]", footprint);
  EXPECT_EQ(result, false);
}

// The edge (2,2)-(7,4) clips cell (6,3), which Bresenham skips
TEST(collision_footprint, test_supercover_finds_clipped_cell)
{
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(10, 10, 1.0, 0, 0, 0);
  costmap->setCost(6, 3, nav2_costmap_2d::LETHAL_OBSTACLE);

  geometry_msgs::msg::Point p1, p2, p3;
  p1.x = 2.5;
  p1.y = 2.5;
  p2.x = 7.5;
  p2.y = 4.5;
  p3.x = 2.5;
  p3.y = 7.5;
  const nav2_costmap_2d::Footprint footprint = {p1, p2, p3};

  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap);
  EXPECT_EQ(collision_checker.footprintCost(footprint), 0.0);
  costmap->setUseSupercover(true);
  EXPECT_EQ(
    collision_checker.footprintCost(footprint),
    static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE));

  const std::vector<nav2_costmap_2d::MapLocation> polygon = {{2, 2, 0}, {7, 4, 0}, {2, 7, 0}};
  auto contains_clipped_cell = [](const std::vector<nav2_costmap_2d::MapLocation> & cells) {
      return std::any_of(
        cells.begin(), cells.end(), [](const auto & c) {return c.x == 6 && c.y == 3;});
    };
  std::vector<nav2_costmap_2d::MapLocation> cells;
  costmap->convexFillCells(polygon, cells);
  EXPECT_FALSE(contains_clipped_cell(cells));
  cells.clear();
  costmap->convexFillCells(polygon, cells, true);
  EXPECT_TRUE(contains_clipped_cell(cells));
}

TEST(collision_footprint, test_supercover_fill_is_superset)
{
  nav2_costmap_2d::Costmap2D costmap(30, 30, 1.0, 0, 0, 0);
  const std::vector<nav2_costmap_2d::MapLocation> polygon =
  {{3, 2, 0}, {25, 9, 0}, {19, 27, 0}, {4, 15, 0}};
  std::vector<nav2_costmap_2d::MapLocation> bres, sc;
  costmap.convexFillCells(polygon, bres);
  costmap.convexFillCells(polygon, sc, true);
  auto key = [](const nav2_costmap_2d::MapLocation & c) {return c.y * 30 + c.x;};
  std::set<unsigned int> sc_keys;
  for (const auto & c : sc) {
    sc_keys.insert(key(c));
  }
  for (const auto & c : bres) {
    EXPECT_TRUE(sc_keys.count(key(c))) << c.x << "," << c.y;
  }
  std::set<unsigned int> bres_keys;
  for (const auto & c : bres) {
    bres_keys.insert(key(c));
  }
  EXPECT_GT(sc_keys.size(), bres_keys.size());

  std::vector<nav2_costmap_2d::MapLocation> cells;
  costmap.polygonOutlineCells({}, cells, true);
  EXPECT_TRUE(cells.empty());
  costmap.polygonOutlineCells({{5, 5, 0}}, cells, true);
  ASSERT_EQ(cells.size(), 1u);
  EXPECT_EQ(cells[0].x, 5u);
  EXPECT_EQ(cells[0].y, 5u);
}

namespace
{
geometry_msgs::msg::Point point(double x, double y)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  return p;
}

double supercoverCost(
  const std::shared_ptr<nav2_costmap_2d::Costmap2D> & costmap,
  const nav2_costmap_2d::Footprint & footprint, bool supercover)
{
  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap);
  costmap->setUseSupercover(supercover);
  return collision_checker.footprintCost(footprint);
}
}  // namespace

// Clipped-cell case in all 8 mirror/transpose orientations
TEST(collision_footprint, test_supercover_clipped_cell_in_every_direction)
{
  const double lethal = static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
  for (int t = 0; t < 8; ++t) {
    auto map = [t](double x, double y) {
        if (t & 1) {x = 10.0 - x;}
        if (t & 2) {y = 10.0 - y;}
        if (t & 4) {std::swap(x, y);}
        return point(x, y);
      };
    auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(10, 10, 1.0, 0, 0, 0);
    const auto cell = map(6.5, 3.5);
    costmap->setCost(
      static_cast<unsigned int>(cell.x), static_cast<unsigned int>(cell.y),
      nav2_costmap_2d::LETHAL_OBSTACLE);
    const nav2_costmap_2d::Footprint footprint = {map(2.5, 2.5), map(7.5, 4.5), map(2.5, 7.5)};

    EXPECT_LT(supercoverCost(costmap, footprint, false), lethal) << "direction " << t;
    EXPECT_EQ(supercoverCost(costmap, footprint, true), lethal) << "direction " << t;
  }
}

// The edge from the last vertex back to the first is traced on its own code path
TEST(collision_footprint, test_supercover_closing_edge)
{
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(10, 10, 1.0, 0, 0, 0);
  costmap->setCost(6, 3, nav2_costmap_2d::LETHAL_OBSTACLE);
  const nav2_costmap_2d::Footprint footprint = {point(7.5, 4.5), point(2.5, 7.5), point(2.5, 2.5)};

  EXPECT_EQ(supercoverCost(costmap, footprint, false), 0.0);
  EXPECT_EQ(
    supercoverCost(costmap, footprint, true),
    static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE));
}

// A rotated 0.6 x 0.4 m robot covers 74% of lethal cell (20, 20)
TEST(collision_footprint, test_supercover_rotated_robot)
{
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(40, 40, 0.05, 0, 0, 0);
  costmap->setCost(20, 20, nav2_costmap_2d::LETHAL_OBSTACLE);
  const nav2_costmap_2d::Footprint robot =
  {point(0.3, 0.2), point(-0.3, 0.2), point(-0.3, -0.2), point(0.3, -0.2)};
  const double yaw = 15.0 * M_PI / 180.0;

  nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>
  collision_checker(costmap);
  EXPECT_LT(
    collision_checker.footprintCostAtPose(0.80, 1.16, yaw, robot),
    static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE));
  costmap->setUseSupercover(true);
  EXPECT_EQ(
    collision_checker.footprintCostAtPose(0.80, 1.16, yaw, robot),
    static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE));
}

TEST(collision_footprint, test_supercover_setting_is_copied)
{
  nav2_costmap_2d::Costmap2D costmap(10, 10, 1.0, 0, 0, 0);
  EXPECT_FALSE(costmap.getUseSupercover());
  costmap.setUseSupercover(true);
  const nav2_costmap_2d::Costmap2D copy(costmap);
  EXPECT_TRUE(copy.getUseSupercover());
}

TEST(collision_footprint, test_supercover_footprint_clearing)
{
  const nav2_costmap_2d::Footprint footprint = {point(2.5, 2.5), point(7.5, 4.5), point(2.5, 7.5)};
  for (const bool supercover : {false, true}) {
    nav2_costmap_2d::Costmap2D costmap(10, 10, 1.0, 0, 0, 0);
    costmap.setCost(6, 3, nav2_costmap_2d::LETHAL_OBSTACLE);
    costmap.setUseSupercover(supercover);
    ASSERT_TRUE(costmap.setConvexPolygonCost(footprint, nav2_costmap_2d::FREE_SPACE));
    EXPECT_EQ(
      costmap.getCost(6, 3),
      supercover ? nav2_costmap_2d::FREE_SPACE : nav2_costmap_2d::LETHAL_OBSTACLE);
  }
}

// Supercover does not over-report a lethal cell the edge never touches
TEST(collision_footprint, test_supercover_untouched_cell_stays_free)
{
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(10, 10, 1.0, 0, 0, 0);
  costmap->setCost(4, 2, nav2_costmap_2d::LETHAL_OBSTACLE);
  const nav2_costmap_2d::Footprint footprint = {point(2.5, 2.5), point(7.5, 4.5), point(2.5, 7.5)};

  EXPECT_EQ(supercoverCost(costmap, footprint, false), 0.0);
  EXPECT_EQ(supercoverCost(costmap, footprint, true), 0.0);
}

// An edge through an exact cell corner counts both cells beside the corner
TEST(collision_footprint, test_supercover_exact_corner)
{
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(10, 10, 1.0, 0, 0, 0);
  costmap->setCost(3, 2, nav2_costmap_2d::LETHAL_OBSTACLE);
  const nav2_costmap_2d::Footprint footprint = {point(2.5, 2.5), point(6.5, 6.5), point(2.5, 6.5)};

  EXPECT_EQ(supercoverCost(costmap, footprint, false), 0.0);
  EXPECT_EQ(
    supercoverCost(costmap, footprint, true),
    static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE));
}
