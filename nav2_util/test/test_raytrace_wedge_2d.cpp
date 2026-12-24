// Copyright (c) 2026 Rapyuta Robotics Co., Ltd.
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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>
#include <set>
#include <utility>

#include "nav2_util/raytrace_wedge_2d.hpp"

namespace
{

constexpr unsigned int SIZE_X = 50;
constexpr unsigned int SIZE_Y = 40;

using Cell = std::pair<unsigned int, unsigned int>;

std::set<Cell> wedgeCells(
  double x0, double y0, double angle_a, double angle_b, double max_length, double min_length = 0.0)
{
  std::set<Cell> cells;
  nav2_util::raytraceWedge(
    [&cells](unsigned int off) {
      ASSERT_LT(off, SIZE_X * SIZE_Y);
      cells.emplace(off % SIZE_X, off / SIZE_X);
    },
    x0, y0, std::cos(angle_a), std::sin(angle_a), std::cos(angle_b), std::sin(angle_b),
    SIZE_X, SIZE_Y, max_length, min_length);
  return cells;
}

}  // namespace

// Every visited center is in the wedge, and every center in it (but its curved end) is visited.
TEST(RaytraceWedge, MatchesCellCenters)
{
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  for (int i = 0; i < 2000; ++i) {
    const double x0 = SIZE_X * unit(rng), y0 = SIZE_Y * unit(rng);
    const double angle = 2.0 * M_PI * unit(rng), width = 0.002 + 0.1 * unit(rng);
    const double max_length = 60.0 * unit(rng);
    const auto cells = wedgeCells(x0, y0, angle, angle + width, max_length);
    for (unsigned int y = 0; y < SIZE_Y; ++y) {
      for (unsigned int x = 0; x < SIZE_X; ++x) {
        const double dx = x + 0.5 - x0, dy = y + 0.5 - y0;
        const double dist = std::hypot(dx, dy);
        const double rel = std::remainder(std::atan2(dy, dx) - angle, 2.0 * M_PI);
        if (cells.count({x, y})) {
          ASSERT_TRUE(rel > -1e-6 && rel < width + 1e-6) << "cell " << x << ", " << y;
          ASSERT_LE(dist, max_length + 1e-6) << "cell " << x << ", " << y;
        } else {
          ASSERT_FALSE(
            rel > 1e-6 && rel < width - 1e-6 && dist < max_length * (1.0 - width) - 1e-6)
            << "cell " << x << ", " << y;
        }
      }
    }
  }
}

TEST(RaytraceWedge, NeighborsLeaveNoGap)
{
  const double x0 = 25.3, y0 = 20.7, step = 0.5 * M_PI / 180.0;
  std::set<Cell> cells;
  for (int i = 0; i < 720; ++i) {
    cells.merge(wedgeCells(x0, y0, i * step, (i + 1) * step, 100.0));
  }
  EXPECT_EQ(cells.size(), SIZE_X * SIZE_Y);
}

TEST(RaytraceWedge, MaxAndMinLength)
{
  const std::set<Cell> expected = {{4, 5}, {5, 5}, {6, 5}, {7, 5}};
  EXPECT_EQ(wedgeCells(2.5, 5.5, -0.02, 0.02, 5.1, 1.9), expected);
  EXPECT_TRUE(wedgeCells(2.5, 5.5, -0.02, 0.02, 2.0, 3.0).empty());
  EXPECT_TRUE(wedgeCells(2.5, 5.5, -0.02, 0.02, -0.5).empty());
}

TEST(RaytraceWedge, StopsAtMapBorder)
{
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_EQ(wedgeCells(47.5, 5.5, -0.02, 0.02, inf), (std::set<Cell>{{47, 5}, {48, 5}, {49, 5}}));
  EXPECT_EQ(wedgeCells(5.5, 2.5, -M_PI_2 - 0.02, -M_PI_2 + 0.02, inf),
    (std::set<Cell>{{5, 0}, {5, 1}, {5, 2}}));
}
