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

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include "nav2_util/raytrace_cells_2d.hpp"
#include "nav2_util/raytrace_line_2d.hpp"

namespace
{

constexpr unsigned int SIZE_X = 20;
constexpr unsigned int SIZE_Y = 20;

using Cell = std::pair<unsigned int, unsigned int>;

std::vector<Cell> exactCells(
  double x0, double y0, double x1, double y1,
  double max_length = std::numeric_limits<double>::max(), double min_length = 0.0)
{
  std::vector<Cell> cells;
  nav2_util::raytraceCells(
    [&cells](unsigned int off) {cells.emplace_back(off % SIZE_X, off / SIZE_X);},
    x0, y0, x1, y1, SIZE_X, SIZE_Y, max_length, min_length);
  return cells;
}

std::set<Cell> bresenhamCells(unsigned int x0, unsigned int y0, unsigned int x1, unsigned int y1)
{
  std::set<Cell> cells;
  nav2_util::raytraceLine(
    [&cells](unsigned int off) {cells.emplace(off % SIZE_X, off / SIZE_X);},
    x0, y0, x1, y1, SIZE_X);
  return cells;
}

// True if the segment crosses the open interior of the unit cell (x, y), not just touches it
// (Liang-Barsky clip)
bool segmentCrossesCell(double x0, double y0, double x1, double y1, unsigned int x, unsigned int y)
{
  double t0 = 0.0, t1 = 1.0;
  const double d[2] = {x1 - x0, y1 - y0};
  const double p0[2] = {x0, y0};
  const double lo[2] = {static_cast<double>(x), static_cast<double>(y)};
  for (int a = 0; a < 2; ++a) {
    if (d[a] == 0.0) {
      if (p0[a] < lo[a] || p0[a] > lo[a] + 1.0) {return false;}
      continue;
    }
    double ta = (lo[a] - p0[a]) / d[a], tb = (lo[a] + 1.0 - p0[a]) / d[a];
    if (ta > tb) {std::swap(ta, tb);}
    t0 = std::max(t0, ta);
    t1 = std::min(t1, tb);
  }
  return t1 - t0 > 1e-9;
}

}  // namespace

// Crosses (2, 1) but not (2, 0); Bresenham does the opposite.
TEST(RaytraceCells, VisitsCellsBresenhamMisses)
{
  const double x0 = 0.2, y0 = 0.8, x1 = 5.5, y1 = 1.5;
  const auto bres = bresenhamCells(0, 0, 5, 1);
  EXPECT_EQ(bres.count({2, 1}), 0u);
  EXPECT_EQ(bres.count({2, 0}), 1u);

  const std::vector<Cell> expected = {{0, 0}, {1, 0}, {1, 1}, {2, 1}, {3, 1}, {4, 1}, {5, 1}};
  EXPECT_EQ(exactCells(x0, y0, x1, y1), expected);
}

TEST(RaytraceCells, MatchesSegmentGeometry)
{
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> coord(0.0, 19.999);
  for (int i = 0; i < 2000; ++i) {
    const double x0 = coord(rng), y0 = coord(rng), x1 = coord(rng), y1 = coord(rng);
    const auto cells = exactCells(x0, y0, x1, y1);
    const std::set<Cell> visited(cells.begin(), cells.end());
    ASSERT_EQ(visited.size(), cells.size()) << "a cell was visited twice";
    ASSERT_EQ(cells.front(), Cell(std::floor(x0), std::floor(y0)));
    ASSERT_EQ(cells.back(), Cell(std::floor(x1), std::floor(y1)));
    for (const auto & c : cells) {
      ASSERT_TRUE(segmentCrossesCell(x0, y0, x1, y1, c.first, c.second));
    }
    // Every cell that a dense sample of the segment falls in is visited
    for (int k = 0; k <= 4000; ++k) {
      const double t = k / 4000.0;
      const Cell c(std::floor(x0 + (x1 - x0) * t), std::floor(y0 + (y1 - y0) * t));
      ASSERT_EQ(visited.count(c), 1u);
    }
  }
}

TEST(RaytraceCells, EndPointOnBorderDoesNotEnterNextCell)
{
  const std::vector<Cell> expected = {{0, 0}, {1, 0}, {2, 0}};
  EXPECT_EQ(exactCells(0.5, 0.5, 3.0, 0.5), expected);
}

TEST(RaytraceCells, MaxAndMinLength)
{
  const std::vector<Cell> max_cut = {{0, 0}, {1, 0}, {2, 0}, {3, 0}};
  EXPECT_EQ(exactCells(0.5, 0.5, 9.5, 0.5, 3.2), max_cut);

  const std::vector<Cell> min_cut = {{2, 0}, {3, 0}, {4, 0}};
  EXPECT_EQ(exactCells(0.5, 0.5, 4.5, 0.5, 100.0, 2.0), min_cut);

  EXPECT_TRUE(exactCells(0.5, 0.5, 1.5, 0.5, 100.0, 2.0).empty());
}

TEST(RaytraceCells, ZeroLengthVisitsStartCell)
{
  const std::vector<Cell> expected = {{3, 4}};
  EXPECT_EQ(exactCells(3.3, 4.6, 3.3, 4.6), expected);
}

TEST(RaytraceCells, StopsAtMapBorder)
{
  const auto cells = exactCells(18.5, 0.5, 25.0, 0.5);
  const std::vector<Cell> expected = {{18, 0}, {19, 0}};
  EXPECT_EQ(cells, expected);
}

TEST(RaytraceCells, NegativeDirections)
{
  const std::vector<Cell> expected = {{5, 1}, {4, 1}, {3, 1}, {2, 1}, {1, 1}, {1, 0}, {0, 0}};
  EXPECT_EQ(exactCells(5.5, 1.5, 0.2, 0.8), expected);
}

TEST(RaytraceCells, ExactCornerStepsDiagonally)
{
  const std::vector<Cell> up = {{0, 0}, {1, 1}, {2, 2}};
  EXPECT_EQ(exactCells(0.5, 0.5, 2.5, 2.5), up);
  const std::vector<Cell> down = {{2, 2}, {1, 1}, {0, 0}};
  EXPECT_EQ(exactCells(2.5, 2.5, 0.5, 0.5), down);
  const std::vector<Cell> mixed = {{3, 0}, {2, 1}, {1, 2}};
  EXPECT_EQ(exactCells(3.5, 0.5, 1.5, 2.5), mixed);
}
