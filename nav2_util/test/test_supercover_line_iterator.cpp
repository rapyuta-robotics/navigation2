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

#include <algorithm>
#include <set>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_util/line_iterator.hpp"
#include "nav2_util/supercover_line_iterator.hpp"

using Cell = std::pair<int, int>;

static std::vector<Cell> cellsOf(int x0, int y0, int x1, int y1)
{
  std::vector<Cell> cells;
  for (nav2_util::SupercoverLineIterator it(x0, y0, x1, y1); it.isValid(); it.advance()) {
    cells.emplace_back(it.getX(), it.getY());
  }
  return cells;
}

// Fraction of the line inside the cell grown by margin; negative if it misses
static double overlap(int x0, int y0, int x1, int y1, int cx, int cy, double margin)
{
  double t_min = 0.0;
  double t_max = 1.0;
  const double p[2] = {x0 + 0.5, y0 + 0.5};
  const double d[2] = {static_cast<double>(x1 - x0), static_cast<double>(y1 - y0)};
  const double lo[2] = {cx - margin, cy - margin};
  const double hi[2] = {cx + 1.0 + margin, cy + 1.0 + margin};
  for (int i = 0; i < 2; ++i) {
    if (d[i] == 0.0) {
      if (p[i] <= lo[i] || p[i] >= hi[i]) {
        return -1.0;
      }
      continue;
    }
    double t0 = (lo[i] - p[i]) / d[i];
    double t1 = (hi[i] - p[i]) / d[i];
    if (t0 > t1) {
      std::swap(t0, t1);
    }
    t_min = std::max(t_min, t0);
    t_max = std::min(t_max, t1);
  }
  return t_max - t_min;
}

TEST(SupercoverLineIterator, SinglePoint)
{
  EXPECT_EQ(cellsOf(3, 4, 3, 4), (std::vector<Cell>{{3, 4}}));
}

TEST(SupercoverLineIterator, DiagonalAddsBothCornerCells)
{
  EXPECT_EQ(
    cellsOf(0, 0, 2, 2),
    (std::vector<Cell>{{0, 0}, {1, 0}, {0, 1}, {1, 1}, {2, 1}, {1, 2}, {2, 2}}));
}

TEST(SupercoverLineIterator, ClippedCellIsGiven)
{
  // Bresenham skips (1,1) and (4,1)
  EXPECT_EQ(
    cellsOf(0, 0, 5, 2),
    (std::vector<Cell>{{0, 0}, {1, 0}, {1, 1}, {2, 1}, {3, 1}, {4, 1}, {4, 2}, {5, 2}}));
}

TEST(SupercoverLineIterator, AccessorsGiveEndpoints)
{
  nav2_util::SupercoverLineIterator it(1, 2, -3, 7);
  EXPECT_EQ(it.getX0(), 1);
  EXPECT_EQ(it.getY0(), 2);
  EXPECT_EQ(it.getX1(), -3);
  EXPECT_EQ(it.getY1(), 7);
}

// Every crossed cell is given, and every given cell touches the line
TEST(SupercoverLineIterator, MatchesGeometryInAllOctants)
{
  constexpr int r = 6;
  constexpr double eps = 1e-9;
  for (int x1 = -r; x1 <= r; ++x1) {
    for (int y1 = -r; y1 <= r; ++y1) {
      const auto cells = cellsOf(0, 0, x1, y1);
      const std::set<Cell> given(cells.begin(), cells.end());
      EXPECT_EQ(given.size(), cells.size()) << "duplicate cell to " << x1 << "," << y1;
      EXPECT_EQ(cells.front(), Cell(0, 0));
      EXPECT_EQ(cells.back(), Cell(x1, y1));
      for (int cx = -r - 1; cx <= r + 1; ++cx) {
        for (int cy = -r - 1; cy <= r + 1; ++cy) {
          const bool is_given = given.count({cx, cy}) > 0;
          if (overlap(0, 0, x1, y1, cx, cy, -eps) > eps) {
            EXPECT_TRUE(is_given) << "missed " << cx << "," << cy << " to " << x1 << "," << y1;
          }
          if (is_given) {
            EXPECT_GE(overlap(0, 0, x1, y1, cx, cy, eps), 0.0)
              << "extra " << cx << "," << cy << " to " << x1 << "," << y1;
          }
        }
      }
    }
  }
}

TEST(SupercoverLineIterator, ReversedLineGivesSameCells)
{
  for (int x1 = -5; x1 <= 5; ++x1) {
    for (int y1 = -5; y1 <= 5; ++y1) {
      auto forward = cellsOf(2, -1, x1, y1);
      auto backward = cellsOf(x1, y1, 2, -1);
      std::sort(forward.begin(), forward.end());
      std::sort(backward.begin(), backward.end());
      EXPECT_EQ(forward, backward) << "to " << x1 << "," << y1;
    }
  }
}

TEST(SupercoverLineIterator, GivesEveryBresenhamCell)
{
  for (int x1 = -8; x1 <= 8; ++x1) {
    for (int y1 = -8; y1 <= 8; ++y1) {
      const auto cells = cellsOf(0, 0, x1, y1);
      const std::set<Cell> given(cells.begin(), cells.end());
      for (nav2_util::LineIterator it(0, 0, x1, y1); it.isValid(); it.advance()) {
        EXPECT_TRUE(given.count({it.getX(), it.getY()}))
          << it.getX() << "," << it.getY() << " to " << x1 << "," << y1;
      }
    }
  }
}

TEST(SupercoverLineIterator, StaysOnLastCellWhenDone)
{
  nav2_util::SupercoverLineIterator it(0, 0, 2, 2);
  while (it.isValid()) {
    it.advance();
  }
  it.advance();
  EXPECT_FALSE(it.isValid());
  EXPECT_EQ(it.getX(), 2);
  EXPECT_EQ(it.getY(), 2);
}
