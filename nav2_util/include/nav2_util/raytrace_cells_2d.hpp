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

#ifndef NAV2_UTIL__RAYTRACE_CELLS_2D_HPP_
#define NAV2_UTIL__RAYTRACE_CELLS_2D_HPP_

#include <cmath>
#include <limits>

namespace nav2_util
{

/**
 * @brief Apply an action to every cell that a segment crosses (Amanatides-Woo traversal)
 *
 * Unlike raytraceLine, the end points are not snapped to cell centers. The cell that holds the end
 * point is included. A segment through an exact cell corner steps diagonally, skipping the two
 * cells it only touches. Coordinates are in cells relative to the map origin.
 * @param at The action to take, called with the cell offset (y * size_x + x)
 * @param x0 Start x, in cells
 * @param y0 Start y, in cells
 * @param x1 End x, in cells
 * @param y1 End y, in cells
 * @param size_x Map width in cells
 * @param size_y Map height in cells
 * @param max_length Cut the segment at this length, in cells (applied exactly, unlike raytraceLine)
 * @param min_length Start the segment at this length, in cells
 */
template<class ActionType>
inline void raytraceCells(
  ActionType at, double x0, double y0, double x1, double y1,
  unsigned int size_x, unsigned int size_y,
  double max_length = std::numeric_limits<double>::max(), double min_length = 0.0)
{
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const double dist = std::hypot(dx, dy);
  if (dist < min_length) {
    return;
  }
  const double ux = dist > 0.0 ? dx / dist : 0.0;
  const double uy = dist > 0.0 ? dy / dist : 0.0;
  const double t_end = std::fmin(dist, max_length);

  double t = std::fmin(min_length, t_end);
  int ix = static_cast<int>(std::floor(x0 + ux * t));
  int iy = static_cast<int>(std::floor(y0 + uy * t));
  const int step_x = ux > 0.0 ? 1 : -1;
  const int step_y = uy > 0.0 ? 1 : -1;
  const double inf = std::numeric_limits<double>::infinity();
  // Distance along the segment to the next vertical / horizontal cell border
  double t_next_x = ux == 0.0 ? inf : ((ix + (step_x > 0)) - x0) / ux;
  double t_next_y = uy == 0.0 ? inf : ((iy + (step_y > 0)) - y0) / uy;
  const double t_step_x = ux == 0.0 ? inf : 1.0 / std::fabs(ux);
  const double t_step_y = uy == 0.0 ? inf : 1.0 / std::fabs(uy);

  const int sx = static_cast<int>(size_x);
  const int sy = static_cast<int>(size_y);
  while (ix >= 0 && iy >= 0 && ix < sx && iy < sy) {
    at(static_cast<unsigned int>(iy) * size_x + static_cast<unsigned int>(ix));
    if (std::fabs(t_next_x - t_next_y) < 1e-9) {
      t = t_next_x;
      t_next_x += t_step_x;
      t_next_y += t_step_y;
      ix += step_x;
      iy += step_y;
    } else if (t_next_x < t_next_y) {
      t = t_next_x;
      t_next_x += t_step_x;
      ix += step_x;
    } else {
      t = t_next_y;
      t_next_y += t_step_y;
      iy += step_y;
    }
    // A cell that the segment only touches at its end point is not visited
    if (t >= t_end) {
      break;
    }
  }
}

}  // namespace nav2_util

#endif  // NAV2_UTIL__RAYTRACE_CELLS_2D_HPP_
