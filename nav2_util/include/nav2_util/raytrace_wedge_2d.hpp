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

#ifndef NAV2_UTIL__RAYTRACE_WEDGE_2D_HPP_
#define NAV2_UTIL__RAYTRACE_WEDGE_2D_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace nav2_util
{

/**
 * @brief Apply an action to every cell whose center lies in the wedge between two rays
 *
 * Meant for the narrow wedge between neighboring lidar beams (well below 90 degrees). Walks the
 * dominant axis of the wedge and visits the cells between the two rays at each step, so wedges
 * that share a ray leave no gap between them. Coordinates are in cells relative to the map origin.
 * @param at The action to take, called with the cell offset (y * size_x + x)
 * @param x0 Apex x, in cells
 * @param y0 Apex y, in cells
 * @param ax Unit direction of the first ray, x
 * @param ay Unit direction of the first ray, y
 * @param bx Unit direction of the second ray, x
 * @param by Unit direction of the second ray, y
 * @param size_x Map width in cells
 * @param size_y Map height in cells
 * @param max_length Length of the wedge, in cells
 * @param min_length Start the wedge at this distance from the apex, in cells
 */
template<class ActionType>
inline void raytraceWedge(
  ActionType at, double x0, double y0, double ax, double ay, double bx, double by,
  unsigned int size_x, unsigned int size_y, double max_length, double min_length = 0.0)
{
  // "major" is the dominant axis of the wedge, "minor" the other one
  const bool x_major = std::fabs(ax + bx) >= std::fabs(ay + by);
  if (!x_major) {
    std::swap(x0, y0);
    std::swap(ax, ay);
    std::swap(bx, by);
  }
  const int64_t size_major = x_major ? size_x : size_y;
  const int64_t size_minor = x_major ? size_y : size_x;
  const int64_t stride_major = x_major ? 1 : size_x;
  const int64_t stride_minor = x_major ? size_x : 1;
  const int step = ax + bx > 0.0 ? 1 : -1;

  // Shift by half a cell, so that cell centers are at integer coordinates
  const double major0 = x0 - 0.5;
  const double minor0 = y0 - 0.5;

  // Range of the wedge along the major axis, as a distance from the apex
  const double reach = std::min(std::fabs(ax), std::fabs(bx)) * max_length;
  const double start = std::max(std::fabs(ax), std::fabs(bx)) * std::max(min_length, 0.0);
  const int64_t first = static_cast<int64_t>(
    step > 0 ? std::ceil(major0 + start) : std::floor(major0 - start));
  const double first_dist = std::fabs(static_cast<double>(first) - major0);
  if (first < 0 || first >= size_major || !(first_dist <= reach)) {
    return;
  }
  const int64_t cells_to_border = step > 0 ? size_major - 1 - first : first;
  const int64_t steps = static_cast<int64_t>(
    std::min(static_cast<double>(cells_to_border), std::floor(reach - first_dist)));

  // Minor coordinates of both rays, in 32.32 fixed point to avoid a floor and a ceil per step
  constexpr double kOne = 4294967296.0;
  constexpr int64_t kRoundUp = 4294967295;
  const double slope_a = ay / std::fabs(ax);
  const double slope_b = by / std::fabs(bx);
  const double slope_lo = std::min(slope_a, slope_b);
  const double slope_hi = std::max(slope_a, slope_b);
  int64_t lo = static_cast<int64_t>((minor0 + slope_lo * first_dist) * kOne) + kRoundUp;
  int64_t hi = static_cast<int64_t>((minor0 + slope_hi * first_dist) * kOne);
  const int64_t lo_step = static_cast<int64_t>(slope_lo * kOne);
  const int64_t hi_step = static_cast<int64_t>(slope_hi * kOne);

  int64_t offset = first * stride_major;
  for (int64_t i = 0; i <= steps; ++i) {
    const int64_t last = std::min(size_minor - 1, hi >> 32);
    for (int64_t minor = std::max<int64_t>(0, lo >> 32); minor <= last; ++minor) {
      at(static_cast<unsigned int>(offset + minor * stride_minor));
    }
    lo += lo_step;
    hi += hi_step;
    offset += step * stride_major;
  }
}

}  // namespace nav2_util

#endif  // NAV2_UTIL__RAYTRACE_WEDGE_2D_HPP_
