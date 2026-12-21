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

#ifndef NAV2_UTIL__SUPERCOVER_LINE_ITERATOR_HPP_
#define NAV2_UTIL__SUPERCOVER_LINE_ITERATOR_HPP_

#include <cstdlib>

namespace nav2_util
{

/**
 * @class nav2_util::SupercoverLineIterator
 * @brief Iterates every cell the line between two cell centers touches, including cells
 * Bresenham (LineIterator) skips. At an exact cell corner it gives both neighboring cells.
 * Footprint vertices are snapped to cells, so cells crossed by the unsnapped edge are not given.
 * Based on Eugen Dedu's supercover algorithm: https://dedu.fr/projects/bresenham/
 */
class SupercoverLineIterator
{
public:
  /**
   * @brief A constructor for SupercoverLineIterator
   * @param x0 Starting x
   * @param y0 Starting y
   * @param x1 Ending x
   * @param y1 Ending y
   */
  SupercoverLineIterator(int x0, int y0, int x1, int y1)
  : x0_(x0), y0_(y0), x1_(x1), y1_(y1), x_(x0), y_(y0),
    xstep_(x1 >= x0 ? 1 : -1), ystep_(y1 >= y0 ? 1 : -1),
    dx_(std::abs(x1 - x0)), dy_(std::abs(y1 - y0)),
    x_major_(dx_ >= dy_),
    steps_left_(x_major_ ? dx_ : dy_),
    error_(x_major_ ? dx_ : dy_),
    error_prev_(error_)
  {
    push(x_, y_);
  }

  /**
   * @brief If the iterator is valid
   * @return bool If valid
   */
  bool isValid() const
  {
    return !done_;
  }

  /**
   * @brief Advance iteration along the line
   */
  void advance()
  {
    if (index_ + 1 < count_) {
      ++index_;
      return;
    }
    if (steps_left_ == 0) {
      done_ = true;
      return;
    }
    index_ = 0;
    count_ = 0;
    --steps_left_;

    const int dd_major = 2 * (x_major_ ? dx_ : dy_);
    const int dd_minor = 2 * (x_major_ ? dy_ : dx_);
    int & major = x_major_ ? x_ : y_;
    int & minor = x_major_ ? y_ : x_;
    const int major_step = x_major_ ? xstep_ : ystep_;
    const int minor_step = x_major_ ? ystep_ : xstep_;

    major += major_step;
    error_ += dd_minor;
    if (error_ > dd_major) {
      minor += minor_step;
      error_ -= dd_major;
      // The cell before the minor step, the cell before the major step, or both at a corner
      if (error_ + error_prev_ <= dd_major) {
        pushMajorMinor(major, minor - minor_step);
      }
      if (error_ + error_prev_ >= dd_major) {
        pushMajorMinor(major - major_step, minor);
      }
    }
    push(x_, y_);
    error_prev_ = error_;
  }

  /**
   * @brief Get current X value
   * @return X
   */
  int getX() const
  {
    return cells_x_[index_];
  }

  /**
   * @brief Get current Y value
   * @return Y
   */
  int getY() const
  {
    return cells_y_[index_];
  }

  /**
   * @brief Get initial X value
   * @return X
   */
  int getX0() const
  {
    return x0_;
  }

  /**
   * @brief Get initial Y value
   * @return Y
   */
  int getY0() const
  {
    return y0_;
  }

  /**
   * @brief Get terminal X value
   * @return X
   */
  int getX1() const
  {
    return x1_;
  }

  /**
   * @brief Get terminal Y value
   * @return Y
   */
  int getY1() const
  {
    return y1_;
  }

private:
  void push(int x, int y)
  {
    cells_x_[count_] = x;
    cells_y_[count_] = y;
    ++count_;
  }

  void pushMajorMinor(int major, int minor)
  {
    if (x_major_) {
      push(major, minor);
    } else {
      push(minor, major);
    }
  }

  int x0_, y0_, x1_, y1_;
  int x_, y_;
  int xstep_, ystep_;
  int dx_, dy_;
  bool x_major_;
  int steps_left_;
  int error_, error_prev_;

  // Pending cells for this step: up to two clipped cells, then the line cell
  int cells_x_[3];
  int cells_y_[3];
  int count_{0};
  int index_{0};
  bool done_{false};
};

}  // namespace nav2_util

#endif  // NAV2_UTIL__SUPERCOVER_LINE_ITERATOR_HPP_
