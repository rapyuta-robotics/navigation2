# Supercover footprint tracing

Opt-in supercover tracing of footprint edges (`FootprintCollisionChecker::setUseSupercover`,
`Costmap2D::convexFillCells(..., true)`): how to enable it, and the unit tests in
`test/unit/footprint_collision_checker_test.cpp` that show where it differs from Bresenham.

## How to enable

Supercover is off by default and has no ROS parameter of its own: the code that owns a
`FootprintCollisionChecker` turns it on, before the first check (for example in `configure()`).
The setting is not synchronized with checks running on another thread.

```cpp
#include "nav2_costmap_2d/footprint_collision_checker.hpp"

// configure(): create the checker and opt in
collision_checker_ = std::make_unique<
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(
  costmap_ros_->getCostmap());
collision_checker_->setUseSupercover(true);

// Each check now traces every footprint edge with supercover
const double cost = collision_checker_->footprintCostAtPose(
  x, y, yaw, costmap_ros_->getRobotFootprint());
const bool in_collision = cost >= nav2_costmap_2d::LETHAL_OBSTACLE;
```

A plugin can expose it as a parameter, with Bresenham as the default. No Nav2 plugin reads
`use_supercover` yet: the YAML below applies only to a plugin that declares it like this.

```cpp
const bool use_supercover =
  node->declare_or_get_parameter(plugin_name_ + ".use_supercover", false);
collision_checker_->setUseSupercover(use_supercover);
```

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      use_supercover: true
```

To rasterize a polygon with a supercover outline, pass `true` as the last argument:

```cpp
std::vector<nav2_costmap_2d::MapLocation> filled, outline;
costmap->convexFillCells(polygon, filled, true);       // outline + interior
costmap->polygonOutlineCells(polygon, outline, true);  // outline only
```

## Tests

In each picture the yellow line is the footprint, brown cells are the cells Bresenham checks along the outline,
green cells are the extra cells supercover checks, and the hatched cell is lethal.
A check reports `LETHAL_OBSTACLE` (254) only if one of the cells it checks is lethal.

| Test | Bresenham | Supercover |
|---|---|---|
| `test_supercover_closing_edge` | free | 254 |
| `test_supercover_rotated_robot` | below 254 | 254 |
| `test_supercover_untouched_cell_stays_free` | free | free |
| `test_supercover_clipped_cell_in_every_direction` | free (8 directions) | 254 (8 directions) |
| `test_supercover_exact_corner` | free | 254 |

## Closing edge

![Closing edge](supercover_case1_closing_edge.png)

The clipping edge runs from the last vertex back to the first. `footprintCost` traces that edge after its loop,
so this test fails if supercover is applied in the loop only.

## Rotated robot

![Rotated robot](supercover_case2_rotated_robot.png)

A 0.6 m x 0.4 m robot at (0.80, 1.16), yaw 15 degrees, on a 5 cm costmap, checked with `footprintCostAtPose`.
The robot covers 74% of lethal cell (20, 20), but Bresenham does not check that cell.

## Untouched cell

![Untouched cell](supercover_case3_untouched_cell.png)

Control: lethal cell (4, 2) is beside the edge but not crossed by it. Supercover adds no extra hit.

## Every direction

![Every direction](supercover_case4_every_direction.png)

The clipped-cell case mirrored and swapped into all 8 directions an edge can run (shallow or steep, both signs).
Each x-major and y-major branch of `SupercoverLineIterator` is exercised.

## Exact corner

![Exact corner](supercover_case5_exact_corner.png)

A 45 degree edge passes exactly through the corner of lethal cell (3, 2). At an exact corner supercover takes both
neighboring cells; this conservative rule is intended.
