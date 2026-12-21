# Supercover footprint tracing

Opt-in supercover tracing of footprint edges: how to enable it, and the unit tests in
`test/unit/footprint_collision_checker_test.cpp` that show where it differs from Bresenham.

## How to enable

Set `use_supercover` on a costmap (default `false`). It can also be changed at runtime.

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      use_supercover: true
```

Every `FootprintCollisionChecker` that reads this costmap then traces each footprint edge with
supercover. No plugin change is needed. The scope is the whole costmap:

- `global_costmap`: the planners (for example Smac Hybrid-A* and Lattice) and `IsPathValid`.
- `local_costmap`: the controllers and their critics (for example RPP, MPPI and Graceful).
  This changes controller behavior: more poses near obstacles are rejected. Test it in simulation first.

Code that owns a `Costmap2D` (for example in a unit test) sets it directly:

```cpp
costmap->setUseSupercover(true);
```

Not covered: `CostmapTopicCollisionChecker` (used by behaviors) rebuilds its costmap from the
costmap topic, which does not carry this setting.

To rasterize a polygon with a supercover outline, pass `true` as the last argument:

```cpp
std::vector<nav2_costmap_2d::MapLocation> filled, outline;
costmap->convexFillCells(polygon, filled, true);       // outline + interior
costmap->polygonOutlineCells(polygon, outline, true);  // outline only
```

## Tests

In each picture the yellow line is the footprint, brown cells are the cells Bresenham checks along the outline,
green cells are the extra cells supercover checks, and the hatched cell is lethal.
In these tests the footprint is inside the map, so a check reports `LETHAL_OBSTACLE` (254) only if one of the cells it checks is lethal.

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
Supercover finds it on the edge between the cell-snapped vertices.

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
