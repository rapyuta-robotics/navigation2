# Supercover footprint tests

Unit tests in `test/unit/footprint_collision_checker_test.cpp` for opt-in supercover tracing
(`FootprintCollisionChecker::setUseSupercover`, `Costmap2D::convexFillCells(..., true)`).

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
