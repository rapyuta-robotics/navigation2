# Exact raytrace for obstacle clearing

Opt-in exact clearing in `ObstacleLayer`, and the unit tests that show where it differs from
Bresenham.

## How to enable

Set `exact_raytrace` on an `ObstacleLayer` (default `false`). It can also be changed while the
costmap is active.

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        exact_raytrace: true
```

By default, clearing snaps the sensor origin and each point to cell centers and clears the
Bresenham line between them. That line can miss cells the real ray crosses, so an obstacle that
has left can stay in the costmap while the robot stands still. With `exact_raytrace`, clearing
visits every cell the real ray crosses (`nav2_util::raytraceCells`, an Amanatides-Woo traversal).

Notes:

- `VoxelLayer` does not support it: it logs a warning and keeps its own raytrace.
- `raytrace_max_range` is applied exactly. The Bresenham path rounds the range up to whole cells.
  With a `raytrace_min_range` above zero it also clears past the max range, to about
  min + max * (D - min) / D for a point D away (min 10, max 60 cells, point at 200: cell 67).
- A ray through an exact cell corner steps diagonally, without the two cells it only touches.

## Test cases

The cells in each picture come from the `nav2_util` raytrace functions.

### 1. A crossed cell that Bresenham misses

`testBresenhamRaytraceMissesCrossedCell`, `testExactRaytraceClearsCrossedCells`,
`testExactRaytraceDynamicParameter` (the same case, with the parameter set while active).

![Crossed cell](exact_raytrace_case1_crossed_cell.png)

### 2. Max range and marking

`testExactRaytraceRangesAndMarking`

![Max range and marking](exact_raytrace_case2_max_range_and_marking.png)

### 3. Min range

`testExactRaytraceMinRange`

![Min range](exact_raytrace_case3_min_range.png)

### 4. Point outside the map

`testExactRaytracePointOutsideMap`

![Point outside the map](exact_raytrace_case4_point_outside_map.png)

### 5. Exact cell corner

`RaytraceCells.ExactCornerStepsDiagonally` in `nav2_util`

![Exact corner](exact_raytrace_case5_exact_corner.png)

### 6. An object that left

`testBresenhamLeavesObjectCells`, `testExactRaytraceClearsObjectCells`: a still sensor, 2.5 cm
cells, an object 4.5 m away that leaves, cleared by 49 rays 0.25 degrees apart.

![Object that left](exact_raytrace_case6_object_left.png)
