LIMO alignment patch (Manager only)

Problem: Bridge excludes LiDAR endpoints near occupied static wall cells
using circular radius ceil(0.075/res) cells, while Manager uses only
four-neighbors. This can cause DYNAMIC_CLOSE for wall-return points not
overlaid in Nature's occupancy grid.

Changes: match the Bridge ROS row-major static-wall mask exactly,
including rotated map origins. Keep 0.12m robot radius, dynamic collision
check, front emergency and latch unchanged. No speed increase.

Does NOT guarantee third obstacle clearance. The wall mask can exclude
real objects that physically touch static walls. Use stationary simulation
verification before motion. Validate expected single /cmd_vel publisher.
