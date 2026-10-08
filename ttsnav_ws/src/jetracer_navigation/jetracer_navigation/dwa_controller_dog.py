"""dwa_controller for the Spot dog experiment (factory_dog.usda) -- the unchanged
DWAController, plus one fix applied from the outside so dwa_controller.py stays
untouched:

utils.bresenham() returns a ray's cells WITHOUT its start cell, so in
DWAController.scan_callback the robot's own cell (where every ray starts) is
never cleared from the all-occupied starting grid. inflated_obstacles() then
grows that one cell into a 9x9 block (local_inflation_radius 5) around the
robot, minus only the centre cell -- every candidate trajectory starts inside
an "obstacle", DWA reports "[STUCK] every v>0 candidate collided" and creeps
at v=0.05. Here the robot's cell is cleared right before inflation.

(The same bug is in the car's dwa_controller.py; fix it there too once the
dog experiment is accepted.)

Run with:  python3 -m jetracer_navigation.dwa_controller_dog   (control_dog_launch.py)
"""

from jetracer_navigation import dwa_controller as _dwa

_inflated_obstacles = _dwa.inflated_obstacles


def _inflated_obstacles_robot_cell_clear(grid, inflation_radius, start=None, goal=None):
    if start is not None and 0 <= start.y_ < grid.shape[0] and 0 <= start.x_ < grid.shape[1]:
        grid[start.y_][start.x_] = 0     # the robot's own cell: never cleared by the ray loop
    return _inflated_obstacles(grid, inflation_radius, start, goal)


_dwa.inflated_obstacles = _inflated_obstacles_robot_cell_clear
main = _dwa.main

if __name__ == "__main__":
    main()
