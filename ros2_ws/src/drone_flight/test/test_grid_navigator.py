"""Grid planning: walls block, routes go through doors, unreachable cells are refused."""

from drone_flight.grid_navigator import (build_grid, cell_keys, corners, Grid, inflate, line_free,
                                         plan, ray_keys)
import numpy as np


def room_with_wall(door=True):
    """Two 6 x 4 m rooms side by side, split by a wall at x = 3 with a 1.6 m door at y = 2."""
    cells = []
    for z in (0.0, 1.0, 1.4, 2.0, 3.0):          # floor (z 0) and ceiling (z 3) must not block
        for x in np.arange(0.0, 6.01, 0.2):
            cells += [(x, 0.0, z), (x, 4.0, z)]
        for y in np.arange(0.0, 4.01, 0.2):
            cells += [(0.0, y, z), (6.0, y, z)]
            if not door or abs(y - 2.0) > 0.8:
                cells += [(3.0, y, z)]
    for x in np.arange(0.0, 6.01, 0.2):            # floor and ceiling everywhere
        for y in np.arange(0.0, 4.01, 0.2):
            cells += [(x, y, 0.0), (x, y, 3.0)]
    return build_grid(cells, cruise_z=1.5, band=0.6, resolution=0.2, inflation=0.45)


def test_floor_and_ceiling_do_not_block_but_walls_do():
    grid = room_with_wall()
    assert grid.free(grid.cell(1.5, 2.0))
    assert not grid.free(grid.cell(3.0, 1.0))      # the wall
    assert not grid.free(grid.cell(3.3, 1.0))      # within the drone's radius of it
    assert grid.free(grid.cell(3.0, 2.0))          # the door


def test_route_goes_through_the_door():
    grid = room_with_wall()
    waypoints, reason = plan(grid, (1.0, 0.8), (5.0, 0.8))
    assert reason is None
    assert waypoints[-1] == (5.0, 0.8)
    through_door = [w for w in waypoints if abs(w[0] - 3.0) < 0.6]
    assert through_door and all(1.2 < y < 2.8 for _, y in through_door)
    assert len(waypoints) <= 4                     # corners only, not every cell


def test_unreachable_and_outside_goals_are_refused():
    grid = room_with_wall(door=False)
    no_route = (None, 'no route: that cell cannot be reached from the drone')
    assert plan(grid, (1.0, 2.0), (5.0, 2.0)) == no_route
    assert plan(grid, (1.0, 2.0), (3.0, 2.0))[1].startswith('that cell is a wall')
    assert plan(grid, (1.0, 2.0), (-5.0, 2.0))[1] == 'that cell is outside the mapped area'


def test_a_drone_hugging_a_wall_still_gets_a_route():
    grid = room_with_wall()
    waypoints, reason = plan(grid, (0.3, 2.0), (2.0, 2.0))   # 0.3 m from the wall
    assert reason is None and waypoints[-1] == (2.0, 2.0)


def test_inflation_and_line_of_sight():
    occupied = np.zeros((9, 9), dtype=bool)
    occupied[4, 4] = True
    blocked = inflate(occupied, 2.0)
    assert blocked[4, 6] and blocked[6, 4] and not blocked[6, 6]
    grid = Grid((0.0, 0.0), 1.0, occupied, blocked)
    assert not line_free(grid, (4, 0), (4, 8))
    assert line_free(grid, (0, 0), (0, 8))
    assert corners(grid, [(0, 0), (0, 1), (0, 2)]) == [(0, 2)]


def test_rays_mark_the_cells_between_the_drone_and_what_they_hit():
    keys = {tuple(k) for k in ray_keys((0.1, 0.1), [(2.1, 0.1)], 0.2)}
    assert (0, 0) in keys and (8, 0) in keys
    assert (10, 0) not in keys                     # the wall that was hit stays unseen-free
    assert tuple(cell_keys([(-0.1, 0.3)], 0.2)[0]) == (-1, 1)


def test_unseen_space_behind_a_gap_in_a_wall_is_not_used():
    # The outer wall at x = 0 was only half seen (a gap at y 1-3), and nothing beyond it was seen:
    # treating unseen as free planned a route out through the gap (ThinkBook, 2026-11-23).
    cells = [(0.0, y, 1.5) for y in np.arange(-2.0, 1.0, 0.2)]
    cells += [(0.0, y, 1.5) for y in np.arange(3.0, 6.0, 0.2)]
    cells += [(6.0, y, 1.5) for y in np.arange(-2.0, 6.0, 0.2)] + [(-4.0, 0.0, 1.5)]
    inside = [(x, y) for x in np.arange(0.3, 5.8, 0.1) for y in np.arange(-1.8, 5.8, 0.1)]
    grid = build_grid(cells, cruise_z=1.5, band=0.6, resolution=0.2, inflation=0.45,
                      seen_keys=cell_keys(inside, 0.2))
    assert plan(grid, (3.0, 2.0), (-2.0, 2.0))[1] == 'the lidar has not seen that cell yet'
    waypoints, reason = plan(grid, (3.0, 2.0), (1.0, 4.5))
    assert reason is None and all(x > 0.2 for x, _ in waypoints)


def test_the_node_starts_and_writes_a_snapshot(tmp_path):
    # handle is reserved on rclpy nodes: naming the goal handle self.handle crashed the node at
    # start, and Mission Control then stopped the whole PX4 card (ThinkBook, 2026-11-23).
    import json

    from drone_flight.grid_navigator import GridNavigator
    import rclpy
    from rclpy.parameter import Parameter
    rclpy.init()
    try:
        node = GridNavigator()
        node.set_parameters([Parameter('snapshot_path', value=str(tmp_path / 'grid.json'))])
        node.snapshot_path = str(tmp_path / 'grid.json')
        node.write_snapshot()
        data = json.loads((tmp_path / 'grid.json').read_text())
        assert data['status'] == 'waiting for the SLAM map' and data['waypoint'] == -1
        assert 'rows' not in data                  # no map yet
        node.destroy_node()
    finally:
        rclpy.try_shutdown()
