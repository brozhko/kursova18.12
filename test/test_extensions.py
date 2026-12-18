import math
from pathlib import Path

import pytest

from uav_obstacle_avoidance.obstacle_response import (
    create_obstacle_response,
    MapOnlyResponse,
    StopAndReplanResponse,
)
from uav_obstacle_avoidance.occupancy_map import OccupancyMapProcessor
from uav_obstacle_avoidance.path_follower import VelocityPathFollower
from uav_obstacle_avoidance.planners import create_planner, WeightedAStarPlanner
from uav_obstacle_avoidance.visualization import build_path_msg, build_waypoint_markers

PKG_DIR = Path(__file__).resolve().parent.parent


# Планування через невідомі клітини з додатковою вартістю

def _map_with_known_corridor():
    m = OccupancyMapProcessor(resolution=0.2, width_m=10.0, height_m=10.0, safety_margin=0.0)
    # Відомий (вільний) коридор уздовж y = 1.0, решта карти невідома.
    for i in range(-20, 21):
        m.known_cells.add(m.world_to_grid(i * 0.2, 1.0))
        m.known_cells.add(m.world_to_grid(i * 0.2, 0.0))
    return m


def test_is_known_reflects_known_cells():
    m = OccupancyMapProcessor(resolution=0.2, width_m=10.0, height_m=10.0, safety_margin=0.0)
    cell = m.world_to_grid(1.0, 1.0)
    assert not m.is_known(cell)
    m.mark_free_ray(0.0, 0.0, 2.0, 2.0)
    assert m.is_known(cell)


def test_unknown_penalty_increases_cost_but_still_finds_path():
    m = _map_with_known_corridor()
    plain = create_planner('weighted_a_star', 1.5, 8, 'diagonal')
    penal = create_planner('weighted_a_star', 1.5, 8, 'diagonal', unknown_cell_penalty=2.0)
    res_plain = plain.plan(m, (-3.0, 0.0), (3.0, 0.0))
    res_pen = penal.plan(m, (-3.0, 0.0), (3.0, 0.0))
    assert res_plain.success and res_pen.success
    # Штраф змушує утримуватися на відомих клітинах (y = 0), шлях не довший за прямий.
    assert all(abs(y) < 0.45 for _, y in res_pen.waypoints)


def test_unknown_penalty_prefers_known_detour():
    m = OccupancyMapProcessor(resolution=0.2, width_m=10.0, height_m=10.0, safety_margin=0.0)
    for i in range(-20, 21):
        m.known_cells.add(m.world_to_grid(i * 0.2, 0.0))
        m.known_cells.add(m.world_to_grid(i * 0.2, 1.0))
    for j in range(0, 6):
        m.known_cells.add(m.world_to_grid(-3.0, j * 0.2))
        m.known_cells.add(m.world_to_grid(3.0, j * 0.2))
    penal = create_planner('weighted_a_star', 1.0, 8, 'diagonal', unknown_cell_penalty=5.0)
    res = penal.plan(m, (-3.0, 0.0), (3.0, 1.0))
    assert res.success
    ys = [y for _, y in res.waypoints]
    assert max(ys) <= 1.25 and min(ys) >= -0.25


def test_negative_unknown_penalty_rejected():
    with pytest.raises(ValueError):
        WeightedAStarPlanner(unknown_cell_penalty=-0.1)


# Обробка скану LiDAR винесена з ROS-вузла

def test_integrate_scan_marks_obstacles_and_returns_min_range():
    m = OccupancyMapProcessor(resolution=0.2, width_m=20.0, height_m=20.0, safety_margin=0.4)
    ranges = [2.0, 3.0, float('inf'), 0.01, 99.0]
    local_min = m.integrate_scan(
        0.0, 0.0, 0.0, ranges, angle_min=0.0, angle_increment=math.pi / 8,
        range_min=0.1, range_max=30.0, mark_free=True,
    )
    assert math.isclose(local_min, 2.0)
    assert m.is_raw_occupied(m.world_to_grid(2.0, 0.0))
    assert m.is_known(m.world_to_grid(1.0, 0.0))  # промінь позначив вільні клітини


def test_integrate_scan_without_valid_returns_inf():
    m = OccupancyMapProcessor(resolution=0.2, width_m=10.0, height_m=10.0, safety_margin=0.4)
    res = m.integrate_scan(
        0.0, 0.0, 0.0, [float('inf'), 50.0], 0.0, 0.1, range_min=0.1, range_max=30.0
    )
    assert math.isinf(res)
    assert not m.raw_occupied


# Стратегії реагування на перешкоду

def test_obstacle_response_factory_and_validation():
    assert isinstance(create_obstacle_response('stop_and_replan'), StopAndReplanResponse)
    assert isinstance(create_obstacle_response(' MAP_ONLY '), MapOnlyResponse)
    with pytest.raises(ValueError):
        create_obstacle_response('unknown')
    with pytest.raises(ValueError):
        create_obstacle_response('stop_and_replan', hover_s=-1.0)


def test_obstacle_response_detection_modes():
    m = OccupancyMapProcessor(resolution=0.2, width_m=10.0, height_m=10.0, safety_margin=0.3)
    follower = VelocityPathFollower()
    follower.set_path([(0.0, 0.0), (4.0, 0.0)])
    full = create_obstacle_response('stop_and_replan', hover_s=0.5, lidar_stop_distance_m=1.0)
    map_only = create_obstacle_response('map_only')

    assert not full.map_blocked(follower, m, (0.0, 0.0))
    m.add_obstacle_point(2.0, 0.0)
    assert full.map_blocked(follower, m, (0.0, 0.0))
    assert map_only.map_blocked(follower, m, (0.0, 0.0))

    ranges = [0.6]  # перешкода прямо попереду
    args = (ranges, 0.0, 0.1, 0.05, 10.0, 0.0, 0.5, 0.0)
    assert full.lidar_blocked(follower, *args)
    assert not map_only.lidar_blocked(follower, *args)
    assert full.hover_s == 0.5


# Візуалізація

def test_visualization_builders():
    path = build_path_msg([(0.0, 0.0), (1.0, 2.0)], 1.5, _stamp())
    assert len(path.poses) == 2
    assert path.poses[1].pose.position.z == 1.5
    markers = build_waypoint_markers([(1.0, 1.0), (2.0, 2.0), (3.0, 3.0)], 1, 1.5, _stamp())
    assert len(markers.markers) == 6
    colors = [(mk.color.r, mk.color.g, mk.color.b) for mk in markers.markers[::2]]
    assert colors[0] == (0.1, 0.9, 0.2)   # пройдена
    assert colors[1] == (1.0, 0.85, 0.0)  # поточна
    assert colors[2] == (0.2, 0.6, 1.0)   # наступна


def _stamp():
    from builtin_interfaces.msg import Time
    return Time(sec=1, nanosec=2)


# Перевірка конфігурації сценаріїв

def test_scenarios_conf_is_complete_and_consistent():
    lines = [
        ln for ln in (PKG_DIR / 'config' / 'scenarios.conf').read_text(encoding='utf-8')
        .splitlines() if ln.strip() and not ln.lstrip().startswith('#')
    ]
    keys = []
    for ln in lines:
        fields = ln.split('|')
        assert len(fields) == 8, ln
        key, world_file, world_name, _, smoothing, preflight, dynamic, _ = fields
        keys.append(key)
        assert (PKG_DIR / 'worlds' / world_file).is_file()
        assert world_file == f'{world_name}.sdf'
        assert smoothing in ('none', 'one_iter', 'until_converged')
        assert preflight in ('true', 'false')
        assert dynamic in ('yes', 'no')
    assert len(keys) == len(set(keys))
    assert {'T1', 'T2', 'T3', 'T4', 'T5_none', 'T5_one_iter', 'T5_converged'} <= set(keys)
