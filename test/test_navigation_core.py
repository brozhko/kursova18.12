import csv
import math

from builtin_interfaces.msg import Time
import pytest

from uav_obstacle_avoidance.metrics_logger import MetricsLogger
from uav_obstacle_avoidance.occupancy_map import OccupancyMapProcessor
from uav_obstacle_avoidance.path_follower import VelocityPathFollower
from uav_obstacle_avoidance.path_smoother import PathSmoother
from uav_obstacle_avoidance.planners import (
    AStarPlanner,
    create_planner,
    DijkstraPlanner,
    WeightedAStarPlanner,
)
from uav_obstacle_avoidance.safety_monitor import SafetyMonitor
from uav_obstacle_avoidance.spawn_dynamic_obstacle import build_obstacle_sdf, parse_args


# Карта зайнятості

def test_grid_coordinate_conversions_and_validation():
    m = OccupancyMapProcessor(resolution=0.2, width_m=20.0, height_m=20.0, safety_margin=0.7)
    col, row = m.world_to_grid(-5.2, -0.1)
    wx, wy = m.grid_to_world(col, row)
    assert math.isclose(wx, -5.2, abs_tol=0.2)
    assert math.isclose(wy, -0.1, abs_tol=0.2)

    with pytest.raises(ValueError):
        OccupancyMapProcessor(resolution=0.0)
    with pytest.raises(ValueError):
        OccupancyMapProcessor(safety_margin=-0.1)


def test_occupancy_map_ray_grid_msg_and_escape():
    m = OccupancyMapProcessor(resolution=0.2, width_m=10.0, height_m=10.0, safety_margin=0.6)
    m.add_obstacle_point(100.0, 100.0)  # out of bounds ignored
    assert len(m.raw_occupied) == 0

    m.mark_free_ray(0.0, 0.0, 2.0, 0.0)
    m.add_obstacle_point(2.0, 0.0)
    msg = m.to_occupancy_grid_msg(Time(sec=1, nanosec=0), frame_id='map')
    assert msg.header.frame_id == 'map'
    assert 0 in msg.data and 100 in msg.data and -1 in msg.data

    # Start slightly inside inflated margin -> should find nearest free cell
    inflated_cell = m.world_to_grid(1.6, 0.0)
    assert m.is_occupied(inflated_cell) and not m.is_raw_occupied(inflated_cell)
    escaped = m.find_nearest_free_cell(inflated_cell)
    assert escaped is not None and not m.is_occupied(escaped)

    # Start directly in raw occupied cell -> cannot escape
    raw_cell = m.world_to_grid(2.0, 0.0)
    assert m.find_nearest_free_cell(raw_cell) is None


# Планувальник маршруту

def test_weighted_astar_corner_cutting_forbidden():
    m = OccupancyMapProcessor(resolution=0.2, width_m=10.0, height_m=10.0, safety_margin=0.0)
    m.inflated_occupied.update({m.world_to_grid(0.2, 0.0), m.world_to_grid(0.0, 0.2)})
    res = WeightedAStarPlanner(1.5).plan(m, (0.0, 0.0), (0.2, 0.2))
    assert res.success and len(res.waypoints) > 2


def test_weighted_astar_avoids_wall_and_respects_margin():
    m = OccupancyMapProcessor(resolution=0.2, width_m=20.0, height_m=20.0, safety_margin=0.7)
    for y_i in range(-4, 5):
        m.add_obstacle_point(-2.6, y_i * 0.2)
    res = WeightedAStarPlanner(1.5).plan(m, (0.0, 0.0), (-5.2, 0.1))
    assert res.success and res.expanded_cells > 0
    assert (res.cardinal_steps + res.diagonal_steps) > 0
    for wx, wy in res.waypoints:
        assert math.hypot(wx - (-2.6), wy - 0.0) >= 0.65


def test_planner_edge_and_error_cases():
    m = OccupancyMapProcessor(resolution=0.2, width_m=10.0, height_m=10.0, safety_margin=0.4)
    planner = WeightedAStarPlanner(1.5)

    # Out of bounds
    assert not planner.plan(m, (0.0, 0.0), (50.0, 0.0)).success

    # Same cell start and goal
    same = planner.plan(m, (0.0, 0.0), (0.02, 0.02))
    assert same.success and len(same.waypoints) == 2

    # Raw occupied goal -> fails
    m.add_obstacle_point(2.0, 0.0)
    assert not planner.plan(m, (0.0, 0.0), (2.0, 0.0)).success

    # Start inside safety margin -> escapes and succeeds
    esc = planner.plan(m, (1.7, 0.0), (-2.0, 0.0))
    assert esc.success and len(esc.waypoints) >= 2

    # Completely enclosed goal -> unreachable
    m2 = OccupancyMapProcessor(resolution=0.2, width_m=6.0, height_m=6.0, safety_margin=0.0)
    for gx in range(-2, 3):
        for gy in range(-2, 3):
            if abs(gx) == 2 or abs(gy) == 2:
                m2.add_obstacle_point(gx * 0.2, gy * 0.2)
    assert not planner.plan(m2, (-2.0, -2.0), (0.0, 0.0)).success


def test_planner_factory_and_algorithm_comparison():
    m = OccupancyMapProcessor(resolution=0.2, width_m=20.0, height_m=20.0, safety_margin=0.7)
    for y_i in range(-4, 5):
        m.add_obstacle_point(-2.6, y_i * 0.2)

    w_astar = create_planner(
        'weighted_a_star', heuristic_weight=1.5, connectivity=8, heuristic='diagonal'
    )
    astar_4 = create_planner('a_star', connectivity=4, heuristic='manhattan')
    dijkstra = create_planner('dijkstra', connectivity=8)

    assert isinstance(w_astar, WeightedAStarPlanner)
    assert isinstance(astar_4, AStarPlanner)
    assert isinstance(dijkstra, DijkstraPlanner)

    r_w = w_astar.plan(m, (0.0, 0.0), (-5.2, 0.1))
    r_a4 = astar_4.plan(m, (0.0, 0.0), (-5.2, 0.1))
    r_d = dijkstra.plan(m, (0.0, 0.0), (-5.2, 0.1))

    assert r_w.success and r_a4.success and r_d.success
    assert r_a4.diagonal_steps == 0
    assert r_w.expanded_cells <= r_d.expanded_cells

    with pytest.raises(ValueError):
        create_planner('unknown_algo')
    with pytest.raises(ValueError):
        WeightedAStarPlanner(connectivity=6)
    with pytest.raises(ValueError):
        WeightedAStarPlanner(heuristic='invalid')
    with pytest.raises(ValueError):
        WeightedAStarPlanner(heuristic_weight=-1.0)


# Згладжування маршруту

def test_smoothing_modes_and_validation():
    m = OccupancyMapProcessor(resolution=0.2, width_m=20.0, height_m=20.0, safety_margin=0.7)
    for y_i in range(-3, 4):
        m.add_obstacle_point(-2.6, y_i * 0.2)
    raw = WeightedAStarPlanner(1.5).plan(m, (0.0, 0.0), (-5.2, 0.1)).waypoints

    s_none = PathSmoother('none').smooth(m, raw)
    s_one = PathSmoother('one_iter').smooth(m, raw)
    s_conv = PathSmoother('until_converged').smooth(m, raw)

    assert s_none.iterations == 0 and s_one.iterations == 1 and s_conv.iterations >= 1
    assert s_conv.length_m <= s_none.length_m and len(s_conv.waypoints) <= len(s_none.waypoints)
    assert s_conv.turn_count <= s_none.turn_count

    # Short path & duplicate point handling
    short = PathSmoother('until_converged').smooth(m, [(0.0, 0.0), (1.0, 0.0)])
    assert short.iterations == 0 and short.turn_count == 0
    assert PathSmoother.count_turns([(0.0, 0.0), (0.0, 0.0), (1.0, 0.0)]) == 0

    with pytest.raises(ValueError):
        PathSmoother('bad_mode')


# Контролер руху по шляху та перевірка перешкод

def test_velocity_follower_speed_blocking_and_lidar():
    follower = VelocityPathFollower(max_speed=0.6, waypoint_tolerance=0.20)
    # Empty path -> already arrived
    assert follower.compute_velocity(0.0, 0.0, 1.5, 1.5)[3] is True
    assert not follower.is_path_blocked(OccupancyMapProcessor(), (0.0, 0.0))

    follower.set_path([(0.0, 0.0), (-2.0, 0.0), (-5.0, 0.0)])
    # Far from waypoint -> max_speed = 0.6
    vx, vy, _, arrived = follower.compute_velocity(0.0, 0.0, 1.5, 1.5)
    assert not arrived and math.isclose(math.hypot(vx, vy), 0.6, rel_tol=1e-3)

    # Approaching waypoint -> reduced speed (< 0.6)
    vx_s, vy_s, _, arrived_s = follower.compute_velocity(-1.7, 0.0, 1.5, 1.5)
    assert not arrived_s and math.hypot(vx_s, vy_s) < 0.6

    # Reached intermediate -> advances to (-5.0, 0.0)
    vx_m, vy_m, _, arrived_m = follower.compute_velocity(-1.9, 0.0, 1.5, 1.5)
    assert not arrived_m and follower.idx == 2 and vx_m < 0.0

    # Reached final waypoint -> zero horizontal velocity
    vx0, vy0, _, arrived_end = follower.compute_velocity(-4.9, 0.0, 1.5, 1.5)
    assert arrived_end and vx0 == 0.0 and vy0 == 0.0

    # Map path blocking check
    m = OccupancyMapProcessor(resolution=0.2, width_m=20.0, height_m=20.0, safety_margin=0.7)
    follower.set_path([(0.0, 0.0), (-5.0, 0.0)])
    assert not follower.is_path_blocked(m, (0.0, 0.0))
    m.add_obstacle_point(-2.5, 0.0)
    assert follower.is_path_blocked(m, (0.0, 0.0))

    # Direct LiDAR forward-sector check (FR-10)
    # 4 beams at 0, +90, 180, -90 deg; drone yaw=0 moving in +X (vx=0.5, vy=0.0)
    ranges = [0.40, 5.0, 5.0, 5.0]
    assert VelocityPathFollower.is_lidar_blocked_ahead(
        ranges, 0.0, math.pi / 2.0, 0.20, 12.0, 0.0, 0.5, 0.0, stop_distance_m=0.50
    )
    # Obstacle is behind drone (moving -X) -> not blocked ahead
    assert not VelocityPathFollower.is_lidar_blocked_ahead(
        ranges, 0.0, math.pi / 2.0, 0.20, 12.0, 0.0, -0.5, 0.0, stop_distance_m=0.50
    )


# Монітор безпеки та тайм-аути

def test_safety_monitor_all_failure_modes():
    sm = SafetyMonitor(
        sensor_timeout_s=2.0,
        no_path_timeout_s=5.0,
        mission_timeout_s=100.0,
        critical_distance_m=0.30,
        takeoff_timeout_s=20.0,
        segment_timeout_s=40.0,
        max_service_failures=3,
    )
    # Nominal OK
    ok, _ = sm.check(10.0, 9.5, 9.5, 1.0, 1.5, True, True, True)
    assert ok

    # Odometry timeout
    assert not sm.check(10.0, 7.0, 9.5, 1.0, 1.5, True, True, True)[0]
    # LiDAR timeout
    assert not sm.check(10.0, 9.5, 7.0, 1.0, 1.5, True, True, True)[0]
    # Missing TF
    assert not sm.check(10.0, 9.5, 9.5, 1.0, 1.5, True, True, True, tf_ready=False)[0]
    # Service refusal
    assert not sm.check(10.0, 9.5, 9.5, 1.0, 1.5, True, True, True, service_failures=3)[0]
    # Unexpected disarm
    assert not sm.check(10.0, 9.5, 9.5, 1.0, 1.5, True, False, True)[0]
    # Critical obstacle distance
    assert not sm.check(10.0, 9.5, 9.5, 1.0, 0.25, True, True, True)[0]
    # Takeoff timeout
    res_to = sm.check(
        30.0, 29.5, 29.5, 5.0, 1.5, True, True, False, in_takeoff=True, takeoff_start_t=5.0
    )
    assert not res_to[0]
    # Segment timeout
    res_seg = sm.check(50.0, 49.5, 49.5, 5.0, 1.5, True, True, True, segment_start_t=5.0)
    assert not res_seg[0]
    # Mission timeout
    assert not sm.check(120.0, 119.5, 119.5, 10.0, 1.5, True, True, True)[0]

    # No-path timeout progression & reset
    assert sm.check(10.0, 9.5, 9.5, 1.0, 1.5, False, True, True)[0]
    assert not sm.check(16.0, 15.5, 15.5, 1.0, 1.5, False, True, True)[0]
    assert sm.check(17.0, 16.5, 16.5, 1.0, 1.5, True, True, True)[0]
    assert sm.no_path_since is None


# Логування метрик

def test_metrics_logger_replan_accounting_and_csv(tmp_path):
    logger = MetricsLogger(str(tmp_path))
    # Leg 0: initial 5.2 m (20 cardinal, 5 diag), then 2 replans after 2.0 m flown
    logger.record_plan(
        5.2, 1.0, 30, 20, 5, 1, 2, is_replan=False, target_idx=0, leg_progress_m=0.0
    )
    logger.record_plan(
        4.0, 0.8, 25, 15, 4, 2, 2, is_replan=True, target_idx=0, leg_progress_m=2.0
    )
    logger.record_plan(
        3.5, 0.6, 20, 12, 3, 2, 2, is_replan=True, target_idx=0, leg_progress_m=2.5
    )
    # Leg 1: 3.0 m (10 cardinal, 2 diag)
    logger.record_plan(
        3.0, 0.5, 15, 10, 2, 0, 1, is_replan=False, target_idx=1, leg_progress_m=0.0
    )

    err = logger.record_waypoint_error((-5.1, 0.2), (-5.2, 0.1))
    assert math.isclose(err, math.hypot(0.1, 0.1), rel_tol=1e-5)

    logger.actual_distance_m = 9.1
    logger.min_obstacle_dist_m = 0.72
    text = logger.save_summary('T4_dynamic', 'until_converged', 62.5, True)
    assert 'T4_dynamic' in text and 'P1=' in text

    with open(tmp_path / 'r02_metrics.csv', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 1
    row = rows[0]
    # Leg 0 effective = 2.5 + 3.5 = 6.0 m, Leg 1 = 3.0 m -> total = 9.0 m
    assert math.isclose(float(row['planned_length_m']), 9.0, abs_tol=1e-3)
    # Cardinal/diagonal only from initial plans: 20+10=30, 5+2=7
    assert int(row['cardinal_steps']) == 30
    assert int(row['diagonal_steps']) == 7
    assert int(row['replan_count']) == 2
    assert int(row['turn_count']) == 2
    assert row['success'] == 'Так'


# Спавн динамічної перешкоди

def test_spawn_dynamic_obstacle_helpers():
    args = parse_args(['r02_empty', '-6.5', '-0.35', '--radius', '0.4', '--name', 'obs_test'])
    assert args.world == 'r02_empty' and args.x == -6.5 and args.y == -0.35 and args.radius == 0.4
    sdf = build_obstacle_sdf(args.name, args.x, args.y, args.radius)
    assert 'obs_test' in sdf and '-6.5 -0.35' in sdf and '<radius>0.4</radius>' in sdf
