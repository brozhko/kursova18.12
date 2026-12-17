import math
from typing import Iterable, List, Tuple


class VelocityPathFollower:
    def __init__(
        self, max_speed: float = 0.6, waypoint_tolerance: float = 0.20,
        kp_xy: float = 1.2, kp_z: float = 1.0,
    ):
        self.max_speed = float(max_speed)
        self.tolerance = float(waypoint_tolerance)
        self.kp_xy = float(kp_xy)
        self.kp_z = float(kp_z)
        self.waypoints: List[Tuple[float, float]] = []
        self.idx = 0

    def set_path(self, waypoints: List[Tuple[float, float]]):
        self.waypoints = list(waypoints)
        self.idx = 1 if len(self.waypoints) > 1 else 0

    def is_path_blocked(self, grid_map, cur_pos: Tuple[float, float]) -> bool:
        if not self.waypoints or self.idx >= len(self.waypoints):
            return False
        if not grid_map.line_of_sight(
            cur_pos, self.waypoints[self.idx], ignore_start_inflation=True
        ):
            return True
        for i in range(self.idx, len(self.waypoints) - 1):
            if not grid_map.line_of_sight(self.waypoints[i], self.waypoints[i + 1]):
                return True
        return False

    @staticmethod
    def is_lidar_blocked_ahead(
        ranges: Iterable[float],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        yaw: float,
        vx: float,
        vy: float,
        stop_distance_m: float,
        sector_half_angle_rad: float = math.radians(30.0),
    ) -> bool:
        speed = math.hypot(vx, vy)
        if speed < 1e-3 or stop_distance_m <= 0.0:
            return False
        move_angle = math.atan2(vy, vx)
        angle = angle_min
        for r in ranges:
            if range_min < r < range_max and math.isfinite(r) and r < stop_distance_m:
                beam_world = yaw + angle
                diff = math.atan2(
                    math.sin(beam_world - move_angle), math.cos(beam_world - move_angle)
                )
                if abs(diff) <= sector_half_angle_rad:
                    return True
            angle += angle_increment
        return False

    def compute_velocity(
        self, x: float, y: float, z: float, target_alt: float
    ) -> Tuple[float, float, float, bool]:
        vz = max(-0.5, min(0.5, self.kp_z * (target_alt - z)))
        if not self.waypoints or self.idx >= len(self.waypoints):
            return (0.0, 0.0, vz, True)

        while self.idx < len(self.waypoints):
            tx, ty = self.waypoints[self.idx]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist <= self.tolerance:
                self.idx += 1
                if self.idx >= len(self.waypoints):
                    return (0.0, 0.0, vz, True)
            else:
                break

        tx, ty = self.waypoints[self.idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        speed = min(self.max_speed, self.kp_xy * dist)
        vx = (dx / dist) * speed if dist > 1e-6 else 0.0
        vy = (dy / dist) * speed if dist > 1e-6 else 0.0
        return (vx, vy, vz, False)
