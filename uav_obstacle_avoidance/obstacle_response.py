"""Стратегії реагування на появу перешкоди на шляху (замінюються через параметр)."""
from typing import Iterable, Tuple


class ObstacleResponse:
    """Базовий інтерфейс: коли вважати шлях заблокованим і скільки чекати перед перебудовою."""

    def __init__(self, hover_s: float = 0.5, lidar_stop_distance_m: float = 0.5):
        if hover_s < 0.0:
            raise ValueError('Час очікування перед перебудовою не може бути відʼємним')
        self.hover_s = float(hover_s)
        self.lidar_stop_distance_m = float(lidar_stop_distance_m)

    def map_blocked(self, follower, grid_map, position: Tuple[float, float]) -> bool:
        raise NotImplementedError

    def lidar_blocked(
        self, follower, ranges: Iterable[float], angle_min: float, angle_increment: float,
        range_min: float, range_max: float, yaw: float, vx: float, vy: float,
    ) -> bool:
        raise NotImplementedError


class StopAndReplanResponse(ObstacleResponse):
    """Зупинка при блокуванні шляху на карті або за LiDAR, далі перебудова маршруту."""

    def map_blocked(self, follower, grid_map, position):
        return follower.is_path_blocked(grid_map, position)

    def lidar_blocked(
        self, follower, ranges, angle_min, angle_increment, range_min, range_max, yaw, vx, vy
    ):
        return follower.is_lidar_blocked_ahead(
            ranges, angle_min, angle_increment, range_min, range_max, yaw, vx, vy,
            self.lidar_stop_distance_m,
        )


class MapOnlyResponse(StopAndReplanResponse):
    """Реакція лише за оновленою картою; пряма перевірка LiDAR вимкнена."""

    def lidar_blocked(self, *args, **kwargs):
        return False


def create_obstacle_response(
    name: str = 'stop_and_replan', hover_s: float = 0.5, lidar_stop_distance_m: float = 0.5
) -> ObstacleResponse:
    key = name.strip().lower()
    if key == 'stop_and_replan':
        return StopAndReplanResponse(hover_s, lidar_stop_distance_m)
    if key == 'map_only':
        return MapOnlyResponse(hover_s, lidar_stop_distance_m)
    raise ValueError(f'Невідомий спосіб реагування на перешкоду: {name}')
