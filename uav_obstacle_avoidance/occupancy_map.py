from collections import deque
import math
from typing import Optional, Tuple

from nav_msgs.msg import OccupancyGrid


class OccupancyMapProcessor:
    def __init__(self, resolution: float = 0.2, width_m: float = 30.0,
                 height_m: float = 30.0, safety_margin: float = 0.7):
        if resolution <= 0.0 or width_m <= 0.0 or height_m <= 0.0:
            raise ValueError('Роздільна здатність і розміри карти мають бути додатними')
        if safety_margin < 0.0:
            raise ValueError('Безпечний відступ не може бути відʼємним')
        self.res = float(resolution)
        self.cols = int(round(width_m / self.res))
        self.rows = int(round(height_m / self.res))
        self.origin_x = -width_m / 2.0
        self.origin_y = -height_m / 2.0
        self.safety_margin = float(safety_margin)
        self.raw_occupied = set()
        self.inflated_occupied = set()
        self.known_cells = set()

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        col = int(math.floor((wx - self.origin_x) / self.res + 1e-9))
        row = int(math.floor((wy - self.origin_y) / self.res + 1e-9))
        return (col, row)

    def grid_to_world(self, col: int, row: int) -> Tuple[float, float]:
        return (self.origin_x + (col + 0.5) * self.res, self.origin_y + (row + 0.5) * self.res)

    def in_bounds(self, cell: Tuple[int, int]) -> bool:
        return 0 <= cell[0] < self.cols and 0 <= cell[1] < self.rows

    def is_raw_occupied(self, cell: Tuple[int, int]) -> bool:
        return (not self.in_bounds(cell)) or (cell in self.raw_occupied)

    def is_occupied(self, cell: Tuple[int, int]) -> bool:
        return (not self.in_bounds(cell)) or (cell in self.inflated_occupied)

    def is_known(self, cell: Tuple[int, int]) -> bool:
        return cell in self.known_cells

    def integrate_scan(
        self, x: float, y: float, yaw: float, ranges, angle_min: float,
        angle_increment: float, range_min: float, range_max: float,
        mark_free: bool = False,
    ) -> float:
        """Занести скан LiDAR у карту; повернути найменшу коректну відстань (inf, якщо немає)."""
        angle = angle_min
        local_min = float('inf')
        for r in ranges:
            if range_min < r < range_max and math.isfinite(r):
                local_min = min(local_min, r)
                wx = x + r * math.cos(yaw + angle)
                wy = y + r * math.sin(yaw + angle)
                if mark_free:
                    self.mark_free_ray(x, y, wx, wy)
                self.add_obstacle_point(wx, wy)
            angle += angle_increment
        return local_min

    def add_obstacle_point(self, wx: float, wy: float):
        center = self.world_to_grid(wx, wy)
        if not self.in_bounds(center) or center in self.raw_occupied:
            return
        self.raw_occupied.add(center)
        self.inflated_occupied.add(center)
        self.known_cells.add(center)
        inf_cells = int(math.ceil(self.safety_margin / self.res))
        limit_sq = (self.safety_margin / self.res) ** 2 + 1e-9
        for dc in range(-inf_cells, inf_cells + 1):
            for dr in range(-inf_cells, inf_cells + 1):
                if dc * dc + dr * dr <= limit_sq:
                    nc = (center[0] + dc, center[1] + dr)
                    if self.in_bounds(nc):
                        self.inflated_occupied.add(nc)
                        self.known_cells.add(nc)

    def mark_free_ray(self, x0: float, y0: float, x1: float, y1: float):
        dist = math.hypot(x1 - x0, y1 - y0)
        steps = max(1, int(dist / (self.res * 0.75)))
        for i in range(steps):
            t = i / steps
            c = self.world_to_grid(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
            if self.in_bounds(c):
                self.known_cells.add(c)

    def find_nearest_free_cell(
        self, start: Tuple[int, int], max_radius_cells: Optional[int] = None
    ) -> Optional[Tuple[int, int]]:
        if not self.in_bounds(start) or self.is_raw_occupied(start):
            return None
        if not self.is_occupied(start):
            return start
        if max_radius_cells is None:
            max_radius_cells = int(math.ceil(self.safety_margin / self.res)) + 2

        visited = {start}
        queue = deque([(start, 0)])
        dirs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        while queue:
            cur, depth = queue.popleft()
            if depth >= max_radius_cells:
                continue
            for dc, dr in dirs:
                nxt = (cur[0] + dc, cur[1] + dr)
                if nxt in visited or self.is_raw_occupied(nxt):
                    continue
                if not self.is_occupied(nxt):
                    return nxt
                visited.add(nxt)
                queue.append((nxt, depth + 1))
        return None

    def line_of_sight(
        self, p1: Tuple[float, float], p2: Tuple[float, float],
        ignore_start_inflation: bool = False,
    ) -> bool:
        dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        steps = max(2, int(math.ceil(dist / (self.res * 0.4))))
        escape_dist = self.res * 1.5
        for i in range(1, steps + 1):
            t = i / steps
            px = p1[0] + t * (p2[0] - p1[0])
            py = p1[1] + t * (p2[1] - p1[1])
            cell = self.world_to_grid(px, py)
            if self.is_raw_occupied(cell):
                return False
            if self.is_occupied(cell):
                if ignore_start_inflation and (t * dist) <= escape_dist:
                    continue
                return False
        return True

    def to_occupancy_grid_msg(self, stamp, frame_id: str = 'map') -> OccupancyGrid:
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.info.resolution = self.res
        msg.info.width = self.cols
        msg.info.height = self.rows
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        data = [-1] * (self.cols * self.rows)
        for (c, r) in self.known_cells:
            data[r * self.cols + c] = 0
        for (c, r) in self.inflated_occupied:
            data[r * self.cols + c] = 100
        msg.data = data
        return msg
