from dataclasses import dataclass
import heapq
import math
import time
from typing import List, Tuple


@dataclass
class PlanResult:
    waypoints: List[Tuple[float, float]]
    planning_time_ms: float
    expanded_cells: int
    cardinal_steps: int
    diagonal_steps: int
    success: bool


class BasePlanner:
    def plan(
        self, grid_map, start_w: Tuple[float, float], goal_w: Tuple[float, float]
    ) -> PlanResult:
        raise NotImplementedError


class GridSearchPlanner(BasePlanner):
    VALID_HEURISTICS = ('manhattan', 'diagonal', 'euclidean', 'none')

    def __init__(
        self, heuristic_weight: float = 1.5, connectivity: int = 8, heuristic: str = 'diagonal',
        unknown_cell_penalty: float = 0.0,
    ):
        if connectivity not in (4, 8):
            raise ValueError(f'Непідтримувана звʼязність сітки: {connectivity}')
        if heuristic not in self.VALID_HEURISTICS:
            raise ValueError(f'Невідома евристика: {heuristic}')
        if heuristic_weight < 0.0:
            raise ValueError('Вага евристики не може бути відʼємною')
        if unknown_cell_penalty < 0.0:
            raise ValueError('Штраф за невідомі клітини не може бути відʼємним')
        self.unknown_penalty = float(unknown_cell_penalty)
        self.weight = float(heuristic_weight)
        self.connectivity = int(connectivity)
        self.heuristic_type = heuristic

    @staticmethod
    def manhattan_heuristic(a: Tuple[int, int], b: Tuple[int, int]) -> float:
        return float(abs(a[0] - b[0]) + abs(a[1] - b[1]))

    @staticmethod
    def octile_heuristic(a: Tuple[int, int], b: Tuple[int, int]) -> float:
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)

    @staticmethod
    def euclidean_heuristic(a: Tuple[int, int], b: Tuple[int, int]) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        if self.heuristic_type == 'none' or self.weight == 0.0:
            return 0.0
        if self.heuristic_type == 'manhattan':
            return self.manhattan_heuristic(a, b)
        if self.heuristic_type == 'euclidean':
            return self.euclidean_heuristic(a, b)
        return self.octile_heuristic(a, b)

    def _neighbors(self):
        base = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
        if self.connectivity == 8:
            diag = math.sqrt(2.0)
            base.extend([(1, 1, diag), (1, -1, diag), (-1, 1, diag), (-1, -1, diag)])
        return base

    def plan(
        self, grid_map, start_w: Tuple[float, float], goal_w: Tuple[float, float]
    ) -> PlanResult:
        t0 = time.perf_counter()
        raw_start = grid_map.world_to_grid(*start_w)
        goal = grid_map.world_to_grid(*goal_w)
        if not grid_map.in_bounds(raw_start) or not grid_map.in_bounds(goal):
            return PlanResult([], (time.perf_counter() - t0) * 1000.0, 0, 0, 0, False)
        if grid_map.is_raw_occupied(goal):
            return PlanResult([], (time.perf_counter() - t0) * 1000.0, 0, 0, 0, False)

        start = raw_start
        if grid_map.is_occupied(start):
            escaped = grid_map.find_nearest_free_cell(start)
            if escaped is None:
                return PlanResult([], (time.perf_counter() - t0) * 1000.0, 0, 0, 0, False)
            start = escaped

        neighbors = self._neighbors()
        open_heap = [(self.weight * self.heuristic(start, goal), 0.0, start)]
        came_from, g_score, closed = {}, {start: 0.0}, set()

        while open_heap:
            _, g, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            if cur == goal:
                cells = []
                while cur in came_from:
                    cells.append(cur)
                    cur = came_from[cur]
                cells.append(start)
                cells.reverse()

                cardinal, diagonal = 0, 0
                for i in range(len(cells) - 1):
                    dc = abs(cells[i + 1][0] - cells[i][0])
                    dr = abs(cells[i + 1][1] - cells[i][1])
                    if dc == 1 and dr == 1:
                        diagonal += 1
                    else:
                        cardinal += 1

                if len(cells) == 1:
                    pts = [start_w, goal_w]
                else:
                    mid = [grid_map.grid_to_world(*c) for c in cells[1:-1]]
                    if start != raw_start:
                        mid = [grid_map.grid_to_world(*start)] + mid
                    pts = [start_w] + mid + [goal_w]
                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                return PlanResult(pts, elapsed_ms, len(closed), cardinal, diagonal, True)

            closed.add(cur)
            for dx, dy, step_cost in neighbors:
                nxt = (cur[0] + dx, cur[1] + dy)
                if nxt in closed or (nxt != goal and grid_map.is_occupied(nxt)):
                    continue
                if dx != 0 and dy != 0:
                    if (grid_map.is_occupied((cur[0] + dx, cur[1]))
                            or grid_map.is_occupied((cur[0], cur[1] + dy))):
                        continue
                if self.unknown_penalty > 0.0 and not grid_map.is_known(nxt):
                    step_cost *= 1.0 + self.unknown_penalty
                ng = g + step_cost
                if ng < g_score.get(nxt, float('inf')):
                    came_from[nxt] = cur
                    g_score[nxt] = ng
                    f_val = ng + self.weight * self.heuristic(nxt, goal)
                    heapq.heappush(open_heap, (f_val, ng, nxt))

        return PlanResult([], (time.perf_counter() - t0) * 1000.0, len(closed), 0, 0, False)


class WeightedAStarPlanner(GridSearchPlanner):
    """Weighted A* на 8-зв'язній сітці з октильною евристикою."""

    def __init__(
        self, heuristic_weight: float = 1.5, connectivity: int = 8, heuristic: str = 'diagonal',
        unknown_cell_penalty: float = 0.0,
    ):
        super().__init__(
            heuristic_weight=heuristic_weight, connectivity=connectivity, heuristic=heuristic,
            unknown_cell_penalty=unknown_cell_penalty,
        )


class AStarPlanner(GridSearchPlanner):
    def __init__(
        self, connectivity: int = 8, heuristic: str = 'diagonal',
        unknown_cell_penalty: float = 0.0,
    ):
        super().__init__(
            heuristic_weight=1.0, connectivity=connectivity, heuristic=heuristic,
            unknown_cell_penalty=unknown_cell_penalty,
        )


class DijkstraPlanner(GridSearchPlanner):
    def __init__(self, connectivity: int = 8, unknown_cell_penalty: float = 0.0):
        super().__init__(
            heuristic_weight=0.0, connectivity=connectivity, heuristic='none',
            unknown_cell_penalty=unknown_cell_penalty,
        )


def create_planner(
    algorithm: str = 'weighted_a_star',
    heuristic_weight: float = 1.5,
    connectivity: int = 8,
    heuristic: str = 'diagonal',
    unknown_cell_penalty: float = 0.0,
) -> BasePlanner:
    algo = algorithm.strip().lower()
    if algo in ('weighted_a_star', 'c'):
        return WeightedAStarPlanner(
            heuristic_weight=heuristic_weight, connectivity=connectivity, heuristic=heuristic,
            unknown_cell_penalty=unknown_cell_penalty,
        )
    if algo in ('a_star', 'a', 'b'):
        return AStarPlanner(
            connectivity=connectivity, heuristic=heuristic,
            unknown_cell_penalty=unknown_cell_penalty,
        )
    if algo in ('dijkstra', 'd'):
        return DijkstraPlanner(
            connectivity=connectivity, unknown_cell_penalty=unknown_cell_penalty
        )
    raise ValueError(f'Невідомий алгоритм планування: {algorithm}')
