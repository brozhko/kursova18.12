from dataclasses import dataclass
import math
from typing import List, Tuple


@dataclass
class SmoothResult:
    waypoints: List[Tuple[float, float]]
    iterations: int
    length_m: float
    turn_count: int


class PathSmoother:
    def __init__(self, mode: str = 'until_converged'):
        if mode not in ('none', 'one_iter', 'until_converged'):
            raise ValueError(f'Невідомий режим згладжування: {mode}')
        self.mode = mode

    @staticmethod
    def path_length(pts: List[Tuple[float, float]]) -> float:
        return sum(
            math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            for i in range(len(pts) - 1)
        )

    @staticmethod
    def count_turns(pts: List[Tuple[float, float]], angle_thresh_deg: float = 5.0) -> int:
        if len(pts) < 3:
            return 0
        turns = 0
        for i in range(1, len(pts) - 1):
            v1 = (pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
            v2 = (pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            n1, n2 = math.hypot(*v1), math.hypot(*v2)
            if n1 < 1e-6 or n2 < 1e-6:
                continue
            cos_a = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
            if math.degrees(math.acos(cos_a)) > angle_thresh_deg:
                turns += 1
        return turns

    @staticmethod
    def _single_pass(grid_map, pts: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        if len(pts) <= 2:
            return list(pts)
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not grid_map.line_of_sight(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def smooth(self, grid_map, pts: List[Tuple[float, float]]) -> SmoothResult:
        if len(pts) <= 2 or self.mode == 'none':
            return SmoothResult(list(pts), 0, self.path_length(pts), self.count_turns(pts))
        if self.mode == 'one_iter':
            res = self._single_pass(grid_map, pts)
            return SmoothResult(res, 1, self.path_length(res), self.count_turns(res))

        curr = list(pts)
        iters = 0
        while iters < 25:
            nxt = self._single_pass(grid_map, curr)
            iters += 1
            if nxt == curr:
                break
            curr = nxt
        return SmoothResult(curr, iters, self.path_length(curr), self.count_turns(curr))
