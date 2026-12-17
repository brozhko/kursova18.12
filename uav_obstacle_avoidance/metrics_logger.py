import csv
import math
from pathlib import Path
from typing import Dict, List, Optional


class MetricsLogger:
    def __init__(self, results_dir: str = 'results'):
        self.out_dir = Path(results_dir).expanduser().resolve()
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = self.out_dir / 'r02_metrics.csv'
        self.txt_path = self.out_dir / 'r02_results.txt'

        self.planned_lengths: List[float] = []
        self.plan_times_ms: List[float] = []
        self.expanded_cells: List[int] = []
        self.cardinal_steps: List[int] = []
        self.diagonal_steps: List[int] = []
        self.turn_counts: List[int] = []
        self.smooth_iters: List[int] = []
        self.waypoint_errors: List[float] = []

        self._leg_planned_length: Dict[int, float] = {}
        self._leg_initial_cardinal: Dict[int, int] = {}
        self._leg_initial_diagonal: Dict[int, int] = {}
        self._leg_turns: Dict[int, int] = {}

        self.replan_count = 0
        self.actual_distance_m = 0.0
        self.min_obstacle_dist_m = float('inf')

    def record_plan(
        self,
        length_m: float,
        time_ms: float,
        expanded: int,
        cardinal: int,
        diagonal: int,
        turns: int,
        iters: int,
        is_replan: bool,
        target_idx: Optional[int] = None,
        leg_progress_m: float = 0.0,
    ):
        if target_idx is None:
            if not is_replan:
                target_idx = len(self._leg_planned_length)
            else:
                target_idx = max(0, len(self._leg_planned_length) - 1)

        self.planned_lengths.append(length_m)
        self.plan_times_ms.append(time_ms)
        self.expanded_cells.append(expanded)
        self.cardinal_steps.append(cardinal)
        self.diagonal_steps.append(diagonal)
        self.turn_counts.append(turns)
        self.smooth_iters.append(iters)

        if target_idx not in self._leg_initial_cardinal:
            self._leg_initial_cardinal[target_idx] = cardinal
            self._leg_initial_diagonal[target_idx] = diagonal

        if is_replan:
            self.replan_count += 1
            self._leg_planned_length[target_idx] = leg_progress_m + length_m
        else:
            self._leg_planned_length[target_idx] = length_m
        self._leg_turns[target_idx] = turns

    def record_waypoint_error(self, actual_xy, target_xy) -> float:
        err = math.hypot(actual_xy[0] - target_xy[0], actual_xy[1] - target_xy[1])
        self.waypoint_errors.append(err)
        return err

    def save_summary(
        self, scenario: str, smoothing_mode: str, mission_time_s: float, success: bool
    ) -> str:
        init_len = self.planned_lengths[0] if self.planned_lengths else 0.0
        total_plan_len = sum(self._leg_planned_length.values())
        avg_plan_ms = sum(self.plan_times_ms) / max(1, len(self.plan_times_ms))
        sum_expanded = sum(self.expanded_cells)
        sum_cardinal = sum(self._leg_initial_cardinal.values())
        sum_diagonal = sum(self._leg_initial_diagonal.values())
        sum_turns = sum(self._leg_turns.values())
        max_iters = max(self.smooth_iters) if self.smooth_iters else 0
        mean_err = sum(self.waypoint_errors) / max(1, len(self.waypoint_errors))
        min_obs = self.min_obstacle_dist_m if math.isfinite(self.min_obstacle_dist_m) else -1.0

        row = {
            'scenario': scenario,
            'smoothing_mode': smoothing_mode,
            'smooth_iterations': max_iters,
            'planned_length_m': round(total_plan_len, 3),
            'actual_distance_m': round(self.actual_distance_m, 3),
            'avg_plan_time_ms': round(avg_plan_ms, 3),
            'expanded_cells': sum_expanded,
            'replan_count': self.replan_count,
            'cardinal_steps': sum_cardinal,
            'diagonal_steps': sum_diagonal,
            'turn_count': sum_turns,
            'mission_time_s': round(mission_time_s, 2),
            'min_obstacle_dist_m': round(min_obs, 3),
            'mean_waypoint_error_m': round(mean_err, 3),
            'success': 'Так' if success else 'Ні',
        }

        write_header = not self.csv_path.exists()
        with open(self.csv_path, 'a', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=list(row.keys()))
            if write_header:
                writer.writeheader()
            writer.writerow(row)

        per_wp = ', '.join(f'P{i + 1}={e:.3f}м' for i, e in enumerate(self.waypoint_errors)) or '—'
        text = (
            f'=== Сценарій: {scenario} | Згладжування: {smoothing_mode} '
            f'(ітерацій: {max_iters}) ===\n'
            f'Запланований шлях: {total_plan_len:.2f} м (1-й сегмент: {init_len:.2f} м) | '
            f'Фактичний шлях: {self.actual_distance_m:.2f} м\n'
            f'Середній час планування: {avg_plan_ms:.2f} мс | '
            f'Розгорнуті клітини: {sum_expanded} | Перебудов: {self.replan_count}\n'
            f'Переходи A* (ортог./діаг.): {sum_cardinal}/{sum_diagonal} | '
            f'Повороти після згладжування: {sum_turns}\n'
            f'Час місії: {mission_time_s:.1f} с | Мін. відстань до перешкод: {min_obs:.2f} м | '
            f'Сер. похибка точок: {mean_err:.3f} м ({per_wp}) | Успіх: {row["success"]}\n'
        )
        with open(self.txt_path, 'a', encoding='utf-8') as f:
            f.write(text + '\n')
        return text
