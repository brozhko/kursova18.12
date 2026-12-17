#!/usr/bin/env python3
"""Побудова порівняльних графіків за результатами експериментів T5 (Варіант 2, R02)."""

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


MODE_LABELS = {
    'none': 'Вимкнене\n(none)',
    'one_iter': 'Одна ітерація\n(one_iter)',
    'until_converged': 'До припинення змін\n(until_converged)',
}
MODE_ORDER = ['none', 'one_iter', 'until_converged']


def load_rows(csv_path: Path):
    with open(csv_path, 'r', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def select_latest_t5(rows):
    """Обирає останні успішні прогони для кожного режиму згладжування."""
    t5_rows = [r for r in rows if r['scenario'].startswith('T5')]
    pool = t5_rows if t5_rows else rows
    by_mode = {}
    for row in pool:
        mode = row.get('smoothing_mode', '')
        if mode in MODE_ORDER:
            by_mode[mode] = row
    return [by_mode[m] for m in MODE_ORDER if m in by_mode]


def main():
    parser = argparse.ArgumentParser(description='Генерація графіків за results/r02_metrics.csv')
    parser.add_argument('--csv', default='results/r02_metrics.csv', help='Шлях до CSV з метриками')
    parser.add_argument(
        '--out-dir', default='results/charts', help='Каталог для збереження PNG графіків'
    )
    args = parser.parse_args()

    csv_path = Path(args.csv)
    if not csv_path.exists():
        raise SystemExit(f'Файл не знайдено: {csv_path}')

    rows = load_rows(csv_path)
    selected = select_latest_t5(rows)
    if not selected:
        raise SystemExit('У CSV немає даних для побудови графіків.')

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    labels = [MODE_LABELS[r['smoothing_mode']] for r in selected]
    planned = [float(r['planned_length_m']) for r in selected]
    actual = [float(r['actual_distance_m']) for r in selected]
    turns = [int(float(r['turn_count'])) for r in selected]
    mission_t = [float(r['mission_time_s']) for r in selected]
    min_dist = [float(r['min_obstacle_dist_m']) for r in selected]

    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    fig.suptitle(
        'Вплив режиму згладжування маршруту (Варіант 2, R02, Weighted A*)',
        fontsize=13, fontweight='bold',
    )

    x = list(range(len(labels)))
    w = 0.35
    b1 = axes[0, 0].bar(
        [i - w / 2 for i in x], planned, width=w, label='Запланований шлях', color='#2b7bba'
    )
    b2 = axes[0, 0].bar(
        [i + w / 2 for i in x], actual, width=w, label='Фактичний шлях', color='#55a868'
    )
    axes[0, 0].bar_label(b1, fmt='%.2f', padding=2, fontsize=8)
    axes[0, 0].bar_label(b2, fmt='%.2f', padding=2, fontsize=8)
    axes[0, 0].set_ylim(0, max(planned + actual) * 1.25)
    axes[0, 0].set_xticks(x)
    axes[0, 0].set_xticklabels(labels, fontsize=9)
    axes[0, 0].set_ylabel('Довжина, м')
    axes[0, 0].set_title('Довжина маршруту')
    axes[0, 0].legend(loc='upper right')
    axes[0, 0].grid(axis='y', alpha=0.3)

    b3 = axes[0, 1].bar(x, turns, width=0.5, color='#dd8452')
    axes[0, 1].bar_label(b3, fmt='%d', padding=2, fontsize=9)
    axes[0, 1].set_ylim(0, max(turns) * 1.18)
    axes[0, 1].set_xticks(x)
    axes[0, 1].set_xticklabels(labels, fontsize=9)
    axes[0, 1].set_ylabel('Кількість, шт.')
    axes[0, 1].set_title('Кількість поворотів маршруту')
    axes[0, 1].grid(axis='y', alpha=0.3)

    b4 = axes[1, 0].bar(x, mission_t, width=0.5, color='#8172b3')
    axes[1, 0].bar_label(b4, fmt='%.1f', padding=2, fontsize=9)
    axes[1, 0].set_ylim(0, max(mission_t) * 1.18)
    axes[1, 0].set_xticks(x)
    axes[1, 0].set_xticklabels(labels, fontsize=9)
    axes[1, 0].set_ylabel('Час, с')
    axes[1, 0].set_title('Тривалість виконання місії')
    axes[1, 0].grid(axis='y', alpha=0.3)

    b5 = axes[1, 1].bar(x, min_dist, width=0.5, color='#c44e52')
    axes[1, 1].bar_label(b5, fmt='%.2f', padding=2, fontsize=9)
    axes[1, 1].set_ylim(0, max(min_dist) * 1.22)
    axes[1, 1].axhline(
        0.7, color='black', linestyle='--', linewidth=1, label='Базовий відступ (0.7 м)'
    )
    axes[1, 1].set_xticks(x)
    axes[1, 1].set_xticklabels(labels, fontsize=9)
    axes[1, 1].set_ylabel('Відстань, м')
    axes[1, 1].set_title('Мінімальна відстань до перешкод')
    axes[1, 1].legend(loc='lower right')
    axes[1, 1].grid(axis='y', alpha=0.3)

    plt.tight_layout()
    out_png = out_dir / 't5_smoothing_comparison.png'
    fig.savefig(out_png, dpi=150)
    print(f'Графік збережено: {out_png}')


if __name__ == '__main__':
    main()
