# Автономна навігація БПЛА в Gazebo + ArduPilot SITL + ROS 2 (маршрут R02)

Курсовий проєкт (варіант 2). Пакет ROS 2 Jazzy, який піднімає дрон у симуляції, будує 2D-карту перешкод із LiDAR, планує маршрут алгоритмом Weighted A*, облітає 5 контрольних точок маршруту R02, реагує на появу нових перешкод під час польоту та виконує посадку в кінці.

## Параметри варіанта №2

| Параметр | Значення |
|---|---|
| Базовий маршрут (`R02`, зміщення `Δx; Δy`) | `(5.2; -0.1) -> (7.8; 0.8) -> (8.2; -0.4) -> (5.8; -1.1) -> (4.0; 0.2)` м |
| Цільові координати від `(0, 0)` | `(-5.2; 0.1) -> (-7.8; -0.8) -> (-8.2; 0.4) -> (-5.8; 1.1) -> (-4.0; -0.2)` м |
| Алгоритм планування | Weighted A* (`w = 1.5`), 8 сусідів, діагональна евристика, без зрізання кутів |
| Безпечний відступ від перешкод | `0.7` м |
| Гранична швидкість | `0.6` м/с |
| Допуск досягнення точки | `0.20` м |
| Досліджуваний параметр | Згладжування маршруту (`none`, `one_iter`, `until_converged`) |

Усі налаштування винесені в [config/r02_params.yaml](config/r02_params.yaml), щоб їх можна було змінювати без правок у Python-коді. Серед них `unknown_cell_penalty` (додаткова вартість руху через невідомі клітини карти, `0.0` — вимкнено) і `obstacle_response` (спосіб реагування на перешкоду).

## Що потрібно для запуску

- Ubuntu 24.04 + ROS 2 Jazzy (`mavros`, `mavros_msgs`, `ros_gz_bridge`, `tf2_ros`, `rviz2`)
- Gazebo Harmonic (`gz sim`) і плагін `ardupilot_gazebo`
- ArduPilot SITL (`ArduCopter`, `sim_vehicle.py`, MAVProxy)
- Python 3.12 (`pytest`, `pytest-cov`, `matplotlib`)

## Що де лежить у пакеті

- `uav_obstacle_avoidance/occupancy_map.py` — 2D-карта зайнятості (`OccupancyGrid`), розширення перешкод на безпечний відступ і перевірка прямої видимості (`line_of_sight`).
- `uav_obstacle_avoidance/planners.py` — базовий клас планувальника, реалізація Weighted A*, A* та Dijkstra + фабрика `create_planner`.
- `uav_obstacle_avoidance/path_smoother.py` — згладжування шляху в трьох режимах (`none`, `one_iter`, `until_converged`) і підрахунок поворотів.
- `uav_obstacle_avoidance/path_follower.py` — керування швидкістю зі сповільненням біля точки, перевірка перекриття шляху на карті та перевірка перешкод спереду за LiDAR.
- `uav_obstacle_avoidance/safety_monitor.py` — перевірки безпеки: тайм-аути сенсорів/зльоту/ділянки/місії, втрата TF, відмови сервісів, роззброєння та критичне зближення.
- `uav_obstacle_avoidance/metrics_logger.py` — запис метрик польоту в `results/r02_metrics.csv` і текстовий журнал `results/r02_results.txt`.
- `uav_obstacle_avoidance/obstacle_response.py` — взаємозамінні способи реагування на перешкоду (`stop_and_replan`, `map_only`), вибираються параметром `obstacle_response`.
- `uav_obstacle_avoidance/visualization.py` — побудова `Path` і маркерів точок `P1–P5` для RViz2.
- `uav_obstacle_avoidance/mission_node.py` — головний вузол місії ROS 2 (автомат станів, TF `map -> base_link -> lidar_link`, публікація карти й траєкторії).
- `uav_obstacle_avoidance/spawn_dynamic_obstacle.py` — утиліта для спавну нової перешкоди в Gazebo прямо під час польоту.
- `scripts/run_scenario.sh`, `scripts/stop_sim.sh` — запуск і зупинка сценаріїв `T1–T5`. Список сценаріїв (світ, згладжування, динамічна перешкода) лежить у `config/scenarios.conf`: новий сценарій — це новий рядок, код скрипта не змінюється.
- `scripts/plot_results.py` — побудова графіка порівняння режимів згладжування з CSV.
- `rviz/r02_navigation.rviz` — пресет для RViz2 (карта, LiDAR, запланований/фактичний шлях, точки `P1–P5`, TF).
- `test/` — модульні тести та перевірки стилю (`flake8`, `pep257`).

## Збірка та тести

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select uav_obstacle_avoidance
source install/setup.bash
```

Запуск усіх тестів однією командою (з покриттям коду):

```bash
cd ~/ros2_ws/src/uav_obstacle_avoidance
python3 -m pytest test/ -v --cov=uav_obstacle_avoidance --cov-report=term-missing
```

## Запуск польотів (сценарії T1–T5)

Скрипт `run_scenario.sh` сам піднімає Gazebo, ArduPilot SITL (чекає, поки підхопиться `EKF3/GPS`), `ros_gz_bridge`, `mavros` і вузол місії, а після посадки сам усе закриває. Якщо треба подивитись карту й траєкторію в RViz2 — можна дописати `--rviz` (але на VirtualBox це помітно навантажує CPU).

```bash
cd ~/ros2_ws

# T1 — перевірка готовності (FCU, теми, сервіси, TF без зльоту)
./src/uav_obstacle_avoidance/scripts/run_scenario.sh T1

# T2 — політ по R02 без перешкод (світ r02_empty.sdf)
./src/uav_obstacle_avoidance/scripts/run_scenario.sh T2

# T3 — політ зі статичними перешкодами (світ r02_static.sdf)
./src/uav_obstacle_avoidance/scripts/run_scenario.sh T3

# T4 — динамічна перешкода під час польоту (або T4_combo — статичні + динамічна разом)
./src/uav_obstacle_avoidance/scripts/run_scenario.sh T4_combo
# Після зльоту в другому терміналі додати перешкоду на шляху:
#   ros2 run uav_obstacle_avoidance spawn_dynamic_obstacle r02_static -6.5 -0.35

# T5 — серія з трьох прогонів із різним згладжуванням на однаковому світі
./src/uav_obstacle_avoidance/scripts/run_scenario.sh T5_none
./src/uav_obstacle_avoidance/scripts/run_scenario.sh T5_one_iter
./src/uav_obstacle_avoidance/scripts/run_scenario.sh T5_converged
```

Якщо треба вручну прибити всі процеси симуляції:

```bash
~/ros2_ws/src/uav_obstacle_avoidance/scripts/stop_sim.sh
```

## Результати та графіки

Після кожного польоту показники дописуються в [results/r02_metrics.csv](results/r02_metrics.csv) та [results/r02_results.txt](results/r02_results.txt).

| Сценарій | Згладжування | Заплан. / факт. шлях, м | Повороти | Перебудов | Час місії, с | Мін. відстань, м | Сер. похибка, м | Успіх |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `T2_empty` | `until_converged` | 14.13 / 14.04 | 0 | 0 | 66.1 | 11.97 | 0.120 | Так |
| `T3_static` | `until_converged` | 16.89 / 16.70 | 6 | 2 | 105.2 | 0.80 | 0.128 | Так |
| `T4_dynamic` | `until_converged` | 15.51 / 15.53 | 2 | 4 | 86.4 | 0.79 | 0.121 | Так |
| `T5_none` | `none` | 17.42 / 16.84 | 18 | 1 | 117.2 | 0.76 | 0.174 | Так |
| `T5_one_iter` | `one_iter` | 16.92 / 16.70 | 6 | 2 | 98.7 | 0.78 | 0.141 | Так |
| `T5_converged` | `until_converged` | 16.82 / 16.68 | 6 | 2 | 90.3 | 0.80 | 0.113 | Так |

Щоб перегенерувати порівняльний графік для трьох режимів згладжування:

```bash
cd ~/ros2_ws
python3 src/uav_obstacle_avoidance/scripts/plot_results.py
```

Готовий графік: [results/charts/t5_smoothing_comparison.png](results/charts/t5_smoothing_comparison.png).

## Використані джерела

- Документація ROS 2 Jazzy: https://docs.ros.org/en/jazzy/
- ArduPilot SITL + Gazebo Harmonic: https://ardupilot.org/dev/docs/sitl-with-gazebo.html
- MAVROS: https://github.com/mavlink/mavros
- Модель `iris_lidar` зроблена на основі стандартної `iris_with_standoffs` з `ardupilot_gazebo` із доданим 2D LiDAR.
