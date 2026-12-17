#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"

usage() {
  cat <<EOF
Використання: $(basename "$0") <SCENARIO> [--rviz] [--headless] [--auto-spawn]

Сценарії:
  T1            Перевірка запуску (FCU, топіки, сервіси і TF без польоту)
  T2            Політ без перешкод (r02_empty.sdf)
  T3            Політ зі статичними перешкодами (r02_static.sdf)
  T4            Політ із динамічною перешкодою (додається під час руху)
  T5_none       Згладжування вимкнене (r02_static.sdf)
  T5_one_iter   Одна ітерація згладжування (r02_static.sdf)
  T5_converged  Згладжування до збіжності (r02_static.sdf)

Опції:
  --rviz        Відкрити RViz2 з картою, LiDAR і траєкторією
  --headless    Запустити Gazebo без графічного вікна
  --auto-spawn  Для T4: автоматично додати перешкоду в (-6.5, -0.35) через 28 с
EOF
}

if [[ $# -lt 1 ]]; then
  usage
  exit 1
fi

SCENARIO_KEY="$1"
shift

USE_RVIZ=0
HEADLESS=0
AUTO_SPAWN=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --rviz) USE_RVIZ=1 ;;
    --headless) HEADLESS=1 ;;
    --auto-spawn) AUTO_SPAWN=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Невідома опція: $1"; usage; exit 1 ;;
  esac
  shift
done

WORLD_FILE="r02_empty.sdf"
WORLD_NAME="r02_empty"
SCENARIO_NAME="$SCENARIO_KEY"
SMOOTHING="until_converged"
PREFLIGHT_ONLY="false"

case "$SCENARIO_KEY" in
  T1)
    WORLD_FILE="r02_empty.sdf"
    WORLD_NAME="r02_empty"
    SCENARIO_NAME="T1_preflight"
    SMOOTHING="until_converged"
    PREFLIGHT_ONLY="true"
    ;;
  T2)
    WORLD_FILE="r02_empty.sdf"
    WORLD_NAME="r02_empty"
    SCENARIO_NAME="T2_empty"
    SMOOTHING="until_converged"
    ;;
  T3)
    WORLD_FILE="r02_static.sdf"
    WORLD_NAME="r02_static"
    SCENARIO_NAME="T3_static"
    SMOOTHING="until_converged"
    ;;
  T4)
    WORLD_FILE="r02_empty.sdf"
    WORLD_NAME="r02_empty"
    SCENARIO_NAME="T4_dynamic"
    SMOOTHING="until_converged"
    ;;
  T5_none)
    WORLD_FILE="r02_static.sdf"
    WORLD_NAME="r02_static"
    SCENARIO_NAME="T5_none"
    SMOOTHING="none"
    ;;
  T5_one_iter)
    WORLD_FILE="r02_static.sdf"
    WORLD_NAME="r02_static"
    SCENARIO_NAME="T5_one_iter"
    SMOOTHING="one_iter"
    ;;
  T5_converged)
    WORLD_FILE="r02_static.sdf"
    WORLD_NAME="r02_static"
    SCENARIO_NAME="T5_converged"
    SMOOTHING="until_converged"
    ;;
  *)
    echo "Невідомий сценарій: $SCENARIO_KEY"
    usage
    exit 1
    ;;
esac

# Налаштування середовища без жорстких абсолютних шляхів
set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "$WS_DIR/install/setup.bash" ]]; then
  source "$WS_DIR/install/setup.bash"
fi
set -u

export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$PKG_DIR/models:$PKG_DIR/worlds:$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH:-}"
export PATH="$HOME/venv-ardupilot/bin:$HOME/ardupilot/Tools/autotest:$PATH"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"

LOG_DIR="$WS_DIR/results/run_logs"
mkdir -p "$LOG_DIR"

cleanup() {
  echo ""
  echo "Зупиняю симуляцію ($SCENARIO_NAME)..."
  "$SCRIPT_DIR/stop_sim.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

"$SCRIPT_DIR/stop_sim.sh" >/dev/null 2>&1 || true

echo "Запуск: $SCENARIO_NAME | світ: $WORLD_FILE | згладжування: $SMOOTHING"

if [[ $HEADLESS -eq 1 ]]; then
  gz sim -s -r --render-engine ogre "$WORLD_FILE" >"$LOG_DIR/gazebo_${SCENARIO_NAME}.log" 2>&1 &
else
  gz sim -r --render-engine ogre "$WORLD_FILE" >"$LOG_DIR/gazebo_${SCENARIO_NAME}.log" 2>&1 &
fi
echo "[1/3] Запускаю Gazebo..."
sleep 6

cd "$WS_DIR"
SITL_LOG="$LOG_DIR/sitl_${SCENARIO_NAME}.log"
: > "$SITL_LOG"
PYTHONUNBUFFERED=1 sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON \
  --no-rebuild -w \
  --out=udp:127.0.0.1:14550 \
  --mavproxy-args="--daemon" \
  --add-param-file="$PKG_DIR/config/sitl_params.parm" \
  >"$SITL_LOG" 2>&1 &
echo "[2/3] Піднімаю ArduPilot SITL, чекаю на EKF3/GPS..."
EKF_WAIT=0
while [[ $EKF_WAIT -lt 240 ]]; do
  if grep -q "EKF3 IMU0 is using GPS" "$SITL_LOG" 2>/dev/null; then
    echo "      EKF3/GPS готовий (${EKF_WAIT} с)."
    break
  fi
  sleep 1
  EKF_WAIT=$((EKF_WAIT + 1))
done
if [[ $EKF_WAIT -ge 240 ]]; then
  echo "      Помилка: SITL не отримав EKF3/GPS. Лог: $SITL_LOG"
  exit 1
fi

if [[ $USE_RVIZ -eq 1 ]]; then
  rviz2 -d "$PKG_DIR/rviz/r02_navigation.rviz" >"$LOG_DIR/rviz_${SCENARIO_NAME}.log" 2>&1 &
  echo "      Відкрив RViz2"
fi

if [[ "$SCENARIO_KEY" == "T4" ]]; then
  echo ""
  echo "Після зльоту в другому терміналі можна додати перешкоду командою:"
  echo "  ros2 run uav_obstacle_avoidance spawn_dynamic_obstacle $WORLD_NAME -6.5 -0.35"
  echo ""
  if [[ $AUTO_SPAWN -eq 1 ]]; then
    (
      sleep 28
      echo "Спавн динамічної перешкоди в (-6.5, -0.35)..."
      ros2 run uav_obstacle_avoidance spawn_dynamic_obstacle "$WORLD_NAME" -6.5 -0.35
    ) &
  fi
fi

echo "[3/3] Запускаю ROS 2 місію..."
ros2 launch uav_obstacle_avoidance r02_mission.launch.py \
  scenario_name:="$SCENARIO_NAME" \
  smoothing_mode:="$SMOOTHING" \
  preflight_only:="$PREFLIGHT_ONLY" \
  results_dir:="$WS_DIR/results"
