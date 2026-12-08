#!/usr/bin/env bash

set -eo pipefail

source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ws/install/setup.bash"

export ROS_DOMAIN_ID=3

BASE="$HOME/agv_s4"
LOG="$BASE/logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG"

PIDS=()

cleanup() {
    trap - EXIT INT TERM
    echo
    echo "Deteniendo sistema AGV..."

    for pid in "${PIDS[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done

    sleep 2

    for pid in "${PIDS[@]}"; do
        kill -KILL -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done

    echo "Sistema detenido."
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

exec 9>"$BASE/.agv.lock"
flock -n 9 || {
    echo "Ya existe otro inicio AGV activo."
    exit 1
}

echo "=================================="
echo " AGV | DISTRIBUTING & TESTING"
echo " Firmware V15 | Rutas V4"
echo "=================================="

for dev in /dev/ttyACM0 /dev/ttyUSB0; do
    if [[ ! -c "$dev" ]]; then
        echo "ERROR: No se encontro $dev"
        exit 1
    fi
done

NODES=$(ros2 node list)

if echo "$NODES" | grep -Eq \
'^/(agv_esp32|sllidar_node|lidar_safety|agv_publicador|odom_to_tf|static_transform_publisher.*)$'; then
    echo "ERROR: Ya hay nodos del AGV activos."
    echo "$NODES"
    exit 1
fi

start_service() {
    local name="$1"
    shift

    setsid "$@" > "$LOG/$name.log" 2>&1 &
    PIDS+=("$!")

    echo "[INICIO] $name"
}

start_service micro_ros \
    ros2 run micro_ros_agent micro_ros_agent \
    serial --dev /dev/ttyACM0 -b 921600

sleep 3

start_service lidar \
    ros2 launch "$HOME/lidar_ws/robot_bringup.launch.py"

sleep 3

start_service seguridad \
    python3 "$BASE/lidar_safety_V2.py" --ros-args -p stop_m:=0.10 -p caution_m:=0.16

sleep 3

if [[ "${1:-}" == "--aws" ]]; then
    start_service aws \
        bash -c 'cd "$HOME/agv-01" &&
        exec python3 "$HOME/agv_s4/agv_publicador_ros.py"'
fi

echo
echo "TOPICOS DISPONIBLES:"
ros2 topic list -t

echo
echo "Logs: $LOG"
echo "Ctrl+C para detener los servicios."
echo "Verifica seguridad antes de alimentar motores."
echo

while true; do
    for pid in "${PIDS[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            echo "ERROR: Un servicio se detuvo."
            exit 1
        fi
    done
    sleep 1
done
