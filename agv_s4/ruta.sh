#!/usr/bin/env bash

set -e

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=3

cd "$HOME/agv_s4"

S="${1:-}"
E="${2:-}"

if [[ ! "$S" =~ ^S[1-4]$ || ! "$E" =~ ^E[1-4]$ ]]; then
    echo "Uso: ./ruta.sh S4 E3"
    exit 1
fi

python3 rutas_agv_V3.py --ros-args \
    -p salida:="$S" \
    -p ruta:="$E" \
    -p mover:=false
