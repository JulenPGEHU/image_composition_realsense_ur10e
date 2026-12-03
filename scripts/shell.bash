#!/usr/bin/env bash
# Terminal en el contenedor del escaneo (<STACK_NAME>_scan), con ROS Jazzy y el workspace ya cargados.
#   scripts/shell.bash                                               # bash interactivo
#   scripts/shell.bash ros2 launch scan_bringup scan_sim.launch.py   # ejecuta un comando
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
set -a; source .env; set +a
if [ $# -eq 0 ]; then
    exec docker exec -it "${STACK_NAME}_scan" bash
else
    exec docker exec -it "${STACK_NAME}_scan" bash -ic "$*"
fi
