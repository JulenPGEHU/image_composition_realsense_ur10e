#!/usr/bin/env bash
# Terminal con ROS 2 en el dominio y con el DDS del stack, dentro del contenedor del robot (Humble,
# con los paquetes del UR cargados). Para ros2 topic/node/param, tf2_echo, MoveIt...
#   scripts/ros_shell.bash                         # bash interactivo
#   scripts/ros_shell.bash ros2 topic list         # ejecuta un comando y sale
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
set -a; source .env; set +a
SETUP='source /opt/ros/humble/setup.bash; source /root/ur_ws/install/setup.bash'
if [ $# -eq 0 ]; then
    exec docker exec -it "${STACK_NAME}_ur" bash -c "$SETUP; exec bash"
else
    exec docker exec -it "${STACK_NAME}_ur" bash -c "$SETUP; $*"
fi
