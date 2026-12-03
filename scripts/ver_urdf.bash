#!/bin/bash
# Abre (o reabre) el visor del URDF de ur_custom/ en el escritorio VNC del contenedor del robot
# (http://localhost:<VNC_PORT>/vnc.html): RViz + deslizadores (joint_state_publisher_gui) para mover las articulaciones.
#
# Uso: scripts/ver_urdf.bash [argumentos extra del xacro/launch]   |   scripts/ver_urdf.bash cerrar
#   scripts/ver_urdf.bash
#   scripts/ver_urdf.bash include_realsense_camera:=true realsense_parent:=tool0 realsense_xyz:="0 0 0.05"
#
# Tras editar el URDF, volver a ejecutarlo: cierra el visor anterior y lee el URDF de nuevo.
# Va en el dominio VER_URDF_DOMAIN de .env (no el del robot) para no pisar /robot_description ni /joint_states del robot.
# Si el xacro tiene un error, sale aquí en la terminal.

cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
set -a; source .env; set +a
CONTAINER=${STACK_NAME}_ur
DOMAIN=${VER_URDF_DOMAIN}
LOG=/tmp/ver_urdf.log
# Argumentos extra, escapados para pasarlos tal cual (con espacios) al bash del contenedor
ARGS=""
[ $# -gt 0 ] && ARGS=$(printf ' %q' "$@")

# Cierra el visor anterior: todos los procesos con la variable VER_URDF=1 (los del robot no la tienen).
# Con pkill del launch no basta: sus hijos (rviz2, joint_state_publisher_gui...) siguen vivos.
docker exec ${CONTAINER} bash -c '
  pids() { for p in /proc/[0-9]*; do tr "\0" "\n" < $p/environ 2>/dev/null | grep -qx VER_URDF=1 && echo ${p#/proc/}; done; }
  P=$(pids); [ -n "$P" ] && kill $P 2>/dev/null && sleep 2
  P=$(pids); [ -n "$P" ] && kill -9 $P 2>/dev/null; true'

# scripts/ver_urdf.bash cerrar → solo cierra el visor (este RViz NO muestra el robot real/simulado: no se mueve)
if [ "$1" = "cerrar" ]; then echo "Visor cerrado"; exit 0; fi

# Comprueba primero que el xacro se procesa, para ver el error en la terminal
docker exec ${CONTAINER} bash -c "source /opt/ros/humble/setup.bash; source /root/ur_ws/install/setup.bash; \
  xacro \$(ros2 pkg prefix setup_description)/share/setup_description/urdf/robot.urdf.xacro \
  name:=ur ur_type:=ur10e include_digilab:=true ${ARGS} > /tmp/ver_urdf.urdf" || { echo "ERROR en el xacro (ver arriba)"; exit 1; }

docker exec -d ${CONTAINER} bash -c "source /opt/ros/humble/setup.bash; source /root/ur_ws/install/setup.bash; \
  export DISPLAY=:${VNC_DISPLAY} ROS_DOMAIN_ID=${DOMAIN} VER_URDF=1; \
  ros2 launch setup_description display.launch.py include_digilab:=true ${ARGS} > ${LOG} 2>&1"

echo "Visor abierto en http://localhost:${VNC_PORT}/vnc.html (log: docker exec ${CONTAINER} cat ${LOG})"
