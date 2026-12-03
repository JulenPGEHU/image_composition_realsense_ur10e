#!/bin/bash

# Compila los paquetes del robot de esta repo (ur_custom/, montados en src/ por el compose) en vez de usar los
# de la imagen. Con --symlink-install, install/ apunta a mis archivos: tras cambiar un xacro/SRDF/launch
# basta con relanzar (docker compose restart ur_bringup), sin recompilar a mano.
# Antes se borra la compilación de la imagen de estos paquetes: si no, --symlink-install falla
# ("existing path cannot be removed: Is a directory").
cd ${UR_BRINGUP_WS}
MY_PKGS="cam_flange_support setup_description setup_moveit_config setup_launch"
for p in ${MY_PKGS}; do rm -rf build/$p install/$p; done
colcon build --symlink-install --packages-select ${MY_PKGS} || exit 1
source install/setup.bash

ros2 launch setup_launch setup_launch.launch.py \
    robot_ip:=${ROBOT_IP} \
    use_sim:=${USE_SIM} \
    launch_rviz:=${LAUNCH_RVIZ} \
    gz_headless:=${GZ_HEADLESS} \
    use_cam_flange_support:=${USE_CAM_FLANGE_SUPPORT} \
    include_digilab:=${INCLUDE_DIGILAB} \
    robot_name:=${ROBOT_NAME} \
    controllers_file:=${CONTROLLERS_FILE}
