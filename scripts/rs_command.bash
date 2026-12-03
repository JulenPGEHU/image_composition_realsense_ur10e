#!/bin/bash
# Arranque del contenedor de la cámara (D435).
# Usa el launch estándar del driver (rs_launch.py). Aquí solo va qué cámara y con qué nombre;
# el resto de parámetros (streams, resolución, láser, preset, filtros) está en rs_params.yaml.
# - CAMERA_SERIAL viene de .env. Va entre comillas dobles y simples para que ROS lo lea como texto.
# - camera_namespace camera + camera_name camera → topics /camera/camera/... y frames camera_link,
#   camera_depth_optical_frame... (camera_link es el child_frame de scan_bringup/config/hand_eye.yaml).

source /opt/ros/jazzy/setup.bash

ros2 launch realsense2_camera rs_launch.py \
    serial_no:="'${CAMERA_SERIAL}'" \
    camera_namespace:=camera \
    camera_name:=camera \
    initial_reset:=true \
    config_file:=/rs_params.yaml
