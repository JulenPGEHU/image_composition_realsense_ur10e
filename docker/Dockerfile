# Imagen del contenedor "scan" (paquetes scan_* de src/, montados en /scan_ws/src)
# Base: Jazzy con percepción (ya trae pcl_ros, sensor_msgs_py, tf2_ros...)
FROM ros:jazzy-perception

#   moveit_msgs, control_msgs -> mensajes de /move_action (scan_orchestrator)
#   tf_transformations        -> cuaterniones y matrices (scan_perception)
#   rmw_cyclonedds_cpp        -> el mismo DDS que los contenedores del robot y la cámara
RUN apt-get update && apt-get install -y \
        ros-jazzy-moveit-msgs \
        ros-jazzy-control-msgs \
        ros-jazzy-tf-transformations \
        ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# Cargar ROS y, si ya está compilado, el workspace al abrir una terminal
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
    && echo "[ -f /scan_ws/install/setup.bash ] && source /scan_ws/install/setup.bash" >> /root/.bashrc

WORKDIR /scan_ws
