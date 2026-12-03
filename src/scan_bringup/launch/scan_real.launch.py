"""
Escaneo completo con el robot y la cámara reales: TF hand-eye, adquisición, fusión y orquestador.

Igual que scan_sim.launch.py, pero:
- Sin cámara falsa: la nube viene del driver RealSense (contenedor <STACK_NAME>_rs,
  topic /camera/camera/depth/color/points).
- La TF tool0 -> cámara se lee de config/hand_eye.yaml (calibración hand-eye).
- use_sim_time siempre false: el robot real y el driver de la cámara usan el reloj de pared.
- Velocidad y aceleración más bajas por defecto (0.1) para las primeras pruebas.

Antes hay que tener en marcha, en sus contenedores (desde la raíz de la repo):
    docker compose up -d ur_bringup realsense scan   # UR_USE_SIM=false en .env
y esperar a "You can start planning now!" y "RealSense Node Is Up!".

Uso:
    ros2 launch scan_bringup scan_real.launch.py
    ros2 launch scan_bringup scan_real.launch.py velocity_scaling:=0.2 acceleration_scaling:=0.2
    ros2 launch scan_bringup scan_real.launch.py confirm_each_pose:=false   # sin paradas

Con confirm_each_pose (true por defecto) el robot no se mueve a ninguna pose hasta que,
desde otra terminal, se llama a:
    ros2 service call /orchestrator/continue std_srvs/srv/Trigger
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

# Topic de la nube del driver RealSense (camera_namespace/camera_name en rs_command.bash)
CAMERA_POINTS_TOPIC = '/camera/camera/depth/color/points'


def generate_launch_description() -> LaunchDescription:
    """Lanza los 4 nodos del escaneo real (el robot y la cámara van aparte)."""
    bringup_dir = get_package_share_directory('scan_bringup')
    orchestrator_yaml = os.path.join(bringup_dir, 'config', 'orchestrator.yaml')
    hand_eye_yaml = os.path.join(bringup_dir, 'config', 'hand_eye.yaml')

    # hand_eye.yaml no son parámetros de un nodo (no lleva ros__parameters): es un YAML
    # normal que se lee aquí, en Python, al lanzar, para montar los argumentos de la TF
    with open(hand_eye_yaml) as f:
        hand_eye = yaml.safe_load(f)
    t = hand_eye['translation']
    q = hand_eye['rotation']

    # Velocidad y aceleración: se pueden cambiar desde la terminal sin tocar orchestrator.yaml
    velocity_arg = DeclareLaunchArgument(
        'velocity_scaling', default_value='0.1',
        description='Fracción (0..1] de la velocidad máxima del robot')
    acceleration_arg = DeclareLaunchArgument(
        'acceleration_scaling', default_value='0.1',
        description='Fracción (0..1] de la aceleración máxima del robot')
    # ParameterValue(..., value_type=float): sin él, '0.1' llegaría al nodo como texto
    velocity_scaling = ParameterValue(LaunchConfiguration('velocity_scaling'), value_type=float)
    acceleration_scaling = ParameterValue(
        LaunchConfiguration('acceleration_scaling'), value_type=float)

    # Modo paso a paso: el orquestador espera a /orchestrator/continue antes de cada pose
    confirm_arg = DeclareLaunchArgument(
        'confirm_each_pose', default_value='true',
        description='Esperar confirmación del operador antes de cada movimiento')
    confirm_each_pose = ParameterValue(LaunchConfiguration('confirm_each_pose'), value_type=bool)

    # Todos los nodos con el reloj de pared
    real_time = {'use_sim_time': False}

    # 1) TF hand-eye tool0 -> cámara (de hand_eye.yaml).
    #    Los argumentos de la línea de comandos tienen que ser texto: de ahí los str()
    camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='hand_eye_tf',
        arguments=['--x', str(t['x']), '--y', str(t['y']), '--z', str(t['z']),
                   '--qx', str(q['x']), '--qy', str(q['y']),
                   '--qz', str(q['z']), '--qw', str(q['w']),
                   '--frame-id', hand_eye['parent_frame'],
                   '--child-frame-id', hand_eye['child_frame']],
        parameters=[real_time],
    )

    # 2) Captura la última nube de la cámara y la pasa a base_link
    #    (/acquisition/capture -> /cloud/raw).
    #    El nodo escucha /camera/points: se remapea al topic del driver
    cloud_acquisition = Node(
        package='scan_perception',
        executable='cloud_acquisition',
        parameters=[real_time],
        remappings=[('/camera/points', CAMERA_POINTS_TOPIC)],
    )

    # 3) Junta las capturas. Aún no hay cloud_preprocessor: se conecta directamente a /cloud/raw
    cloud_fusion = Node(
        package='scan_perception',
        executable='cloud_fusion',
        parameters=[real_time],
        remappings=[('/cloud/filtered', '/cloud/raw')],
    )

    # 4) Orquestador. El diccionario va después del YAML: sus valores ganan
    orchestrator = Node(
        package='scan_orchestrator',
        executable='scan_orchestrator',
        parameters=[orchestrator_yaml, {
            'use_sim_time': False,
            'velocity_scaling': velocity_scaling,
            'acceleration_scaling': acceleration_scaling,
            'confirm_each_pose': confirm_each_pose,
        }],
        output='screen',
    )

    return LaunchDescription([
        velocity_arg,
        acceleration_arg,
        confirm_arg,
        camera_tf,
        cloud_acquisition,
        cloud_fusion,
        orchestrator,
    ])
