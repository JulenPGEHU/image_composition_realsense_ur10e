"""
Escaneo completo con cámara falsa: TF, cámara falsa, adquisición, fusión y orquestador.

El robot (simulado o real) y MoveIt se lanzan aparte, en su contenedor
(desde la raíz de la repo: docker compose up -d ur_bringup scan).

Uso:
    ros2 launch scan_bringup scan_sim.launch.py                       # con Gazebo (reloj /clock)
    ros2 launch scan_bringup scan_sim.launch.py use_sim_time:=false   # con robot real o mock
    ros2 launch scan_bringup scan_sim.launch.py confirm_each_pose:=true   # paso a paso

Con confirm_each_pose:=true el orquestador espera, antes de cada pose, a:
    ros2 service call /orchestrator/continue std_srvs/srv/Trigger
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Lanza los 5 nodos del escaneo con cámara falsa."""
    # Carpeta share/scan_bringup del workspace instalado: ahí están config/ y data/
    # (las instala setup.py), así que no hace falta escribir rutas a mano
    bringup_dir = get_package_share_directory('scan_bringup')
    orchestrator_yaml = os.path.join(bringup_dir, 'config', 'orchestrator.yaml')
    plane_pcd = os.path.join(bringup_dir, 'data', 'plane.pcd')

    # Argumento del launch: se cambia desde la terminal con use_sim_time:=false.
    # LaunchConfiguration es su valor, que solo se conoce al lanzar.
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='true con Gazebo (reloj /clock); false con el robot real o el mock')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Modo paso a paso (false por defecto en simulación; en scan_real.launch.py es true)
    confirm_arg = DeclareLaunchArgument(
        'confirm_each_pose', default_value='false',
        description='Esperar confirmación del operador antes de cada movimiento')
    confirm_each_pose = ParameterValue(LaunchConfiguration('confirm_each_pose'), value_type=bool)

    # T1: TF fija tool0 -> camera_link de la cámara falsa
    # (10 cm delante de la brida, X de la cámara = Z de tool0). Con el robot real se usa
    # la calibración hand-eye (config/hand_eye.yaml, en scan_real.launch.py).
    camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_tf',
        arguments=['--z', '0.10', '--pitch', '-1.5708',
                   '--frame-id', 'tool0', '--child-frame-id', 'camera_link'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # T2: cámara falsa, publica plane.pcd en /camera/points cada segundo
    fake_camera = Node(
        package='pcl_ros',
        executable='pcd_to_pointcloud',
        name='fake_camera',
        parameters=[{
            'file_name': plane_pcd,
            'tf_frame': 'camera_link',
            'publishing_period_ms': 1000,
            'use_sim_time': use_sim_time,
        }],
        remappings=[('cloud_pcd', '/camera/points')],
    )

    # T3: captura la última nube y la pasa a base_link (/acquisition/capture -> /cloud/raw)
    cloud_acquisition = Node(
        package='scan_perception',
        executable='cloud_acquisition',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # T4: junta las capturas. Aún no hay cloud_preprocessor: se conecta directamente a /cloud/raw
    cloud_fusion = Node(
        package='scan_perception',
        executable='cloud_fusion',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('/cloud/filtered', '/cloud/raw')],
    )

    # T5: orquestador. El YAML va primero y el diccionario después: si un parámetro
    # aparece en los dos, gana el último.
    orchestrator = Node(
        package='scan_orchestrator',
        executable='scan_orchestrator',
        parameters=[orchestrator_yaml, {
            'use_sim_time': use_sim_time,
            'confirm_each_pose': confirm_each_pose,
        }],
        output='screen',
    )

    return LaunchDescription([
        use_sim_time_arg,
        confirm_arg,
        camera_tf,
        fake_camera,
        cloud_acquisition,
        cloud_fusion,
        orchestrator,
    ])
