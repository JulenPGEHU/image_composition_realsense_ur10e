from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def launch_setup(context, *args, **kwargs):
    
    robot_name = LaunchConfiguration("robot_name", default="ur")
    robot_ip = LaunchConfiguration("robot_ip")
    use_sim = LaunchConfiguration("use_sim", default="false")
    include_digilab = LaunchConfiguration("include_digilab", default="false")
    include_realsense_camera = LaunchConfiguration("include_realsense_camera", default="false")
    realsense_parent = LaunchConfiguration("realsense_parent", default="world")
    realsense_xyz = LaunchConfiguration("realsense_xyz", default="0 0 1")
    realsense_rpy = LaunchConfiguration("realsense_rpy", default="0 0 0")
    include_realsense_wall = LaunchConfiguration("include_realsense_wall", default="false")
    realsense_wall_parent = LaunchConfiguration("realsense_wall_parent", default="world")
    realsense_wall_xyz = LaunchConfiguration("realsense_wall_xyz", default="0 0 1")
    realsense_wall_rpy = LaunchConfiguration("realsense_wall_rpy", default="0 0 0")
    controllers_file = LaunchConfiguration("controllers_file", default="ur_controllers.yaml")
    initial_positions_package = LaunchConfiguration("initial_positions_package", default="setup_description")
    initial_positions_file = LaunchConfiguration("initial_positions_file", default="config/initial_positions_simulation.yaml")
    use_cam_flange_support = LaunchConfiguration("use_cam_flange_support", default="false")
    launch_rviz = LaunchConfiguration("launch_rviz", default="true")
    gz_headless = LaunchConfiguration("gz_headless", default="true")

    if use_sim.perform(context) == "true":
        controllers_file = str(controllers_file.perform(context)).replace(".yaml", "_gazebo.yaml")

    # Launch del driver del UR
    ur_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("setup_launch"),
                    "launch",
                    "ur_control.launch.py",
                ]
            )
        ),
        launch_arguments={
            "robot_name": robot_name,
            "ur_type": "ur10e",
            "robot_ip": robot_ip,
            "launch_rviz": "false",
            "gz_headless": gz_headless,
            "use_fake_hardware": "false",
            "initial_joint_controller": "scaled_joint_trajectory_controller",
            "activate_joint_controller": "true",
            "description_package": "setup_description",
            "description_file": "robot.urdf.xacro",
            "use_tool_communication": "true",
            "gripper_com_port": "/tmp/ttyUR",
            "tool_voltage": "24",
            "tool_parity": "0",
            "tool_baud_rate": "115200",
            "tool_stop_bits": "1",
            "tool_rx_idle_chars": "1.5",
            "tool_tx_idle_chars": "3.5",
            "tool_device_name": "/tmp/ttyUR",
            "use_sim": use_sim,
            "controllers_file": controllers_file,
            "initial_positions_package": initial_positions_package,
            "initial_positions_file": initial_positions_file,
            "use_cam_flange_support": use_cam_flange_support,
            "include_digilab": include_digilab,
            "include_realsense_camera": include_realsense_camera,
            "realsense_parent": realsense_parent,
            "realsense_xyz": realsense_xyz,
            "realsense_rpy": realsense_rpy,
            "include_realsense_wall": include_realsense_wall,
            "realsense_wall_parent": realsense_wall_parent,
            "realsense_wall_xyz": realsense_wall_xyz,
            "realsense_wall_rpy": realsense_wall_rpy,
        }.items(),
    )

    # Launch de MoveIt
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("setup_moveit_config"),
                    "launch",
                    "ur_moveit.launch.py",
                ]
            )
        ),
        launch_arguments={
            "robot_name": robot_name,
            "ur_type": "ur10e",
            "launch_rviz": launch_rviz.perform(context),
            "robot_ip": robot_ip,
            "description_package": "setup_description",
            "description_file": "robot.urdf.xacro",
            "moveit_config_package": "setup_moveit_config",
            "moveit_config_file": "ur.srdf.xacro",
            "gripper_com_port": "/tmp/ttyUR",
            "use_sim_time": use_sim,
            "use_cam_flange_support": use_cam_flange_support,
            "include_digilab": include_digilab,
            "include_realsense_camera": include_realsense_camera,
            "realsense_parent": realsense_parent,
            "realsense_xyz": realsense_xyz,
            "realsense_rpy": realsense_rpy,
            "include_realsense_wall": include_realsense_wall,
            "realsense_wall_parent": realsense_wall_parent,
            "realsense_wall_xyz": realsense_wall_xyz,
            "realsense_wall_rpy": realsense_wall_rpy,
        }.items(),
    )
    
    nodes = [
        ur_control_launch, 
        moveit_launch,
    ]
    
    return nodes

def generate_launch_description():

    declared_arguments = []
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_name",
            default_value="ur",
            description="Robot name.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_ip",
            default_value="172.16.7.75",
            description="IP del robot UR10e",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_sim',
            default_value='false',
            description='Start robot in Gazebo Ignition simulation.',
            choices=["true", "false"],
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'include_realsense_camera',
            default_value='false',
            description='If true, a Realsense D435 is added to the URDF.',
            choices=["true", "false"],
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'realsense_parent',
            default_value='world',
            description='Parent link of the Realsense D435 (bottom screw frame) in the URDF.',
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'realsense_xyz',
            default_value='0 0 1',
            description='Translation "x y z" [m] of the Realsense w.r.t. realsense_parent.',
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'realsense_rpy',
            default_value='0 0 0',
            description='Rotation "roll pitch yaw" [rad] of the Realsense w.r.t. realsense_parent.',
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'include_realsense_wall',
            default_value='false',
            description='If true, a second (wall/fence) Realsense D435 is added to the URDF.',
            choices=["true", "false"],
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'realsense_wall_parent',
            default_value='world',
            description='Parent link of the wall Realsense D435 in the URDF.',
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'realsense_wall_xyz',
            default_value='0 0 1',
            description='Translation "x y z" [m] of the wall Realsense w.r.t. realsense_wall_parent.',
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'realsense_wall_rpy',
            default_value='0 0 0',
            description='Rotation "roll pitch yaw" [rad] of the wall Realsense w.r.t. realsense_wall_parent.',
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'include_digilab',
            default_value='false',
            description='If true, digilab surroundings added to URDF.',
            choices=["true", "false"],
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "controllers_file",
            default_value="ur_controllers.yaml",
            description="YAML file with the controllers configuration.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "initial_positions_package",
            default_value="setup_description",
            description="ROS2 package containing initial_positions_file.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "initial_positions_file",
            default_value="config/initial_positions_simulation.yaml",
            description="YAML file with the UR joints initial positions (for simulation).",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_cam_flange_support',
            default_value='false',
            description='Whether to include cam flange support.',
            choices=["true", "false"],
        ),
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_rviz", 
            default_value="true", 
            description="Launch RViz?",
            choices=["true", "false"],
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "gz_headless",
            default_value="false",
            description="If true, gazebo sim is launched without GUI",
            choices=["true", "false"],
        )
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
