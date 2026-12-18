import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, LogInfo, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    pkg_name = 'robotic_arm2'
    pkg_share = get_package_share_directory(pkg_name)
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg_share, 'urdf', 'robotic_arm2.urdf.xacro')
    controllers_yaml = os.path.join(pkg_share, 'config', 'joint_names_robotic_arm2.yaml')

    # Process xacro
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    # Lets Gazebo resolve model://robotic_arm2/... mesh paths
    resource_dir = os.path.dirname(pkg_share)
    set_ign_path = AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_dir)
    set_gz_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_dir)

    info = LogInfo(
        msg='[sim.launch] Ignition Gazebo (default world) + Robotic Arm (POSITION control)'
    )

    # -------------------------------------------------
    # Launch Ignition Gazebo (NO world file)
    # -------------------------------------------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r']
        }.items()
    )

    # -------------------------------------------------
    # Robot State Publisher
    # -------------------------------------------------
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'robot_description': robot_description}
        ]
    )

    # -------------------------------------------------
    # Spawn robot into Ignition
    # -------------------------------------------------
    spawn_entity = TimerAction(
        period=6.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-name', 'robotic_arm2',
                    '-topic', 'robot_description',
                    '-z', '0.058'
                ],
                output='screen'
            )
        ]
    )

    # -------------------------------------------------
    # Joint State Broadcaster
    # -------------------------------------------------
    spawn_jsb = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    '--controller-manager', '/controller_manager'
                ],
                output='screen'
            )
        ]
    )

    # -------------------------------------------------
    # Position Controller
    # -------------------------------------------------
    # spawn_position_controller = TimerAction(
    #     period=7.0,
    #     actions=[
    #         Node(
    #             package='controller_manager',
    #             executable='spawner',
    #             arguments=[
    #                 'forward_position_controller',
    #                 '--controller-manager', '/controller_manager'
    #             ],
    #             output='screen'
    #         )
    #     ]
    # )

    # forward_velocity_controller_spawner = TimerAction(
    #     period=12.0,
    #     actions=[
    #         Node(
    #             package="controller_manager",
    #             executable="spawner",
    #             arguments=[
    #                 "forward_velocity_controller", 
    #                 "--controller-manager", "/controller_manager" 
    #             ],
    #             output="screen",
    #         )
    #     ]
    # )

    # -------------------------------------------------
    # Joint Trajectory Controller Spawner
    # -------------------------------------------------
    spawn_joint_trajectory_controller = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_trajectory_controller',
                    '--controller-manager', '/controller_manager'
                ],
                output='screen'
            )
        ]
    )

    # control_node = Node(
    #     package="controller_manager",
    #     executable="ros2_control_node",
    #     parameters=[
    #         {'robot_description': robot_description},
    #         controllers_yaml
    #     ],
    #     output="screen",
    # )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    return LaunchDescription([
        clock_bridge,
        set_ign_path,
        set_gz_path,
        info,
        gazebo,
        robot_state_publisher,
        spawn_entity,
        spawn_jsb,
        # spawn_position_controller,
        # forward_velocity_controller_spawner,
        spawn_joint_trajectory_controller,
        # control_node
    ])
