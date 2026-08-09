import launch
from launch.substitutions import Command, LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import launch_ros
import os

def generate_launch_description():
    pkgPath = get_package_share_directory('robotic_arm2')
    urdfModelPath = os.path.join(pkgPath, 'urdf', 'robotic_arm2.urdf.xacro')
    rvizConfigPath = os.path.join(pkgPath, 'config/config.rviz')

    print(urdfModelPath)
    with open(urdfModelPath, 'r') as infp:
        robot_desc = infp.read()

        params = {'robot_description': robot_desc}

        robot_state_publisher_node = launch_ros.actions.Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[params],
            # arguments=[urdfModelPath]
        )

        joint_state_publisher_node = launch_ros.actions.Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',   
            parameters=[params],
            # arguments=[urdfModelPath],
            condition=launch.conditions.UnlessCondition(LaunchConfiguration('gui'))  # Disable the GUI
        )

        joint_state_publisher_gui_node = launch_ros.actions.Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            parameters=[{'use_gui': True}],  # Enable the GUI
            condition=launch.conditions.IfCondition(LaunchConfiguration('gui'))
        )

        rviz_node = launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rvizConfigPath]
        )

        move_group_node = launch_ros.actions.Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            parameters=[params]
        )

        return launch.LaunchDescription([
            launch.actions.DeclareLaunchArgument(
                name='gui',
                default_value='true',
                description='Flag to enable joint_state_publisher_gui'
            ),
            robot_state_publisher_node,
            joint_state_publisher_node,
            joint_state_publisher_gui_node,
            rviz_node,
            move_group_node
        ])
