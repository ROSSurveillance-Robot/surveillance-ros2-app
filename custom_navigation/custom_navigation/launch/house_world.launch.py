import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_world = os.path.expanduser('~/wahab_ros_work/src/custom_navigation/worlds/house.sdf')
    world_arg = DeclareLaunchArgument('world', default_value=default_world)
    headless_arg = DeclareLaunchArgument('headless', default_value='false')

    # normal: simulation server + window
    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-r', LaunchConfiguration('world')],
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('headless')))
    # headless: server only, no window (much lighter on the CPU)
    gz_headless = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', '--headless-rendering', LaunchConfiguration('world')],
        output='screen',
        condition=IfCondition(LaunchConfiguration('headless')))

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/turtlebot3_waffle/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/turtlebot3_waffle/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        remappings=[('/model/turtlebot3_waffle/cmd_vel', '/cmd_vel'),
                    ('/model/turtlebot3_waffle/odometry', '/odom')],
        output='screen'
    )
    return LaunchDescription([world_arg, headless_arg, gz_gui, gz_headless, bridge])
