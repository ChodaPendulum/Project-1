import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('robot_kki_sim')
    world = os.path.join(pkg, 'worlds', 'kki_arena.sdf')
    cfg = os.path.join(pkg, 'config', 'mission.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'robot.rviz')
    use_rviz = LaunchConfiguration('rviz')

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f' {world}'}.items())

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'use_sim_time': True}],
                  arguments=[
                      '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                      '/robot/front_cam@sensor_msgs/msg/Image[gz.msgs.Image',
                      '/model/robot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                      '/model/robot/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                  ])
    vision = Node(package='robot_kki_sim', executable='vision_node', output='screen', parameters=[cfg])
    mission = Node(package='robot_kki_sim', executable='mission_node', output='screen', parameters=[cfg])
    viz = Node(package='robot_kki_sim', executable='viz_node', output='screen', parameters=[cfg],
               condition=IfCondition(use_rviz))
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg], output='log',
                parameters=[{'use_sim_time': True}], condition=IfCondition(use_rviz))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='jalankan viz_node + RViz2'),
        gz, bridge, vision, mission, viz, rviz])
