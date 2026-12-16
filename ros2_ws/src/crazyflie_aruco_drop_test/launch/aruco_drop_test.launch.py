from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    share=get_package_share_directory('crazyflie_aruco_drop_test')
    return LaunchDescription([DeclareLaunchArgument('config',default_value=share+'/config/test_params.yaml'),
        Node(package='crazyflie_aruco_drop_test',executable='experiment',output='screen',
        arguments=['--config',LaunchConfiguration('config')])])
