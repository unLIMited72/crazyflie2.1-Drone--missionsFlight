from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description(default_mode='marker_sequence'):
    return LaunchDescription([
        DeclareLaunchArgument('mode',default_value=default_mode),
        DeclareLaunchArgument('reference'),DeclareLaunchArgument('settings'),
        DeclareLaunchArgument('enable_flight',default_value='false'),
        DeclareLaunchArgument('uri',default_value='radio://0/82/2M/E7E7E7E777'),
        DeclareLaunchArgument('camera_host',default_value='aideck.local'),
        DeclareLaunchArgument('record',default_value=''),
        DeclareLaunchArgument('io_record',default_value=''),
        Node(package='cf_mission1',executable='cf_io_bridge',output='screen',parameters=[{
            'settings':LaunchConfiguration('settings'),'uri':LaunchConfiguration('uri'),
            'camera_host':LaunchConfiguration('camera_host'),
            'record':LaunchConfiguration('io_record'),
            'enable_flight':ParameterValue(LaunchConfiguration('enable_flight'),value_type=bool)}]),
        Node(package='cf_mission1',executable='mission1_node',output='screen',parameters=[{
            'reference':LaunchConfiguration('reference'),'settings':LaunchConfiguration('settings'),
            'mode':LaunchConfiguration('mode'),'record':LaunchConfiguration('record')}]),
    ])
