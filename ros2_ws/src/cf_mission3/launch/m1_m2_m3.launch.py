from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    args=[DeclareLaunchArgument(n,default_value=v) for n,v in [('reference',''),('route',''),('settings',''),('enable_flight','false'),('uri','radio://0/82/2M/E7E7E7E777'),('camera_host','aideck.local'),('m1_record',''),('m2_record',''),('m3_record',''),('io_record','')]]
    return LaunchDescription(args+[
      Node(package='cf_mission1',executable='cf_io_bridge',output='screen',parameters=[dict(settings=L('settings'),uri=L('uri'),camera_host=L('camera_host'),enable_flight=ParameterValue(L('enable_flight'),value_type=bool),record=L('io_record'))]),
      Node(package='cf_mission1',executable='mission1_node',output='screen',parameters=[dict(reference=L('reference'),settings=L('settings'),mode='marker_sequence',record=L('m1_record'))],remappings=[('/cf/trial/command','/cf/m1/command')]),
      Node(package='cf_mission2',executable='mission2_node',output='screen',parameters=[dict(route=L('route'),settings=L('settings'),record=L('m2_record'))]),
      Node(package='cf_mission3',executable='mission3_node',output='screen',parameters=[dict(settings=L('settings'),record=L('m3_record'))]),
      Node(package='cf_mission2',executable='mission_coordinator',output='screen',parameters=[dict(m3_enabled=True)])])
