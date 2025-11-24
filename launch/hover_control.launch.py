import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node
def generate_launch_description():
   config = os.path.join(get_package_share_directory('ksp_hover_control'), 'config', 'params.yaml')
   
   foxgrove_bridge_dir = get_package_share_directory('foxglove_bridge')
   foxgrove_bridge_launch = IncludeLaunchDescription(
         AnyLaunchDescriptionSource(os.path.join(foxgrove_bridge_dir, 'launch', 'foxglove_bridge_launch.xml')),
         launch_arguments={
            'use_sim_time': 'true',
         }.items())
   
   hover_control_node = Node(package='ksp_hover_control', executable='hover_control_node', parameters=[config], output='screen')

   return LaunchDescription([foxgrove_bridge_launch, hover_control_node])
