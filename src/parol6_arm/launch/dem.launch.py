from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
   use_sim_time = LaunchConfiguration('use_sim_time')


   pkg_path = get_package_share_directory('parol6_arm')
   model_path = os.path.join(pkg_path, 'urdf', 'PAROL6.urdf')


   ext = Path(model_path).suffix.lower()
   if ext == '.xacro':
       import xacro
       urdf_xml = xacro.pr
       ocess_file(model_path).toxml()
   else:
       with open(model_path, 'r') as f:
           urdf_xml = f.read()


   params = {'robot_description': urdf_xml, 'use_sim_time': use_sim_time}


   return LaunchDescription([
       DeclareLaunchArgument('use_sim_time', default_value='false'),
       Node(
           package='robot_state_publisher',
           executable='robot_state_publisher',
           output='screen',
           parameters=[params],
       ),
 ])
