import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription, LaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.launch_description_sources import FrontendLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from igvc_launch_utils.launch_helper import *

def generate_launch_description():
    use_sim = LaunchConfiguration('use_sim')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    sim_world = LaunchConfiguration('sim_world')
    use_slam = LaunchConfiguration('use_slam')
    use_nav = LaunchConfiguration('use_nav')
    use_teleop = LaunchConfiguration('use_teleop')
    teleop_config_fp = LaunchConfiguration('teleop_config_fp')
    mock_sensors = LaunchConfiguration('mock_sensors')
    
    launch_args = [
        DeclareLaunchArgument(
            'use_sim',
            default_value='false',
            description='Run in Simulation'
        ),
        DeclareLaunchArgument(
            'sim_world',
            default_value='track_v1',
            description='The name of the scenario to open in Gazebo'
        ),
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value=use_sim, # You are always mocking in simulation, but can specify if you need to bypass physical descriptors for testing
            description='Mocks all hardware'
        ),
        
        DeclareLaunchArgument(
            'use_slam',
            default_value='true', 
            description='Launch rtabmap for SLAM'
        ),
        DeclareLaunchArgument(
            'use_nav',
            default_value='true', 
            description='Launch Nav2'
        ),
        DeclareLaunchArgument(
            'use_teleop',
            default_value='false',
            description='Start teleop control with teleop_twist_joy'
        ),
        DeclareLaunchArgument(
            'teleop_config_fp',
            default_value=get_path('igvc_bringup','config','xbox_sxbt.config.yaml'),
            description='Path to the configuration used for teleop'
        ),
        DeclareLaunchArgument(
            'mock_sensors',
            default_value='false',
            description='Ignore sensor hardware'
        ),
    ]
    
    estop = get_launch_file('igvc_estop', 'igvc_estop.launch.py', launch_arguments={'use_sim_gpio': use_sim}.items())
    description = get_launch_file('igvc_description', 'publisher.launch.py', launch_arguments={'use_mock_hardware': use_mock_hardware}.items())
    simulation = get_launch_file('igvc_gazebo', [sim_world, '.launch.py'], condition=IfCondition(use_sim))
    control = get_launch_file('igvc_hardware', 'control.launch.py')
    real_hardware = get_launch_file('igvc_hardware', 'hardware.launch.py', condition=UnlessCondition(mock_sensors))
    slam = get_launch_file('igvc_slam', 'dual_ekf.launch.py', condition=IfCondition(use_slam))
    cv = get_launch_file('igvc_cv', 'igvc_cv.launch.py')
    nav = get_launch_file('igvc_nav', 'igvc_nav.launch.py', condition=IfCondition(use_nav))
    teleop = get_launch_file('teleop_twist_joy', 'teleop-launch.py', condition=IfCondition(use_teleop), launch_arguments={'config_filepath':teleop_config_fp, 'joy_vel':"/teleop/cmd_vel", 'publish_stamped_twist':'true'}.items())

    return LaunchDescription([
        *launch_args,
        estop,
        description,
        simulation,
        control,
        real_hardware,
        slam,
        cv,
        nav,
        teleop
    ])
