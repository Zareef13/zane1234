"""Navigation-only Gazebo stress world: real collisions/lidar, no scenery or vision.

Use a separate ROS domain and Gazebo partition. The four-millisecond physics step
is an explicit test acceleration; use physics_step:=0.001 for the default step.
"""
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    package = Path(get_package_share_directory('autonomy_repo'))
    tree = ET.parse(package / 'worlds/demo_arena.sdf')
    world = tree.find('world')
    for model in list(world.findall('model')):
        if model.get('name') in ('arena_details', 'arena_mat'):
            world.remove(model)
    step = float(LaunchConfiguration('physics_step').perform(context))
    if not 0.001 <= step <= 0.004:
        raise ValueError('physics_step must be between 0.001 and 0.004 seconds')
    world.insert(0, ET.fromstring(f'<physics name="stress" type="ignored"><max_step_size>{step}</max_step_size><real_time_factor>1.0</real_time_factor></physics>'))
    with tempfile.NamedTemporaryFile(prefix='navigation-stress-',suffix='.sdf',delete=False) as f:
        tree.write(f,encoding='utf-8',xml_declaration=True)
        filename=f.name
    def cleanup(_):
        Path(filename).unlink(missing_ok=True)
        return []
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            get_package_share_directory('asl_tb3_sim')+'/launch/root.launch.py'),
            launch_arguments={'world':filename,'x_init':LaunchConfiguration('spawn_x'),
                              'y_init':LaunchConfiguration('spawn_y')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package/'launch/frontier_exploration.launch.py')),
            launch_arguments={'use_sim_time':'true','rviz':'false','mission':'false',
                              'lidar_guard':'true','clearance_window':'7','look_around':'false',
                              'dashboard':'false','road_vision':'false'}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('spawn_x',default_value='0.25'),
        DeclareLaunchArgument('spawn_y',default_value='0.43'),
        DeclareLaunchArgument('physics_step',default_value='0.004'),
        OpaqueFunction(function=setup),
    ])
