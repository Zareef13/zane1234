"""Stationary Gazebo camera + actual detector for controlled vision tests.

No navigator or explorer is started. The second-terminal test harness starts
fresh actual mission managers per case and records their pause requests.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def check_previews(context):
    if all(LaunchConfiguration(name).perform(context).lower()=='true'
           for name in ('preview_person','preview_rudolph')):
        raise ValueError('Choose one preview target at a time; disable previews for the scenario harness')
    return []


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('detector_python', default_value='python3'),
        DeclareLaunchArgument('camera_height', default_value='0.16'),
        DeclareLaunchArgument('camera_pitch', default_value='0.35'),
        DeclareLaunchArgument('dashboard', default_value='true'),
        DeclareLaunchArgument('dashboard_port', default_value='8081'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open the existing map and TF visualization'),
        DeclareLaunchArgument('preview_person', default_value='false',
                              description='Show the 3D toy continuously; leave false for the automated scenario harness'),
        DeclareLaunchArgument('preview_rudolph', default_value='false',
                              description='Show the 3D reindeer plush continuously; leave false for automated tests'),
        OpaqueFunction(function=check_previews),
        IncludeLaunchDescription(PathJoinSubstitution([
            FindPackageShare('asl_tb3_sim'),'launch','rviz.launch.py']),
            launch_arguments={
                'config':PathJoinSubstitution([FindPackageShare('autonomy_repo'),'rviz','default.rviz']),
                'use_sim_time':'true',
            }.items(),condition=IfCondition(LaunchConfiguration('rviz'))),
        IncludeLaunchDescription(PathJoinSubstitution([
            FindPackageShare('autonomy_repo'),'launch','demo_arena.launch.py']),
            launch_arguments={'camera_enabled':'true',
                              'spawn_x':'0.70','spawn_y':'3.28',
                              'camera_height':LaunchConfiguration('camera_height'),
                              'camera_pitch':LaunchConfiguration('camera_pitch')}.items()),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='vision_test_scene_bridge',
             arguments=['/world/default/create@ros_gz_interfaces/srv/SpawnEntity@gz.msgs.EntityFactory@gz.msgs.Boolean',
                        '/world/default/remove@ros_gz_interfaces/srv/DeleteEntity@gz.msgs.Entity@gz.msgs.Boolean'],
             output='screen'),
        Node(package='ros_gz_sim',executable='create',name='pedestrian_preview_spawn',
             arguments=['-world','default','-file',PathJoinSubstitution([
                 FindPackageShare('autonomy_repo'),'worlds','pedestrian','model.sdf']),
                 '-name','demo_pedestrian_preview','-x','1.38','-y','3.28','-z','0'],
             condition=IfCondition(LaunchConfiguration('preview_person')),output='screen'),
        Node(package='ros_gz_sim',executable='create',name='rudolph_preview_spawn',
             arguments=['-world','default','-file',PathJoinSubstitution([
                 FindPackageShare('autonomy_repo'),'worlds','rudolph','model.sdf']),
                 '-name','demo_rudolph_preview','-x','1.38','-y','3.28','-z','0','-Y','0.6'],
             condition=IfCondition(LaunchConfiguration('preview_rudolph')),output='screen'),
        Node(package='autonomy_repo',executable='mobilenet_camera.py',
             prefix=[LaunchConfiguration('detector_python')],
             parameters=[{'use_sim_time':True,'target_classes':['stop sign','person','teddy bear']}],
             output='screen'),
        Node(package='image_transport',executable='republish',name='mobilenet_image_compressor',
             arguments=['raw','compressed'],
             remappings=[('in','/detector_image'),('out/compressed','/detector_image/compressed')],
             parameters=[{'use_sim_time':True}],output='screen'),
        Node(package='autonomy_repo',executable='dashboard.py',
             parameters=[{'use_sim_time':True,'best_effort_camera':True,'port':ParameterValue(LaunchConfiguration('dashboard_port'),value_type=int)}],
             condition=IfCondition(LaunchConfiguration('dashboard')),output='screen'),
    ])
