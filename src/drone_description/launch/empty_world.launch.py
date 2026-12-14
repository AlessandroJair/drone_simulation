import os
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = get_package_share_directory('drone_description')
    world_path = os.path.join(pkg_share, 'worlds', 'empty_world.world')
    models_path = os.path.join(pkg_share, 'models')

    set_models_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=models_path
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'),'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r {world_path}'}.items(),
    )

    tf2_ = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', '0.12', '--y', '0.03', '--z', '0.242',
        '--frame-id', 'base_link', '--child-frame-id', 'camera_link'])

    octomap_server = Node(
        package='octomap_server',
        executable='octomap_server_node',
        parameters=[{
            "use_sim_time": True,
            "resolution": 0.15,
            "frame_id": "map",
            "sensor_model/max_range": 8.0,
            "sensor_model/hit": 0.7,
            "sensor_model/miss": 0.4,
            "filter_ground_plane": False,
        }],
        remappings=[('cloud_in',"/depth_camera/points")],
    )

    px4_tf = Node(
        package='drone_interface',
        executable='px4_tf_broadcaster',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/depth_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        ],
        output='screen',
    )

    return LaunchDescription([
        set_models_path,
        gz_sim,
        bridge,
        tf2_,
        octomap_server,
        px4_tf,
    ])