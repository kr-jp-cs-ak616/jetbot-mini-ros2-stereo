from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory
from jetbot_stereo.calibration import load_calibration, validate_pair


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    mapping = value('mapping').lower() == 'true'
    for name in ('topic_queue_size', 'sync_queue_size', 'max_disparity'):
        if int(value(name)) < 1:
            raise ValueError(name + ' must be positive')
    directory = value('calibration_dir')
    width, height = int(value('width')), int(value('height'))
    if mapping:
        if not directory:
            raise ValueError('Mapping requires calibration_dir with joint stereo left.yaml/right.yaml')
        pair = [load_calibration(Path(directory) / (s + '.yaml'), width, height)
                for s in ('left', 'right')]
        validate_pair(*pair)
    nodes = []
    if value('start_capture').lower() == 'true':
        nodes.append(Node(package='jetbot_stereo', executable='csi_stereo', output='screen',
                          parameters=[dict(width=width, height=height, fps=int(value('fps')),
                                           left_sensor_id=int(value('left_sensor_id')),
                                           right_sensor_id=int(value('right_sensor_id')),
                                           sensor_mode=int(value('sensor_mode')),
                                           flip_method=int(value('flip_method')),
                                           calibration_dir=directory)]))
    if not mapping:
        return nodes
    if value('start_rectification').lower() == 'true':
        nodes.append(ComposableNodeContainer(
            name='rectify_container', namespace='', package='rclcpp_components',
            executable='component_container', output='screen',
            composable_node_descriptions=[ComposableNode(
                package='image_proc', plugin='image_proc::RectifyNode', name='rectify',
                namespace=f'/stereo/{side}',
                remappings=[('image', 'image_raw'), ('image_rect', 'image_rect')])
                for side in ('left', 'right')]))
    # Camera-only base: x forward, y left, z up. No invented robot mounting offset.
    nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                      name='left_optical_tf', arguments=[
                          '--x', '0', '--y', '0', '--z', '0',
                          '--roll', '-1.5707963267948966', '--pitch', '0',
                          '--yaw', '-1.5707963267948966',
                          '--frame-id', 'stereo_camera_link',
                          '--child-frame-id', 'stereo_left_optical_frame']))
    wall_scan = value('wall_scan').lower() == 'true'
    if wall_scan:
        # Same white-partition wall detector as reference localization, but fed by the
        # mapping odometry and with its own topics, so it can run alongside localization.
        mapping_topics = [('/partition/' + name, '/mapping/' + name) for name in (
            'wall_scan', 'walls', 'wall_markers', 'preprocessed', 'odom_checked',
            'left/image_rect', 'right/image_rect', 'left/camera_info', 'right/camera_info',
            'tracking/left/image_rect', 'tracking/right/image_rect')]
        nodes.append(Node(package='jetbot_stereo', executable='boundary_walls',
                          name='mapping_wall_detector', output='screen',
                          parameters=[{'localization_only': True, 'guard_reference_odometry': False,
                                       'calibration_dir': directory,
                                       'camera_height_m': float(value('camera_height_m')),
                                       'camera_pitch_deg': float(value('camera_pitch_deg')),
                                       'partition_height_m': 0.203,
                                       'partition_pitch_tolerance_deg': 3.0,
                                       'min_panel_luma': 100.0}],
                          remappings=[('/partition/odom', '/stereo/odom')] + mapping_topics))
        nodes.append(ExecuteProcess(cmd=['python3', '-m', 'jetbot_stereo.wall_scan_sync', '--ros-args',
                                         '-p', 'odom_topic:=/stereo/odom',
                                         '-p', 'scan_in:=/mapping/wall_scan',
                                         '-p', 'scan_out:=/mapping/wall_scan_sync'],
                                    output='screen'))
    database = Path(value('database_path')).expanduser().resolve()
    database.parent.mkdir(parents=True, exist_ok=True)
    nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory('rtabmap_launch')) / 'launch/rtabmap.launch.py')),
        launch_arguments={
            'stereo': 'true', 'depth': 'false', 'visual_odometry': 'true',
            'frame_id': 'stereo_camera_link', 'vo_frame_id': 'stereo_odom',
            'odom_topic': '/stereo/odom', 'map_topic': '/map',
            'left_image_topic': '/stereo/left/image_rect',
            'right_image_topic': '/stereo/right/image_rect',
            'left_camera_info_topic': '/stereo/left/camera_info',
            'right_camera_info_topic': '/stereo/right/camera_info',
            'approx_sync': 'true', 'approx_sync_max_interval': value('sync_tolerance'),
            'topic_queue_size': value('topic_queue_size'),
            'sync_queue_size': value('sync_queue_size'),
            'args': '--Stereo/MaxDisparity ' + value('max_disparity'),
            'qos': '2', 'rtabmap_viz': value('viz'), 'rviz': 'false',
            'database_path': str(database),
            'cfg': value('rtabmap_cfg'),
            # RTAB-Map's stereo input cannot be combined with a scan; stereo_sync packs the
            # pair into one RGBD-image message, which can.
            'rgbd_sync': 'true' if wall_scan else 'false',
            'subscribe_scan': 'true' if wall_scan else 'false',
            'scan_topic': '/mapping/wall_scan_sync',
        }.items()))
    return nodes


def generate_launch_description():
    args = dict(mapping='false', start_capture='true', start_rectification='true', calibration_dir='',
                width='640', height='480', fps='15', left_sensor_id='0',
                right_sensor_id='1', sensor_mode='-1', flip_method='0',
                sync_tolerance='0.02', topic_queue_size='5', sync_queue_size='5',
                max_disparity='256', viz='false', rtabmap_cfg='', wall_scan='false',
                camera_height_m='0.094', camera_pitch_deg='2.8',
                database_path='/data/maps/jetbot.db')
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
                             + [OpaqueFunction(function=setup)])
