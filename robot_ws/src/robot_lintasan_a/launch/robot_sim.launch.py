import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    pkg = get_package_share_directory('robot_lintasan_a')

    world_file = os.path.join(pkg, 'worlds', 'lintasan_a.world')
    xacro_file = os.path.join(pkg, 'urdf', 'robot_box.urdf.xacro')
    rviz_file = os.path.join(pkg, 'rviz', 'lintasan_a.rviz')

    doc = xacro.process_file(xacro_file)
    params = {'robot_description': doc.toprettyxml(indent='  ')}
    sim_time = {'use_sim_time': True}

    def num(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    # ------------------------------------------------------------------
    # Argumen launch (contoh: ros2 launch ... cruise_speed:=1.3)
    # ------------------------------------------------------------------
    args = [
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Robot langsung jalan otomatis'),
        DeclareLaunchArgument('cruise_speed', default_value='2.0',
                              description='Kecepatan jelajah (m/s)'),
        DeclareLaunchArgument('finish_after_blue', default_value='true',
                              description='Lanjut ke garis finish setelah balok biru'),
        DeclareLaunchArgument('spawn_x', default_value='10.70'),
        DeclareLaunchArgument('spawn_y', default_value='-11.00'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5708'),
    ]

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params, sim_time],
    )

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'robot_box',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', '0.2',
            '-Y', LaunchConfiguration('spawn_yaw'),
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/ground_truth_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
        output='screen',
    )

    color_detector = Node(
        package='robot_lintasan_a',
        executable='color_detector',
        name='color_detector_node',
        output='screen',
        parameters=[sim_time, {'show_window': False}],   # tampil di RViz
    )

    # Capture dipicu oleh mission_node (saat robot sudah berhenti di balok),
    # jadi mode "capture sambil jalan" dimatikan.
    image_capture = Node(
        package='robot_lintasan_a',
        executable='image_capture_node',
        name='image_capture_node',
        output='screen',
        parameters=[sim_time, {
            'auto_trigger': False,
            'spawn_x': num('spawn_x'),
            'spawn_y': num('spawn_y'),
            'spawn_yaw': num('spawn_yaw'),
        }],
    )

    mission = Node(
        package='robot_lintasan_a',
        executable='mission_node',
        name='mission_node',
        output='screen',
        parameters=[sim_time, {
            'autostart': ParameterValue(LaunchConfiguration('autostart'),
                                        value_type=bool),
            'cruise_speed': num('cruise_speed'),
            'finish_after_blue': ParameterValue(
                LaunchConfiguration('finish_after_blue'), value_type=bool),
            'spawn_x': num('spawn_x'),
            'spawn_y': num('spawn_y'),
            'spawn_yaw': num('spawn_yaw'),
        }],
    )

    # Jalan, rute, jejak robot, objek terdeteksi + TF world->odom untuk RViz.
    visualizer = Node(
        package='robot_lintasan_a',
        executable='rviz_visualizer',
        name='rviz_visualizer',
        output='screen',
        parameters=[sim_time, {
            'finish_after_blue': ParameterValue(
                LaunchConfiguration('finish_after_blue'), value_type=bool),
            'spawn_x': num('spawn_x'),
            'spawn_y': num('spawn_y'),
            'spawn_yaw': num('spawn_yaw'),
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        output='screen',
        parameters=[sim_time],
    )

    # track_publisher sengaja dimatikan: waypoint-nya masih placeholder dan
    # frame 'map' belum punya TF. Aktifkan lagi kalau koordinat sudah benar.
    return LaunchDescription(args + [
        gazebo,
        node_robot_state_publisher,
        spawn_entity,
        bridge,
        color_detector,
        image_capture,
        mission,
        visualizer,
        rviz,
    ])