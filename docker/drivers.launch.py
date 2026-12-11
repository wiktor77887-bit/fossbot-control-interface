from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('fossbot_educational_description'), 'launch', 'single.launch.py'])),
        launch_arguments={'world': 'simple_shapes.sdf'}.items(),
    )
    camera = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        namespace='user_cam',
        parameters=[{'pixel_format': 'yuyv2rgb', 'video_device': '/dev/video0'}],
    )
    return LaunchDescription([simulator, camera])