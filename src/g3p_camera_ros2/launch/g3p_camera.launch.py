from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory("g3p_camera_ros2")
    default_config = os.path.join(package_share, "config", "g3p_camera.yaml")

    camera_namespace = LaunchConfiguration("camera_namespace")
    config_file = LaunchConfiguration("config_file")
    rtsp_url = LaunchConfiguration("rtsp_url")
    frame_id = LaunchConfiguration("frame_id")
    camera_info_url = LaunchConfiguration("camera_info_url")
    capture_backend = LaunchConfiguration("capture_backend")
    image_width = LaunchConfiguration("image_width")
    image_height = LaunchConfiguration("image_height")

    return LaunchDescription(
        [
            DeclareLaunchArgument("camera_namespace", default_value="g3p_camera"),
            DeclareLaunchArgument("config_file", default_value=default_config),
            DeclareLaunchArgument("rtsp_url", default_value="rtsp://192.168.144.135/live"),
            DeclareLaunchArgument("frame_id", default_value="g3p_camera_optical_frame"),
            DeclareLaunchArgument("camera_info_url", default_value=""),
            DeclareLaunchArgument("capture_backend", default_value="ffmpeg"),
            DeclareLaunchArgument("image_width", default_value="960"),
            DeclareLaunchArgument("image_height", default_value="544"),
            SetEnvironmentVariable(
                name="OPENCV_FFMPEG_CAPTURE_OPTIONS",
                value="rtsp_transport;tcp|stimeout;5000000|max_delay;500000|buffer_size;102400",
            ),
            Node(
                package="g3p_camera_ros2",
                executable="g3p_camera_node",
                namespace=camera_namespace,
                name="g3p_camera_node",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "rtsp_url": rtsp_url,
                        "frame_id": frame_id,
                        "camera_info_url": camera_info_url,
                        "capture_backend": capture_backend,
                        "image_width": image_width,
                        "image_height": image_height,
                    },
                ],
            ),
        ]
    )
